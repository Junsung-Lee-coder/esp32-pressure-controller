// Copyright 2018-2019 Espressif Systems (Shanghai) PTE LTD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at

//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.


#include <string.h>
#include <esp_system.h>
#include <esp32-hal-log.h>
#include "esp_crt_bundle.h"
#include "esp_err.h"

#define BUNDLE_HEADER_OFFSET 2
#define CRT_HEADER_OFFSET 4

/* a dummy certificate so that
 * cacert_ptr passes non-NULL check during handshake */
static mbedtls_x509_crt s_dummy_crt;


typedef struct crt_bundle_t {
    const uint8_t **crts;
    uint16_t num_certs;
    size_t x509_crt_bundle_len;
} crt_bundle_t;

static crt_bundle_t s_crt_bundle;

static int esp_crt_verify_callback(void *buf, mbedtls_x509_crt *crt, int data, uint32_t *flags);
static int esp_crt_check_signature(mbedtls_x509_crt *child, const uint8_t *pub_key_buf, size_t pub_key_len);

#if defined(MBEDTLS_RSA_C) && defined(MBEDTLS_MPI_EXP_MOD_ALT)
#include "soc/soc_caps.h"
/* ESP32 RSA accelerator word rounding, IDF v4.4.7 components/mbedtls/port/esp32/bignum.c (port-internal bignum_impl.h). */
size_t esp_mpi_hardware_words(size_t words);

/* Lower-peak precomputation of the bundle key's cached Montgomery constant (ctx->RN) before the unchanged mbedtls_pk_verify_ext.
 * The hardware exponentiation (port esp_bignum.c esp_mpi_exp_mod) uses Rinv = 2^(2 * 32 * hw_words) mod N, hw_words =
 * esp_mpi_hardware_words(used words of the longest operand); the signature is < N and E is short, so that is N's used words. With an
 * empty ctx->RN its calculate_rinv allocates a (2 * hw_words + 1)-limb dividend and mbedtls_mpi_mod_mpi's division copies and
 * temporaries while the PKCS#1 encoded buffers and the signature MPI are live. This stores the SAME value, computed by modular doubling in
 * ONE (words + 1)-limb MPI before those buffers exist; esp_mpi_exp_mod then reads ctx->RN as its cache. Public key data only. */
static int esp_crt_rsa_rn_lowpeak(mbedtls_rsa_context *rsa)
{
    int ret = 0;
    const mbedtls_mpi *N = &rsa->N;
    size_t words = N->n;
    while (words > 0 && N->p[words - 1] == 0) {
        words--;
    }
    const size_t bits = mbedtls_mpi_bitlen(N);
    const size_t hw_words = esp_mpi_hardware_words(words);
    if (rsa->RN.p != NULL || bits < 2 || mbedtls_mpi_get_bit(N, 0) == 0 || hw_words * 32 > SOC_RSA_MAX_BIT_LEN) {
        return 0; /* already cached, or not a modulus the hardware path accepts: the library path stays as it was */
    }
    mbedtls_mpi r;
    mbedtls_mpi_init(&r);
    MBEDTLS_MPI_CHK(mbedtls_mpi_grow(&r, words + 1));      /* the only allocation: 2r < 2N fits words + 1 limbs */
    MBEDTLS_MPI_CHK(mbedtls_mpi_set_bit(&r, bits - 1, 1)); /* r = 2^(bits - 1) < N (N odd, bits >= 2) */
    for (size_t i = bits - 1; i < 64 * hw_words; i++) {    /* r = 2^(i + 1) mod N */
        MBEDTLS_MPI_CHK(mbedtls_mpi_shift_l(&r, 1));
        if (mbedtls_mpi_cmp_mpi(&r, N) >= 0) {
            MBEDTLS_MPI_CHK(mbedtls_mpi_sub_abs(&r, &r, N));
        }
    }
    mbedtls_mpi_swap(&rsa->RN, &r);
cleanup:
    mbedtls_mpi_free(&r);
    return ret;
}
#endif

#if defined(PC_TLS_SERVED_PARENT_RN) && PC_TLS_SERVED_PARENT_RN
#if !(defined(MBEDTLS_RSA_C) && defined(MBEDTLS_MPI_EXP_MOD_ALT))
#error "PC_TLS_SERVED_PARENT_RN needs the hardware-MPI RSA path (the -Wl,--wrap=mbedtls_pk_verify_ext link would otherwise have no wrapper)"
#endif
/* 119: the same lower-peak RN precompute for EVERY RSA key mbedTLS verifies with, in particular the SERVED parent keys of the peer chain
 * (YR1 <- served Root YR, RSA-4096) that x509_crt_verify_chain checks before any callback runs.  Bound only together with the link option
 * -Wl,--wrap=mbedtls_pk_verify_ext in the same platformio.ini line (both callers, libmbedx509 x509_crt.c.obj and this file, are other
 * objects than pk.c.obj).  The value goes into the key's ctx->RN, the slot esp_mpi_exp_mod itself fills; a refused precompute changes
 * nothing and the unchanged library path runs.  Ownership: a cache that was EMPTY when this verification began (the served parent keys
 * of the peer chain, each of which verifies exactly one child) is released when it returns, so it is not held through the bundle
 * callback and the rest of the session (KEEP_PEER_CERTIFICATE); a cache that was already present (the callback's own 117 precompute on
 * its temporary bundle key) is left to its owner.  Every verification is the unchanged mbedtls_pk_verify_ext. */
int __real_mbedtls_pk_verify_ext(mbedtls_pk_type_t type, const void *options, mbedtls_pk_context *ctx, mbedtls_md_type_t md_alg,
                                 const unsigned char *hash, size_t hash_len, const unsigned char *sig, size_t sig_len);
int __wrap_mbedtls_pk_verify_ext(mbedtls_pk_type_t type, const void *options, mbedtls_pk_context *ctx, mbedtls_md_type_t md_alg,
                                 const unsigned char *hash, size_t hash_len, const unsigned char *sig, size_t sig_len)
{
    mbedtls_rsa_context *rsa = mbedtls_pk_get_type(ctx) == MBEDTLS_PK_RSA ? mbedtls_pk_rsa(*ctx) : NULL;
    const int cache_was_empty = rsa != NULL && rsa->RN.p == NULL;
    if (cache_was_empty) {
        (void)esp_crt_rsa_rn_lowpeak(rsa);
    }
    const int ret = __real_mbedtls_pk_verify_ext(type, options, ctx, md_alg, hash, hash_len, sig, sig_len);
    if (cache_was_empty) {
        mbedtls_mpi_free(&rsa->RN); /* back to the state this verification found (an empty cache) */
    }
    return ret;
}
#endif


static int esp_crt_check_signature(mbedtls_x509_crt *child, const uint8_t *pub_key_buf, size_t pub_key_len)
{
    int ret = 0;
    mbedtls_x509_crt parent;
    const mbedtls_md_info_t *md_info;
    unsigned char hash[MBEDTLS_MD_MAX_SIZE];

    mbedtls_x509_crt_init(&parent);

    if ( (ret = mbedtls_pk_parse_public_key(&parent.pk, pub_key_buf, pub_key_len) ) != 0) {
        log_e("PK parse failed with error %X", ret);
        goto cleanup;
    }


    // Fast check to avoid expensive computations when not necessary
    if (!mbedtls_pk_can_do(&parent.pk, child->sig_pk)) {
        log_e("Simple compare failed");
        ret = -1;
        goto cleanup;
    }

    md_info = mbedtls_md_info_from_type(child->sig_md);
    if ( (ret = mbedtls_md( md_info, child->tbs.p, child->tbs.len, hash )) != 0 ) {
        log_e("Internal mbedTLS error %X", ret);
        goto cleanup;
    }

#if defined(MBEDTLS_RSA_C) && defined(MBEDTLS_MPI_EXP_MOD_ALT)
    if (mbedtls_pk_get_type(&parent.pk) == MBEDTLS_PK_RSA &&
        (ret = esp_crt_rsa_rn_lowpeak(mbedtls_pk_rsa(parent.pk))) != 0) {
        log_e("RSA precompute failed with error %X", ret);
        goto cleanup;
    }
#endif

    if ( (ret = mbedtls_pk_verify_ext( child->sig_pk, child->sig_opts, &parent.pk,
                                       child->sig_md, hash, mbedtls_md_get_size( md_info ),
                                       child->sig.p, child->sig.len )) != 0 ) {

        log_e("PK verify failed with error %X", ret);
        goto cleanup;
    }
cleanup:
    mbedtls_x509_crt_free(&parent);

    return ret;
}


/* This callback is called for every certificate in the chain. If the chain
 * is proper each intermediate certificate is validated through its parent
 * in the x509_crt_verify_chain() function. So this callback should
 * only verify the first untrusted link in the chain is signed by the
 * root certificate in the trusted bundle
*/
int esp_crt_verify_callback(void *buf, mbedtls_x509_crt *crt, int depth, uint32_t *flags)
{
    mbedtls_x509_crt *child = crt;

    /* It's OK for a trusted cert to have a weak signature hash alg.
       as we already trust this certificate */
    uint32_t flags_filtered = *flags & ~(MBEDTLS_X509_BADCERT_BAD_MD);

    if (flags_filtered != MBEDTLS_X509_BADCERT_NOT_TRUSTED) {
        return 0;
    }


    if (s_crt_bundle.crts == NULL) {
        log_e("No certificates in bundle");
        return MBEDTLS_ERR_X509_FATAL_ERROR;
    }

    log_d("%d certificates in bundle", s_crt_bundle.num_certs);

    size_t name_len = 0;
    const uint8_t *crt_name;

    bool crt_found = false;
    int start = 0;
    int end = s_crt_bundle.num_certs - 1;
    int middle = (end - start) / 2;

    /* Look for the certificate using binary search on subject name */
    while (start <= end) {
        name_len = s_crt_bundle.crts[middle][0] << 8 | s_crt_bundle.crts[middle][1];
        crt_name = s_crt_bundle.crts[middle] + CRT_HEADER_OFFSET;

        int cmp_res = memcmp(child->issuer_raw.p, crt_name, name_len );
        if (cmp_res == 0) {
            crt_found = true;
            break;
        } else if (cmp_res < 0) {
            end = middle - 1;
        } else {
            start = middle + 1;
        }
        middle = (start + end) / 2;
    }

    int ret = MBEDTLS_ERR_X509_FATAL_ERROR;
    if (crt_found) {
        size_t key_len = s_crt_bundle.crts[middle][2] << 8 | s_crt_bundle.crts[middle][3];
        ret = esp_crt_check_signature(child, s_crt_bundle.crts[middle] + CRT_HEADER_OFFSET + name_len, key_len);
    }

    if (ret == 0) {
        log_i("Certificate validated");
        *flags = 0;
        return 0;
    }

    log_e("Failed to verify certificate");
    return MBEDTLS_ERR_X509_FATAL_ERROR;
}


/* Initialize the bundle into an array so we can do binary search for certs,
   the bundle generated by the python utility is already presorted by subject name
 */
static esp_err_t esp_crt_bundle_init(const uint8_t *x509_bundle)
{
    s_crt_bundle.num_certs = (x509_bundle[0] << 8) | x509_bundle[1];
    s_crt_bundle.crts = calloc(s_crt_bundle.num_certs, sizeof(x509_bundle));

    if (s_crt_bundle.crts == NULL) {
        log_e("Unable to allocate memory for bundle");
        return ESP_ERR_NO_MEM;
    }

    const uint8_t *cur_crt;
    cur_crt = x509_bundle + BUNDLE_HEADER_OFFSET;

    for (int i = 0; i < s_crt_bundle.num_certs; i++) {
        s_crt_bundle.crts[i] = cur_crt;

        size_t name_len = cur_crt[0] << 8 | cur_crt[1];
        size_t key_len = cur_crt[2] << 8 | cur_crt[3];
        cur_crt = cur_crt + CRT_HEADER_OFFSET + name_len + key_len;
    }

    return ESP_OK;
}

esp_err_t arduino_esp_crt_bundle_attach(void *conf)
{
    esp_err_t ret = ESP_OK;
    // If no bundle has been set by the user then use the bundle embedded in the binary
    if (s_crt_bundle.crts == NULL) {
        log_e("Failed to attach bundle");
        return ret;
    }

    if (conf) {
        /* point to a dummy certificate
         * This is only required so that the
         * cacert_ptr passes non-NULL check during handshake
         */
        mbedtls_ssl_config *ssl_conf = (mbedtls_ssl_config *)conf;
        mbedtls_x509_crt_init(&s_dummy_crt);
        mbedtls_ssl_conf_ca_chain(ssl_conf, &s_dummy_crt, NULL);
        mbedtls_ssl_conf_verify(ssl_conf, esp_crt_verify_callback, NULL);
    }

    return ret;
}

void arduino_esp_crt_bundle_detach(mbedtls_ssl_config *conf)
{
    free(s_crt_bundle.crts);
    s_crt_bundle.crts = NULL;
    if (conf) {
        mbedtls_ssl_conf_verify(conf, NULL, NULL);
    }
}

void arduino_esp_crt_bundle_set(const uint8_t *x509_bundle)
{
    // Free any previously used bundle
    free(s_crt_bundle.crts);
    esp_crt_bundle_init(x509_bundle);
}
