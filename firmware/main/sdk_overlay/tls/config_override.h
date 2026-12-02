#pragma once
/* Project-private IDF4.4.7 supported asymmetric TLS record buffers.
 * RX remains the full TLS 16 KiB. TX uses the pinned Kconfig default 4096.
 * This header is force-included for every project/framework TU AND the entire
 * genuinely affected TLS archive closure. Never pair with stock TLS objects.
 * Trust, verification, protocol, crypto, and ABI112 diagnostic policy unchanged.
 */
#include <sdkconfig.h>
#undef CONFIG_MBEDTLS_ASYMMETRIC_CONTENT_LEN
#define CONFIG_MBEDTLS_ASYMMETRIC_CONTENT_LEN 1
#undef CONFIG_MBEDTLS_SSL_IN_CONTENT_LEN
#define CONFIG_MBEDTLS_SSL_IN_CONTENT_LEN 16384
#undef CONFIG_MBEDTLS_SSL_OUT_CONTENT_LEN
#define CONFIG_MBEDTLS_SSL_OUT_CONTENT_LEN 4096
