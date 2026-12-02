#include <stddef.h>
#include "mbedtls/ssl_internal.h"
#include "mbedtls/ecp.h"
#include "mbedtls/net_sockets.h"
#define O(t,f) ((unsigned)offsetof(t,f))
const unsigned pc_tls_layout[] = {
 MBEDTLS_SSL_IN_BUFFER_LEN,MBEDTLS_SSL_OUT_BUFFER_LEN,
 sizeof(mbedtls_ssl_context),sizeof(mbedtls_ssl_config),sizeof(mbedtls_ssl_session),
 sizeof(mbedtls_ssl_transform),sizeof(mbedtls_ssl_handshake_params),
 O(mbedtls_ssl_context,conf),O(mbedtls_ssl_context,in_buf),O(mbedtls_ssl_context,out_buf),
 O(mbedtls_ssl_context,handshake),O(mbedtls_ssl_context,transform),O(mbedtls_ssl_context,session),
 O(mbedtls_ssl_config,authmode),O(mbedtls_ssl_config,ca_chain),O(mbedtls_ssl_config,f_vrfy),
 sizeof(mbedtls_mpi),sizeof(mbedtls_ecp_point),sizeof(mbedtls_ecp_group),sizeof(mbedtls_ecp_keypair),
 sizeof(mbedtls_net_context),O(mbedtls_net_context,fd)
};
