#pragma once
// Public REMOTE (XIAO ESP32-S3) product identity: bump both values together; the code is monotonic and independent of the
// base PC_PRODUCT_VERSION_CODE. The base offers a cached remote image only when its code is strictly newer than the code the
// remote reports at pairing. The release tool (tools/release/make_manifest.py --target remote-d3|remote-d10) requires the
// in-image marker "PC-REMOTE-VERSION:<label>\0" exactly once and the profile binding below exactly once.
#if defined(PC_REMOTE_S3_TEST_SEQ)
// PRIVATE bench TEST successor of Remote108 (XIAO ESP32-S3), selected ONLY by env:xiao_d3_t109. Never a release asset; a later
// public S3 release must use a code above 109 to supersede it on a bench remote. Public envs keep the v0.1.8/108 values below.
#if PC_REMOTE_S3_TEST_SEQ != 1 || defined(CONFIG_IDF_TARGET_ESP32C3) || !defined(REMOTE_BUTTON_D3)
#error "unknown/invalid S3 TEST identity"
#endif
#define PC_REMOTE_VERSION "PC-REMOTE-S3-TEST-109"
#define PC_REMOTE_VERSION_CODE 109u
#else
// Public S3 release line. 110 supersedes the shipped Remote108 (108) and the private bench TEST-109; the shared profile table grew
// (C3 = profile 3) since 108, so this tree must never reuse 108. Remote protocol unchanged (Offer bit 0 active -> Stop frame).
#define PC_REMOTE_VERSION "PC-REMOTE-v0.1.10"
#define PC_REMOTE_VERSION_CODE 110u
#endif
