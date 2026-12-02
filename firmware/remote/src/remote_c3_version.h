#pragma once
// XIAO ESP32-C3 remote image identity (profile R3-REMOTE-C3-D3). Independent of the S3 PC_REMOTE_VERSION line and of the
// base PC_PRODUCT_VERSION_CODE; the base offers a cached C3 image only when its code is strictly newer than the code this
// remote reports. Selected ONLY by the platformio env (PC_REMOTE_C3_SEQ). Seq 1/2 are the private bench TEST predecessor and
// successor (codes 1 and 2, far below any future public C3 code, so a later release always supersedes them).
#if !defined(PC_REMOTE_C3_SEQ)
#error "C3 remote identity must be selected by its platformio env"
#elif PC_REMOTE_C3_SEQ == 1
#define PC_REMOTE_C3_VERSION "PC-REMOTE-C3-TEST-1"
#define PC_REMOTE_C3_VERSION_CODE 1u
#elif PC_REMOTE_C3_SEQ == 2
#define PC_REMOTE_C3_VERSION "PC-REMOTE-C3-TEST-2"
#define PC_REMOTE_C3_VERSION_CODE 2u
#elif PC_REMOTE_C3_SEQ == 3
// First PUBLIC C3 release (env xiao_c3_d3): code 3 supersedes the private bench TEST-1/TEST-2 (codes 1/2).
#define PC_REMOTE_C3_VERSION "PC-REMOTE-C3-v0.1.3"
#define PC_REMOTE_C3_VERSION_CODE 3u
#else
#error "unknown C3 remote identity"
#endif
// Board/profile binding of the C3 image (pc_rfw.h PROFILES[2]); never the S3 board string.
#define PC_REMOTE_C3_BOARD "XIAO-ESP32C3"
#define PC_REMOTE_PROFILE "R3-REMOTE-C3-D3"
