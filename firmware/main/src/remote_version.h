#pragma once
// Public REMOTE (XIAO ESP32-S3) product identity: bump both values together; the code is monotonic and independent of the
// base PC_PRODUCT_VERSION_CODE. The base offers a cached remote image only when its code is strictly newer than the code the
// remote reports at pairing. The release tool (tools/release/make_manifest.py --target remote-d3|remote-d10) requires the
// in-image marker "PC-REMOTE-VERSION:<label>\0" exactly once and the profile binding below exactly once.
#define PC_REMOTE_VERSION "PC-REMOTE-v0.1.8"
#define PC_REMOTE_VERSION_CODE 108u
