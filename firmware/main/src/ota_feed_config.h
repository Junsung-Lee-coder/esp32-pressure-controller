#pragma once
#include "pc_ota_pull.h"
#include "product_version.h"
// THE single release-feed injection point. Public repo confirmed by the project owner; no release means NoRelease, never latest.
// The optional signing field is an uncompressed SEC1 P-256 public point (130 hex).
// Public key only: NEVER paste a GitHub token, private key or device credential here.
// Version label is the integrator-owned kVersion from main.cpp. Bump this MONOTONIC code with each release;
// equal code + unequal label is an inconsistent feed (BadManifest), not an update.
namespace native3 {
static const pcota::FeedConfig kOtaFeed = {"Junsung-Lee-coder", "esp32-pressure-controller", "ota-manifest.json", "stable", ""};
static const uint32_t kOtaVersionCode = PC_PRODUCT_VERSION_CODE;
}
