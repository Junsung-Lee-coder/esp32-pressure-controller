// pc_ota_pull.h -- R322 one-shot GitHub-Releases OTA pull core (portable, host-tested; no Arduino / IDF types).
//
// ONE explicit user request = ONE run: Wi-Fi STA on -> one manifest GET (bounded redirects, exact host allowlist) ->
// validate -> "latest" (radio OFF) or stream the app image into the inactive slot through r3::OtaIo -> sha256 over the
// written bytes + SDK image validation + readback hash -> commit (select) -> radio OFF -> caller reboots once.
// Every failure: honest pc::OtaError, the partial image aborted (never committed), the socket closed, Wi-Fi OFF, no retry.
// The device never holds a GitHub token or a device secret; authenticity = TLS (CA roots compiled in by the native client)
// + optional ECDSA P-256 manifest signature against a compiled-in public key (verifier injected; mbedtls on device).
//
// Endpoint shape (docs: OTA.md):
//   manifest  https://github.com/<owner>/<repo>/releases/latest/download/<manifest>   ("latest" = newest non-draft,
//             non-prerelease release; GitHub answers 302 -> .../releases/download/<tag>/<manifest> -> 302 -> asset host)
//   app image https://github.com/<owner>/<repo>/releases/download/<tag>/<asset>       (tag + asset from the manifest)
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "pc_conn.h"
#include "pc_ota.h"
#include "pcr_crypto.h"

namespace pcota {

static const size_t MANIFEST_MAX = 2048;      // bytes; a larger body is refused (BadManifest)
static const size_t URL_MAX = 2048;           // GitHub's signed release-asset redirect URLs are ~1 KB
static const size_t HEAD_MAX = 16384;         // whole response head; github.com sends a large CSP header
static const size_t HOST_MAX = 64;
static const int MAX_HOPS = 4;                // redirects followed per GET (healthy shape uses 2)
static const int MAX_RESUMES = 3;             // 121p: base image body resumed (HTTP Range) after a mid-stream stall / close (no-total: no wall-clock total)
static const uint32_t WIFI_TIMEOUT_MS = 20000;
static const uint32_t IDLE_TIMEOUT_MS = 15000;      // no byte for this long while a response is due -> Timeout
static const uint32_t DOWNLOAD_TIMEOUT_MS = 300000; // REMOTE-cache image budget only. no-total: the MAIN app body has no wall-clock total --
                                                    // while bytes keep arriving it is not an error; it ends on IDLE_TIMEOUT_MS without a byte
static const size_t IMG_CHECK = 176;          // image header + esp_app_desc_t through idf_ver
static const size_t CHUNK = 1024;

enum { kOpenOk = 0, kOpenDns = 1, kOpenTls = 2, kOpenIo = 3 };   // Env::open results (detail of OtaError::Tls / Http)
enum { kReadEof = -1, kReadError = -2 };                          // Env::read results besides >0 bytes / 0 = nothing yet

struct FeedConfig { const char* owner; const char* repo; const char* manifest; const char* channel; const char* pubkey_hex; };
struct Firmware { const char* board; const char* profile; const char* label; uint32_t code; const char* idf; };
struct Credentials { const char* ssid; const char* psk; };

struct Manifest {
  char schema[24]; char board[24]; char profile[16]; char channel[16]; char version[24]; uint32_t code;
  char tag[48]; char asset[64]; uint32_t size; uint8_t sha256[32]; char idf[12]; uint8_t sig[64]; bool has_sig;
};

// BASE-CACHED REMOTE OTA: optional remote-firmware cache step inside the SAME one-shot Wi-Fi session. Remote images are
// published as separate per-profile manifests (same schema/keys, same tag) and verified like the base image, but stream
// into a RemoteStore sink (SD cache) instead of the inactive app slot. A remote failure never changes the base result.
// Feed origin: the official GitHub release feed. ONLY the private bench env (PC_BENCH_PRIVATE_FEED=1, its own TEST identity,
// never a release asset) substitutes the isolated LAN test host; every manifest/image/trust check below is identical.
#if defined(PC_BENCH_PRIVATE_FEED) && PC_BENCH_PRIVATE_FEED
#define PCOTA_FEED_ORIGIN "https://pressure-ota-bench.test/"
#define PCOTA_FEED_HOSTS "pressure-ota-bench.test"
#else
#define PCOTA_FEED_ORIGIN "https://github.com/"
#define PCOTA_FEED_HOSTS "github.com", "release-assets.githubusercontent.com", "objects.githubusercontent.com"
#endif
static const int REMOTE_MAX = 3;   // D3, D10 (XIAO ESP32-S3) and C3 D3 (XIAO ESP32-C3)
struct RemoteTarget {
  const char* manifest;        // release manifest file name, e.g. "remote-xiao-d3.json"
  const char* board; const char* profile; const char* idf;
  uint16_t chip;               // image header chip id (ESP32-S3 = 9)
  uint32_t slot;               // largest image the remote's app slot accepts
  const char* marker_prefix;   // "PC-REMOTE-VERSION:" -> "<prefix><version>\0" exactly once
  const char* binding;         // exact board/profile binding string, exactly once (NUL included)
};
struct RemoteOutcome { pc::RfwFetch state; pc::OtaError err; uint16_t http_status; uint32_t code; char ver[24]; };
struct Manifest;
class RemoteStore {
 public:
  virtual ~RemoteStore() {}
  virtual bool present() = 0;                                        // storage usable (SD card mounted)
  virtual bool cached(int i, uint32_t* code, uint8_t sha[32]) = 0;   // a valid, SHA-reverified cached image for target i
  virtual r3::OtaIo* sink(int i, const Manifest& m) = 0;             // writer for that image (metadata bound to m), or null
};
struct RemoteJob { const RemoteTarget* targets; int count; RemoteStore* store; };

// timeout-after206 (OBSERVATION ONLY, no policy): where / when the base pull ended. Numbers only (no host, path, query or credential).
// site = the code location of the LATEST Timeout of the run (remote step included); end = how the base image body ended.
// no-total: sites 2 / 3 / 5 / 6 and ends 3 / 6 belonged to the removed main-body wall-clock deadline; their numbers are kept (decoders
// stay valid) and are never produced.  Site 8 = the remote-cache image's absolute DOWNLOAD_TIMEOUT_MS (unchanged bound).
enum { kSiteNone = 0, kSiteReadIdle = 1, kSiteReadDeadline = 2, kSiteGetDue = 3, kSiteHeadIdle = 4, kSiteHeadDue = 5, kSiteLoopDeadline = 6, kSiteWifi = 7,
       kSiteRemoteDeadline = 8 };
enum { kEndNotReached = 0, kEndComplete = 1, kEndResumesSpent = 2, kEndDeadlineAtResume = 3, kEndResumeGet = 4, kEndCancelled = 5,
       kEndLoopDeadline = 6, kEndOther = 7, kEndResumeRefused = 8 };   // 8: a resume 206 refused (Content-Range / Content-Length)
struct PullDiag {
  uint8_t end, site, resumes;
  uint32_t wifi_ms, remote_ms, pre_ms;   // association; remote step; run start -> base body start (after the image head + flash.begin)
  uint32_t body_ms, idle_ms, gap_ms, reads;   // body start -> end; since the last body byte at the end; largest inter-read gap; reads > 0
  uint32_t at[MAX_RESUMES], t[MAX_RESUMES];   // per resume: stream offset, body-relative ms when it began
};
struct Outcome {
  pc::OtaPhase result; pc::OtaError err; uint8_t detail; uint16_t http_status; bool reboot; uint32_t written; char new_ver[24];
  uint8_t remote_count; RemoteOutcome remote[REMOTE_MAX];   // zero = remote step not run
  PullDiag diag;                                            // timeout-after206: observation only
};
// One UI summary over all targets: Error > Updated > Cached > NoAsset > NoStorage > NotRun.
inline pc::RfwFetch summarize(const Outcome& o) {
  static const pc::RfwFetch order[] = { pc::RfwFetch::Error, pc::RfwFetch::Updated, pc::RfwFetch::Cached, pc::RfwFetch::NoAsset, pc::RfwFetch::NoStorage };
  for (size_t k = 0; k < sizeof order / sizeof order[0]; ++k)
    for (int i = 0; i < o.remote_count && i < REMOTE_MAX; ++i) if (o.remote[i].state == order[k]) return order[k];
  return pc::RfwFetch::NotRun;
}

// The native side: Wi-Fi station lifetime, one HTTPS GET at a time, a clock, cancellation and progress publication.
class Env {
 public:
  virtual ~Env() {}
  virtual bool wifiBegin(const char* ssid, const char* psk) = 0;   // start association (non-blocking)
  virtual int wifiPoll() = 0;                                      // 0 pending, 1 connected with IP, -1 failed
  virtual void wifiEnd() = 0;                                      // disconnect + Wi-Fi OFF
  virtual int open(const char* host, const char* path, uint32_t from) = 0;   // DNS + TLS (CA + hostname verified) + send GET; kOpen*;
                                                                            // from > 0 (121p resume): the GET also carries Range: bytes=<from>-
  virtual int read(uint8_t* buf, size_t cap) = 0;                  // >0 bytes, 0 nothing yet, kReadEof, kReadError
  virtual void close() = 0;                                        // idempotent
  virtual uint32_t now() = 0;
  virtual void idle() = 0;                                         // yield a little (native: vTaskDelay + heartbeat)
  virtual bool cancelled() = 0;                                    // user cancel / any STOP since the request
  virtual void progress(pc::OtaPhase phase, uint8_t pct) = 0;
};

class SigVerifier {
 public:
  virtual ~SigVerifier() {}
  // ECDSA P-256 over SHA-256(msg); pub = uncompressed point 04||X||Y; sig = r||s (32+32 bytes, big endian)
  virtual bool verify(const uint8_t pub[65], const uint8_t* msg, size_t n, const uint8_t sig[64]) = 0;
};

namespace detail {
inline bool alnum(char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'); }
inline bool inSet(char c, const char* extra) { if (alnum(c)) return true; for (; *extra; ++extra) if (*extra == c) return true; return false; }
inline bool token(const char* s, size_t maxlen, const char* extra) {
  if (!s || !*s) return false;
  for (size_t n = 0; s[n]; ++n) if (n >= maxlen || !inSet(s[n], extra)) return false;
  return true;
}
inline bool lowerToken(const char* s, size_t maxlen) {
  if (!s || !*s) return false;
  for (size_t n = 0; s[n]; ++n) { const char c = s[n]; if (n >= maxlen || !((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-')) return false; }
  return true;
}
inline bool endsWith(const char* s, const char* suf) { const size_t a = strlen(s), b = strlen(suf); return a >= b && !memcmp(s + a - b, suf, b); }
inline int nib(char c) { if (c >= '0' && c <= '9') return c - '0'; if (c >= 'a' && c <= 'f') return c - 'a' + 10; if (c >= 'A' && c <= 'F') return c - 'A' + 10; return -1; }
inline bool unhex(const char* s, size_t chars, uint8_t* out) {
  for (size_t i = 0; i < chars / 2; ++i) { const int h = nib(s[2 * i]), l = nib(s[2 * i + 1]); if (h < 0 || l < 0) return false; out[i] = (uint8_t)(h << 4 | l); }
  return true;
}
inline bool put(char* out, size_t cap, size_t* pos, const char* s) {
  const size_t n = strlen(s); if (*pos + n + 1 > cap) return false; memcpy(out + *pos, s, n); *pos += n; out[*pos] = 0; return true;
}
inline bool putU(char* out, size_t cap, size_t* pos, uint32_t v) {
  char t[11]; int i = 10; t[i] = 0; do { t[--i] = (char)('0' + v % 10); v /= 10; } while (v); return put(out, cap, pos, t + i);
}
inline bool tagOk(const char* s) { return token(s, 47, "._-") && s[0] != '.'; }
inline bool assetOk(const char* s) { return token(s, 63, "._-") && s[0] != '.' && endsWith(s, ".bin"); }
inline char lower(char c) { return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c; }
inline void ws(const char* t, size_t len, size_t* k) { while (*k < len && (t[*k] == ' ' || t[*k] == '\t' || t[*k] == '\r' || t[*k] == '\n')) ++*k; }
// Streaming exact-count matcher for a NUL-terminated pattern INCLUDING its NUL (the base binding rule).
struct Count {
  const char* pat; size_t len, at; unsigned n;
  void reset(const char* p) { pat = p; len = strlen(p) + 1; at = 0; n = 0; }
  void feed(const uint8_t* b, size_t k) {
    for (size_t i = 0; i < k; ++i) {
      if (b[i] == uint8_t(pat[at])) { if (++at == len) { ++n; at = 0; } }
      else at = b[i] == uint8_t(pat[0]) ? 1 : 0;
    }
  }
  unsigned found() const { return n; }
};
}  // namespace detail

inline bool feedConfigured(const FeedConfig& c) {
  if (!detail::token(c.owner, 39, "-") || !detail::token(c.repo, 100, "._-") || !strcmp(c.repo, ".") || !strcmp(c.repo, "..")) return false;
  if (!detail::token(c.manifest, 63, "._-") || c.manifest[0] == '.' || !detail::endsWith(c.manifest, ".json")) return false;
  if (!detail::lowerToken(c.channel, 15)) return false;
  if (!c.pubkey_hex) return false;
  if (*c.pubkey_hex) { uint8_t k[65]; if (strlen(c.pubkey_hex) != 130 || c.pubkey_hex[0] != '0' || c.pubkey_hex[1] != '4' || !detail::unhex(c.pubkey_hex, 130, k)) return false; }
  return true;
}
inline bool latestManifestUrl(const FeedConfig& c, char* out, size_t cap) {
  if (!out || !cap) return false;
  out[0] = 0;
  if (!feedConfigured(c)) return false;
  size_t p = 0;
  const bool ok = detail::put(out, cap, &p, PCOTA_FEED_ORIGIN) && detail::put(out, cap, &p, c.owner) && detail::put(out, cap, &p, "/") &&
                  detail::put(out, cap, &p, c.repo) && detail::put(out, cap, &p, "/releases/latest/download/") && detail::put(out, cap, &p, c.manifest);
  if (!ok) out[0] = 0;
  return ok;
}
// Tagged release file, e.g. a remote manifest of the SAME release as the base manifest (no second "latest" lookup).
inline bool taggedManifestUrl(const FeedConfig& c, const char* tag, const char* name, char* out, size_t cap) {
  if (!out || !cap) return false;
  out[0] = 0;
  if (!feedConfigured(c) || !detail::tagOk(tag) || !name || !detail::token(name, 63, "._-") || name[0] == '.' || !detail::endsWith(name, ".json")) return false;
  size_t p = 0;
  const bool ok = detail::put(out, cap, &p, PCOTA_FEED_ORIGIN) && detail::put(out, cap, &p, c.owner) && detail::put(out, cap, &p, "/") &&
                  detail::put(out, cap, &p, c.repo) && detail::put(out, cap, &p, "/releases/download/") && detail::put(out, cap, &p, tag) &&
                  detail::put(out, cap, &p, "/") && detail::put(out, cap, &p, name);
  if (!ok) out[0] = 0;
  return ok;
}
inline bool assetUrl(const FeedConfig& c, const char* tag, const char* asset, char* out, size_t cap) {
  if (!out || !cap) return false;
  out[0] = 0;
  if (!feedConfigured(c) || !detail::tagOk(tag) || !detail::assetOk(asset)) return false;
  size_t p = 0;
  const bool ok = detail::put(out, cap, &p, PCOTA_FEED_ORIGIN) && detail::put(out, cap, &p, c.owner) && detail::put(out, cap, &p, "/") &&
                  detail::put(out, cap, &p, c.repo) && detail::put(out, cap, &p, "/releases/download/") && detail::put(out, cap, &p, tag) &&
                  detail::put(out, cap, &p, "/") && detail::put(out, cap, &p, asset);
  if (!ok) out[0] = 0;
  return ok;
}
// "https://<host>/<path>" only: lowercase DNS host, no port, no userinfo, printable path.
inline bool splitHttpsUrl(const char* url, char* host, size_t hcap, const char** path) {
  if (!url || !host || !hcap || !path || strncmp(url, "https://", 8)) return false;
  const char* h = url + 8; size_t n = 0;
  while (h[n] && h[n] != '/') {
    const char c = h[n];
    if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '-')) return false;
    if (++n >= hcap) return false;
  }
  if (!n || h[n] != '/') return false;
  for (const char* q = h + n; *q; ++q) if ((unsigned char)*q <= 0x20 || (unsigned char)*q >= 0x7f) return false;
  memcpy(host, h, n); host[n] = 0; *path = h + n; return true;
}
// Exact allowlist: the release page host and GitHub's release-asset download hosts. Nothing else is ever contacted.
inline bool hostAllowed(const char* host) {
  static const char* const kAllow[] = { PCOTA_FEED_HOSTS };
  if (!host) return false;
  for (size_t i = 0; i < sizeof kAllow / sizeof kAllow[0]; ++i) if (!strcmp(host, kAllow[i])) return true;
  return false;
}

// Incremental HTTP/1.x response-head parser (CRLF only). Keeps status, Content-Length, Location, Transfer-Encoding presence.
class HttpHead {
 public:
  enum Res { More, Done, Bad };
  HttpHead() { reset(); }
  void reset() {
    st_ = Status; total_ = 0; ln_ = 0; status_ = 0; have_len_ = false; len_ = 0; chunked_ = false; loc_n_ = 0; loc_[0] = 0;
    have_loc_ = false; cr_ = false; field_ = None; num_ = 0; nd_ = 0; trail_ = false; have_cr_ = false; crv_n_ = 0; crv_[0] = 0;
  }
  Res feed(uint8_t c) {
    if (st_ == Finished) return Done;
    if (st_ == Failed) return Bad;
    if (++total_ > HEAD_MAX) return fail();
    if (cr_) { cr_ = false; if (c != '\n') return fail(); return endLine(); }
    if (c == '\r') { cr_ = true; return More; }
    if (c == '\n') return fail();
    switch (st_) {
      case Status: if (ln_ >= sizeof line_ - 1) return fail(); line_[ln_++] = (char)c; return More;
      case Name:
        if (c == ':') { if (!ln_) return fail(); line_[ln_ < sizeof line_ ? ln_ : sizeof line_ - 1] = 0; return pickField(); }
        if (ln_ < sizeof line_ - 1) line_[ln_++] = detail::lower((char)c); else ln_ = sizeof line_;   // over-long: never one of ours
        return More;
      case Ws: if (c == ' ' || c == '\t') return More; st_ = Value; return value(c);
      case Value: return value(c);
      default: return fail();
    }
  }
  int status() const { return status_; }
  bool hasLength() const { return have_len_; }
  uint32_t length() const { return len_; }
  const char* location() const { return loc_; }
  bool chunked() const { return chunked_; }
  bool range(uint32_t* a, uint32_t* b, uint32_t* c) const { if (!have_cr_) return false; *a = rng_[0]; *b = rng_[1]; *c = rng_[2]; return true; }   // 121p

 private:
  enum St { Status, Name, Ws, Value, Finished, Failed };
  enum Field { None, Length, Location, Encoding, ContentRange };
  Res fail() { st_ = Failed; return Bad; }
  Res pickField() {
    field_ = None;
    if (ln_ < sizeof line_) {
      if (!strcmp(line_, "content-length")) field_ = Length;
      else if (!strcmp(line_, "location")) field_ = Location;
      else if (!strcmp(line_, "transfer-encoding")) field_ = Encoding;
      else if (!strcmp(line_, "content-range")) field_ = ContentRange;
    }
    num_ = 0; nd_ = 0; trail_ = false;
    if (field_ == Location) { if (have_loc_) return fail(); loc_n_ = 0; loc_[0] = 0; }
    if (field_ == ContentRange) { if (have_cr_) return fail(); crv_n_ = 0; crv_[0] = 0; }
    st_ = Ws; return More;
  }
  Res value(uint8_t c) {
    switch (field_) {
      case Length:
        if (c == ' ' || c == '\t') { if (nd_) trail_ = true; return More; }
        if (trail_ || c < '0' || c > '9' || nd_ >= 10) return fail();
        num_ = num_ * 10 + (uint64_t)(c - '0'); ++nd_;
        if (num_ > 0xFFFFFFFFull) return fail();
        return More;
      case Location: if (loc_n_ >= URL_MAX - 1) return fail(); loc_[loc_n_++] = (char)c; loc_[loc_n_] = 0; return More;
      case Encoding: chunked_ = true; return More;
      case ContentRange: if (crv_n_ >= sizeof crv_ - 1) return fail(); crv_[crv_n_++] = (char)c; crv_[crv_n_] = 0; return More;
      default: return More;
    }
  }
  Res endLine() {
    switch (st_) {
      case Status: {
        line_[ln_] = 0;
        if (ln_ < 12 || (strncmp(line_, "HTTP/1.1 ", 9) && strncmp(line_, "HTTP/1.0 ", 9))) return fail();
        for (int i = 9; i < 12; ++i) if (line_[i] < '0' || line_[i] > '9') return fail();
        if (ln_ > 12 && line_[12] != ' ') return fail();
        status_ = (line_[9] - '0') * 100 + (line_[10] - '0') * 10 + (line_[11] - '0');
        st_ = Name; ln_ = 0; return More;
      }
      case Name:
        if (ln_ == 0) { st_ = Finished; return Done; }   // the empty line ends the head
        return fail();                                    // a header line without ':'
      case Ws: case Value:
        if (field_ == Length) {
          if (!nd_) return fail();
          const uint32_t v = (uint32_t)num_;
          if (have_len_ && v != len_) return fail();
          have_len_ = true; len_ = v;
        } else if (field_ == Location) {
          while (loc_n_ && (loc_[loc_n_ - 1] == ' ' || loc_[loc_n_ - 1] == '\t')) loc_[--loc_n_] = 0;
          have_loc_ = true;
        } else if (field_ == ContentRange) {
          while (crv_n_ && (crv_[crv_n_ - 1] == ' ' || crv_[crv_n_ - 1] == '\t')) crv_[--crv_n_] = 0;
          if (!parseRange()) return fail();
          have_cr_ = true;
        }
        st_ = Name; ln_ = 0; field_ = None; return More;
      default: return fail();
    }
  }
  bool parseRange() {   // exactly "bytes A-B/C" with A <= B < C, each 1..10 decimal digits fitting 32 bits
    const char* s = crv_; if (strncmp(s, "bytes ", 6)) return false; s += 6;
    const char sep[3] = {'-', '/', 0};
    for (int k = 0; k < 3; ++k) { uint64_t v = 0; int d = 0; while (*s >= '0' && *s <= '9') { v = v * 10 + (uint64_t)(*s++ - '0'); if (++d > 10 || v > 0xFFFFFFFFull) return false; }
      if (!d || *s != sep[k]) return false; if (k < 2) ++s; rng_[k] = (uint32_t)v; }
    return rng_[0] <= rng_[1] && rng_[1] < rng_[2];
  }
  St st_; size_t total_, ln_; int status_; bool have_len_; uint32_t len_; bool chunked_; size_t loc_n_; bool have_loc_; bool cr_;
  Field field_; uint64_t num_; int nd_; bool trail_; char line_[64]; char loc_[URL_MAX];
  bool have_cr_; size_t crv_n_; char crv_[48]; uint32_t rng_[3] = {0, 0, 0};
};

// Strict flat JSON object: string values (printable ASCII, no escapes) and unsigned decimal integers only;
// every key known, none duplicated, all required present. Anything else is BadManifest.
inline pc::OtaError parseManifest(const char* s, size_t n, Manifest& m) {
  memset(&m, 0, sizeof m);
  const pc::OtaError bad = pc::OtaError::BadManifest;
  if (!s || n == 0 || n > MANIFEST_MAX) return bad;
  enum { kSchema, kBoard, kProfile, kChannel, kVersion, kCode, kTag, kAsset, kSize, kSha, kIdf, kSig, kKeys };
  static const char* const names[kKeys] = { "schema", "board", "profile", "channel", "version", "version_code", "tag", "asset", "size", "sha256", "idf", "sig" };
  static const bool numeric[kKeys] = { false, false, false, false, false, true, false, false, true, false, false, false };
  uint32_t seen = 0; size_t i = 0;
  detail::ws(s, n, &i);
  if (i >= n || s[i] != '{') return bad;
  ++i;
  for (;;) {
    detail::ws(s, n, &i);
    if (i >= n || s[i] != '"') return bad;
    ++i; char key[16]; size_t kn = 0;
    while (i < n && s[i] != '"') { const char c = s[i]; if (kn >= sizeof key - 1 || !((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_')) return bad; key[kn++] = c; ++i; }
    if (i >= n) return bad;
    key[kn] = 0; ++i;
    int k = -1; for (int j = 0; j < kKeys; ++j) if (!strcmp(key, names[j])) k = j;
    if (k < 0 || (seen & (1u << k))) return bad;
    seen |= 1u << k;
    detail::ws(s, n, &i);
    if (i >= n || s[i] != ':') return bad;
    ++i; detail::ws(s, n, &i);
    if (i >= n) return bad;
    char val[160]; size_t vn = 0; uint64_t num = 0; val[0] = 0;
    if (numeric[k]) {
      if (s[i] < '0' || s[i] > '9') return bad;
      if (s[i] == '0' && i + 1 < n && s[i + 1] >= '0' && s[i + 1] <= '9') return bad;   // no leading zeros
      while (i < n && s[i] >= '0' && s[i] <= '9') { num = num * 10 + (uint64_t)(s[i] - '0'); if (num > 0xFFFFFFFFull) return bad; ++i; }
    } else {
      if (s[i] != '"') return bad;
      ++i;
      while (i < n && s[i] != '"') { const unsigned char c = (unsigned char)s[i]; if (c < 0x20 || c > 0x7e || c == '\\' || vn >= sizeof val - 1) return bad; val[vn++] = (char)c; ++i; }
      if (i >= n) return bad;
      ++i; val[vn] = 0;
    }
    switch (k) {
      case kSchema: if (strcmp(val, "pc-ota-manifest/1")) return bad; memcpy(m.schema, val, vn + 1); break;
      case kBoard: if (!detail::token(val, sizeof m.board - 1, "._-")) return bad; memcpy(m.board, val, vn + 1); break;
      case kProfile: if (!detail::token(val, sizeof m.profile - 1, "._-")) return bad; memcpy(m.profile, val, vn + 1); break;
      case kChannel: if (!detail::lowerToken(val, sizeof m.channel - 1)) return bad; memcpy(m.channel, val, vn + 1); break;
      case kVersion: if (!detail::token(val, sizeof m.version - 1, "._-")) return bad; memcpy(m.version, val, vn + 1); break;
      case kCode: if (num == 0) return bad; m.code = (uint32_t)num; break;
      case kTag: if (!detail::tagOk(val)) return bad; memcpy(m.tag, val, vn + 1); break;
      case kAsset: if (!detail::assetOk(val)) return bad; memcpy(m.asset, val, vn + 1); break;
      case kSize: m.size = (uint32_t)num; break;
      case kSha: if (vn != 64 || !detail::unhex(val, 64, m.sha256)) return bad; break;
      case kIdf: if (!detail::token(val, sizeof m.idf - 1, ".")) return bad; memcpy(m.idf, val, vn + 1); break;
      case kSig: if (vn != 128 || !detail::unhex(val, 128, m.sig)) return bad; m.has_sig = true; break;
      default: return bad;
    }
    detail::ws(s, n, &i);
    if (i >= n) return bad;
    if (s[i] == ',') { ++i; continue; }
    if (s[i] != '}') return bad;
    ++i; break;
  }
  detail::ws(s, n, &i);
  if (i != n) return bad;
  const uint32_t required = (1u << kKeys) - 1u - (1u << kSig);
  if ((seen & required) != required) return bad;
  return pc::OtaError::None;
}

// Canonical signed message (v1). The release tool (tools/release/make_manifest.py) builds the identical bytes.
inline size_t signingMessage(const Manifest& m, char* out, size_t cap) {
  if (!out || !cap) return 0;
  static const char* hx = "0123456789abcdef";
  char sha[65]; for (int i = 0; i < 32; ++i) { sha[2 * i] = hx[m.sha256[i] >> 4]; sha[2 * i + 1] = hx[m.sha256[i] & 15]; } sha[64] = 0;
  size_t p = 0; out[0] = 0;
  const bool ok = detail::put(out, cap, &p, "pc-ota-manifest/1\nboard=") && detail::put(out, cap, &p, m.board) &&
    detail::put(out, cap, &p, "\nprofile=") && detail::put(out, cap, &p, m.profile) && detail::put(out, cap, &p, "\nchannel=") && detail::put(out, cap, &p, m.channel) &&
    detail::put(out, cap, &p, "\nversion=") && detail::put(out, cap, &p, m.version) && detail::put(out, cap, &p, "\nversion_code=") && detail::putU(out, cap, &p, m.code) &&
    detail::put(out, cap, &p, "\ntag=") && detail::put(out, cap, &p, m.tag) && detail::put(out, cap, &p, "\nasset=") && detail::put(out, cap, &p, m.asset) &&
    detail::put(out, cap, &p, "\nsize=") && detail::putU(out, cap, &p, m.size) && detail::put(out, cap, &p, "\nsha256=") && detail::put(out, cap, &p, sha) &&
    detail::put(out, cap, &p, "\nidf=") && detail::put(out, cap, &p, m.idf) && detail::put(out, cap, &p, "\n");
  if (!ok) { out[0] = 0; return 0; }
  return p;
}

// Early app-image identity on the first IMG_CHECK bytes (before anything is written): ESP image magic, chip id ESP32,
// esp_app_desc_t magic right after the first segment header (an APP image, not a merged/bootloader image), and the
// idf_ver family. SDK validation, the exact chip/idf checks and the in-image R3 binding still run in r3::OtaIo::finish().
inline bool appImageHeaderOk(const uint8_t* h, size_t n, const char* idf, uint16_t chip = 0) {
  if (!h || n < IMG_CHECK || !idf) return false;
  if (h[0] != 0xE9 || h[12] != uint8_t(chip & 0xff) || h[13] != uint8_t(chip >> 8)) return false;
  if (!(h[32] == 0x32 && h[33] == 0x54 && h[34] == 0xCD && h[35] == 0xAB)) return false;
  const size_t L = strlen(idf);
  if (!L || L >= 32 || memcmp(h + 144, idf, L)) return false;
  return h[144 + L] == 0 || h[144 + L] == '-';
}

// The one-shot runner. Large buffers live in the object: the firmware keeps ONE static instance (not on a task stack).
class Runner {
 public:
  Outcome run(Env& env, r3::OtaIo& flash, const FeedConfig& cfg, const Firmware& fw, const Credentials& cr, SigVerifier* sig,
              const RemoteJob* job = nullptr) {
    env_ = &env; flash_ = &flash; wifi_ = false; sock_ = false; begun_ = false; committed_ = false; pend_off_ = pend_len_ = 0;
    phase_ = pc::OtaPhase::Off; last_pct_ = 255;
    memset(&out_, 0, sizeof out_); out_.result = pc::OtaPhase::ResultError; out_.err = pc::OtaError::Internal;
    run_t0_ = env.now(); body_on_ = false; site_ = kSiteNone;   // timeout-after206 diag
    if (!fw.board || !fw.profile || !fw.label || !fw.idf || fw.code == 0 || !feedConfigured(cfg)) return fail(pc::OtaError::NoFeedConfigured);
    if (!cr.ssid || !cr.psk) return fail(pc::OtaError::NoCredentials);
    { const size_t a = strlen(cr.ssid), b = strlen(cr.psk); if (a < 1 || a > 32 || b < 8 || b > 63) return fail(pc::OtaError::NoCredentials); }
    if (env.cancelled()) return fail(pc::OtaError::Cancelled);

    // 1. station up (bounded)
    phase(pc::OtaPhase::Connecting, 0);
    wifi_ = true;
    if (!env.wifiBegin(cr.ssid, cr.psk)) return fail(pc::OtaError::WifiConnect);
    for (const uint32_t t0 = env.now();;) {
      const int w = env.wifiPoll();
      if (w > 0) { out_.diag.wifi_ms = env.now() - run_t0_; break; }
      if (w < 0) return fail(pc::OtaError::WifiConnect);
      if (env.cancelled()) return fail(pc::OtaError::Cancelled);
      if (env.now() - t0 >= WIFI_TIMEOUT_MS) { site_ = kSiteWifi; return fail(pc::OtaError::Timeout); }
      env.idle();
    }

    // 2. manifest
    phase(pc::OtaPhase::Checking, 0);
    if (!latestManifestUrl(cfg, url_, sizeof url_)) return fail(pc::OtaError::NoFeedConfigured);
    pc::OtaError e = get();
    if (e != pc::OtaError::None) return fail(e);
    if (head_.chunked() || !head_.hasLength() || head_.length() > MANIFEST_MAX || head_.length() == 0) return fail(pc::OtaError::BadManifest);
    const uint32_t mlen = head_.length();
    for (uint32_t have = 0; have < mlen;) {
      const int r = readSome((uint8_t*)body_ + have, mlen - have);
      if (r < 0) return fail(r == -1 ? pc::OtaError::Truncated : last_err_);
      have += (uint32_t)r;
    }
    closeSock();
    body_[mlen] = 0;
    Manifest& m = mf_;
    if ((e = parseManifest(body_, mlen, m)) != pc::OtaError::None) return fail(e);
    memcpy(out_.new_ver, m.version, sizeof out_.new_ver);
    if (strcmp(m.board, fw.board) || strcmp(m.profile, fw.profile)) return fail(pc::OtaError::WrongBoard);
    if (strcmp(m.channel, cfg.channel)) return fail(pc::OtaError::WrongChannel);
    if (strcmp(m.idf, fw.idf)) return fail(pc::OtaError::BadManifest);
    if (m.size == 0 || m.size > r3::SLOT_SIZE || m.size < IMG_CHECK) return fail(pc::OtaError::Size);
    if (cfg.pubkey_hex[0]) {   // the signature gate sits BEFORE the version decision: no unauthenticated "latest"
      uint8_t pub[65];
      if (!m.has_sig || !sig || !detail::unhex(cfg.pubkey_hex, 130, pub)) return fail(pc::OtaError::Signature);
      const size_t n = signingMessage(m, msg_, sizeof msg_);
      if (!n || !sig->verify(pub, (const uint8_t*)msg_, n, m.sig)) return fail(pc::OtaError::Signature);
    }
    // 2b. BASE-CACHED REMOTE OTA: cache the remote images of the SAME release on SD before the base version decision, so
    // one Wi-Fi session serves "latest", "not newer" and "install" alike. A remote failure never changes the base result;
    // only a user cancel (shared env.cancelled()) stops the base too.
    if (job && job->targets && job->count > 0) {
      const uint16_t base_status = out_.http_status; const uint8_t base_detail = out_.detail;   // 121r: base detail too
      const uint32_t rt0 = env.now(); remoteStep(*job, cfg, sig, m); out_.diag.remote_ms = env.now() - rt0;
      out_.http_status = base_status; out_.detail = base_detail;
      if (env.cancelled()) return fail(pc::OtaError::Cancelled);
    }
    if (m.code < fw.code) return fail(pc::OtaError::NotNewer);
    if (m.code == fw.code) {
      if (strcmp(m.version, fw.label)) return fail(pc::OtaError::BadManifest);   // same code, other label: inconsistent feed
      return finish(pc::OtaPhase::ResultLatest);
    }

    // 3. image (newer)
    phase(pc::OtaPhase::Downloading, 0);
    if (!assetUrl(cfg, m.tag, m.asset, url_, sizeof url_)) return fail(pc::OtaError::BadManifest);
    if ((e = get()) != pc::OtaError::None) return fail(e);
    if (head_.chunked() || !head_.hasLength() || head_.length() != m.size) return fail(pc::OtaError::Size);
    begun_ = true;   // from here every failure aborts the inactive-slot image
    if (!flash.begin(m.size)) return fail(pc::OtaError::Flash);
    // Bind the offered public product label to the actual app bytes, not just a manifest claim.
    char binding[48]="PC-PRODUCT-VERSION:";size_t bp=strlen(binding);memcpy(binding+bp,m.version,strlen(m.version)+1);
    const size_t binding_len=bp+strlen(m.version)+1;size_t matched=0;unsigned found=0;
    auto bindBytes=[&](const uint8_t* b,size_t n){for(size_t i=0;i<n;++i){
      if(b[i]==uint8_t(binding[matched])){if(++matched==binding_len){++found;matched=0;}}
      else matched=b[i]==uint8_t(binding[0])?1:0;
    }};
    pcr::Sha256 hs; uint32_t written = 0, hdr = 0; const uint32_t t0 = env.now(); int resumes = 0;
    body_on_ = true; body_t0_ = last_byte_ = t0; out_.diag.pre_ms = t0 - run_t0_;   // timeout-after206 diag
    while (written < m.size) {   // no-total: no wall-clock total; only a byte-less IDLE_TIMEOUT_MS wait, EOF or a refusal ends the body
      const bool in_hdr = hdr < IMG_CHECK;
      uint8_t* dst = in_hdr ? hdr_ + hdr : chunk_;
      size_t want = in_hdr ? IMG_CHECK - hdr : CHUNK;
      const uint32_t left = m.size - (in_hdr ? hdr : written);
      if (want > left) want = left;
      const int r = readSome(dst, want);   // >0 only for new body bytes of THIS stream at the committed offset
      if (r < 0) {
        const pc::OtaError why = r == -1 ? pc::OtaError::Truncated : last_err_;
        // 121p: a stalled or closed body stream is resumed on a FRESH connection at the exact stream offset (Range), through the same
        // allowlisted redirect chain; only 206 with Content-Range "pos-(size-1)/size" and Content-Length size-pos continues the SAME
        // hash, binding search and flash stream.  Bounded by MAX_RESUMES (never refilled by progress); never after a cancel.  no-total:
        // no wall-clock term here or in the resume GET (its opens keep the native SDK bounds, its head the per-wait IDLE_TIMEOUT_MS).
        const uint32_t pos = in_hdr ? hdr : written;
        if (why == pc::OtaError::Cancelled || resumes >= MAX_RESUMES) {
          out_.diag.end = why == pc::OtaError::Cancelled ? kEndCancelled : kEndResumesSpent;
          return fail(why);
        }
        ++resumes; closeSock();
        out_.diag.resumes = (uint8_t)resumes; out_.diag.at[resumes - 1] = pos; out_.diag.t[resumes - 1] = env.now() - t0;   // diag
        if (!assetUrl(cfg, m.tag, m.asset, url_, sizeof url_)) return fail(pc::OtaError::BadManifest);
        if ((e = get(pos)) != pc::OtaError::None) { out_.diag.end = kEndResumeGet; return fail(e); }   // a failed resume GET ends the pull (no further resume)
        uint32_t ra = 0, rb = 0, rc = 0;
        // a resume answer that does not continue EXACTLY at the committed offset (overlap / retransmit / other range) or whose length
        // differs is refused: none of its bytes is hashed, written or counted, and it ends the pull (no further resume)
        if (pos && (!head_.range(&ra, &rb, &rc) || ra != pos || rb != m.size - 1 || rc != m.size)) { out_.diag.end = kEndResumeRefused; return fail(pc::OtaError::Http); }
        if (head_.chunked() || !head_.hasLength() || head_.length() != m.size - pos) { out_.diag.end = kEndResumeRefused; return fail(pc::OtaError::Size); }
        continue;
      }
      { const uint32_t nw = env.now(); if (nw - last_byte_ > out_.diag.gap_ms) out_.diag.gap_ms = nw - last_byte_; last_byte_ = nw; ++out_.diag.reads; }   // diag
      if (in_hdr) {
        hdr += (uint32_t)r;
        if (hdr < IMG_CHECK) continue;
        if (!appImageHeaderOk(hdr_, IMG_CHECK, fw.idf)) return fail(pc::OtaError::Image);
        if (!flash.write(hdr_, IMG_CHECK)) return fail(pc::OtaError::Flash);
        hs.update(hdr_, IMG_CHECK);bindBytes(hdr_,IMG_CHECK); written = IMG_CHECK;
      } else {
        if (!flash.write(chunk_, (size_t)r)) return fail(pc::OtaError::Flash);
        hs.update(chunk_, (size_t)r);bindBytes(chunk_,(size_t)r); written += (uint32_t)r;
      }
      out_.written = written;
      phase(pc::OtaPhase::Downloading, (uint8_t)((uint64_t)written * 100u / m.size));
    }
    closeSock();
    out_.diag.end = kEndComplete; out_.diag.body_ms = env.now() - t0; body_on_ = false;   // diag: the body stream is complete

    // 4. verify: sha256 over the written bytes, SDK image validation + binding, readback hash of the slot
    phase(pc::OtaPhase::Verifying, 0);
    uint8_t d[32]; hs.final(d);
    if (!pcr::ct_equal(d, m.sha256, 32)) return fail(pc::OtaError::Hash);
    if (env.cancelled()) return fail(pc::OtaError::Cancelled);
    if (found!=1 || !flash.finish()) return fail(pc::OtaError::Image);
    pcr::Sha256 rb;
    for (uint32_t off = 0; off < m.size;) {
      const size_t n = (m.size - off) < CHUNK ? (size_t)(m.size - off) : CHUNK;
      if (!flash.read(off, chunk_, n)) return fail(pc::OtaError::Flash);
      rb.update(chunk_, n); off += (uint32_t)n;
    }
    rb.final(d);
    if (!pcr::ct_equal(d, m.sha256, 32)) return fail(pc::OtaError::Hash);
    if (env.cancelled()) return fail(pc::OtaError::Cancelled);

    // 5. commit, then radio OFF; the caller performs exactly one reboot
    phase(pc::OtaPhase::Installing, 0);
    if (env.cancelled()) return fail(pc::OtaError::Cancelled);
    if (!flash.select()) return fail(env.cancelled()?pc::OtaError::Cancelled:pc::OtaError::Flash);
    committed_ = true;
    out_.reboot = true;
    return finish(pc::OtaPhase::ResultInstalled);
  }

 private:
  // ---- remote cache step (see RemoteJob) ----
  void remoteStep(const RemoteJob& job, const FeedConfig& cfg, SigVerifier* sig, const Manifest& base) {
    const int n = job.count < REMOTE_MAX ? job.count : REMOTE_MAX;
    out_.remote_count = (uint8_t)n;
    for (int i = 0; i < n; ++i) {
      RemoteOutcome& ro = out_.remote[i];
      memset(&ro, 0, sizeof ro);
      ro.state = pc::RfwFetch::Error; ro.err = pc::OtaError::Cancelled;
      if (env_->cancelled()) continue;   // later targets after a cancel: reported as cancelled, never touched
      rem_i_ = i; rem_n_ = n;
      phase(pc::OtaPhase::RemoteFetching, (uint8_t)(i * 100 / n));
      ro.err = remoteOne(job, i, cfg, sig, base, ro);
      if (ro.err != pc::OtaError::None) ro.state = pc::RfwFetch::Error;
      closeSock();
      if (rsink_) { rsink_->abort(); rsink_ = nullptr; }
    }
  }
  // Returns None with ro.state set (Updated/Cached/NoAsset/NoStorage), or the error. A begun sink is left in rsink_ for
  // the caller to abort; a committed one is cleared here.
  pc::OtaError remoteOne(const RemoteJob& job, int i, const FeedConfig& cfg, SigVerifier* sig, const Manifest& base, RemoteOutcome& ro) {
    const RemoteTarget& t = job.targets[i];
    if (!t.manifest || !t.board || !t.profile || !t.idf || !t.marker_prefix || !t.binding || t.slot < IMG_CHECK) return pc::OtaError::Internal;
    if (!job.store || !job.store->present()) { ro.state = pc::RfwFetch::NoStorage; return pc::OtaError::None; }
    if (!taggedManifestUrl(cfg, base.tag, t.manifest, url_, sizeof url_)) return pc::OtaError::BadManifest;
    pc::OtaError e = get();
    ro.http_status = out_.http_status;
    if (e == pc::OtaError::NoRelease) { ro.state = pc::RfwFetch::NoAsset; return pc::OtaError::None; }   // release has no remote assets
    if (e != pc::OtaError::None) return e;
    if (head_.chunked() || !head_.hasLength() || head_.length() > MANIFEST_MAX || head_.length() == 0) return pc::OtaError::BadManifest;
    const uint32_t mlen = head_.length();
    for (uint32_t have = 0; have < mlen;) {
      const int r = readSome((uint8_t*)body_ + have, mlen - have);
      if (r < 0) return r == -1 ? pc::OtaError::Truncated : last_err_;
      have += (uint32_t)r;
    }
    closeSock();
    body_[mlen] = 0;
    Manifest& m = rmf_;
    if ((e = parseManifest(body_, mlen, m)) != pc::OtaError::None) return e;
    memcpy(ro.ver, m.version, sizeof ro.ver); ro.code = m.code;
    if (strcmp(m.board, t.board) || strcmp(m.profile, t.profile)) return pc::OtaError::WrongBoard;
    if (strcmp(m.channel, cfg.channel)) return pc::OtaError::WrongChannel;
    if (strcmp(m.idf, t.idf) || strcmp(m.tag, base.tag)) return pc::OtaError::BadManifest;
    if (m.size < IMG_CHECK || m.size > t.slot) return pc::OtaError::Size;
    if (cfg.pubkey_hex[0]) {
      uint8_t pub[65];
      if (!m.has_sig || !sig || !detail::unhex(cfg.pubkey_hex, 130, pub)) return pc::OtaError::Signature;
      const size_t n = signingMessage(m, msg_, sizeof msg_);
      if (!n || !sig->verify(pub, (const uint8_t*)msg_, n, m.sig)) return pc::OtaError::Signature;
    }
    { uint32_t cc = 0; uint8_t cs[32];
      if (job.store->cached(i, &cc, cs) && (cc > m.code || (cc == m.code && pcr::ct_equal(cs, m.sha256, 32)))) {
        ro.state = pc::RfwFetch::Cached; return pc::OtaError::None;   // same image already verified on SD, or a newer one
      } }
    // in-image identity: "<marker_prefix><version>\0" and the exact binding, each exactly once
    char marker[64]; size_t mp = 0; marker[0] = 0;
    if (!detail::put(marker, sizeof marker, &mp, t.marker_prefix) || !detail::put(marker, sizeof marker, &mp, m.version)) return pc::OtaError::Internal;
    detail::Count mk, bd; mk.reset(marker); bd.reset(t.binding);
    if (!assetUrl(cfg, m.tag, m.asset, url_, sizeof url_)) return pc::OtaError::BadManifest;
    if ((e = get()) != pc::OtaError::None) { ro.http_status = out_.http_status; return e; }
    ro.http_status = out_.http_status;
    if (head_.chunked() || !head_.hasLength() || head_.length() != m.size) return pc::OtaError::Size;
    r3::OtaIo* sink = job.store->sink(i, m);
    if (!sink) return pc::OtaError::Storage;
    rsink_ = sink;
    if (!sink->begin(m.size)) return pc::OtaError::Storage;
    pcr::Sha256 hs; uint32_t written = 0, hdr = 0; const uint32_t t0 = env_->now();
    while (written < m.size) {
      if (env_->now() - t0 >= DOWNLOAD_TIMEOUT_MS) { site_ = kSiteRemoteDeadline; return pc::OtaError::Timeout; }   // remote cache: unchanged absolute bound
      const bool in_hdr = hdr < IMG_CHECK;
      uint8_t* dst = in_hdr ? hdr_ + hdr : chunk_;
      size_t want = in_hdr ? IMG_CHECK - hdr : CHUNK;
      const uint32_t left = m.size - (in_hdr ? hdr : written);
      if (want > left) want = left;
      const int r = readSome(dst, want);
      if (r < 0) return r == -1 ? pc::OtaError::Truncated : last_err_;
      const uint8_t* src = dst; size_t len = (size_t)r;
      if (in_hdr) {
        hdr += (uint32_t)r;
        if (hdr < IMG_CHECK) continue;
        if (!appImageHeaderOk(hdr_, IMG_CHECK, t.idf, t.chip)) return pc::OtaError::Image;
        src = hdr_; len = IMG_CHECK;
      }
      if (!sink->write(src, len)) return pc::OtaError::Storage;
      hs.update(src, len); mk.feed(src, len); bd.feed(src, len); written += (uint32_t)len;
      phase(pc::OtaPhase::RemoteFetching, (uint8_t)((rem_i_ * 100u + (uint32_t)((uint64_t)written * 100u / m.size)) / (uint32_t)rem_n_));
    }
    closeSock();
    uint8_t d[32]; hs.final(d);
    if (!pcr::ct_equal(d, m.sha256, 32)) return pc::OtaError::Hash;
    if (mk.found() != 1 || bd.found() != 1) return pc::OtaError::Image;
    if (env_->cancelled()) return pc::OtaError::Cancelled;
    if (!sink->finish()) return pc::OtaError::Storage;
    pcr::Sha256 rb;   // read the cached bytes back before publishing them
    for (uint32_t off = 0; off < m.size;) {
      const size_t n = (m.size - off) < CHUNK ? (size_t)(m.size - off) : CHUNK;
      if (!sink->read(off, chunk_, n)) return pc::OtaError::Storage;
      rb.update(chunk_, n); off += (uint32_t)n;
    }
    rb.final(d);
    if (!pcr::ct_equal(d, m.sha256, 32)) return pc::OtaError::Hash;
    if (!sink->select()) { rsink_ = nullptr; return pc::OtaError::Storage; }   // publish refused: the store already rolled back
    rsink_ = nullptr;
    ro.state = pc::RfwFetch::Updated;
    return pc::OtaError::None;
  }
  void phase(pc::OtaPhase p, uint8_t pct) {
    if (p == phase_ && pct == last_pct_) return;
    phase_ = p; last_pct_ = pct; env_->progress(p, pct);
  }
  void closeSock() { if (sock_) { env_->close(); sock_ = false; } pend_off_ = pend_len_ = 0; }
  void shutdown() {
    closeSock();
    if (begun_ && !committed_) { flash_->abort(); begun_ = false; }
    if (wifi_) { env_->wifiEnd(); wifi_ = false; }
  }
  Outcome finish(pc::OtaPhase result) {
    out_.diag.site = site_;
    shutdown();
    out_.result = result; out_.err = pc::OtaError::None;
    if (result != pc::OtaPhase::ResultInstalled) out_.reboot = false;
    return out_;
  }
  Outcome fail(pc::OtaError e) {
    if (body_on_) {   // diag, measured BEFORE the teardown
      const uint32_t nw = env_->now(); out_.diag.body_ms = nw - body_t0_; out_.diag.idle_ms = nw - last_byte_;
      if (out_.diag.end == kEndNotReached) out_.diag.end = kEndOther;
      body_on_ = false;
    }
    out_.diag.site = site_;
    shutdown();
    out_.result = pc::OtaPhase::ResultError; out_.err = e; out_.reboot = false;
    return out_;
  }
  // >0 bytes; -1 = EOF / broken connection (Truncated); -2 = last_err_ (Timeout / Cancelled)
  int readSome(uint8_t* dst, size_t cap) {   // no-total: per-wait idle bound only (restarted on every call, i.e. after every received byte run)
    if (pend_len_) {
      const size_t n = pend_len_ < cap ? pend_len_ : cap;
      memmove(dst, chunk_ + pend_off_, n); pend_off_ += n; pend_len_ -= n; return (int)n;
    }
    for (const uint32_t t0 = env_->now();;) {
      if (env_->cancelled()) { last_err_ = pc::OtaError::Cancelled; return -2; }
      const int r = env_->read(dst, cap);
      if (r > 0) return r;
      if (r < 0) return -1;
      if (env_->now() - t0 >= IDLE_TIMEOUT_MS) { site_ = kSiteReadIdle; last_err_ = pc::OtaError::Timeout; return -2; }
      env_->idle();
    }
  }
  // GET url_ following allowlisted redirects; on None the socket is open with head_ parsed and any body prefix buffered.
  pc::OtaError get(uint32_t from = 0) {   // 121p: from > 0 = a ranged (resume) GET, answered only by 206; bounded by MAX_HOPS, the native
    // open bounds and the per-wait IDLE_TIMEOUT_MS of the head (no-total: no wall-clock term)
    for (int hop = 0; hop <= MAX_HOPS; ++hop) {
      const char* path = nullptr;
      if (!splitHttpsUrl(url_, host_, sizeof host_, &path) || !hostAllowed(host_)) return hop ? pc::OtaError::Redirect : pc::OtaError::Internal;
      if (env_->cancelled()) return pc::OtaError::Cancelled;
      sock_ = true;   // close() after every open attempt releases the native client either way
      const int o = env_->open(host_, path, from);
      if (o != kOpenOk) { out_.detail = (uint8_t)o; return (o == kOpenDns || o == kOpenTls) ? pc::OtaError::Tls : pc::OtaError::Http; }
      head_.reset(); pend_off_ = pend_len_ = 0;
      for (bool done = false; !done;) {
        int r = 0;
        for (const uint32_t t0 = env_->now();;) {
          if (env_->cancelled()) return pc::OtaError::Cancelled;
          r = env_->read(chunk_, CHUNK);
          if (r != 0) break;
          if (env_->now() - t0 >= IDLE_TIMEOUT_MS) { site_ = kSiteHeadIdle; return pc::OtaError::Timeout; }
          env_->idle();
        }
        if (r < 0) return pc::OtaError::Truncated;
        for (int i = 0; i < r; ++i) {
          const HttpHead::Res h = head_.feed(chunk_[i]);
          if (h == HttpHead::Bad) return pc::OtaError::Http;
          if (h == HttpHead::Done) { pend_off_ = (size_t)i + 1; pend_len_ = (size_t)r - pend_off_; done = true; break; }
        }
      }
      const int st = head_.status(); out_.http_status = (uint16_t)st;
      if (st == 200) return from ? pc::OtaError::Http : pc::OtaError::None;   // a server that ignored Range: no rewind
      if (st == 206) return from ? pc::OtaError::None : pc::OtaError::Http;
      if (st == 301 || st == 302 || st == 303 || st == 307 || st == 308) {
        const char* loc = head_.location();
        if (!loc[0] || hop == MAX_HOPS) return pc::OtaError::Redirect;
        size_t p = 0; next_[0] = 0;
        if (loc[0] == '/') {
          if (!detail::put(next_, sizeof next_, &p, "https://") || !detail::put(next_, sizeof next_, &p, host_) || !detail::put(next_, sizeof next_, &p, loc)) return pc::OtaError::Redirect;
        } else if (!detail::put(next_, sizeof next_, &p, loc)) {
          return pc::OtaError::Redirect;
        }
        closeSock();
        memcpy(url_, next_, p + 1);
        continue;
      }
      if (st == 404) return pc::OtaError::NoRelease;
      if (st == 403 || st == 429) return pc::OtaError::RateLimited;
      return pc::OtaError::Http;
    }
    return pc::OtaError::Redirect;
  }

  Env* env_ = nullptr; r3::OtaIo* flash_ = nullptr;
  bool wifi_ = false, sock_ = false, begun_ = false, committed_ = false;
  pc::OtaPhase phase_ = pc::OtaPhase::Off; uint8_t last_pct_ = 255;
  pc::OtaError last_err_ = pc::OtaError::Internal;
  size_t pend_off_ = 0, pend_len_ = 0;
  Outcome out_ = Outcome();
  Manifest mf_ = Manifest();
  Manifest rmf_ = Manifest();
  r3::OtaIo* rsink_ = nullptr; int rem_i_ = 0, rem_n_ = 1;
  uint32_t run_t0_ = 0, body_t0_ = 0, last_byte_ = 0; bool body_on_ = false; uint8_t site_ = 0;   // timeout-after206 diag
  HttpHead head_;
  char url_[URL_MAX] = {0}; char next_[URL_MAX] = {0}; char host_[HOST_MAX] = {0}; char body_[MANIFEST_MAX + 1] = {0}; char msg_[640] = {0};
  uint8_t chunk_[CHUNK] = {0}; uint8_t hdr_[IMG_CHECK] = {0};
};

// Host convenience (tests). The firmware keeps one static Runner instead (~10 KB of buffers off the task stack).
inline Outcome runOnce(Env& env, r3::OtaIo& flash, const FeedConfig& cfg, const Firmware& fw, const Credentials& cr, SigVerifier* sig,
                       const RemoteJob* job = nullptr) {
  Runner* r = new Runner();
  const Outcome o = r->run(env, flash, cfg, fw, cr, sig, job);
  delete r;
  return o;
}

}  // namespace pcota
