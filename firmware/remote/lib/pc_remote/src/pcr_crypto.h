// pc_remote: SHA-256 / HMAC-SHA256 / HKDF-SHA256 / constant-time helpers.
// Pure C++11, no dynamic allocation, no Arduino/ESP headers.
#ifndef PCR_CRYPTO_H
#define PCR_CRYPTO_H

#include <stddef.h>
#include <stdint.h>

namespace pcr {

const size_t SHA256_LEN = 32;

class Sha256 {
 public:
  Sha256() { init(); }
  void init();
  void update(const uint8_t* data, size_t len);
  void final(uint8_t out[32]);  // leaves object re-initialised

 private:
  void block(const uint8_t* p);
  uint32_t h_[8];
  uint8_t buf_[64];
  uint64_t total_;
  size_t fill_;
};

void sha256(const uint8_t* data, size_t len, uint8_t out[32]);

class HmacSha256 {
 public:
  HmacSha256() : opad_() { }
  void init(const uint8_t* key, size_t key_len);
  void update(const uint8_t* data, size_t len) { inner_.update(data, len); }
  void final(uint8_t out[32]);

 private:
  Sha256 inner_;
  uint8_t opad_[64];
};

void hmac_sha256(const uint8_t* key, size_t key_len, const uint8_t* msg, size_t msg_len,
                 uint8_t out[32]);

// RFC 5869 HKDF with SHA-256. expand() returns false if out_len > 255*32.
void hkdf_extract(const uint8_t* salt, size_t salt_len, const uint8_t* ikm, size_t ikm_len,
                  uint8_t prk[32]);
bool hkdf_expand(const uint8_t prk[32], const uint8_t* info, size_t info_len, uint8_t* out,
                 size_t out_len);

// Constant-time equality (no early exit). Returns true when equal.
bool ct_equal(const uint8_t* a, const uint8_t* b, size_t n);
bool is_all_zero(const uint8_t* a, size_t n);  // constant-time
void secure_zero(void* p, size_t n);

// IEEE CRC-32 (reflected, poly 0xEDB88320), check("123456789") == 0xCBF43926.
uint32_t crc32(const uint8_t* data, size_t len);

// Wrap-safe elapsed time between two uint32 millisecond stamps.
inline uint32_t elapsed_ms(uint32_t now_ms, uint32_t since_ms) { return now_ms - since_ms; }

}  // namespace pcr

#endif
