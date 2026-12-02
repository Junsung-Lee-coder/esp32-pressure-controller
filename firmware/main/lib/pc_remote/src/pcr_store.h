// pc_remote: persistent storage abstraction + crash-safe dual-slot record.
#ifndef PCR_STORE_H
#define PCR_STORE_H

#include <stddef.h>
#include <stdint.h>

namespace pcr {

// Firmware implements this with NVS/Preferences (key <= 15 chars); tests use an in-memory map
// with fault injection. write() must return true only if the data is committed.
class Storage {
 public:
  virtual ~Storage() {}
  // true if the key exists. *len = stored length; at most `cap` bytes copied.
  virtual bool read(const char* key, uint8_t* buf, size_t cap, size_t* len) = 0;
  virtual bool write(const char* key, const uint8_t* buf, size_t len) = 0;
  virtual bool remove(const char* key) = 0;
};

// Two alternating slots "<base>a" / "<base>b"; each holds
//   'P' 'R' ver(1) len(1) gen(4 LE) payload[len<=48] crc32(4 LE, over everything before)
// store() writes the inactive slot, then reads it back and compares. A torn / failed write can
// only damage the inactive slot, so the previously committed record survives any single fault.
class SlotRecord {
 public:
  static const size_t MAX_PAYLOAD = 48;
  SlotRecord(Storage& st, const char* base_key);
  bool load(uint8_t* payload, size_t cap, size_t* len);  // false = no valid record
  bool store(const uint8_t* payload, size_t len);        // true only if committed + verified
  bool haveRecord() const { return active_ >= 0; }
  uint32_t generation() const { return gen_; }

 private:
  bool readSlot(int slot, uint8_t* payload, size_t cap, size_t* len, uint32_t* gen);
  Storage& st_;
  char key_[2][16];
  int active_;
  uint32_t gen_;
  bool loaded_;
};

}  // namespace pcr

#endif
