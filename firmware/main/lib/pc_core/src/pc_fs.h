// pc_fs.h -- 파일 저장소 추상화 (SD / 호스트 디렉터리 / 시험용 메모리+고장주입)
#pragma once
#include "pc_types.h"
namespace pc {

struct FsEntry { char name[kNameMax + 8]; bool is_dir; uint32_t size; };
// Boolean lookup failure is not evidence of absence. Probe confirms a regular
// file or absence on an available filesystem; I/O/path/directory errors are Unknown.
enum class FsState : uint8_t { Unknown, Absent, Present };

class Fs {
 public:
  virtual ~Fs() {}
  virtual bool present() = 0;                      // 카드 삽입/마운트 여부
  virtual bool exists(const char* path) = 0;
  virtual FsState probe(const char* path, uint32_t* bytes = nullptr) {
    (void)path; if (bytes) *bytes = 0; return FsState::Unknown;
  }
  // 전체 읽기: 없거나 cap 초과면 false. 부분 읽기 금지.
  virtual bool readAll(const char* path, uint8_t* buf, size_t cap, size_t* len) = 0;
  // 생성/덮어쓰기: 전부 쓰고 닫기까지 성공해야 true. 실패 시 false(부분 파일은 호출자가 삭제).
  virtual bool writeAll(const char* path, const uint8_t* buf, size_t len) = 0;
  // from -> to. to 가 이미 있으면 교체(원자적이지 않을 수 있음; 호출자가 순서로 보호). 실패 시 false.
  virtual bool rename(const char* from, const char* to) = 0;
  virtual bool remove(const char* path) = 0;
  virtual bool mkdir(const char* path) = 0;        // 이미 있으면 true
  // dir 의 항목을 이름순으로 offset 부터 max 개. 반환: 채운 개수, total=전체 개수. 카드 없음 -1.
  virtual int list(const char* dir, int offset, FsEntry* out, int max, int* total) = 0;
  virtual uint64_t freeBytes() = 0;
  // Streaming extension (remote-firmware cache, /pcfw). Defaults refuse, so every older Fs keeps compiling and simply
  // reports "no streaming storage". append: create-if-missing + write all bytes at the end (false = I/O error / full).
  // readAt: exactly n bytes at off (false if short/missing). size: regular file length.
  virtual bool append(const char* path, const uint8_t* buf, size_t len) { (void)path; (void)buf; (void)len; return false; }
  virtual bool readAt(const char* path, uint32_t off, uint8_t* buf, size_t len) { (void)path; (void)off; (void)buf; (void)len; return false; }
  virtual bool size(const char* path, uint32_t* out) { (void)path; if (out) *out = 0; return false; }
};

// 비휘발 key-value (ESP32: Preferences/NVS, 호스트: 메모리)
class KvStore {
 public:
  virtual ~KvStore() {}
  // Missing key sets *len=0. On I/O error/oversize report known length or leave a caller sentinel.
  virtual bool read(const char* key, uint8_t* buf, size_t cap, size_t* len) = 0;
  virtual bool write(const char* key, const uint8_t* buf, size_t len) = 0;   // 전부 쓰고 커밋해야 true
  virtual bool erase(const char* key) = 0;
};

}  // namespace pc
