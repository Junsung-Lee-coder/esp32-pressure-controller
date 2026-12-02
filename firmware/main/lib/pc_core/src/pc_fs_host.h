// pc_fs_host.h -- 호스트(시험/콘솔/에뮬레이터)용 Fs/KvStore 구현.
//   MemFs      : 메모리 디렉터리 트리 + 결정적 고장주입(N번째 호출 실패/짧은 쓰기/무음 손상/카드 제거/전원 차단/용량 제한)
//   HostDirFs  : 실제 디렉터리(POSIX) 위의 Fs
//   MemKv      : 메모리 KvStore + 고장주입(N번째 쓰기 실패/반쪽 쓰기(torn)/무음 손상/전원 차단)
// 펌웨어 빌드(ARDUINO/ESP_PLATFORM)에서는 전체가 컴파일에서 제외된다. STL/힙 사용(호스트 전용).
#pragma once
#if !defined(ARDUINO) && !defined(ESP_PLATFORM)

#include <map>
#include <string>
#include <vector>
#include "pc_fs.h"

namespace pc {

enum class FsOp : uint8_t { Exists = 0, Read = 1, Write = 2, Rename = 3, Remove = 4, Mkdir = 5, List = 6 };
static const int kFsOpCount = 7;

// ---------------------------------------------------------------- MemFs
class MemFs : public Fs {
 public:
  // rename(to 존재) 의미: Replace = 원자적 교체, ReplaceNonAtomic = 삭제 후 이동(고장 시 to 가 이미 사라짐),
  // FailIfExists = FatFS f_rename 처럼 to 가 있으면 실패.
  enum class RenameMode : uint8_t { Replace = 0, ReplaceNonAtomic = 1, FailIfExists = 2 };

  MemFs();

  // ---- Fs ----
  bool present() override;
  bool exists(const char* path) override;
  FsState probe(const char* path, uint32_t* bytes = nullptr) override;
  bool readAll(const char* path, uint8_t* buf, size_t cap, size_t* len) override;
  bool writeAll(const char* path, const uint8_t* buf, size_t len) override;
  bool rename(const char* from, const char* to) override;
  bool remove(const char* path) override;
  bool mkdir(const char* path) override;
  int list(const char* dir, int offset, FsEntry* out, int max, int* total) override;
  uint64_t freeBytes() override;
  // Streaming extension: append ticks FsOp::Write (same fail/short/garble/eject/cut rules), readAt ticks FsOp::Read,
  // size ticks FsOp::Exists.
  bool append(const char* path, const uint8_t* buf, size_t len) override;
  bool readAt(const char* path, uint32_t off, uint8_t* buf, size_t len) override;
  bool size(const char* path, uint32_t* out) override;

  // ---- 카드/용량 ----
  void setPresent(bool p) { present_ = p; }
  void setCapacity(uint64_t bytes) { capacity_ = bytes; }       // 기본 4 GiB
  void setRenameMode(RenameMode m) { rename_mode_ = m; }

  // ---- 고장주입 (nth: 지금부터 세어 해당 연산의 n번째 호출, 1 = 다음 호출) ----
  void failNth(FsOp op, int nth);                               // 부작용 없이 false/-1
  void shortWriteNth(int nth, size_t keep_bytes);               // 앞 keep 바이트만 저장(부분 파일 남음), false
  void garbleWriteNth(int nth, size_t byte_index);              // 저장은 되지만 1바이트 손상, true (읽기검증 시험)
  void ejectNth(FsOp op, int nth);                              // 해당 호출에서 카드 제거(쓰기면 절반 저장), false
  void cutAfter(int n_ops);                                     // n_ops 번째 연산까지 성공, 다음 연산에서 전원 차단(쓰기면 절반)
  void revive() { present_ = true; cut_armed_ = false; }        // 카드 재삽입 / 전원 복구
  void clearFaults();
  bool cutFired() const { return cut_fired_; }

  // ---- 관찰 ----
  int count(FsOp op) const { return counts_[(int)op]; }
  int totalOps() const { return total_; }
  void resetCounters();
  uint64_t usedBytes() const;

  // ---- 시험 도구 (고장/용량/카드 상태와 무관) ----
  bool put(const char* path, const uint8_t* data, size_t len);  // 상위 폴더 자동 생성
  bool putString(const char* path, const std::string& s);
  bool get(const char* path, std::vector<uint8_t>* out) const;
  bool hasFile(const char* path) const;
  bool hasDir(const char* path) const;
  std::string dump() const;                                     // "F 경로 크기 해시" / "D 경로" (정렬, 스냅샷 비교용)
  int fileCount(const char* dir) const;                         // dir 직속 파일 수

 private:
  struct Node {
    bool dir;
    std::vector<uint8_t> data;
  };
  enum class Kind : uint8_t { Fail, Short, Garble, Eject };
  struct Rule {
    FsOp op;
    int remaining;
    Kind kind;
    size_t param;
  };
  struct Hit {
    Kind kind;
    size_t param;
    bool fired;
  };

  std::map<std::string, Node> nodes_;     // 정규화된 절대 경로 -> 노드 ("/" 는 암묵적 폴더)
  std::vector<Rule> rules_;
  bool present_;
  uint64_t capacity_;
  RenameMode rename_mode_;
  int counts_[kFsOpCount];
  int total_;
  bool cut_armed_, cut_fired_;
  int cut_after_;

  static bool normalize(const char* path, std::string* out);
  bool isDir(const std::string& p) const;
  uint64_t used() const;
  Hit tick(FsOp op, size_t write_len);    // 연산 카운트 + 고장 규칙 판정. 카드 없으면 fired=false 이며 호출부가 실패 처리
};

// ---------------------------------------------------------------- HostDirFs
class HostDirFs : public Fs {
 public:
  explicit HostDirFs(const char* root_dir) : root_(root_dir ? root_dir : "") {}
  bool present() override;
  bool exists(const char* path) override;
  FsState probe(const char* path, uint32_t* bytes = nullptr) override;
  bool readAll(const char* path, uint8_t* buf, size_t cap, size_t* len) override;
  bool writeAll(const char* path, const uint8_t* buf, size_t len) override;
  bool rename(const char* from, const char* to) override;
  bool remove(const char* path) override;
  bool mkdir(const char* path) override;
  int list(const char* dir, int offset, FsEntry* out, int max, int* total) override;
  uint64_t freeBytes() override;
  bool append(const char* path, const uint8_t* buf, size_t len) override;
  bool readAt(const char* path, uint32_t off, uint8_t* buf, size_t len) override;
  bool size(const char* path, uint32_t* out) override;
  const std::string& root() const { return root_; }

 private:
  std::string root_;
  bool map(const char* path, std::string* real) const;   // "/a/b" -> root_/a/b ; 절대경로가 아니거나 ".." 포함이면 false
};

// ---------------------------------------------------------------- MemKv
class MemKv : public KvStore {
 public:
  MemKv();
  bool read(const char* key, uint8_t* buf, size_t cap, size_t* len) override;
  bool write(const char* key, const uint8_t* buf, size_t len) override;
  bool erase(const char* key) override;         // 없는 키도 true (멱등)

  // ---- 고장주입 (nth: 지금부터 해당 연산 n번째 호출) ----
  void failWriteNth(int nth);                   // 부작용 없이 false
  void tearWriteNth(int nth, size_t keep_bytes);// 앞 keep 바이트만 저장하고 false (반쪽 쓰기)
  void garbleWriteNth(int nth, size_t byte_index);   // 저장되지만 1바이트 손상, true
  void failReadNth(int nth);
  void failEraseNth(int nth);
  void cutAfter(int n_ops);                     // n_ops 번째 연산까지 성공, 다음 연산에서 전원 차단(쓰기면 절반 저장), 이후 전부 실패
  void revive() { cut_armed_ = false; dead_ = false; }
  void clearFaults();
  bool cutFired() const { return cut_fired_; }

  int writes() const { return writes_; }
  int reads() const { return reads_; }
  int erases() const { return erases_; }
  int totalOps() const { return total_; }
  void resetCounters() { writes_ = reads_ = erases_ = total_ = 0; }

  // ---- 시험 도구 (고장 무관) ----
  bool has(const char* key) const { return data_.find(key) != data_.end(); }
  bool peek(const char* key, std::vector<uint8_t>* out) const;
  void poke(const char* key, const uint8_t* d, size_t n);
  void drop(const char* key) { data_.erase(key); }

 private:
  enum class Op : uint8_t { Read, Write, Erase };
  enum class Kind : uint8_t { Fail, Tear, Garble };
  struct Rule {
    Op op;
    int remaining;
    Kind kind;
    size_t param;
  };
  struct Hit {
    bool fired;
    Kind kind;
    size_t param;
  };
  std::map<std::string, std::vector<uint8_t> > data_;
  std::vector<Rule> rules_;
  int writes_, reads_, erases_, total_;
  bool cut_armed_, cut_fired_, dead_;
  int cut_after_;
  Hit tick(Op op);
};

}  // namespace pc

#endif  // !ARDUINO && !ESP_PLATFORM
