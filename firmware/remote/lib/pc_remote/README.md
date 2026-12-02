# pc_remote

BLE 리모컨 프로토콜 코어 (순수 C++11, 동적 할당·Arduino/ESP 헤더 없음). 메인 유닛(`pcr::MainLink`)과 XIAO 리모컨(`pcr::RemoteLink`)이 같은 소스를 씁니다. 공개 API는 `src/pc_remote.h` 하나이며, 와이어 형식과 통합 메모는 `docs/PROTOCOL.md`, 보안 한계는 `docs/SECURITY.md`를 보십시오. 시험: `make -C remote/tests check`.

- `pcr_crypto` SHA-256/HMAC/HKDF/상수시간 비교 · `pcr_x25519` X25519(분할 실행 가능) · `pcr_wire` 프레임 · `pcr_pair` 키 유도/SAS
- `pcr_store` 2슬롯 크래시 안전 레코드(`Storage` 추상) · `pcr_button` 디바운스/길게 누름/PinButton
- `pcr_main.cpp`, `pcr_remote.cpp`, `pcr_adv.cpp` 링크 상태기계
