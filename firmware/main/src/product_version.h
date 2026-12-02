#pragma once
// Public product identity: bump both values together; code is monotonic, never an embedded Git commit.
// ESP32-PC-v0.1.12 / 112: 설정 > 연결 > 펌웨어 버전: other-slot view and confirmed manual selection.
// ESP32-PC-v0.1.13 / 113: local candidate (수동 제어: 끝까지 닫기 / 닫기 조그 / 열기 조그 / 끝까지 열기; 설정의 조그 페이지 삭제); not published.
// ESP32-PC-v0.1.14 / 114: local candidate (끝까지 닫기 = HAL 닫힘 끝 폭 500 us, invert_dir 2500 us; 조그/열기/저장 설정 불변); not published.
// ESP32-PC-v0.1.15 / 115: local candidate (수동 직접 구동: 시작 전류와 끝점 구분 -- 주행 증거 전의 트립은 start_current 보호 종료, 끝점 아님;
//                         startup/ride/dwell/hard 정책은 미측정이라 모두 0 = 114 와 같은 첫 샘플 차단); NOT hardware-qualified, not published.
// ESP32-PC-v0.1.16 / 116: local candidate (끝점 도달 시 반대 방향 HAL 최대 폭 500 ms 후퇴 -- 그 동안만 전류 크기 무시, 네이티브 타이머 종료, 그 뒤
//                         원래 방향 끝점 기록; 끝까지 닫기/열기/조그는 모두 설정 폭; 공장 기본 밸브 방향 반전 = 1, 저장된 값은 그대로);
//                         NOT hardware-qualified, not published.
// ESP32-PC-v0.1.17 / 117: local candidate (OTA TLS 번들 콜백: RSA 공개키 검증 전에 Montgomery 상수 RN 을 저피크 계산해 캐시 -- 같은 값,
//                         나눗셈 임시 버퍼 없음; CA/체인/호스트/서명 검증과 116 제어 동작 불변); NOT hardware-qualified, not published.
// ESP32-PC-v0.1.18 / 118: local candidate (현장 사용성: 압력 표시·입력 cmH2O (저장·제어는 mmH2O 그대로), 한계·목표·표시 최대 1000 cmH2O
//                         (117 이 읽는 호환 기록 + 별도 고범위 보조 기록), 적응형 터치 보정(독립 검증·명시 저장), 기본/고급 설정 허브;
//                         117 TLS/OTA 수정과 116 제어 동작 불변); NOT hardware-qualified, not published.
// ESP32-PC-v0.1.19 / 119: local candidate (OTA TLS: 117 의 저피크 RN 사전 계산을 체인 검증의 서버 제공 부모 키(YR1 <- Root YR, RSA-4096)에도
//                         적용 -- 같은 값·같은 소유 슬롯, mbedtls_pk_verify_ext 링크 seam; CA/체인/호스트/서명 검증과 118 기능 불변);
//                         NOT hardware-qualified, not published.
// ESP32-PC-v0.1.21 / 121: local candidate from the installed 119 (120 is a separate, unbuilt OTA read candidate and is NOT included):
//                         고급 설정 > 출력 제한 3/3 페이지에 끝점 탈출 속도(중립 대비 PWM 편차 us, 20~1000)와 시간(ms, 20~500) 추가 -- 116 탈출의
//                         고정 HAL 끝 폭/500 ms 대신 설정값, STOP/네이티브 만료/래치/전류 정책 불변; 별도 PCEX 보조 기록(119 기록과 호환);
//                         보조 기록이 없거나 무효면 1000 us / 500 ms (이전 동작, 이행용 대체값이며 안전 권장값 아님);
//                         NOT hardware-qualified, not published.
// ESP32-PC-v0.1.22 / 122: local candidate from 121: 설정 > 고급 설정 "설정값 초기화" (and the 기기 정보 button, same action) -> 확인 창 ->
//                         기존 검증 저장 경로로 공장 설정값 복원 (프로그램·터치 보정·리모컨 등록·Wi-Fi 유지); 공장 탈출 800 us / 250 ms
//                         (121 실측 400~850 us 정상, 900 us 첫 통신 오류 -> 한 단계 아래; 250 ms 는 실기 미시험);
//                         보조 기록 없는 기존 기록은 1000/500 대체값 유지; NOT hardware-qualified, not published.
// ESP32-PC-v0.1.23 / 123: PROVISIONAL private candidate from published 122 (v0.1.22): 122 제품 동작 그대로 + 121p OTA 전송
//                         (순차 지우기, TLS EOF 보고, 서명 manifest 기준 Range 재개 3회/정확한 206, 빈 TLS 쓰기 수정,
//                         본체 누적 시간 제한 없음·최소 속도 없음, 무수신 15 s, 리모컨 캐시 300 s 불변, ota_pull_diag);
//                         NOT hardware-qualified, not published.
// ESP32-PC-v0.1.24 / 124: PROVISIONAL local candidate from 123: 프로그램 목록 상단 "프로그램 만들기 | 기록" 행 (설정 허브의 두 칸 제거),
//                         3행 목록; 공장/초기화 기본 끝점 트립 1100 mA, 탈출 600 us / 20 ms (저장된 기록과 1000/500 대체값 불변);
//                         123 엔진·컷오프·OTA 전송 불변; NOT hardware-qualified, not published.
// ESP32-PC-v0.1.25 / 125: PROVISIONAL local candidate from 124: pc-control Tune 저장 경로 스택 분리 -- App::tickControl 을 짧은 래퍼(같은 QualScope)와
//                         noinline 센서/엔진/보정 단계 + 저장 연속 단계로 나눔 (같은 잠금·순서·저장 조건, 스택 크기 변경 없음);
//                         124 제품 동작·보호·OTA 전송 불변; NOT hardware-qualified, not published.
// ESP32-PC-v0.1.26 / 126: PROVISIONAL local candidate from 125: ProgramStore::save 가 이미 있는 <name>.tmp 를 지우거나 덮어쓰지 않고
//                         Io 로 거부 (non-overwrite Exists 검사 다음, 여유 공간·폴더·.bak 복구 전 -- 거부 시 카드 변경 없음);
//                         125 Tune 스택 분리·제품 동작·보호·OTA 전송 불변; NOT hardware-qualified, not published.
// ESP32-PC-v0.1.27 / 127: PROVISIONAL local candidate from 126: Auto Tune 방향은 설정(invert_dir) 매핑만 사용 -- 압력 응답으로 방향을
//                         측정/추론/검증/변경하지 않음 (탐색 중 반대 응답은 무응답으로 처리, kTdDirection 종료 제거; 기존 저장 기록의
//                         direction_mismatch 읽기 유지); 126 보호·한계·STOP·저장·OTA 전송 불변; NOT hardware-qualified, not published.
// ESP32-PC-v0.1.28 / 128: PROVISIONAL local candidate from 127: Auto Tune 은 현재 압력이 요청 목표와 다르면 먼저 실제 압력을 목표
//                         (+-5 mm)로 맞추고 안정(1 s 창 2개, 2 mm 이내, 무출력 3 s 이상)된 뒤 식별을 시작 -- 목표 +10 mm 시작 거부 제거,
//                         유한 Goal 양자(pulse_max_ms)·설정 invert_dir 방향만·교차는 출력 종료일 뿐 성공 아님·래치 방향은 실패(해제 펄스 없음);
//                         정렬 실패는 후보/자동 저장 없음; 127 보호·한계·STOP·전류·저장·OTA 전송 불변; NOT hardware-qualified, not published.
// ESP32-PC-v0.1.32 / 132: bilateral measured-noise admission and adaptive Auto Tune input sizing.
// ESP32-PC-v0.1.33 / 133: motion-free Tune admission and qualified excitation scope.
// ESP32-PC-v0.1.34 / 134: bounded cold Tune characterization and finite native neutral handoff.
// ESP32-PC-v0.1.35 / 135: owned configured neutral hold pending protection or fresh handoff.
// ESP32-PC-v0.1.36 / 136: qualified neutral handoff and acquisition-complete Tune bounds.
// ESP32-PC-v0.1.37 / 137: acquisition-time active Tune pressure cutoffs.
// ESP32-PC-v0.1.39 / 139: bidirectional 3 s cold Align policy, separately opted in for the supervised bench only.
// ESP32-PC-v0.1.43 / 143: supervised-bench Simple Tune repeats the found duration three times per direction and fits averaged traces.
// ESP32-PC-v0.1.44 / 144: supervised-bench Tune placement/return uses its own PI (Kp 1, Ki 0.2/s, Kd 0); saved/default/fallback gains unchanged.
// ESP32-PC-v0.1.45 / 145: 0.1.44 Tune placement PI plus no ActuatorLocked latch on entering the neutral tail (current readiness kept).
// ESP32-PC-v0.1.46 / 146: 0.1.45 plus a bounded low-confidence PID (no P-only) on every normally completed supervised Tune,
//                         the exact unsaved title "오토튠 결과" and no unchanged Review/Details redraw; saved settings only by explicit Save.
// ESP32-PC-v0.1.47 / 147: compact Settings hubs; core-minimal Connection reports unavailable without enabling radio.
// ESP32-PC-v0.1.48 / 148: restore explicit Wi-Fi OTA and ESP-NOW registration in the core-minimal product.
// ESP32-PC-v0.1.49 / 149: OTA qualification successor; product behavior unchanged.
// ESP32-PC-v0.1.50 / 150: 0.1.49 plus an SD diagnostic log toggled only by the local console (`sdlog on|off|status`), OFF on every
//                         boot, no settings/schema change; control, protections, Tune/Save and storage behavior unchanged.
// ESP32-PC-v0.1.50-ALIGNU / 150: local unpublished candidate = 0.1.50 with the alternate Auto Tune Align route removed: every
//                         Tune runs the single placement-PI -> 50/100/200/.. ms alternating ladder -> repeats/fit -> unsaved Review route
//                         (no opt-in, no 40 ms legacy Align probe); pulse_min_ms, protections, explicit Save unchanged. Not hardware-qualified.
// ESP32-PC-v0.1.52 / 152: ESP32-PC-v0.1.50-ALIGNU control/Tune/settings unchanged, plus the paired remote's authenticated
//                         START (Manual PID Run at this boot's explicitly set Manual target) and STOP (any active run/Tune/jog),
//                         and base-cached remote firmware OTA (XIAO ESP32-S3 D3 and XIAO ESP32-C3 D3) with the SD logger sharing
//                         the card through one owner token. 152 > 151 (separate controller-only release identity) > 150.
#if defined(PC_BENCH_PRIVATE_FEED) && PC_BENCH_PRIVATE_FEED
// PRIVATE bench TEST predecessor of 0.1.52 (same source, isolated LAN feed + scoped test CA): code 150 so the exact 0.1.52 product
// BIN is a genuine newer offer. Bound by "PC-TEST-ONLY-OTA-PREDECESSOR:"; never a release asset.
#define PC_PRODUCT_TEST_LABEL 1
#define PC_PRODUCT_VERSION "ESP32-PC-v0.1.50-RFB52"
#define PC_PRODUCT_VERSION_CODE 150u
#else
#define PC_PRODUCT_VERSION "ESP32-PC-v0.1.52"
#define PC_PRODUCT_VERSION_CODE 152u
#endif
