// ui_catalog322.h -- R322 single classification of every public Settings field (CATALOG320: catalog 40 + workflow 3 + readonly 12 +
// archival 10 = Settings65) plus the 8 connection rows, and the functional menu each one lives in. Pure data; host-testable.
//  * Editable values never get their own range/precision here: numeric rows point at kGuiParameters (ui_parameters.h: the one
//    lo/hi/decimals/step/quant/unit/validation table, also used by the store-side checks) or at the jam fields (JamConfig).
//  * Every edit goes to parameter_draft_ and is written only by the menu's Save (applySettings: range, generation, journal,
//    read-back; the App refuses while not stopped). Storage column: N = Settings record (NVS), R = RAM/runtime, C = 연결 owner.
//  * menu: Main118 tiers -- 0..1 = basic 설정 hub menus (압력, 전류 보호), 2..8 = 고급 설정 hub menus; kMenuHub = a cell of the basic
//    hub itself (work / view screens), kMenuDiag = 진단 (read-only, 고급 설정), kMenuConn = 연결, kMenuModel = '모델 상태' page,
//    kMenuNone = intentionally not shown (archival / storage-only), with the reason in `note`. No row, value or editor is removed.
#pragma once
#include <stdint.h>
#include "pc_ui.h"

namespace pc {
namespace ui {

enum CatClass : uint8_t { CC_CATALOG = 0, CC_WORKFLOW, CC_READONLY, CC_ARCHIVAL, CC_CONN, CC_NAV /* navigation row, not a field */ };
enum CatAct : uint8_t {
  CA2_GP = 0,      // numeric/choice kGuiParameters field `field`
  CA2_ZERO,        // workflow: pressure zero acquisition (SC_CALPRESS, STOP visible there)
  CA2_CURZERO,     // workflow: current reference acquisition (SC_CURZERO, STOP visible there)
  CA2_NOMINAL,     // ack_current_nominal: ON needs the CF_NOMINAL_* safety confirmation, OFF is direct
  CA2_SPDRESET,    // workflow: spd.valid -> clear the speed PID tuple in the draft (confirm)
  CA2_LINK,        // navigation row to screen `field`
  CA2_RO,          // read-only value (shown on 진단 / 모델 상태)
  CA2_HIDDEN,      // archival / storage-only: not shown, never written by the GUI
  CA2_CONN         // 연결 owner row (ConnView / connRequest only)
};

static const uint8_t kMenuDiag = 20, kMenuConn = 21, kMenuModel = 22, kMenuHub = 23, kMenuNone = 0xFF;
static const int kMenuCells = 8;            // Main118: functional menus 0..8 (0..1 basic hub, 2..8 advanced hub)
static const int kMenuBasic = 2;            // menus 0..kMenuBasic-1 open from the basic hub
static const int kMenuRowsPerPage = 3;

struct CatRow {
  const char* key;     // CATALOG320 key
  uint8_t cls;         // CatClass
  uint8_t menu;        // see above
  uint8_t act;         // CatAct
  int16_t field;       // kGuiParameters index / jam index / ScreenId / -1
  const char* label;   // row label (with unit) for menu rows; nullptr for rows not shown in a menu list
  char storage;        // 'N', 'R', 'C', '-'
  const char* note;    // why hidden / where shown (provenance kept for review; never rendered)
};

// Order inside one menu = display order (3 rows per page).
static const CatRow kCat322[] = {
  // ---- basic 0 압력 (daily range and protection)
  {"zero_valid", CC_WORKFLOW, 0, CA2_ZERO, -1, "압력 영점 취득", 'N', "SC_CALPRESS"},
  {"target_max_mmh2o", CC_CATALOG, 0, CA2_GP, 19, "목표·표시 최대 cmH2O", 'N', "unified target input and graph scale"},
  // ---- advanced 2 압력·센서
  {"zero_offset_pa", CC_CATALOG, 2, CA2_GP, 28, "영점 보정 Pa", 'N', ""},
  {"pipe_addr", CC_CATALOG, 2, CA2_GP, 30, "관로 센서 주소", 'N', ""},
  {"atm_addr", CC_CATALOG, 2, CA2_GP, 31, "대기 센서 주소", 'N', ""},
  // ---- advanced 3 밸브·출력
  // Main113 v3: the old one-shot "밸브 직접 구동" link row is removed; direct valve control lives only on the Manual screen
  {"neutral_us", CC_CATALOG, 3, CA2_GP, 10, "중립 us", 'N', ""},
  {"invert_dir", CC_CATALOG, 3, CA2_GP, 11, "밸브 방향 반전", 'N', ""},
  {"pulse_us", CC_CATALOG, 3, CA2_GP, 9, "펄스 크기 us", 'N', ""},
  {"jog_max_ms", CC_CATALOG, 3, CA2_GP, 15, "조그 최대 ms", 'N', ""},
  {"detach_after_stop", CC_CATALOG, 3, CA2_GP, 16, "정지 후 출력 해제", 'N', ""},
  // ---- basic 1 전류 보호 (trip + its reference) / advanced 4 전류 센서
  {"trip_ma", CC_CATALOG, 1, CA2_GP, 24, "트립 전류 mA", 'N', ""},
  {"cur_zero_acquired", CC_WORKFLOW, 1, CA2_CURZERO, -1, "전류 기준 취득", 'N', "SC_CURZERO"},
  {"cur_zero_mv", CC_CATALOG, 4, CA2_GP, 25, "전류 기준 mV", 'N', ""},
  {"cur_mid_mv", CC_CATALOG, 4, CA2_GP, 21, "센서 중간 mV", 'N', ""},
  {"cur_mv_per_a", CC_CATALOG, 4, CA2_GP, 22, "센서 감도 mV/A", 'N', ""},
  {"cur_divider", CC_CATALOG, 4, CA2_GP, 23, "분압비", 'N', ""},
  {"ack_current_nominal", CC_CATALOG, 4, CA2_NOMINAL, 26, "공칭 환산 허용", 'N', "CF_NOMINAL_*"},
  // ---- advanced 5 PID 계수 (speed law)
  {"spd.kp", CC_CATALOG, 5, CA2_GP, 36, "Kp 비례 us/mm", 'N', ""},
  {"spd.ki", CC_CATALOG, 5, CA2_GP, 37, "Ki 적분 us/mm s", 'N', ""},
  {"spd.kd", CC_CATALOG, 5, CA2_GP, 38, "Kd 미분 us s/mm", 'N', ""},
  {"spd.open_us", CC_CATALOG, 5, CA2_GP, 42, "열림 시작 us", 'N', ""},
  {"spd.close_us", CC_CATALOG, 5, CA2_GP, 43, "닫힘 시작 us", 'N', ""},
  {"spd.valid", CC_WORKFLOW, 5, CA2_SPDRESET, 35, "속도 PID 초기화", 'N', "clears the tuple in the draft"},
  // ---- advanced 6 출력 제한
  {"spd_period_ms", CC_CATALOG, 6, CA2_GP, 44, "제어 주기 ms", 'N', ""},
  {"spd_max_us", CC_CATALOG, 6, CA2_GP, 46, "최대 오프셋 us", 'N', ""},
  {"min_drive_pct", CC_CATALOG, 6, CA2_GP, 47, "최소 구동 %", 'N', ""},
  {"i_share_pct", CC_CATALOG, 6, CA2_GP, 48, "I 비중 %", 'N', ""},
  {"deadband_mmh2o", CC_CATALOG, 6, CA2_GP, 8, "불감대 cmH2O", 'N', "stored mmH2O, shown cmH2O"},
  {"pulse_max_ms", CC_CATALOG, 6, CA2_GP, 13, "최대 펄스 ms", 'N', ""},
  // Main121: endpoint escape (appended: menu 6 had exactly 6 rows, so these two form page 3/3 and no earlier page changes)
  {"esc_us", CC_CATALOG, 6, CA2_GP, 50, "탈출 속도 (us)", 'N', "PWM offset from neutral, not RPM; PCEX sidecar"},
  {"esc_ms", CC_CATALOG, 6, CA2_GP, 51, "탈출 시간 (ms)", 'N', "PCEX sidecar"},
  // ---- 자동 보정: basic hub cell (work screen) / advanced 7 모델·응답
  {"autotune", CC_NAV, kMenuHub, CA2_LINK, SC_AUTOTUNE, "자동 보정 실행", '-', "work screen (STOP)"},
  {"model_status", CC_NAV, 7, CA2_LINK, SC_MODEL, "모델 상태", '-', "M6S"},
  {"response_ratio", CC_CATALOG, 7, CA2_GP, 49, "응답 비율", 'N', "next explicit Tune only"},
  {"pulse_min_ms", CC_CATALOG, 7, CA2_GP, 12, "최소 펄스 ms", 'N', ""},
  {"spd.gain", CC_CATALOG, 7, CA2_GP, 39, "응답 기울기", 'N', "mm/(s*us)"},
  {"spd.tau_s", CC_CATALOG, 7, CA2_GP, 40, "시정수 s", 'N', ""},
  {"spd.dead_s", CC_CATALOG, 7, CA2_GP, 41, "지연 s", 'N', ""},
  // ---- advanced 8 전류 역방향
  // ---- basic hub cells (work / view screens)
  {"touch_cal", CC_NAV, kMenuHub, CA2_LINK, SC_TOUCHCAL, "터치 보정", '-', "work screen"},
  {"device_info", CC_NAV, kMenuHub, CA2_LINK, SC_INFO, "기기 정보", '-', "version, reset, support"},
  {"help", CC_NAV, kMenuHub, CA2_LINK, SC_HELP, "도움말", '-', ""},
  // Main124h: shown on the 프로그램 list action row (PL_CREATE / PL_RECORD), no longer a 설정 hub cell
  {"program_create", CC_NAV, kMenuNone, CA2_LINK, SC_CREATE, "프로그램 만들기", '-', "프로그램 list action row; existing profile/wave creation workflow"},
  {"program_record", CC_NAV, kMenuNone, CA2_LINK, SC_RECORD, "기록", '-', "프로그램 list action row; existing explicit start/stop/save/discard workflow"},
  // ---- 연결 (hub cell 10)
  {"remote_enabled", CC_CATALOG, kMenuConn, CA2_CONN, -1, "리모컨 수신", 'C', "ConnCmd RemoteEnable/Disable"},
  {"wifi.mode", CC_CONN, kMenuConn, CA2_CONN, -1, "Wi-Fi(OTA)", 'R', "one-shot OtaCheck, never persistent"},
  {"r3auth.ssid", CC_CONN, kMenuConn, CA2_CONN, -1, "공유기 이름", 'C', "SetSsid"},
  {"r3auth.wifipass", CC_CONN, kMenuConn, CA2_CONN, -1, "공유기 암호", 'C', "SetPsk (secret keyboard)"},
  {"r3auth.appsk", CC_CONN, kMenuNone, CA2_HIDDEN, -1, nullptr, 'C', "owner-only key, never on screen"},
  {"r3auth.otakey", CC_CONN, kMenuNone, CA2_HIDDEN, -1, nullptr, 'C', "UART provisioning only"},
  {"r3auth.nowkey", CC_CONN, kMenuConn, CA2_CONN, -1, "리모컨 키", 'C', "present/absent only"},
  {"r3auth.peer", CC_CONN, kMenuConn, CA2_CONN, -1, "리모컨 등록", 'C', "PairStart/Unpair"},
  {"r3now.status", CC_CONN, kMenuConn, CA2_CONN, -1, "리모컨 상태", 'R', "RemoteMode"},
  // ---- read-only (진단 / 모델 상태)
  {"generation", CC_READONLY, kMenuDiag, CA2_RO, -1, nullptr, 'N', ""},
  {"brightness", CC_READONLY, kMenuDiag, CA2_RO, -1, nullptr, 'N', "reserved, no runtime consumer"},
  {"spd.model_origin", CC_READONLY, kMenuModel, CA2_RO, -1, nullptr, 'N', ""},
  {"spd.delay_origin", CC_READONLY, kMenuDiag, CA2_RO, -1, nullptr, 'N', ""},
  {"spd.law", CC_READONLY, kMenuDiag, CA2_RO, -1, nullptr, 'N', ""},
  {"spd_min_us", CC_READONLY, kMenuDiag, CA2_RO, 45, nullptr, 'N', ""},
  {"spd_src", CC_READONLY, kMenuModel, CA2_RO, -1, nullptr, 'N', ""},
  {"spd_q", CC_READONLY, kMenuModel, CA2_RO, -1, nullptr, 'N', ""},
  {"spd_off", CC_READONLY, kMenuModel, CA2_RO, -1, nullptr, 'N', ""},
  // ---- archival (storage compatibility only; the GUI never shows or writes them)
};
static const int kCat322Count = (int)(sizeof(kCat322) / sizeof(kCat322[0]));

// Main118: functional menu titles (0..1 basic, 2..8 advanced)
static const char* const kMenuTitle322[kMenuCells] = {"압력", "전류 보호", "압력·센서", "밸브·출력", "전류 센서", "PID 계수", "출력 제한",
                                                     "모델·응답"};
// Hub arrays are indexed by stable widget ID, not by display slot. A cell opens a menu (>= 0) or a screen.
static const int8_t kHubScreen = -1;
struct HubCell { const char* label; int8_t menu; uint8_t screen; bool needs_stop; };
static const HubCell kHubBasic[10] = {
  {"압력", 0, 0, false}, {"전류 보호", 1, 0, false}, {"자동 보정", kHubScreen, SC_AUTOTUNE, true}, {"터치 보정", kHubScreen, SC_TOUCHCAL, true},
  // Retired: program creation and recording. Keep their IDs reserved without consuming a display slot.
  {nullptr, kHubScreen, 0, false}, {nullptr, kHubScreen, 0, false},
  {"연결", kHubScreen, SC_CONNECT, false},
  {"기기 정보", kHubScreen, SC_INFO, false}, {"도움말", kHubScreen, SC_HELP, false}, {"고급 설정", kHubScreen, SC_SETADV, false}};
static const HubCell kHubAdvanced[8] = {
  {"압력·센서", 2, 0, false}, {"밸브·출력", 3, 0, false}, {"전류 센서", 4, 0, false}, {"PID 계수", 5, 0, false},
  {"출력 제한", 6, 0, false}, {"모델·응답", 7, 0, false}, {nullptr, kHubScreen, 0, false}, {"진단", kHubScreen, SC_DIAG, false}};

inline bool catInMenuList(const CatRow& r, int menu) { return r.menu == menu && r.label != nullptr; }

}  // namespace ui
}  // namespace pc
