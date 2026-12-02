// ui_strings.h -- EVERY user-visible string lives in this X-macro table: X(ID, "text", FONT, MAXW)
//   FONT : F12 F14 F16 F16B F20B D40   (the glyph subset of each font is generated from exactly these entries)
//   MAXW : widest box (px) the string must fit on ONE line at that font; 0 = wrapped text (checked at widget level).
// tools/ui/mkfont.py parses this file; keep one entry per X( ... ) with a plain "..." literal (C escapes ok).
// Strings may contain printf-style %d/%s fields (ASCII, always available in every font) and '\n' line breaks.
#pragma once
#include <stdint.h>
#include "pc_font.h"

#define PC_UI_STRINGS(X) \
  /* ---- common ---- */ \
  X(BACK, "뒤로", F14, 56) \
  X(STOP, "정지", F16B, 72) \
  X(OK, "확인", F16B, 90) \
  X(CANCEL, "취소", F16, 90) \
  X(CLOSE, "닫기", F16, 90) \
  X(SAVE, "저장", F16B, 90) \
  X(DISCARD, "버리기", F16, 90) \
  X(DELETE, "삭제", F16, 90) \
  X(OPEN, "열기", F16B, 90) \
  X(START, "시작", F16B, 90) \
  X(PREV, "이전", F16, 64) \
  X(NEXT, "다음", F16, 64) \
  X(UPFOLDER, "상위", F16, 56) \
  X(UNIT_CMH2O12, "cmH2O", F12, 60) \
  X(CLOCK_FMT, "%d시", F16B, 90) \
  /* ---- states / chips ---- */ \
  X(ST_STOPPED, "정지", F16B, 100) \
  X(ST_RUN, "실행", F16B, 100) \
  X(ST_JOG, "조그", F16B, 100) \
  X(ST_FAULT, "오류", F16B, 100) \
  X(ST_CAL, "보정", F16B, 100) \
  X(CHIP_SD, "SD 없음", F12, 66) \
  X(CHIP_REMOTE_NO, "리모컨 없음", F12, 82) \
  X(CHIP_REMOTE_OK, "리모컨 연결", F12, 82) \
  X(CHIP_REMOTE_ARM, "리모컨 허용", F12, 70) \
  X(CHIP_OUTPUT, "출력 꺼짐", F12, 70) \
  X(CHIP_ZERO, "영점 필요", F12, 70) \
  X(CUR_NOMINAL, "전류 공칭", F14, 110) \
  X(CUR_ZEROED, "전류 영점", F14, 110) \
  X(CUR_INVALID, "전류 없음", F14, 110) \
  X(TRIP_OPEN, "열림 차단", F12, 56) \
  X(TRIP_CLOSE, "닫힘 차단", F12, 56) \
  X(SENSOR_NONE, "센서 값 없음", F14, 100) \
  /* ---- home ---- */ \
  X(HOME_TITLE, "압력 제어기", F16B, 128) \
  X(HOME_TARGET, "목표 %s", F16, 170) \
  X(NAV_MANUAL, "수동 제어", F14, 68) \
  X(NAV_PROGRAMS, "프로그램", F14, 68) \
  X(NAV_MENU, "메뉴", F14, 68) \
  X(NAV_RUNVIEW, "실행 화면", F14, 62) \
  X(LEG_PRESS, "압력", F12, 56) \
  X(LEG_TARGET, "목표", F12, 56) \
  X(AXIS_60S, "60초", F12, 56) \
  /* ---- menu ---- */ \
  X(MENU_TITLE, "메뉴", F16B, 120) \
  X(MENU_MANUAL, "수동 제어", F16B, 90) \
  X(MENU_LIST, "프로그램 열기", F16B, 0) \
  X(MENU_CREATE, "프로그램 만들기", F16B, 0) \
  X(MENU_RECORD, "기록", F16B, 90) \
  X(MENU_SETTINGS, "설정", F16B, 90) \
  X(MENU_HELP, "사용 설명", F16B, 90) \
  X(LOCK_RUN, "구동 중 · 변경 잠금 (먼저 정지)", F14, 214) \
  X(LOCK_TOAST, "구동 중에는 변경할 수 없음", F14, 250) \
  /* ---- manual ---- */ \
  X(MAN_TITLE, "수동 제어", F16B, 120) \
  X(MAN_TARGET, "목표 압력", F12, 90) \
  X(MAN_JOG_OPEN, "열기", F14, 54) \
  X(MAN_JOG_CLOSE, "닫기", F14, 54) \
  X(MAN_JOG_CAP, "조그 펄스", F12, 80) \
  /* ---- Main113 Manual direct valve controls: full travel to the current endpoint / held jog ---- */ \
  X(MAN_V_FULL_CLOSE, "끝까지\n닫기", F14, 0) \
  X(MAN_V_JOG_CLOSE, "닫기\n조그", F14, 0) \
  X(MAN_V_JOG_OPEN, "열기\n조그", F14, 0) \
  X(MAN_V_FULL_OPEN, "끝까지\n열기", F14, 0) \
  X(MV_RUN_FULL_CLOSE, "끝까지 닫는 중 · %s초 · %sA", F12, 296) \
  X(MV_RUN_FULL_OPEN, "끝까지 여는 중 · %s초 · %sA", F12, 296) \
  X(MV_RUN_JOG_CLOSE, "닫기 조그 중 · %s초 · %sA", F12, 296) \
  X(MV_RUN_JOG_OPEN, "열기 조그 중 · %s초 · %sA", F12, 296) \
  X(MV_FULLY_CLOSED, "완전히 닫힘(전류 %sA) · %s초", F12, 296) \
  X(MV_CLOSED_OFF, "완전히 닫힘 · 역구동 꺼짐", F12, 296) \
  X(MV_CLOSED_REVERSE, "완전히 닫힘 · 역구동 미완료", F12, 296) \
  X(MV_END_CLOSE, "닫힘 끝점(전류 %sA) · %s초", F12, 296) \
  X(MV_END_OPEN, "열림 끝점(전류 %sA) · %s초", F12, 296) \
  X(MV_JOG_DONE, "조그 끝 · %s초", F12, 296) \
  X(MV_JOG_STOP, "조그 중단 · %s초", F12, 296) \
  X(MV_TOUCH_LOST, "조그 끝: 터치 신호 없음 · %s초", F12, 296) \
  X(MV_WATCHDOG, "끝점 미확인: 시간 초과 · %s초", F12, 296) \
  X(MV_STOPPED, "중단 · 끝점 미확인 · %s초", F12, 296) \
  X(MV_FAULT, "오류로 중단 · 끝점 미확인", F12, 296) \
  X(MV_PLIMIT, "압력 한계로 중단 · 끝점 미확인", F12, 296) \
  X(MV_PLOST, "압력 확인 불가로 중단 · 끝점 미확인", F12, 296) \
  X(MV_OUTPUT, "출력 거부 · 끝점 미확인", F12, 296) \
  X(MV_REFUSED, "구동 못 함 · 끝점 미확인", F12, 296) \
  X(MAN_FACTORY_P, "기본 P 제어  ", F12, 130) \
  X(HOLD_START, "길게 눌러 시작", F16B, 200) \
  X(HOLD_RUNNING, "구동 중 · 정지는 오른쪽 아래", F14, 200) \
  X(HOLD_FAULT, "오류 해제 후 시작", F14, 200) \
  X(HOLD_HINT, "0.6초 이상 길게 누르세요", F14, 250) \
  X(HOLD_AGAIN, "길게 눌러 다시 시작", F16B, 200) \
  X(HOLD_NOPROG, "프로그램 없음", F14, 200) \
  /* ---- start / file / set results ---- */ \
  X(SR_ALREADY, "이미 구동 중", F14, 250) \
  X(SR_NOTSTOPPED, "정지 상태에서만 가능", F14, 250) \
  X(SR_FAULT, "오류 해제 필요", F14, 250) \
  X(SR_NOPRESSURE, "압력 값 없음", F14, 250) \
  X(SR_NOZERO, "영점 필요", F14, 250) \
  X(SR_NOCURRENT, "전류 보정 필요", F14, 250) \
  X(SR_OUTPUT, "구동 출력 비활성", F14, 250) \
  X(SR_NOPROG, "프로그램 없음", F14, 250) \
  X(SR_TARGET, "목표 압력 범위 밖", F14, 250) \
  X(SR_BUSY, "처리 중 · 잠시 후 다시", F14, 250) \
  X(SR_BAD, "현재 상태에서 불가", F14, 250) \
  X(SR_PENDING, "접수됨: 준비/대기 중", F14, 250) \
  X(FR_NOSD, "SD 카드 없음", F14, 250) \
  X(FR_NOTFOUND, "파일 없음", F14, 250) \
  X(FR_EXISTS, "같은 이름이 있음", F14, 250) \
  X(FR_BADNAME, "이름이 올바르지 않음", F14, 250) \
  X(FR_IO, "SD 읽기·쓰기 오류", F14, 250) \
  X(FR_CORRUPT, "파일이 손상됨", F14, 250) \
  X(FR_FULL, "SD 용량 부족", F14, 250) \
  X(FR_BUSY, "다른 작업 중", F14, 250) \
  X(SET_RANGE, "허용 범위 밖 값", F14, 250) \
  X(SET_BUSY, "구동 중에는 변경 불가", F14, 250) \
  X(SET_IO, "저장 실패", F14, 250) \
  X(T_SAVED, "저장했습니다", F14, 250) \
  X(T_DELETED, "삭제했습니다", F14, 250) \
  X(T_LOADED, "열었습니다 · 시작하지 않음", F14, 250) \
  X(T_ACKED, "오류 해제 · 자동 재시작 없음", F14, 250) \
  X(T_ACK_FAIL, "해제 못함 · 원인을 확인하세요", F14, 250) \
  X(T_DISCARDED, "변경을 버렸습니다", F14, 250) \
  X(T_APPLIED, "적용했습니다", F14, 250) \
  X(T_NO_HOOK, "저장 기능이 연결되지 않음", F14, 250) \
  X(T_NO_PROGRAM, "열린 프로그램 없음", F14, 250) \
  X(T_PREVIEW_FAIL, "24점/오차5 이내 불가 · 값 확인", F14, 250) \
  X(T_CAL_WAIT, "정지 상태에서만 보정", F14, 250) \
  X(T_REC_BUSY, "녹화 중에는 먼저 정지", F14, 250) \
  X(T_PAIR_FAIL, "페어링을 열 수 없음", F14, 250) \
  X(T_RESET_OK, "설정값을 초기화했습니다", F14, 250) \
  /* ---- fault dialog ---- */ \
  X(FLT_TITLE, "오류 발생", F16B, 200) \
  X(FLT_NOTE, "정지되었습니다. 해제해도 자동으로 다시 시작하지 않습니다.", F14, 0) \
  X(FLT_ACK, "오류 해제", F16B, 130) \
  /* ---- confirm dialogs ---- */ \
  X(CF_OPEN_TITLE, "프로그램 열기", F16B, 200) \
  X(CF_OPEN_MSG, "열기만 하며 시작하지 않습니다.", F14, 0) \
  X(CF_DEL_TITLE, "삭제 확인", F16B, 200) \
  X(CF_DEL_MSG, "되돌릴 수 없습니다. 삭제할까요?", F14, 0) \
  X(CF_DISCARD_TITLE, "저장하지 않은 변경", F16B, 200) \
  X(CF_DISCARD_MSG, "저장하지 않은 변경이 있습니다. 버리고 계속할까요?", F14, 0) \
  X(CF_KEEP, "돌아가기", F16, 120) \
  X(CF_OVERWRITE_TITLE, "같은 이름이 있습니다", F16B, 240) \
  X(CF_OVERWRITE_MSG, "기존 파일을 덮어쓸까요?", F14, 0) \
  X(CF_OVERWRITE, "덮어쓰기", F16B, 120) \
  X(CF_UNPAIR_TITLE, "등록 해제", F16B, 200) \
  X(CF_UNPAIR_MSG, "리모컨 등록을 해제할까요? 해제하면 리모컨으로 시작할 수 없습니다.", F14, 0) \
  X(CF_NOMINAL_TITLE, "공칭 환산으로 구동 허용", F16B, 260) \
  X(CF_NOMINAL_MSG, "전류가 실측 보정되지 않아 트립 보호가 부정확할 수 있습니다. 그래도 허용할까요?", F14, 0) \
  X(CF_RESET_TITLE, "설정값 초기화", F16B, 200) \
  X(CF_RESET_MSG, "설정값을 공장값으로 되돌립니다.\n영점·전류 기준·PID·한계값도 초기화됩니다.\n프로그램·터치·리모컨 등록·Wi-Fi는 유지.", F14, 0) \
  X(CF_ALLOW, "허용", F16B, 120) \
  X(CF_RESET, "초기화", F16B, 120) \
  /* ---- program list ---- */ \
  X(PL_TITLE, "프로그램", F16B, 120) \
  X(PL_EMPTY, "프로그램이 없습니다", F16, 250) \
  X(PL_EMPTY2, "만들기 또는 기록으로 새로 만드세요", F14, 290) \
  X(PL_SD1, "SD 카드가 없습니다", F16B, 250) \
  X(PL_SD2, "카드를 넣고 다시 확인하세요", F14, 290) \
  X(PL_ERR1, "SD 카드를 읽을 수 없습니다", F16B, 290) \
  X(PL_ERR2, "카드 상태를 확인하고 다시 시도하세요", F14, 300) \
  X(PL_RECHECK, "다시 확인", F16B, 110) \
  X(PL_FOLDER, "폴더", F12, 36) \
  X(PL_PAGE_FMT, "%d/%d", F14, 50) \
  X(PL_OPEN_MSG, "'%s' 프로그램을 엽니다.", F14, 0) \
  /* ---- program detail ---- */ \
  X(PD_TITLE, "프로그램 정보", F16B, 160) \
  X(PD_RUN, "시작 압력 준비", F12, 88) \
  X(PD_EDIT, "편집", F16, 56) \
  X(PD_DELETE, "삭제", F16, 56) \
  X(PD_TIMES, "지속 %s초 · 딜레이 %s초", F14, 200) \
  X(PD_SRC_KNOT, "노트 프로파일 %d개", F14, 150) \
  X(PD_SRC_WAVE, "파형", F14, 150) \
  X(PD_SRC_REC, "녹화 데이터", F14, 150) \
  X(PD_RANGE, "압력 %s ~ %s cmH2O", F14, 200) \
  X(PD_DEL_MSG, "'%s' 삭제", F14, 0) \
  /* ---- program run ---- */ \
  X(PR_TITLE, "프로그램 실행", F16B, 160) \
  X(PH_NONE, "없음", F14, 100) \
  X(PH_READY, "준비", F14, 100) \
  X(PH_DELAY, "딜레이", F14, 100) \
  X(PH_RUNNING, "실행", F14, 100) \
  X(PH_DONE, "완료", F14, 100) \
  X(PH_ALIGN, "조정", F14, 100) \
  X(PH_HOLD, "유지", F14, 100) \
    X(PR_T_TOTAL, "총", F16, 50) \
  X(PR_T_DELAY, "딜레이", F16, 54) \
  X(PR_T_ELAPSED, "경과", F16, 54) \
  X(PR_T_DONE, "완료", F16, 54) \
  X(PR_E_SEC, "초", F16, 180) \
  X(PR_E_OF, "/ %s초", F16, 180) \
  X(PR_E_DELAY, "초 · 딜레이 %s초", F16, 180) \
  X(PR_ARM_OFF, "리모컨 시작 허용: 꺼짐", F14, 200) \
  X(PR_ARM_ON, "리모컨 시작 허용: 켜짐", F14, 200) \
  X(PR_ARM_NOPAIR, "리모컨 미등록", F14, 200) \
  X(PR_PRESS_FMT, "압력 %s", F12, 60) \
  X(PR_TARGET_FMT, "목표 %s", F12, 60) \
  /* ---- create hub / editors ---- */ \
  X(CR_TITLE, "프로그램 만들기", F16B, 200) \
  X(CR_KNOT, "노트 프로파일", F16B, 130) \
  X(CR_KNOT_D, "시계 위치마다\n압력을 정합니다", F12, 130) \
  X(CR_WAVE, "파형", F16B, 130) \
  X(CR_WAVE_D, "상한·하한 사이를\n반복합니다", F12, 130) \
  X(CR_NOTE, "녹화는 프로그램 목록의 기록을 사용하세요", F14, 300) \
  X(ED_KNOT_TITLE, "노트 프로파일", F16B, 150) \
  X(ED_WAVE_TITLE, "파형", F16B, 150) \
  X(ED_PAGE, "%d/%d", F14, 50) \
  X(ED_PREV, "이전", F16, 64) \
  X(ED_NEXT, "다음", F16, 64) \
  X(ED_SAVE, "저장", F16B, 80) \
  X(F_START_HOUR, "시작 지점", F12, 90) \
  X(F_DIR, "방향", F12, 90) \
  X(F_TRAVEL, "이동각", F12, 90) \
  X(F_SMOOTH, "평활도", F12, 90) \
  X(F_DURATION, "지속시간", F12, 90) \
  X(F_DELAY, "시작 지연", F12, 90) \
  X(F_KNOT_FMT, "노트%d · %d시", F12, 90) \
  X(F_WAVE_LO, "하한", F12, 90) \
  X(F_WAVE_HI, "상한", F12, 90) \
  X(F_WAVE_START, "시작 위치", F12, 90) \
  X(F_WAVE_END, "끝 위치", F12, 90) \
  X(F_WAVE_SUP, "지지 보상", F12, 90) \
  X(V_CW, "시계", F16B, 90) \
  X(V_CCW, "반시계", F16B, 90) \
  X(V_DEG_FMT, "%d°", F16B, 90) \
  X(V_PCT_FMT, "%d%%", F16B, 90) \
  X(V_SEC_FMT, "%s초", F16B, 90) \
  X(V_CLOCK_FMT, "%s시", F16B, 90) \
  X(U_SEC, "초", F14, 94) \
  X(U_DEG, "°", F14, 94) \
  X(U_PCT, "%", F14, 94) \
  X(U_PRESS, "cmH2O", F14, 94) \
  X(U_CLOCK, "시", F14, 94) \
  X(U_MS, "ms", F14, 94) \
  X(U_US, "us", F14, 94) \
  X(U_MV, "mV", F14, 94) \
  X(U_MVA, "mV/A", F14, 94) \
  X(U_MA, "mA", F14, 94) \
  X(U_MSMM, "ms/mmH2O", F12, 84) \
  X(ED_PREVIEW_BAD, "미리보기 불가", F14, 120) \
  X(ED_REC_TITLE, "녹화 편집", F16B, 150) \
  X(LOCK_CHIP, "구동 중 잠김", F12, 70) \
  X(ED_REC_NOTE, "녹화 데이터는 지속시간·딜레이만 바꿀 수 있습니다", F14, 0) \
  /* ---- edit panel / keypad / keyboard / save ---- */ \
  X(EP_RANGE, "범위 %s ~ %s", F12, 200) \
  X(EP_STEP, "단위", F12, 40) \
  X(EP_KEYPAD, "키패드", F16, 90) \
  X(EP_MINUS, "-", F20B, 40) \
  X(EP_PLUS, "+", F20B, 40) \
  X(KP_C, "C", F16B, 60) \
  X(KP_BS, "←", F16B, 60) \
  X(KP_OK, "✓", F16B, 60) \
  X(KP_SIGN, "±", F16B, 60) \
  X(KP_RANGE, "범위\n%s ~ %s", F12, 0) \
  X(KP_ERR_RANGE, "범위 밖입니다", F12, 0) \
  X(KP_ERR_EMPTY, "숫자를 입력하세요", F12, 0) \
  X(KP_ERR_NEG, "음수는 입력할 수 없음", F12, 0) \
  X(KP_ERR_DEC, "소수점을 쓸 수 없음", F12, 0) \
  X(KP_ERR_QUANT, "단위에 맞지 않음", F12, 0) \
  X(KP_ERR_FORM, "숫자 형식 오류", F12, 0) \
  X(KP_ERR_LEN, "입력이 너무 김", F12, 0) \
  X(KP_ERR_DECN, "소수 자리 초과", F12, 0) \
  X(KB_SHIFT, "Aa", F16B, 44) \
  X(KB_BS, "←", F16B, 44) \
  X(KB_CLEAR, "C", F16B, 44) \
  X(KB_OK, "✓ 확인", F16B, 200) \
  X(KB_HINT, "영문·숫자·-·_ 만 가능 (한글 불가)", F12, 290) \
  X(KB_ERR_NAME, "이름은 영문/숫자/-/_ 1~24자", F12, 290) \
  X(KB_ERR_LEN, "이름이 너무 깁니다", F12, 290) \
  X(KB_COUNT_FMT, "%d/%d", F12, 40) \
  X(SV_TITLE, "프로그램 저장", F16B, 200) \
  X(SV_NAME, "이름", F12, 60) \
  X(SV_NAME_EMPTY, "눌러서 이름 입력", F16B, 260) \
  X(SV_FOLDER_FMT, "저장 위치: %s", F14, 280) \
  X(SV_ROOT, "(최상위)", F14, 100) \
  X(SV_NAME_FIRST, "먼저 이름을 입력하세요", F12, 280) \
  /* ---- record ---- */ \
  X(RC_TITLE, "기록", F16B, 120) \
  X(RC_HINT1, "현재 압력을 시간에 따라 기록합니다.", F14, 290) \
  X(RC_HINT2, "기록만 하며 밸브는 움직이지 않습니다.", F14, 290) \
  X(RC_START, "녹화 시작", F16B, 200) \
  X(RC_STOP, "녹화 정지", F16B, 200) \
  X(RC_ELAPSED, "녹화 중 %s / %s초", F16, 200) \
  X(RC_RESULT, "녹화 결과 (300점)", F14, 200) \
  X(RC_SAVE, "저장", F16B, 72) \
  X(RC_AGAIN, "다시 기록", F16, 80) \
  X(RC_DISCARD, "버리기", F16, 64) \
  X(RC_FAIL, "녹화 데이터를 만들지 못함", F14, 250) \
  /* ---- settings hub ---- */ \
  X(SET_TITLE, "설정", F16B, 120) \
  X(SH_ZERO, "압력 영점", F16B, 130) \
  X(SH_CUR, "자동 보정", F16B, 130) \
  X(SH_CTRL, "제어 설정", F16B, 130) \
  X(SH_LIMITS, "한계값", F16B, 130) \
  X(SH_PAIR, "리모컨", F16B, 130) \
  X(SH_TOUCH, "터치 보정", F16B, 130) \
  X(SH_VALVE, "밸브 직접 구동", F16B, 130) \
  X(SH_INFO, "기기 정보", F16B, 130) \
  X(SH_HELP, "도움말", F16B, 130) \
  /* ---- calibration: pressure zero ---- */ \
  X(CP_TITLE, "압력 영점", F16B, 160) \
  X(CP_INTRO, "배관을 대기에 열고 압력이 안정되면\n영점을 측정하십시오. 밸브는 움직이지 않습니다.", F12, 0) \
  X(CP_STATE_OK, "영점: 설정됨", F14, 140) \
  X(CP_STATE_NO, "영점: 필요", F14, 140) \
  X(CP_PROGRESS, "측정 중 %d/%d", F14, 200) \
  X(CP_RESULT, "완료 · 오프셋 %s Pa", F14, 250) \
  X(CP_FAILED, "실패", F16B, 100) \
  X(CP_CANCEL, "취소", F16, 90) \
  X(CP_START, "영점 측정", F16B, 90) \
  X(CP_AGAIN, "다시 측정", F16B, 100) \
  /* ---- calibration: current ---- */ \
  X(CC_TITLE, "전류 보정", F16B, 160) \
  X(CC_WARN, "공칭 환산값입니다 · 실측 보정이 아닙니다", F14, 300) \
  X(CC_INFO, "ACS712-05B 공칭: 185 mV/A · 중점 2500 mV · 트립 750 mA. 트립은 오류가 아니라 그 방향만 막습니다.", F12, 0) \
  X(CC_STATE_NOM, "공칭 환산 · 영점 없음", F12, 0) \
  X(CC_STATE_ZERO, "영점 취득함 %s mV", F12, 0) \
  X(CC_ZERO_BTN, "영점 취득", F16B, 100) \
  X(CC_PROGRESS, "취득 중 %d/%d", F12, 0) \
  X(CC_DONE, "취득 완료 %s mV", F12, 0) \
  X(F_CUR_MVA, "감도", F12, 90) \
  X(F_CUR_DIV, "분압비", F12, 90) \
  X(F_CUR_MID, "중점", F12, 90) \
  X(F_CUR_TRIP, "트립", F12, 90) \
  X(F_CUR_ACK, "공칭 구동", F12, 90) \
  X(V_ALLOWED, "허용", F16B, 90) \
  X(V_BLOCKED, "차단", F16B, 90) \
  /* ---- 수동 설정 안내 ---- */ \
  X(PARAM_NOTE, "수동 설정 · 저장 시 검증", F12, 296) \
  X(ESC_NOTE, "탈출 속도: 중립 대비 PWM 편차 (회전 속도 아님)", F12, 296) \
  X(PARAM_LOCK, "구동·보정 중에는 변경할 수 없음", F12, 296) \
  X(PARAM_DIRTY, "변경됨 · 저장 / 뒤로: 버림", F12, 296) \
  X(PARAM_STALE, "설정이 바뀜 · 뒤로 간 뒤 다시 여세요", F14, 304) \
  X(PARAM_ZERO_DIRTY, "영점 전 변경을 저장하거나 버리세요", F14, 248) \
  X(PARAM_UNITS, "계수 단위 mm=mmH2O · 저장 시 검증", F12, 296) \
  X(PARAM_RESET, "PID 0: 계수·모델 초기화", F12, 296) \
  X(PARAM_RESET_EDIT, "PID 0=계수·모델 초기화", F12, 168) \
  X(PARAM_DETACH, "PWM 해제는 전원 차단이 아닙니다", F12, 296) \
  X(PARAM_I2C, "I2C 주소: 10진수 · 대기 0=없음", F12, 296) \
  X(PARAM_RESERVED, "밝기: 미연결 · 구형이득: 미사용", F12, 296) \
  X(PARAM_MODE, "구형이득 미사용 · 0=시간 1=속도", F12, 296) \
  X(PARAM_MODE_SEL, "제어 방식 · 0=시간 1=속도", F12, 296) \
  X(PARAM_SPD_UNITS, "us=중립 대비 PWM 편차 · 회전수 아님", F12, 296) \
  X(PARAM_SPD_MODEL, "자동 보정 측정값 · mm/s/us=시작편차 위 기울기", F12, 296) \
  X(PARAM_SPD_START, "시작편차=측정 불감구간 보상 · 주기=명령 구간", F12, 296) \
  X(PARAM_SPD_LIMIT, "최대편차는 PWM 편차 이하 · 최소 미만은 중립", F12, 296) \
  X(PARAM_SPD_RESET_EDIT, "속도PID 0=계수·모델 초기화", F12, 168) \
  X(PARAM_CURRENT_CONFIRM, "전류 기준을 취득합니다.\n밸브는 움직이지 않습니다.\n정지 전류가 0A인 것은 아닙니다.", F14, 0) \
  /* ---- control params / limits ---- */ \
  X(CT_TITLE, "제어 설정", F16B, 170) \
  X(CT_WARN, "미측정 · 자동 보정 후 적용하십시오", F14, 300) \
  X(CT_NOTE, "Kp ms/mmH2O · Ki ms/(mmH2O·s)\nKd ms·s/mmH2O · 시간 s", F12, 0) \
  X(F_DEADBAND, "불감대", F12, 90) \
  X(F_GAIN, "펄스 이득", F12, 90) \
  X(F_PULSE_US, "펄스 속도", F12, 90) \
  X(F_PMIN, "최소 펄스", F12, 90) \
  X(F_PMAX, "최대 펄스", F12, 90) \
  X(F_SETTLE, "안정화 대기", F12, 90) \
  X(F_JOGMAX, "조그 최대", F12, 90) \
  X(F_INVERT, "방향 반전", F12, 90) \
  X(V_INV_NO, "기본", F16B, 90) \
  X(V_INV_YES, "반전", F16B, 90) \
  X(V_MS_FMT, "%s ms", F16B, 90) \
  X(V_US_FMT, "%s us", F16B, 90) \
  X(LM_TITLE, "한계값", F16B, 120) \
  X(LM_NOTE, "목표 압력과 그래프 표시 범위", F12, 0) \
  X(LM_SCALE, "목표·표시 최대", F14, 146) \
  /* ---- pairing ---- */ \
  X(PA_TITLE, "리모컨 페어링", F16B, 180) \
  X(PA_UNPAIRED, "등록된 리모컨 없음", F20B, 290) \
  X(PA_PAIRED, "리모컨이 등록되어 있습니다", F16, 290) \
  X(PA_NOTE_UNPAIRED, "등록 창을 연 뒤 리모컨의 등록 동작을 진행하십시오. 연결만으로 제어를 시작하지 않습니다.", F14, 0) \
  X(PA_NOTE_PAIRED, "프로그램 실행 대기·완료 화면에서 적격 새 버튼 입력이 시작을 요청합니다. 정지·화면 이탈은 시작 자격을 취소합니다.", F14, 0) \
  X(PA_OPEN, "페어링 시작", F16B, 130) \
  X(PA_UNPAIR, "등록 해제", F16, 110) \
  X(PA_WINDOW, "리모컨 버튼을 3초 이상 길게 누르세요", F14, 300) \
  X(PA_LEFT, "남은 시간 %d초", F16B, 200) \
  X(PA_CANCEL, "취소", F16, 90) \
  X(PA_SAS_TITLE, "확인 번호", F14, 100) \
  X(PA_SAS_WARN, "리모컨에 표시된 6자리와 완전히 같을 때만 맞음", F14, 0) \
  X(PA_MATCH, "맞음", F16B, 120) \
  X(PA_NOMATCH, "아님", F16B, 120) \
  X(PA_DONE, "페어링 완료", F16B, 200) \
  X(PA_FAIL, "페어링 실패", F16B, 200) \
  X(PA_TIMEOUT, "시간이 지나 취소됨", F16B, 250) \
  X(PA_REJECT, "취소됨 (번호 불일치)", F16B, 250) \
  X(PA_UNPAIRED_DONE, "등록을 해제했습니다", F16B, 250) \
  X(PA_RETRY, "다시 시도", F16B, 130) \
  /* ---- touch calibration ---- */ \
  X(TC_TITLE, "터치 보정", F16B, 150) \
  X(TC_INTRO, "부팅 때 화면을 길게 눌러도 진입합니다.\n먼저 손을 떼고 입력 점검을 기다립니다.\n그다음 표적을 차례로 눌렀다 떼십시오.", F14, 0) \
  X(TC_STEP_FMT, "기본 점 %d/5", F14, 118) \
  X(TC_DONE_FMT, "보정 오차 %s px · 검증 %s px", F16B, 304) \
  X(TC_BAD_FMT, "정확도 부족 · 오차 %s px", F16B, 250) \
  X(TC_SAVE, "저장", F16B, 90) \
  X(TC_AGAIN, "다시", F16, 90) \
  X(TC_NOHOOK, "저장 기능이 연결되지 않아 저장할 수 없음", F14, 0) \
  X(TC_NOTE, "입력 중 아무 곳을 2초 눌러 취소합니다.", F12, 250) \
  X(TC_DONE, "보정 완료", F20B, 304) \
  X(TC_SAVE_HINT, "저장을 눌러 적용하십시오", F14, 304) \
  X(TC_COUNTS_FMT, "사용 점 %d개 · 제외 %d · 불안정 %d", F12, 304) \
  X(TC_VAL_FMT, "검증 점 %d/3", F14, 118) \
  X(TC_EXTRA, "추가 보정 중", F14, 118) \
  X(TC_PRESS, "표적을 눌렀다 떼십시오", F14, 272) \
  X(TC_IMPROVING, "정확도를 높이고 있습니다\n표적을 눌러 주십시오", F14, 272) \
  X(TC_IMPROVING_FMT, "정확도를 높이고 있습니다 · 오차 %s px\n표적을 눌러 주십시오", F14, 272) \
  X(TC_VALIDATING, "보정 결과를 확인합니다\n표적을 눌러 주십시오", F14, 272) \
  X(TC_REJECT, "입력이 흔들렸습니다\n같은 표적을 다시 누르십시오", F14, 272) \
  X(TC_PAUSED, "일시 정지", F20B, 296) \
  X(TC_PAUSE_TIMEOUT, "표적을 15초 동안 누르지 않았습니다", F14, 296) \
  X(TC_PAUSE_UNSTABLE, "흔들린 입력이 3번 이어졌습니다", F14, 296) \
  X(TC_KEPT_FMT, "수집한 점 %d개와 보정 후보를 유지합니다", F14, 296) \
  X(TC_PAUSE_HINT, "짧게 누르면 계속합니다\n2초 길게 누르면 취소합니다", F16B, 296) \
  /* ---- info ---- */ \
  X(IN_TITLE, "기기 정보", F16B, 120) \
  X(IN_FW, "펌웨어", F14, 80) \
  X(IN_BOARD, "보드", F14, 80) \
  X(IN_PANEL, "패널", F14, 80) \
  X(IN_OUTPUT, "구동 출력", F14, 80) \
  X(IN_UPTIME, "가동 시간", F14, 80) \
  X(IN_HEAP, "여유 메모리", F14, 80) \
  X(IN_OUT_ON, "허용", F14, 150) \
  X(IN_OUT_OFF, "비활성 (구동 안 함)", F14, 190) \
  X(IN_DEFAULTS, "저장된 설정이 손상되어 기본값 사용 중", F12, 300) \
  X(IN_RESET, "설정값 초기화", F16, 130) \
  X(IN_UNKNOWN, "—", F14, 150) \
  X(IN_UPTIME_FMT, "%d시간 %d분 %d초", F14, 190) \
  X(IN_HEAP_FMT, "%d KB", F14, 150) \
  X(NEW_FOLDER, "새 폴더", F12, 68) \
  X(NEW_FILE, "새 파일", F12, 68) \
  X(SETUP_TITLE, "새 프로그램", F16B, 172) \
  X(SETUP_END, "종료 지점", F12, 140) \
  X(SETUP_POINTS, "점 편집", F16B, 140) \
  X(CLOCK_TITLE, "시계 점 편집", F16B, 172) \
  X(CLOCK_INTERP, "보간 설정", F14, 96) \
  X(CLOCK_PREV, "이전 점", F14, 96) \
  X(CLOCK_NEXT, "다음 점", F14, 96) \
  X(CLOCK_POS, "%d회전 %d시", F16B, 124) \
  X(CLOCK_INFO, "%d / %d 점", F14, 124) \
  X(CLOCK_TIME, "경과 %s초", F14, 124) \
  X(CLOCK_ORDER, "선택 %d° · 전체 %d°", F12, 304) \
  X(CLOCK_TRACKS, "안쪽 1회전 / 바깥 2회전", F12, 304) \
  X(INTERP_TITLE, "보간 설정", F16B, 172) \
  X(INTERP_STRENGTH, "보간 강도", F14, 144) \
  X(INTERP_POINTS, "점 편집", F16B, 140) \
  X(RUN_DONE, "완료", F16B, 216) \
  X(RUN_ELAPSED, "경과 %s / %s초", F14, 300) \
  X(RUN_ELAPSED_PROV, "경과 %s / %s초 · 임시 모델", F14, 300) \
  X(RUN_ELAPSED_LIM, "경과 %s / %s초 · 제한 모델", F14, 300) \
  X(PR_ALIGN, "시작 압력 조정·유지 중", F14, 300) \
  X(PR_ALIGN_PROV, "시작 압력 조정·유지 · 임시 모델", F14, 300) \
  X(PR_ALIGN_LIM, "시작 압력 조정·유지 · 제한 모델", F14, 300) \
  X(PR_ENDHOLD, "종점 압력 유지 중", F14, 300) \
  X(PR_ENDHOLD_PROV, "종점 압력 유지 · 임시 모델", F14, 300) \
  X(PR_ENDHOLD_LIM, "종점 압력 유지 · 제한 모델", F14, 300) \
  X(PR_START, "프로그램 시작", F16B, 200) \
  X(PR_ACK, "확인: 시작 압력 준비", F16B, 216) \
  X(AT_BASELINE_B, "기준 압력 확인 중", F16B, 300) \
  X(AT_OPEN_PULSE_B, "열림 시험 펄스", F16B, 300) \
  X(AT_OPEN_OBSERVE_B, "열림 지연 응답 관찰", F16B, 300) \
  X(AT_CLOSE_PULSE_B, "닫힘 시험 펄스", F16B, 300) \
  X(AT_CLOSE_OBSERVE_B, "닫힘 지연 응답 관찰", F16B, 300) \
  X(AT_SEEK_SETTLE_B, "작동 구간 탐색 · 안정 대기", F16B, 300) \
  X(AT_SEEK_BURST_B, "작동 구간 탐색 펄스", F16B, 300) \
  X(AT_REBASE_B, "탐색 후 기준 압력 확인", F16B, 300) \
  X(AT_DRIVING_B, "밸브 자동 구동 중", F16B, 300) \
  X(AT_SUBLINE, "시험 중 자동 구동 · 정지 가능", F12, 300) \
  X(AT_PHASE_TITLE, "지연 응답 측정", F16B, 296) \
  X(AT_WARNING, "배관·안전 한계 확인 · 밸브 자동 동작\n600ms 길게 시작 · 정지로 취소", F14, 0) \
  X(AT_REVIEW, "검토 Kp %s · Ki %s · Kd %s", F12, 0) \
  X(AT_REVIEW_SPD, "속도 Kp %s Ki %s Kd %s\n시작 열림 %d 닫힘 %d us", F12, 0) \
  X(AT_RATE_PULSE_B, "속도 시험 펄스", F16B, 300) \
  X(AT_RATE_SETTLE_B, "속도 시험 압력 안정 대기", F16B, 300) \
  X(AT_DIR_OPEN, "열림", F12, 0) \
  X(AT_DIR_CLOSE, "닫힘", F12, 0) \
  X(AT_FAIL_RATE, "%s\n%s %dus · %s ± %s cmH2O/s", F12, 0) \
  X(AT_FAIL_SPAN, "%s\n%s 시동 %d~%dus", F12, 0) \
  X(AT_FAIL_ROOM, "%s\n필요 %s · 여유 %s cmH2O", F12, 0) \
  X(AT_FAIL_RESP, "%s\n%s %dus · %s ± %s cmH2O", F12, 0) \
  X(AT_FAIL_CURV, "%s\n%s %dus · %s ± %s cmH2O/s/s", F12, 0) \
  X(AT_FAIL_STAT, "%s\n%s %s > %s", F12, 0) \
  X(AT_FAIL_PLAT, "%s\n상한 %s · 목표 %s cmH2O", F12, 0) \
  X(AT_ACTIVE, "%s\n시험 중 자동 구동 · 정지 가능", F14, 0) \
  X(PLOT_LIVE, "실측/목표 cmH2O", F12, 304) \
  X(PLOT_PROGRAM, "실측 / 목표 · 압력 cmH2O", F12, 304) \
  X(PLOT_MAX, "상단 %s", F12, 96) \
  X(PLOT_TIME, "0 / %s초", F12, 296) \
  X(AT_RUNNING, "자동 조정 중", F14, 212) \
  X(CLOCK_PRESS, "점 압력", F12, 128) \
  X(FAULT_REOPEN, "오류 · 확인", F14, 108) \
  X(PLOT_RANGE_TIME, "0~%s · 60초", F12, 108) \
  X(PID_SHORT, "PID 미측정", F12, 116) \
  X(TC_MODE, "기본 5점 · 필요하면 추가 점", F20B, 296) \
  X(TC_INSTRUCTION, "화면의 표적을 차례로\n누르고 떼십시오.", F16B, 0) \
  X(TC_SUPPORT, "부팅 때 길게 눌러도 진입합니다.\n실패하면 기존 보정값을 유지합니다.", F12, 0) \
  X(TR_HEAD, "화면에서 손을 떼십시오.", F20B, 296) \
  X(TR_PRESS_WARN, "눌림이 계속 감지됩니다.", F16B, 296) \
  X(TR_CHECK_BODY, "안정된 해제 입력을 점검합니다.\n확인하지 못하면 보정을 중단합니다.", F14, 0) \
  X(TR_PRESERVE, "기존 보정값은 유지됩니다.", F16B, 296) \
  X(TR_CHECKING, "입력 상태 확인 중", F14, 210) \
  X(TR_HOLD_CANCEL, "2초 길게 취소", F12, 108) \
  X(TR_STOP_CANCEL, "취소", F20B, 72) \
  X(PLOT_MEASURED, "실측 cmH2O", F12, 108) \
  X(PLOT_TARGET, "목표", F12, 76) \
  X(PLOT_REQUEST, "요청 목표", F12, 76) \
  X(PLOT_CURVE, "목표 곡선 · cmH2O", F12, 200) \
  /* ---- R22J212 periodic current-threshold reversal ---- */ \
  X(SH_JAM, "전류 역방향", F16B, 130) \
  X(JM_TITLE, "전류 역방향 설정", F16B, 144) \
  X(JM_F_ENABLE, "전류 역방향 사용", F14, 280) \
  X(JM_F_DETECT, "감지 전류 mA", F14, 280) \
  X(JM_F_REV_MS, "역방향 시간 ms", F14, 280) \
  X(JM_F_PERIOD, "확인 주기 ms", F14, 280) \
  X(JM_F_NOISE_MULT, "잡음 폭 배수", F14, 280) \
  X(JM_F_OBSERVATION, "압력 관측(ms)", F14, 280) \
  X(JM_NOTE_AUTO, "배수↑: 무응답 폭↑ / 관측은 별도", F12, 296) \
  X(JM_V_OFF, "꺼짐", F16B, 130) \
  X(JM_V_ON, "켜짐", F16B, 130) \
  X(JM_NOTE, "전류 이상 + 압력 응답 없을 때 역방향", F12, 296) \
  X(JM_ST_OFF, "상태: 꺼짐 (일반 제어만)", F12, 296) \
  X(JM_ST_TIME, "상태: 시간 방식에서는 동작하지 않음", F12, 296) \
  X(JM_ST_IDLE, "상태: 대기 (구동 중 주기마다 전류 확인)", F12, 296) \
  X(JM_ST_TRIP, "감지 전류가 차단 전류 이상: 동작하지 않음", F12, 296) \
  X(JM_ST_PERIOD, "주기가 순서보다 짧음: 실제 간격이 더 김", F12, 296) \
  X(JM_ST_LOCK, "차단 전류 도달: 이번 실행 역방향 중지", F12, 296) \
  X(JM_ST_NATIVE, "역방향 타이머 준비 안 됨: 일반 제어만", F12, 296) \
  X(JM_ST_NEUTRAL, "전류 감지: 역방향 %d회째 중립", F12, 296) \
  X(JM_ST_REVERSE, "역방향 %d회째 구동 중", F12, 296) \
  X(JM_ST_RESUME, "역방향 %d회째: 중립 후 제어 재개", F12, 296) \
  X(JM_ST_DONE, "역방향 %d회: 제어 재개", F12, 296) \
  X(JM_C_STOP, "역방향 취소: 정지", F12, 296) \
  X(JM_C_CURRENT, "역방향 취소: 전류 보호", F12, 296) \
  X(JM_C_PRESSURE, "역방향 취소: 압력 센서", F12, 296) \
  X(JM_C_PROTECT, "역방향 취소: 방향 보호", F12, 296) \
  X(JM_C_LIMIT, "역방향 취소: 압력 한계", F12, 296) \
  X(JM_C_EXPIRED, "역방향 취소: 시간 만료", F12, 296) \
  X(JM_C_FAULT, "역방향 취소: 오류", F12, 296) \
  X(JM_C_GATE, "역방향 취소: 출력 거부", F12, 296) \
  X(JM_C_NATIVE, "역방향 취소: 타이머 오류", F12, 296) \
  X(JM_C_LATE, "역방향 취소: 전류 확인 시간 지남", F12, 296) \
  /* ---- PID / raw recovery / eight actual Help topics ---- */ \
  X(PID_REQUIRED, "PID 미측정: 자동 보정이 필요합니다", F14, 0) \
  X(SET_PROVISIONAL, "임시 적용: 저장 안 함 (재부팅 시 사라짐)", F14, 0) \
  X(SET_SAVED_LIMITED, "제한 모델 저장됨 (경고 유지)", F14, 0) \
  X(PID_KP, "Kp", F12, 90) \
  X(PID_KI, "Ki", F12, 90) \
  X(PID_KD, "Kd", F12, 90) \
  X(PID_DELAY, "지연 시간 s", F12, 90) \
  X(PID_TAU, "시정수 s", F12, 90) \
  X(PID_WAIT, "응답 대기 s", F12, 90) \
  X(PID_DASH20, "—", F20B, 120) \
  X(PID_DASH, "—", F16B, 90) \
  X(PID_UNMEASURED, "미측정 · 자동 보정 후 적용하십시오", F14, 300) \
  X(PID_VALID, "식별된 PID · 읽기 전용", F14, 300) \
  X(AT_TITLE, "PID 자동 조정", F16B, 172) \
  X(AT_TITLE_SPD, "속도 PID 자동 조정", F16B, 172) \
  X(AT_HOLD, "길게 눌러 시작", F14, 128) \
  X(AT_APPLY, "적용", F16B, 70) \
  X(AT_READY, "진입만으로 구동하지 않습니다", F14, 300) \
  X(AT_VALUES, "압력 %s / 목표 %s cmH2O", F14, 300) \
  X(TR_REMOVE, "손과 물체를 떼십시오.\n입력을 자동 점검합니다.\n안정된 해제 입력을 확인한 뒤\n표적을 차례로 누르십시오.", F16, 0) \
  X(TR_FAIL, "입력 복구를 중단했습니다.\n접촉·배선·잡음을 확인하십시오.\n해제를 확인하지 못하면\n보정값을 저장하지 않습니다.", F16, 0) \
  X(TR_KEEP, "이전 보정값을 유지합니다.\n짧게 누르면 다시 · 2초 길게 누르면 나가기", F14, 0) \
  X(HP_TITLE, "도움말", F16B, 120) \
  X(HP_P1_T, "처음 사용·압력 영점", F16B, 300) \
  X(HP_P1_B, "배관과 전류 보호 상태를 확인하십시오. 압력 영점은 배관을 대기에 열고 구동 정지 후 취득합니다. 센서가 오래되거나 기준이 없으면 시작할 수 없습니다. 정지해도 압력 유지는 보장되지 않습니다.", F14, 0) \
  X(HP_P1_C, "전류 보정은 일반 사용자 작업이 아닙니다. 서보 정지는 전류 0A를 뜻하지 않습니다. 기존 전류 기준을 바꾸거나 정지 전류를 영점으로 잡지 마십시오.", F14, 0) \
  X(HP_P2_T, "수동 운전", F16B, 300) \
  X(HP_P2_B, "수동 화면에서 목표를 정합니다. 시작을 0.6초 이상 길게 눌러야 압력 유지가 시작됩니다. 사용할 모델이 없으면 기본 P 제어로 시작합니다.", F14, 0) \
  X(HP_P2_C, "작은 버튼은 0.1, 큰 버튼은 1cmH2O씩 바꿉니다. 슬라이더·키패드도 목표 압력 조작이며 밸브 위치가 아닙니다. 정지는 구동만 취소하며 자동 감압하지 않습니다.", F14, 0) \
  X(HP_P3_T, "시계 프로그램·보간", F16B, 300) \
  X(HP_P3_B, "새 파일에서 시작·종료 지점과 방향·시간을 정합니다. 시계 점은 안쪽 첫 회전, 바깥 둘째 회전 순서입니다. 압력은 각 점의 숫자로 편집하며 반지름은 압력이 아닙니다.", F14, 0) \
  X(HP_P3_C, "평활도 0은 선형, 100은 PCHIP 보간입니다. 노트 순서와 압력 범위를 검토하고 저장하십시오. 편집이 끝나지 않았거나 잘못된 프로그램은 실행하지 않습니다.", F14, 0) \
  X(HP_P4_T, "실행·완료·다시 시작", F16B, 300) \
  X(HP_P4_B, "파일 열기는 구동을 시작하지 않습니다. 시작 압력 준비를 누르면 시작 압력까지 구동합니다. 프로그램 시작을 길게 눌러야 시간표가 시작됩니다. 지연이 있으면 지연 뒤 시간표를 따릅니다. 완료하면 끝 압력을 유지하며 자동으로 반복하지 않습니다.", F14, 0) \
  X(HP_P4_C, "확인을 누르면 시작 압력으로 되돌려 다시 시작할 준비를 하며 시작하지는 않습니다. 실측 이력은 지우지 않습니다. 완료 유지 중 적격 리모컨 입력은 처음부터 다시 시작합니다. 저장 프로그램과 목표 곡선은 지워지지 않습니다.", F14, 0) \
  X(HP_P5_T, "PID·자동 보정", F16B, 300) \
  X(HP_P5_B, "자동 보정 화면 진입과 목표 변경만으로는 움직이지 않습니다. 안전한 목표를 정하고 시작을 0.6초 길게 누르십시오. 시험 중 밸브가 자동으로 움직입니다.", F14, 0) \
  X(HP_P5_C, "실측·사용 가능한 LIMITED는 자동 저장·읽기 확인합니다. 출처·경고를 유지합니다. 최종 저장 결정 전 STOP은 취소합니다. 결정 후 STOP도 즉시 정지합니다. 정지 중 저장 결과·오류·상태 불명을 표시하며 자동 재시작하지 않습니다.", F14, 0) \
  X(HP_P6_T, "ESP-NOW 리모컨", F16B, 300) \
  X(HP_P6_B, "리모컨 화면에서 등록합니다. 프로그램 실행 화면을 열어 둔 경우 적격 새 버튼 입력은 대기 중이나 완료 유지 중에 처음부터 시작하며 실행 중에는 무시됩니다. 홈 진입이나 무선 재연결만으로 시작하지 않습니다.", F14, 0) \
  X(HP_P6_C, "완료 때 일반 시작 허용은 해제되지만 현재 실행 화면의 새 시작 자격은 유지됩니다. 명시적 정지·오류·화면 이탈·부팅은 그 자격을 취소합니다. 자동 보정은 리모컨 시작 대상이 아닙니다.", F14, 0) \
  X(HP_P7_T, "방향 보호·오류", F16B, 300) \
  X(HP_P7_B, "전류 보호가 작동하면 그 방향의 구동을 막습니다. 반대 방향도 신선한 센서와 보호 조건을 만족해야 구동합니다.", F14, 0) \
  X(HP_P7_C, "목표·표시 최대는 최대 2000cmH2O이며 목표 입력과 그래프에 적용합니다. 센서 오류는 정지·오류를 표시하고 자동으로 다시 시작하지 않습니다.", F14, 0) \
  X(HP_P8_T, "부팅 터치 보정·문제 해결", F16B, 300) \
  X(HP_P8_B, "부팅 직후 화면을 0.6초 이상 누르면 입력 복구로 들어갑니다. 손과 물체를 떼고 해제 점검을 기다리십시오. 계속 눌림·잡음·배선 이상이면 안전하게 중단합니다.", F14, 0) \
  X(HP_P8_C, "해제 뒤 표적을 눌렀다 떼십시오. 정확도가 부족하면 추가 표적과 검증 표적이 이어지고, 검증을 통과하면 멈추고 저장을 묻습니다. 아무 곳을 2초 누르면 취소합니다. 저장해야 적용되며 취소·정지·실패는 이전 값을 유지합니다.", F14, 0) \
  X(HP_I1, "처음 사용·압력 영점", F14, 286) \
  X(HP_I2, "수동 운전", F14, 286) \
  X(HP_I3, "시계 프로그램·보간", F14, 286) \
  X(HP_I4, "실행·완료·다시 시작", F14, 286) \
  X(HP_I5, "PID·자동 보정", F14, 286) \
  X(HP_I6, "ESP-NOW 리모컨", F14, 286) \
  X(HP_I7, "방향 보호·오류", F14, 286) \
  X(HP_I8, "부팅 터치 보정·문제 해결", F14, 286) \
  /* ---- R322 settings hub / functional menus ---- */ \
  X(SH_DIAG, "진단", F16B, 130) \
  X(SH_CONN, "연결", F16B, 130) \
  X(SA_TITLE, "고급 설정", F16B, 200) \
  X(SH_RUNNOTE, "운전 중: 보기만 가능 · 정지는 운전 화면에서", F12, 0) \
  X(SM_DIRTY, "변경됨 · 저장 / 뒤로: 확인 후 버림", F12, 296) \
  X(SM_LOCK, "운전 중에는 보기만 가능 (변경은 정지 후)", F12, 296) \
  X(SM_W_ADDR, "경고: 대기·관로 센서 주소가 같음 (저장은 가능)", F12, 296) \
  X(SM_W_JAM, "경고: 감지 전류가 트립 이상 (저장은 가능)", F12, 296) \
  X(SM_V_OPEN, "열기", F14, 120) \
  X(SM_V_DONE, "취득됨", F14, 120) \
  X(SM_V_NOTYET, "미취득", F14, 120) \
  X(SM_V_ALLOW, "허용", F14, 120) \
  X(SM_V_DENY, "안 함", F14, 120) \
  X(SM_V_RESET, "초기화", F14, 120) \
  X(SM_V_NOTUNE, "없음", F14, 120) \
  X(SM_SPD_RESET_T, "속도 PID 초기화", F16B, 260) \
  X(SM_SPD_RESET_M, "속도 PID 계수와 모델을 지웁니다. 저장해야 적용됩니다. 계속할까요?", F14, 0) \
  X(SM_PAGE_FMT, "%d/%d", F14, 52) \
  /* ---- R322 model status / diagnostics ---- */ \
  X(MO_TITLE, "모델 상태", F16B, 200) \
  X(MO_L_SRC, "계수 출처", F12, 96) \
  X(MO_L_WHY, "제한 이유", F12, 96) \
  X(MO_L_MAN, "직접 수정", F12, 96) \
  X(MO_L_JAM, "역방향 압력 확인", F12, 96) \
  X(MO_L_EVID, "근거", F12, 96) \
  X(MO_SRC_NONE, "없음", F12, 200) \
  X(MO_SRC_ID, "측정", F12, 200) \
  X(MO_SRC_USER, "직접 입력", F12, 200) \
  X(MO_SRC_RET, "이전 값 유지", F12, 200) \
  X(MO_SRC_INIT, "초기값", F12, 200) \
  X(MO_SRC_PART, "부분 측정", F12, 200) \
  X(MO_EV_LIVE, "방금 보정한 결과", F12, 200) \
  X(MO_EV_SAVED, "저장된 보정 기록", F12, 200) \
  X(MO_EV_UNKNOWN, "알 수 없음: 보정 기록 없음", F12, 200) \
  X(MO_EV_TORN, "알 수 없음: 기록 손상", F12, 200) \
  X(MO_EV_MISMATCH, "알 수 없음: 현재 계수와 다름", F12, 200) \
  X(MO_EV_VERSION, "알 수 없음: 기록 형식 모름", F12, 200) \
  X(MO_WHY_NONE, "제한 없음", F12, 200) \
  X(MO_WHY_UNKNOWN, "알 수 없음", F12, 200) \
  X(MO_MAN_NONE, "없음", F12, 200) \
  X(MO_JAM_OK, "모델 근거 있음", F12, 200) \
  X(MO_JAM_MANUAL, "직접 입력 모델이라 근거 없음: 압력 확인 생략, 역방향 안 함", F12, 0) \
  X(MO_JAM_NOMODEL, "모델 없음: 압력 확인 근거 없음, 역방향 안 함", F12, 0) \
  X(LR_OPEN, "열림 방향 미측정", F12, 0) \
  X(LR_CLOSE, "닫힘 방향 미측정", F12, 0) \
  X(LR_MISFIT, "모델 불일치", F12, 0) \
  X(LR_UNSETTLED, "안정 안 됨", F12, 0) \
  X(LR_NOISE, "응답이 잡음 이하", F12, 0) \
  X(LR_NOINFO, "새 정보 없음", F12, 0) \
  X(LR_DIRECTION_BLOCKED, "방향 차단", F12, 0) \
  X(LR_PLIMIT, "압력 한계", F12, 0) \
  X(LR_USERSTOP, "사용자 정지", F12, 0) \
  X(LR_SENSOR, "센서 문제", F12, 0) \
  X(LR_OFFSET, "시작 오프셋 재사용", F12, 0) \
  X(LR_TARGET, "목표 도달", F12, 0) \
  X(LR_CURRENT, "전류 한계", F12, 0) \
  X(MU_GAIN, "응답", F12, 0) \
  X(MU_TAU, "시정수", F12, 0) \
  X(MU_DEAD, "지연", F12, 0) \
  X(MU_OFFSET, "오프셋", F12, 0) \
  X(MU_PID, "PID", F12, 0) \
  X(MU_RATE, "속도표", F12, 0) \
  X(DG_TITLE, "진단 (읽기 전용)", F16B, 200) \
  X(DG_P_PRESS, "압력 계측", F12, 120) \
  X(DG_P_CUR, "전류 계측", F12, 120) \
  X(DG_P_SET, "설정 기록", F12, 120) \
  X(DG_PRESS, "압력 (환산) cmH2O", F12, 150) \
  X(DG_PIPE, "관로 절대압 Pa", F12, 150) \
  X(DG_ATM, "대기 센서", F12, 150) \
  X(DG_ZERO, "압력 영점", F12, 150) \
  X(DG_AGE, "압력 샘플 경과 ms", F12, 150) \
  X(DG_PIN, "전류 센서 핀 전압 mV", F12, 150) \
  X(DG_CURMA, "환산 전류 mA", F12, 150) \
  X(DG_CURREF, "전류 기준", F12, 150) \
  X(DG_TRIP, "트립 전류 mA", F12, 150) \
  X(DG_PEAK, "최대 전류 mA", F12, 150) \
  X(DG_CURAGE, "전류 샘플 경과 ms", F12, 150) \
  X(DG_GEN, "설정 세대", F12, 150) \
  X(DG_BRIGHT, "밝기 (예약, 미사용)", F12, 150) \
  X(DG_MODE, "제어 방식", F12, 150) \
  X(DG_DELAY, "지연 출처", F12, 150) \
  X(DG_LAW, "제어 법칙", F12, 150) \
  X(DG_MINUS, "최소 오프셋 us", F12, 150) \
  X(DG_V_YES, "있음", F12, 140) \
  X(DG_V_NO, "없음", F12, 140) \
  X(DG_V_OK, "취득됨", F12, 140) \
  X(DG_V_NOMINAL, "공칭 환산", F12, 140) \
  X(DG_V_SPEED, "속도 제어", F12, 140) \
  X(DG_V_TIME, "시간 제어 (구형)", F12, 140) \
  X(DG_NOTE, "센서 전압 = 핀 전압 x 분압비 (전류는 감도·기준 적용)", F12, 296) \
  /* ---- R322 current reference acquisition ---- */ \
  X(CZ_TITLE, "전류 기준 취득", F16B, 200) \
  X(CZ_INTRO, "밸브를 움직이지 않고 무부하 전류 센서 전압을 평균해 기준으로 저장합니다. 정지 상태에서만 시작합니다.", F12, 0) \
  X(CZ_STATE_OK, "현재: 실측 기준 사용", F12, 296) \
  X(CZ_STATE_NO, "현재: 공칭 기준 (미취득)", F12, 296) \
  X(CZ_START, "기준 취득 시작", F16B, 180) \
  /* ---- R322 연결 ---- */ \
  X(CN_TITLE, "연결", F16B, 200) \
  X(CN_WIFI, "Wi-Fi(OTA)", F16B, 140) \
  X(CN_RC, "리모컨", F16B, 140) \
  X(CN_WIFI_NOTE, "업데이트 확인 때만 켜지고 끝나면 자동으로 꺼짐", F12, 296) \
  X(CN_RC_NOTE, "ESP-NOW 수신: 사용을 켜야만 동작", F12, 296) \
  X(CN_V_OFF, "꺼짐", F14, 130) \
  X(CN_V_BUSY, "업데이트 중", F14, 130) \
  X(WF_TITLE, "Wi-Fi(OTA)", F16B, 200) \
  X(WF_SSID, "공유기 이름", F12, 96) \
  X(WF_PSK, "공유기 암호", F12, 96) \
  X(WF_VER, "현재 버전", F12, 96) \
  X(WF_NOT_SET, "미설정", F14, 180) \
  X(WF_PSK_SET, "설정됨 (표시 안 함)", F14, 180) \
  X(WF_CHECK, "업데이트 확인", F16B, 180) \
  X(WF_CANCEL, "업데이트 취소", F16, 180) \
  X(WF_CLEAR, "지우기", F16, 80) \
  X(WF_IDLE, "Wi-Fi 꺼짐 · 확인을 누르면 한 번 연결", F14, 296) \
  X(WF_NOFEED, "업데이트 주소 미설정 · 확인할 수 없음", F14, 296) \
  X(WF_NOCRED, "공유기 이름과 암호를 먼저 입력하세요", F14, 296) \
  X(WF_P_CONNECT, "공유기에 연결 중...", F14, 296) \
  X(WF_P_CHECK, "새 버전 확인 중...", F14, 296) \
  X(WF_P_DOWN, "새 버전 받는 중 %d%%", F14, 296) \
  X(WF_P_VERIFY, "받은 파일 검증 중...", F14, 296) \
  X(WF_P_INSTALL, "설치 중... 전원을 끄지 마세요", F14, 296) \
  X(WF_P_REBOOT, "설치 완료 · 재시작합니다", F14, 296) \
  X(WF_R_LATEST, "이미 최신 버전 · Wi-Fi 꺼짐", F14, 296) \
  X(WF_R_INSTALLED, "새 버전 설치 완료 · Wi-Fi 꺼짐", F14, 296) \
  X(WF_R_ERROR, "업데이트 오류 · Wi-Fi 꺼짐", F14, 296) \
  X(WF_R_NOFEED, "업데이트 주소 미설정 · Wi-Fi 꺼짐", F14, 296) \
  X(WF_RUN_REFUSE, "정지 상태에서만 확인 · 운전은 계속됨", F12, 296) \
  X(WF_BUSY_REFUSE, "지금은 요청할 수 없음 · 잠시 뒤 다시", F12, 296) \
  X(WF_NOPORT, "이 기기에서 연결 기능을 쓸 수 없음", F12, 296) \
  X(WF_CF_CLEAR_T, "Wi-Fi 정보 지우기", F16B, 260) \
  X(WF_CF_CLEAR_M, "저장된 공유기 이름과 암호를 지웁니다. 계속할까요?", F14, 0) \
  X(OE_CRED, "공유기 정보 없음", F12, 296) \
  X(OE_WIFI, "공유기 연결 실패", F12, 296) \
  X(OE_TLS, "보안 연결 실패", F12, 296) \
  X(OE_HTTP, "서버 응답 오류", F12, 296) \
  X(OE_RATE, "요청 제한 · 나중에 다시", F12, 296) \
  X(OE_NOREL, "배포 버전 없음", F12, 296) \
  X(OE_MANIFEST, "배포 정보 오류", F12, 296) \
  X(OE_BOARD, "다른 기기용 파일", F12, 296) \
  X(OE_CHANNEL, "다른 배포 채널", F12, 296) \
  X(OE_SIZE, "파일 크기 오류", F12, 296) \
  X(OE_HASH, "파일 검사값 불일치", F12, 296) \
  X(OE_SIGN, "서명 확인 실패", F12, 296) \
  X(OE_IMAGE, "펌웨어 이미지 오류", F12, 296) \
  X(OE_FLASH, "기록 실패", F12, 296) \
  X(OE_CANCEL, "취소됨", F12, 296) \
  X(OE_BUSY, "다른 작업 중", F12, 296) \
  X(OE_TIMEOUT, "시간 초과", F12, 296) \
  X(OE_OTHER, "내부 오류", F12, 296) \
  X(OE_RUN, "운전 중이라 하지 않음", F12, 296) \
  X(RP_TITLE, "리모컨", F16B, 200) \
  X(RP_USE, "사용", F12, 96) \
  X(RP_KEY, "등록 키", F12, 96) \
  X(RP_STATE, "상태", F12, 96) \
  X(RP_USE_ON, "켜짐 (누르면 끔)", F14, 180) \
  X(RP_USE_OFF, "꺼짐 (누르면 켬)", F14, 180) \
  X(RP_KEY_YES, "있음", F14, 180) \
  X(RP_KEY_NO, "없음", F14, 180) \
  X(RP_S_PAIRED, "등록됨 · 수신 대기", F14, 180) \
  X(RP_S_LISTEN, "수신 대기 (등록 안 됨)", F14, 180) \
  X(RP_S_OTA, "업데이트 중 잠시 멈춤", F14, 180) \
  X(RP_S_NOKEY, "키 없음 · 페어링 필요", F14, 180) \
  X(RP_S_OFF, "꺼짐", F14, 180) \
  X(RP_S_ERROR, "수신 오류", F14, 180) \
  X(RP_S_PAIRING, "페어링 대기 %d초", F14, 180) \
  X(RP_PAIR, "페어링", F16B, 96) \
  X(RP_PAIR_STOP, "페어링 중지", F16, 96) \
  X(RP_UNPAIR, "해제", F16, 72) \
  X(RP_RUN_GUIDE, "운전 중 페어링 안 함 · 정지 후 다시 (운전은 계속됨)", F12, 296) \
  X(RP_OFF_GUIDE, "먼저 사용을 켜세요", F12, 296) \
  X(RP_CF_UNPAIR_T, "리모컨 해제", F16B, 260) \
  X(RP_CF_UNPAIR_M, "등록된 리모컨과 키를 지웁니다. 다시 쓰려면 페어링해야 합니다.", F14, 0) \
  /* ---- R322 secret keyboard (Wi-Fi) ---- */ \
  X(SK_HINT_SSID, "공유기 이름 (1~32자)", F12, 246) \
  X(SK_HINT_PSK, "암호 8~63자 · 화면에 표시 안 함", F12, 246) \
  X(SK_ERR_PSK, "암호는 8~63자입니다", F12, 246) \
  X(SK_ERR_SSID, "이름은 1~32자입니다", F12, 246) \
  X(SK_ERR_FULL, "더 입력할 수 없음", F12, 246) \
  X(SK_SYM, "#+=", F16B, 54) \
  X(SK_ABC, "abc", F16B, 54) \
  X(SK_SPACE, "빈칸", F16, 94) \
  X(SK_FAIL, "저장 실패 · 다시 입력하세요", F12, 246) \
  X(MO_OFF, "시작 편차", F12, 0) \
  X(MO_END, "종료 코드", F12, 0) \
  X(MO_MAN_YES, "직접 수정됨 (모델 근거 아님)", F12, 200) \
  X(SM_CF_SAVE, "저장 전 확인", F16B, 260) \
  X(SM_CF_RESET, "중립·방향·압력 영점·주소 변경은 속도 PID와 모델을 초기화합니다. 저장할까요?", F14, 0) \
  X(SM_CF_MODEL, "모델을 직접 입력하면 압력 판정 근거가 없어 전류 역방향을 하지 않습니다. 다시 자동 보정이 필요합니다. 저장할까요?", F14, 0) \
  X(SM_CF_PID, "PID 계수를 직접 바꾸면 출처는 사용자 설정이 되고 이전 경고가 초기화됩니다. 저장할까요?", F14, 0) \
  X(SM_CF_OFFSET, "시작 편차는 직접 설정으로 표시됩니다. 기존 측정 출처와 제한 원인은 유지합니다. 저장할까요?", F14, 0) \
  X(SM_W_MANUAL, "직접 모델: 압력 판정 불가 · 역방향 안 함", F12, 296) \
  X(DG_SENSOR, "센서 환산 전압 mV", F12, 150) \
  X(DG_P_RUN, "보호·역방향 상태 (읽기 전용)", F12, 296) \
  X(DG_OPEN, "열림 차단 / 보호 회", F12, 168) \
  X(DG_CLOSE, "닫힘 차단 / 보호 회", F12, 168) \
  X(DG_TIMERS, "역방향 준비", F12, 168) \
  X(DG_JAM, "역방향 단계 / 끝 / 회", F12, 168) \
  X(DG_JAMTIME, "역방향 ms / 간격 ms", F12, 168) \
  X(MO_JAM_PARTIAL, "부분/미검증 모델: 역방향 제한", F12, 296) \
  X(RP_HOLD_GUIDE, "리모컨 버튼을 3초간 누르세요", F12, 296) \
  X(WF_P_RFW, "리모컨 펌웨어 받는 중...", F14, 296) \
  X(WF_RFW_SAVED, "리모컨 펌웨어 %s 저장됨", F12, 296) \
  X(WF_RFW_NOASSET, "리모컨 펌웨어 배포 없음", F12, 296) \
  X(WF_RFW_NOSD, "리모컨 펌웨어: SD 카드 없음", F12, 296) \
  X(WF_RFW_ERR, "리모컨 펌웨어 받기 실패 · %s", F12, 296) \
  X(OE_STORAGE, "SD 저장 실패", F12, 296) \
  X(RP_FW_NONE, "저장된 리모컨 펌웨어 없음", F12, 296) \
  X(RP_FW_READY, "리모컨 펌웨어 %s 준비됨", F12, 296) \
  X(RP_FW_LEGACY, "이 리모컨은 무선 업데이트 미지원", F12, 296) \
  X(RP_FW_LATEST, "리모컨 펌웨어 최신", F12, 296) \
  X(RP_FW_SEND, "리모컨 펌웨어 전송 중 %d%%", F12, 296) \
  X(RP_FW_DONE, "리모컨 펌웨어 전송 완료 · 리모컨 재시작", F12, 296) \
  X(RP_FW_FAIL, "리모컨 펌웨어 전송 실패 · 기존 펌웨어 유지", F12, 296) \
  X(RP_FW_GUIDE, "페어링하면 새 펌웨어가 자동으로 전송됩니다", F12, 296) \
  X(RP_S_PREP, "업데이트 준비 중", F14, 180) \
  X(RP_FW_CHECK, "업데이트 파일 확인 중", F12, 296) \
  X(RP_PREP_GUIDE, "준비가 끝나면 안내합니다. 아직 D3 버튼을 누르지 마십시오.", F12, 296) \
  X(RP_PREP_CANCEL, "준비 취소", F16, 96) \
  X(RP_FW_PREPARED, "업데이트 준비 완료", F12, 296) \
  X(RP_READY_GUIDE, "리모컨 D3 버튼을 길게 누르십시오.", F12, 296) \
  /* ---- 설정 > 연결 > 펌웨어 버전 (other app slot; existing glyphs only) ---- */ \
  X(FW_TITLE, "펌웨어 버전", F16B, 200) \
  X(FW_L_CUR, "현재 버전", F14, 84) \
  X(FW_L_CURST, "현재 상태", F14, 84) \
  X(FW_L_PREV, "이전 버전", F14, 84) \
  X(FW_L_PREVST, "이전 상태", F14, 84) \
  X(FW_V_VALID, "정상 확인됨", F14, 212) \
  X(FW_V_PENDING, "확인 중", F14, 212) \
  X(FW_V_NOREC, "확인 기록 없음", F14, 212) \
  X(FW_V_EXCLUDED, "첫 부팅 확인 안 됨", F14, 212) \
  X(FW_V_UNUSABLE, "사용할 수 없음", F14, 212) \
  X(FW_V_READING, "읽는 중...", F14, 212) \
  X(FW_V_AFTERSTOP, "정지 후 확인", F14, 212) \
  X(FW_NOTE, "새 버전을 받기 시작하면 이전 버전은 지워집니다", F12, 296) \
  X(FW_M_RUN, "정지 상태에서만 전환 · 운전은 계속됨", F12, 296) \
  X(FW_M_NOPREV, "되돌릴 수 있는 이전 버전이 없음", F12, 296) \
  X(FW_M_STAGED, "이미 선택된 버전이 있음 · 재시작 시 적용", F12, 296) \
  X(FW_M_FAIL, "전환하지 못함 · 지금 버전 그대로 사용", F12, 296) \
  X(FW_M_REBOOT, "버전 전환 · 재시작합니다", F12, 296) \
  X(FW_B_REVERT, "이전 버전으로 되돌리기", F16B, 176) \
  X(FW_B_RETRY, "이전 버전 다시 시도", F16B, 176) \
  X(FW_CF_T, "버전 전환", F16B, 260) \
  X(FW_CF_M, "%s → %s 전환 후 재시작합니다.\n운전은 자동으로 시작하지 않습니다.\n설정·보정·리모컨 등록은 지우지 않습니다.", F14, 0) \
  X(FW_CF_RT_M, "%s → %s 전환 후 재시작합니다.\n이 버전은 첫 부팅 확인을 마치지 못했습니다.\n운전은 자동으로 시작하지 않습니다.", F14, 0) \
  X(FW_CF_YES, "전환", F16B, 90) \
  X(FW_CF_RT_YES, "다시 시도", F16B, 90)

namespace pc {
namespace ui {

#define PC_FONT_F12 FONT_12
#define PC_FONT_F14 FONT_14
#define PC_FONT_F16 FONT_16
#define PC_FONT_F16B FONT_16B
#define PC_FONT_F20B FONT_20B
#define PC_FONT_D40 FONT_D40

enum StrId : uint16_t {
#define X(id, text, font, maxw) S_##id,
  PC_UI_STRINGS(X)
#undef X
  S__COUNT
};

static const char* const kStrText[S__COUNT] = {
#define X(id, text, font, maxw) text,
    PC_UI_STRINGS(X)
#undef X
};
static const uint8_t kStrFont[S__COUNT] = {
#define X(id, text, font, maxw) (uint8_t)PC_FONT_##font,
    PC_UI_STRINGS(X)
#undef X
};
static const uint16_t kStrMaxW[S__COUNT] = {
#define X(id, text, font, maxw) maxw,
    PC_UI_STRINGS(X)
#undef X
};
static const uint16_t kNoStr = 0xFFFF;

}  // namespace ui
}  // namespace pc
