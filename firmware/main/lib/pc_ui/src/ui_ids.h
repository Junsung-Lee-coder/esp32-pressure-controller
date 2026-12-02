// ui_ids.h -- widget ids (unique within a screen/modal). Keyboard/keypad keys use their ASCII code.
#pragma once
namespace pc {
namespace ui {
enum WidgetIds : unsigned char {
  ID_BACK = 1, ID_TITLE = 2, ID_TOAST = 3,
  // shared status chips
  ID_CHIP_SD = 4, ID_CHIP_REM = 5, ID_CHIP_OUT = 6, ID_CHIP_ZERO = 7,
  // home
  HM_MANUAL = 10, HM_PROGS, HM_MENU, HM_STATE, HM_CUR, HM_TRIPO, HM_TRIPC, HM_NUM, HM_TARGET, HM_GRAPH, HM_UNIT,
  HM_AXMAX, HM_AX0, HM_LEG1, HM_LEG2, HM_AX60,
  // menu
  MN_MANUAL = 10, MN_LIST, MN_CREATE, MN_RECORD, MN_SETTINGS, MN_HELP, MN_LOCK,
  // manual
  MA_NUM = 10, MA_UNIT, MA_STATE, MA_TARGETCAP, MA_MINUS, MA_TARGET, MA_PLUS, MA_JOGOPEN, MA_JOGCLOSE, MA_JOGCAP, MA_GRAPH,
  MA_HOLD, MA_AXMAX, MA_CUR,
  // program list
  PL_ROW0 = 10, PL_ROW1, PL_ROW2, PL_ROW3, PL_UP, PL_DOWN, PL_PARENT, PL_OPENBTN, PL_PAGE, PL_MSG1, PL_MSG2, PL_RECHECK, PL_PATH,
  // program detail
  PD_NAME = 10, PD_INFO1, PD_INFO2, PD_GRAPH, PD_RUN, PD_EDIT, PD_DEL, PD_LOCK,
  // program run
  PR_PHASE = 10, PR_TLAB, PR_TIME, PR_TEND, PR_BAR, PR_NUM, PR_TARGET, PR_GRAPH, PR_HOLD, PR_ARM, PR_ARMNOTE, PR_NAME, PR_LOCK,
  // create hub
  CR_KNOT = 10, CR_WAVE, CR_NOTE,
  MA_COARSE_MINUS=40,MA_COARSE_PLUS,MA_SLIDER,
  MA_VFULL_CLOSE=44,MA_VJOG_CLOSE,MA_VJOG_OPEN,MA_VFULL_OPEN,   // Main113 direct valve controls, left -> right
  PL_NEWFOLDER=40,PL_NEWFILE,PL_EDIT,PL_RUN,
  PL_CREATE=44,PL_RECORD,   // Main124h: 프로그램 list action row (프로그램 만들기 / 기록), moved here from the 설정 hub
  ST_START=40,ST_DIR,ST_END,ST_DURATION,ST_DELAY,ST_POINTS,
  CK_RING=40,CK_VALUE,CK_PREV,CK_NEXT,CK_INTERP,CK_INFO,CK_POS,CK_TIME,CK_NAME,CK_EXTRA,
  IP_SLIDER=40,IP_PERCENT,IP_POINTS,IP_SAVE,
  // form screens
  FM_TILE0 = 10, FM_TILE1, FM_TILE2, FM_TILE3, FM_TILE4, FM_TILE5, FM_PREV = 20, FM_NEXT, FM_SAVE, FM_PAGE, FM_BANNER, FM_NOTE,
  FM_GRAPH, FM_MSG, FM_STATE, FM_ZEROBTN, FM_BAR, FM_ZNOTE, FM_LOCK,
  // record
  RC_HINT1 = 10, RC_HINT2, RC_START, RC_STOP, RC_ELAPSED, RC_GRAPH, RC_SAVE, RC_AGAIN, RC_DISCARD, RC_NUM, RC_RESULT, RC_MSG,
  // settings hub
  SH_ZERO = 10, SH_CUR, SH_CTRL, SH_LIMITS, SH_PAIR, SH_TOUCH, SH_INFO, SH_HELP, SH_LOCK, SH_VALVE, SH_JAM,
  // Main118 basic 설정 hub cells (kHubBasic order) and 고급 설정 hub cells (kHubAdvanced order, its own screen)
  SH_CELL0 = 30, SH_CELL1, SH_CELL2, SH_CELL3, SH_CELL4, SH_CELL5, SH_CELL6, SH_CELL7, SH_CELL8, SH_CELL9, SH_RUNCHIP,
  SA_CELL0 = 30, SA_CELL1, SA_CELL2, SA_CELL3, SA_CELL4, SA_CELL5, SA_CELL6, SA_CELL7, SA_RUNCHIP,
  SA_RESET = 39,   // Main122: 고급 설정 hub row 4 "설정값 초기화" cell (same action as 기기 정보 IN_RESET)
  SH_M1 = 30,   // source-compatibility alias of SH_CELL0 (the accepted host harness names the first hub cell SH_M1)
  // R322 functional menu (uses FM_TILE0..2 / FM_PREV / FM_NEXT / FM_SAVE / FM_PAGE / FM_BANNER too)
  SM_WARN = 40, SM_RUNCHIP,
  // R322 read-only pages (model status, diagnostics)
  RO_L0 = 10, RO_L1, RO_L2, RO_L3, RO_L4, RO_L5, RO_L6, RO_V0, RO_V1, RO_V2, RO_V3, RO_V4, RO_V5, RO_V6, RO_PREV, RO_NEXT, RO_PAGE, RO_NOTE,
  // R322 연결 / Wi-Fi(OTA) / 리모컨 / current-reference work screen
  CN_WIFI = 10, CN_RC, CN_RCRX, CN_INFO, CN_WARN, CN_RUNCHIP, CN_FW,
  // 펌웨어 버전 (other app slot)
  FW_L0 = 10, FW_L1, FW_L2, FW_L3, FW_V0, FW_V1, FW_V2, FW_V3, FW_NOTE, FW_MSG, FW_ACT,
  WF_SSID = 10, WF_PSK, WF_OTA, WF_MSG, WF_CHECK, WF_CLEAR, WF_INFO, WF_BAR, WF_RFW,
  RP_USE = 10, RP_KEY, RP_STATE, RP_MSG, RP_PAIR, RP_UNPAIR, RP_INFO, RP_FW,
  CZ_INTRO = 10, CZ_STATE, CZ_RESULT, CZ_START,
  // R22E valve page (one-shot raw drive)
  VJ_STATE = 10, VJ_NUM, VJ_UNIT, VJ_CUR, VJ_OUT, VJ_DMINUS, VJ_DUR, VJ_DPLUS, VJ_OPEN, VJ_CLOSE, VJ_RES1, VJ_RES2, VJ_RES3,
  // calibration (pressure)
  CP_INTRO = 10, CP_STATE, CP_BAR, CP_MSG, CP_START, CP_CANCEL, CP_MSG2,
  AT_MINUS=10,AT_PLUS,AT_TARGET,AT_PHASE,AT_GRAPH,AT_START,AT_APPLY,AT_PRESSURE,
  // pairing
  PA_STATUS = 10, PA_NOTE, PA_OPEN, PA_UNPAIR, PA_CANCEL, PA_SAS, PA_WARN, PA_SASTITLE, PA_MATCH, PA_NOMATCH, PA_LEFT, PA_RETRY, PA_RESULT,
  // touch cal
  TC_INTRO = 10, TC_START, TC_CROSS, TC_STEP, TC_RESULT, TC_SAVE, TC_AGAIN, TC_NOTE, TC_NOHOOK,
  // info
  IN_L0 = 10, IN_L1, IN_L2, IN_L3, IN_L4, IN_L5, IN_V0, IN_V1, IN_V2, IN_V3, IN_V4, IN_V5, IN_BANNER, IN_RESET,
  // help
  HP_TITLE = 10, HP_BODY, HP_PREV, HP_NEXT, HP_PAGE, HP_PTITLE,
  // modal: confirm / fault / edit / save
  MD_TITLE = 10, MD_MSG, MD_YES, MD_NO, MD_MSG2,
  ED_TITLE = 10, ED_RANGE, ED_MINUS, ED_PLUS, ED_VALUE, ED_STEP0, ED_STEP1, ED_STEP2, ED_KEYPAD, ED_CANCEL, ED_OK,
  ED_OPT0, ED_OPT1, ED_OPT2, ED_STEPCAP, ED_UNIT,
  SV_TITLE = 10, SV_NAME, SV_FOLDER, SV_SAVE, SV_CANCEL, SV_MSG,
  // keypad / keyboard special keys (digits and letters use their ASCII code)
  KY_BS = 0x81, KY_CLEAR, KY_OK, KY_SHIFT, KY_CANCEL, KY_SIGN, KY_DISPLAY, KY_RANGE, KY_MSG, KY_COUNT, KY_UNIT, KY_SYM /* R322 secret keyboard symbol page */, KY_SPACE, KY_DOT = '.', KY_DASH = '-', KY_UNDER = '_'
};
}  // namespace ui
}  // namespace pc
