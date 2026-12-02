// R20A fixed GUI Settings inventory. No hardware access or dynamic allocation.
#pragma once
#include "pc_types.h"
#include "ui_numfmt.h"
namespace pc {
struct GuiParameter {const char* name;const char* label;float lo,hi;uint8_t decimals;float step[3];};
static const GuiParameter kGuiParameters[]={
 {},
 {},
 {},
 {},
 {},
 {},
 {},
 {},
 {"deadband_mmh2o","불감대 cmH2O",0.0f,200.0f,3,{0.1f,1.0f,10.0f}},   // Main118: values/steps stay mmH2O, text is cmH2O (guiParameterIsPressure)
 {"pulse_us","PWM 편차 us",20.0f,400.0f,0,{1.0f,10.0f,100.0f}},
 {"neutral_us","중립 us",1300.0f,1700.0f,0,{1.0f,10.0f,100.0f}},
 {"invert_dir","방향반전 0/1",0.0f,1.0f,0,{1.0f,1.0f,1.0f}},
 {"pulse_min_ms","최소펄스 ms",10.0f,1000.0f,0,{1.0f,10.0f,100.0f}},
 {"pulse_max_ms","최대펄스 ms",10.0f,1000.0f,0,{1.0f,10.0f,100.0f}},
 {},
 {"jog_max_ms","조그최대 ms",20.0f,1000.0f,0,{1.0f,10.0f,100.0f}},
 {"detach_after_stop","정지 후 PWM 해제",0.0f,1.0f,0,{1.0f,1.0f,1.0f}},
 {"remote_enabled","리모컨 허용 0/1",0.0f,1.0f,0,{1.0f,1.0f,1.0f}},

 {"","",0,0,0,{0,0,0}},  // 18: retired pressure limit
 {"target_max_mmh2o","목표·표시 최대 cmH2O",kPressureScaleMinMmH2O,kPressureCeilMmH2O,1,{1.0f,10.0f,100.0f}},
 {"","",0,0,0,{0,0,0}},  // 20: retired separate display maximum
 {"cur_mid_mv","전류중점 mV",1000.0f,3000.0f,3,{0.1f,1.0f,10.0f}},
 {"cur_mv_per_a","전류감도 mV/A",20.0f,2000.0f,3,{0.1f,1.0f,10.0f}},
 {"cur_divider","전류 분압비",0.3f,3.0f,3,{0.001f,0.01f,0.1f}},
 {"trip_ma","전류차단 mA",50.0f,5000.0f,1,{1.0f,10.0f,100.0f}},
 {"cur_zero_mv","전류기준 mV",1000.0f,3000.0f,3,{0.1f,1.0f,10.0f}},
 {"ack_current_nominal","공칭허용 0/1",0.0f,1.0f,0,{1.0f,1.0f,1.0f}},
 {"cur_zero_acquired","전류영점 취득",0.0f,1.0f,0,{1.0f,1.0f,1.0f}},
 {"zero_offset_pa","압력영점 Pa",-125000.0f,125000.0f,3,{0.1f,1.0f,10.0f}},
 {"zero_valid","압력영점 취득",0.0f,1.0f,0,{1.0f,1.0f,1.0f}},
 {"pipe_addr","배관 I2C 주소",118.0f,119.0f,0,{1.0f,1.0f,1.0f}},
 {"atm_addr","대기 I2C 주소",0.0f,119.0f,0,{1.0f,1.0f,1.0f}},
 {"brightness","밝기(예약) %",0.0f,100.0f,0,{1.0f,10.0f,100.0f}},
 {},
 // R21A speed mode (appended: every earlier row/page position is unchanged). us = PWM offset from neutral, not RPM.
 {},
 {"spd.valid","속도PID 사용/초기화",0.0f,1.0f,0,{1.0f,1.0f,1.0f}},
 {"spd.kp","Kp 비례 us/mm",1e-06f,200.0f,ui::kDecSig9,{0.001f,0.1f,1.0f}},
 {"spd.ki","Ki 적분 us/mm/s",0.0f,200.0f,ui::kDecSig9,{0.001f,0.1f,1.0f}},
 {"spd.kd","Kd 미분 us·s/mm",0.0f,200.0f,ui::kDecSig9,{0.001f,0.1f,1.0f}},
 {"spd.gain","모델 응답 mm/s/us",0.0001f,100.0f,ui::kDecSig9,{0.001f,0.01f,0.1f}},
 {"spd.tau_s","속도 시정수 s",0.001f,20.0f,ui::kDecSig9,{0.001f,0.01f,0.1f}},
 {"spd.dead_s","속도 응답지연 s",0.0f,25.0f,ui::kDecSig9,{0.001f,0.01f,0.1f}},
 {"spd.open_us","열림 시작편차 us",0.0f,400.0f,0,{1.0f,10.0f,100.0f}},
 {"spd.close_us","닫힘 시작편차 us",0.0f,400.0f,0,{1.0f,10.0f,100.0f}},
 {"spd_period_ms","출력 주기 ms",50.0f,2000.0f,0,{1.0f,10.0f,100.0f}},
 {"spd_min_us","최소 속도명령 us",0.0f,50.0f,0,{1.0f,10.0f,10.0f}},
 {"spd_max_us","최대 PWM 편차 us",20.0f,400.0f,0,{1.0f,10.0f,100.0f}},
 {"min_drive_pct","최소 구동량 %",1,100,0,{1,5,10}},
 {"i_share_pct","적분 비중 상한 %",0,100,0,{1,5,10}},
 {"response_ratio","응답 배수",1,20,1,{.1f,1,5}},
 // Main121 (appended; every earlier index unchanged): endpoint escape. us = PWM offset from neutral (not RPM); ms = escape time.
 {"esc_us","탈출 속도 us",(float)kEscUsMin,(float)kEscUsMax,0,{1.0f,10.0f,100.0f}},
 {"esc_ms","탈출 시간 ms",(float)(PC_CORE_MINIMAL?kEscMsEnabledMin:kEscMsMin),(float)kEscMsMax,0,{1.0f,10.0f,100.0f}},
};
static const int kGuiParameterCount=sizeof(kGuiParameters)/sizeof(kGuiParameters[0]);
// Main118: canonical mmH2O pressure fields (deadband, limit, target max, display max) whose editor and value TEXT is cmH2O.
// Coefficient fields (us/mm, mm/s/us, ms/mm) keep their per-mm units and values.
inline bool guiParameterIsPressure(int i){return i==8||i==19;}
// Legacy indices remain empty to preserve the canonical indices used by the settings catalog.
inline bool guiParameterVisible(int i){
 return i>=0&&i<kGuiParameterCount&&kGuiParameters[i].name&&i!=18&&i!=19&&i!=20&&i!=45;
}
inline int guiParameterVisibleCount(){int n=0;for(int i=0;i<kGuiParameterCount;++i)n+=guiParameterVisible(i);return n;}
inline int guiParameterAt(int ordinal){   // canonical field of a display ordinal, -1 beyond the visible list
 if(ordinal<0)return -1;
 const int first[]={44,47,48,49,36,37,38};
 for(int f:first)if(guiParameterVisible(f)&&ordinal--==0)return f;
 for(int i=0;i<kGuiParameterCount;++i){bool already=false;for(int f:first)if(i==f)already=true;if(!already&&guiParameterVisible(i)&&ordinal--==0)return i;}
 return -1;
}
inline float guiParameterValue(const Settings& s,int i){switch(i){
 case 8:return (float)s.deadband_mmh2o;
 case 9:return (float)s.pulse_us;
 case 10:return (float)s.neutral_us;
 case 11:return (float)s.invert_dir;
 case 12:return (float)s.pulse_min_ms;
 case 13:return (float)s.pulse_max_ms;
 case 15:return (float)s.jog_max_ms;
 case 16:return (float)s.detach_after_stop;
 case 17:return (float)s.remote_enabled;
 case 19:return (float)s.target_max_mmh2o;
 case 21:return (float)s.cur_mid_mv;
 case 22:return (float)s.cur_mv_per_a;
 case 23:return (float)s.cur_divider;
 case 24:return (float)s.trip_ma;
 case 25:return (float)s.cur_zero_mv;
 case 26:return (float)s.ack_current_nominal;
 case 27:return (float)s.cur_zero_acquired;
 case 28:return (float)s.zero_offset_pa;
 case 29:return (float)s.zero_valid;
 case 30:return (float)s.pipe_addr;
 case 31:return (float)s.atm_addr;
 case 32:return (float)s.brightness;
 case 35:return (float)s.spd.valid;
 case 36:return (float)s.spd.kp;
 case 37:return (float)s.spd.ki;
 case 38:return (float)s.spd.kd;
 case 39:return (float)s.spd.gain;
 case 40:return (float)s.spd.tau_s;
 case 41:return (float)s.spd.dead_s;
 case 42:return (float)s.spd.open_us;
 case 43:return (float)s.spd.close_us;
 case 44:return (float)s.spd_period_ms;
 case 45:return (float)s.spd_min_us;
 case 46:return (float)s.spd_max_us;
 case 47:return s.min_drive_pct;
 case 48:return s.i_share_pct;
 case 49:return s.response_ratio;
 case 50:return (float)s.esc_us;
 case 51:return (float)escMsEffective(s.esc_ms);
 default:return 0;}}
inline bool guiParameterAssign(Settings& s,int i,float v){switch(i){
 case 8:s.deadband_mmh2o=(float)v;return true;
 case 9:s.pulse_us=(uint16_t)v;return true;
 case 10:s.neutral_us=(uint16_t)v;return true;
 case 11:s.invert_dir=(bool)v;return true;
 case 12:s.pulse_min_ms=(uint16_t)v;return true;
 case 13:s.pulse_max_ms=(uint16_t)v;return true;
 case 15:s.jog_max_ms=(uint16_t)v;return true;
 case 16:s.detach_after_stop=(bool)v;return true;
 case 17:s.remote_enabled=(bool)v;return true;
 case 19:s.target_max_mmh2o=s.display_max_mmh2o=(float)v;return true;
 case 21:s.cur_mid_mv=(float)v;return true;
 case 22:s.cur_mv_per_a=(float)v;return true;
 case 23:s.cur_divider=(float)v;return true;
 case 24:s.trip_ma=(float)v;return true;
 case 25:s.cur_zero_mv=(float)v;return true;
 case 26:s.ack_current_nominal=(bool)v;return true;
 case 28:s.zero_offset_pa=(float)v;return true;
 case 30:s.pipe_addr=(uint8_t)v;return true;
 case 31:s.atm_addr=(uint8_t)v;return true;
 case 32:s.brightness=(uint8_t)v;return true;
 case 35:if(v==0)s.spd=SpeedConfig();else s.spd.valid=true;return true;
 case 36:s.spd.kp=(float)v;return true;
 case 37:s.spd.ki=(float)v;return true;
 case 38:s.spd.kd=(float)v;return true;
 case 39:s.spd.gain=(float)v;return true;
 case 40:s.spd.tau_s=(float)v;return true;
 case 41:s.spd.dead_s=(float)v;return true;
 case 42:s.spd.open_us=(uint16_t)v;return true;
 case 43:s.spd.close_us=(uint16_t)v;return true;
 case 44:s.spd_period_ms=(uint16_t)v;return true;
 case 45:s.spd_min_us=(uint16_t)v;return true;
 case 46:s.spd_max_us=(uint16_t)v;return true;
 case 47:s.min_drive_pct=(uint8_t)v;return true;
 case 48:s.i_share_pct=(uint8_t)v;return true;
 case 49:s.response_ratio=v;return true;
 case 50:s.esc_us=(uint16_t)v;return true;
 case 51:if(PC_CORE_MINIMAL&&v<kEscMsEnabledMin)return false;s.esc_ms=(uint16_t)v;return true;
 default:return false;}}
}
