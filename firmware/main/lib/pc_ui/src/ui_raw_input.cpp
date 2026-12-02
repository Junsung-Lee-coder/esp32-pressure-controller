#include "pc_ui.h"
#include "pc_touchcal.h"
#include <math.h>
namespace pc {
void Ui::enterTouchRecovery(bool from_boot){
 tc_boot_=from_boot;
 if(!recovery_owned_&&!be_.touchRecoveryEnter()){startResultToast(StartResult::Busy);return;}
 recovery_owned_=true;recovery_epoch_=be_.inputEpoch();raw_recovery_.begin(be_.nowMs());
 holdCancel();t_active_=false;raw_down_=false;release_required_=false;
 tc_stage_=-1;tcReset();tc_ok_=false;
 if(screen_!=ui::SC_TOUCHCAL)gotoScreen(ui::SC_TOUCHCAL,true);else rebuildScreen();
}
// Main118: the stopped (7) calibration screen owns the whole panel through RAW contact only (no map, boot or menu entry alike): a short
// tap restarts the calibration (다시), a 2 s hold leaves it (나가기). Armed only after a release, so the hold that cancelled a run or a
// finger still down never acts; 3-sample debounce. The prior calibration is untouched either way.
void Ui::rawStopped(const RawTouch& raw,uint16_t threshold,uint32_t now){
 const bool c=rawContact(raw)&&rawStrength(raw)>=(int)threshold;
 if(c!=tc_tap_down_){
  if(++tc_tap_n_<3)return;
  tc_tap_n_=0;tc_tap_down_=c;
  if(c)tc_tap_since_=now;
  else{const bool tap=tc_tap_armed_&&now-tc_tap_since_<2000;tc_tap_armed_=true;
   if(tap){if(recovery_owned_)be_.touchRecoveryExit();recovery_owned_=false;enterTouchRecovery(tc_boot_);}
   return;}
 }else tc_tap_n_=0;
 if(!c&&!tc_tap_down_)tc_tap_armed_=true;
 if(tc_tap_down_&&tc_tap_armed_&&now-tc_tap_since_>=2000){
  raw_recovery_.cancel();if(recovery_owned_)be_.touchRecoveryExit();recovery_owned_=false;tc_stage_=0;tc_tap_armed_=tc_tap_down_=false;goBack();}
}
void Ui::rawInput(const TouchEvent& input){
 const RawTouch& raw=input.raw;const uint32_t now=input.t_ms;
 if(!boot_seen_&&now-boot_window_<=2000){
  if(rawContact(raw)){
   if(!boot_holding_){boot_held_=now;boot_holding_=true;}
   if(now-boot_held_>=600){boot_seen_=true;enterTouchRecovery(true);}
  }else boot_holding_=false;
 }else if(now-boot_window_>2000)boot_seen_=true;
 bool down=false;
 if(recovery_owned_){
  // A STOP epoch cancels the recovery (the stopped screen follows on the next tick); it never restarts on its own.
  if(recovery_epoch_!=be_.inputEpoch()){raw_recovery_.cancel();recovery_epoch_=be_.inputEpoch();}
  if(tc_stage_==7||raw_recovery_.phase()==RawRecovery::Failed){rawStopped(raw,input.raw_threshold,now);return;}
  raw_recovery_.sample(raw,now);raw_recovery_.tick(now);
  if(raw_recovery_.phase()!=RawRecovery::Ready)return;
  if(tc_stage_==-1){tc_stage_=1;tcReset();tcNextTarget();point_since_=now;rebuildScreen();}
  down=raw_recovery_.pressed();
  if(down&&!raw_down_)raw_hold_since_=now;
  if(down&&(tc_stage_==1||tc_stage_==8)&&now-raw_hold_since_>=2000){be_.stop(StopReason::User);raw_recovery_.cancel();tc_ok_=false;tc_cnt_=0;return;}
  // Main118 paused (8): a short raw tap anywhere continues with every collected point kept; no map is consulted.
  if(tc_stage_==8){if(!down&&raw_down_){tc_stage_=1;tc_rejects_=0;tc_last_reject_=false;point_since_=now;rebuildScreen();}raw_down_=down;return;}
 }else down=normalContact(raw,input.raw_threshold);
 TouchEvent e=input;e.type=down?(raw_down_?TouchEvent::Move:TouchEvent::Down):TouchEvent::Up;
 if(recovery_owned_&&tc_stage_==1){
  // Calibrated-coordinate navigation must not own raw target collection: the map being replaced is never consulted here (an
  // uncalibrated or wrong map would turn a target press into STOP/back and abort the recovery). Cancel stays map-independent:
  // the 2 s hold above (shown as "2초 길게 취소"), the hardware STOP button and any STOP epoch change.
  int x,y;tcTargetXY(&x,&y);e.x=(int16_t)x;e.y=(int16_t)y;
 }else if(recovery_owned_&&tc_stage_==6&&tc_ok_&&down){
  // Only a contact sample has a position. The release sample's raw reading is the idle value, which the new map may place
  // off-screen; its Up is delivered below from the last in-range contact (raw_last_), never dropped. The VALIDATED candidate
  // only hit-tests this result screen; the runtime map changes only after a successful Save.
  float x,y;applyAffine(tc_m_,e.raw_x,e.raw_y,&x,&y);
  if(!isfinite(x)||!isfinite(y)||x<0||x>319||y<0||y>239)return;
  e.x=(int16_t)lroundf(x);e.y=(int16_t)lroundf(y);
 }
 if(down){raw_last_=e;onTouch(e);}else if(raw_down_){e=raw_last_;e.type=TouchEvent::Up;e.t_ms=now;e.epoch=input.epoch;onTouch(e);}
 raw_down_=down;
}
}
