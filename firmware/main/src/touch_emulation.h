// Bounded SERIAL input only. No direct run/jog/calibration or actuator calls.
// QueueHandle_t/xQueueSend are supplied by Arduino (or the contained host target shim).
#pragma once
#include "pc_app.h"
#include "pc_ui.h"
#include <atomic>
namespace pc {
class TargetTouchQueue {
  QueueHandle_t* queue_;
 public:
  explicit TargetTouchQueue(QueueHandle_t* queue):queue_(queue){}
  bool put(const TouchEvent& e){return *queue_ && xQueueSend(*queue_,&e,0)==pdTRUE;}
};
class TouchEmulation {
 public:
  enum Phase : uint8_t { Idle=0, PendingDown, Held, PendingUp, Cancelling, ApplyingUp };
  struct Observation { uint32_t id; Phase phase; uint32_t delivered_down; uint32_t completed; uint32_t cancelled; };
  TouchEmulation(App& app,Lock& lock,TargetTouchQueue& queue):app_(app),lock_(lock),queue_(queue){}
  void physicalContact(bool down){physical_.store(down);}
  // GUI task publishes Ui::stopVisible(); the serial task must never read Ui state directly.
  // Unpublished means STOP-bearing, so the fast STOP fails closed.
  void publishStopContext(bool visible){stop_context_.store(visible);}
  bool tap(int x,int y,uint32_t epoch,uint32_t now){return begin(x,y,30,epoch,now,false);}
  bool hold(int x,int y,uint32_t ms,uint32_t epoch,uint32_t now){return begin(x,y,ms,epoch,now,true);}
  Observation observe(){Guard g(lock_);return {id_,phase_,delivered_,completed_,cancelled_};}
  // Explicit disarm shares the owner mutex with delivery/admission. cancel() performs
  // STOP-generation invalidation; queued/applied cleanup Up still owns the interlock.
  void disarm(){Guard g(lock_);cancel();}
  // The input task services expiry independently of GUI rendering; GUI also services cleanup.
  // Only the GUI task calls deliver. The serial task calls tap/hold/observe.
  void tick(uint32_t now){
    Guard g(lock_);
    if(phase_==Idle)return;
    if(epoch_!=app_.inputEpoch() || app_.maintenanceActive() || physical_.load())cancel();
    if(phase_==PendingDown && (int32_t)(now-until_)>=0)cancel();
    if(phase_==Held && (int32_t)(now-until_)>=0){
      TouchEvent e=event(TouchEvent::Up,now);
      if(queue_.put(e))phase_=PendingUp;else cancel();
    }
    if(phase_==Cancelling && !cleanup_queued_ && !app_.maintenanceActive()){
      TouchEvent e=event(TouchEvent::Up,now);e.epoch=app_.inputEpoch();
      cleanup_queued_=queue_.put(e); // STOP already cancelled UI/Engine; never re-admit while pending.
    }
  }
  void deliver(TouchEvent e,uint32_t now,Ui& ui){
    bool synthetic=e.emulation_id!=0,cleanup=false,up=e.type==TouchEvent::Up;
    {
      Guard g(lock_);
      if(!synthetic){
        if(phase_!=Idle && (e.type!=TouchEvent::Raw || rawContact(e.raw) || ui.physicalRawHeld()))cancel(); // idle raw samples are not contact owners
      }else{
        if(phase_==Idle || e.emulation_id!=id_)return;
        if(epoch_!=app_.inputEpoch() || app_.maintenanceActive() || physical_.load() || ui.screenId()==ui::SC_TOUCHCAL)cancel();
        if(phase_==Cancelling){
          if(!up)return;
          if(app_.maintenanceActive()){cleanup_queued_=false;return;}
          cleanup=true;cleanup_queued_=false;e.epoch=app_.inputEpoch();epoch_=e.epoch;
        }else if(e.type==TouchEvent::Down){
          if(phase_!=PendingDown)return;
          if((int32_t)(now-until_)>=0){cancel();return;}
          // Do not credit queue residence as GUI hold time or extend the acceptance deadline.
          e.t_ms=now;phase_=Held;++delivered_;
        }else if(!up || phase_!=PendingUp)return;
        if(up)phase_=ApplyingUp;
      }
    }
    // Never hold the producer mutex across UI/storage/render callbacks. STOP is independent.
    if(!app_.maintenanceActive())ui.onTouch(e);
    stop_context_.store(ui.stopVisible());
    {
      Guard g(lock_);
      if(!synthetic)return;
      if(app_.maintenanceActive() || epoch_!=app_.inputEpoch()){
        cancel();cleanup_queued_=false;return;
      }
      if(up){phase_=Idle;if(!cleanup)++completed_;}
    }
  }
 private:
  struct Guard {Lock& l;explicit Guard(Lock& x):l(x){l.lock();}~Guard(){l.unlock();}};
  App& app_;Lock& lock_;TargetTouchQueue& queue_;
  std::atomic<bool> physical_{false};
  std::atomic<bool> stop_context_{true};
  Phase phase_=Idle;uint32_t id_=0,epoch_=0,until_=0,delivered_=0,completed_=0,cancelled_=0;
  int x_=0,y_=0;bool cleanup_queued_=false;
  TouchEvent event(TouchEvent::Type type,uint32_t now){
    TouchEvent e={};e.type=type;e.x=x_;e.y=y_;e.raw_x=e.raw_y=-1;e.t_ms=now;e.epoch=epoch_;e.epoch_valid=true;e.emulation_id=id_;e.hold_until_ms=until_;return e;
  }
  void cancel(){
    if(phase_==Idle || phase_==Cancelling)return;
    // Existing STOP generation invalidates both queued inputs and final Engine apply.
    if(epoch_==app_.inputEpoch())app_.stop(StopReason::Console);
    phase_=Cancelling;cleanup_queued_=false;++cancelled_;
  }
  bool begin(int x,int y,uint32_t ms,uint32_t epoch,uint32_t now,bool held){
    Guard g(lock_);
    // The independent STOP hitbox exists only where the Ui draws and honors it (including while another gesture is pending);
    // elsewhere (e.g. Home Settings) the point is ordinary production navigation input.
    if(x<0 || x>=320 || y<0 || y>=240 || ms<1 || ms>2000)return false;
    // Active Run/Jog/Cal keeps STOP priority in the quiet rectangle. R322 settings / 연결 widgets stay above y196.
    const bool stop=ui::rcContains(ui::stopRect(),x,y) && (stop_context_.load() || app_.controlActive());
    if(stop){
      app_.stop(StopReason::Console);
      if(phase_!=Idle){cancel();return !held;} // legacy tap ACK: STOP accepted, no new gesture.
      if(held)return false; // never emit a queued-hold ACK for immediate STOP only.
      epoch=app_.inputEpoch();
    }
    if(phase_!=Idle || physical_.load() || app_.maintenanceActive() || epoch!=app_.inputEpoch())return false;
    if(held){InfoStatus info;app_.getInfo(&info);if(!info.output_enabled)return false;}
    x_=x;y_=y;epoch_=epoch;until_=now+ms;cleanup_queued_=false;
    if(++id_==0)++id_;
    TouchEvent e=event(TouchEvent::Down,now);
    if(!queue_.put(e))return false;
    phase_=PendingDown;return true;
  }
};
} // namespace pc
