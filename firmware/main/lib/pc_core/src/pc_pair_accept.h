#pragma once
#include <atomic>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
namespace pc { namespace pair_accept {
// Fixed public diagnostic enum. No text, credentials, keys, body or stack capture.
enum Event : uint32_t { None=0, Input=1, Hit=2, Activated=3, Requested=4, Queued=5, Accepted=6,
 Epoch=10, Interlock=11, BlockedHit=12, Disabled=13, Consumed=14, Outside=15, Hold=16,
 Transfer=17, Off=18, NotStopped=19, NoPort=20, AppOta=21, AppSafety=22, NotExternal=23,
 OpenRefused=24, PortBoot=25, PortOta=26, PortMaintenance=27, PortDirty=28, PortBusy=29,
 NativeEpoch=30, NativeSafety=31, RadioRefused=32, AppClosed=33,
 AppMaintenance=40, AppRecovery=41, AppServo=42, AppPending=43, AppStopPending=44, AppRunState=45, NativeWindow=46, NativeActive=47, NativeMaintenance=48 };
// UI/App/request are one synchronous UI call chain. Native service has its own writer slot.
// All fields are atomic; revision checks reject torn observations without waiting or affecting control.
struct Slot { std::atomic<uint32_t> rev{0},seq{0},input{0},epoch{0},event{0},first{0},flags{0},conditions{0},view{0},app{0},port{0},window{0}; };
inline Slot& ui(){static Slot s;return s;} inline Slot& native(){static Slot s;return s;}
inline std::atomic<uint32_t>& live(){static std::atomic<uint32_t> n{0};return n;}
inline void event(Slot& s,Event e){s.event.store(e);if(e>=Epoch&&s.first.load()==0)s.first.store(e);}
inline void begin(uint32_t id,uint32_t ep,uint32_t flags,uint32_t bits,uint32_t view){Slot&s=ui();s.rev.fetch_add(1);uint32_t n=s.seq.load()+1;if(!n)++n;s.seq.store(n);s.input.store(id);s.epoch.store(ep);s.first.store(0);s.flags.store(flags);s.conditions.store(bits);s.view.store(view);s.app.store(0);s.port.store(0);s.window.store(0);event(s,Input);s.rev.fetch_add(1);live().store(0);}
inline std::atomic<bool>& tracking(){static std::atomic<bool> b{false};return b;}
inline void stage(Event e){Slot&s=ui();if(!tracking().load()||!s.seq.load())return;s.rev.fetch_add(1);event(s,e);s.rev.fetch_add(1);}
inline void context(uint32_t flags,uint32_t bits,uint32_t view){Slot&s=ui();s.rev.fetch_add(1);s.flags.store(flags);s.conditions.store(bits);s.view.store(view);s.rev.fetch_add(1);}
inline void app(Event e,uint32_t w=0){if(!live().load())return;Slot&s=ui();s.rev.fetch_add(1);s.app.store(e);if(w)s.window.store(w);event(s,e);s.rev.fetch_add(1);}
inline void port(Event e){if(!live().load())return;Slot&s=ui();s.rev.fetch_add(1);s.port.store(e);event(s,e);s.rev.fetch_add(1);}
inline void owner(uint32_t seq,uint32_t ep,Event e){if(!seq)return;Slot&s=native();s.rev.fetch_add(1);if(s.seq.load()!=seq)s.first.store(0);s.seq.store(seq);s.epoch.store(ep);event(s,e);s.rev.fetch_add(1);}
struct Snapshot {uint32_t seq,input,epoch,event,first,flags,conditions,view,app,port,window;bool valid;};
inline Snapshot read(Slot&s){const uint32_t a=s.rev.load();Snapshot r={s.seq.load(),s.input.load(),s.epoch.load(),s.event.load(),s.first.load(),s.flags.load(),s.conditions.load(),s.view.load(),s.app.load(),s.port.load(),s.window.load(),false};r.valid=!(a&1)&&a==s.rev.load();return r;}
inline bool page(char*out,size_t cap){const auto u=read(ui()),n=read(native());const int z=snprintf(out,cap,"{\"pair_accept\":{\"seq\":%u,\"input\":%u,\"epoch\":%u,\"event\":%u,\"first\":%u,\"flags\":%u,\"conditions\":%u,\"view\":%u,\"app\":%u,\"port\":%u,\"window\":%u,\"valid\":%s,\"native_seq\":%u,\"native_epoch\":%u,\"native_event\":%u,\"native_first\":%u,\"native_valid\":%s}}",u.seq,u.input,u.epoch,u.event,u.first,u.flags,u.conditions,u.view,u.app,u.port,u.window,u.valid?"true":"false",n.seq,n.epoch,n.event,n.first,n.valid?"true":"false");return z>=0&&size_t(z)<cap;}
}}
