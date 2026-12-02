#pragma once
// pc_rfw_trace.h -- PRIVATE bounded diagnostic of the remote-firmware cache -> Offer -> request seam (console `qual rfw`).
// Diagnostic only: nothing here gates, permits, retries or changes a decision; every hook records a value the product code
// already computed. Fixed numeric facts only: no key, SSID, password, packet body, counter value or secret-derived hash.
// (*_sha = the first 4 bytes of the SHA-256 of the cached PUBLIC release image, as its verified metadata holds it.)
// page() loads atomics and formats them: no SD, NVS, radio, queue or App call, no allocation; it changes no state.
// Writers: the radio owner task (bracketed by rev: check / verify / exchange / transfer-start facts), publish() under the
// Connection mux (bracketed by view_rev) and the ESP-NOW receive callback (independent counters).
// Everything is RAM of the current boot: a reset clears it.
#include <atomic>
#include <stdarg.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include "pc_conn.h"
namespace pc { namespace rfw_trace {
struct Store {
  std::atomic<uint32_t> rev{0},view_rev{0};
  // last Wi-Fi check of this boot: per profile state | err<<8 | http<<16 (pc::RfwFetch, pc::OtaError), manifest code
  std::atomic<uint32_t> chk_n{0},chk_at{0},chk0{0},chk0_code{0},chk1{0},chk1_code{0};
  // full verification at the pairing window: per profile offerable memo, code, size, image hash prefix
  std::atomic<uint32_t> ver_n{0},ver_done{0},ver_t0{0},ver_ms{0},ver0{0},ver0_code{0},ver0_size{0},ver0_sha{0},ver1{0},ver1_code{0},ver1_size{0},ver1_sha{0};
  // PCN3 exchange in the owner task
  std::atomic<uint32_t> deq{0},stale{0},rej{0},query{0},cap{0},cap_code{0},avail_n{0},avail_last{0},offer{0},offer_fw{0},offer_flags{0},offer_at{0},offer_pa{0},
    ack{0},ack_last{0},send_err{0},fwstart{0},fwbegin_n{0},fwbegin_last{0};
  // ConnView facts of the feature at the last publish()
  std::atomic<uint32_t> view_n{0},view{0},view_code{0},view_rcode{0};
  // ESP-NOW receive callback: 80-byte PCN3 frames
  std::atomic<uint32_t> rx{0},rx_full{0},rx_other{0},rx_at{0};
};
inline Store& store(){static Store s;return s;}
struct Edit {Store& s;Edit():s(store()){s.rev.fetch_add(1);}~Edit(){s.rev.fetch_add(1);}};
struct Image {uint32_t ok,code,size,sha;};
// fwAvailable(): why the Offer may not advertise an image (0 = it may). Same order as rfw::BaseService::offerFor.
enum Why : uint32_t { Offerable=0, Dirty=1, Sending=2, CapInvalid=3, CapNoReceiver=4, ProfileUnknown=5, NotVerified=6, NotNewer=7 };
// fwBegin(): the stage that ended the request (Armed = the transfer session is armed).
enum Begin : uint32_t { HoldRefused=1, RadioHoldRefused=2, ServerRefused=3, Armed=4 };
inline uint32_t fetchWord(uint32_t state,uint32_t err,uint32_t http){return (state&0xffu)|((err&0xffu)<<8)|((http&0xffffu)<<16);}
inline void checked(uint32_t now,uint32_t w0,uint32_t c0,uint32_t w1,uint32_t c1){Edit e;Store&s=e.s;s.chk_n.fetch_add(1);s.chk_at.store(now);s.chk0.store(w0);s.chk0_code.store(c0);s.chk1.store(w1);s.chk1_code.store(c1);}
inline void verifyBegin(uint32_t now){Edit e;e.s.ver_n.fetch_add(1);e.s.ver_t0.store(now);}
inline void verifyEnd(uint32_t now,const Image& a,const Image& b){Edit e;Store&s=e.s;
  s.ver0.store(a.ok);s.ver0_code.store(a.code);s.ver0_size.store(a.size);s.ver0_sha.store(a.sha);s.ver1.store(b.ok);s.ver1_code.store(b.code);s.ver1_size.store(b.size);s.ver1_sha.store(b.sha);
  s.ver_ms.store(now-s.ver_t0.load());s.ver_done.fetch_add(1);}
inline void stale(){Edit e;e.s.deq.fetch_add(1);e.s.stale.fetch_add(1);}
inline void learned(bool parsed,bool capable,uint32_t profile,uint32_t code){Edit e;e.s.query.fetch_add(1);e.s.cap.store((parsed?1u:0u)|(capable?2u:0u)|((profile&0xffu)<<8));e.s.cap_code.store(code);}
inline void available(bool ok,uint32_t why){Edit e;e.s.avail_n.fetch_add(1);e.s.avail_last.store((why&0xffu)|(ok?0x100u:0u));}
inline void began(uint32_t stage){Edit e;e.s.fwbegin_n.fetch_add(1);e.s.fwbegin_last.store(stage);}
// One dequeued fresh frame: replied = the unchanged NowMain authenticated it and built a reply (Offer or Ack).
inline void exchanged(bool replied,bool fwStart,bool offer,bool ack,uint32_t flags,bool sent,uint32_t pairAllowed,uint32_t now){Edit e;Store&s=e.s;s.deq.fetch_add(1);
  if(!replied){s.rej.fetch_add(1);return;}
  if(fwStart)s.fwstart.fetch_add(1);
  if(offer){s.offer.fetch_add(1);if(flags&2u)s.offer_fw.fetch_add(1);s.offer_flags.store(flags);s.offer_at.store(now);s.offer_pa.store(pairAllowed);}
  else if(ack){s.ack.fetch_add(1);s.ack_last.store(flags);}
  if(!sent)s.send_err.fetch_add(1);}
// Called by publish() while it holds the Connection mux.
inline void view(const ConnView& v){Store&s=store();s.view_rev.fetch_add(1);
  s.view.store((v.rfw_storage?1u:0u)|(v.rfw_cached?2u:0u)|(v.rfw_remote_known?4u:0u)|(v.rfw_remote_capable?8u:0u)|((uint32_t(v.rfw)&3u)<<4)|((uint32_t(v.rfw_fetch)&7u)<<6)|
    ((uint32_t(v.rfw_fetch_err)&31u)<<9)|((uint32_t(v.rfw_status)&15u)<<14)|((uint32_t(v.rfw_remote_profile)&3u)<<18)|((uint32_t(v.remote)&7u)<<20)|(v.remote_enabled?1u<<23:0u)|((uint32_t(v.rfw_pct)&127u)<<24));
  s.view_code.store(v.rfw_cached_code);s.view_rcode.store(v.rfw_remote_code);s.view_n.fetch_add(1);s.view_rev.fetch_add(1);}
inline void rx(bool queued,uint32_t now){Store&s=store();if(queued){s.rx.fetch_add(1);s.rx_at.store(now);}else s.rx_full.fetch_add(1);}
inline void rxOther(){store().rx_other.fetch_add(1);}
// ---- the page: sections of at most 16 values keep the caller's stack frame small; "valid" (last key) = no writer was
// inside a bracket between the first and the last load.
inline unsigned u(const std::atomic<uint32_t>& a){return unsigned(a.load());}
struct Text {char* p;size_t cap,n;bool ok;
  void f(const char* fmt,...) __attribute__((format(printf,2,3))) {
    if(!ok)return;va_list a;va_start(a,fmt);const int z=vsnprintf(p+n,cap-n,fmt,a);va_end(a);
    if(z<0||size_t(z)>=cap-n)ok=false;else n+=size_t(z);}
};
inline bool page(char* out,size_t cap,uint32_t now){Store&s=store();if(!out||!cap)return false;Text t={out,cap,0,true};
  const uint32_t r0=s.rev.load(),w0=s.view_rev.load();const unsigned vw=u(s.view),c0=u(s.chk0),c1=u(s.chk1),cp=u(s.cap),al=u(s.avail_last);
  t.f("{\"rfw_trace\":{\"v\":1,\"now\":%u,\"view_n\":%u,\"storage\":%u,\"cached\":%u,\"cached_code\":%u,\"remote_known\":%u,\"remote_capable\":%u,\"remote_profile\":%u,\"remote_code\":%u,"
      "\"xfer\":%u,\"xfer_pct\":%u,\"xfer_status\":%u,\"fetch\":%u,\"fetch_err\":%u,\"mode\":%u,\"enabled\":%u,",
      unsigned(now),u(s.view_n),vw&1u,(vw>>1)&1u,u(s.view_code),(vw>>2)&1u,(vw>>3)&1u,(vw>>18)&3u,u(s.view_rcode),
      (vw>>4)&3u,(vw>>24)&127u,(vw>>14)&15u,(vw>>6)&7u,(vw>>9)&31u,(vw>>20)&7u,(vw>>23)&1u);
  t.f("\"chk_n\":%u,\"chk_at\":%u,\"chk0\":%u,\"chk0_err\":%u,\"chk0_http\":%u,\"chk0_code\":%u,\"chk1\":%u,\"chk1_err\":%u,\"chk1_http\":%u,\"chk1_code\":%u,",
      u(s.chk_n),u(s.chk_at),c0&0xffu,(c0>>8)&0xffu,c0>>16,u(s.chk0_code),c1&0xffu,(c1>>8)&0xffu,c1>>16,u(s.chk1_code));
  t.f("\"ver_n\":%u,\"ver_done\":%u,\"ver_t0\":%u,\"ver_ms\":%u,\"ver0\":%u,\"ver0_code\":%u,\"ver0_size\":%u,\"ver0_sha\":%u,\"ver1\":%u,\"ver1_code\":%u,\"ver1_size\":%u,\"ver1_sha\":%u,",
      u(s.ver_n),u(s.ver_done),u(s.ver_t0),u(s.ver_ms),u(s.ver0),u(s.ver0_code),u(s.ver0_size),u(s.ver0_sha),u(s.ver1),u(s.ver1_code),u(s.ver1_size),u(s.ver1_sha));
  t.f("\"rx\":%u,\"rx_full\":%u,\"rx_other\":%u,\"rx_at\":%u,\"deq\":%u,\"stale\":%u,\"rej\":%u,\"query\":%u,\"cap\":%u,\"cap_profile\":%u,\"cap_code\":%u,\"avail_n\":%u,\"avail_ok\":%u,\"avail_why\":%u,",
      u(s.rx),u(s.rx_full),u(s.rx_other),u(s.rx_at),u(s.deq),u(s.stale),u(s.rej),u(s.query),cp&3u,(cp>>8)&0xffu,u(s.cap_code),u(s.avail_n),(al>>8)&1u,al&0xffu);
  t.f("\"offer\":%u,\"offer_fw\":%u,\"offer_flags\":%u,\"offer_at\":%u,\"offer_pa\":%u,\"ack\":%u,\"ack_last\":%u,\"send_err\":%u,\"fwstart\":%u,\"fwbegin_n\":%u,\"fwbegin_last\":%u,",
      u(s.offer),u(s.offer_fw),u(s.offer_flags),u(s.offer_at),u(s.offer_pa),u(s.ack),u(s.ack_last),u(s.send_err),u(s.fwstart),u(s.fwbegin_n),u(s.fwbegin_last));
  const bool valid=!(r0&1u)&&r0==s.rev.load()&&!(w0&1u)&&w0==s.view_rev.load();
  t.f("\"valid\":%s}}",valid?"true":"false");
  return t.ok;}
}}
