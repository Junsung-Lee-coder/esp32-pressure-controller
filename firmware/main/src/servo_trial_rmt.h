#pragma once
// Classic ESP32; IDF 4.4.7 soc/rmt_struct.h and hal/esp32/include/hal/rmt_ll.h.
// Main owns RMT exclusively; one finite preloaded train, no driver/ISR, refill or TX loop.
#if !defined(PC_HOST_TEST)
#include "soc/rmt_struct.h"
#include "driver/periph_ctrl.h"
#elif defined(PC_HOST_TRIAL_RMT)
#include "trial_rmt_register_model.h"
#endif

struct TrialRmt {
  static constexpr uint32_t kLowUs=100; // explicit low delimiter on either side
  static constexpr uint32_t kPeriodUs=20000;
  struct Train { uint16_t width=0, tail=0; uint8_t frames=0; };
  static Train fit(uint16_t us,uint32_t span){
    Train p;
    if(span<us+2*kLowUs)return p;
    p.width=us;
    p.frames=1+(span-us-2*kLowUs)/kPeriodUs;
    p.tail=span-kLowUs-us-(p.frames-1)*kPeriodUs;
    return p;
  }
  static_assert(pc::kEscMsMax*1000u/kPeriodUs+2<64,"finite reverse must fit one RMT block");
#if !defined(PC_HOST_TEST) || defined(PC_HOST_TRIAL_RMT)
  static constexpr int kCh=7;
  static constexpr unsigned kSignal=RMT_SIG_OUT0_IDX+kCh;
  static constexpr uint32_t kTxEnd=1u<<(3*kCh), kError=4u<<(3*kCh);
  static PC_CUT_INLINE bool configured(){
    auto& c=RMT.conf_ch[kCh];
    return RMT.conf_ch[0].conf0.clk_en&&!RMT.conf_ch[0].conf0.mem_pd&&
        RMT.apb_conf.fifo_mask&&!RMT.apb_conf.mem_tx_wrap_en&&
        c.conf0.div_cnt==1&&c.conf0.mem_size==1&&!c.conf0.carrier_en&&
        !c.conf1.ref_always_on&&!c.conf1.mem_owner&&!c.conf1.tx_conti_mode&&
        !c.conf1.rx_en&&c.conf1.idle_out_en&&!c.conf1.idle_out_lv;
  }
  static void begin(){
    periph_module_enable(PERIPH_RMT_MODULE);
    RMT.conf_ch[0].conf0.clk_en=1;
    RMT.conf_ch[0].conf0.mem_pd=0;
    RMT.apb_conf.fifo_mask=1;
    RMT.apb_conf.mem_tx_wrap_en=0;
    auto& c=RMT.conf_ch[kCh];
    c.conf0.val=0; c.conf0.div_cnt=1; c.conf0.mem_size=1; // 1 MHz REF_TICK / 1
    c.conf1.val=0; c.conf1.idle_out_en=1;
    RMT.int_ena.val &= ~(7u<<(3*kCh)); // polled raw status; no RMT ISR
  }
  static PC_CUT_INLINE uint32_t word(const Train& p,unsigned i){
    return (i?kPeriodUs-p.width:kLowUs)|((0x8000u|p.width)<<16);
  }
  static bool program(const Train& p){
    if(!p.frames||!configured())return false;
    auto& c=RMT.conf_ch[kCh];
    c.conf1.tx_start=0; c.conf1.mem_rd_rst=1; c.conf1.mem_rd_rst=0;
    for(unsigned i=0;i<p.frames;++i)RMTMEM.chan[kCh].data32[i].val=word(p,i);
    RMTMEM.chan[kCh].data32[p.frames].val=p.tail; // low then explicit zero duration (end)
    RMT.int_clr.val=kTxEnd|kError;
    return armed(p);
  }
  static PC_CUT_INLINE bool material(const Train& p){
    if(!configured()||!p.frames||RMTMEM.chan[kCh].data32[p.frames].val!=p.tail)return false;
    for(unsigned i=0;i<p.frames;++i)if(RMTMEM.chan[kCh].data32[i].val!=word(p,i))return false;
    return true;
  }
  static PC_CUT_INLINE bool armed(const Train& p){return material(p)&&!(RMT.int_raw.val&(kTxEnd|kError));}
  static PC_CUT_INLINE bool startReady(){return configured()&&!(RMT.int_raw.val&(kTxEnd|kError));}
  static PC_CUT_INLINE void start(){RMT.conf_ch[kCh].conf1.tx_start=1;}
  static PC_CUT_INLINE bool ended(const Train& p){return (RMT.int_raw.val&(kTxEnd|kError))==kTxEnd&&material(p);}
#else
  // Host harnesses that do not model the peripheral may still exercise legacy
  // paths; bounded shot admission there intentionally fails closed.
  static constexpr unsigned kSignal=94;
  static void begin(){}
  static PC_CUT_INLINE bool configured(){return false;}
  static bool program(const Train&){return false;}
  static PC_CUT_INLINE bool armed(const Train&){return false;}
  static PC_CUT_INLINE bool startReady(){return false;}
  static PC_CUT_INLINE void start(){}
  static PC_CUT_INLINE bool ended(const Train&){return false;}
#endif
};
