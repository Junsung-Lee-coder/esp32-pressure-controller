#pragma once
// Classic ESP32, same 1 MHz REF_TICK and retained IDF 4.4.7 register
// semantics as the finite retreat train. Channel 6 has a separate memory
// block from the diagnostic/nonminimal retreat on channel 7.
#if !defined(PC_HOST_TEST)
#include "soc/rmt_struct.h"
#include "driver/periph_ctrl.h"
#endif

struct NeutralRmt {
  static constexpr int kCh=6;
  static constexpr uint32_t kLowUs=100;
#if !defined(PC_HOST_TEST) || defined(PC_HOST_NEUTRAL_RMT)
  static constexpr unsigned kSignal=RMT_SIG_OUT0_IDX+kCh;
  static constexpr uint32_t kTxEnd=1u<<(3*kCh),kError=4u<<(3*kCh);
  static void begin(){
    periph_module_enable(PERIPH_RMT_MODULE);
    RMT.conf_ch[0].conf0.clk_en=1;
    RMT.conf_ch[0].conf0.mem_pd=0;
    RMT.apb_conf.fifo_mask=1;
    RMT.apb_conf.mem_tx_wrap_en=0;
    auto& c=RMT.conf_ch[kCh];
    c.conf0.val=0;c.conf0.div_cnt=1;c.conf0.mem_size=1;
    c.conf1.val=0;c.conf1.idle_out_en=1;
    RMT.int_ena.val&=~(7u<<(3*kCh));
  }
  static PC_CUT_INLINE bool program(bool used,uint16_t width){
    auto& c=RMT.conf_ch[kCh];
    if(!RMT.conf_ch[0].conf0.clk_en||RMT.conf_ch[0].conf0.mem_pd||
       !RMT.apb_conf.fifo_mask||RMT.apb_conf.mem_tx_wrap_en||
       c.conf0.div_cnt!=1||c.conf0.mem_size!=1||c.conf0.carrier_en||c.conf1.ref_always_on||
       c.conf1.mem_owner||c.conf1.tx_conti_mode||c.conf1.rx_en||!c.conf1.idle_out_en||c.conf1.idle_out_lv||
       (used&&(RMT.int_raw.val&(kTxEnd|kError))!=kTxEnd))return false;
    c.conf1.tx_start=0;c.conf1.mem_rd_rst=1;c.conf1.mem_rd_rst=0;
    const uint32_t wave=kLowUs|((0x8000u|width)<<16);
    RMTMEM.chan[kCh].data32[0].val=wave;
    RMTMEM.chan[kCh].data32[1].val=kLowUs; // low delimiter, then zero-duration end
    RMT.int_clr.val=kTxEnd|kError;
    return RMTMEM.chan[kCh].data32[0].val==wave&&RMTMEM.chan[kCh].data32[1].val==kLowUs&&
           !(RMT.int_raw.val&(kTxEnd|kError));
  }
  static PC_CUT_INLINE bool complete(){return (RMT.int_raw.val&(kTxEnd|kError))==kTxEnd;}
  static PC_CUT_INLINE void start(){RMT.conf_ch[kCh].conf1.tx_start=1;}
#else
  static constexpr unsigned kSignal=93;
  static void begin(){}
  static PC_CUT_INLINE bool program(bool,uint16_t){return false;}
  static PC_CUT_INLINE bool complete(){return false;}
  static PC_CUT_INLINE void start(){}
#endif
};
