#pragma once
#include "pcr_crypto.h"
#include <stdint.h>
#include <stddef.h>
#include <string.h>
namespace r3 {
static const uint8_t CHANNEL=6;
static const uint32_t VERSION=30000, SLOT_SIZE=0x1e0000;
static const char BOARD[]="ESP32-2432S028";
#if defined(PC_USE_BLE)
static const char PROFILE[]="R3-BLE-TEST";
#elif defined(PANEL_ST7789)
static const char PROFILE[]="R3-ST7789";
#else
static const char PROFILE[]="R3-ILI9341";
#endif
// Canonical metadata: 4 magic, u32 version/schema/chip/size, board[24], profile[16], raw SHA[32].
static const size_t META_SIZE=92;
enum class OtaState:uint8_t {Off,Idle,Upload,Verify,Staged,Error,Reboot};
class OtaIo {
 public:
 virtual ~OtaIo(){}
 virtual bool begin(uint32_t n)=0;
 virtual bool write(const uint8_t* p,size_t n)=0;
 virtual bool finish()=0; // SDK image/chip validation, WITHOUT selecting boot
 virtual bool read(uint32_t off,uint8_t* p,size_t n)=0;
 virtual bool select()=0;
 virtual void abort()=0;
};
inline uint32_t u32(const uint8_t*p){return uint32_t(p[0])|(uint32_t(p[1])<<8)|(uint32_t(p[2])<<16)|(uint32_t(p[3])<<24);}
inline void put32(uint8_t*p,uint32_t n){for(int i=0;i<4;++i)p[i]=uint8_t(n>>(8*i));}
// Only explicit maintenance admission enables this core. Secret and random nonce supplied by device.
class Ota {
 OtaIo& io_; uint8_t key_[32]={},nonce_[32]={},meta_[META_SIZE]={};
 uint32_t next_=1,size_=0,have_=0; bool enabled_=false,issued_=false;
 pcr::Sha256 sha_; OtaState state_=OtaState::Off;
 public:
 explicit Ota(OtaIo&i):io_(i){}
 OtaState state()const{return state_;}
 uint32_t received()const{return have_;}
 uint32_t expected()const{return size_;}
 void receipt(uint32_t seq,uint8_t op,uint8_t out[70])const {
   put32(out,seq);out[4]=op;out[5]=uint8_t(state_);memcpy(out+6,meta_+60,32);
   uint8_t b[82];memcpy(b,"PCOTA3-REPLY",12);memcpy(b+12,nonce_,32);memcpy(b+44,out,38);
   pcr::hmac_sha256(key_,32,b,sizeof(b),out+38);
 }
 bool enable(const uint8_t key[32],bool safe){if(!safe||enabled_||pcr::is_all_zero(key,32))return false;memcpy(key_,key,32);enabled_=true;issued_=false;state_=OtaState::Idle;return true;}
 void disable(){io_.abort();enabled_=issued_=false;pcr::secure_zero(key_,32);state_=OtaState::Off;}
 bool challenge(const uint8_t nonce[32],uint8_t out[32]){if(!enabled_||(state_!=OtaState::Idle&&state_!=OtaState::Error))return false;memcpy(nonce_,nonce,32);memcpy(out,nonce,32);next_=1;issued_=true;return true;}
 // HMAC domain: "PCOTA3" || nonce32 || seqLE32 || op1 || canonical meta92 (zero for nonstage).
 bool auth(uint8_t op,uint32_t seq,const uint8_t meta[META_SIZE],const uint8_t tag[32]){
   if(!enabled_||!issued_||seq!=next_||next_==0xffffffffu)return false;
   uint8_t buf[6+32+4+1+META_SIZE],expected[32];memcpy(buf,"PCOTA3",6);memcpy(buf+6,nonce_,32);put32(buf+38,seq);buf[42]=op;memcpy(buf+43,meta,META_SIZE);
   pcr::hmac_sha256(key_,32,buf,sizeof(buf),expected);
   bool ok=pcr::ct_equal(tag,expected,32);pcr::secure_zero(expected,32);if(ok)++next_;return ok;
 }
 bool stage(uint32_t seq,const uint8_t*meta,const uint8_t*tag){
   if(state_!=OtaState::Idle&&state_!=OtaState::Error)return false;
   if(!auth(1,seq,meta,tag))return false;
   if(memcmp(meta,"R3OT",4)||u32(meta+4)!=VERSION||u32(meta+8)!=1||u32(meta+12)!=0||u32(meta+16)<288||u32(meta+16)>SLOT_SIZE||memcmp(meta+20,BOARD,sizeof(BOARD))||memcmp(meta+44,PROFILE,sizeof(PROFILE)))return fail();
   // All padding must be canonical, not merely NUL-terminated prefixes.
   for(size_t i=20+sizeof(BOARD);i<44;++i)if(meta[i])return fail();
   for(size_t i=44+sizeof(PROFILE);i<60;++i)if(meta[i])return fail();
   memcpy(meta_,meta,META_SIZE);size_=u32(meta+16);have_=0;sha_.init();
   if(!io_.begin(size_))return fail();state_=OtaState::Upload;return true;
 }
 bool chunk(const uint8_t*p,size_t n){if(state_!=OtaState::Upload)return false;if(n>size_-have_)return fail();if(!io_.write(p,n))return fail();sha_.update(p,n);have_+=uint32_t(n);return true;}
 bool verify(){
   if(state_!=OtaState::Upload||have_!=size_)return fail();state_=OtaState::Verify;
   uint8_t digest[32];sha_.final(digest);if(!pcr::ct_equal(digest,meta_+60,32)||!io_.finish())return fail();
   pcr::Sha256 readsha;uint8_t buf[512];for(uint32_t off=0;off<size_;){size_t n=size_-off;if(n>sizeof(buf))n=sizeof(buf);if(!io_.read(off,buf,n))return fail();readsha.update(buf,n);off+=n;}readsha.final(digest);
   if(!pcr::ct_equal(digest,meta_+60,32))return fail();state_=OtaState::Staged;return true;
 }
 bool action(uint8_t op,uint32_t seq,const uint8_t tag[32]){uint8_t z[META_SIZE]={};if(!auth(op,seq,z,tag))return false;if(op==3){io_.abort();state_=OtaState::Idle;return true;}if(op!=2||state_!=OtaState::Staged)return false;if(!io_.select())return fail();state_=OtaState::Reboot;issued_=false;return true;}
 bool fail(){io_.abort();state_=OtaState::Error;return false;}
};
}
