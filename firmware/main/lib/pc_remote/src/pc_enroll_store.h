#pragma once
// Consumer enrollment records. No boot migration, erase, key generation or counter initialization.
// Two 48-byte epoch banks bind the key, peer and counter in ONE CRC/readback-verified SlotRecord.
// A separate selector selects only complete banks. An inactive preparation never overwrites the usable pair.
#include "pc_now.h"
namespace pcen {
class Storage:public pcr::Storage {public:virtual bool exists(const char*)=0;};
struct Credential {
 bool valid=false,paired=false;uint8_t key[32]={},peer[6]={};uint64_t high=0;
 void id(uint8_t out[8])const{uint8_t h[32];pcr::sha256(key,32,h);memcpy(out,h,8);pcr::secure_zero(h,32);}
 bool sameId(const uint8_t x[8])const{uint8_t h[8];id(h);return valid&&pcr::ct_equal(x,h,8);}
};
class Store:public r3::CounterBacking {
 Storage& io_;pcr::SlotRecord bank0_,bank1_,selector_,legacyCount_;Credential bank_[2],legacy_;
 uint8_t sel_[32]={};int selected_=0;bool fatal_=false;
 Credential* get(int code){return code==1?&legacy_:code>=2&&code<=3?&bank_[code-2]:nullptr;}
 const Credential* get(int code)const{return code==1?&legacy_:code>=2&&code<=3?&bank_[code-2]:nullptr;}
 pcr::SlotRecord& record(int code){return code==2?bank0_:bank1_;}
 bool putCredential(int code,const Credential& c){uint8_t b[48]={};b[0]=1;b[1]=c.paired?1:0;memcpy(b+2,c.key,32);memcpy(b+34,c.peer,6);r3::put64(b+40,c.high);if(!record(code).store(b,48)){pcr::secure_zero(b,48);return false;}bank_[code-2]=c;pcr::secure_zero(b,48);return true;}
 bool saveSelector(const uint8_t b[32]){if(!selector_.store(b,32))return false;memcpy(sel_,b,32);return true;}
 bool loadBank(int code){uint8_t b[48]={};size_t n=0;Credential c;if(!record(code).load(b,48,&n)||n!=48||b[0]!=1||b[1]>1||pcr::is_all_zero(b+2,32)||(b[34]&1)||pcr::is_all_zero(b+34,6))return false;c.valid=true;c.paired=b[1];memcpy(c.key,b+2,32);memcpy(c.peer,b+34,6);c.high=r3::u64(b+40);bank_[code-2]=c;pcr::secure_zero(b,48);return true;}
 bool fieldValid(int index,int idIndex)const{int code=sel_[index];const Credential*c=get(code);return !code||(c&&c->sameId(sel_+idIndex));}
 public:
 enum Phase{None=0,Prepared=1,Committed=2,Final=3};
 Store(Storage&s,const char*legacyCounter):io_(s),bank0_(s,"ep0"),bank1_(s,"ep1"),selector_(s,"esel"),legacyCount_(s,legacyCounter){}
 ~Store(){pcr::secure_zero(bank_,sizeof bank_);pcr::secure_zero(&legacy_,sizeof legacy_);}
 void boot(const uint8_t*k,const uint8_t*p,bool paired){
  bank_[0]=Credential();bank_[1]=Credential();legacy_=Credential();memset(sel_,0,32);sel_[0]=1;fatal_=false;
  if(k&&p&&!pcr::is_all_zero(k,32)&&!pcr::is_all_zero(p,6)&&!(p[0]&1)){legacy_.valid=true;legacy_.paired=paired;memcpy(legacy_.key,k,32);memcpy(legacy_.peer,p,6);uint8_t b[8];size_t n=0;legacy_.high=legacyCount_.load(b,8,&n)&&n==8?r3::u64(b):UINT64_MAX;}
  loadBank(2);loadBank(3);size_t n=0;uint8_t b[32]={};
  if(selector_.load(b,32,&n)){
   if(n!=32||b[0]!=1||b[1]>3||b[2]>3||b[3]>Final||b[4]>3){fatal_=true;selected_=0;return;}memcpy(sel_,b,32);
   if((sel_[3]!=None)!=(sel_[2]!=0)){fatal_=true;selected_=0;return;}
   const bool aok=fieldValid(1,8),pok=fieldValid(2,16),oldok=fieldValid(4,24);
   // A new explicit attempt can replace only an INACTIVE preparation before its selector commits.
   // A cut there may leave the old selector pointing at an orphaned preparation, not a damaged active pair.
   if(!aok&&sel_[3]==Final&&oldok){sel_[1]=sel_[4];memcpy(sel_+8,sel_+24,8);sel_[2]=sel_[3]=sel_[4]=0;memset(sel_+16,0,16);}
   else if(aok&&!pok&&sel_[3]!=Final){sel_[2]=sel_[3]=sel_[4]=0;memset(sel_+16,0,16);}
   else if(!aok||!pok||!oldok){fatal_=true;selected_=0;return;}
  }else if(io_.exists("esela")||io_.exists("eselb")){
   // First-ever torn selector has no previously selected epoch. Retain legacy if present;
   // never infer a committed pair from an orphan bank. Recovery waits for a NEW explicit handshake.
   if((bank_[0].valid&&bank_[0].paired)||(bank_[1].valid&&bank_[1].paired)){fatal_=true;selected_=0;return;}
   if(legacy_.valid){sel_[1]=1;legacy_.id(sel_+8);}
  }else if(legacy_.valid){sel_[1]=1;legacy_.id(sel_+8);}
  selected_=normalCode();
 }
 int normalCode()const{return fatal_?0:sel_[3]==Final?sel_[4]:sel_[1];}
 const Credential* normal()const{const Credential*c=get(normalCode());return c&&c->valid?c:nullptr;}
 const Credential* active()const{const Credential*c=get(fatal_?0:sel_[1]);return c&&c->valid?c:nullptr;}
 const Credential* pending()const{const Credential*c=get(fatal_?0:sel_[2]);return c&&c->valid?c:nullptr;}
 Phase phase()const{return Phase(sel_[3]);}
 bool confirmed()const{const Credential*c=active();return !fatal_&&phase()==None&&c&&c->paired;}
 bool selectNormal(){selected_=normalCode();return normal()!=nullptr;}
 bool selectPending(){if(!pending()||phase()<Committed)return false;selected_=sel_[2];return true;}
 const Credential* selected()const{const Credential*c=get(selected_);return c&&c->valid?c:nullptr;}
 bool selectedConfirmed()const{return selected_==sel_[1]&&confirmed();}
 bool loadCounter(uint64_t& n)override{const Credential*c=selected();if(!c||c->high==UINT64_MAX)return false;n=c->high;return true;}
 bool saveCounter(uint64_t n)override{const Credential*c=selected();if(!c||n<c->high||c->high==UINT64_MAX)return false;Credential next=*c;next.high=n;if(selected_==1){uint8_t b[8];r3::put64(b,n);if(!legacyCount_.store(b,8))return false;legacy_=next;return true;}return putCredential(selected_,next);}
 bool stage(const uint8_t key[32],const uint8_t peer[6]){
  if(fatal_||pcr::is_all_zero(key,32)||pcr::is_all_zero(peer,6)||(peer[0]&1))return false;
  if(pending()&&!memcmp(pending()->key,key,32)&&!memcmp(pending()->peer,peer,6))return true;
  // Never reuse a key with a newly zeroed counter, even for an abandoned bank.
  for(int i=1;i<=3;++i){const Credential*c=get(i);if(c&&c->valid&&!memcmp(c->key,key,32))return false;}
  uint8_t s[32];memcpy(s,sel_,32);if(s[3]==Final){s[1]=s[4];memcpy(s+8,s+24,8);}
  int code=s[1]==2?3:2;Credential c;c.valid=true;memcpy(c.key,key,32);memcpy(c.peer,peer,6);
  if(!putCredential(code,c))return false;s[2]=uint8_t(code);s[3]=Prepared;s[4]=0;memset(s+24,0,8);c.id(s+16);
  return saveSelector(s);
 }
 bool commit(){if(!pending())return false;if(phase()>=Committed)return true;Credential c=*pending();c.paired=true;if(!putCredential(sel_[2],c))return false;uint8_t s[32];memcpy(s,sel_,32);s[3]=Committed;return saveSelector(s);}
 bool promote(){if(!pending()||phase()<Committed)return false;if(phase()==Final)return true;uint8_t s[32];memcpy(s,sel_,32);s[4]=s[1];memcpy(s+24,s+8,8);s[1]=s[2];memcpy(s+8,s+16,8);s[3]=Final;return saveSelector(s);}
 bool confirm(){if(confirmed())return true;if(phase()!=Final||!pending())return false;uint8_t s[32];memcpy(s,sel_,32);s[2]=0;s[3]=None;s[4]=0;memset(s+16,0,16);if(!saveSelector(s))return false;selected_=sel_[1];return true;}
 bool abort(){if(phase()==None||phase()==Final)return true;uint8_t s[32];memcpy(s,sel_,32);s[2]=0;s[3]=None;s[4]=0;memset(s+16,0,16);return saveSelector(s);}
 // A live window was revoked, not merely interrupted by reboot. In Final
 // restore the prior selected bank without erasing keys or resetting counters.
 bool cancelWindow(){
  if(phase()!=Final)return abort();
  uint8_t s[32];memcpy(s,sel_,32);s[1]=s[4];memcpy(s+8,s+24,8);
  s[2]=s[3]=s[4]=0;memset(s+16,0,16);
  if(!saveSelector(s))return false;
  selected_=normalCode();return true;
 }
 // Legacy callers persist their original pair SlotRecord first. Epoch callers must persist
 // this SAME selected bank (key/peer/high-water unchanged), never a legacy shadow record.
 bool pairCurrent(){const Credential*c=normal();int code=normalCode();if(!c||selected_!=code)return false;if(code==1){legacy_.paired=true;return true;}if(c->paired)return true;Credential next=*c;next.paired=true;return putCredential(code,next);}
 bool unpair(){const Credential*c=normal();if(!c)return true;if(normalCode()==1){legacy_.paired=false;return true;}Credential next=*c;next.paired=false;return putCredential(normalCode(),next);}
};
} // namespace pcen
