#pragma once
// PCE1: explicit-window Just Works enrollment, NOT SAS/numeric comparison or active-MITM assurance.
// Public X25519 commit/reveal only; no pair key is transmitted. Standard HKDF/HMAC primitives are reused.
#include "pc_enroll_store.h"
#include "pcr_pair.h"
#include "pcr_x25519.h"
namespace pcen {
static const size_t SIZE=160;
static const uint8_t BROADCAST[6]={255,255,255,255,255,255};
enum Kind:uint8_t {Hello=1,Accept=2,Reveal=3,PreparedM=4,PreparedR=5,CommitM=6,CommitR=7,DoneM=8,DoneR=9,Finish=10};
inline uint8_t role(Kind k){return k==Hello||k==Reveal||k==PreparedR||k==CommitR||k==DoneR?1:2;}
struct Packet {
 uint8_t b[SIZE]={};
 void init(Kind k,const uint8_t src[6],const uint8_t dst[6]){memset(b,0,SIZE);memcpy(b,"PCE1",4);b[4]=k;b[5]=1;b[6]=r3::CHANNEL;b[7]=role(k);memcpy(b+8,src,6);memcpy(b+14,dst,6);}
 bool header(const uint8_t src[6],const uint8_t self[6])const{return !memcmp(b,"PCE1",4)&&b[4]>=Hello&&b[4]<=Finish&&b[5]==1&&b[6]==r3::CHANNEL&&b[7]==role(Kind(b[4]))&&!memcmp(b+8,src,6)&&!(src[0]&1)&&!pcr::is_all_zero(src,6)&&(!memcmp(b+14,self,6)||(b[4]==Hello&&!memcmp(b+14,BROADCAST,6)))&&pcr::is_all_zero(b+108,20);}
 void sign(const Credential& c){c.id(b+100);pcr::hmac_sha256(c.key,32,b,128,b+128);}
 bool auth(const Credential& c)const{uint8_t h[32];pcr::hmac_sha256(c.key,32,b,128,h);bool ok=c.sameId(b+100)&&pcr::ct_equal(h,b+128,32);pcr::secure_zero(h,32);return ok;}
};
inline void confirmation(Packet& p,Kind k,const Credential& c,const uint8_t self[6]){p.init(k,self,c.peer);p.sign(c);}
// Optional live-owner admission is called only after authenticating the final
// transcript and immediately before the selector's confirmed-generation write.
struct FinalAdmission { void* ctx; bool (*permit)(void*); };
// Persistent, purpose-bound recovery only. Never accepts Hello/Accept/Reveal or creates a credential.
// Caller must hold the real stopped/motor-safe storage reservation before any call.
inline bool recover(Store& s,bool main,const uint8_t self[6],const uint8_t src[6],const Packet& p,Packet& out,bool& completed,const FinalAdmission* live=nullptr){
 completed=false;if(!p.header(src,self))return false;const Credential*c=s.pending();
 if(!c||!c->sameId(p.b+100)){c=s.active();if(!c||!s.confirmed()||p.b[4]!=(main?DoneR:Finish))return false;}
 if(memcmp(c->peer,src,6)||!p.auth(*c))return false;Credential copy=*c;Kind k=Kind(p.b[4]);
 if(main){
  if(k==PreparedR&&s.phase()>=Store::Committed){confirmation(out,CommitM,copy,self);return true;}
  if(k==CommitR&&s.phase()>=Store::Committed){if(!s.promote())return false;confirmation(out,DoneM,copy,self);return true;}
  if(k==DoneR){if(s.phase()==Store::Final){if(live&&(!live->permit||!live->permit(live->ctx)))return false;if(!s.confirm())return false;completed=true;}else if(!s.confirmed())return false;confirmation(out,Finish,copy,self);return true;}
 }else{
  if(k==CommitM&&s.phase()>=Store::Prepared){if(!s.commit())return false;confirmation(out,CommitR,copy,self);return true;}
  if(k==DoneM&&s.phase()>=Store::Committed){if(!s.promote())return false;confirmation(out,DoneR,copy,self);return true;}
  if(k==Finish){if(s.phase()==Store::Final){if(!s.confirm())return false;}else if(!s.confirmed())return false;completed=true;return true;}
 }
 return false;
}
class Session {
 bool main_=false,open_=false,bound_=false,derived_=false,done_=false;uint8_t self_[6]={},peer_[6]={},sid_[16]={};
 uint8_t sk_[32]={},pub_[32]={},rpub_[32]={},mpub_[32]={},nr_[16]={},nm_[16]={},commit_[16]={};Credential key_;
 uint32_t started_=0,sendAt_=0;bool output_=false;Packet out_;
 void emit(Kind k,uint32_t now){out_.init(k,self_,k==Hello?BROADCAST:peer_);if(k<=Reveal){memcpy(out_.b+20,sid_,16);if(k==Hello)memcpy(out_.b+84,commit_,16);else if(k==Accept){memcpy(out_.b+36,pub_,32);memcpy(out_.b+68,nm_,16);}else{memcpy(out_.b+36,pub_,32);memcpy(out_.b+68,nr_,16);memcpy(out_.b+84,commit_,16);}}else out_.sign(key_);output_=true;sendAt_=now;}
 bool derive(){uint8_t shared[32],th[32];pcr::x25519(shared,sk_,main_?rpub_:mpub_);pcr::Sha256 hash;const char*label="PCE1-TRANSCRIPT-REMOTE-MAIN-v1";hash.update((const uint8_t*)label,strlen(label));hash.update(sid_,16);hash.update(main_?peer_:self_,6);hash.update(main_?self_:peer_,6);hash.update(rpub_,32);hash.update(mpub_,32);hash.update(nr_,16);hash.update(nm_,16);hash.final(th);pcr::SessionKeys keys;bool ok=pcr::pair_derive(shared,th,&keys);if(ok){key_.valid=true;memcpy(key_.key,keys.k_auth,32);memcpy(key_.peer,peer_,6);derived_=true;}pcr::secure_zero(shared,32);pcr::secure_zero(th,32);pcr::secure_zero(&keys,sizeof keys);pcr::secure_zero(sk_,32);return ok;}
 public:
 ~Session(){clear();}
 void clear(){open_=bound_=derived_=done_=output_=false;key_=Credential();pcr::secure_zero(sk_,32);pcr::secure_zero(nr_,16);pcr::secure_zero(nm_,16);pcr::secure_zero(&out_,sizeof out_);}
 void mainOpen(const uint8_t self[6],const uint8_t seed[48],uint32_t now){clear();main_=true;open_=true;memcpy(self_,self,6);memcpy(sk_,seed,32);memcpy(nm_,seed+32,16);pcr::x25519_base(pub_,sk_);memcpy(mpub_,pub_,32);started_=now;}
 void remoteOpen(const uint8_t self[6],const uint8_t seed[64],uint32_t now){clear();main_=false;open_=true;memcpy(self_,self,6);memcpy(sid_,seed,16);memcpy(nr_,seed+16,16);memcpy(sk_,seed+32,32);pcr::x25519_base(pub_,sk_);memcpy(rpub_,pub_,32);pcr::pair_commit(pub_,nr_,commit_);started_=now;emit(Hello,now);}
 bool expired(uint32_t now)const{return open_&&(bound_||!main_)&&uint32_t(now-started_)>=20000;}
 bool done()const{return done_;}
 bool receive(Store&store,const uint8_t src[6],const Packet&p,uint32_t now,const FinalAdmission* live=nullptr){
  if(!open_||expired(now)||!p.header(src,self_)||p.b[7]==(main_?2:1))return false;Kind k=Kind(p.b[4]);
  if(main_&&k==Hello){if(pcr::is_all_zero(p.b+20,16)||pcr::is_all_zero(p.b+84,16))return false;if(bound_){if(memcmp(src,peer_,6)||memcmp(p.b+20,sid_,16)||memcmp(p.b+84,commit_,16))return false;return true;}bound_=true;started_=now;memcpy(peer_,src,6);memcpy(sid_,p.b+20,16);memcpy(commit_,p.b+84,16);emit(Accept,now);return true;}
  if(!main_&&k==Accept){if(memcmp(p.b+20,sid_,16)||pcr::is_all_zero(p.b+36,32)||pcr::is_all_zero(p.b+68,16))return false;if(bound_){return !memcmp(peer_,src,6)&&!memcmp(p.b+36,mpub_,32)&&!memcmp(p.b+68,nm_,16);}bound_=true;memcpy(peer_,src,6);memcpy(mpub_,p.b+36,32);memcpy(nm_,p.b+68,16);if(!derive())return false;emit(Reveal,now);return true;}
  if(!bound_||memcmp(peer_,src,6))return false;
  if(main_&&k==Reveal){if(memcmp(p.b+20,sid_,16))return false;uint8_t h[16];pcr::pair_commit(p.b+36,p.b+68,h);if(!pcr::ct_equal(h,commit_,16)||!pcr::ct_equal(h,p.b+84,16))return false;if(!derived_){memcpy(rpub_,p.b+36,32);memcpy(nr_,p.b+68,16);if(!derive())return false;}if(memcmp(rpub_,p.b+36,32)||memcmp(nr_,p.b+68,16)||!store.stage(key_.key,peer_))return false;emit(PreparedM,now);return true;}
  if(!derived_||!p.auth(key_))return false;
  if(!main_&&k==PreparedM){if(!store.stage(key_.key,peer_))return false;emit(PreparedR,now);return true;}
  if(main_&&k==PreparedR){if(!store.commit())return false;emit(CommitM,now);return true;}
  Packet reply;bool complete=false;if(recover(store,main_,self_,src,p,reply,complete,live)){if(complete)done_=true;if(!(complete&&!main_)){out_=reply;output_=true;sendAt_=now;}return true;}
  return false;
 }
 bool poll(uint32_t now,Packet&out){if(!output_||expired(now)||int32_t(now-sendAt_)<0)return false;out=out_;sendAt_=now+100;return true;}
};
} // namespace pcen
