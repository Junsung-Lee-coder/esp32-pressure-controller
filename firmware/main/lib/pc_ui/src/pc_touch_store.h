#pragma once
#include "pc_store.h"
#include <string.h>
#include <math.h>
namespace pc {
struct TouchRecord {uint32_t generation=0;float m[6]={};uint16_t threshold=240;};
inline bool validTouchMap(const float* m){
 if(!m)return false;
 for(int j=0;j<6;++j)if(!isfinite(m[j])||fabsf(m[j])>((j==2||j==5)?10000.0f:2.0f))return false;
 float det=m[0]*m[4]-m[1]*m[3];
 return isfinite(det)&&fabsf(det)>=0.00001f&&fabsf(det)<=4;
}
inline void touchPut32(uint8_t* b,uint32_t v){for(int j=0;j<4;++j)b[j]=(uint8_t)(v>>(8*j));}
inline uint32_t touchGet32(const uint8_t* b){return (uint32_t)b[0]|((uint32_t)b[1]<<8)|((uint32_t)b[2]<<16)|((uint32_t)b[3]<<24);}
static const size_t kTouchBytes=42;
inline bool encodeTouch(const TouchRecord& r,uint8_t* b){
 if(!b||!validTouchMap(r.m)||r.threshold<240||r.threshold>1800)return false;
 memcpy(b,"PCTC",4);b[4]=1;b[5]=0;b[6]=30;b[7]=0;touchPut32(b+8,r.generation);
 for(int j=0;j<6;++j){uint32_t u;memcpy(&u,r.m+j,4);touchPut32(b+12+j*4,u);}
 b[36]=(uint8_t)r.threshold;b[37]=(uint8_t)(r.threshold>>8);touchPut32(b+38,crc32(b,38));return true;
}
inline bool decodeTouch(const uint8_t* b,size_t n,TouchRecord* out){
 if(!b||n!=kTouchBytes||memcmp(b,"PCTC",4)||b[4]!=1||b[5]!=0||b[6]!=30||b[7]!=0||crc32(b,38)!=touchGet32(b+38))return false;
 TouchRecord r;r.generation=touchGet32(b+8);
 for(int j=0;j<6;++j){uint32_t u=touchGet32(b+12+j*4);memcpy(r.m+j,&u,4);}
 r.threshold=(uint16_t)(b[36]|(b[37]<<8));if(!validTouchMap(r.m)||r.threshold<240||r.threshold>1800)return false;
 if(out)*out=r;
 return true;
}
class TouchStore {
 KvStore& kv_;
 static const char* key(int index){return index?"tc_b":"tc_a";}
 bool read(int index,TouchRecord* r){uint8_t bytes[kTouchBytes];size_t n=0;return kv_.read(key(index),bytes,sizeof(bytes),&n)&&decodeTouch(bytes,n,r);}
 int prior(TouchRecord* r){uint8_t bytes[kTouchBytes];size_t n=(size_t)-1;if(!kv_.read("tc_prev",bytes,sizeof(bytes),&n))return n==0?0:-1;return decodeTouch(bytes,n,r)?1:-1;}
 bool recover(const TouchRecord* known=nullptr){
  TouchRecord old;if(known)old=*known;else{int state=prior(&old);if(state<=0)return state==0;}
  uint8_t bytes[kTouchBytes],back[kTouchBytes];if(!encodeTouch(old,bytes))return false;
  // erase may remove its index before returning an error. Restore durable
  // prior ownership before cleanup; cleanup still runs if this write errs.
  if(known)kv_.write("tc_prev",bytes,sizeof(bytes));
  int keep=-1;for(int index=0;index<2;++index){size_t n=0;if(kv_.read(key(index),back,sizeof(back),&n)&&n==sizeof(back)&&!memcmp(bytes,back,n))keep=index;}
  if(keep<0){keep=0;size_t n=0;if(!kv_.write(key(keep),bytes,sizeof(bytes))||!kv_.read(key(keep),back,sizeof(back),&n)||n!=sizeof(back)||memcmp(bytes,back,n))return false;}
  if(!kv_.erase(key(1-keep))){kv_.write("tc_prev",bytes,sizeof(bytes));return false;}
  return kv_.erase("tc_prev");
 }
 public:
 explicit TouchStore(KvStore& kv):kv_(kv){}
 bool load(TouchRecord* out){
  TouchRecord old;int state=prior(&old);if(state>0){if(out)*out=old;return true;}if(state<0)return false;
  TouchRecord a,b;bool x=read(0,&a),y=read(1,&b);if(!x&&!y)return false;if(out)*out=y&&(!x||(int32_t)(b.generation-a.generation)>0)?b:a;return true;
 }
 bool save(TouchRecord* r,bool (*permit)(void*)=nullptr,void* context=nullptr,const TouchRecord* previous=nullptr){
  if(!r||(permit&&!permit(context)))return false;
  if(!recover()){if(!previous||!recover(previous))return false;}
  TouchRecord a,b;bool x=read(0,&a),y=read(1,&b);int active=y&&(!x||(int32_t)(b.generation-a.generation)>0)?1:(x?0:-1),target=active==0?1:0;
  TouchRecord c=*r;c.generation=(active<0?0:(active?b.generation:a.generation))+1;
  uint8_t bytes[kTouchBytes],back[kTouchBytes];if(!encodeTouch(c,bytes))return false;
  TouchRecord old;bool rollback=previous||active>=0;if(previous)old=*previous;else if(active>=0)old=active?b:a;
  if(rollback){uint8_t previousBytes[kTouchBytes];size_t n=0;if(!encodeTouch(old,previousBytes))return false;
   if(!kv_.write("tc_prev",previousBytes,sizeof(previousBytes))||!kv_.read("tc_prev",back,sizeof(back),&n)||n!=sizeof(back)||memcmp(previousBytes,back,n)){recover(&old);return false;}
  }
  if(permit&&!permit(context)){if(rollback)recover(&old);return false;}
  size_t n=0;bool ok=kv_.write(key(target),bytes,sizeof(bytes))&&kv_.read(key(target),back,sizeof(back),&n)&&n==sizeof(back)&&!memcmp(bytes,back,n)&&decodeTouch(back,n,nullptr);
  if(permit&&!permit(context))ok=false;
  if(!ok){if(rollback)recover(&old);else kv_.erase(key(target));return false;}
  if(rollback&&!kv_.erase("tc_prev")){recover(&old);return false;}
  r->generation=c.generation;return true;
 }
};
}
