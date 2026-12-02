#pragma once
// Included only by main.cpp, after App/Panel globals. No device actions in host tools/tests.
#include <WiFi.h>
#include <esp_wifi.h>

#include <esp_ota_ops.h>
#include <esp_image_format.h>
#include <esp_app_format.h>
#include "pc_ota.h"
#include "ota_radio.h"
#include "pc_provision.h"
#include "pc_font.h"
#include "pc_maint.h"
#include "ota_boot_guard.h"
#include "pc_slot.h"
#if defined(PC_USE_BLE)
static const char kImageBinding[] __attribute__((used))="PC-R3-BOARD:ESP32-2432S028;PROFILE:R3-BLE-TEST;SCHEMA:1;VERSION:PCESP32-R3.0.0";
#elif defined(PANEL_ST7789)
static const char kImageBinding[] __attribute__((used))="PC-R3-BOARD:ESP32-2432S028;PROFILE:R3-ST7789;SCHEMA:1;VERSION:PCESP32-R3.0.0";
#else
static const char kImageBinding[] __attribute__((used))="PC-R3-BOARD:ESP32-2432S028;PROFILE:R3-ILI9341;SCHEMA:1;VERSION:PCESP32-R3.0.0";
#endif
namespace native3 {
static bool unhex(const char*s,uint8_t*out,size_t n){if(strlen(s)!=2*n)return false;for(size_t i=0;i<n;++i){unsigned v=0;for(int j=0;j<2;++j){char c=s[i*2+j];unsigned x=c>='0'&&c<='9'?c-'0':c>='a'&&c<='f'?c-'a'+10:16;if(x>15)return false;v=v*16+x;}out[i]=uint8_t(v);}return true;}
static void hex(const uint8_t*b,size_t n,char*out){const char*d="0123456789abcdef";for(size_t i=0;i<n;++i){out[i*2]=d[b[i]>>4];out[i*2+1]=d[b[i]&15];}out[n*2]=0;}
class OtaFlash:public r3::OtaIo {
 const esp_partition_t* part_=nullptr; esp_ota_handle_t h_=0;bool writing_=false;uint32_t size_=0;
 public:
 bool begin(uint32_t n)override{
  const esp_partition_t*run=esp_ota_get_running_partition();const esp_partition_t*boot=esp_ota_get_boot_partition();
  part_=esp_ota_get_next_update_partition(nullptr);
  if(!run||boot!=run||!part_||part_==run||run->size!=r3::SLOT_SIZE||part_->size!=r3::SLOT_SIZE||
     !((run->address==0x10000&&part_->address==0x1f0000)||(run->address==0x1f0000&&part_->address==0x10000))||n>part_->size)return false;
  auto*nvs=esp_partition_find_first(ESP_PARTITION_TYPE_DATA,ESP_PARTITION_SUBTYPE_DATA_NVS,nullptr);
  auto*od=esp_partition_find_first(ESP_PARTITION_TYPE_DATA,ESP_PARTITION_SUBTYPE_DATA_OTA,nullptr);
  if(!nvs||nvs->address!=0x9000||nvs->size!=0x5000||!od||od->address!=0xe000||od->size!=0x2000)return false;
  // 121r: OTA_WITH_SEQUENTIAL_WRITES -- erase per sector inside esp_ota_write() as the image streams in, instead of erasing the
  // whole image range here while the TLS socket waits unread (n <= slot size is still checked above; esp_ota_end validates).
  size_=n;writing_=esp_ota_begin(part_,OTA_WITH_SEQUENTIAL_WRITES,&h_)==ESP_OK;return writing_;
 }
 bool write(const uint8_t*p,size_t n)override{return writing_&&esp_ota_write(h_,p,n)==ESP_OK;}
 bool finish()override{
  if(!writing_)return false;writing_=false;if(esp_ota_end(h_)!=ESP_OK)return false;
  esp_app_desc_t d={};esp_image_header_t header={};
  if(esp_partition_read(part_,0,&header,sizeof(header))!=ESP_OK||header.magic!=ESP_IMAGE_HEADER_MAGIC||header.chip_id!=ESP_CHIP_ID_ESP32||
     esp_ota_get_partition_description(part_,&d)!=ESP_OK||strncmp(d.idf_ver,"v4.4.7",6))return false;
  // The authenticated board/profile metadata must also be present in the actual image bytes.
  uint8_t buf[512+sizeof(kImageBinding)];size_t keep=0;bool binding=false;
  for(uint32_t off=0;off<size_;){size_t n=size_-off;if(n>512)n=512;if(!read(off,buf+keep,n))return false;
    size_t total=keep+n;for(size_t i=0;i+sizeof(kImageBinding)<=total;++i)if(!memcmp(buf+i,kImageBinding,sizeof(kImageBinding)))binding=true;
    keep=total<sizeof(kImageBinding)-1?total:sizeof(kImageBinding)-1;memmove(buf,buf+total-keep,keep);off+=n;
  }return binding;
 }
 bool read(uint32_t off,uint8_t*p,size_t n)override{return part_&&off<=size_&&n<=size_-off&&esp_partition_read(part_,off,p,n)==ESP_OK;}
 bool select()override{
  // Last STOP admission, ordered by the App's atomic STOP sequence.
  // A STOP after admission does not revoke an SDK metadata write already admitted.
  if(PC_CORE_MINIMAL&&app.stopRequests()!=app.otaAdmissionStops())return false;
  return part_&&esp_ota_set_boot_partition(part_)==ESP_OK;
 }
 void abort()override{if(writing_){esp_ota_abort(h_);writing_=false;}}
};
static OtaFlash flash;
#if !PC_CORE_MINIMAL
static r3::Ota ota(flash);
#endif
// ---- 펌웨어 버전: read-only identification of the OTHER app slot for the manual selection (pc_slot.h classifies).
// Kept apart from OtaFlash so the installer stays byte-identical. No esp_ota_begin/write/end, erase or NVS here; the only
// write of the whole feature is esp_ota_set_boot_partition() in Connection::slotSelect(). Runs in the radio task: for SlotScan under
// App::StorageReservation (waitable, no STOP), for SlotSelect under the OTA output hold App::connRequest took.
static pcslot::ImgState slotState(const esp_partition_t* p){
 esp_ota_img_states_t st;const esp_err_t e=p?esp_ota_get_state_partition(p,&st):ESP_FAIL;
 if(e==ESP_ERR_NOT_FOUND)return pcslot::ImgState::NoEntry;if(e!=ESP_OK)return pcslot::ImgState::Unknown;
 switch(st){case ESP_OTA_IMG_NEW:return pcslot::ImgState::New;case ESP_OTA_IMG_PENDING_VERIFY:return pcslot::ImgState::Pending;
  case ESP_OTA_IMG_VALID:return pcslot::ImgState::Valid;case ESP_OTA_IMG_INVALID:return pcslot::ImgState::Invalid;
  case ESP_OTA_IMG_ABORTED:return pcslot::ImgState::Aborted;case ESP_OTA_IMG_UNDEFINED:return pcslot::ImgState::Undefined;default:return pcslot::ImgState::Unknown;}
}
// Same geometry predicate as OtaFlash::begin (mirrored, not shared).
static bool slotGeometry(const esp_partition_t*run,const esp_partition_t*other){
 if(!run||!other||other==run||run->size!=r3::SLOT_SIZE||other->size!=r3::SLOT_SIZE||
    !((run->address==0x10000&&other->address==0x1f0000)||(run->address==0x1f0000&&other->address==0x10000)))return false;
 auto*nvs=esp_partition_find_first(ESP_PARTITION_TYPE_DATA,ESP_PARTITION_SUBTYPE_DATA_NVS,nullptr);
 auto*od=esp_partition_find_first(ESP_PARTITION_TYPE_DATA,ESP_PARTITION_SUBTYPE_DATA_OTA,nullptr);
 return nvs&&nvs->address==0x9000&&nvs->size==0x5000&&od&&od->address==0xe000&&od->size==0x2000;
}
struct SlotRead{pcslot::SlotFacts f;pcslot::SlotClass cls=pcslot::SlotClass::Unusable;pcslot::ImgState run=pcslot::ImgState::Unknown;bool staged=false;const esp_partition_t*other=nullptr;};
static void slotRead(SlotRead*r){
 *r=SlotRead();
 const esp_partition_t*run=esp_ota_get_running_partition();const esp_partition_t*boot=esp_ota_get_boot_partition();
 const esp_partition_t*other=esp_ota_get_next_update_partition(nullptr);
 r->other=other;r->run=slotState(run);r->staged=boot!=run;r->f.geometry_ok=slotGeometry(run,other);
 if(r->f.geometry_ok){
  r->f.state=slotState(other);
  esp_image_metadata_t md={};const esp_partition_pos_t pos={other->address,other->size};
  r->f.image_ok=esp_image_verify(ESP_IMAGE_VERIFY_SILENT,&pos,&md)==ESP_OK&&md.image_len>0&&md.image_len<=other->size;   // otadata is never trusted alone
  esp_image_header_t header={};esp_app_desc_t d={};
  r->f.chip_ok=esp_partition_read(other,0,&header,sizeof(header))==ESP_OK&&header.magic==ESP_IMAGE_HEADER_MAGIC&&header.chip_id==ESP_CHIP_ID_ESP32;
  r->f.idf_ok=esp_ota_get_partition_description(other,&d)==ESP_OK&&pcslot::idfOk(d.idf_ver);
  if(r->f.image_ok){ // the installer's in-image identity: one product marker, one board/profile binding
   pcslot::MarkerScan s(kImageBinding);uint8_t b[512];bool ok=true;
   for(uint32_t off=0;ok&&off<md.image_len;){size_t n=md.image_len-off;if(n>sizeof(b))n=sizeof(b);ok=esp_partition_read(other,off,b,n)==ESP_OK;if(ok)s.feed(b,n);off+=uint32_t(n);
    if((off&0x3fffu)==0){nativeQualification.beat(pc::NativeQualification::Radio,millis());vTaskDelay(1);}}
   r->f.image_ok=ok;r->f.marker_count=s.markers();r->f.binding_count=s.bindings();strncpy(r->f.label,s.label(),sizeof(r->f.label)-1);
  }
 }
 r->cls=pcslot::classify(r->f);
}
static std::atomic<bool> bootPending(false);
static OtaRadio radio;
static std::atomic<bool> otaOwned(false);
static bool readCredential(const char*name,uint8_t*b,size_t n){Preferences p;if(!p.begin("r3auth",true))return false;bool ok=p.getBytesLength(name)==n&&p.getBytes(name,b,n)==n;p.end();return ok&&!pcr::is_all_zero(b,n);}
#if !PC_CORE_MINIMAL
static std::atomic<uint32_t> controlBeat(0);
static uint32_t healthAt=0;static bool verifyPending=false;
static void healthBegin(){const esp_partition_t*r=esp_ota_get_running_partition();esp_ota_img_states_t state;
 if(r&&esp_ota_get_state_partition(r,&state)==ESP_OK&&state==ESP_OTA_IMG_PENDING_VERIFY){verifyPending=true;bootPending=app.maintenanceEnter();healthAt=millis();}}
// The early RTC guardian bounds failed/stuck initialization independently of scheduling.
// Keep the existing observation and safe/fresh-control criteria; required startup and
// a completed UI iteration are additionally necessary before accepting the image.
static void healthTick(){if(!verifyPending)return;if(!bootPending){if(!app.maintenanceEnter())return;bootPending=true;healthAt=millis();}
 pc::Snapshot s;app.getSnapshot(&s);
 const uint32_t now=millis(),beat=controlBeat.load();
 if(pcboot::ready()&&nativeQualification.required(false)&&uint32_t(now-healthAt)>=pcboot::HEALTH_MIN_MS&&uint32_t(beat-healthAt)>0&&uint32_t(now-beat)<pcboot::CONTROL_FRESH_MS&&!s.servo_attached&&s.state!=pc::RunState::Run&&s.state!=pc::RunState::Jog&&s.state!=pc::RunState::Cal){
  esp_err_t result=esp_ota_mark_app_valid_cancel_rollback();Serial.printf("{\"ota_boot_health_confirm\":%d,\"sensors_calibration_acceptance\":false}\n",int(result));
  if(result==ESP_OK){pcboot::confirmed();verifyPending=false;bootPending=false;app.maintenanceExit();}
  else pcboot::rollback();
 }}
static std::atomic<int> otaRequest(0),otaView(0),panelRequest(0);
static WiFiServer server(80);static bool ap=false;static std::atomic<bool> station(false);static uint32_t maintenanceStarted=0;
// STOP-request sequence, not inputEpoch (the control task also consumes STOP).
static std::atomic<uint32_t> otaEpoch(0),otaRequestedAt(0);
static bool otaServicing=false,otaReboot=false;
static pcmaint::Session maintSession;
static bool pushPaused=false;
static void connectionEndMaintenance();
// Console admission owns maintenance before publishing to the radio task. The
// App's output gate invalidates old input immediately, without waiting for RF.
static bool requestOta(int route,uint32_t epoch){
 if(route==2){otaRequest.store(2);return true;}
 pc::RemoteStatus remote;app.getRemote(&remote);if(remote.window_open)return false;
 uint32_t stops=app.stopRequests();
 if(bootPending.load()||otaOwned.load()||!app.maintenanceEnterAt(epoch))return false;
 otaEpoch.store(stops+1);otaRequestedAt.store(millis());otaOwned.store(true);
 maintSession.open(pcmaint::Owner::PushOta,app.stopRequests());
 otaRequest.store(route);return true;
}
static bool otaCancelled(){return otaRequest.load()==2||app.stopRequests()!=otaEpoch.load();}
static bool closeOta(bool release=true){
 otaServicing=true;
 server.end();ap=false;station=false;ota.disable();
 if(pushPaused&&!radio.stop()){otaView.store(int(r3::OtaState::Error));return false;}
 // A teardown failure retains maintenance; the close latch prevents retries or restarting RF.
 bool panel=maintSession.owner()==pcmaint::Owner::PanelDiag;maintSession.finish();
 if(release&&(otaOwned.exchange(false)||panel))app.maintenanceExit();
 if(pushPaused){pushPaused=false;connectionEndMaintenance();}
 otaServicing=false;
 otaView.store(int(r3::OtaState::Off));return true;
}
#endif
} // namespace native3 (the adapter includes SDK headers at global scope)
#include "r322_native.h"
namespace native3 {
#if PC_CORE_MINIMAL
static void task(void*){pcota::bindRadioWorkTask();for(;;){nativeQualification.beat(pc::NativeQualification::Radio,millis());connectionTick();vTaskDelay(connectionFast()?1:pdMS_TO_TICKS(10));}}
#else
static void connectionEndMaintenance(){if(connection)connection->endMaintenance();}
static void maintenanceTouch(const pc::TouchEvent& e){if(e.epoch_valid&&e.epoch!=app.inputEpoch())return;if(app.maintenanceActive()&&pcmaint::stopTouch(e))app.stop(pc::StopReason::User);}
// HTTP parser is deliberately bounded (1024 header bytes, 255/line, exact Content-Length, no chunks).
static bool readExact(WiFiClient&c,uint8_t*b,size_t n,uint32_t deadline){size_t at=0;while(at<n){if(otaCancelled()||(int32_t)(millis()-deadline)>=0||!c.connected())return false;int avail=c.available();if(avail>0){size_t k=n-at;if(k>size_t(avail))k=avail;int got=c.read(b+at,k);if(got<=0)return false;at+=size_t(got);}else vTaskDelay(pdMS_TO_TICKS(1));}return true;}
static void response(WiFiClient&c,int code,const char*body){c.printf("HTTP/1.1 %d Result\r\nConnection: close\r\nContent-Type: text/plain\r\nContent-Length: %u\r\n\r\n%s",code,unsigned(strlen(body)),body);}
static void http(){WiFiClient c=server.available();if(!c)return;c.setTimeout(2000);char line[256],path[24]={};size_t total=0;uint32_t len=0,seq=0;uint8_t tag[32]={};bool hlen=false,hseq=false,htag=false,request=false,valid=true;uint32_t deadline=millis()+3000;
 for(;;){size_t n=0;bool end=false;while(n<sizeof(line)-1){uint8_t ch;if(!readExact(c,&ch,1,deadline)){valid=false;break;}if(++total>1024){valid=false;break;}if(ch=='\n'){end=true;break;}line[n++]=char(ch);}if(!valid||!end){valid=false;break;}if(n&&line[n-1]=='\r')--n;line[n]=0;
 if(!request){request=true;char method[8],proto[12],extra;if(sscanf(line,"%7s %23s %11s %c",method,path,proto,&extra)!=3||strcmp(proto,"HTTP/1.1")||(strcmp(method,"POST")&&strcmp(method,"GET"))){valid=false;break;}if(!strcmp(method,"GET")&&strcmp(path,"/challenge")){valid=false;break;}continue;}
 if(!n)break;
 auto decimal=[](const char*s,uint32_t&v){if(!*s||strlen(s)>10)return false;uint64_t k=0;for(;*s;++s){if(*s<'0'||*s>'9')return false;k=k*10+(*s-'0');if(k>0xffffffffu)return false;}v=uint32_t(k);return true;};
 if(!strncasecmp(line,"Content-Length: ",16)){if(hlen||!decimal(line+16,len)){valid=false;break;}hlen=true;}
 else if(!strncasecmp(line,"X-PC-Seq: ",10)){if(hseq||!decimal(line+10,seq)){valid=false;break;}hseq=true;}
 else if(!strncasecmp(line,"X-PC-Tag: ",10)){if(htag||!unhex(line+10,tag,32)){valid=false;break;}htag=true;}
 else if(!strncasecmp(line,"Transfer-Encoding:",18)||!strncasecmp(line,"Expect:",7)){valid=false;break;}
 }
 if(!valid){response(c,400,"invalid headers");c.stop();otaRequest.store(2);return;}
 if(!strcmp(path,"/challenge")){uint8_t n[32],out[32];esp_fill_random(n,32);if(len||otaCancelled()||!ota.challenge(n,out)){response(c,409,"busy");otaRequest.store(2);}else{char h[65];hex(out,32,h);response(c,200,h);}c.stop();return;}
 uint8_t zero[r3::META_SIZE]={};bool ok=false;
 if(!hlen||!hseq||!htag||otaCancelled()){response(c,403,"auth required");c.stop();otaRequest.store(2);return;}
 if(!strcmp(path,"/stage")&&len==r3::META_SIZE){uint8_t meta[r3::META_SIZE];ok=readExact(c,meta,sizeof(meta),deadline)&&ota.stage(seq,meta,tag);}
 else if(!strcmp(path,"/data")&&len==r3::u32(zero)){ok=false;} // zero-length cannot be image
 else if(!strcmp(path,"/data")&&len==ota.expected()&&len<=r3::SLOT_SIZE&&ota.state()==r3::OtaState::Upload&&ota.auth(4,seq,zero,tag)){
  uint8_t b[1024];uint32_t left=len;ok=true;uint32_t whole=millis()+120000;
  while(left&&ok){size_t n=left>sizeof(b)?sizeof(b):left;ok=readExact(c,b,n,whole)&&ota.chunk(b,n);left-=uint32_t(n);otaView.store(int(ota.state()));}
  if(ok){otaView.store(int(r3::OtaState::Verify));ok=ota.verify();}else ota.fail();
 }
 else if(!strcmp(path,"/install")&&len==0)ok=ota.action(2,seq,tag);
 else if(!strcmp(path,"/cancel")&&len==0)ok=ota.action(3,seq,tag);
 otaView.store(int(ota.state()));if(ok){uint8_t receipt[70];uint8_t op=!strcmp(path,"/stage")?1:!strcmp(path,"/data")?4:!strcmp(path,"/install")?2:3;ota.receipt(seq,op,receipt);char body[141];hex(receipt,70,body);response(c,200,body);}else response(c,403,"refused");c.stop();
 if(!ok||!strcmp(path,"/cancel"))otaRequest.store(2);
}
// Only the radio task consumes a maintenance close. Every source funnels into the same one-shot latch.
static bool maintenanceClose(pcmaint::Why why,bool release=true){
 maintSession.request(why);pcmaint::Why taken;
 if(!maintSession.takeClose(&taken))return false;
 panelRequest.store(0);return closeOta(release);
}
static void maintenanceTick(){int req=otaRequest.exchange(0);
 if(otaReboot)return; // restart is issued exactly once, never retried
 maintSession.observe(app.stopRequests(),digitalRead(board::stop)==LOW);
 if(req==2)maintSession.request(pcmaint::Why::ConsoleOff);
 if(maintSession.closing()){maintenanceClose(pcmaint::Why::Done);return;}
 if((req==1||req==3)&&otaOwned.load()&&!ap){
  otaServicing=true;
  if((!connection||!connection->pauseMaintenance())){maintenanceClose(pcmaint::Why::Done);return;}pushPaused=true;
  if(otaCancelled()||uint32_t(millis()-otaRequestedAt.load())>3000){maintenanceClose(pcmaint::Why::Expired);return;}
  uint8_t auth[32]={};char psk[64]={},ssid[33]={};Preferences p;
  bool opened=p.begin("r3auth",true);const char* passkey=req==3?"wifipass":"appsk";
  size_t n=opened?p.getBytesLength(passkey):0;
  bool got=n>=size_t(req==3?8:16)&&n<=63&&p.getBytes(passkey,psk,n)==n;
  if(req==3){size_t sn=opened?p.getBytesLength("ssid"):0;got=got&&sn>0&&sn<=32&&p.getBytes("ssid",ssid,sn)==sn&&strlen(ssid)==sn;}
  if(opened)p.end();got=got&&strlen(psk)==n;
  bool ok=got&&readCredential("otakey",auth,32)&&!otaCancelled()&&ota.enable(auth,true);
  if(ok)ok=radio.begin(req==3,ssid,psk);
  pcr::secure_zero(auth,sizeof(auth));pcr::secure_zero(psk,sizeof(psk));pcr::secure_zero(ssid,sizeof(ssid));
  if(ok&&req==3){uint32_t until=millis()+12000;
   while(!radio.ready()&&!radio.failed()&&!otaCancelled()&&int32_t(millis()-until)<0)vTaskDelay(pdMS_TO_TICKS(20));
   ok=radio.ready();}
  if(ok&&!otaCancelled()){radio.captureAddress();station=req==3;server.begin();ap=bool(server);if(ap)maintenanceStarted=millis();}
  if(!ap){maintenanceClose(pcmaint::Why::Done);return;}
 }
 const bool expire=ap&&uint32_t(millis()-maintenanceStarted)>=600000;
 if(otaOwned.load()&&otaServicing&&(otaCancelled()||radio.failed()||expire)){
  maintenanceClose(pcmaint::Why::Expired);return;
 }
 if(ap)http();
 if(otaOwned.load()&&ota.state()==r3::OtaState::Reboot){
  otaReboot=true; // retain output reservation even if restart returns unexpectedly
  if(maintenanceClose(pcmaint::Why::Done,false)){vTaskDelay(pdMS_TO_TICKS(200));ESP.restart();}return;
 }
 if(otaOwned.load()&&(otaCancelled()||ota.state()==r3::OtaState::Error))maintenanceClose(pcmaint::Why::Done);
 otaView.store(int(ota.state()));
}
static void task(void*){pcota::bindRadioWorkTask();for(;;){nativeQualification.beat(pc::NativeQualification::Radio,millis());healthTick();maintenanceTick();connectionTick();vTaskDelay(connectionFast()?1:pdMS_TO_TICKS(10));}}
static bool command(int argc,char**argv,char*out,size_t cap,uint32_t epoch=app.inputEpoch()){bool ok=false;
 if(argc==3&&!strcmp(argv[1],"ready")&&r3::uartToken(argv[2])){
  pc::App::StorageReservation hold(app,app.inputEpoch());bool stop=digitalRead(board::stop)==LOW;
  char h[65];hex(esp_ota_get_app_description()->app_elf_sha256,32,h);
  r3::uartReady(out,cap,argv[2],"main",h,bool(hold)&&stop&&!app.maintenanceActive(),stop);return true;
 }
 if(argc==3&&!strcmp(argv[1],"counter-init")&&r3::uartToken(argv[2])){
  ok=digitalRead(board::stop)==LOW&&connectionCounterInit();r3::uartReceipt(out,cap,argv[2],"counter-init","",ok);return true;
 }
 if(argc==3&&!strcmp(argv[1],"ota")){if(!strcmp(argv[2],"on")){ok=requestOta(1,epoch);}else if(!strcmp(argv[2],"sta")){ok=requestOta(3,epoch);}else if(!strcmp(argv[2],"off")){ok=requestOta(2,epoch);}}
 if(argc==3&&!strcmp(argv[1],"panel")&&!strcmp(argv[2],"test")){pc::Snapshot s;app.getSnapshot(&s);if(!s.servo_attached&&s.state!=pc::RunState::Run&&s.state!=pc::RunState::Jog&&s.state!=pc::RunState::Cal&&!app.maintenanceActive()){if(app.maintenanceEnter()){maintSession.open(pcmaint::Owner::PanelDiag,app.stopRequests());panelRequest.store(1);ok=true;}}}
 // Owner-only provisioning needs the physical main STOP button held. Never echo secret or its digest.
 if(argc==5&&!strcmp(argv[1],"provision")&&r3::uartToken(argv[4])){
  pc::App::StorageReservation hold(app,app.inputEpoch());
  const char*field="";
  if(hold&&digitalRead(board::stop)==LOW&&!app.maintenanceActive()){
  pc::Snapshot s;app.getSnapshot(&s);if(!s.servo_attached&&s.state!=pc::RunState::Run&&s.state!=pc::RunState::Jog&&s.state!=pc::RunState::Cal){
   uint8_t b[64]={};bool pass=!strcmp(argv[2],"appsk")||!strcmp(argv[2],"wifipass"),ssid=!strcmp(argv[2],"ssid"),peer=!strcmp(argv[2],"peer");size_t n=(pass||ssid)?strlen(argv[3])/2:peer?6:32;
   bool name=pass||ssid||peer||!strcmp(argv[2],"otakey")||!strcmp(argv[2],"nowkey");
   bool sizeok=ssid?(n>=1&&n<=32):pass?(n>=size_t(!strcmp(argv[2],"wifipass")?8:16)&&n<=63):n<=32;
   bool decoded=name&&sizeok&&unhex(argv[3],b,n)&&!pcr::is_all_zero(b,n);if(pass||ssid)for(size_t i=0;decoded&&i<n;++i)if(b[i]<32||b[i]>126)decoded=false;
   if(peer&&decoded&&(b[0]&1))decoded=false;
   if(name)field=argv[2];
   if(decoded){Preferences p;if(p.begin("r3auth",false)){ok=p.putBytes(argv[2],b,n)==n;p.end();}app.stop(pc::StopReason::Console);}
   pcr::secure_zero(b,sizeof(b));
  }
  }
  r3::uartReceipt(out,cap,argv[4],"provision",field,ok);return true;
 }
 if(argc==2&&!strcmp(argv[1],"identity")){const esp_app_desc_t*d=esp_ota_get_app_description();char h[65];hex(d->app_elf_sha256,32,h);char ip[16];radio.ip(ip,sizeof(ip));
 #if defined(PC_USE_BLE)
 const char*transport="BLE-TEST";
 #else
 const char*transport="OTA-ONLY";
 #endif
 snprintf(out,cap,"{\"version\":\"%s\",\"transport\":\"%s\",\"ota\":true,\"elf_sha256\":\"%s\",\"ota_state\":%d,\"ip\":\"%s\",\"heap\":%u,\"min_heap\":%u}",kVersion,transport,h,otaView.load(),ip,ESP.getFreeHeap(),ESP.getMinFreeHeap());return true;}
 snprintf(out,cap,"{\"ok\":%s,\"ota_state\":%d,\"maintenance\":%s,\"reboot_required_after_provision\":true}\n",ok?"true":"false",otaView.load(),app.maintenanceActive()?"true":"false");return true;
}
// Scanline composition avoids 21 KiB permanent DRAM or maintenance heap allocations.
static void text(int y,const char*s,uint16_t fg=0xffff){uint16_t row[320];for(int line=0;line<22;++line){memset(row,0,sizeof(row));pc::fontDraw(row,320,1,8,17-line,pc::FONT_16,s,-1,fg);lcd.pushImage(0,y+line,320,1,row);}}
static void drawStop(){auto r=pcmaint::stopRect();uint16_t row[320];for(int line=0;line<r.h;++line){for(int x=0;x<r.w;++x)row[x]=0xf800;pc::fontDraw(row,r.w,1,(r.w-40)/2,(r.h+16)/2-line,pc::FONT_16,"정지",-1,0xffff);lcd.pushImage(r.x,r.y+line,r.w,1,row);}}
static void drawMaintenance(bool force=false){static int previous=-1;int state=otaView.load();if(state==previous&&!force)return;previous=state;lcd.fillScreen(0);text(8,"업데이트 / 유지보수");
 const char*states[]={"정지","대기","업로드 중","검증 중","설치 대기","오류 - 정지 유지","재시작 중"};text(48,states[state>=0&&state<7?state:0]);text(84,"구동 불가 / 자동 실행 안 함");text(118,"취소: r3 ota off");
 drawStop();
}
static void panelTest(){if(!panelRequest.exchange(0))return;
 Serial.printf("{\"panel_diag\":\"stopped-only\",\"driver\":\"%s\",\"id04\":%u,\"idD3\":%u,\"rgb_order\":%s,\"invert\":%s,\"gpio21_backlight\":false}\n",board::panel,lcd.getPanel()->readCommand(0x04,0,4),lcd.getPanel()->readCommand(0xd3,0,4),lcd.getPanel()->config().rgb_order?"true":"false",lcd.getPanel()->config().invert?"true":"false");
 lcd.fillScreen(0);text(8,"화면 진단 / 정지 유지");const uint16_t colors[]={0x0000,0xffff,0xf800,0x07e0,0x001f};for(int i=0;i<5;++i){lcd.fillRect(i*64,50,64,80,colors[i]);uint16_t actual=lcd.readPixel(i*64+20,80);Serial.printf("{\"rgb565_expected\":%u,\"readback\":%u}\n",colors[i],actual);}text(144,"검정 흰색 빨강 초록 파랑");text(175,"사진과 실제 색 확인 필요");
 drawStop();
 // No blind inversion changes. Leave diagnostic visible; r3 ota off restores ordinary UI.
}
#endif
}
