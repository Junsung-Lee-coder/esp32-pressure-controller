// Real Arduino 2.0.17 / IDF 4.4 ESP-NOW XIAO firmware. No BLE, Wi-Fi association or auto-pair.
#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <esp_timer.h>
#if CONFIG_IDF_TARGET_ESP32C3
#include <driver/gpio.h>     // ESP32-C3: no RTC IO subsystem (SOC_RTCIO_PIN_COUNT 0), no ext0/ext1 wake
#else
#include <driver/rtc_io.h>
#endif
#include "pc_now.h"
#include "pc_enroll.h"
#include <atomic>
#include "pc_provision.h"
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_app_format.h>
#include "pc_rfw_xfer.h"
#include "../../../src/remote_version.h"
#if CONFIG_IDF_TARGET_ESP32C3
#include "../../../src/remote_c3_version.h"
#define PCR_LABEL PC_REMOTE_C3_VERSION
#define PCR_CODE PC_REMOTE_C3_VERSION_CODE
#else
#define PCR_LABEL PC_REMOTE_VERSION
#define PCR_CODE PC_REMOTE_VERSION_CODE
#endif
#if CONFIG_IDF_TARGET_ESP32C3
#include "../../../src/ota_boot_guard_c3.h"
#else
#include "../../../src/ota_boot_guard.h"
#endif
#if CONFIG_IDF_TARGET_ESP32C3
#if !CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE
#error "the rollback-protected remote OTA receiver needs CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE"
#endif
// Seeed XIAO ESP32-C3 (PlatformIO seeed_xiao_esp32c3, variant XIAO_ESP32C3): D3 = GPIO5. GPIO5 is not a strapping pin
// (C3 straps: GPIO2/GPIO8/GPIO9; BOOT button = GPIO9) and is inside the C3 deep-sleep wake set GPIO0..5. D10 (GPIO10)
// cannot wake the C3 from deep sleep, so there is no C3 D10 build. The board has no user LED (charge LED only).
#if defined(REMOTE_BUTTON_D10)
#error "XIAO ESP32-C3 D10 = GPIO10 cannot wake from deep sleep: only the D3 profile exists on C3"
#endif
#if !defined(ARDUINO_XIAO_ESP32C3)
#error "the C3 remote is built only for the Seeed XIAO ESP32-C3 board definition"
#endif
#ifdef LED_BUILTIN
#error "pinned XIAO C3 variant defines no LED_BUILTIN; never drive an unidentified pin"
#endif
static const gpio_num_t BUTTON=GPIO_NUM_5; // XIAO C3 D3 = GPIO5
static_assert(D3==5 && D10==10 && D9==9,"pinned XIAO C3 variant changed");
static_assert(rfw::CHIP_C3==ESP_CHIP_ID_ESP32C3,"C3 chip id");
#define PCR_HAS_LED 0
#if CONFIG_ESP_SLEEP_GPIO_ENABLE_INTERNAL_RESISTORS
#pragma message("PCR-C3: CONFIG_ESP_SLEEP_GPIO_ENABLE_INTERNAL_RESISTORS=1 (IDF pulls a HIGH-level wake pin DOWN)")
#else
#pragma message("PCR-C3: CONFIG_ESP_SLEEP_GPIO_ENABLE_INTERNAL_RESISTORS=0")
#endif
#else
#if defined(REMOTE_BUTTON_D10)
static const gpio_num_t BUTTON=GPIO_NUM_9; // XIAO D10, RTC GPIO9
#else
static const gpio_num_t BUTTON=GPIO_NUM_4; // XIAO D3, RTC GPIO4
#endif
static_assert(D3==4 && D10==9,"pinned XIAO S3 variant changed");
static_assert(LED_BUILTIN==21,"verify XIAO LED, not main-board backlight");
static_assert(rfw::CHIP==ESP_CHIP_ID_ESP32S3,"S3 chip id");
#define PCR_HAS_LED 1
#endif
// Status LED (S3 only, active LOW); the C3 remote gives no light feedback.
static inline void ledInit(){
#if PCR_HAS_LED
 pinMode(LED_BUILTIN,OUTPUT);digitalWrite(LED_BUILTIN,HIGH);
#endif
}
static inline void ledOn(bool on){
#if PCR_HAS_LED
 digitalWrite(LED_BUILTIN,on?LOW:HIGH);
#else
 (void)on;
#endif
}
static inline void ledToggle(){
#if PCR_HAS_LED
 digitalWrite(LED_BUILTIN,digitalRead(LED_BUILTIN)?LOW:HIGH);
#endif
}
#if CONFIG_IDF_TARGET_ESP32C3
// PC_REMOTE_PROFILE / PC_REMOTE_C3_BOARD come from remote_c3_version.h (profile 3 = R3-REMOTE-C3-D3)
static const uint8_t kProfileCode=3;
static const uint8_t kCapBoard=rfw::CAP_BOARD_XIAO_C3;
static_assert(sizeof(PC_REMOTE_PROFILE)<=16,"profile field (15 chars + NUL)");
#elif defined(REMOTE_BUTTON_D10)
#define PC_REMOTE_PROFILE "R3-REMOTE-D10"
static const uint8_t kProfileCode=2;
static const uint8_t kCapBoard=rfw::CAP_BOARD_XIAO_S3;
#else
#define PC_REMOTE_PROFILE "R3-REMOTE-D3"
static const uint8_t kProfileCode=1;
static const uint8_t kCapBoard=rfw::CAP_BOARD_XIAO_S3;
#endif
// BASE-CACHED REMOTE OTA identity, each exactly once in the image: public version marker (release tool, base SD cache and
// this receiver all require "PC-REMOTE-VERSION:<label>\0" x1) and the board/profile binding (pc_rfw.h binding()).
#if CONFIG_IDF_TARGET_ESP32C3
extern "C" __attribute__((used)) const char kRemoteVersionMarker[]="PC-REMOTE-VERSION:" PC_REMOTE_C3_VERSION;
extern "C" __attribute__((used)) const char kRemoteBinding[]="PC-R3-REMOTE-BOARD:" PC_REMOTE_C3_BOARD ";PROFILE:" PC_REMOTE_PROFILE ";SCHEMA:1";
#else
extern "C" __attribute__((used)) const char kRemoteVersionMarker[]="PC-REMOTE-VERSION:" PC_REMOTE_VERSION;
extern "C" __attribute__((used)) const char kRemoteBinding[]="PC-R3-REMOTE-BOARD:XIAO-ESP32S3;PROFILE:" PC_REMOTE_PROFILE ";SCHEMA:1";
#endif
class Nv:public pcen::Storage {Preferences p;
 public:void begin(){p.begin("r3now",false);}bool has(const char*k){return p.isKey(k);}bool exists(const char*k)override{return p.isKey(k);}bool read(const char*k,uint8_t*b,size_t cap,size_t*n)override{*n=p.getBytesLength(k);return *n&&*n<=cap&&p.getBytes(k,b,*n)==*n;}bool write(const char*k,const uint8_t*b,size_t n)override{return p.putBytes(k,b,n)==n;}bool remove(const char*k)override{return !p.isKey(k)||p.remove(k);}};
 static Nv nv;static pcen::Store pairs(nv,"tx");static r3::Counters counter(nv,"tx",&pairs);
static uint8_t key[32],peer[6],self[6];static bool usable=false;
static QueueHandle_t q,fq;static int64_t awakeAt;static bool radio=false;
struct EnrollmentInput {uint8_t src[6];pcen::Packet packet;};static QueueHandle_t eq;static std::atomic<bool> enrollmentRx{false};static pcen::Session enrollment;
static void recv(const uint8_t*mac,const uint8_t*data,int n){
 if(n==int(pcen::SIZE)&&eq&&enrollmentRx.load()){EnrollmentInput in;memcpy(in.src,mac,6);memcpy(in.packet.b,data,n);xQueueSend(eq,&in,0);return;}
 if(memcmp(mac,peer,6))return;
 if(n==int(r3::NOW_SIZE)){r3::NowPacket p;memcpy(p.b,data,n);xQueueSend(q,&p,0);}
 else if(n==int(rfw::FW_SIZE)&&fq){rfw::FwPacket f;memcpy(f.b,data,n);xQueueSend(fq,&f,0);}} // PCF1 transfer frames
static void sent(const uint8_t*,esp_now_send_status_t){}
static bool credential(const char*k,uint8_t*b,size_t n){Preferences p;if(!p.begin("r3auth",true))return false;bool ok=p.getBytesLength(k)==n&&p.getBytes(k,b,n)==n;p.end();return ok&&!pcr::is_all_zero(b,n);}
static bool installNormal(){uint8_t previous[6];memcpy(previous,peer,6);pairs.selectNormal();const pcen::Credential*c=pairs.normal();usable=c&&counter.begin(false);if(!usable)return false;memcpy(key,c->key,32);memcpy(peer,c->peer,6);
 uint8_t h[32];pcr::hmac_sha256(key,32,(const uint8_t*)"PCN3-PMK",8,h);bool ok=esp_now_set_pmk(h)==ESP_OK;
 esp_now_peer_info_t pi={};memcpy(pi.peer_addr,peer,6);pcr::hmac_sha256(key,32,(const uint8_t*)"PCN3-LMK",8,h);memcpy(pi.lmk,h,16);pcr::secure_zero(h,32);pi.channel=r3::CHANNEL;pi.ifidx=WIFI_IF_STA;pi.encrypt=true;
 if(memcmp(previous,peer,6)&&!pcr::is_all_zero(previous,6))esp_now_del_peer(previous);
 return ok&&(esp_now_mod_peer(&pi)==ESP_OK||esp_now_add_peer(&pi)==ESP_OK);}
static bool startRadio(){if(radio)return true;WiFi.persistent(false);WiFi.mode(WIFI_STA);WiFi.disconnect(false,false);
 if(esp_wifi_set_channel(r3::CHANNEL,WIFI_SECOND_CHAN_NONE)!=ESP_OK)return false;esp_wifi_get_mac(WIFI_IF_STA,self);
 if(esp_now_init()!=ESP_OK)return false;radio=true;esp_now_peer_info_t pi={};memcpy(pi.peer_addr,pcen::BROADCAST,6);pi.channel=r3::CHANNEL;pi.ifidx=WIFI_IF_STA;pi.encrypt=false;
 if(esp_now_add_peer(&pi)!=ESP_OK||(usable&&!installNormal())||esp_now_register_recv_cb(recv)!=ESP_OK||esp_now_register_send_cb(sent)!=ESP_OK){esp_now_deinit();radio=false;WiFi.mode(WIFI_OFF);return false;}return true;}
static void tx(r3::NowPacket&p){p.sign(key);esp_now_send(peer,p.b,sizeof(p.b));}
// ---- BASE-CACHED REMOTE OTA receiver (portable logic: pc_rfw.h / pc_rfw_xfer.h FwClient, host-tested in test/r322/t_rfw).
// RCAP in every Query b[16..35]: the base learns this remote's board/profile/code and offers a newer cached image only then.
static void capFill(uint8_t out[rfw::CAP_SIZE]){rfw::Cap c={};c.capver=rfw::CAP_VERSION;c.board=kCapBoard;c.profile=kProfileCode;
 c.flags=rfw::CAP_FLAG_PCF1;c.code=PCR_CODE;const esp_app_desc_t*d=esp_ota_get_app_description();if(d)memcpy(c.elf,d->app_elf_sha256,8);rfw::capPack(c,out);}
// Inactive OTA slot of arduino-esp32 2.0.17 default.csv (app0 0x10000 / app1 0x150000, 0x140000 each). finish() = SDK image
// check (esp_ota_end) + own chip (S3 or C3) + IDF v4.4.7; marker/binding/sha256 + readback are checked by FwClient over the same bytes.
class RemoteFlash:public r3::OtaIo {
 const esp_partition_t*part_=nullptr;esp_ota_handle_t h_=0;bool writing_=false;uint32_t size_=0;
 public:
 bool begin(uint32_t n)override{
  const esp_partition_t*run=esp_ota_get_running_partition();const esp_partition_t*boot=esp_ota_get_boot_partition();
  part_=esp_ota_get_next_update_partition(nullptr);
  if(!run||boot!=run||!part_||part_==run||run->size!=rfw::SLOT||part_->size!=rfw::SLOT||
     !((run->address==0x10000&&part_->address==0x150000)||(run->address==0x150000&&part_->address==0x10000))||n<rfw::IMG_CHECK||n>part_->size)return false;
  const esp_partition_t*nvs=esp_partition_find_first(ESP_PARTITION_TYPE_DATA,ESP_PARTITION_SUBTYPE_DATA_NVS,nullptr);
  const esp_partition_t*od=esp_partition_find_first(ESP_PARTITION_TYPE_DATA,ESP_PARTITION_SUBTYPE_DATA_OTA,nullptr);
  if(!nvs||nvs->address!=0x9000||nvs->size!=0x5000||!od||od->address!=0xe000||od->size!=0x2000)return false;
#ifdef OTA_WITH_SEQUENTIAL_WRITES
  const size_t mode=OTA_WITH_SEQUENTIAL_WRITES; // erase sector by sector while writing: no multi-second erase before the first FwReq
#else
  const size_t mode=n;
#endif
  size_=n;writing_=esp_ota_begin(part_,mode,&h_)==ESP_OK;return writing_;
 }
 bool write(const uint8_t*p,size_t n)override{return writing_&&esp_ota_write(h_,p,n)==ESP_OK;}
 bool finish()override{
  if(!writing_)return false;writing_=false;if(esp_ota_end(h_)!=ESP_OK)return false;
  esp_app_desc_t d={};esp_image_header_t hd={};
#if CONFIG_IDF_TARGET_ESP32C3
  return esp_partition_read(part_,0,&hd,sizeof(hd))==ESP_OK&&hd.magic==ESP_IMAGE_HEADER_MAGIC&&hd.chip_id==ESP_CHIP_ID_ESP32C3&&
#else
  return esp_partition_read(part_,0,&hd,sizeof(hd))==ESP_OK&&hd.magic==ESP_IMAGE_HEADER_MAGIC&&hd.chip_id==ESP_CHIP_ID_ESP32S3&&
#endif
         esp_ota_get_partition_description(part_,&d)==ESP_OK&&!strncmp(d.idf_ver,rfw::IDF,6)&&(d.idf_ver[6]==0||d.idf_ver[6]=='-');
 }
 bool read(uint32_t off,uint8_t*p,size_t n)override{return part_&&off<=size_&&n<=size_-off&&esp_partition_read(part_,off,p,n)==ESP_OK;}
 bool select()override{return part_&&esp_ota_set_boot_partition(part_)==ESP_OK;}
 void abort()override{if(writing_){esp_ota_abort(h_);writing_=false;}}
};
// After an FwStart Ack 3: remote-driven stop-and-wait until Done/Failed (FwClient bounds every wait). true = the verified image
// is selected for boot; anything else leaves the running image untouched (the OTA handle is aborted).
static rfw::FwClient fwc;
static bool transfer(uint64_t session){
 if(!fq)return false;uint8_t kf[32];rfw::fwKey(key,kf);static RemoteFlash flash;xQueueReset(fq);
 fwc.begin(kf,self,peer,session,PC_REMOTE_PROFILE,PCR_CODE,flash,millis());pcr::secure_zero(kf,sizeof(kf));
 uint32_t blink=millis();
 while(fwc.state()!=rfw::FwClient::Done&&fwc.state()!=rfw::FwClient::Failed){
  rfw::FwPacket in;while(xQueueReceive(fq,&in,0)==pdTRUE)fwc.receive(in.b,sizeof(in.b),peer,millis());
  rfw::FwPacket out;if(fwc.poll(millis(),out))esp_now_send(peer,out.b,sizeof(out.b));
  if(int32_t(millis()-blink)>=0){blink=millis()+200;ledToggle();}
  if(xQueueReceive(fq,&in,pdMS_TO_TICKS(2))==pdTRUE)fwc.receive(in.b,sizeof(in.b),peer,millis());
 }
 Serial.printf("{\"remote_fw_transfer\":%s,\"status\":%u,\"pct\":%u,\"code\":%lu}\n",fwc.reboot()?"true":"false",unsigned(fwc.status()),unsigned(fwc.pct()),(unsigned long)fwc.offer().code);
 return fwc.reboot();}
// First boot of a received image (PENDING_VERIFY): verifyRollbackLater() keeps arduino-esp32 from accepting it before setup();
// this LOCAL self-check (rfw::bootVerdict) is the only acceptance. Failure -> invalid + reboot into the previous image.
extern "C" bool verifyRollbackLater(){return pcboot::defer();}
static void bootCheck(bool credentials,bool counters){esp_ota_img_states_t st;const esp_partition_t*run=esp_ota_get_running_partition();
 const bool pending=run&&esp_ota_get_state_partition(run,&st)==ESP_OK&&st==ESP_OTA_IMG_PENDING_VERIFY;
 const rfw::BootVerdict v=rfw::bootVerdict(pending,credentials,counters,pending&&credentials&&q&&fq&&eq&&startRadio());
 if(v==rfw::BootNormal)return;
 Serial.printf("{\"remote_ota_boot\":\"%s\",\"binding\":\"%s\",\"verdict\":%d}\n",kRemoteVersionMarker,kRemoteBinding,int(v));Serial.flush();
 if(v==rfw::BootMarkValid){
  if(esp_ota_mark_app_valid_cancel_rollback()==ESP_OK)pcboot::confirmed();
  else pcboot::rollback();
 }else pcboot::rollback();}
// Resume only a previously authenticated durable transaction, never new discovery on a tap/boot.
static bool resumeEnrollment(uint32_t budget){
 const pcen::Credential*c=pairs.pending();if(!c||pairs.phase()<pcen::Store::Committed||!eq||!startRadio())return false;
 enrollmentRx=true;xQueueReset(eq);pcen::Packet out;pcen::confirmation(out,pairs.phase()==pcen::Store::Final?pcen::DoneR:pcen::CommitR,*c,self);
 uint32_t at=millis(),next=at;bool done=false;
 while(uint32_t(millis()-at)<budget&&!done){if(int32_t(millis()-next)>=0){esp_now_send(pcen::BROADCAST,out.b,sizeof out.b);next=millis()+100;}
  EnrollmentInput in;while(xQueueReceive(eq,&in,0)==pdTRUE){pcen::Packet reply;bool complete=false;if(pcen::recover(pairs,false,self,in.src,in.packet,reply,complete)){if(complete){done=true;break;}out=reply;next=millis();}}
  delay(2);
 }
 enrollmentRx=false;return done&&installNormal();
}
static bool action(bool pair,bool firmwareOnly);
static bool enroll(){
 if(!eq||!startRadio())return false;
 // A recovered transaction may already be complete on the main. Close the user's NEW window
 // with a fresh PCN3 challenge/counter Pair, not by replaying an old enrollment completion.
 if(pairs.phase()>=pcen::Store::Committed&&resumeEnrollment(2500))return action(true,false);
 uint8_t seed[64];esp_fill_random(seed,sizeof seed);enrollment.remoteOpen(self,seed,millis());pcr::secure_zero(seed,sizeof seed);xQueueReset(eq);enrollmentRx=true;
 uint32_t at=millis();while(uint32_t(millis()-at)<20000&&!enrollment.done()){
  pcen::Packet out;if(enrollment.poll(millis(),out))esp_now_send(pcen::BROADCAST,out.b,sizeof out.b);
  EnrollmentInput in;while(xQueueReceive(eq,&in,0)==pdTRUE)enrollment.receive(pairs,in.src,in.packet,millis());delay(2);
 }
 bool ok=enrollment.done();enrollmentRx=false;enrollment.clear();if(!ok)pairs.abort();
 return ok&&installNormal();
}
static bool action(bool pair,bool firmwareOnly=false){if(!usable||!startRadio())return false;uint64_t n;if(!counter.next(n))return false;
 int64_t started=esp_timer_get_time();r3::NowPacket query;query.init(r3::Query,n,self,peer);capFill(query.b+16);r3::NowPacket offer;bool offered=false;
 for(int i=0;i<8&&!offered;++i){tx(query);uint32_t until=millis()+70;while(int32_t(millis()-until)<0){r3::NowPacket p;if(xQueueReceive(q,&p,pdMS_TO_TICKS(2))==pdTRUE&&p.valid(key,peer,self)&&p.b[4]==r3::Offer&&r3::u64(p.b+8)==n){offer=p;offered=true;break;}}}
 if(!offered)return false;
 if(firmwareOnly&&!(offer.b[6]&rfw::OFFER_FW))return false; // ordinary long-press uses consumer enrollment; existing remote OTA remains unchanged
 const r3::Kind kind=rfw::remoteCommand(pair,offer.b[6]);r3::NowPacket cmd;cmd.init(kind,n,self,peer);memcpy(cmd.b+16,offer.b+16,20);
 for(int i=0;i<8;++i){tx(cmd);uint32_t until=millis()+70;while(int32_t(millis()-until)<0){r3::NowPacket p;if(xQueueReceive(q,&p,pdMS_TO_TICKS(2))==pdTRUE&&p.valid(key,peer,self)&&p.b[4]==r3::Ack&&r3::u64(p.b+8)==n&&rfw::ackAccepted(kind,p.b[6])){
  Serial.printf("{\"application_ack\":true,\"request\":\"%s\",\"rtt_local_us\":%lld,\"awake_local_us\":%lld,\"channel\":6}\n",kind==r3::FwStart?"fwstart":pair?"pair":kind==r3::Stop?"stop":"press",(long long)(esp_timer_get_time()-started),(long long)(esp_timer_get_time()-awakeAt));
  if(rfw::ackStartsTransfer(kind,p.b[6])&&transfer(n)){Serial.flush();delay(20);esp_restart();} // restart only into a verified image
  return true;}}}
 return false;}
#if CONFIG_IDF_TARGET_ESP32C3
// C3: the pad stays a digital input with its pull-up; for a LOW-level GPIO wake IDF also applies pull-up + pad hold.
struct WakePin {bool digitalLow(){return digitalRead(BUTTON)==LOW;}void rtcInputPullup(){gpio_pullup_en(BUTTON);gpio_pulldown_dis(BUTTON);}};
// Still held at sleep: S3 arms ext0 on the RELEASE (HIGH) level. On C3 a HIGH-level GPIO wake gets IDF's internal pull-DOWN
// (CONFIG_ESP_SLEEP_GPIO_ENABLE_INTERNAL_RESISTORS) so a released button would never wake it. Instead the C3 polls the release
// with a timer wake (RTC memory, no NVS write per poll; 250 ms doubling to 4 s); a poll boot never reads a gesture.
static const uint32_t kWaitMagic=0x50435233u;RTC_DATA_ATTR static uint32_t rtcWait=0,rtcWaitUs=0;
static void deepSleepC3(bool held,bool serial=true){ // serial=false: release-poll boot, USB CDC never begun
 esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
 if(held){rtcWaitUs=rtcWait==kWaitMagic&&rtcWaitUs>=250000u?(rtcWaitUs>=2000000u?4000000u:rtcWaitUs*2u):250000u;rtcWait=kWaitMagic;esp_sleep_enable_timer_wakeup(rtcWaitUs);}
 else{rtcWait=0;rtcWaitUs=0;const esp_err_t e=esp_deep_sleep_enable_gpio_wakeup(1ULL<<BUTTON,ESP_GPIO_WAKEUP_GPIO_LOW);if(e!=ESP_OK&&serial)Serial.printf("{\"remote_wake_config\":%d}\n",int(e));}
 if(serial)Serial.flush();esp_deep_sleep_start();}
#else
struct WakePin {bool digitalLow(){return digitalRead(BUTTON)==LOW;}void rtcInputPullup(){rtc_gpio_init(BUTTON);rtc_gpio_set_direction(BUTTON,RTC_GPIO_MODE_INPUT_ONLY);rtc_gpio_pullup_en(BUTTON);rtc_gpio_pulldown_dis(BUTTON);}};
#endif
static void sleepNow(){enrollmentRx=false;if(radio)esp_now_deinit();radio=false;WiFi.mode(WIFI_OFF);ledOn(false);WakePin pin;const r3::WakePlan plan=r3::prepareWake(pin);
#if CONFIG_IDF_TARGET_ESP32C3
 deepSleepC3(plan.suppressReleaseWake);}
#else
 esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
 // If still held, wake on RELEASE (HIGH), not held-low storms. That wake is explicitly ignored.
 // The physical level was sampled in DIGITAL mode above, not after rtc_gpio_init changed the mux.
 Preferences p;p.begin("r3auth",false);p.putBool("waitrelease",plan.suppressReleaseWake);p.end();
 esp_sleep_enable_ext0_wakeup(BUTTON,plan.level);
 Serial.flush();esp_deep_sleep_start();}
#endif
static bool unhex(const char*s,uint8_t*b,size_t n){if(strlen(s)!=2*n)return false;for(size_t i=0;i<n;++i){unsigned v=0;for(int j=0;j<2;++j){char c=s[i*2+j];unsigned x=c>='0'&&c<='9'?c-'0':c>='a'&&c<='f'?c-'a'+10:16;if(x>15)return false;v=v*16+x;}b[i]=uint8_t(v);}return true;}
// Finite USB service window only on cold boot with button initially released; private-file client.
static void provisionWindow(){
 Serial.println("{\"r3_remote_service_ms\":4000}");char line[128]={};size_t n=0;bool discard=false;uint32_t until=millis()+4000;
 while(int32_t(millis()-until)<0){while(Serial.available()&&int32_t(millis()-until)<0){char c=Serial.read();
  if(c=='\n'){
   if(discard){discard=false;n=0;continue;}line[n]=0;
   char field[16]={},value[96]={},token[17]={},extra,out[400]={};bool ok=false;
   bool released=digitalRead(BUTTON)!=LOW;
   if(sscanf(line,"r3 ready %16s %c",token,&extra)==1&&r3::uartToken(token)){
    char h[65];const uint8_t*d=esp_ota_get_app_description()->app_elf_sha256;for(int i=0;i<32;++i)snprintf(h+2*i,3,"%02x",d[i]);
    r3::uartReady(out,sizeof(out),token,"xiao",h,released,false,uint32_t(until-millis()));
   }else if(sscanf(line,"r3 provision %15s %95s %16s %c",field,value,token,&extra)==3&&r3::uartToken(token)){
    const char*name=(!strcmp(field,"peer")||!strcmp(field,"nowkey"))?field:"";size_t len=!strcmp(field,"peer")?6:32;uint8_t b[32]={};
    if(released&&*name&&unhex(value,b,len)&&!pcr::is_all_zero(b,len)&& (len!=6||!(b[0]&1))){Preferences p;if(p.begin("r3auth",false)){ok=p.putBytes(field,b,len)==len;p.end();}}
    pcr::secure_zero(b,sizeof(b));r3::uartReceipt(out,sizeof(out),token,"provision",name,ok);
   }else if(sscanf(line,"r3 counter-init %16s %c",token,&extra)==1&&r3::uartToken(token)){
    if(released&&!nv.has("txa")&&!nv.has("txb")){r3::Counters init(nv,"tx");ok=init.begin(true);}r3::uartReceipt(out,sizeof(out),token,"counter-init","",ok);
   }
   if(*out)Serial.println(out);else Serial.println("{\"ok\":false}");
   pcr::secure_zero(line,sizeof(line));pcr::secure_zero(value,sizeof(value));n=0;
  }else if(c!='\r'&&!discard){if(n+1<sizeof(line))line[n++]=c;else{pcr::secure_zero(line,sizeof(line));n=0;discard=true;}}
 }delay(1);}pcr::secure_zero(line,sizeof(line));
}
void setup(){awakeAt=esp_timer_get_time();
#if CONFIG_IDF_TARGET_ESP32C3
 gpio_hold_dis(BUTTON);pinMode(BUTTON,INPUT_PULLUP);const esp_sleep_wakeup_cause_t cause=esp_sleep_get_wakeup_cause();
 if(cause==ESP_SLEEP_WAKEUP_TIMER&&rtcWait==kWaitMagic){delayMicroseconds(100);deepSleepC3(digitalRead(BUTTON)==LOW,false);return;} // release poll only
 rtcWait=0;rtcWaitUs=0;Serial.begin(115200);
#else
 Serial.begin(115200);rtc_gpio_deinit(BUTTON);pinMode(BUTTON,INPUT_PULLUP);
#endif
 ledInit();q=xQueueCreate(8,sizeof(r3::NowPacket));fq=xQueueCreate(8,sizeof(rfw::FwPacket));eq=xQueueCreate(8,sizeof(EnrollmentInput));nv.begin();
#if CONFIG_IDF_TARGET_ESP32C3
 bool wake=cause==ESP_SLEEP_WAKEUP_GPIO;
#else
 bool wake=esp_sleep_get_wakeup_cause()==ESP_SLEEP_WAKEUP_EXT0;
#endif
 bool low=digitalRead(BUTTON)==LOW;Preferences p;p.begin("r3auth",false);bool release=p.getBool("waitrelease",false);p.putBool("waitrelease",false);p.end();
 if(!wake&&!low)provisionWindow();const bool legacy=credential("nowkey",key,32)&&credential("peer",peer,6);pairs.boot(legacy?key:nullptr,legacy?peer:nullptr,legacy);pairs.selectNormal();const pcen::Credential*c=pairs.normal();const bool cred=c!=nullptr;if(c){memcpy(key,c->key,32);memcpy(peer,c->peer,6);}usable=cred&&counter.begin(false);bootCheck(cred,usable);
 if(wake&&release){sleepNow();return;} // release-wake must never be interpreted as a new tap
 r3::SleepButton button(wake,low,millis());const uint32_t gestureAt=millis();uint32_t idleAt=gestureAt;bool emitted=false;
 while(uint32_t(millis()-gestureAt)<16000){bool held=digitalRead(BUTTON)==LOW;int g=button.sample(held,millis());if(g&&!emitted){emitted=true;ledOn(true);bool ok=false;if(g==2)ok=(usable&&action(true,true))||enroll();else{if(pairs.phase()>=pcen::Store::Committed)resumeEnrollment(2500);ok=action(false);}Serial.printf("{\"action_ack\":%s,\"battery_measurement\":false}\n",ok?"true":"false");ledOn(false);if(!held)break;}
 // Observe millisecond raw edges so 2999ms and 3000ms do not alias to one 2ms sample.
 // Keep the previous 2ms idle-check cadence, separate from a pending gesture.
 if(uint32_t(millis()-idleAt)>=2){idleAt=millis();if(!button.pending()&&uint32_t(millis()-gestureAt)>2000&&!emitted)break;}
 if(emitted&&!held)break;delay(1);}
 sleepNow();}
void loop(){}
