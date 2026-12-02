#pragma once
// Native-only R322 adapter. Included after native3::flash/radio/bootPending/otaOwned are declared.
// No construction-time radio/NVS/network action. The one radio task owns all driver, socket and private-store calls.
#ifndef PC_CORE_REMOTE
#define PC_CORE_REMOTE 0   // remote START/STOP + base-cached remote OTA in the Core build (set by the product/bench envs)
#endif
#include <WiFiClientSecure.h>
#include <lwip/netdb.h>
#include <lwip/sockets.h>
#include <new>
#include <esp_now.h>
#include <mbedtls/ecdsa.h>
#include <mbedtls/sha256.h>
#include "pc_now_main.h"
#include "pc_enroll.h"
#include "pc_radio_arb.h"
#include "pc_rfw_base.h"
#include "pc_rfw_trace.h"
#include "ota_feed_config.h"
#if defined(PC_BENCH_PRIVATE_FEED) && PC_BENCH_PRIVATE_FEED
#include "ota_lan_test_ca.h"
#else
#include "ota_roots.h"
#include "ota_ca_bundle.h"
#endif
#include "ota_cooperation.h"
#include "sd_volume_native.h"
#include "sd_cache_fs.h"

namespace native3 {
#if !(defined(PC_BENCH_PRIVATE_FEED) && PC_BENCH_PRIVATE_FEED)
// Arduino WiFiGenericClass::hostByName waits on the Arduino WiFi event group, which this raw-IDF radio owner (ota_radio.h) never
// creates: it returns at once (DNS error) and lwIP's late callback then sets bits on a NULL group (assert/abort).
// lwIP getaddrinfo() runs on the tcpip thread with lwIP's own bounded DNS retry timeout and needs no Arduino WiFi state.
static bool resolve4(const char* host,IPAddress& ip){
  struct addrinfo hints;memset(&hints,0,sizeof hints);hints.ai_family=AF_INET;hints.ai_socktype=SOCK_STREAM;
  struct addrinfo* res=nullptr;
  if(lwip_getaddrinfo(host,nullptr,&hints,&res)!=0||!res)return false;
  bool ok=false;
  if(res->ai_family==AF_INET&&res->ai_addr){ip=IPAddress(uint32_t(reinterpret_cast<const struct sockaddr_in*>(res->ai_addr)->sin_addr.s_addr));ok=uint32_t(ip)!=0;}
  lwip_freeaddrinfo(res);return ok;
}
#endif
class NowNv : public pcen::Storage {
 public:
  bool read(const char* k,uint8_t* b,size_t cap,size_t* n) override {
    Preferences p;*n=0;if(!p.begin("r3now",true))return false;*n=p.getBytesLength(k);
    bool ok=*n&&*n<=cap&&p.getBytes(k,b,*n)==*n;p.end();return ok;
  }
  bool write(const char* k,const uint8_t* b,size_t n) override {
    Preferences p;if(!p.begin("r3now",false))return false;bool ok=p.putBytes(k,b,n)==n;p.end();return ok;
  }
  bool remove(const char* k) override {
    Preferences p;if(!p.begin("r3now",false))return false;bool ok=!p.isKey(k)||p.remove(k);p.end();return ok;
  }
  bool exists(const char* k) override {Preferences p;if(!p.begin("r3now",true))return false;bool yes=p.isKey(k);p.end();return yes;}
};

class Connection : public pc::ConnPort, public pcota::Env, public pcota::SigVerifier, public pcradio::Hw, public r3::NowSink {
  uint32_t pairTracePending_=0,pairAllowedTrace_=0;
  portMUX_TYPE mux_=portMUX_INITIALIZER_UNLOCKED;
  pc::ConnView view_;
  int pending_=0;char text_[64]={};size_t textLen_=0;uint32_t requestEpoch_=0;
  std::atomic<bool> busy_{false},cancel_{false},keyPresent_{false},rx_{false};
  std::atomic<uint32_t> stops_{0};
  bool begun_=false,booted_=false,nowInit_=false,pairDone_=false,remoteError_=false;std::atomic<bool> dirty_{false};
  uint8_t key_[32]={},peer_[6]={},self_[6]={};
  struct Input {uint8_t src[6],data[r3::NOW_SIZE];uint32_t epoch,serial,at;};
  QueueHandle_t q_=nullptr;
  uint32_t receiptSerial_=0;
  NowNv nv_;
  pcen::Store pairs_{nv_,"rx"};
  r3::Counters counter{nv_,"rx",&pairs_};
  struct EnrollmentInput {uint8_t src[6];pcen::Packet packet;uint32_t epoch,at;};
  QueueHandle_t eq_=nullptr;std::atomic<bool> enrollmentRx_{false};
  pcen::Session enrollment_;bool enrollmentOpen_=false;std::atomic<bool> controlReady_{false};
  uint32_t enrollmentEpoch_=0,enrollmentStops_=0,enrollmentWindow_=0;
  pcr::SlotRecord pairRecord_{nv_,"pair"};
  r3::NowMain now_{counter,*this};
  pcradio::Arbiter arb{*this};
  WiFiClientSecure tls_;
  pcota::Runner runner; // fixed buffers (~10 KiB), NEVER on the radio task's stack
  // ---- BASE-CACHED REMOTE OTA: SD cache (/pcfw) of verified remote images + the PCF1 transfer server.
  // Every SD operation of the cache is one App::ioEnter/ioExit (exclusive with program-file I/O of the UI task).
  // The card is shared with the v0.1.50 logger through ONE owner token (sd_bus.h). The cache holds a lease per job
  // (boot metadata refresh, Check remote step, registration check, transfer) and ends it in sdEnd() on every exit path.
  struct FwInput {uint8_t src[6],data[rfw::FW_SIZE];};
  struct LeaseHooks : sdbus::CacheLease::Hooks {
    Connection* c=nullptr;
    bool handoffExpected() override {return app.otaHoldActive();}   // the logger writer pauses (sync/close/unmount) under it
    bool cancelled() override {return c->fwHeld_?(c->cancel_.load()||app.stopRequests()!=c->fwStops_||bootPending.load()):c->cancelled();} // the running job's own STOP baseline
    void idle() override {nativeQualification.beat(pc::NativeQualification::Radio,millis());vTaskDelay(pdMS_TO_TICKS(10));}
    uint32_t now() override {return millis();}
  } leaseHooks_;
  struct AppIo : sdbus::CacheGate::AppIo {
    bool ioEnter() override {return app.ioEnter();}
    void ioExit() override {app.ioExit();}
    void beat() override {nativeQualification.beat(pc::NativeQualification::Radio,millis());vTaskDelay(1);}
  } appIo_;
  sdbus::CacheFs cacheFs_{sdbus::bus(),"/sd"};
  sdbus::CacheLease lease_{sdbus::bus(),leaseHooks_};
  sdbus::CacheGate gate_{appIo_,lease_,cacheFs_};
  rfw::RemoteCache cache_{cacheFs_,gate_};
  rfw::BaseService rfw_{cache_};
  rfw::Targets targets_;
  QueueHandle_t fq_=nullptr;
  std::atomic<bool> fwRx_{false};
  bool fwHeld_=false;uint32_t fwStops_=0,fwDoneAt_=0;
  static const uint32_t kFwLingerMs=600;   // keep answering the remote's closing FwDone/FwAbort after the outcome
  // Registration PREPARING (App::pairPreparation): the bounded check of the cached images runs in tick(), one step per tick.
  bool preparing_=false;uint32_t prepWindow_=0,prepEpoch_=0,prepStops_=0,prepTrace_=0;
  static Connection* instance_;
  // End the cache's SD lease (no-op when not held). Prints one private bench line only when a lease or a refusal happened.
  uint32_t sdSeen_=0;
  void sdEnd(const char* why){
    const bool held=sdbus::bus().owner()==sdbus::kCache;const bool ok=gate_.endJob();
    const sdbus::Stats& st=sdbus::bus().stats();
    const uint32_t seen=st.grants[sdbus::kCache]+st.mount_fail[sdbus::kCache]+st.busy_refused+st.handoff_waits+st.release_refused[sdbus::kCache];
    if(!held&&seen==sdSeen_)return;sdSeen_=seen;
    Serial.printf("{\"sd_bus\":{\"end\":\"%s\",\"held\":%d,\"released\":%d,\"owner\":%u,\"cache_grants\":%u,\"cache_nocard\":%u,\"busy_refused\":%u,\"handoff_waits\":%u,\"handoff_ok\":%u,\"handoff_timeout\":%u,\"handoff_cancel\":%u,\"logger_busy\":%u,\"release_refused\":%u}}\n",
      why,int(held),int(ok),unsigned(sdbus::bus().owner()),unsigned(st.grants[sdbus::kCache]),unsigned(st.mount_fail[sdbus::kCache]),unsigned(st.busy_refused),
      unsigned(st.handoff_waits),unsigned(st.handoff_ok),unsigned(st.handoff_timeout),unsigned(st.handoff_cancel),unsigned(st.busy[sdbus::kLogger]),unsigned(st.release_refused[sdbus::kCache]+st.release_refused[sdbus::kLogger]));
  }

  static void recv(const uint8_t* src,const uint8_t* data,int n){
    Connection* c=instance_;if(!c||!c->rx_.load())return;
    if(n==int(pcen::SIZE)&&c->eq_&&c->enrollmentRx_.load()){
      EnrollmentInput in={};memcpy(in.src,src,6);memcpy(in.packet.b,data,n);in.epoch=app.inputEpoch();in.at=millis();xQueueSend(c->eq_,&in,0);return;
    }
    portENTER_CRITICAL(&c->mux_);const bool known=c->controlReady_&&!memcmp(src,c->peer_,6);portEXIT_CRITICAL(&c->mux_);if(!known){if(n==int(r3::NOW_SIZE))pc::rfw_trace::rxOther();return;}
    if(n==int(rfw::FW_SIZE)){ // PCF1: only while a transfer session is armed; authenticated by FwServer in the owner task
      if(!c->fwRx_.load()||!c->fq_)return;FwInput f;memcpy(f.src,src,6);memcpy(f.data,data,rfw::FW_SIZE);xQueueSend(c->fq_,&f,0);return;
    }
    if(!c->q_||n!=int(r3::NOW_SIZE))return;
    Input in={};memcpy(in.src,src,6);memcpy(in.data,data,r3::NOW_SIZE);
    // Reception-bound lifecycle token, not a dequeue-time guess. A mixed/old lifecycle can never start a program.
    pc::Snapshot s;app.getSnapshot(&s);in.epoch=app.inputEpoch();in.serial=s.prog_serial;in.at=millis();
    pc::rfw_trace::rx(xQueueSend(c->q_,&in,0)==pdTRUE,in.at); // authenticated/replay-checked by unchanged NowMain in the owner task
  }
  pcradio::RxParams params(){pcradio::RxParams p={};p.channel=r3::CHANNEL;memcpy(p.peer,peer_,6);pc::RemoteStatus r;app.getRemote(&r);p.paired=r.paired;return p;}
  void publish(){
    portENTER_CRITICAL(&mux_);view_.remote_enabled=arb.optIn();view_.remote=(dirty_||remoteError_)?pc::RemoteMode::Error:arb.mode();
    view_.remote_key_present=keyPresent_.load();rfw_.fill(view_);++view_.seq;pc::rfw_trace::view(view_);portEXIT_CRITICAL(&mux_);
  }
  void result(pc::OtaPhase phase,pc::OtaError err){portENTER_CRITICAL(&mux_);view_.ota=phase;view_.ota_err=err;++view_.seq;portEXIT_CRITICAL(&mux_);}
  bool opt(bool* on){Preferences p;*on=false;if(!p.begin("r3now",true))return true;*on=p.getBool("rxopt",false);p.end();return true;}
  bool loadWifi(char ssid[33],char psk[64]){
    Preferences p;if(!p.begin("r3auth",true))return false;
    size_t a=p.getBytesLength("ssid"),b=p.getBytesLength("wifipass");
    bool ok=a>0&&a<=32&&b>=8&&b<=63&&p.getBytes("ssid",ssid,a)==a&&p.getBytes("wifipass",psk,b)==b;p.end();
    return ok&&strlen(ssid)==a&&strlen(psk)==b;
  }
  void wifiView(){
    char ssid[33]={},psk[64]={};Preferences p;bool a=false,b=false;
    if(p.begin("r3auth",true)){size_t n=p.getBytesLength("ssid");a=n>0&&n<=32&&p.getBytes("ssid",ssid,n)==n;
      n=p.getBytesLength("wifipass");b=n>=8&&n<=63;p.end();}
    portENTER_CRITICAL(&mux_);view_.wifi_ssid_set=a;view_.wifi_psk_set=b;memcpy(view_.ssid_shown,ssid,33);++view_.seq;portEXIT_CRITICAL(&mux_);
    pcr::secure_zero(ssid,sizeof ssid);pcr::secure_zero(psk,sizeof psk);
  }
  bool storeText(pc::ConnCmd cmd,const char* b,size_t n,uint32_t ep){
    pc::App::StorageReservation hold(app,ep);if(!hold)return false;
    Preferences p;if(!p.begin("r3auth",false))return false;bool ok=false;
    if(cmd==pc::ConnCmd::ClearWifi)ok=(!p.isKey("ssid")||p.remove("ssid"))&&(!p.isKey("wifipass")||p.remove("wifipass"));
    else ok=p.putBytes(cmd==pc::ConnCmd::SetSsid?"ssid":"wifipass",b,n)==n;
    p.end();return ok;
  }
  void pull(){
    if(cancelled()){result(pc::OtaPhase::ResultError,pc::OtaError::Cancelled);app.otaHoldExit();return;}
    if(!arb.otaBegin()){result(pc::OtaPhase::ResultError,pc::OtaError::Busy);app.otaHoldExit();return;}
 #if !PC_CORE_MINIMAL
    if(!app.otaScratchRelease(app.inputEpoch())){arb.otaEnd(false);publish();result(pc::OtaPhase::ResultError,pc::OtaError::Busy);app.otaHoldExit();return;}
 #endif
    publish();
    char ssid[33]={},psk[64]={};loadWifi(ssid,psk);
    pcota::Firmware fw={"ESP32-2432S028","R3-ST7789",kVersion,kOtaVersionCode,"v4.4.7"};
    pcota::Credentials cr={ssid,psk};
    // Same Wi-Fi session: after the base manifest, the release's remote images are verified into the SD cache.
#if !PC_CORE_MINIMAL || PC_CORE_REMOTE
    const pcota::RemoteJob job={targets_.get(),targets_.count(),&cache_};
    const pcota::Outcome o=runner.run(*this,flash,kOtaFeed,fw,cr,this,&job);
#else
    const pcota::Outcome o=runner.run(*this,flash,kOtaFeed,fw,cr,this);
#endif
    { // timeout-after206 (observation only): numbers only -- no host, path, query, SSID or key; BEFORE the unchanged 4-field report
      const pcota::PullDiag& g=o.diag;static_assert(pcota::MAX_RESUMES==3,"diag at/t arity");
      Serial.printf("{\"ota_pull_diag\":{\"v\":1,\"end\":%u,\"site\":%u,\"resumes\":%u,\"wifi_ms\":%u,\"remote_ms\":%u,\"pre_ms\":%u,\"body_ms\":%u,\"idle_ms\":%u,\"gap_ms\":%u,\"reads\":%u,\"at\":[%u,%u,%u],\"t\":[%u,%u,%u]}}\n",
        unsigned(g.end),unsigned(g.site),unsigned(g.resumes),unsigned(g.wifi_ms),unsigned(g.remote_ms),unsigned(g.pre_ms),unsigned(g.body_ms),unsigned(g.idle_ms),unsigned(g.gap_ms),unsigned(g.reads),
        unsigned(g.at[0]),unsigned(g.at[1]),unsigned(g.at[2]),unsigned(g.t[0]),unsigned(g.t[1]),unsigned(g.t[2]));
    }
    Serial.printf("{\"ota_pull_error\":%u,\"http\":%u,\"detail\":%u,\"written\":%u}\n",unsigned(o.err),unsigned(o.http_status),unsigned(o.detail),unsigned(o.written));
    pcr::secure_zero(ssid,sizeof ssid);pcr::secure_zero(psk,sizeof psk);
    rfw_.refresh();sdEnd("check");pc::OtaError rerr=pc::OtaError::None;
    for(int i=0;i<o.remote_count&&i<pcota::REMOTE_MAX;++i)if(o.remote[i].state==pc::RfwFetch::Error){rerr=o.remote[i].err;break;}
    { // private diagnostic: the per-profile remote result the Runner reported (a profile it did not reach stays NotRun)
      uint32_t w[2]={0,0},c[2]={0,0};for(int i=0;i<o.remote_count&&i<pcota::REMOTE_MAX&&i<2;++i){w[i]=pc::rfw_trace::fetchWord(uint32_t(o.remote[i].state),uint32_t(o.remote[i].err),o.remote[i].http_status);c[i]=o.remote[i].code;}
      pc::rfw_trace::checked(millis(),w[0],c[0],w[1],c[1]);}
    portENTER_CRITICAL(&mux_);memcpy(view_.new_ver,o.new_ver,sizeof view_.new_ver);view_.rfw_fetch=pcota::summarize(o);view_.rfw_fetch_err=rerr;portEXIT_CRITICAL(&mux_);
    // Runner closed its TLS socket + stopped STA BEFORE reporting any result (incl. commit). Restore only the
    // exact pre-OTA receiver, never a new opt-in/window. OTA-session OFF != shared 802.11-radio OFF.
    (void)app.otaScratchRestore(); // Optional empty capacity loss is not radio ownership loss.
    // Optional empty Recorder unavailability is reported above, not radio ownership loss.
    arb.otaEnd(o.reboot&&!dirty_);publish();
    result(dirty_?pc::OtaPhase::ResultError:o.result,dirty_?pc::OtaError::Internal:o.err);
    if(o.reboot&&!dirty_){ // raw esp_ota_* never reboots: this is the ONE reboot, AFTER STA OFF and receiver restore
      result(pc::OtaPhase::Rebooting,pc::OtaError::None);vTaskDelay(pdMS_TO_TICKS(50));ESP.restart();return; // if restart returns, keep the output hold
    }
    // A driver-teardown failure keeps output inhibited. It is not relabelled OFF, and is never auto-retried.
    if(!dirty_)app.otaHoldExit();
  }
  // ---- 펌웨어 버전 (the other app slot). No radio is used. slotScan is read-only and runs under the existing waitable storage
  // reservation (no OTA hold, no STOP); slotSelect runs stopped under the OTA output hold App::connRequest took.
  void slotPhase(pcslot::ScanPhase ph){portENTER_CRITICAL(&mux_);view_.slot_scan=uint8_t(ph);++view_.seq;portEXIT_CRITICAL(&mux_);}
  void slotPublish(const SlotRead& r,pcslot::ScanPhase ph){
    portENTER_CRITICAL(&mux_);view_.slot_scan=uint8_t(ph);view_.run_state=uint8_t(r.run);view_.other_state=uint8_t(r.f.state);view_.other_class=uint8_t(r.cls);
    view_.staged=r.staged;memset(view_.other_ver,0,sizeof view_.other_ver);
    if(r.cls!=pcslot::SlotClass::Unusable)memcpy(view_.other_ver,r.f.label,strnlen(r.f.label,sizeof view_.other_ver-1));
    ++view_.slot_seq;++view_.seq;portEXIT_CRITICAL(&mux_);
  }
  // Read-only: identify and classify the other slot under App::StorageReservation (request epoch). Output stays inhibited while it is
  // held; a control start made meanwhile waits and runs after the release. A start or STOP that won before the reservation refuses
  // it: nothing is read and the phase ends NotRun (never left at Reading). The reservation is released when this returns.
  void slotScan(uint32_t ep){
    pc::App::StorageReservation hold(app,ep);
    if(!hold){slotPhase(pcslot::ScanPhase::NotRun);return;}
    SlotRead r;slotRead(&r);
    Serial.printf("{\"slot_scan\":%u,\"state\":%u,\"markers\":%u,\"bindings\":%u,\"image\":%d,\"staged\":%d}\n",unsigned(r.cls),unsigned(r.f.state),unsigned(r.f.marker_count),unsigned(r.f.binding_count),int(r.f.image_ok),int(r.staged));
    slotPublish(r,pcslot::ScanPhase::Ready);
  }
  // Re-identify the exact label the user confirmed, then select it; esp_ota_set_boot_partition validates the image again and writes
  // the other otadata entry (NEW), so the selected image runs its own first-boot verification. The running image's entry is untouched.
  // A STOP after the confirmation and before the select cancels it. After a successful select: ONE restart; if it returns, the hold stays.
  void slotSelect(const char* label,size_t n){
    SlotRead r;slotRead(&r);
    const bool same=n>0&&n<sizeof(r.f.label)&&strlen(r.f.label)==n&&!memcmp(r.f.label,label,n);
    const bool cls=r.cls==pcslot::SlotClass::Valid||r.cls==pcslot::SlotClass::NoRecord||r.cls==pcslot::SlotClass::Excluded;
    const bool ok=r.other&&same&&cls&&!r.staged&&!cancelled();
    const esp_err_t e=ok?esp_ota_set_boot_partition(r.other):ESP_FAIL;
    Serial.printf("{\"slot_select\":%d,\"err\":%d,\"class\":%u,\"same\":%d}\n",int(ok),int(e),unsigned(r.cls),int(same));
    if(ok&&e==ESP_OK){slotPublish(r,pcslot::ScanPhase::Switching);vTaskDelay(pdMS_TO_TICKS(50));ESP.restart();return;}
    slotPublish(r,pcslot::ScanPhase::SwitchFailed);app.otaHoldExit();
  }
  void loadNormal(){pairs_.selectNormal();const pcen::Credential*c=pairs_.normal();portENTER_CRITICAL(&mux_);keyPresent_=c!=nullptr;if(c){memcpy(key_,c->key,32);memcpy(peer_,c->peer,6);}else{pcr::secure_zero(key_,32);memset(peer_,0,6);}portEXIT_CRITICAL(&mux_);}
  bool installNormal(){
    controlReady_=false;
    uint8_t previous[6];memcpy(previous,peer_,6);loadNormal();if(!keyPresent_||!counter.begin(false))return false;
    uint8_t h[32];pcr::hmac_sha256(key_,32,(const uint8_t*)"PCN3-PMK",8,h);bool ok=esp_now_set_pmk(h)==ESP_OK;
    esp_now_peer_info_t pi={};memcpy(pi.peer_addr,peer_,6);pcr::hmac_sha256(key_,32,(const uint8_t*)"PCN3-LMK",8,h);memcpy(pi.lmk,h,16);pcr::secure_zero(h,32);pi.channel=r3::CHANNEL;pi.ifidx=WIFI_IF_STA;pi.encrypt=true;
    if(memcmp(previous,peer_,6)&&!pcr::is_all_zero(previous,6))esp_now_del_peer(previous);
    ok=ok&&(esp_now_mod_peer(&pi)==ESP_OK||esp_now_add_peer(&pi)==ESP_OK);
    controlReady_=ok;const pcen::Credential*c=pairs_.normal();now_.begin(key_,self_,peer_,c&&c->paired);if(q_)xQueueReset(q_);return ok;
  }
  void enrollmentTick(){
    pc::RemoteStatus rs;app.getRemote(&rs);if(!rx_||fwHeld_||maintenance())return;
    if(enrollmentOpen_&&(!rs.window_open||rs.window_generation!=enrollmentWindow_||app.inputEpoch()!=enrollmentEpoch_||app.stopRequests()!=enrollmentStops_||enrollment_.expired(millis()))){
      pc::App::StorageReservation hold(app,app.inputEpoch());if(!hold)return;
      if(!enrollment_.done()&&!(PC_CORE_MINIMAL?pairs_.cancelWindow():pairs_.abort())){remoteError_=true;publish();return;}
      if(rs.window_generation!=enrollmentWindow_)pairDone_=false;
      enrollment_.clear();enrollmentOpen_=false;app.pairCancelAt(enrollmentWindow_);app.getRemote(&rs);
    }
    if(rs.window_open&&!enrollmentOpen_){pairDone_=false;uint8_t seed[48];esp_fill_random(seed,sizeof seed);enrollment_.mainOpen(self_,seed,millis());pcr::secure_zero(seed,sizeof seed);enrollmentEpoch_=app.inputEpoch();enrollmentStops_=app.stopRequests();enrollmentWindow_=rs.window_generation;enrollmentOpen_=true;}
    EnrollmentInput in;
    for(int i=0;i<8&&eq_&&xQueueReceive(eq_,&in,0)==pdTRUE;++i){
      if(uint32_t(millis()-in.at)>2500||in.epoch!=app.inputEpoch()||!in.packet.header(in.src,self_))continue;
      if(!enrollmentOpen_&&in.packet.b[4]<pcen::PreparedM)continue;
      pc::App::StorageReservation hold(app,in.epoch);if(!hold)continue;
      const bool wasDone=enrollment_.done();
      struct CommitTicket { uint32_t window; bool admitted; } ticket{enrollmentWindow_,false};
      const pcen::FinalAdmission live{&ticket,[](void* ctx){auto& t=*static_cast<CommitTicket*>(ctx);return t.admitted=app.admitPairCommit(t.window);}};
      bool handled=enrollmentOpen_&&pairAllowed()&&pairWindow()==enrollmentWindow_&&enrollment_.receive(pairs_,in.src,in.packet,millis(),PC_CORE_MINIMAL?&live:nullptr);
      bool completed=handled&&!wasDone&&enrollment_.done();const uint32_t completedWindow=completed?enrollmentWindow_:0;pcen::Packet reply;bool recovered=false;
      if(PC_CORE_MINIMAL&&ticket.admitted&&!completed)app.finishPairCommit(ticket.window,false);
      // A refused live packet never falls through to boot recovery (including
      // when STOP closes the App window between this tick's checks).
      if(!handled&&(!PC_CORE_MINIMAL||!enrollmentOpen_)){bool done=false;recovered=pcen::recover(pairs_,true,self_,in.src,in.packet,reply,done);completed=done;}
      if(completed){
        if(!installNormal()){
          if(PC_CORE_MINIMAL&&ticket.admitted)app.finishPairCommit(ticket.window,false);
          remoteError_=true;if(completedWindow)app.pairCancelAt(completedWindow);publish();continue;
        }
        // A live admission never becomes generation-zero recovery after STOP.
        const bool closed=completedWindow&&(PC_CORE_MINIMAL?app.finishPairCommit(completedWindow,true):app.externalPaired(true,completedWindow));
        if(recovered||(!PC_CORE_MINIMAL&&!closed))app.externalPaired(true);
        if(closed)pairDone_=true;
        arb.peerChanged(params());remoteError_=false;publish();
      }
      if(recovered)esp_now_send(pcen::BROADCAST,reply.b,sizeof reply.b);
    }
    pcen::Packet out;if(enrollmentOpen_&&enrollment_.poll(millis(),out))esp_now_send(pcen::BROADCAST,out.b,sizeof out.b);
  }
 public:
  bool begin(){
    if(begun_)return true;q_=xQueueCreate(8,sizeof(Input));fq_=xQueueCreate(4,sizeof(FwInput));eq_=xQueueCreate(8,sizeof(EnrollmentInput));
    if(!q_||!fq_||!eq_){if(q_)vQueueDelete(q_);if(fq_)vQueueDelete(fq_);if(eq_)vQueueDelete(eq_);return false;}
    begun_=true;instance_=this;leaseHooks_.c=this;
    keyPresent_=readCredential("nowkey",key_,32)&&readCredential("peer",peer_,6)&&!(peer_[0]&1);
    uint8_t p[6]={};size_t n=0;bool paired=keyPresent_&&pairRecord_.load(p,6,&n)&&n==6&&!memcmp(p,peer_,6);
    pairs_.boot(keyPresent_?key_:nullptr,keyPresent_?peer_:nullptr,paired);loadNormal();
    const uint8_t runState=uint8_t(slotState(esp_ota_get_running_partition()));   // otadata read outside the critical section
    portENTER_CRITICAL(&mux_);view_.feed_configured=pcota::feedConfigured(kOtaFeed);strncpy(view_.cur_ver,kVersion,sizeof view_.cur_ver-1);view_.run_state=runState;++view_.seq;portEXIT_CRITICAL(&mux_);
    wifiView();app.setConnPort(this); // no radio init, no persisted OTA flag, no automatic check
    return true;
  }
  pc::ConnResult request(pc::ConnCmd cmd,const char* text,size_t n) override {
    if(cmd==pc::ConnCmd::OtaCancel){cancel_=true;return pc::ConnResult::Ok;}
    if(PC_CORE_MINIMAL&&(cmd==pc::ConnCmd::SlotScan||cmd==pc::ConnCmd::SlotSelect))return pc::ConnResult::Refused;
    const bool traceBoot=bootPending.load(),traceOta=!traceBoot&&otaOwned.load(),traceMaintenance=!traceBoot&&!traceOta&&app.maintenanceActive();
    if(traceBoot||traceOta||traceMaintenance){
      if(cmd==pc::ConnCmd::PairStart)pc::pair_accept::port(traceBoot?pc::pair_accept::PortBoot:traceOta?pc::pair_accept::PortOta:pc::pair_accept::PortMaintenance);
      return pc::ConnResult::Busy;}
    if(dirty_){if(cmd==pc::ConnCmd::PairStart)pc::pair_accept::port(pc::pair_accept::PortDirty);return pc::ConnResult::Refused;}

    if(cmd==pc::ConnCmd::SetSsid||cmd==pc::ConnCmd::SetPsk){
      if(!text||n>(cmd==pc::ConnCmd::SetSsid?32u:63u)||n<(cmd==pc::ConnCmd::SetSsid?1u:8u))return pc::ConnResult::BadInput;
    }else if(cmd<pc::ConnCmd::OtaCheck||cmd>pc::ConnCmd::SlotSelect)return pc::ConnResult::BadInput;
    if(cmd==pc::ConnCmd::SlotSelect&&!pcslot::labelOk(text,n))return pc::ConnResult::BadInput;   // the label the user confirmed
    portENTER_CRITICAL(&mux_);
    if(pending_||busy_.load()){portEXIT_CRITICAL(&mux_);if(cmd==pc::ConnCmd::PairStart)pc::pair_accept::port(pc::pair_accept::PortBusy);return pc::ConnResult::Busy;}
    if(cmd==pc::ConnCmd::OtaCheck||cmd==pc::ConnCmd::SlotSelect){cancel_=false;stops_=app.otaAdmissionStops();}
    textLen_=0;pcr::secure_zero(text_,sizeof text_);
    if(cmd==pc::ConnCmd::SetSsid||cmd==pc::ConnCmd::SetPsk){memcpy(text_,text,n);textLen_=n;}
    if(cmd==pc::ConnCmd::SlotSelect){memcpy(text_,text,n);textLen_=n;}
    if(cmd==pc::ConnCmd::SlotScan){view_.slot_scan=uint8_t(pcslot::ScanPhase::Reading);++view_.seq;}
    if(cmd==pc::ConnCmd::SlotSelect){view_.slot_scan=uint8_t(pcslot::ScanPhase::Switching);++view_.seq;}
    pairTracePending_=cmd==pc::ConnCmd::PairStart?pc::pair_accept::live().load():0;
    if(cmd==pc::ConnCmd::PairStart)pc::pair_accept::port(pc::pair_accept::Queued);
    requestEpoch_=app.inputEpoch();pending_=int(cmd);portEXIT_CRITICAL(&mux_);return pc::ConnResult::Ok;
  }
  void view(pc::ConnView* out) override {if(!out)return;portENTER_CRITICAL(&mux_);*out=view_;portEXIT_CRITICAL(&mux_);}
  void tick(){
    if(!begun_)return;
    if(!booted_&&!bootPending.load()&&!app.maintenanceActive()){
      booted_=true;bool on=false;opt(&on);uint8_t peer[6]={};size_t n=0;
      {const uint8_t st=uint8_t(slotState(esp_ota_get_running_partition()));portENTER_CRITICAL(&mux_);view_.run_state=st;++view_.seq;portEXIT_CRITICAL(&mux_);}
      (void)peer;(void)n;const pcen::Credential* c=pairs_.normal();app.externalPaired(c&&c->paired);
      rfw_.refresh(); // metadata only (no full hash at boot): display; images become offerable after verify() at pairing
      arb.boot(on,keyPresent_,params());publish(); // default OFF never initializes the driver
    }
    int cmd;char text[64]={};size_t n;uint32_t ep,traceSeq;
    portENTER_CRITICAL(&mux_);cmd=pending_;pending_=0;n=textLen_;memcpy(text,text_,sizeof text);pcr::secure_zero(text_,sizeof text_);textLen_=0;ep=requestEpoch_;traceSeq=pairTracePending_;
    if(cmd)busy_=true;portEXIT_CRITICAL(&mux_);
    if(cmd){
      const pc::ConnCmd c=pc::ConnCmd(cmd);
      if(c==pc::ConnCmd::OtaCheck)pull();
      else if(c==pc::ConnCmd::SlotScan)slotScan(ep);
      else if(c==pc::ConnCmd::SlotSelect)slotSelect(text,n);
      else if(c==pc::ConnCmd::SetSsid||c==pc::ConnCmd::SetPsk||c==pc::ConnCmd::ClearWifi){
        if(!storeText(c,text,n,ep))result(pc::OtaPhase::ResultError,pc::OtaError::Flash);wifiView();
      }else if(c==pc::ConnCmd::RemoteEnable){pc::App::StorageReservation hold(app,ep);remoteError_=!hold;if(hold){if(keyPresent_)remoteError_=arb.enable(true,params())!=pc::ConnResult::Ok;else{remoteError_=!saveOptIn(true);if(!remoteError_)arb.boot(true,false,params());}}}
      else if(c==pc::ConnCmd::RemoteDisable){pc::App::StorageReservation hold(app,ep);remoteError_=!hold;if(hold){app.pairCancel();remoteError_=arb.disable()!=pc::ConnResult::Ok;}}
      else if(c==pc::ConnCmd::PairStart){remoteError_=false;const bool traceEpoch=ep!=app.inputEpoch();const uint32_t prep=app.pairPreparation();
        // PREPARING (App): no window is open yet.  The full check of the cached images runs below in bounded steps; the real
        // consent window opens only when that check is complete (App::pairReadyAt), so no window runs during the check.
        if(traceEpoch||!prep||active()||maintenance()){pc::pair_accept::owner(traceSeq,ep,traceEpoch?pc::pair_accept::NativeEpoch:!prep?pc::pair_accept::NativeWindow:active()?pc::pair_accept::NativeActive:pc::pair_accept::NativeMaintenance);app.pairCancel();}
        else {pc::pair_accept::owner(traceSeq,ep,pc::pair_accept::Accepted);preparing_=true;prepWindow_=prep;prepEpoch_=ep;prepStops_=app.stopRequests();prepTrace_=traceSeq;
          pc::rfw_trace::verifyBegin(millis());rfw_.prepareStart();}}
      else if(c==pc::ConnCmd::PairCancel){app.pairCancel();if(!PC_CORE_MINIMAL)arb.pairEnd(false);}
      busy_=false;publish();
    }
    pcr::secure_zero(text,sizeof text);
    if(preparing_){ // registration PREPARING: one bounded verification step per tick (at most one SD section of 512 bytes)
      const bool stop=app.pairPreparation()!=prepWindow_||app.inputEpoch()!=prepEpoch_||app.stopRequests()!=prepStops_||active()||maintenance()||dirty_;
      pc::rfw_trace::Image im[2]={{0,0,0,0},{0,0,0,0}}; // private diagnostic: the memoised result (no SD access)
      if(stop){rfw_.prepareAbort();preparing_=false;app.pairCancelAt(prepWindow_);pc::rfw_trace::verifyEnd(millis(),im[0],im[1]);publish();} // cancel / STOP / epoch: no window, memo cleared
      else if(rfw_.prepareStep()){preparing_=false;
        for(int i=0;i<rfw::PROFILE_COUNT&&i<2;++i){rfw::Meta k;if(cache_.known(i,&k)){im[i].ok=1;im[i].code=k.code;im[i].size=k.size;im[i].sha=(uint32_t(k.sha[0])<<24)|(uint32_t(k.sha[1])<<16)|(uint32_t(k.sha[2])<<8)|uint32_t(k.sha[3]);}}
        pc::rfw_trace::verifyEnd(millis(),im[0],im[1]);
        // READY: the real consent window opens now (its 60 s start now), then the receiver for it
        if(app.pairReadyAt(prepWindow_)&&(!pairAllowed()||arb.pairBegin(keyPresent_,params(),true)!=pc::ConnResult::Ok)){pc::pair_accept::owner(prepTrace_,prepEpoch_,pc::pair_accept::RadioRefused);remoteError_=true;app.pairCancelAt(prepWindow_);}
        publish();}
    }
    if(!fwHeld_&&app.externalUnpairRequested()){ // (deferred while a remote-firmware transfer owns the peer)
      pc::App::StorageReservation hold(app,app.inputEpoch());
      bool ok=false;if(hold){uint8_t empty[6]={};ok=(pairs_.normalCode()!=1||pairRecord_.store(empty,6))&&pairs_.unpair();if(ok){now_.unpair();arb.peerChanged(params());}}
      const pcen::Credential* current=pairs_.normal();app.externalPaired(current&&current->paired);remoteError_=!ok;publish();
    }
    enrollmentTick();pc::RemoteStatus rs;app.getRemote(&rs);
    // Legacy pairOpen() is itself an explicit user pairing request (Console/old UI), not a boot auto-pair.
    if(rs.window_open&&!arb.pairing()&&!app.maintenanceActive()&&!app.otaHoldActive()){if(!pairAllowed()||arb.pairBegin(keyPresent_,params(),true)!=pc::ConnResult::Ok)app.pairCancel();publish();}
    if(arb.pairing()&&!arb.closing()&&!rs.window_open&&(!PC_CORE_MINIMAL||!enrollmentOpen_)){pc::App::StorageReservation hold(app,app.inputEpoch());if(hold){arb.pairEnd(pairDone_);arb.credentials(keyPresent_,params());pairDone_=false;publish();}}
    fwTick();
    if(!fwHeld_&&!preparing_)sdEnd("idle");
    if(rx_&&controlReady_&&q_&&!otaOwned.load()&&!app.maintenanceActive()&&!app.otaHoldActive()){
      Input in;for(int k=0;k<8&&xQueueReceive(q_,&in,0)==pdTRUE;++k){
        if(uint32_t(millis()-in.at)>2500){pc::rfw_trace::stale();continue;}receiptSerial_=in.serial;r3::NowPacket reply;
        const bool replied=now_.receive(in.src,in.data,sizeof in.data,in.epoch,millis(),reply);
        const bool sent=replied&&esp_now_send(in.src,reply.b,sizeof reply.b)==ESP_OK;
        pc::rfw_trace::exchanged(replied,in.data[4]==r3::FwStart,replied&&reply.b[4]==r3::Offer,replied&&reply.b[4]==r3::Ack,replied?reply.b[6]:0u,sent,pairAllowedTrace_,millis());
      }
    }
  }
  // Shared-radio Hw. No association/scanning/pairing at boot unless explicitly persisted receiver opt-in.
  bool rxStart(const pcradio::RxParams& p) override {
    if(dirty_||!q_||!eq_||p.channel!=r3::CHANNEL)return false;
    controlReady_=keyPresent_&&counter.begin(false);if(!controlReady_&&!pairAllowed())return false;
    if(!radio.begin(true,"","",true)){dirty_=!radio.stop();return false;}
    if(esp_wifi_get_mac(WIFI_IF_STA,self_)!=ESP_OK||esp_now_init()!=ESP_OK){dirty_=!radio.stop();return false;}nowInit_=true;
    esp_now_peer_info_t broadcast={};memcpy(broadcast.peer_addr,pcen::BROADCAST,6);broadcast.channel=r3::CHANNEL;broadcast.ifidx=WIFI_IF_STA;broadcast.encrypt=false;
    bool ok=esp_now_add_peer(&broadcast)==ESP_OK;
    if(controlReady_)ok=ok&&installNormal();
    ok=ok&&esp_now_register_recv_cb(recv)==ESP_OK;
    if(!ok){rxStop();return false;}xQueueReset(q_);now_.begin(key_,self_,peer_,p.paired);enrollmentRx_=true;rx_=true;return true;
  }
  void rxStop() override {rx_=false;enrollmentRx_=false;controlReady_=false;if(nowInit_){esp_now_unregister_recv_cb();if(esp_now_deinit()!=ESP_OK)dirty_=true;nowInit_=false;}if(q_)xQueueReset(q_);if(eq_)xQueueReset(eq_);if(!radio.stop())dirty_=true;}
  bool saveOptIn(bool on) override {Preferences p;if(!p.begin("r3now",false))return false;bool ok=p.putBool("rxopt",on)==1;p.end();return ok;}
  // Portable pull Env: one TLS GET; no Arduino WiFi driver calls, no API capable of implicit reboot.
  bool wifiBegin(const char* ssid,const char* psk) override {return !dirty_&&radio.begin(true,ssid,psk);}
  int wifiPoll() override {return radio.ready()?1:radio.failed()?-1:0;}
  void wifiEnd() override {close();if(!radio.stop())dirty_=true;}
  int open(const char* host,const char* path,uint32_t from) override {
    pcota::ScopedOtaWork cooperation;
    if(dirty_||!pcota::hostAllowed(host))return pcota::kOpenIo;
#if defined(PC_BENCH_PRIVATE_FEED) && PC_BENCH_PRIVATE_FEED
    const IPAddress ip(192,0,2,1);   // private bench TEST image only (bench address withheld: RFC 5737 placeholder)
    if(cancelled())return pcota::kOpenIo;
    tls_.setTimeout(5);tls_.setHandshakeTimeout(30);
    if(!tls_.connect(ip,8443,host,kBenchOtaRoot,nullptr,nullptr))return pcota::kOpenTls;
#else
    IPAddress ip;if(!resolve4(host,ip))return pcota::kOpenDns;
    if(cancelled())return pcota::kOpenIo;
    tls_.setCACertBundle(kOtaRootBundle);tls_.setTimeout(5);tls_.setHandshakeTimeout(30);  // 5 s connect: lwIP first SYN retransmit is at 3 s
    // Supply the ORIGINAL hostname as well as resolved IP: mandatory SNI + mbedtls_ssl_set_hostname verification.
    if(!tls_.connect(ip,443,host,nullptr,nullptr,nullptr))return pcota::kOpenTls;
#endif
    const char* a="GET ";const char* b=" HTTP/1.1\r\nHost: ";
    const char* z="\r\nUser-Agent: PC-R3-OTA\r\nAccept: application/octet-stream\r\nAccept-Encoding: identity\r\nConnection: close\r\n\r\n";
    char rg[40]="";if(from)snprintf(rg,sizeof rg,"\r\nRange: bytes=%u-",unsigned(from));   // 121p resume only
    // openio-repair: rg is written ONLY when from>0. A zero-length WiFiClientSecure write never returns >0 (mbedtls_ssl_write(len 0) = 0),
    // so send_ssl_data loops until socket_timeout and returns -1, and write() then stop()s the client: the next print fails (kOpenIo).
    if(tls_.print(a)!=strlen(a)||tls_.print(path)!=strlen(path)||tls_.print(b)!=strlen(b)||tls_.print(host)!=strlen(host)||(from&&tls_.print(rg)!=strlen(rg))||tls_.print(z)!=strlen(z))return pcota::kOpenIo;
    return pcota::kOpenOk;
  }
  int read(uint8_t* b,size_t cap) override {pcota::ScopedOtaWork cooperation;int a=tls_.available();if(a>0)return tls_.read(b,cap<size_t(a)?cap:size_t(a));return tls_.connected()?0:pcota::kReadEof;}
  void close() override {pcota::ScopedOtaWork cooperation;tls_.stop();}
  uint32_t now() override {return millis();}
  void idle() override {nativeQualification.beat(pc::NativeQualification::Radio,millis());vTaskDelay(pdMS_TO_TICKS(5));}
  bool cancelled() override {return cancel_.load()||app.stopRequests()!=stops_.load()||bootPending.load();}
  void progress(pc::OtaPhase phase,uint8_t pct) override {nativeQualification.beat(pc::NativeQualification::Radio,millis());portENTER_CRITICAL(&mux_);view_.ota=phase;view_.ota_pct=pct;view_.ota_err=pc::OtaError::None;++view_.seq;portEXIT_CRITICAL(&mux_);}
  bool verify(const uint8_t pub[65],const uint8_t* msg,size_t n,const uint8_t sig[64]) override {
    pcota::ScopedOtaWork cooperation;
    mbedtls_ecp_group g;mbedtls_ecp_group_init(&g);mbedtls_ecp_point q;mbedtls_ecp_point_init(&q);mbedtls_mpi r,s;mbedtls_mpi_init(&r);mbedtls_mpi_init(&s);
    uint8_t hash[32];mbedtls_sha256_ret(msg,n,hash,0);
    bool ok=mbedtls_ecp_group_load(&g,MBEDTLS_ECP_DP_SECP256R1)==0&&mbedtls_ecp_point_read_binary(&g,&q,pub,65)==0&&mbedtls_ecp_check_pubkey(&g,&q)==0&&
      mbedtls_mpi_read_binary(&r,sig,32)==0&&mbedtls_mpi_read_binary(&s,sig+32,32)==0&&mbedtls_ecdsa_verify(&g,hash,32,&q,&r,&s)==0;
    mbedtls_mpi_free(&r);mbedtls_mpi_free(&s);mbedtls_ecp_point_free(&q);mbedtls_ecp_group_free(&g);return ok;
  }
  // r3 NowMain authenticates the known peer, challenge lease, replay high-water (durable; RAM only while a run owns the output:
  // a STOP, or a Program lifecycle START) and epoch. active() sets the Offer's STOP bit and gates pairing and the remote-image offer.
  // Frames are not processed during maintenance / OTA hold / boot verification (output inhibited; a native STOP cancels a transfer).
  uint32_t epoch() override {return app.inputEpoch();}
  bool active() override {pc::Snapshot s;app.getSnapshot(&s);return app.controlActive()||s.pend_kind!=0;}
  bool maintenance() override {return app.maintenanceActive()||app.otaHoldActive()||bootPending.load();}
  bool pairAllowed() override {pc::RemoteStatus r;app.getRemote(&r);
    if(!r.window_open){pairAllowedTrace_=pc::pair_accept::NativeWindow;return false;}
    if(active()){pairAllowedTrace_=pc::pair_accept::NativeActive;return false;}
    if(maintenance()){pairAllowedTrace_=pc::pair_accept::NativeMaintenance;return false;}
    pairAllowedTrace_=0;return true;}
  uint32_t pairWindow() override {pc::RemoteStatus r;app.getRemote(&r);return r.window_open?r.window_generation:0;}
  bool pairCommit() override {return pairCommitAt(pairWindow());}
  bool pairCommitAt(uint32_t window) override {
    if(!window||window!=pairWindow()||!pairAllowed())return false;
    if(PC_CORE_MINIMAL&&!app.admitPairCommit(window))return false;
    const bool committed=!(pairs_.normalCode()==1&&!pairRecord_.store(peer_,6))&&pairs_.pairCurrent();
    if(PC_CORE_MINIMAL){if(!app.finishPairCommit(window,committed))return false;}
    else if(!committed||!app.externalPaired(true,window))return false;
    pairDone_=true;arb.peerChanged(params());return true;
  }
  void stop() override {app.stop(pc::StopReason::Remote);}   // authenticated remote STOP (NowMain: Stop frame / Press while active)
  bool press(uint32_t ep) override {return !enrollmentOpen_&&app.externalPressAt(ep,true,receiptSerial_);}
  // Program lifecycle press while that run owns the output (no flash there: NowMain keeps the counter in RAM): aligned / re-prepared
  // = its Start; natural-end hold = the GUI completion acknowledgement only (App::lifecycleStart_locked)
  bool lifecycleReady(uint32_t ep) override {return !enrollmentOpen_&&app.remoteLifecycleReadyAt(ep,receiptSerial_);}
  bool lifecycleStart(uint32_t ep) override {return !enrollmentOpen_&&app.remoteLifecycleStartAt(ep,receiptSerial_);}
  void random(uint8_t* b,size_t n) override {esp_fill_random(b,n);}
  bool storageEnter(uint32_t ep) override {return app.storageEnter(ep);}
  void storageExit() override {app.storageExit();}
  // ---- BASE-CACHED REMOTE OTA hooks of NowMain (radio task)
  void learned(const uint8_t cap[20]) override {rfw_.learned(cap);
    rfw::Cap c;const bool parsed=rfw::capParse(cap,&c);pc::rfw_trace::learned(parsed,parsed&&rfw::capOtaCapable(c),c.profile,c.code);} // private diagnostic of the RCAP block (no decision)
  bool fwAvailable(const uint8_t cap[20]) override {
    if(PC_CORE_MINIMAL&&!PC_CORE_REMOTE)return false; // memoised verification only: no SD I/O here
    const bool ok=!dirty_&&rfw_.available(cap);
    rfw::Cap c;rfw::Meta k;int i=-1; // private diagnostic: which operand of that decision is missing (same order as rfw::BaseService::offerFor)
    pc::rfw_trace::available(ok,dirty_?pc::rfw_trace::Dirty:rfw_.active()?pc::rfw_trace::Sending:!rfw::capParse(cap,&c)?pc::rfw_trace::CapInvalid:!rfw::capOtaCapable(c)?pc::rfw_trace::CapNoReceiver:
      (i=rfw::profileIndex(c.profile))<0?pc::rfw_trace::ProfileUnknown:!cache_.known(i,&k)?pc::rfw_trace::NotVerified:k.code<=c.code?pc::rfw_trace::NotNewer:pc::rfw_trace::Offerable);
    return ok;}
  bool fwBegin(uint64_t session,const uint8_t cap[20]) override {
    if(PC_CORE_MINIMAL&&!PC_CORE_REMOTE)return false;
    // Paired already. The transfer takes the SAME motor-safe hold as OtaCheck, then keeps the receiver past the window.
    if(dirty_||fwHeld_||!rx_.load()||!app.remoteFwEnter(app.inputEpoch())){pc::rfw_trace::began(pc::rfw_trace::HoldRefused);return false;}
    if(!arb.fwHold()){app.otaHoldExit();pc::rfw_trace::began(pc::rfw_trace::RadioHoldRefused);return false;}
    if(!rfw_.begin(key_,self_,peer_,session,cap,millis())){arb.fwEnd();app.otaHoldExit();pc::rfw_trace::began(pc::rfw_trace::ServerRefused);return false;}
    fwHeld_=true;fwDoneAt_=0;cancel_=false;fwStops_=app.stopRequests();xQueueReset(fq_);fwRx_=true;publish();
    pc::rfw_trace::began(pc::rfw_trace::Armed);return true;
  }
  bool fwBusy() const {return fwHeld_;}
  bool prepBusy() const {return preparing_;}
  void fwTick(){
    if(!fwHeld_)return;
    FwInput in;
    for(int k=0;k<4&&xQueueReceive(fq_,&in,0)==pdTRUE;++k){
      rfw::FwPacket reply;if(rfw_.frame(in.data,sizeof in.data,in.src,millis(),reply))esp_now_send(in.src,reply.b,sizeof reply.b);
    }
    // UI cancel, a physical/remote STOP, boot verification or a radio fault end the session; the remote keeps its image.
    const bool cancel=cancel_.load()||app.stopRequests()!=fwStops_||bootPending.load()||dirty_;
    const uint8_t pct=rfw_.server().pct();rfw_.tick(millis(),cancel);
    if(rfw_.finished()&&!fwDoneAt_){fwDoneAt_=millis()|1u;publish();}
    else if(rfw_.active()&&pct!=rfw_.server().pct())publish();
    if(fwDoneAt_&&uint32_t(millis()-fwDoneAt_)>=kFwLingerMs){
      { // the deferred window close may persist the receiver opt-in: NVS only under the storage reservation (retry next tick)
        pc::App::StorageReservation hold(app,app.inputEpoch());if(!hold)return;
        fwRx_=false;xQueueReset(fq_);rfw_.reset();fwHeld_=false;fwDoneAt_=0;
        arb.fwEnd(); // temporary receiver OFF, or the paired / opted-in receiver stays
      }
      sdEnd("transfer"); // card back to the logger BEFORE the OTA hold ends (its writer resumes on hold exit)
      if(!dirty_)app.otaHoldExit(); // released only after the radio state is final (as pull() does)
      publish();
    }
  }
  bool counterInit(){
    portENTER_CRITICAL(&mux_);bool refuse=rx_.load()||busy_.load()||pending_;if(!refuse)busy_=true;portEXIT_CRITICAL(&mux_);
    if(refuse)return false;bool ok=false;
    if(!otaOwned&&!bootPending&&!app.maintenanceActive()&&!nv_.exists("rxa")&&!nv_.exists("rxb")){pc::App::StorageReservation hold(app,app.inputEpoch());r3::Counters legacy(nv_,"rx");ok=hold&&legacy.begin(true);}
    busy_=false;return ok;
  }
  bool pauseMaintenance(){if(busy_||dirty_)return false;return arb.otaBegin();}
  void endMaintenance(){arb.otaEnd(false);publish();}
};
Connection* Connection::instance_=nullptr;
// ESP32's statically-addressable DRAM segment is smaller than the complete 8-bit heap.
// One checked fixed-size allocation avoids overflowing .dram0.bss with Runner's ~10KiB buffers.
// No socket/radio/NVS is initialized by its constructor; allocation failure leaves NoPort, not a dereference.
static Connection* connection=nullptr;
static bool connectionBegin(){connection=new (std::nothrow) Connection;if(!connection)return false;if(connection->begin())return true;delete connection;connection=nullptr;return false;}
static void connectionTick(){if(connection)connection->tick();}
// A remote-firmware transfer is stop-and-wait (one 176-byte chunk per request): poll at 1 tick, not 10 ms, while it runs.
static bool connectionFast(){return connection&&(connection->fwBusy()||connection->prepBusy());} // also one step per tick while a registration is prepared
static bool connectionCounterInit(){return connection&&connection->counterInit();}
}
