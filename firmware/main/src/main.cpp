// Native firmware entrypoint. Hardware mutation is only performed after this firmware is flashed
// by the owner. Boot remains detached; opening UI, loading files and BLE pairing cannot start it.
#include <Arduino.h>
#include <LovyanGFX.hpp>
#include "pc_types.h"
#if !PC_CORE_MINIMAL || defined(PC_USE_BLE)
#error "Shipped core-minimal firmware supports only PC_CORE_MINIMAL=1 without BLE; legacy profiles remain in the original tree."
#endif
#include "ota_boot_guard.h"
#include <Wire.h>
#if !PC_CORE_MINIMAL
#include <SPI.h>
#include <SD.h>
#include <sys/stat.h>
#include <errno.h>
#endif
#include <Preferences.h> // legacy Touch and r3 credential consumers still require this declaration
#include <nvs.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_heap_caps.h>
#include <new>
#include <math.h>
#include <atomic>
#if !PC_CORE_MINIMAL || PC_CORE_CONNECTION
#include "pc_pair_accept.h"
#include "pc_rfw_trace.h"
#endif
#include "driver/ledc.h"
#include "hal/gpio_hal.h"
#include "soc/gpio_sig_map.h"
#include "soc/gpio_struct.h"
#include "soc/ledc_struct.h"
#include "soc/io_mux_reg.h"
#include "soc/gpio_periph.h"
#include "soc/timer_group_struct.h"
#include "driver/timer.h"
#include "esp_attr.h"
#include "esp_intr_alloc.h"
#include "board_profile.h"
#include "pc_app.h"
#include "pc_console.h"
#include "pc_cutoff.h"
#include "pc_bmp280.h"
#include "pc_ui.h"
#include "touch_emulation.h"
#include "pc_touch_store.h"
#include "pc_touch_map.h"
#include "native_qualification.h"

#include "product_version.h"
#if defined(PC_BENCH_PRIVATE_FEED) && PC_BENCH_PRIVATE_FEED
#if !PC_CORE_CONNECTION || !defined(PANEL_ST7789) || !defined(PC_PRODUCT_TEST_LABEL)
#error "the private LAN feed is for the separately labelled bench TEST image only"
#endif
#endif
static_assert(sizeof(PC_PRODUCT_VERSION)<=24,"version label must fit the 23-char manifest/ConnView fields");
static const char kVersion[]=PC_PRODUCT_VERSION;
#if defined(PC_BENCH_PRIVATE_FEED) && PC_BENCH_PRIVATE_FEED
static const char kProductVersionBinding[]="PC-TEST-ONLY-OTA-PREDECESSOR:" PC_PRODUCT_VERSION;   // never a release asset
#else
static const char kProductVersionBinding[]="PC-PRODUCT-VERSION:" PC_PRODUCT_VERSION;
#endif
#if defined(PC_SUPERVISED_SIMPLE_TUNE_BENCH)
#if PC_SUPERVISED_SIMPLE_TUNE_BENCH != 1 || !defined(PANEL_ST7789) || !PC_CORE_MINIMAL
#error "Simple Tune opt-in is for the supervised cyd_st7789 Core bench build only"
#endif
static constexpr bool kSupervisedSimpleTuneBench = true;
static const char kSimpleTuneBenchBinding[]="PC-BENCH:CYD-ST7789-SIMPLE-TUNE-PLACE-PI-NEUTRAL-NOLOCK-LOWCONF-PID-LT3000";
#endif

class Mutex : public pc::Lock {
  SemaphoreHandle_t m_=nullptr;
 public:
  void begin(){m_=xSemaphoreCreateMutex(); configASSERT(m_);}
  void lock() override {if(m_)xSemaphoreTake(m_,portMAX_DELAY);}
  bool tryLock() override {return !m_ || xSemaphoreTake(m_,0)==pdTRUE;}
  void unlock() override {if(m_)xSemaphoreGive(m_);}
};
static Mutex stateMutex,linkMutex,i2cMutex,touchEmulationMutex;

#include "servo_hal.h"
static Servo servo;

class PrefStore : public pc::KvStore, public pcr::Storage {
  char ns_[16] = {};
  bool ready_ = false;
  bool open(nvs_handle_t* h) { return ready_ && nvs_open(ns_, NVS_READWRITE, h) == ESP_OK; }
 public:
  void begin(const char* ns){
    ready_ = false;
    if(!ns || !*ns || strlen(ns)>=sizeof(ns_))return;
    strcpy(ns_,ns);
    nvs_handle_t h;
    if(nvs_open(ns_,NVS_READWRITE,&h)==ESP_OK){nvs_close(h);ready_=true;}
  }
  bool read(const char* key,uint8_t* buf,size_t cap,size_t*len) override {
    if(!len)return false;
    nvs_handle_t h;if(!open(&h))return false;
    size_t n=0;esp_err_t e=nvs_get_blob(h,key,nullptr,&n);
    // Only documented NOT_FOUND means absent. All other errors preserve the
    // caller's sentinel; oversize/read errors preserve the observed length.
    if(e==ESP_ERR_NVS_NOT_FOUND){*len=0;nvs_close(h);return false;}
    if(e!=ESP_OK){nvs_close(h);return false;}
    // An existing empty/corrupt blob is not a missing journal.
    if(n==0){nvs_close(h);return false;}
    *len=n;
    if(n>cap || !buf){nvs_close(h);return false;}
    size_t got=n;e=nvs_get_blob(h,key,buf,&got);nvs_close(h);
    return e==ESP_OK && got==n;
  }
  bool write(const char* key,const uint8_t*buf,size_t n) override {
    if(!buf || !n)return false;
    nvs_handle_t h;if(!open(&h))return false;
    esp_err_t e=nvs_set_blob(h,key,buf,n);
    if(e==ESP_OK)e=nvs_commit(h);
    nvs_close(h);return e==ESP_OK;
  }
  bool erase(const char*key) override {
    nvs_handle_t h;if(!open(&h))return false;
    esp_err_t e=nvs_erase_key(h,key);
    const bool absent=e==ESP_ERR_NVS_NOT_FOUND;
    if(e==ESP_OK)e=nvs_commit(h);
    // No lossy isKey precheck. Close releases this handle, not its effects:
    // Matching IDF 4.4.7 source writes eagerly and may fail after mutation.
    // Preservation/recovery belongs to the caller's journal, not close().
    nvs_close(h);return absent || e==ESP_OK;
  }
  bool remove(const char*key) override {return erase(key);}
};
static PrefStore settingKv,touchKv;
static pc::SettingsStore settingStore(settingKv);

#if PC_CORE_MINIMAL
// ProgramStore remains structurally present; the core image never opens the card.
class SdFs : public pc::Fs {
 public:
  bool present() override {return false;}
  bool exists(const char*) override {return false;}
  bool readAll(const char*,uint8_t*,size_t,size_t* n) override {if(n)*n=0;return false;}
  bool writeAll(const char*,const uint8_t*,size_t) override {return false;}
  bool rename(const char*,const char*) override {return false;}
  bool remove(const char*) override {return false;}
  bool mkdir(const char*) override {return false;}
  int list(const char*,int,pc::FsEntry*,int,int* n) override {if(n)*n=0;return -1;}
  uint64_t freeBytes() override {return 0;}
};
#else
class SdFs : public pc::Fs {
  bool mounted_=false;
  static const char* mountPath(){return "/sd";}
 public:
  void begin(){static SPIClass sdspi(VSPI);sdspi.begin(board::sd_sck,board::sd_miso,board::sd_mosi,board::sd_cs);mounted_=SD.begin(board::sd_cs,sdspi,10000000,mountPath());}
  bool present() override {return mounted_ && SD.cardType()!=CARD_NONE;}
  bool exists(const char*p) override {return present()&&SD.exists(p);}
  pc::FsState probe(const char*p,uint32_t*bytes=nullptr) override {
    if(bytes)*bytes=0;
    const int saved=errno;
    auto done=[saved](pc::FsState state){errno=saved;return state;};
    // This status extension serves only the flat /pcfw cache namespace. Bind its
    // logical paths to the SAME explicit VFS mount used by SD.begin, not cwd.
    if(!present()||!p||strncmp(p,"/pcfw/",6)||!p[6]||strchr(p+6,'/')||strchr(p+6,'\\')||strstr(p+6,".."))return done(pc::FsState::Unknown);
    char full[128];const int n=snprintf(full,sizeof full,"%s%s",mountPath(),p);
    if(n<0||size_t(n)>=sizeof full)return done(pc::FsState::Unknown);
    struct stat root,st;errno=0;
    if(::stat(mountPath(),&root)!=0||!S_ISDIR(root.st_mode))return done(pc::FsState::Unknown);
    errno=0;const int rc=::stat(full,&st),error=errno;
    if(!rc){
      if(!S_ISREG(st.st_mode)||uint64_t(st.st_size)>UINT32_MAX)return done(pc::FsState::Unknown);
      if(bytes)*bytes=uint32_t(st.st_size);
      return done(pc::FsState::Present);
    }
    // IDF4.4.7 FatFS stat maps DISK_ERR/NOT_READY to EIO/ENODEV, but
    // VFS itself also returns ENOENT for a missing mount. Recheck that root.
    if(error!=ENOENT)return done(pc::FsState::Unknown);
    errno=0;
    return done(::stat(mountPath(),&root)==0&&S_ISDIR(root.st_mode)?pc::FsState::Absent:pc::FsState::Unknown);
  }
  bool readAll(const char*p,uint8_t*b,size_t cap,size_t*len) override {
    *len=0;if(!present())return false;File f=SD.open(p,FILE_READ);if(!f||f.isDirectory())return false;
    const size_t n=f.size();if(n>cap){f.close();return false;}size_t r=f.read(b,n);f.close();*len=r;return r==n;
  }
  bool writeAll(const char*p,const uint8_t*b,size_t n) override {
    if(!present())return false;File f=SD.open(p,"w");if(!f)return false;size_t w=f.write(b,n);f.flush();bool ok=w==n && !f.getWriteError();f.close();return ok;
  }
  // Remote-firmware cache streaming (/pcfw): append chunk, read exact window, regular-file size. Large-file SD streaming is a
  // device qualification item (only small program files were exercised before).
  bool append(const char*p,const uint8_t*b,size_t n) override {
    if(!present())return false;File f=SD.open(p,FILE_APPEND);if(!f||f.isDirectory())return false;size_t w=f.write(b,n);f.flush();bool ok=w==n&&!f.getWriteError();f.close();return ok;
  }
  bool readAt(const char*p,uint32_t off,uint8_t*b,size_t n) override {
    if(!present())return false;File f=SD.open(p,FILE_READ);if(!f||f.isDirectory())return false;
    bool ok=uint64_t(off)+n<=uint64_t(f.size())&&f.seek(off);size_t r=ok?f.read(b,n):0;f.close();return ok&&r==n;
  }
  bool size(const char*p,uint32_t*out) override {
    if(out)*out=0;if(!present())return false;File f=SD.open(p,FILE_READ);if(!f||f.isDirectory())return false;const size_t n=f.size();f.close();if(out)*out=uint32_t(n);return true;
  }
  bool rename(const char*a,const char*b) override {return present()&&SD.rename(a,b);}
  bool remove(const char*p) override {return present()&&(!SD.exists(p)||SD.remove(p));}
  bool mkdir(const char*p) override {return present()&&(SD.exists(p)||SD.mkdir(p));}
  uint64_t freeBytes() override {return present()?SD.totalBytes()-SD.usedBytes():0;}
  int list(const char*p,int off,pc::FsEntry*out,int max,int*total) override {
    *total=0;if(!present())return -1;File d=SD.open(p);if(!d||!d.isDirectory())return 0;int n=0;
    while(true){File f=d.openNextFile();if(!f)break;int ix=(*total)++;if(ix>=off&&n<max){const char*nm=f.name();const char*base=strrchr(nm,'/');if(base)nm=base+1;strncpy(out[n].name,nm,sizeof(out[n].name)-1);out[n].name[sizeof(out[n].name)-1]=0;out[n].is_dir=f.isDirectory();out[n].size=f.size();++n;}f.close();}d.close();return n;
  }
};
#endif
static SdFs sdFs;
static pc::ProgramStore programs(sdFs);

static uint32_t clockFn(void*){return millis();}
static uint32_t microclockFn(void*){return micros();}
static pc::NativeQualification nativeQualification;
static pc::App::Config makeConfig(){pc::App::Config c;c.output_enabled=PC_OUTPUT_ENABLED;c.state_lock=&stateMutex;c.link_lock=&linkMutex;c.clock=clockFn;c.microclock=microclockFn;c.pump_remote_in_tick=false;
#if PC_CORE_CONNECTION || (!PC_CORE_MINIMAL && !defined(PC_USE_BLE))
 c.external_remote=true; // R322: opt-in native ESP-NOW owner, not the ordinary BLE link
#endif
 return c;}
// No ordinary remote object: the native opt-in receiver calls App's epoch/lease-qualified external path.
static pc::App app(servo,settingStore,programs,nullptr,makeConfig());

class Bus : public pc::I2cBus {
 public:
  bool write(uint8_t a,const uint8_t*b,size_t n,bool stop) override {i2cMutex.lock();Wire.beginTransmission(a);Wire.write(b,n);bool ok=Wire.endTransmission(stop)==0;i2cMutex.unlock();return ok;}
  bool read(uint8_t a,uint8_t*b,size_t n) override {i2cMutex.lock();size_t r=Wire.requestFrom(a,(uint8_t)n);for(size_t i=0;i<r&&i<n;++i)b[i]=Wire.read();i2cMutex.unlock();return r==n;}
  bool writeRead(uint8_t a,const uint8_t*w,size_t wn,uint8_t*r,size_t rn) override {i2cMutex.lock();Wire.beginTransmission(a);Wire.write(w,wn);bool ok=Wire.endTransmission(false)==0;if(ok){size_t n=Wire.requestFrom(a,(uint8_t)rn);ok=n==rn;for(size_t i=0;i<n&&i<rn;++i)r[i]=Wire.read();}i2cMutex.unlock();return ok;}
};
static Bus bus;

class Panel : public lgfx::LGFX_Device {
  lgfx::Bus_SPI bus_;
#if defined(PANEL_ILI9341)
  lgfx::Panel_ILI9341 panel_;
#else
  lgfx::Panel_ST7789 panel_;
#endif
 public:
  Panel(){auto b=bus_.config();b.spi_host=SPI2_HOST;b.spi_mode=0;b.freq_write=40000000;b.freq_read=16000000;b.spi_3wire=false;b.use_lock=true;b.pin_sclk=board::tft_sck;b.pin_mosi=board::tft_mosi;b.pin_miso=board::tft_miso;b.pin_dc=board::tft_dc;bus_.config(b);panel_.setBus(&bus_);
    auto p=panel_.config();p.pin_cs=board::tft_cs;p.pin_rst=-1;p.pin_busy=-1;p.panel_width=240;p.panel_height=320;p.offset_x=0;p.offset_y=0;p.offset_rotation=0;p.readable=true;
#if defined(PANEL_ST7789)
    // Actual LVGL ST7789 reference: INVON produced complementary colors.
    // LovyanGFX 1.2.32 setInvert(false) XORs this flag: false selects INVOFF.
    p.invert=false;p.rgb_order=true; // MADCTL RGB bit clear, matching TFT_eSPI TFT_RGB.
#else
    // Actual board shows complementary colors with false (red STOP becomes cyan).
    // GPIO21 backlight is physically separated and remains servo-only.
    p.invert=true;
    p.rgb_order=false;
#endif
    p.dlen_16bit=false;p.bus_shared=false;panel_.config(p);setPanel(&panel_);}
};
static Panel lcd;
class Render : public pc::Renderer {
 public:
  int width()const override{return 320;}int height()const override{return 240;}
  void beginDraw()override{lcd.startWrite();}void endDraw()override{lcd.endWrite();}
  void fillRect(int x,int y,int w,int h,uint16_t c)override{lcd.fillRect(x,y,w,h,c);}
  void blit(int x,int y,int w,int h,const uint16_t*b)override{lcd.pushImage(x,y,w,h,b);}
};
static Render renderer;

// Dedicated bit-banged XPT2046 avoids reconfiguring TFT/SD hardware SPI buses with different pins.
class Touch {
  // Uncalibrated default: panel-orientation map of pc_touch_map.h (a stored record / legacy blob replaces it in begin()/loadRecord()).
  float m_[6]={pc::kTouchDefaultMap[0],pc::kTouchDefaultMap[1],pc::kTouchDefaultMap[2],pc::kTouchDefaultMap[3],pc::kTouchDefaultMap[4],pc::kTouchDefaultMap[5]};
  Preferences prefs_;
  pc::TouchStore store_{touchKv};
  pc::TouchRecord record_;
  uint16_t threshold_=240;
  uint8_t map_source_=0; // R22J159 provenance of m_: 0 default, 1 legacy "affine", 2 TouchStore record
  pc::TouchDiag diag_;   // R22J159 passive raw evidence (stopped-only qual touch); never changes admission, mapping or calibration
  portMUX_TYPE mux_=portMUX_INITIALIZER_UNLOCKED;
  uint16_t transfer(uint8_t cmd){
    digitalWrite(board::tp_cs,LOW);
    for(int bit=7;bit>=0;--bit){digitalWrite(board::tp_mosi,(cmd>>bit)&1);digitalWrite(board::tp_sck,HIGH);digitalWrite(board::tp_sck,LOW);}
    uint16_t v=0;for(int bit=0;bit<16;++bit){digitalWrite(board::tp_sck,HIGH);v=(v<<1)|(digitalRead(board::tp_miso)?1:0);digitalWrite(board::tp_sck,LOW);}
    digitalWrite(board::tp_cs,HIGH);return (v>>3)&4095;
  }
 public:
  void begin(){pinMode(board::tp_cs,OUTPUT);digitalWrite(board::tp_cs,HIGH);pinMode(board::tp_sck,OUTPUT);pinMode(board::tp_mosi,OUTPUT);pinMode(board::tp_miso,INPUT);pinMode(board::tp_irq,INPUT);prefs_.begin("pctouch",false);if(prefs_.getBytesLength("affine")==sizeof(m_)){float tmp[6];prefs_.getBytes("affine",tmp,sizeof(tmp));bool ok=true;for(int i=0;i<6;i++)if(!isfinite(tmp[i])||fabsf(tmp[i])>(i==2||i==5?10000.0f:2.0f))ok=false;float det=tmp[0]*tmp[4]-tmp[1]*tmp[3];if(fabsf(det)<0.00001f)ok=false;if(ok){memcpy(m_,tmp,sizeof(m_));map_source_=1;}}}
  void loadRecord(){pc::TouchRecord r;if(store_.load(&r)){memcpy(m_,r.m,sizeof(m_));threshold_=r.threshold;record_=r;map_source_=2;}}
  bool save(const float*m,uint16_t threshold=240,uint32_t epoch=app.inputEpoch()){
    if(!pc::validTouchMap(m)||threshold<240||threshold>1800)return false;
    pc::App::StorageReservation hold(app,epoch);if(!hold)return false;
    pc::TouchRecord prior=record_;portENTER_CRITICAL(&mux_);memcpy(prior.m,m_,sizeof(m_));prior.threshold=threshold_;portEXIT_CRITICAL(&mux_);
    pc::TouchRecord r=record_;memcpy(r.m,m,sizeof(m_));r.threshold=threshold;
    auto permit=[](void* p)->bool{return app.inputEpoch()==*static_cast<uint32_t*>(p);};
    if(!store_.save(&r,permit,&epoch,&prior))return false;
    portENTER_CRITICAL(&mux_);memcpy(m_,m,sizeof(m_));threshold_=threshold;record_=r;map_source_=2;portEXIT_CRITICAL(&mux_);return true;
  }
  // R22J159: the input task records each acquired sample; the console copies under the same mux and formats outside it.
  void observe(const pc::TouchEvent& e,uint32_t us,bool queued){portENTER_CRITICAL(&mux_);diag_.sample(e.raw,e.raw_threshold,e.x,e.y,e.t_ms,us,queued);portEXIT_CRITICAL(&mux_);}
  bool diagPage(char* out,size_t cap){
    float m[6];uint16_t threshold;uint8_t source;uint32_t generation;portENTER_CRITICAL(&mux_);pc::TouchDiag d=diag_;memcpy(m,m_,sizeof(m));threshold=threshold_;source=map_source_;generation=record_.generation;portEXIT_CRITICAL(&mux_);
    return d.page(source,generation,threshold,m,out,cap);
  }
  bool sample(pc::TouchEvent*e){
    pc::RawTouch raw;raw.irq_low=digitalRead(board::tp_irq)==LOW;
    raw.z1=transfer(0xB0);raw.z2=transfer(0xC0);
    raw.x=transfer(0xD0);raw.y=transfer(0x90);raw.valid=true;
    float m[6];uint16_t threshold;portENTER_CRITICAL(&mux_);memcpy(m,m_,sizeof(m));threshold=threshold_;portEXIT_CRITICAL(&mux_);
    e->raw=raw;e->raw_threshold=threshold;e->raw_x=raw.x;e->raw_y=raw.y;
    pc::touchMapToScreen(m,raw.x,raw.y,&e->x,&e->y);   // same rounding/clamp as before, one shared production function
    return pc::rawContact(raw);
  }
};
static Touch touch;
class Hooks : public pc::UiHooks {void saveTouchCal(const float*m)override{touch.save(m);}bool saveTouchCalChecked(const float*m)override{return touch.save(m);}
 bool saveTouchRecord(const float*m,uint16_t t)override{return touch.save(m,t);}
 bool saveTouchRecordAt(const float*m,uint16_t t,uint32_t epoch)override{return touch.save(m,t,epoch);}};
static Hooks hooks;
static pc::Ui* ui=nullptr; // checked one-time allocation before tasks, not a reduced widget/buffer cap
static QueueHandle_t touchQ;
static pc::TargetTouchQueue targetTouchQueue(&touchQ);
static pc::TouchEmulation touchEmulation(app,touchEmulationMutex,targetTouchQueue);

static std::atomic<int> lastRx(-1),lastRy(-1),lastX(-1),lastY(-1),screenId(0);
#if PC_CORE_MINIMAL
// Retain dual-slot boot rollback guard without restoring OTA/Wi-Fi/BLE service:
// initArduino() would otherwise accept a PENDING_VERIFY slot before setup(), servo.begin(),
// checked Ui allocation, and nativeQualification.required(false, false).
extern "C" bool verifyRollbackLater(){return pcboot::defer();}
static std::atomic<uint32_t> bootControlBeat(0);
static bool bootVerifyPending=false,bootHoldActive=false;
static uint32_t bootHealthAt=0;
static void bootHealthBegin(){
  const esp_partition_t* r=esp_ota_get_running_partition();
  esp_ota_img_states_t state;
  if(r&&esp_ota_get_state_partition(r,&state)==ESP_OK&&state==ESP_OTA_IMG_PENDING_VERIFY){
    bootVerifyPending=true;
    bootHoldActive=app.maintenanceEnter();
    bootHealthAt=millis();
  }
}
static void bootHealthTick(){
  if(!bootVerifyPending)return;
  if(!bootHoldActive){
    if(!app.maintenanceEnter())return;
    bootHoldActive=true;
    bootHealthAt=millis();
  }
  pc::Snapshot s;app.getSnapshot(&s);
  const uint32_t beat=bootControlBeat.load(),now=millis();
  if(pcboot::ready()&&servo.nativeReady()&&nativeQualification.required(false,PC_CORE_CONNECTION)&&
     uint32_t(now-bootHealthAt)>=pcboot::HEALTH_MIN_MS&&
     int32_t(beat-bootHealthAt)>0&&uint32_t(now-beat)<pcboot::CONTROL_FRESH_MS&&
     !s.servo_attached&&s.state!=pc::RunState::Run&&s.state!=pc::RunState::Jog&&s.state!=pc::RunState::Cal){
    esp_err_t result=esp_ota_mark_app_valid_cancel_rollback();
    Serial.printf("{\"ota_boot_health_confirm\":%d,\"sensors_calibration_acceptance\":false}\n",int(result));
    if(result==ESP_OK){pcboot::confirmed();bootVerifyPending=false;bootHoldActive=false;app.maintenanceExit();}
    else pcboot::rollback();
  }
}
#if PC_CORE_CONNECTION
#include "r3_native.h"
extern "C" const uint32_t pc_allocation_sizes[]={sizeof(pc::Ui),sizeof(pc::App),sizeof(native3::Connection),sizeof(pcota::Runner),sizeof(pc::TuneTrace),sizeof(pc::Snapshot)};
#else
extern "C" const uint32_t pc_allocation_sizes[]={sizeof(pc::Ui),sizeof(pc::App),sizeof(pc::TuneTrace),sizeof(pc::Snapshot)};
#endif
#elif defined(PC_USE_BLE)
#include "r3_ble_test.h"
#else
#include "r3_native.h"
// Arduino initArduino() would otherwise accept a PENDING_VERIFY OTA image before setup(), leaving native3::healthTick()
// inert. Defer acceptance to that motor-safe health gate so an unhealthy new image is rolled back by the bootloader.
extern "C" bool verifyRollbackLater(){return pcboot::defer();}
extern "C" const uint32_t pc_allocation_sizes[]={sizeof(pc::Ui),sizeof(pc::App),sizeof(native3::Connection),sizeof(pcota::Runner),sizeof(pc::TuneTrace),sizeof(pc::Snapshot)};
#endif
#include "sdlog_native.h"
class ConsoleHooks : public pc::ConsoleHooks {
  public:
   bool qualification(const char* sec,char* out,size_t cap)override{
#if !PC_CORE_MINIMAL
    if(!strcmp(sec,"pair"))return !app.controlActive()&&pc::pair_accept::page(out,cap);
    if(!strcmp(sec,"rfw"))return !app.controlActive()&&pc::rfw_trace::page(out,cap,millis()); // private read-only trace page, same stopped-only passive contract
#endif
    if(!strcmp(sec,"touch"))return !app.controlActive()&&::touch.diagPage(out,cap); // R22J159 same stopped-only passive page contract
    return nativeQualification.page(app,sec,out,cap);}
#if PC_CORE_MINIMAL
  bool r3Command(int,char**,char*,size_t)override{return false;}
  bool r3CommandAt(int,char**,char*,size_t,uint32_t)override{return false;}
#else
  bool r3Command(int n,char**a,char*out,size_t cap)override{return native3::command(n,a,out,cap);}
  bool r3CommandAt(int n,char**a,char*out,size_t cap,uint32_t epoch)override{return native3::command(n,a,out,cap,epoch);}
#endif
  bool sdlog(int n,char**a,uint32_t epoch,uint32_t now,char*out,size_t cap)override{return sdlognative::command(n,a,epoch,now,out,cap);} // v0.1.50
  bool touch(int x,int y)override{
    return touchAt(x,y,app.inputEpoch());
  }
  bool touchAt(int x,int y,uint32_t epoch)override{
    return screenId.load()!=pc::ui::SC_TOUCHCAL && touchEmulation.tap(x,y,epoch,millis());
  }
  bool touchHoldAt(int x,int y,uint32_t ms,uint32_t epoch)override{
    return screenId.load()!=pc::ui::SC_TOUCHCAL && touchEmulation.hold(x,y,ms,epoch,millis());
  }
  void touchDisarm()override{touchEmulation.disarm();}
  bool i2cScan(uint8_t*found,int max,int*n)override{*n=0;i2cMutex.lock();for(uint8_t a=0x76;a<=0x77;++a){Wire.beginTransmission(a);if(Wire.endTransmission()==0&&*n<max)found[(*n)++]=a;}i2cMutex.unlock();return true;}
  bool sys(char*out,size_t cap)override{snprintf(out,cap,"\"heap\":%u,\"min_heap\":%u,\"reset\":%d,\"chip\":\"%s\",\"cores\":%u,\"panel\":\"%s\",\"backlight\":\"independent\",\"servo_pin\":21",ESP.getFreeHeap(),ESP.getMinFreeHeap(),(int)esp_reset_reason(),ESP.getChipModel(),ESP.getChipCores(),board::panel);size_t n=strlen(out);snprintf(out+n,cap-n,",\"touch_raw_x\":%d,\"touch_raw_y\":%d,\"touch_x\":%d,\"touch_y\":%d,\"screen\":%d",lastRx.load(),lastRy.load(),lastX.load(),lastY.load(),screenId.load());auto emu=touchEmulation.observe();n=strlen(out);snprintf(out+n,cap-n,",\"touch_emu_id\":%u,\"touch_emu_phase\":%u,\"touch_emu_down\":%u,\"touch_emu_released\":%u,\"touch_emu_cancelled\":%u",(unsigned)emu.id,(unsigned)emu.phase,(unsigned)emu.delivered_down,(unsigned)emu.completed,(unsigned)emu.cancelled);return true;}
};
static ConsoleHooks consoleHooks;
static pc::Console console(app,&consoleHooks);
// R22E: the console TX ring is one fixed internal-DRAM block made in setup() before the console task exists, never freed. As a static
// array it put .dram0.bss 232 B past dram0_0_seg (R22E attempt-2 link); static data is limited to that segment, the rest of DRAM is
// runtime heap (IDF v4.4.7 Memory Types). Without the block the sink drops output (boot warning console_tx_unavailable).
static constexpr size_t kTxCap=4096;static char*tx=nullptr;static size_t txh=0,txn=0; // sole console task writer: no blocking UART
static void consoleSink(const char*s,void*){size_t n=strlen(s);if(!tx||n>kTxCap-txn)return;for(size_t i=0;i<n;++i)tx[(txh+txn+i)%kTxCap]=s[i];txn+=n;}

#if !PC_CORE_MINIMAL && defined(PC_USE_BLE)
class ScanCb : public NimBLEScanCallbacks {
 void onResult(const NimBLEAdvertisedDevice*d)override{
   const auto&p=d->getPayload();if(p.size()>62)return;app.onRemoteAdv(d->getAddress().getBase()->val,(int8_t)d->getRSSI(),p.data(),p.size(),millis());
 }
};
static ScanCb scanCb;
static void bleTask(void*){
  NimBLEDevice::init("");auto*sc=NimBLEDevice::getScan();sc->setScanCallbacks(&scanCb,true);sc->setActiveScan(false);sc->setInterval(100);sc->setWindow(99);sc->setMaxResults(0);sc->start(0,false,true);
  auto*adv=NimBLEDevice::getAdvertising();adv->setConnectableMode(BLE_GAP_CONN_MODE_NON);adv->enableScanResponse(false);
  for(;;){uint32_t now=millis();app.tickRemote(now);pcr::AdvOut a;if(app.nextRemoteAdv(a,now)){
      NimBLEAdvertisementData d;d.addData(a.data,a.len);adv->stop();adv->setAdvertisementData(d);uint16_t v=(uint32_t)a.interval_ms*8/5;adv->setMinInterval(v);adv->setMaxInterval(v);adv->start();
    }if(!app.remoteAdvActive(now)&&adv->isAdvertising())adv->stop();nativeQualification.beat(pc::NativeQualification::Ble,millis());vTaskDelay(pdMS_TO_TICKS(5));}
}
#endif
static void controlTask(void*){
  uint32_t seq=0;TickType_t t=xTaskGetTickCount();for(;;){{pc::QualScope complete(&app.qualification(),pc::qNativeTick);pc::nativeControlIteration(app,nativeQualification,seq);
#if PC_CORE_MINIMAL
  bootControlBeat.store(millis());
#else
  native3::controlBeat.store(millis());
#endif
  }vTaskDelayUntil(&t,pdMS_TO_TICKS(5));}
}
static void pressureTask(void*){
  pc::Bmp280 pipe,atm;uint8_t pa=0,aa=0;uint32_t seq=0,next=0,badNext=0;pc::Bmp280::Reading ar={};bool av=false;
  // R22F: the loop never waits for the App state lock: the settings copy is taken only when the lock is free (the sensor
  // addresses keep their last value meanwhile) and samples are posted lock-free; the control tick drains them in order
  pc::Settings set;app.getSettings(&set);
  for(;;){uint32_t now=millis();app.tryGetSettings(&set);
    if(pa!=set.pipe_addr){pa=set.pipe_addr;pipe.begin(bus,pa);next=now;}
    if(aa!=set.atm_addr){aa=set.atm_addr;av=false;if(aa)atm.begin(bus,aa);}
    bool failed=false;
    if((int32_t)(now-next)>=0){next=now+50;if(!pipe.ready())pipe.begin(bus,pa);if(!pipe.trigger(now))failed=true;if(aa){if(!atm.ready())atm.begin(bus,aa);atm.trigger(now);}}
    if(aa){pc::Bmp280::Reading r;if(atm.poll(now,&r)){ar=r;av=true;}}
    pc::Bmp280::Reading r;if(pipe.poll(now,&r)){pc::PressureSample p;p.valid=true;p.seq=++seq;p.t_ms=r.t_ms;p.pipe_abs_pa=r.pressure_pa;p.atm_valid=aa&&av&&(now-ar.t_ms<=300);p.atm_abs_pa=ar.pressure_pa;app.postPressure(p);badNext=now+300;}
    else if(!pipe.converting()&&pipe.lastError()!=pc::Bmp280::Err::None)failed=true;
    if(failed&&(int32_t)(now-badNext)>=0){badNext=now+300;pc::PressureSample p;p.seq=++seq;p.t_ms=now;p.valid=false;app.postPressure(p);}
    nativeQualification.beat(pc::NativeQualification::Pressure,millis());vTaskDelay(pdMS_TO_TICKS(5));
  }
}
static void inputTask(void*){
  for(;;){pc::TouchEvent e={};e.epoch=app.inputEpoch();e.epoch_valid=true;const uint32_t t0=micros();bool contact=touch.sample(&e);const uint32_t us=micros()-t0;e.t_ms=millis();e.type=pc::TouchEvent::Raw;
    touchEmulation.physicalContact(contact);
    if(contact){lastRx=e.raw_x;lastRy=e.raw_y;lastX=e.x;lastY=e.y;
      if(pc::ui::isStopFastPathScreen(screenId.load()) && pc::ui::rcContains(pc::ui::stopRect(),e.x,e.y))app.stop(pc::StopReason::User);
    }
    const bool queued=xQueueSend(touchQ,&e,0)==pdTRUE;touch.observe(e,us,queued);
    if(digitalRead(board::stop)==LOW)app.stop(pc::StopReason::Button);
    touchEmulation.tick(millis());nativeQualification.beat(pc::NativeQualification::Input,millis());vTaskDelay(pdMS_TO_TICKS(10));
  }
}
static void serialTask(void*){console.setSink(consoleSink,nullptr);for(;;){uint32_t now=millis();for(int i=0;i<256&&Serial.available();++i)console.onByte(Serial.read(),now);console.tick(now);
  int cap=Serial.availableForWrite();while(cap-->0&&txn){Serial.write((uint8_t)tx[txh]);txh=(txh+1)%kTxCap;--txn;}nativeQualification.beat(pc::NativeQualification::ConsoleTask,millis());vTaskDelay(pdMS_TO_TICKS(2));}}

void setup(){
  asm volatile("" : : "r"(kProductVersionBinding)); // retain the in-image public version binding
#if defined(PC_SUPERVISED_SIMPLE_TUNE_BENCH)
  if(kSupervisedSimpleTuneBench)asm volatile("" : : "r"(kSimpleTuneBenchBinding));
#endif
#if PC_CORE_MINIMAL || !defined(PC_USE_BLE)
  asm volatile("" : : "r"(pc_allocation_sizes)); // compiler-measured object sizes, not observed runtime high-water marks
#endif
  Serial.begin(115200);
  servo.begin();stateMutex.begin();linkMutex.begin();i2cMutex.begin();touchEmulationMutex.begin();settingKv.begin("pcsettings");touchKv.begin("pctouch");
  // R10B: the early-response trace block (sizeof(pc::TuneTrace)) is the only diagnostic allocation: one fixed internal-DRAM block made here,
  // before any task or radio exists, bound to the Engine once and never freed, resized or reallocated. The core does not allocate. If it
  // cannot be made or bound, autotune stays refused (request stage trace_storage) and the trace reads report no data.
  {void*m=heap_caps_malloc(sizeof(pc::TuneTrace),MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);bool ok=false;
   if(m){ok=app.attachTraceStorage(new(m)pc::TuneTrace());if(!ok)heap_caps_free(m);}
   if(!ok)Serial.print("{\"warn\":\"trace_storage_unavailable\"}\n");}
  tx=(char*)heap_caps_malloc(kTxCap,MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);if(!tx)Serial.print("{\"warn\":\"console_tx_unavailable\"}\n");
  Wire.begin(board::sda,board::scl,100000);Wire.setTimeOut(12);analogReadResolution(12);analogSetPinAttenuation(board::current,ADC_11db);
#if PC_CORE_MINIMAL
  app.begin();app.setSdPresent(false);
#else
  sdFs.begin();app.begin();app.setSdPresent(sdFs.present());
#endif
  pc::InfoStatus info;info.fw_version=kVersion;info.board="ESP32-2432S028 (BL separated)";info.panel=board::panel;info.free_heap=ESP.getFreeHeap();app.setInfo(info);
#if PC_CORE_MINIMAL
  bootHealthBegin();
#if PC_CORE_CONNECTION
  native3::bootPending.store(bootVerifyPending);
#endif
  pcboot::progress(1); // servo, stores, and application initialized
#else
  native3::healthBegin();
#if !defined(PC_USE_BLE)
  pcboot::progress(1); // application/stores initialized
  native3::connectionBegin(); // binds ConnPort only; default OFF does not initialize any radio
#endif
#endif
  lcd.init();
  #if defined(PANEL_ST7789)
  lcd.setRotation(3); // 180 degrees relative to the physically observed rotation-1 reference.
  #else
  lcd.setRotation(1); // Preserve legacy ILI9341 behavior.
  #endif
  lcd.setColorDepth(16);
  // All three pushImage sites supply native RGB565 uint16_t buffers, not wire-order bytes.
  lcd.setSwapBytes(true);
  ui=new (std::nothrow) pc::Ui(app,renderer,&hooks);
  if(!ui){app.qualificationHold(true);Serial.println("{\"error\":\"ui_memory_unavailable\",\"state\":\"STOPPED\"}");for(;;)delay(1000);}
  touch.begin();touch.loadRecord();touchQ=xQueueCreate(32,sizeof(pc::TouchEvent));configASSERT(touchQ);ui->begin();
  app.qualificationHold(true);nativeQualification.loopHandle();
#if PC_CORE_MINIMAL || !defined(PC_USE_BLE)
  pcboot::progress(2); // display, touch queue and UI initialization returned
#endif
  nativeQualification.create(pc::NativeQualification::Control,controlTask,"pc-control",6144,5,1);
  nativeQualification.create(pc::NativeQualification::Pressure,pressureTask,"pc-pressure",4096,3,0);
  nativeQualification.create(pc::NativeQualification::Input,inputTask,"pc-input",3072,4,1);
  nativeQualification.create(pc::NativeQualification::ConsoleTask,serialTask,"pc-console",6144,2,0);
#if PC_CORE_MINIMAL
#if PC_CORE_CONNECTION
  if(native3::connectionBegin()){
    if(!nativeQualification.create(pc::NativeQualification::Radio,native3::task,"pc-radio-ota",8192,2,0))app.setConnPort(nullptr);
  }
#endif
  const bool native_ready=servo.nativeReady()&&nativeQualification.required(false,false);
  app.qualificationHold(!native_ready); // a failed required startup never authorizes output
  if(native_ready)pcboot::progress(3); // all required core tasks created
#else
#if defined(PC_USE_BLE)
  nativeQualification.create(pc::NativeQualification::Ble,bleTask,"pc-ble",8192,2,0);
#endif
  nativeQualification.create(pc::NativeQualification::Radio,native3::task,"pc-radio-ota",8192,2,0);
  app.qualificationHold(!nativeQualification.required(
#if defined(PC_USE_BLE)
   true
#else
   false
#endif
  )); // a failed required startup never authorizes output
#if !defined(PC_USE_BLE)
  if(nativeQualification.required(false))pcboot::progress(3);
#endif
#endif
  sdlognative::begin(app,kVersion,PC_PRODUCT_VERSION_CODE); // identity only: no allocation, task or SD access until `sdlog on`
  Serial.printf("{\"boot\":\"%s\",\"panel\":\"%s\",\"state\":\"STOPPED\",\"servo\":\"detached\"}\n",kVersion,board::panel);
}
void loop(){nativeQualification.beat(pc::NativeQualification::Loop,millis());static uint32_t infoDue=0;if((int32_t)(millis()-infoDue)>=0){infoDue=millis()+1000;pc::InfoStatus info;app.getInfo(&info);info.free_heap=ESP.getFreeHeap();app.setInfo(info);}
 static bool wasMaintenance=false;pc::TouchEvent e;bool maintenance=app.maintenanceActive();
 touchEmulation.tick(millis());
 while(xQueueReceive(touchQ,&e,0)==pdTRUE){
#if !PC_CORE_MINIMAL && !defined(PC_USE_BLE)
  if(app.maintenanceActive())native3::maintenanceTouch(e); // raw calibrated STOP contact, before ordinary-UI suppression
#endif
  touchEmulation.deliver(e,millis(),*ui);
 }
 pc::Snapshot s;app.getSnapshot(&s);
#if PC_CORE_MINIMAL
 (void)maintenance;(void)wasMaintenance;
 ui->tick(millis());
 screenId.store(ui->screenId());touchEmulation.publishStopContext(app.maintenanceActive()||ui->stopVisible());
 if(servo.nativeReady()&&nativeQualification.required(false,false))
   pcboot::progress(4); // first actual complete UI iteration, not merely task creation
 bootHealthTick();
#if PC_CORE_CONNECTION
 native3::bootPending.store(bootVerifyPending);
#endif
#else
 if(maintenance){native3::drawMaintenance(!wasMaintenance);native3::panelTest();}
 else {if(wasMaintenance)ui->begin();ui->tick(millis());}
 wasMaintenance=maintenance;screenId.store(ui->screenId());touchEmulation.publishStopContext(app.maintenanceActive()||ui->stopVisible());
#if !defined(PC_USE_BLE)
 pcboot::progress(4); // first actual complete UI iteration, not merely task creation
#endif
#endif
 delay(5);
}
