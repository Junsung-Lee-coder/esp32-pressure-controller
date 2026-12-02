#pragma once
#include <esp_wifi.h>
#include <esp_event.h>
#include <esp_netif.h>
#include <atomic>
#include <string.h>
#include <stdio.h>

namespace native3 {
// Sole driver owner. Do not mix Arduino WiFi.mode/begin with this lifetime:
// Arduino 2.0.17 hides partial initialization behind getMode()==WIFI_OFF and
// retains its own flags. Raw SDK ownership makes every failed init reclaimable.
class OtaRadio {
 esp_netif_t* sta_=nullptr;esp_netif_t* ap_=nullptr;
 esp_event_handler_instance_t handler_=nullptr;
 bool networkReady_=false,loop_=false,attempted_=false,active_=false,station_=false;
 std::atomic<bool> failed_{false},connected_{false};
 std::atomic<uint32_t> address_{0};
 static void event(void* ctx,esp_event_base_t base,int32_t id,void*){
  OtaRadio& r=*static_cast<OtaRadio*>(ctx);
  if(base==WIFI_EVENT&&id==WIFI_EVENT_STA_DISCONNECTED)r.failed_.store(true);
  if(base==IP_EVENT&&id==IP_EVENT_STA_GOT_IP)r.connected_.store(true);
 }
 public:
 bool begin(bool station,const char* ssid,const char* pass,bool receiver=false){
  if(active_||attempted_||sta_||ap_||loop_||handler_)return false;
  station_=station;failed_.store(false);connected_.store(false);
  // ESP-IDF 4.4.7 cannot deinitialize lwIP. Initialize this shared system layer
  // once, lazily, not on ordinary boot and not again on every OTA cycle.
  if(!networkReady_){if(esp_netif_init()!=ESP_OK)return false;networkReady_=true;}
  esp_err_t e=esp_event_loop_create_default();
  if(e!=ESP_OK&&e!=ESP_ERR_INVALID_STATE)return false;
  loop_=e==ESP_OK;
  // The SDK convenience factories assert on netif OOM and discard attach /
  // default-handler failures. Use the same primitives with checked returns.
  esp_netif_config_t netcfg=ESP_NETIF_DEFAULT_WIFI_STA();
  if(!station){const esp_netif_config_t apcfg=ESP_NETIF_DEFAULT_WIFI_AP();netcfg=apcfg;}
  esp_netif_t* netif=esp_netif_new(&netcfg);if(!netif)return false;
  if(station)sta_=netif;else ap_=netif;
  e=station?esp_netif_attach_wifi_station(netif):esp_netif_attach_wifi_ap(netif);
  if(e!=ESP_OK)return false;
  e=station?esp_wifi_set_default_wifi_sta_handlers():esp_wifi_set_default_wifi_ap_handlers();
  if(e!=ESP_OK)return false;
  if(esp_event_handler_instance_register(ESP_EVENT_ANY_BASE,ESP_EVENT_ANY_ID,event,this,&handler_)!=ESP_OK)return false;
  wifi_init_config_t cfg=WIFI_INIT_CONFIG_DEFAULT();
  // Receiver/AP retain the established policy. The sole HTTPS pull session
  // instead uses IDF4.4.7's documented minimum Wi-Fi buffer rank (4/8/8,
  // no RX Block Ack). Bound competing byte-capable packet memory, not TLS
  // record sizes/ABI or trust. CSI is unused by this application.
  cfg.static_tx_buf_num=0;cfg.dynamic_tx_buf_num=32;cfg.tx_buf_type=1;
  cfg.cache_tx_buf_num=4;cfg.static_rx_buf_num=4;cfg.dynamic_rx_buf_num=32;
  if(station&&!receiver){
   cfg.dynamic_rx_buf_num=8;cfg.dynamic_tx_buf_num=8;
   cfg.ampdu_rx_enable=0;cfg.csi_enable=0;
  }
  cfg.nvs_enable=0;attempted_=true;
  if(esp_wifi_init(&cfg)!=ESP_OK||esp_wifi_set_storage(WIFI_STORAGE_RAM)!=ESP_OK||
     esp_wifi_set_mode(station?WIFI_MODE_STA:WIFI_MODE_AP)!=ESP_OK)return false;
  wifi_config_t c={};
  if(station){memcpy(c.sta.ssid,ssid,strlen(ssid));memcpy(c.sta.password,pass,strlen(pass));}
  else {uint8_t mac[6];if(esp_wifi_get_mac(WIFI_IF_AP,mac)!=ESP_OK)return false;
   snprintf(reinterpret_cast<char*>(c.ap.ssid),sizeof(c.ap.ssid),"PC-R3-%02X%02X%02X",mac[3],mac[4],mac[5]);
   c.ap.ssid_len=strlen(reinterpret_cast<char*>(c.ap.ssid));memcpy(c.ap.password,pass,strlen(pass));
   c.ap.channel=6;c.ap.max_connection=1;c.ap.authmode=WIFI_AUTH_WPA2_PSK;}
  e=receiver?ESP_OK:esp_wifi_set_config(station?WIFI_IF_STA:WIFI_IF_AP,&c);
  // Credentials are RAM-only and cleared from the owner's temporary copy.
  volatile uint8_t* clear=reinterpret_cast<volatile uint8_t*>(&c);for(size_t i=0;i<sizeof(c);++i)clear[i]=0;
  if(e!=ESP_OK||esp_wifi_start()!=ESP_OK)return false;
  active_=true;
  if(receiver){if(esp_wifi_set_channel(6,WIFI_SECOND_CHAN_NONE)!=ESP_OK)return false;}
  else if(station&&esp_wifi_connect()!=ESP_OK)return false;
  return true;
 }
 bool ready()const{return active_&&(!station_||connected_.load())&&!failed_.load();}
 bool failed()const{return failed_.load();}
 bool stop(){
  address_.store(0);active_=false;
  if(attempted_){
   esp_err_t e=esp_wifi_stop();
   if(e!=ESP_OK&&e!=ESP_ERR_WIFI_NOT_INIT&&e!=ESP_ERR_WIFI_NOT_STARTED)return false;
   e=esp_wifi_deinit();
   if(e!=ESP_OK&&e!=ESP_ERR_WIFI_NOT_INIT)return false;
   attempted_=false;
  }
  if(handler_){if(esp_event_handler_instance_unregister(ESP_EVENT_ANY_BASE,ESP_EVENT_ANY_ID,handler_)!=ESP_OK)return false;handler_=nullptr;}
  if(sta_){esp_netif_destroy_default_wifi(sta_);sta_=nullptr;}
  if(ap_){esp_netif_destroy_default_wifi(ap_);ap_=nullptr;}
  if(loop_){if(esp_event_loop_delete_default()!=ESP_OK)return false;loop_=false;}
  connected_.store(false);failed_.store(false);return true;
 }
 // Called only by the radio owner while its netif is alive. Console readers
 // never touch owner pointers/flags, including during teardown/repeated cycles.
 void captureAddress(){
  esp_netif_ip_info_t i={};uint32_t a=0;
  if(active_&&esp_netif_get_ip_info(station_?sta_:ap_,&i)==ESP_OK){
   const uint32_t octets[4]={IP2STR(&i.ip)};
   a=(octets[0]<<24)|(octets[1]<<16)|(octets[2]<<8)|octets[3];
  }address_.store(a);
 }
 bool ip(char* out,size_t cap)const{
  const uint32_t a=address_.load();
  snprintf(out,cap,"%u.%u.%u.%u",unsigned(a>>24),unsigned((a>>16)&255),unsigned((a>>8)&255),unsigned(a&255));return a!=0;
 }

};
}
