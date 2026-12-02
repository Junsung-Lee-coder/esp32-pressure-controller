#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>
namespace r3 {
// Public correlation tokens, never credentials or hashes of credentials.
inline bool uartToken(const char* s) {
 if(!s||strlen(s)!=16)return false;
 for(size_t i=0;i<16;++i)if(!((s[i]>='0'&&s[i]<='9')||(s[i]>='a'&&s[i]<='f')))return false;
 return true;
}
inline void uartReceipt(char*out,size_t cap,const char*token,const char*op,const char*field,bool ok) {
 snprintf(out,cap,"{\"r3_uart\":1,\"kind\":\"receipt\",\"token\":\"%s\",\"op\":\"%s\",\"field\":\"%s\",\"ok\":%s,\"reboot_required\":true}",token,op,field,ok?"true":"false");
}
inline void uartReady(char*out,size_t cap,const char*token,const char*role,const char*elf,bool ready,bool stopHeld,uint32_t remaining=0) {
 snprintf(out,cap,"{\"r3_uart\":1,\"kind\":\"ready\",\"token\":\"%s\",\"role\":\"%s\",\"version\":\"PCESP32-R3.0.0\",\"elf_sha256\":\"%s\",\"ready\":%s,\"stop_held\":%s,\"remaining_ms\":%u}",token,role,elf,ready?"true":"false",stopHeld?"true":"false",unsigned(remaining));
}
}
