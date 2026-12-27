#include "stub.h"
#define WIFI_STA 1
#define WIFI_PS_NONE 0
#define WIFI_SECOND_CHAN_NONE 0
#define WIFI_IF_STA 0
#define ESP_OK 0
#ifndef RADIOSTUB
#define RADIOSTUB
#define OUTPUT 1
struct WF{void mode(int){}}; static WF WiFi; inline void esp_wifi_set_ps(int){} inline void esp_wifi_set_channel(int,int){}
inline int esp_now_init(){return 0;} template<class F> int esp_now_register_recv_cb(F){return 0;}
struct esp_now_peer_info_t{uint8_t peer_addr[6];int channel;int ifidx;}; inline int esp_now_add_peer(void*){return 0;}
extern int sentn; extern uint8_t sentb[64]; inline int esp_now_send(const uint8_t*,const uint8_t*d,size_t n){sentn++;memcpy(sentb,d,n);return 0;}

#endif
