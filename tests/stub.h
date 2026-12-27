#pragma once
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cstdarg>
#include <string>
#include <map>
#include <vector>
using std::isnan; 
#define constrain(a,l,h) ((a)<(l)?(l):((a)>(h)?(h):(a)))
#define max(a,b) ((a)>(b)?(a):(b))
#define SERIAL_8N1 0
#define D0 0
enum {D2=2,D3,D4,D5,D6,D7,D8,D9,A0=20,A1,A3=23,A6=26};
#define OUTPUT 1
#define HIGH 1
#define LOW 0
inline int pin_[40]; inline void pinMode(int,int){} inline void digitalWrite(int p,int v){pin_[p]=v;} inline void analogWrite(int p,int v){pin_[p]=v;}
#define portMAX_DELAY 0
#define pdMS_TO_TICKS(x) (x)
typedef int SemaphoreHandle_t; typedef uint32_t TickType_t;
inline int xSemaphoreCreateMutex(){return 1;} inline void xSemaphoreTake(int,int){} inline void xSemaphoreGive(int){}
inline uint32_t xTaskGetTickCount(){return 0;} inline void vTaskDelayUntil(TickType_t*,int){}
template<class F> void xTaskCreatePinnedToCore(F,const char*,int,void*,int,void*,int){}
extern uint32_t now_; inline uint32_t millis(){return now_;} void delay(int ms);
struct Ser{ std::string in; bool echo=true; std::string out; void begin(int,int=0,int=0,int=0){} int available(){return in.size();} int read(){int c=(uint8_t)in[0];in.erase(0,1);return c;}
 void add(std::string s){out+=s; if(echo)fputs(s.c_str(),stdout);} void print(const char*s){add(s);} void println(const char*s){add(std::string(s)+"\n");} void println(float f){add(std::to_string(f)+"\n");} void println(){add("\n");}
 void printf(const char*f,...){char b[200];va_list a;va_start(a,f);vsnprintf(b,200,f,a);va_end(a);add(b);} };
extern Ser Serial,Serial1;
extern int bus_mode, bus_left; /* 0 ok 1 dead 2 reset */ struct W{void begin(){} void end(){} void setTimeOut(int){} void beginTransmission(int){} void write(uint8_t){} int endTransmission(){ if(bus_left>0&&--bus_left==0)bus_mode=0; return bus_mode==1?2:0;} int requestFrom(int,int){return bus_mode==1?0:1;} int read(){return bus_mode==2?0x11:0x20;}}; extern W Wire;
extern int pw[16]; struct Adafruit_PWMServoDriver{Adafruit_PWMServoDriver(int){} void begin(){} void setPWMFreq(int){if(bus_mode==2)bus_mode=0;} void setPWM(int c,int,int v){if(!bus_mode)pw[c]=v;}};
struct Preferences{std::string d; float g=1; bool a=false; bool hg=false; std::map<std::string,float> fm; size_t putFloat(const char*k,float f){fm[k]=f;return 4;} float getFloat(const char*k,float f){return fm.count(k)?fm[k]:f;} std::map<std::string,bool> bm; size_t putBool(const char*k,bool b){if(!strcmp(k,"auto"))a=b;else bm[k]=b;return 1;} bool getBool(const char*k,bool b){if(!strcmp(k,"auto"))return a;return bm.count(k)?bm[k]:b;} void begin(const char*,bool){} std::map<std::string,std::string> xb; std::string&B(const char*k){return !strcmp(k,"trim")?d:xb[k];} size_t putBytes(const char*k,const void*p,size_t n){B(k).assign((const char*)p,n);return n;} size_t getBytesLength(const char*k){return B(k).size();} size_t getBytes(const char*k,void*p,size_t n){memcpy(p,B(k).data(),n);return n;}};
