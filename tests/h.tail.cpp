int bus_mode=0,bus_left=0;
uint32_t now_=0; Ser Serial,Serial1; W Wire; int pw[16]; 
int lo[16],hi[16],prev[16]; int maxstep=0; bool drop_rc=true; int ch1=1500,ch5=1000,ch2=1500,ch4=1500; bool feed=false; int kill_at=-1;
void frame(){SpiderPacket p={{'S','P','D','1'},{(uint16_t)ch1,(uint16_t)ch2,1500,(uint16_t)ch4,(uint16_t)ch5,1500}};on_radio(0,(uint8_t*)&p,sizeof p);}
void delay(int ms){for(int k=0;k<ms;k++){now_++; if(kill_at==(int)now_)Serial.in+="x\n"; if(feed&&now_%20==0)frame(); if(now_%20==0){servo_service();for(int c=0;c<16;c++)if(pw[c]!=4096&&pw[c]){if(prev[c]&&prev[c]!=4096)maxstep=max(maxstep,abs(pw[c]-prev[c]));prev[c]=pw[c];lo[c]=lo[c]?(lo[c]<pw[c]?lo[c]:pw[c]):pw[c];hi[c]=max(hi[c],pw[c]);}else prev[c]=0;}}}
void run(int ms){uint32_t e=now_+ms;while((int)(e-now_)>0)loop();}
int bad=0; void ck(const char*n,bool ok){printf("%s %s\n",ok?"PASS":"FAIL",n);bad+=!ok;}
bool off(){for(int c:{0,1,2,4,5,6,8,9,10,12,13,14})if(pw[c]!=4096)return false;return true;}
void cmd(const char*s){uint32_t t=now_;Serial.in+=std::string(s)+"\n";run(20);printf("   [%s] %.1fs\n",s,(now_-t)/1000.);}
int main(int c,char**v){ prefs.putBool("gait",false);x_walk=false;Serial.echo=false;
 float hip=atof(v[1]);gain=1; {float q[16]={-60,28,6,0,67,7,38,0,-54,17,24,0,60,22,27,0};prefs.d.assign((char*)q,64);prefs.putFloat("gain",atof(v[2]));prefs.a=true;}
 setup(); run(2900); bool quiet=off(); run(6000); bool up=mode==STANDING; unsigned h0=limit_hits;
 for(const char*c:{"f 4","b 4"})cmd(c); unsigned h1=limit_hits; for(const char*c:{"l 4","r 4"})cmd(c);
 printf("RESULT gain %s hip %s: off<3s %d, auto-stood %d, limit hits stand %u walk %u turn %u (last ch %d) mode %d\n",v[2],v[1],quiet,up,h0,h1-h0,(unsigned)limit_hits-h1,limit_ch,mode);}
