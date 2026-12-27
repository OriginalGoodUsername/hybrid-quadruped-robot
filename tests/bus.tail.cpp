int bus_mode=0,bus_left=0,cut_at=0;
#include <cmath>
extern uint32_t now_; 
double minm=1e9; int air2=0; bool watch=true;
void balance(){ // support margin of the body centre, whenever a foot is up
 if(!watch||mode!=STANDING)return; double px[4],py[4]; int n=0; for(int l=0;l<4;l++){ if(site_now[l][2]<z_default-0.01)continue; px[n]=(l<2?1:-1)*(length_side/2+site_now[l][0]); py[n++]=(l%2==0?1:-1)*(length_side/2+site_now[l][1]); }
 if(n==4)return; if(n<3){air2++;return;} double ar=0;for(int i=0;i<3;i++){int j=(i+1)%3;ar+=px[i]*py[j]-px[j]*py[i];} for(int i=0;i<3;i++){int j=(i+1)%3;double m=(ar>0?1:-1)*((px[j]-px[i])*-py[i]-(py[j]-py[i])*-px[i])/hypot(px[j]-px[i],py[j]-py[i]);if(m<minm)minm=m;}}
double degrees_hip(){return atan2(site_now[2][1],site_now[2][0])*180/M_PI;}
bool isx(){for(int l=0;l<4;l++)if(site_now[l][0]!=x_stand||site_now[l][1]!=x_stand||site_now[l][2]!=z_default)return false;return true;}
uint32_t now_=0; Ser Serial,Serial1; W Wire; int pw[16]; 
int lo[16],hi[16],prev[16]; int maxstep=0; bool drop_rc=true; int ch1=1500,ch5=1000,ch2=1500,ch4=1500; bool feed=false; int kill_at=-1;
void frame(){SpiderPacket p={{'S','P','D','1'},{(uint16_t)ch1,(uint16_t)ch2,1500,(uint16_t)ch4,(uint16_t)ch5,1500}};on_radio(0,(uint8_t*)&p,sizeof p);}
void delay(int ms){for(int k=0;k<ms;k++){now_++; if(cut_at==(int)now_)bus_mode=1; if(kill_at==(int)now_)Serial.in+="x\n"; if(feed&&now_%20==0)frame(); if(now_%20==0){servo_service();balance();for(int c=0;c<16;c++)if(pw[c]!=4096&&pw[c]){if(prev[c]&&prev[c]!=4096)maxstep=max(maxstep,abs(pw[c]-prev[c]));prev[c]=pw[c];lo[c]=lo[c]?(lo[c]<pw[c]?lo[c]:pw[c]):pw[c];hi[c]=max(hi[c],pw[c]);}else prev[c]=0;}}}
void run(int ms){uint32_t e=now_+ms;while((int)(e-now_)>0)loop();}
int bad=0; void ck(const char*n,bool ok){printf("%s %s\n",ok?"PASS":"FAIL",n);bad+=!ok;}
bool off(){for(int c:{0,1,2,4,5,6,8,9,10,12,13,14})if(pw[c]!=4096)return false;return true;}
void cmd(const char*s){uint32_t t=now_;Serial.in+=std::string(s)+"\n";run(20);printf("   [%s] %.1fs\n",s,(now_-t)/1000.);}

bool said(const char*w){return Serial.out.find(w)!=std::string::npos;}
int main(){ prefs.putBool("gait",false);x_walk=false;Serial.echo=false; float tr[16]={-60,28,6,0,67,7,38,0,-54,17,24,0,60,22,27,0};prefs.d.assign((char*)tr,64); setup(); run(500); cmd("stand"); ck("stands",mode==STANDING);
 bus_left=3;bus_mode=1; cmd("f 1"); ck("short glitch: step still finishes",mode==STANDING&&bus_glitches>0&&!in_x());
 uint32_t a=now_; Serial.in+="f 3\n"; bool f=false; { extern int cut_at; cut_at=now_+900; run(20);} 
 ck("wires out mid-step: stops",mode==OFF&&now_-a<2000); run(50); ck("says so",said("no answer from the servo board")); int q=pw[5]; run(3000); ck("sends nothing more",pw[5]==q&&mode==OFF);
 cmd("stand"); ck("refuses while wires are out",mode==OFF&&said("No servo driver"));
 bus_mode=0; cmd("bus"); ck("wire test reports good",said("10 s  good 1000  no answer 0  lost power 0")); ck("wire test moves nothing",off());
 cmd("stand"); ck("works again after reconnecting",mode==STANDING&&isx()); cmd("bus"); ck("wire test refused while standing",said("Type x first")&&mode==STANDING);
 bus_mode=2; run(50); ck("power loss: stops and says so",mode==OFF&&said("lost power and reset"));
 cmd("stand"); ck("stands again after power loss",mode==STANDING); ck("no joint limits",limit_hits==0);
 printf("FAILED %d\n",bad); return bad;}
