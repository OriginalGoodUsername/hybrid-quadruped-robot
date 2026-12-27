int bus_mode=0,bus_left=0;
#include <cmath>
extern uint32_t now_; 
double minm=1e9; int air2=0; bool watch=true;
void balance(){ // support margin of the body centre, whenever a foot is up
 if(!watch||mode!=STANDING)return; double px[4],py[4],low=0; int n=0; for(int l=0;l<4;l++)low=fmax(low,site_now[l][2]); for(int l=0;l<4;l++){ if(site_now[l][2]<low-0.01)continue; px[n]=(l<2?1:-1)*(length_side/2+site_now[l][0]); py[n++]=(l%2==0?1:-1)*(length_side/2+site_now[l][1]); }
 if(n==4)return; if(n<3){air2++;return;} double ar=0;for(int i=0;i<3;i++){int j=(i+1)%3;ar+=px[i]*py[j]-px[j]*py[i];} for(int i=0;i<3;i++){int j=(i+1)%3;double m=(ar>0?1:-1)*((px[j]-px[i])*-py[i]-(py[j]-py[i])*-px[i])/hypot(px[j]-px[i],py[j]-py[i]);if(m<minm)minm=m;}}
double degrees_hip(){return atan2(site_now[2][1],site_now[2][0])*180/M_PI;}
double tq3=0,tq4=0,kn=0,shin=0;
void loads(){ if(mode!=STANDING)return; double px[4],py[4],v[4],k[4]; int n=0; for(int l=0;l<4;l++){ if(site_now[l][2]<z_default-0.01)continue; double x=site_now[l][0],y=site_now[l][1],z=site_now[l][2]; px[n]=(l<2?1:-1)*(length_side/2+x); py[n]=(l%2==0?1:-1)*(length_side/2+y);
  double a=length_a,b=length_b,h=hypot(x,y)-length_c,R=hypot(h,z),th=-atan2(z,h)+acos((a*a+R*R-b*b)/(2*a*R)); v[n]=h; k[n]=h-a*cos(th); n++; }
 if(n<3)return; double M[3][4]={{0}}; for(int i=0;i<n;i++){double q[3]={1,px[i],py[i]};for(int r=0;r<3;r++){for(int c=0;c<3;c++)M[r][c]+=q[r]*q[c];}} M[0][3]=1;
 for(int c=0;c<3;c++){int p=c;for(int r=c;r<3;r++)if(fabs(M[r][c])>fabs(M[p][c]))p=r;for(int q=0;q<4;q++)std::swap(M[c][q],M[p][q]);for(int r=0;r<3;r++)if(r!=c){double f=M[r][c]/M[c][c];for(int q=0;q<4;q++)M[r][q]-=f*M[c][q];}}
 double A=M[0][3]/M[0][0],B=M[1][3]/M[1][1],C=M[2][3]/M[2][2]; for(int i=0;i<n;i++){double N=A+B*px[i]+C*py[i],t=fabs(N*v[i]),u=fabs(N*k[i]); if(n==3)tq3=fmax(tq3,t);else tq4=fmax(tq4,t); kn=fmax(kn,u);} }
bool isx(){for(int l=0;l<4;l++)if(site_now[l][0]!=x_stand||site_now[l][1]!=x_stand||site_now[l][2]!=z_default)return false;return true;}
uint32_t now_=0; Ser Serial,Serial1; W Wire; int pw[16]; 
int lo[16],hi[16],prev[16]; int maxstep=0; bool drop_rc=true; int ch1=1500,ch5=1000,ch2=1500,ch4=1500; bool feed=false; int kill_at=-1;
void frame(){SpiderPacket p={{'S','P','D','1'},{(uint16_t)ch1,(uint16_t)ch2,1500,(uint16_t)ch4,(uint16_t)ch5,1500}};on_radio(0,(uint8_t*)&p,sizeof p);}
bool armed=false;int lift1=-1;void spy(){bool down=true;int up=-1;for(int q=0;q<4;q++)if(site_now[q][2]<z_default-1){down=false;up=q;} if(down&&site_now[0][1]==y_step&&site_now[1][1]==y_step&&site_now[2][1]==0&&site_now[3][1]==0)armed=true; if(armed&&up>=0&&lift1<0)lift1=up;}
void delay(int ms){for(int k=0;k<ms;k++){now_++;spy(); if(kill_at==(int)now_)Serial.in+="x\n"; if(feed&&now_%20==0)frame(); if(now_%20==0){servo_service();balance();loads();for(int c=0;c<16;c++)if(pw[c]!=4096&&pw[c]){if(prev[c]&&prev[c]!=4096)maxstep=max(maxstep,abs(pw[c]-prev[c]));prev[c]=pw[c];lo[c]=lo[c]?(lo[c]<pw[c]?lo[c]:pw[c]):pw[c];hi[c]=max(hi[c],pw[c]);}else prev[c]=0;}}}
void run(int ms){uint32_t e=now_+ms;while((int)(e-now_)>0)loop();}
int bad=0; void ck(const char*n,bool ok){printf("%s %s\n",ok?"PASS":"FAIL",n);bad+=!ok;}
bool off(){for(int c:{0,1,2,4,5,6,8,9,10,12,13,14})if(pw[c]!=4096)return false;return true;}
void cmd(const char*s){uint32_t t=now_;Serial.in+=std::string(s)+"\n";run(20);printf("   [%s] %.1fs\n",s,(now_-t)/1000.);}
int main(){ prefs.putBool("gait",false);x_walk=false;
 setup(); run(500); ck("servos off at boot",off());
 cmd("f 1"); ck("walk refused before stand",off());
 cmd("cal"); ck("cal pose = trims",pw[5]==393&&pw[6]==257&&pw[4]==370&&pw[2]==470&&pw[14]==270);{const char*c[]={"t 0 -60","t 1 28","t 2 6","t 4 67","t 5 7","t 6 38","t 8 -54","t 9 17","t 10 24","t 12 60","t 13 22","t 14 27"};for(auto q:c)cmd(q);}
 {int b=pw[5];cmd("t 5 12"); ck("trim moves only by trim",pw[5]>b&&pw[5]<=b+14); cmd("t 5 7");} cmd("t 3 5"); cmd("save");
 cmd("stand"); ck("standing in a true X",mode==STANDING&&isx()); ck("X: every joint at its saved pose angle",abs(degrees_hip()-45)<0.1);
 for(const char*c:{"f 1","b 1","l 1","r 1","f 2"}){minm=1e9;air2=0;cmd("stand");printf("   back to X: margin %.1f mm\n",minm);ck("stand returns to X",isx());ck("return keeps 15 mm balance, one foot up",(minm>15)&&!air2);minm=1e9;go_walk_stance();printf("   X to walk stance: margin %.1f mm\n",minm);ck("walk stance reached, balanced",minm>15&&!air2&&site_now[0][1]==y_step&&site_now[2][1]==y_start);cmd("stand");cmd(c);ck("walks from X",mode==STANDING&&!in_x());}
 cmd("stand");
 cmd("sit"); ck("sit is lower",mode==SITTING&&site_now[0][2]==z_sit); cmd("stand");
 maxstep=0; for(const char*c:{"f 4","b 4","l 4","r 4","f 1","l 1","b 1","r 1"})cmd(c);
 ck("still standing",mode==STANDING); ck("no joint limit hit",limit_hits==0); printf("max pulse change per 20 ms: %d counts\n",maxstep);
 for(int c=0;c<16;c++)if(lo[c])printf(" ch%-2d %d..%d counts (%d..%d us)\n",c,lo[c],hi[c],lo[c]*16667/4096,hi[c]*16667/4096);
 cmd("spd 1.5");maxstep=0;cmd("f 2");cmd("l 2");printf("at spd 1.5: %d counts\n",maxstep);cmd("spd 0.6");kill_at=now_+900; cmd("f 5"); ck("x mid-walk turns servos off",off()&&mode==OFF); run(500); ck("stays off",off()); cmd("stand"); ck("stands again after x",mode==STANDING); cmd("x");
 {uint8_t junk[16]={1};on_radio(0,junk,16);on_radio(0,junk,5);SpiderPacket z={{'S','P','D','1'},{0}};on_radio(0,(uint8_t*)&z,sizeof z);ck("RC: foreign and bad packets ignored",!rc_seen);}
 ch5=2000;feed=true;run(1000);ck("RC: switch already up at power-on ignored",off());
 ch5=1000;run(300);ch5=2000;run(6000);ck("RC: stands on switch",mode==STANDING&&rc_driving);
 float y0=site_now[0][1];ch2=1900;run(300);ck("RC: stick forward = walks",site_now[0][1]!=y0&&mode==STANDING&&!in_x());ch2=1500;run(4000);run(7000);ck("RC: sticks let go = back up in the X",isx()&&mode==STANDING&&rc_driving);{float k=site_now[0][1];run(2000);ck("RC: centred stick holds still",k==site_now[0][1]);}
 y0=site_now[3][1];ch4=1100;run(300);ck("RC: stick turns",mode==STANDING&&site_now[3][1]!=y0);ch4=1500;run(6000);
 feed=false;run(6000);ck("RC lost: sits",mode==SITTING);
 feed=true;run(500);ck("RC back with switch up: stays sitting",mode==SITTING);
 ch5=1000;run(200);ch5=2000;run(4000);ck("RC: stands after switch cycle",mode==STANDING);
 {auto dir=[&](int&c,int v){run(9000);bool x0=isx();armed=false;lift1=-1;c=v;run(100);c=1500;return x0?lift1:-9;};
  int a=dir(ch1,1900),b=dir(ch4,1900),e=dir(ch1,1100);printf("first leg: right %d right(left stick) %d left %d\n",a,b,e);ck("RC: right stick turns, same way as the left stick",a>=0&&a==b);ck("RC: other way uses another leg first",e>=0&&e!=a);
  flip_turn=true;int g=dir(ch1,1100);ck("RC: flipt reverses turning",g==a);flip_turn=false; int w=dir(ch2,1900),v=dir(ch2,1100);flip_walk=true;int u=dir(ch2,1100);printf("first leg: forward %d back %d back flipped %d\n",w,v,u);ck("RC: flipw reverses walking",v>=0&&v!=w&&u==w);flip_walk=false;run(9000);
  ch2=1900;run(4000);feed=false;run(9000);ck("RC: signal lost mid-walk sits",mode==SITTING);feed=true;ch2=1500;run(3000);ck("RC: stays sitting until the switch is cycled",mode==SITTING);ch5=1000;run(300);ch5=2000;run(9000);ck("RC: gets up into the X from a walk pose",mode==STANDING&&isx());}
 ch5=1000;run(4000);ck("RC: switch down sits",mode==SITTING);
 kill_at=-1;ck("no joint limit overall",limit_hits==0); cmd("x");cmd("auto 1");cmd("save");cmd("x"); for(float&f:trim_deg)f=0; gain=1.35; auto_stand=false; setup(); ck("saved trims come back",trim_deg[1]==28&&auto_stand);
 cmd("x"); push=0; cmd("stand"); { int a1=pw[1],a5=pw[5],a9=pw[9],a13=pw[13]; for(int l=0;l<4;l++)site_expect[l][2]=site_now[l][2]=z_default+5; run(60); int d1=pw[1]-a1,d5=pw[5]-a5,d9=pw[9]-a9,d13=pw[13]-a13; for(int l=0;l<4;l++)site_expect[l][2]=site_now[l][2]=z_default; cmd("push 5"); run(60);
  ck("push presses the thighs down, same way as standing taller",(pw[1]-a1)*d1>0&&(pw[5]-a5)*d5>0&&(pw[9]-a9)*d9>0&&(pw[13]-a13)*d13>0); }
 unsigned l0=limit_hits; for(const char*c:{"push 12","lift 30","f 3","b 3","l 3","r 3","stand"})cmd(c); printf("push 12 lift 30: extra limit hits %u ch %d\n",(unsigned)limit_hits-l0,limit_ch);
 cmd("push 0");cmd("lift 30"); cmd("stand"); tq3=tq4=kn=0;minm=1e9;cmd("f 4");cmd("b 4");cmd("l 4");cmd("r 4");cmd("stand"); printf("LOAD thigh %.1f knee %.1f mm x weight, margin %.1f\n",fmax(tq3,tq4),kn,minm);
 cmd("push 4");cmd("lift 38");cmd("save");push=0;z_up=64;setup();ck("push and lift come back after power-off",push==4&&fabs(z_default-z_up-38)<0.1);
 cmd("lift 30");cmd("push 4"); for(const char*z:{"20","30","36","40","45"}){ std::string q=std::string("step ")+z; unsigned h0=limit_hits; cmd("stand"); cmd(q.c_str()); ck("step sets the stride",fabs(y_step-atof(z))<0.1); tq3=tq4=kn=0;minm=1e9;maxstep=0; cmd("f 3");cmd("b 3");cmd("l 3");cmd("r 3"); printf("STRIDE %s: limits %u ch%d margin %.1f thigh3 %.1f thigh4 %.1f knee %.1f\n",z,(unsigned)limit_hits-h0,limit_ch,minm,tq3,tq4,kn); }
 {float w=y_step; cmd("step 25"); ck("step refused outside the X",y_step==w);} cmd("stand"); cmd("step 32"); cmd("save"); y_step=5; setup(); ck("step comes back after power-off",fabs(y_step-32)<0.1);
 {auto fail=[&](int ms){int a=ch5;ch1=ch2=ch4=ch5=1500;run(ms);ch5=a;};
  cmd("x");ch1=ch2=ch4=1500;feed=true;ch5=1000;run(300);cmd("x");ch5=2000;run(9000);ck("NOSIG: stands normally first",mode==STANDING&&isx());
  cmd("x");run(500);fail(600);run(9000);ck("NOSIG: 0.6 s of all 1500 does not make it stand by itself",mode==OFF&&off());
  fail(5000);run(9000);ck("NOSIG: 5 s of all 1500 does not make it stand by itself",mode==OFF&&off());
  ch5=1000;run(300);ch5=2000;run(9000);ck("NOSIG: switch up then down still stands",mode==STANDING);
  fail(600);run(3000);ck("NOSIG: 0.6 s blip while standing keeps standing",mode==STANDING&&rc_driving);
  fail(9000);ck("NOSIG: controller off = sits",mode==SITTING);run(9000);ck("NOSIG: controller back with switch down = stays sitting",mode==SITTING);
  ch5=1000;run(300);ch5=2000;run(9000);ck("NOSIG: stands after switch cycle",mode==STANDING);
  ch2=1900;run(2000);fail(12000);ck("NOSIG: controller off mid-walk = sits",mode==SITTING);ch5=1000;run(500);cmd("x");
  auto turn=[&](int to){int from=ch5;for(int i=1;i<=32;i++){ch5=from+(to-from)*i/32;run(50);}};
  turn(1650);run(6000);ck("KNOB: stopping in the middle does not stand",mode==OFF&&off());
  turn(2000);run(9000);ck("KNOB: turned slowly up = stands",mode==STANDING&&isx());
  turn(1400);run(4000);ck("KNOB: back to the middle keeps standing",mode==STANDING&&rc_driving);
  ch2=1900;run(3000);ck("KNOB: still drives",!isx());ch2=1500;run(12000);
  turn(1000);run(6000);ck("KNOB: turned slowly down = sits",mode==SITTING);
  turn(2000);run(9000);ck("KNOB: up again = stands",mode==STANDING);turn(1000);run(6000);cmd("x");}
 feed=false; cmd("x"); cmd("flipw 1");cmd("flipt 1");cmd("save");flip_walk=flip_turn=false;setup();ck("flips come back after power-off",flip_walk&&flip_turn);
 printf("FAILED %d\n",bad); return bad; }
