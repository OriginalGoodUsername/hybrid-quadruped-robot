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
int lo[16],hi[16],prev[16]; int maxstep=0; bool drop_rc=true; int ch1=1500,ch6=1000,ch5=1000,ch2=1500,ch3=1000,ch4=1500; bool feed=false; int kill_at=-1;
void frame(){SpiderPacket p={{'S','P','D','1'},{(uint16_t)ch1,(uint16_t)ch2,(uint16_t)ch3,(uint16_t)ch4,(uint16_t)ch5,(uint16_t)ch6}};on_radio(0,(uint8_t*)&p,sizeof p);}
int spun=0;void note();
bool spy_on=false,folded=false;double reach_t=0,reach_k=0;   // how far a foot on the floor is from the thigh joint and from the knee, belly 35 mm below the joints
void spy(){if(!spy_on||mode==OFF)return;if(joint_mode&&joint_now(0,0)<-50)folded=true;if(!folded)return;for(int l=0;l<4;l++){double t,k;if(joint_mode){t=-joint_now(l,0);k=joint_now(l,1);}else{float a,b,c;cartesian_to_polar(a,b,c,site_now[l][0],site_now[l][1],site_now[l][2]);t=a-90;k=b;}
 double u=t*M_PI/180,q=(180-k-t)*M_PI/180,kr=length_a*cos(u),r=kr+length_b*cos(q),z=-length_a*sin(u)+length_b*sin(q);if(z>35){reach_t=max(reach_t,fabs(r));reach_k=max(reach_k,fabs(r-kr));}}}
void delay(int ms){for(int k=0;k<ms;k++){now_++; if(cut_at==(int)now_)bus_mode=1; if(kill_at==(int)now_)Serial.in+="x\n"; if(feed&&now_%20==0)frame(); if(now_%20==0){servo_service();wheel_service();balance();note();spy();for(int c=0;c<16;c++)if(pw[c]!=4096&&pw[c]){if(prev[c]&&prev[c]!=4096)maxstep=max(maxstep,abs(pw[c]-prev[c]));prev[c]=pw[c];lo[c]=lo[c]?(lo[c]<pw[c]?lo[c]:pw[c]):pw[c];hi[c]=max(hi[c],pw[c]);}else prev[c]=0;}}}
void run(int ms){uint32_t e=now_+ms;while((int)(e-now_)>0)loop();}
int bad=0; void ck(const char*n,bool ok){printf("%s %s\n",ok?"PASS":"FAIL",n);bad+=!ok;}
bool off(){for(int c:{0,1,2,4,5,6,8,9,10,12,13,14})if(pw[c]!=4096)return false;return true;}
void cmd(const char*s){uint32_t t=now_;Serial.in+=std::string(s)+"\n";run(20);printf("   [%s] %.1fs\n",s,(now_-t)/1000.);}

bool said(const char*w){return Serial.out.find(w)!=std::string::npos;}

int P(int m){int a=(int[]){A0,A1,A3,A6}[m],i=D2+2*m,j=i+1; if(pin_[i]&&pin_[j])return 9999; return pin_[i]?pin_[a]:pin_[j]?-pin_[a]:0;}
bool still(){for(int m=0;m<4;m++)if(P(m))return false;return true;}
int step_max=0; void note(){static int was[4]; for(int m=0;m<4;m++){int d=abs(P(m)-was[m]); if(mode==CAR&&d>step_max)step_max=d; was[m]=P(m);} if(mode!=CAR&&!still())spun++;}
bool incar(){if(mode!=CAR||!joint_mode||joint_mix<1)return false;for(int l=0;l<4;l++)if(fabs(joint_now(l,0)-car_pose.thigh[l])>.01||fabs(180+joint_now(l,0)-joint_now(l,1)-car_pose.shin[l])>.01)return false;return true;}
// robot motion from the four wheels: least squares, forward / right / turn right
void motion(double&f,double&r,double&t){double w[4];for(int l=0;l<4;l++){int m=wheels.motor[l];w[l]=P(m)*wheels.dir[l];} f=(w[0]+w[1]-w[2]-w[3])/4;r=(-w[0]+w[1]-w[2]+w[3])/4;t=-(w[0]+w[1]+w[2]+w[3])/4;}
bool goes(double F,double R,double T){double f,r,t;motion(f,r,t);auto k=[](double a,double b){return b==0?fabs(a)<8:a*b>40;};return k(f,F)&&k(r,R)&&k(t,T);}
int main(){ prefs.putBool("gait",false);x_walk=false;Serial.echo=false; float tr[16]={-60,28,6,0,67,7,38,0,-54,17,24,0,60,22,27,0};prefs.d.assign((char*)tr,64);prefs.putFloat("push",4);
 setup();run(300);ck("CAR: wheels still at boot",still()&&off());
 cmd("m 2 120");run(200);ck("CAR: m spins only that motor",P(2)==120&&!P(0)&&!P(1)&&!P(3)&&off());run(1200);ck("CAR: motor test stops after 1 s",still());
 cmd("m 1 -90");run(100);ck("CAR: motor test backwards",P(1)==-90);cmd("x");run(40);ck("CAR: x stops a motor test",still());
 cmd("car");ck("CAR: refused with servos off",mode==OFF);
 cmd("mall");run(200);ck("CAR: mall spins all four",P(0)==150&&P(1)==150&&P(2)==150&&P(3)==150);run(2500);ck("CAR: mall still going at 2.7 s",P(0)==150);run(500);ck("CAR: mall stops after 3 s",still());
 cmd("mall -100");run(100);ck("CAR: mall backwards",P(0)==-100&&P(3)==-100);cmd("x");run(40);ck("CAR: x stops mall",still());cmd("m 0");run(100);ck("CAR: m is one motor again",P(0)==150&&!P(1));run(1100);
 cmd("cal");{int a=pw[5],b=pw[14];cmd("m 3 150");run(200);ck("CAR: wheel test works in the 90 pose, legs hold",P(3)==150&&mode==CAL&&pw[5]==a&&pw[14]==b);run(1200);ck("CAR: and stops",still()&&mode==CAL);}cmd("x");
 cmd("stand");cmd("m 0");run(100);ck("CAR: wheel test refused while standing",still());cmd("x");spun=0;
 for(const char*g:{"gain 1.2","gain 1.35"}){cmd(g);cmd("stand");unsigned h=limit_hits;step_max=0;maxstep=0;cmd("car");ck("CAR: gets into the car pose",incar());run(300);cmd("stand");ck("CAR: stand goes back to the X",mode==STANDING&&site_now[0][0]==x_stand);printf("CARPOSE %s: joint limits %u (ch %d), max step %d\n",g,(unsigned)limit_hits-h,limit_ch,maxstep);ck("CAR: no joint limit",limit_hits==h);cmd("x");}
 cmd("stand");cmd("f 1");cmd("car");ck("CAR: from a walk pose",incar());cmd("m 0");cmd("sit");ck("CAR: sit works",mode==SITTING);run(50);cmd("x");
 // controller
 ch5=1000;ch6=1000;feed=true;run(300);ch5=2000;run(9000);ck("CAR RC: stands as spider",mode==STANDING);spun=0;
 ch6=2000;ch2=1900;run(9000);ck("CAR RC: knob gives car",incar());ck("CAR RC: stick held while changing does not drive",still());ch2=1500;run(200);
 struct{const char*n;int*c;int v;double F,R,T;}k[]={{"forward",&ch2,2000,1,0,0},{"back",&ch2,1000,-1,0,0},{"turn right",&ch1,2000,0,0,1},{"turn left",&ch1,1000,0,0,-1},{"slide right",&ch4,2000,0,1,0},{"slide left",&ch4,1000,0,-1,0}};
 for(auto&q:k){*q.c=q.v;run(700);char b[60];sprintf(b,"CAR RC: %s",q.n);bool g=goes(q.F,q.R,q.T);*q.c=1500;run(600);ck(b,g&&still());}
 step_max=0;ch2=2000;run(600);int top=0;for(int m=0;m<4;m++)top=max(top,abs(P(m)));ck("CAR RC: full stick = power limit",top==180);ch2=1000;run(900);ck("CAR RC: power changes gradually",step_max<=15);ch2=1600;run(500);ck("CAR RC: inside the deadband = still",still());ch2=1500;
 cmd("wheel 1 3 -1");ck("CAR: swapping wheels keeps all four motors",wheels.motor[1]==3&&wheels.motor[3]==1&&wheels.dir[1]==-1);ch2=2000;run(600);ck("CAR RC: forward after swapping",goes(1,0,0));
 feed=false;run(700);ck("CAR RC: signal lost = wheels stop in 0.7 s",still());run(6000);ck("CAR RC: then sits",mode==SITTING);feed=true;run(3000);ck("CAR RC: signal back does not move it",mode==SITTING&&still());ch2=1500;
 ch5=1000;run(300);ch5=2000;run(16000);ck("CAR RC: knob cycle = up and back to car",incar());
 ch2=2000;run(500);ch1=ch2=ch4=1500;ch5=1509;run(600);ck("CAR RC: failsafe stops the wheels, stays in place",still()&&mode==CAR);ch5=2000;
 ch2=2000;run(500);cmd("x");run(30);ck("CAR: x stops wheels and servos",still()&&off());ch2=1500;run(500);ck("CAR: stays off",off()&&still());
 ch6=1000;ch5=1000;run(300);ch5=2000;run(9000);ch6=2000;run(9000);ch6=1500;run(500);ck("CAR RC: knob in the middle keeps the car",mode==CAR);ch6=1000;run(9000);ck("CAR RC: knob back = spider in the X",mode==STANDING&&site_now[0][0]==x_stand);
 ch6=2000;run(9000);ch5=1000;run(6000);ck("CAR RC: sit knob from the car",mode==SITTING);feed=false;ck("CAR: wheels never turned outside car mode",spun==0);
 cmd("x");cmd("carpose 8 25");cmd("power 140");cmd("spd 1.1");cmd("save");wheels={{0,1,2,3},{1,1,1,1},180};car_pose.thigh[0]=0;typed_speed=.3;setup();ck("CAR: wheel setup comes back after power-off",wheels.motor[1]==3&&wheels.dir[1]==-1&&wheels.top==140&&car_pose.thigh[0]==8&&car_pose.shin[3]==25&&fabs(typed_speed-1.1)<.01);
 // walking speeds
 cmd("x");cmd("swing 6");cmd("body 2.5");cmd("save");leg_move_speed=8;body_move_speed=2;setup();ck("SPEED: swing and body come back after power-off",fabs(leg_move_speed-6)<.01&&fabs(body_move_speed-2.5)<.01);
 cmd("swing 99");cmd("body 0");ck("SPEED: kept inside safe limits",leg_move_speed==10&&body_move_speed==1);prefs.putFloat("swing",NAN);prefs.putFloat("body",50);setup();ck("SPEED: damaged values are ignored",leg_move_speed==8&&body_move_speed==2);
 cmd("spd 0.9");cmd("stand");{uint32_t t0=now_;cmd("f 1");ck("SPEED: first step from the X in under 5.5 s",now_-t0<5500&&mode==STANDING);}cmd("x");
 // speed balance: motors 0 and 3 are the fast ones
 cmd("x");wheels={{0,1,2,3},{1,1,-1,1},255};cmd("bal 0 40 52");cmd("bal 3 40 52");cmd("save");bal={{60,60,60,60},{255,255,255,255}};setup();ck("BAL: comes back after power-off",bal.lo[0]==40&&bal.hi[3]==52&&bal.hi[1]==255);
 ck("BAL: full, half and stop map right",wheel_power(0,255)==52&&wheel_power(0,-255)==-52&&wheel_power(1,255)==255&&wheel_power(0,0)==0&&wheel_power(0,60)==40&&wheel_power(1,-140)==-140);
 ch5=1000;ch6=1000;feed=true;run(300);ch5=2000;run(9000);ch6=2000;run(9000);ch2=2000;run(700);ck("BAL: full stick, fast 52, slow 255",incar()&&abs(P(0))==52&&abs(P(3))==52&&abs(P(1))==255&&abs(P(2))==255);
 ck("BAL: every wheel pushes forward",P(0)>0&&P(1)>0&&P(2)>0&&P(3)<0);
 cmd("m 0 90");ck("BAL: a wheel test stays raw power",P(0)==90&&P(1)==0);run(1500);ck("BAL: driving comes back after a test",abs(P(0))==52);ch2=1500;run(700);ck("BAL: stops",still());
 ch2=2000;{int k0=0,k1=0,late=0;for(int i=0;i<40;i++){run(20);k0=max(k0,abs(P(0)));k1=max(k1,abs(P(1)));if(i>8)late=max(late,abs(P(0)));}ck("KICK: low power motor gets a short push, then its balanced power",k0==110&&late==52&&k1==255);}
 ch2=1000;run(700);ck("KICK: reverse ends at the balanced power",P(0)==-52&&P(1)==-255);ch2=1500;run(700);ck("KICK: nothing left at rest",still());
 {Balance o=bal;cmd("bal 0 90 50");cmd("bal 7 10 20");cmd("bal 1 10 300");ck("BAL: bad values refused",!memcmp(&o,&bal,sizeof(o)));}
 // left stick up = more power for the fast motors only
 cmd("bal 0 75 100");cmd("bal 3 78 104");ch2=2000;run(700);ck("BOOST: stick down = the saved balance",abs(P(0))==100&&abs(P(3))==104&&abs(P(1))==255);
 ch3=1500;run(300);{int a=abs(P(0)),b=abs(P(3));ck("BOOST: halfway = in between, slow motors unchanged",a>160&&a<200&&b>160&&b<200&&abs(P(1))==255&&abs(P(2))==255);}
 ch3=2000;run(300);ck("BOOST: stick up = full power, still forward",abs(P(0))==255&&abs(P(3))==255&&goes(1,0,0));
 {bool mono=true;for(int b=0;b<=10;b++){wheel_boost=b/10.0;int q=0;for(int w=0;w<=255;w++){int v=wheel_power(0,w);mono=mono&&v>=q&&v<=255;q=v;}}ck("BOOST: more stick is never less power",mono);}
 ch2=1500;run(900);ck("BOOST: left stick alone does not drive",still());ch3=1000;run(100);
 feed=false;ch6=1500;cmd("x");prefs.xb["bal"][1]=0x7f;bal={{60,60,60,60},{255,255,255,255}};setup();ck("BAL: a damaged balance is ignored",bal.lo[0]==60&&bal.hi[0]==255);
 prefs.xb["wheels"][0]=9;wheels={{0,1,2,3},{1,1,1,1},180};setup();ck("CAR: a damaged wheel setup is ignored",wheels.motor[0]==0&&wheels.motor[1]==1);
 cmd("stand");bus_mode=0;cmd("car");feed=true;ch5=1000;run(4000);bus_mode=1;run(500);ck("CAR: servo board lost = wheels stop",mode==OFF&&still());
 // steeper car poses: the real knees turn further than asked
 for(const char*c:{"carpose 10 35","carpose 15 40","carpose 15 45","carpose 20 50","carpose 25 38","carpose 30 43"}){bus_mode=0;feed=false;cmd("x");gain=1.35;cmd(c);cmd("stand");unsigned h=limit_hits;maxstep=0;cmd("car");bool in=mode==CAR;cmd("stand");printf("CARPOSE %s: limits %u max step %d\n",c,(unsigned)limit_hits-h,maxstep);char b[60];sprintf(b,"POSE: %s there and back",c);ck(b,in&&mode==STANDING&&limit_hits==h);}cmd("x");
 // one pose per leg
 {const char*S[]={"carleg 0 36 33","carleg 1 46 47","carleg 2 28 28","carleg 3 39 42"};cmd("x");gain=1.35;for(auto c:S)cmd(c);cmd("save");CarPose want=car_pose;ck("LEGPOSE: each leg keeps its own",want.thigh[0]==36&&want.shin[0]==33&&want.thigh[1]==46&&want.shin[1]==47&&want.thigh[2]==28&&want.shin[2]==28&&want.thigh[3]==39&&want.shin[3]==42);
 cmd("carpose 5 20");setup();ck("LEGPOSE: comes back after power-off",!memcmp(&want,&car_pose,sizeof(want)));
 cmd("carleg 4 10 10");cmd("carleg 1 50 10");cmd("carleg 1 10 80");cmd("carleg 1 10");cmd("carpose 41 10");ck("LEGPOSE: bad values refused",!memcmp(&want,&car_pose,sizeof(want)));
 const float T[16]={-60,28,6,0,67,7,38,0,-54,17,24,0,60,22,27,0};float keep[16];memcpy(keep,trim_deg,sizeof(keep));memcpy(trim_deg,T,sizeof(T));push=4;
 cmd("stand");unsigned h=limit_hits;maxstep=0;cmd("car");bool in=mode==CAR;run(200);cmd("carleg 3 39 46");cmd("carleg 3 39 42");in=in&&mode==CAR;cmd("stand");cmd("car");cmd("sit");ck("LEGPOSE: there and back with this robot's trims, inside every servo limit",in&&mode==SITTING&&!joint_mode&&limit_hits==h&&maxstep<=20);printf("CARPOSE per leg: limits %u ch %d max step %d\n",(unsigned)limit_hits-h,limit_ch,maxstep);cmd("x");memcpy(trim_deg,keep,sizeof(keep));push=0;
 memcpy(trim_deg,T,sizeof(T));push=4;cmd("stand");for(int c=0;c<16;c++){lo[c]=9999;hi[c]=0;}cmd("car");ck("KNEE: only the two tested knees go past 2500 us, never past 2750",hi[14]>614&&hi[14]<=675&&hi[6]<=675&&hi[13]<=614&&hi[5]<=614&&lo[10]>=123&&lo[2]>=123);
 kill_at=now_+700;cmd("sit");ck("KNEE: x halfway stops it",off()&&mode==OFF);kill_at=-1;cmd("stand");ck("KNEE: stands normally afterwards",mode==STANDING&&!joint_mode&&isx());cmd("f 1");ck("KNEE: and walks",mode==STANDING);cmd("x");memcpy(trim_deg,keep,sizeof(keep));push=0;
 prefs.xb["carl"][3]=0x7f;prefs.putFloat("cart",25);prefs.putFloat("cars",38);setup();ck("LEGPOSE: damaged or missing falls back to the old single pose",car_pose.thigh[2]==25&&car_pose.shin[1]==38);}
 // folding: the body lies on its belly while the knees fold, whatever pose it came from
 {const float T[16]={-60,28,6,0,67,7,38,0,-54,17,24,0,60,22,27,0};float keep[16];memcpy(keep,trim_deg,sizeof(keep));memcpy(trim_deg,T,sizeof(T));push=4;gain=1.35;bus_mode=0;feed=false;const char*L[]={"carleg 0 36 33","carleg 1 46 47","carleg 2 28 28","carleg 3 39 42"};cmd("x");for(auto c:L)cmd(c);
  for(const char*f:{"x","car","sit","f 1","l 1"}){cmd("stand");cmd(f);unsigned h=limit_hits;maxstep=0;spy_on=true;folded=false;reach_t=reach_k=0;cmd("stand");spy_on=false;char b[90];sprintf(b,"FOLD: stand after '%s' ends in the X, no servo limit, no jump",f);printf("   after %-4s thigh lever %.0f knee lever %.0f mm, max step %d\n",f,reach_t,reach_k,maxstep);ck(b,mode==STANDING&&!joint_mode&&isx()&&limit_hits==h&&maxstep<=20);sprintf(b,"FOLD: light load after '%s'",f);ck(b,folded&&reach_t<90&&reach_k<55);}
  cmd("car");kill_at=now_+1500;cmd("stand");ck("FOLD: x halfway stops it",off()&&mode==OFF);kill_at=-1;cmd("stand");ck("FOLD: stands afterwards",isx()&&mode==STANDING);cmd("fold 90");ck("FOLD: limited to 53",fold_up==53);cmd("fold 45");cmd("save");fold_up=50;setup();ck("FOLD: saved",fold_up==45);prefs.putFloat("fold",NAN);setup();ck("FOLD: damaged value ignored",fold_up==53);cmd("x");memcpy(trim_deg,keep,sizeof(keep));push=0;}
 // "reach": one knee creeps past its end, nothing else moves
 {bus_mode=0;feed=false;cmd("x");bool only=true,ended=true,far=true;for(int l=0;l<4;l++){int ch=servo_pin[l][1];for(int c=0;c<16;c++){lo[c]=9999;hi[c]=0;}char b[30];sprintf(b,"reach %d 300",l);cmd(b);
  bool up=cal_table[ch][4]>cal_table[ch][2];far=far&&(up?hi[ch]==687:lo[ch]==49);for(int c=0;c<16;c++)if(c!=ch&&lo[c]<4096)only=false;ended=ended&&off();}
  ck("REACH: goes 300 us past the end and no further",far);ck("REACH: only that knee is on",only);ck("REACH: off afterwards",ended&&mode==OFF);
  cmd("stand");int w=pw[14];cmd("reach 0 100");ck("REACH: refused while standing",mode==STANDING&&pw[14]==w);cmd("x");for(int c=0;c<16;c++){lo[c]=9999;hi[c]=0;}cmd("reach 0 301");cmd("reach 4 50");cmd("reach 0 -5");ck("REACH: bad values refused",lo[14]==9999||lo[14]==4096);
  kill_at=now_+1500;cmd("reach 0 300");ck("REACH: x stops it",off());kill_at=-1;}
 // which poses fit this robot's servos
 bus_mode=0;feed=false;gain=1.35;for(int th:{0,5,10,15,20,30})for(int sh:{0,10,15,20,25,30}){int hit=0;for(int l=0;l<4;l++){unsigned h=limit_hits;polar_to_servo(l,90-th,180+th-sh,45,1);hit|=(limit_hits!=h)<<l;}printf("FIT thigh %2d shin %2d: %s%s%s%s%s\n",th,sh,hit?"":"ok",hit&1?"RF ":"",hit&2?"RB ":"",hit&4?"LF ":"",hit&8?"LB ":"");}
 printf("FAILED %d\n",bad);return bad;}
