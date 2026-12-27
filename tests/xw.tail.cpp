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
double gy=0,gt=0;bool gon=false;void track(){static double q[4][3];static bool was=false;double sy=0,st=0;int n=0;for(int l=0;l<4;l++){double X=(l<2?1:-1)*(length_side/2+site_now[l][0]),Y=(l%2?-1:1)*(length_side/2+site_now[l][1]),Z=site_now[l][2];if(gon&&was&&Z>z_default-.01&&q[l][2]>z_default-.01){sy-=Y-q[l][1];st-=(X*(Y-q[l][1])-Y*(X-q[l][0]))/(X*X+Y*Y);n++;}q[l][0]=X;q[l][1]=Y;q[l][2]=Z;}was=gon;if(n){gy+=sy/n;gt+=st/n*180/M_PI;}}
void fold_spy();int rel_at=-1;int*rel_ch=0;void delay(int ms){for(int k=0;k<ms;k++){now_++;spy();if(rel_at==(int)now_&&rel_ch)*rel_ch=1500; if(kill_at==(int)now_)Serial.in+="x\n"; if(feed&&now_%20==0)frame(); if(now_%20==0){servo_service();track();fold_spy();balance();loads();for(int c=0;c<16;c++)if(pw[c]!=4096&&pw[c]){if(prev[c]&&prev[c]!=4096)maxstep=max(maxstep,abs(pw[c]-prev[c]));prev[c]=pw[c];lo[c]=lo[c]?(lo[c]<pw[c]?lo[c]:pw[c]):pw[c];hi[c]=max(hi[c],pw[c]);}else prev[c]=0;}}}
void run(int ms){uint32_t e=now_+ms;while((int)(e-now_)>0)loop();}
int bad=0; void ck(const char*n,bool ok){printf("%s %s\n",ok?"PASS":"FAIL",n);bad+=!ok;}
bool off(){for(int c:{0,1,2,4,5,6,8,9,10,12,13,14})if(pw[c]!=4096)return false;return true;}
void cmd(const char*s){uint32_t t=now_;Serial.in+=std::string(s)+"\n";run(20);printf("   [%s] %.1fs\n",s,(now_-t)/1000.);}



// how the legs move while folding: highest foot and lowest leg point while the shin still points out, mm below the thigh joint
double top=99,deep=-99;bool up_[4];bool fon=false;double far_=0,far0[4],quick=0,last_[4];int still=0,stillmax=0;void fold_spy(){if(!fon||!joint_mode){for(double&v:last_)v=0;return;}double mv=0;for(int l=0;l<4;l++){{double T=joint_now(l,0)*M_PI/180,Q=(180+joint_now(l,0)-joint_now(l,1))*M_PI/180,R=length_a*cos(T)+length_b*cos(Q),Z=length_a*sin(T)+length_b*sin(Q);static double lz[4];if(last_[l]){quick=fmax(quick,fabs(R-last_[l])*50);mv=fmax(mv,hypot(R-last_[l],Z-lz[l])*50);}else far0[l]=R;last_[l]=R;lz[l]=Z;far_=fmax(far_,R-far0[l]);}double t=joint_now(l,0),k=joint_now(l,1),q=(180+t-k)*M_PI/180,z=length_a*sin(t*M_PI/180);double tip=z+length_b*sin(q),wh=z+(length_b-17)*sin(q)+19*cos(q);top=fmin(top,tip);double lowest=fmax(tip,wh);if(lowest<32)up_[l]=true;if(q<50*M_PI/180&&up_[l])deep=fmax(deep,lowest);}still=mv<15?still+1:0;stillmax=max(stillmax,still);}
int main(){
 setup();run(500);Serial.echo=false;for(auto q:{"t 0 -60","t 1 28","t 2 6","t 4 67","t 5 7","t 6 38","t 8 -54","t 9 17","t 10 24","t 12 60","t 13 22","t 14 27","gain 1.35","push 4","lift 25","spd 0.9","body 3","swing 6","carleg 0 40 37","carleg 1 50 51","carleg 2 32 32","carleg 3 43 46"})cmd(q);cmd("stand");
 ck("XW: the X walk is on by default",x_walk);
 for(auto c:{"f 1","b 1","l 1","r 1","f 4"}){gy=gt=0;x_walk=false;cmd("stand");go_walk_stance();gy=gt=0;gon=true;cmd(c);gon=false;double oy=gy,ot=gt;cmd("stand");x_walk=true;
  unsigned h=limit_hits;minm=1e9;air2=0;maxstep=0;tq3=tq4=kn=0;gy=gt=0;gon=true;uint32_t a=now_;cmd(c);gon=false;double w=(now_-a)/1000.;
  printf("XWALK %s: old %.0f mm %.0f deg, new %.0f mm %.0f deg, %.2f s, margin %.1f, load %.1f/%.1f, step %d\n",c,oy,ot,gy,gt,w,minm,fmax(tq3,tq4),kn,maxstep);
  char b[90];sprintf(b,"XW: '%s' X to X, balanced, one foot up, gentle, no servo limit",c);ck(b,isx()&&mode==STANDING&&minm>19.5&&!air2&&maxstep<=20&&limit_hits==h);
  sprintf(b,"XW: '%s' goes the same way as the old walk",c);ck(b,(fabs(oy)>10?gy*oy>0&&fabs(gy)>30:fabs(gy)<5)&&(fabs(ot)>10?gt*ot>0:true)&&fmax(tq3,tq4)<14&&kn<25);}
 // FlySky
 cmd("x");feed=true;ch5=1000;run(300);ch5=2000;run(9000);ck("XW RC: stands",isx()&&mode==STANDING);
 struct{int*c;int v;const char*n;}K[]={{&ch2,2000,"forward"},{&ch2,1000,"back"},{&ch1,1000,"left"},{&ch1,2000,"right"},{&ch4,1000,"left, left stick"}};
 for(auto&k:K){minm=1e9;air2=0;gy=gt=0;gon=true;uint32_t a=now_;int*c=k.c;*c=k.v;rel_ch=c;rel_at=now_+120;run(20);while(!isx()&&now_-a<15000)run(20);double w=(now_-a)/1000.;run(40);double g1=gy,t1=gt;run(3000);gon=false;printf("XWALK flick %s: %.2f s, %.0f mm %.0f deg, 3 s later %.3f mm %.3f deg more, margin %.1f, two up %d, X %d\n",k.n,w,g1,t1,gy-g1,gt-t1,minm,air2,isx());char b[90];sprintf(b,"XW RC: flick %s = one round, back in the X in 3.5 s, then still",k.n);ck(b,isx()&&w<3.5&&fabs(g1-gy)<.01&&fabs(t1-gt)<.01&&fabs(g1)<50&&fabs(t1)<25&&(fabs(g1)>30||fabs(t1)>15)&&minm>19.5&&!air2);}
 {bool ok=true;double worst=0;for(int d:{400,1500,2900,3100,4400,5900,7000}){minm=1e9;ch2=2000;rel_ch=&ch2;rel_at=now_+d;uint32_t e=now_+d;while(ch2!=1500)run(20);while(!isx()&&now_-e<15000)run(20);double w=((int)(now_-e))/1000.;worst=fmax(worst,w);ok=ok&&isx()&&mode==STANDING&&minm>19.5;run(200);}printf("XWALK let go any time: X within %.2f s\n",worst);ck("XW RC: let go at any moment = in the X within 3.2 s",ok&&worst<3.2);}
 {ch2=2000;run(3000);ch2=1500;ch1=1000;minm=1e9;air2=0;run(3000);ch1=2000;run(3000);ch1=1500;ch2=1000;run(3000);ch2=1500;run(4000);ck("XW RC: changing direction without stopping stays balanced",isx()&&minm>19.5&&!air2);}
 ch2=2000;run(3000);ch5=1000;run(6000);ch2=1500;ck("XW RC: knob to sit while walking sits",mode==SITTING);ch5=2000;run(9000);ck("XW RC: and stands again",isx()&&mode==STANDING);minm=1e9;ch2=2000;run(100);ch2=1500;run(4000);ck("XW RC: walks after that",isx()&&minm>19.5);
 ch2=2000;run(3000);feed=false;run(9000);ck("XW RC: signal lost sits",mode==SITTING);ch2=1500;ch5=1000;feed=true;run(300);
 cmd("stand");kill_at=now_+1200;cmd("f 3");ck("XW: x mid-walk turns the servos off",off()&&mode==OFF);kill_at=-1;cmd("stand");minm=1e9;cmd("f 1");ck("XW: stands and walks after x",isx()&&minm>19.5);
 cmd("gait 0");ck("XW: gait 0 = the old walk",!x_walk);cmd("f 1");ck("XW: old walk ends in the walking stance",!in_x());cmd("gait 1");ck("XW: no switching in the middle of the old walk",!x_walk);cmd("stand");cmd("gait 1");cmd("save");x_walk=false;setup();ck("XW: choice is saved",x_walk);cmd("x");
 // car to spider: the feet glide in just above the floor
 for(auto c:{"car","sit","x"}){cmd("stand");cmd(c);unsigned h=limit_hits;maxstep=0;top=99;deep=-99;for(bool&u:up_)u=false;fon=true;far_=quick=0;still=stillmax=0;uint32_t a=now_;lo[1]=9999;cmd("stand");fon=false;ck("GLIDE: left front thigh servo stays above 580 us",lo[1]*1e6/60/4096>580);printf("GLIDE feet: %.0f mm further out, top speed %.0f mm/s, longest pause %.2f s\n",far_,quick,stillmax*.02);if(c==std::string("car")){char b[90];sprintf(b,"GLIDE: after '%s' the legs do not stretch out, snap in or pause",c);ck(b,far_<20&&quick<170&&stillmax<20);}printf("GLIDE after %s: %.1f s, highest foot %.0f, lowest %.0f mm below the joint (belly 35), step %d\n",c,(now_-a)/1000.,top,deep,maxstep);char b[90];sprintf(b,"GLIDE: stand after '%s' ends in the X, no limit, no jump",c);ck(b,isx()&&mode==STANDING&&limit_hits==h&&maxstep<=20);sprintf(b,"GLIDE: after '%s' the feet never point up, and once lifted they stay up while pointing out",c);ck(b,top>-5&&deep<35);}
 printf("FAILED %d\n",bad);return bad;}
