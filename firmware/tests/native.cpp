#ifdef NDEBUG
#undef NDEBUG
#endif
#include "reflex.h"
#include "cliff.h"
#include <stdio.h>
#include <assert.h>
#include <stdlib.h>
using namespace alice;
int main(){
 for(int k=-200;k<=200;k++){
  float v=k*.01f,limit=speedLimit(v);
  assert(limit>=0&&limit<=.35f&&limit*limit<=2*mu_g*fmaxf(0,lookahead-fabsf(v)*pipeline)+1e-6f);
  assert(limit*pipeline+limit*limit/(2*mu_g)<lookahead);
 }
 assert(speedLimit(NAN)==0&&speedLimit(INFINITY)==0);
 int zones[16];for(auto &z:zones)z=100;
 for(int k=0;k<4;k++){assert(cliffRange(zones)==100);zones[k]=280;}
 assert(cliffRange(zones)==280);zones[15]=0;assert(cliffRange(zones)==0);
 Input i;i.sensors=i.link=true;i.v=13;i.soc=80;
 i.vel=.2f;for(auto &x:i.mm)x=100;
 Safety a;a.step(i);assert(!a.brake&&a.allow_heavy_arm_lift);
 for(int j=0;j<4;j++){
  i.mm[j]=135;a.step(i);assert(!a.brake);
  i.mm[j]=280;a.step(i);assert(a.brake&&a.velocity==0&&a.shift*(j<2?-1:1)>0&&!a.allow_heavy_arm_lift);
  i.mm[j]=0;a.step(i);assert(a.brake&&a.mode==FAULT);
  i.mm[j]=100;
 }
 i.gravity=.2f;a.step(i);assert(a.brake&&a.tuck);i.gravity=1;
 i.roll=.55f;a.step(i);assert(a.brake&&a.tuck);i.roll=0;
 i.link=false;a.step(i);assert(a.brake&&!a.allow_heavy_arm_lift);i.link=true;
 i.soc=12;a.step(i);assert(a.hungry&&a.brake&&!a.allow_heavy_arm_lift);
 i.owner=true;i.soc=6;a.step(i);assert(a.velocity>0&&!a.allow_heavy_arm_lift);
 i.fold=true;a.step(i);assert(a.brake&&a.mode==MODE_FOLD_TO_CARRY&&!(a.flags&LOCKED));
 i.soc=5;a.step(i);assert(a.park&&a.brake&&!(a.flags&PARKED));
 i.supported=true;a.step(i);assert(a.flags&PARKED);
 i.soc=90;i.fold=i.supported=false;i.v=10.35f;Safety low;low.step(i);assert(low.park);
 i.v=11;i.amps=2;Safety loaded;loaded.step(i);assert(loaded.hungry);
 i.amps=.1f;i.v=12.2f;Safety rest;rest.step(i);assert(rest.hungry);
 i.pitch=NAN;rest.step(i);assert(rest.mode==FAULT&&rest.brake);
 Receiver r;auto f=a.status(i,255);assert(r.accept(STATUS,f,1));assert(!r.accept(STATUS,f,2));
 f.seal(STATUS,0);assert(r.accept(STATUS,f,10));assert(!r.fresh(60011));f.d[3]^=1;assert(!r.accept(STATUS,f,60012));
 float p[6]={},out[6]={},obs[12]={};p[2]=80;assert(!stewart(p,out));
 for(int n=0;n<10000;n++){obs[0]=float(n)/10000;locomotion(obs,out);for(float v:out)assert(isfinite(v)&&fabsf(v)<=1);}
 int32_t fr[128]={},lr[128]={};float angle=0;assert(!direction(fr,lr,64,angle));
 fr[40]=fr[47]=lr[40]=lr[49]=0x40000000;
 assert(direction(fr,lr,64,angle)&&fabsf(angle-.927295f)<1e-4f);
 Companion c;float h[6]={},arm[8]={},load[8]={};
 c.petAt=100;c.update(101,NORMAL,LIFT,0,0,h,arm,load);assert(c.mood==HAPPY);
 c.voiceAt=102;c.angle=angle;c.update(103,NORMAL,LIFT,0,0,h,arm,load);assert(c.mood==ALERTED&&fabsf(c.goals[8]-c.goals[9])>.01f);
 c.update(104,MODE_HUNGRY_SEEK_OWNER,BRAKE,0,0,h,arm,load);assert(c.mood==HUNGER);
 c.update(105,MODE_FOLD_TO_CARRY,BRAKE,0,0,h,arm,load);assert(c.mood==SLEEP&&fabsf(c.goals[8]+1.0567f)<.001f);
 arm[3]=.008f;load[3]=.8f;c.update(106,NORMAL,LIFT,0,0,h,arm,load);assert(c.goals[3]==arm[3]);
 Scan scan;uint8_t packet[47]={0x54,0x2c};packet[6]=244;packet[7]=1;packet[8]=64;
 for(int j=0;j<46;j++){packet[46]^=packet[j];for(int k=0;k<8;k++)packet[46]=(packet[46]<<1)^((packet[46]&128)?0x4d:0);}
 for(uint8_t v:packet)scan.push(v,.5f,0,200);
 assert(scan.seen==0);
 for(uint8_t v:packet)scan.push(v,0,0,300);
 assert(scan.seen==300&&scan.nearest==.5f);
 OwnerTrack owner;Receiver intent;
 auto none=owner.intent(250,0,1.2f,true,false,0);
 assert(!none.d[4]&&!none.get(0));
 owner.identified=100;owner.distance=1.2f;owner.bearing=.15f;
 auto follow=owner.intent(250,1,1.18f,true,false,-.1f);
 assert(intent.accept(INTENT,follow,250)&&follow.d[4]==1&&follow.get(0)>0&&follow.get(2)>0);
 assert(owner.intent(251,2,.4f,true,false,0).d[4]==0);
 assert(owner.intent(251,2,1.2f,false,false,0).d[4]==0);
 assert(owner.intent(251000,3,1.2f,true,false,0).d[4]==0);
 assert(owner.intent(251,2,1.2f,true,true,0).d[4]==2);
 Input followInput;followInput.sensors=followInput.link=followInput.owner=true;
 followInput.soc=11;followInput.v=12.15f;followInput.vel=follow.get(0)*.001f;
 for(auto &mm:followInput.mm)mm=100;
 Safety body;body.step(followInput);assert(body.hungry&&!body.allow_heavy_arm_lift&&body.velocity>0);
 followInput.mm[0]=280;body.step(followInput);assert(body.brake&&body.velocity==0);
 followInput.mm[0]=100;followInput.soc=4.5f;body.step(followInput);assert(body.park&&body.brake);
 followInput.soc=80;followInput.v=13;body.step(followInput);assert(body.park);
 Battery bat;bat.update(13.6f,0,0,2);assert(bat.soc>99);
 bat.update(13,2,36,2);assert(fabsf(bat.soc-99)<.01f);
 bat.update(13,-2,36,2);assert(bat.soc>99);
 auto bad=body.status(followInput,1);bad.d[1]|=LIFT;bad.seal(STATUS,1);assert(!r.accept(STATUS,bad,70000));
 assert(recent(12,UINT32_MAX-5,20)&&!recent(120,UINT32_MAX-5,20));
 puts("PASS");
 while(scanf("%f %f %f %f %f %f",p,p+1,p+2,p+3,p+4,p+5)==6){
  if(!stewart(p,out)){puts("unreachable");continue;}
  for(int i=0;i<6;i++)printf("%.9g%c",out[i],i==5?'\n':' ');
 }
}
