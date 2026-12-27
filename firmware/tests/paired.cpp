#include "reflex.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
using namespace alice;
// Replay in simulated microseconds. Use the actual two firmware codecs and policy classes.
static void check(bool ok,int line){
 if(!ok){fprintf(stderr,"paired replay failed on line %d\n",line);exit(1);}
}
#define REQUIRE(x) check(bool(x),__LINE__)
int main(){
 OwnerTrack known;
 Receiver intent,status,attitude;
 Safety local;Companion upperBody;
 Input x;x.sensors=true;x.soc=95;x.v=13.5f;
 for(int &v:x.mm)v=100;
 float arm[8]={},load[8]={},head[6]={};
 int accepted=0,corrupted=0,stale=0;
 printf("us,mode,flags,owner,velocity,shift,torso_mode,eye,arm_command,crank1,antenna1\n");
 for(int tick=0;tick<2000;tick++){
  uint32_t now=1000+2000*tick;
  uint8_t seq=tick/5;
  bool loss=tick>=1000&&tick<1100;
  bool bad=tick>=1200&&tick<1300;
  if(tick%5==0&&!loss){
   if(tick<650||tick>=850){
    known.identified=now;known.distance=1.4f;known.bearing=-.15f;
   }
   Frame msg=known.intent(now,seq,1.4f,true,tick>=1500&&tick<1600,-.1f);
   REQUIRE(intent.accept(INTENT,msg,now));
   REQUIRE(!intent.accept(INTENT,msg,now+1));
  }
  x.link=intent.fresh(now);x.owner=x.link&&(intent.last.d[4]&1);
  x.vel=intent.last.get(0)*.001f;x.yaw=intent.last.get(2)*.001f;x.fold=x.link&&(intent.last.d[4]&2);
  x.mm[0]=tick>=150&&tick<175?280:100;
  x.mm[3]=tick>=200&&tick<225?280:100;
  x.gravity=tick>=250&&tick<275?.1f:1.f;
  x.soc=tick<500?95:tick<1650?12:5;
  x.v=tick<500?13.5f:tick<1650?12.2f:10.34f;
  x.supported=tick>1800;
  local.step(x);
  if(x.mm[0]>135||x.mm[3]>135||x.gravity<.45f||!x.link)
   REQUIRE(local.brake&&!local.allow_heavy_arm_lift&&local.velocity==0);
  if(tick>=500)REQUIRE(!local.allow_heavy_arm_lift);
  if(tick%5)continue;
  if(!loss){
   Frame s=local.status(x,seq),a;a.put(0,15);a.put(2,-10);a.seal(ATTITUDE,seq);
   if(bad){s.d[1]^=LIFT;REQUIRE(!status.accept(STATUS,s,now));corrupted++;}
   else {REQUIRE(status.accept(STATUS,s,now));accepted++;}
   REQUIRE(attitude.accept(ATTITUDE,a,now));
  }
  bool valid=status.fresh(now)&&attitude.fresh(now);
  if(!valid)stale++;
  Mode mode=valid?Mode(status.last.d[0]):FAULT;
  uint8_t flags=valid?status.last.d[1]:uint8_t(TUCK|BRAKE);
  upperBody.update(now,mode,flags,attitude.last.get(0)*.001f,attitude.last.get(2)*.001f,head,arm,load);
  if(!valid||local.brake||tick>=500){
   REQUIRE(!(flags&LIFT)&&upperBody.goals[0]==0);
  }else REQUIRE(upperBody.goals[0]>0);
  if(!valid||x.gravity<.45f)REQUIRE(upperBody.mood==TUCKED&&upperBody.goals[8]<-1);
  if(tick==600)REQUIRE(upperBody.mood==HUNGER&&local.velocity>0);
  if(tick==800)REQUIRE(local.brake&&local.velocity==0&&!x.owner);
  if(tick==900)REQUIRE(x.owner&&local.velocity>0);
  if(tick==1500)REQUIRE(local.brake&&mode==MODE_FOLD_TO_CARRY&&upperBody.mood==SLEEP&&!(flags&LOCKED));
  if(tick>=1650)REQUIRE(mode==MODE_AUTO_PARK_0W&&local.brake&&bool(flags&PARKED)==x.supported);
  printf("%u,%u,%u,%u,%.4f,%.4f,%u,%u,%.5f,%.6f,%.6f\n",now,unsigned(local.mode),unsigned(flags),unsigned(x.owner),
    local.velocity,local.shift,unsigned(mode),unsigned(upperBody.mood),upperBody.goals[0],upperBody.goals[8],upperBody.goals[14]);
 }
 REQUIRE(accepted==360&&corrupted==20&&stale>0);
 fprintf(stderr,"status_ok=%d crc_rejected=%d stale=%d\n",accepted,corrupted,stale);
}
