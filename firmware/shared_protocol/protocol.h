#pragma once
#include <stdint.h>
#include <math.h>
namespace alice {
constexpr int TX=4,RX=5,SDA_PIN=8,SCL_PIN=9,TXEN=16,SERVO_TX=17,SERVO_RX=18,ALERT=46;
constexpr uint8_t INA=0x40, PCA=0x70, TOUCH=0x1b;
constexpr uint16_t STATUS=0x101, ATTITUDE=0x102, INTENT=0x201;
enum Mode:uint8_t { NORMAL, MODE_HUNGRY_SEEK_OWNER, MODE_AUTO_PARK_0W, MODE_FOLD_TO_CARRY, FAULT };
enum Flag:uint8_t { LIFT=1, BRAKE=2, TUCK=4, PARKED=8, LOCKED=16, FRONT=32,REAR=64 };
inline float clip(float v,float lo=-1,float hi=1){return fminf(hi,fmaxf(lo,v));}
inline bool recent(uint32_t now,uint32_t last,uint32_t maxAge){return last && uint32_t(now-last)<=maxAge;}
struct Frame {
 uint8_t d[8]={};
 void put(int k,int16_t v){d[k]=uint8_t(v); d[k+1]=uint16_t(v)>>8;}
 int16_t get(int k)const{return int16_t(d[k]|uint16_t(d[k+1])<<8);}
 uint8_t crc(uint16_t id)const{
   uint8_t c=0xff;
   for(int i=-2;i<7;i++){c^=i==-2?id>>8:i==-1?id&255:d[i];for(int j=0;j<8;j++) c=(c<<1)^((c&128)?0x1d:0);}
   return c;
 }
 void seal(uint16_t id,uint8_t seq){d[6]=seq;d[7]=crc(id);}
};
static_assert(sizeof(Frame)==8,"TWAI classic");
struct Receiver{
 Frame last; uint32_t time=0;
 bool fresh(uint32_t now)const{return recent(now,time,60000);}
 bool accept(uint16_t id,const Frame &f,uint32_t now){
   unsigned step=uint8_t(f.d[6]-last.d[6]);
   if(f.d[7]!=f.crc(id)||(fresh(now)&&(!step||step>127)))return false;
   if(id==STATUS&&(f.d[0]>FAULT||f.d[2]>100||((f.d[1]&LIFT)&&(f.d[0]!=NORMAL||(f.d[1]&(BRAKE|TUCK))))))return false;
   if(id==INTENT&&(f.d[4]&~3u))return false;
   last=f;time=now;return true;
 }
};
// Gate 3 local intent. Tracking requires a recent independently identified target.
// A LiDAR return or microphone impulse alone cannot grant motion authority.
struct OwnerTrack {
 uint32_t identified=0;float distance=0,bearing=0;
 Frame intent(uint32_t now,uint8_t seq,float clearDistance,bool freshScan,bool fold,float lean)const{
  Frame f;
  if(!fold&&freshScan&&recent(now,identified,250000)&&isfinite(distance)&&isfinite(bearing)
     &&fabsf(bearing)<.55f&&distance>.65f&&distance<3&&clearDistance>.55f&&fabsf(clearDistance-distance)<.25f){
   f.put(0,int16_t(1000*clip(.4f*(distance-.85f),0,.25f)));
   f.put(2,int16_t(1000*clip(1.3f*bearing)));f.d[4]=1;
  }
  if(fold)f.d[4]=2;
  f.d[5]=uint8_t(int8_t(clip(lean,-.24f,.24f)*500));
  f.seal(INTENT,seq);return f;
 }
};
struct Battery{
 float soc=-1;
 // Resting voltage seeds a conservative estimate only. Coulomb integration needs a qualified Ah value.
 void update(float v,float amps,float dt,float capacityAh){
   if(!isfinite(v)||!isfinite(amps)||v<8||v>16){soc=-1;return;}
   if(soc<0 && fabsf(amps)<.5f)soc=clip(12+(v-12.2f)*65,0,100);
   if(soc>=0&&capacityAh>0)soc=clip(soc-amps*dt/(36*capacityAh),0,100);
 }
};
struct Input {
 float pitch=0,roll=0,gravity=1,soc=-1,v=0,amps=0,vel=0,yaw=0;
 int mm[4]={0,0,0,0};
 bool sensors=false,link=false,fold=false,supported=false,locked=false,owner=false,alert=false;
};
struct Safety {
 Mode mode=FAULT; bool brake=true,allow_heavy_arm_lift=false,tuck=false,park=false,hungry=false;
 float velocity=0,yaw=0,shift=0; uint8_t flags=BRAKE;
 void step(const Input &x){
   bool valid=x.sensors&&isfinite(x.soc)&&x.soc>=0&&x.soc<=100&&isfinite(x.v)&&x.v>0&&x.v<=16&&isfinite(x.amps)&&isfinite(x.pitch)&&isfinite(x.roll)&&isfinite(x.gravity)&&isfinite(x.vel)&&isfinite(x.yaw);
   bool front=false,rear=false;
   for(int i=0;i<4;i++){valid&=x.mm[i]>0&&x.mm[i]<4000;if(x.mm[i]>135)(i<2?front:rear)=true;}
   tuck=!valid||x.gravity<.45f||x.gravity>2.3f||fabsf(x.pitch)>.52f||fabsf(x.roll)>.52f;
   if(valid){
     park|=x.soc<=5||x.v<=10.35f;
     hungry|=x.soc<=12||x.v<=(fabsf(x.amps)<.5f?12.2f:11.f);
     if(x.soc>15&&x.v>12.6f&&!park)hungry=false;
   }
   mode=(!valid||x.alert||tuck)?FAULT:park?MODE_AUTO_PARK_0W:x.fold?MODE_FOLD_TO_CARRY:hungry?MODE_HUNGRY_SEEK_OWNER:NORMAL;
   brake=mode>=MODE_AUTO_PARK_0W||!x.link||front||rear||(hungry&&!x.owner);
   velocity=brake?0:clip(x.vel,-.35f,.35f);yaw=brake?0:clip(x.yaw);
   shift=(tuck||front==rear||mode>=MODE_AUTO_PARK_0W)?0:(front?-.12f:.12f);
   allow_heavy_arm_lift=mode==NORMAL&&!brake&&!hungry;
   flags=(allow_heavy_arm_lift?LIFT:0)|(brake?BRAKE:0)|(tuck?TUCK:0)|(front?FRONT:0)|(rear?REAR:0)|
     ((mode==MODE_AUTO_PARK_0W&&x.supported)?PARKED:0)|((mode==MODE_FOLD_TO_CARRY&&x.locked)?LOCKED:0);
 }
 Frame status(const Input &x,uint8_t seq)const{
   Frame f;f.d[0]=mode;f.d[1]=flags;f.d[2]=uint8_t(clip(x.soc,0,100));f.put(3,int16_t(clip(x.v,0,20)*1000));f.seal(STATUS,seq);return f;
 }
};
}
