#pragma once
#include "protocol.h"
#include "stewart_ik.h"
#include "upper_policy_runner.h"
namespace alice {
struct Scan {
 uint8_t packet[47]={};int used=0;
 float nearest=9;uint32_t seen=0;
 bool push(uint8_t b,float pitch,float roll,uint32_t now){
  if(!used&&b!=0x54)return false;
  if(used==1&&b!=0x2c){used=b==0x54;return false;}
  packet[used++]=b;if(used<47)return false;
  used=0;uint8_t c=0;
  for(int i=0;i<46;i++){c^=packet[i];for(int j=0;j<8;j++)c=(c<<1)^((c&128)?0x4d:0);}
  if(c!=b)return false;
  int a=packet[4]+256*packet[5],end=packet[42]+256*packet[43];
  if(a>=36000||end>=36000)return false;
  for(int i=0;i<12;i++){
   float angle=(a+((end+36000-a)%36000)*i/11.f)*.0001745329252f;
   float d=.001f*(packet[6+3*i]+256*packet[7+3*i]);
   float z=.23f+d*(-sinf(pitch)*cosf(angle)+cosf(pitch)*sinf(roll)*sinf(angle));
   if(z>.04f&&d>.03f&&d<8&&packet[8+3*i]>=30&&cosf(angle)>.86f){
     if(!recent(now,seen,120000))nearest=9;
     nearest=fminf(nearest,d);seen=now;
   }
  }
  return true;
 }
};
// Peak normalized cross correlation of opposed mics within a physical +/- 6 sample aperture.
inline int lag(const int32_t *a,int n,float &quality){
 int best=0;quality=0;
 for(int k=-6;k<=6;k++){
  float xy=0,xx=0,yy=0;
  for(int i=6;i<n-6;i++){
   float x=a[2*i]/65536.f,y=a[2*(i+k)+1]/65536.f;
   xy+=x*y;xx+=x*x;yy+=y*y;
  }
  if(xx<40000||yy<40000)continue;
  float score=xy/sqrtf(xx*yy);if(score>quality){best=k;quality=score;}
 }
 return best;
}
inline bool direction(const int32_t *fr,const int32_t *lr,int n,float &angle){
 float q=0,p=0;int x=lag(fr,n,q),y=lag(lr,n,p);
 if(q<.65f||p<.65f||(!x&&!y))return false;
 angle=atan2f(float(y),float(x));return true;
}
enum Mood:uint8_t { CALM,HAPPY,ALERTED,HUNGER,SLEEP,TUCKED };
struct Companion{
 float angle=0,goals[16]={};uint32_t voiceAt=0,petAt=0;Mood mood=TUCKED;
 void update(uint32_t now,Mode mode,uint8_t flags,float roll,float pitch,const float head[6],const float arm[8],const float load[8]){
  bool voice=recent(now,voiceAt,380000),pet=recent(now,petAt,750000);
  mood=(mode==FAULT||(flags&TUCK))?TUCKED:(mode==MODE_FOLD_TO_CARRY||mode==MODE_AUTO_PARK_0W)?SLEEP:
    mode==MODE_HUNGRY_SEEK_OWNER?HUNGER:voice?ALERTED:pet?HAPPY:CALM;
  float pos[6]={},out[6],obs[12]={roll,pitch,0,head[0],head[1],head[2],head[3],head[4],head[5],0,0,0};
  if(mood==ALERTED)obs[11]=clip(angle,-.12f,.12f);
  if(mood==HAPPY)obs[9]=.045f*sinf(now*1.3e-5f);
  gaze(obs,out);
  pos[2]=out[2]*4;pos[3]=out[3]*.08f;pos[4]=out[4]*.08f;pos[5]=out[5]*.12f;
  if(mood==SLEEP||mood==TUCKED){pos[2]=-18;pos[3]=pos[4]=pos[5]=0;}
  if(!stewart(pos,goals+8)){mood=TUCKED;float safe[6]={0,0,-18};stewart(safe,goals+8);}
  goals[14]=goals[15]=mood==ALERTED?-.35f:mood==HUNGER?.87f:mood==TUCKED||mood==SLEEP?1.204277f:.05f;
  if(mood==HAPPY){float w=.18f*sinf(now*.000035f);goals[14]+=w;goals[15]-=w;}
  float x[12]={pitch,roll},y[8];for(int i=0;i<8;i++)x[2+i]=arm[i];
  x[10]=load[3];x[11]=load[7];upper(x,y);
  constexpr float mid[]={1.65f,0,1.11f,.0125f},span[]={2.15f,.7f,1.39f,.0125f};
  for(int i=0;i<8;i++){
   int j=i%4;float target=mode==NORMAL&&(flags&LIFT)&&!(flags&(TUCK|BRAKE))?mid[j]+span[j]*y[i]:0;
   if(load[i]>.6f)target=arm[i];
   const float maxStep=j==3?.0006f:.025f;
   goals[i]=arm[i]+clip(target-arm[i],-maxStep,maxStep);
  }
 }
};
}
