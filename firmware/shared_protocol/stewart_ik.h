#pragma once
#include <math.h>
namespace alice {
// Millimetres, radians. Rz Ry Rx about neutral head origin. Return absolute horn angles.
inline bool stewart(const float p[6],float out[6]){
 constexpr float rad=.017453292519943295f, rod=44.64438845f;
 constexpr float base[]={42,78,162,198,282,318},top[]={14,106,134,226,254,346};
 const float cr=cosf(p[3]),sr=sinf(p[3]),cp=cosf(p[4]),sp=sinf(p[4]),cy=cosf(p[5]),sy=sinf(p[5]);
 float answer[6];
 for(int i=0;i<6;i++){
   const float bx=cosf(base[i]*rad),by=sinf(base[i]*rad),px=38*cosf(top[i]*rad),py=38*sinf(top[i]*rad);
   float y=cr*py+8*sr,z=sr*py-8*cr,x=cp*px+sp*z;
   z=cp*z-sp*px+49.5f+p[2];
   float dx=cy*x-sy*y+p[0]-44.7f*bx,dy=sy*x+cy*y+p[1]-44.7f*by;
   float a=44*z,b=44*(i%2?1:-1)*(bx*dy-by*dx);
   float u=(dx*dx+dy*dy+z*z+484-rod*rod)/hypotf(a,b);
   if(!isfinite(u)||fabsf(u)>.9999f)return false;
   float phi=atan2f(a,b),delta=acosf(u);
   float l=remainderf(phi-delta,360*rad),r=remainderf(phi+delta,360*rad);
   answer[i]=fabsf(l)<=fabsf(r)?l:r;
   if(fabsf(answer[i])>75*rad)return false;
 }
 for(int i=0;i<6;i++)out[i]=answer[i];
 return true;
}
}
