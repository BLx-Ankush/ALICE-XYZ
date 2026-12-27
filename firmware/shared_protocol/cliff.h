#pragma once
#include <math.h>
namespace alice {
constexpr float pipeline=.045f,mu_g=.30f*9.81f,lookahead=.080f;
inline float speedLimit(float speed){
 if(!isfinite(speed))return 0;
 const float k=mu_g*pipeline;
 return fminf(.35f,fminf(sqrtf(k*k+2*mu_g*lookahead)-k,
    sqrtf(2*mu_g*fmaxf(0,lookahead-fabsf(speed)*pipeline))));
}
inline int cliffRange(const int *zone){
 int votes=0,peak=0;
 for(int i=0;i<16;i++){
  if(zone[i]<=0||zone[i]>=4000)return 0;
  votes+=zone[i]>135;
  if(zone[i]>peak)peak=zone[i];
 }
 return votes>=4?peak:100;
}
}
