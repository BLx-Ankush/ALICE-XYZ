#pragma once
#include "locomotion_policy_runner.h"
#include "protocol.h"
namespace alice {
inline void upper(const float x[12],float y[8]){
 constexpr float w[4][12]={{-1.6f,0,-.12f,0,-.08f,0,-.12f,0,-.08f},{0,-1.4f},{0,0,0,0,0,0,0,0,0,0,-2},{0,0,0,0,0,0,0,0,0,0,0,-2}};
 constexpr float o[8][4]={{1},{0,1},{-.8f},{0,0,1},{1},{0,-1},{-.8f},{0,0,0,1}};
 float h[4];dense(w,x,h);dense(o,h,y);
 for(int i=0;i<8;i++)y[i]=clip(y[i]+(i%4==0?-.31f:i%4==2?-.15f:0));
}
inline void gaze(const float x[12],float y[6]){
 for(int i=0;i<3;i++){y[i]=(i==2?-1.f:0.f);y[i+3]=clip((x[9+i]-x[i]-.22f*(x[i+3]-x[9+i])-.018f*x[i+6])/(i==2?.12f:.08f));}
}
}
