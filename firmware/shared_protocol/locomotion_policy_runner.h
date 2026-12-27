#pragma once
#include "policy_weights_loco.h"
#include <math.h>
namespace alice {
template<int N,int M> inline void dense(const float (&w)[M][N],const float *x,float *y){
 for(int j=0;j<M;j++){float a=0;for(int i=0;i<N;i++)a+=w[j][i]*x[i];y[j]=tanhf(a);}
}
inline void locomotion(const float x[12],float y[6],float ramp=1.f){
 ramp=fmaxf(0.f,fminf(1.f,ramp));float z[12],h[3];
 for(int i=0;i<12;i++)z[i]=x[i];
 z[0]+=-.13f+.107f*ramp;
 dense(w1,z,h);
 for(int j=0;j<6;j++){
  float a=(j%3==0)?.693f*ramp:0;
  for(int i=0;i<3;i++)a+=w2[j][i]*h[i];
  y[j]=tanhf(a);
 }
}
}
