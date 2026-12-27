#include <math.h>
#include <stdint.h>
#include <string.h>
#define SCALE 8
#define W (85*SCALE+1)
#define H (60*SCALE+1)
#define P (W*H)
#define N (2*P)
#define API __declspec(dllexport)
static int blk[N],via[P],mark[N],cost[N],back[N],heap[N*4],key[N*4],size;
static int off[]={1,W+1,W,W-1,-1,-W-1,-W,-W+1};
static inline int set(int i,int n){return !i||i==n?n:-1;}
API void reset(void){memset(blk,0,sizeof blk);memset(via,0,sizeof via);memset(mark,0,sizeof mark);}
API void clear(void){memset(mark,0,sizeof mark);}
API void paint(double x,double y,double X,double Y,double rad,int layer,int net,int hole,int pad){
 // capsule from x y to X Y, or rectangle if pad=2
 double dx=X-x,dy=Y-y,len=dx*dx+dy*dy;
 int a=fmax(0,(fmin(x,X)-rad-1)*SCALE),b=fmin(W-1,(fmax(x,X)+rad+1)*SCALE);
 int c=fmax(0,(fmin(y,Y)-rad-1)*SCALE),d=fmin(H-1,(fmax(y,Y)+rad+1)*SCALE);
 for(int j=c;j<=d;j++)for(int i=a;i<=b;i++){
   double u=(double)i/SCALE-x,v=(double)j/SCALE-y;
   if(pad==2){u=fmax(-u,u-dx);v=fmax(-v,v-dy);u=fmax(u,0);v=fmax(v,0);}
   else if(len){double t=fmax(0,fmin(1,(u*dx+v*dy)/len));u-=t*dx;v-=t*dy;}
   double r=sqrt(u*u+v*v)-rad;
   int m=j*W+i;
   if(r<.265+(hole==2?.04:0)){
      if(layer!=1)blk[m]=set(blk[m],net);
      if(layer!=0)blk[m+P]=set(blk[m+P],net);
   }
   if(r<.449+(hole==2?.04:0))via[m]=set(via[m],net);
   if((pad && r<.22)||(hole && r<.30))via[m]=-1;
 }
}
API void target(int n){mark[n]=1;}
static void push(int v,int k){
 int i=++size;
 while(i>1&&key[i/2]>k){key[i]=key[i/2];heap[i]=heap[i/2];i/=2;}
 heap[i]=v;key[i]=k;
}
static int pop(void){
 int v=heap[1],k=key[size],a=heap[size--],i=1;
 while(i*2<=size){int j=i*2;if(j<size&&key[j+1]<key[j])j++;if(key[j]>=k)break;
 key[i]=key[j];heap[i]=heap[j];i=j;}
 heap[i]=a;key[i]=k;return v;
}
API int route(int net,int start,int both,int gnd,int *out){
 memset(cost,0x3f,sizeof cost);size=0;
 cost[start]=0;back[start]=-1;push(start,0);
 if(both){cost[start+P]=0;back[start+P]=-1;push(start+P,0);}
 while(size){
   int k=key[1],a=pop(); if(cost[a]!=k)continue;
   int i=a%P;
   if(mark[a] || (gnd&&!via[i]&&a<P&&i%W>=6&&i%W<W-6&&i/W>=6&&i/W<H-6)){
     int m=0;
     if(!mark[a])out[m++]=a+P;
     while(a!=-1){out[m++]=a;a=back[a];}
     return m;
   }
   for(int h=0;h<9;h++){
      int b;
      if(h==8){
         if(gnd||via[i]||i%W<6||i%W>=W-6||i/W<6||i/W>=H-6)continue;
         b=a<P?a+P:a-P;
      }else b=a+off[h];
      int l=b%P;
      if(l%W<5||l%W>=W-5||l/W<5||l/W>=H-5||(blk[b]&&blk[b]!=net))continue;
      int z=k+(h==8?350:((h&1)?14:10)+(b>=P?1:0)+(back[a]>=0&&a-back[a]!=b-a?27:0));
      if(z<cost[b]){cost[b]=z;back[b]=a;push(b,z);}
   }
 }
 return 0;
}
