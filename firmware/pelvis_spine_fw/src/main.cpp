#include <Wire.h>
#include "io.h"
#include "allocation_audit.h"
#include <SPI.h>
#include "locomotion_policy_runner.h"
#ifndef ALICE_WOKWI
#include <VL53L1X.h>
VL53L1X tof[4];
#endif
using namespace alice;
namespace {
constexpr int shutdownPin[]={21,47,48,45}, pwm[]={6,40},dir[]={7,41},brk[]={15,42},encA[]={38,1},encB[]={39,2};
constexpr int CS_IMU=10,IMU_INT1=14,VBAT_ADC=3,USB_PRESENT=35;
SPIClass imu(FSPI);
volatile int32_t count[2];
void IRAM_ATTR left(){count[0]+=digitalRead(39)?1:-1;}
void IRAM_ATTR right(){count[1]+=digitalRead(2)?1:-1;}
#ifdef ALICE_WOKWI
volatile uint32_t dropUs=0;
void IRAM_ATTR markDrop(){dropUs=micros();}
constexpr bool virtualDrive=true;
#else
// The frozen release has no qualified wheel polarity, shaft offsets or stand contact switch.
constexpr bool virtualDrive=false;
#endif
struct Sample {int mm[4]={};uint32_t seen[4]={},power=0;float v=0,amps=0,soc=-1;};
Sample shared;
portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
bool devices=false,canOK=false;
Sts sts;Safety safety;Receiver intent;
uint32_t nextTick=0,cycles=0;
uint8_t sequence=0;
void icm(uint8_t reg,uint8_t *data,int n,bool read=true){
 imu.beginTransaction(SPISettings(2000000,MSBFIRST,SPI_MODE0));digitalWrite(CS_IMU,LOW);
 imu.transfer(read?reg|128:reg);
 for(int i=0;i<n;i++){uint8_t x=imu.transfer(read?0:data[i]);if(read)data[i]=x;}
 digitalWrite(CS_IMU,HIGH);imu.endTransaction();
}
bool startTof(int i){
 digitalWrite(shutdownPin[i],HIGH);delay(6);
#ifdef ALICE_WOKWI
 Wire.beginTransmission(0x29);Wire.write(uint8_t(0));Wire.write(uint8_t(1));Wire.write(uint8_t(0x30+i));
 return Wire.endTransmission()==0;
#else
 tof[i].setTimeout(60);
 if(!tof[i].init())return false;
 tof[i].setAddress(0x30+i);
 if(!tof[i].setDistanceMode(VL53L1X::Short)||!tof[i].setMeasurementTimingBudget(20000))return false;
 tof[i].startContinuous(22);return true;
#endif
}
void sensors(void*){
 Sample s;Battery battery;uint32_t last=0;
 for(;;){
  for(int i=0;i<4;i++){
   int range=0;
#ifdef ALICE_WOKWI
   Wire.beginTransmission(0x30+i);Wire.write(uint8_t(0));Wire.write(uint8_t(0x96));
   if(!Wire.endTransmission(false)&&Wire.requestFrom(uint8_t(0x30+i),size_t(2),true)==2){
    int msb=Wire.read();range=msb*256+Wire.read();
   }
#else
   if(!tof[i].dataReady())continue;
   int raw=tof[i].read(false);
   if(tof[i].ranging_data.range_status==VL53L1X::RangeValid)range=raw-(i<2?82:79);
#endif
   s.mm[i]=range;s.seen[i]=micros();
   portENTER_CRITICAL(&mux);
   shared.mm[i]=range;shared.seen[i]=s.seen[i];
   portEXIT_CRITICAL(&mux);
  }
  if(!last||micros()-last>=10000){
  if(ina(s.v,s.amps,.002f)){
   uint32_t now=micros();
   battery.update(s.v,s.amps,last?(now-last)*1e-6f:0,0);last=now;
   s.soc=battery.soc;s.power=now;
#ifdef ALICE_WOKWI
   s.soc=s.v<10.35f?4.5f:s.v<=12.2f?11:100;
#endif
  }else s.power=0;
  portENTER_CRITICAL(&mux);shared=s;portEXIT_CRITICAL(&mux);
  }
  vTaskDelay(1);
 }
}
void wheels(bool brake,const float *a){
 for(int i=0;i<2;i++){
  if(brake||!virtualDrive){digitalWrite(brk[i],HIGH);ledcWrite(i,0);continue;}
  float duty=a[2+i*3];digitalWrite(dir[i],duty>0);digitalWrite(brk[i],LOW);ledcWrite(i,unsigned(fabsf(duty)*255));
 }
}
void step(uint32_t now,bool overdue){
 Sample s;
 portENTER_CRITICAL(&mux);s=shared;portEXIT_CRITICAL(&mux);
 now=micros();
 Input x; x.soc=s.soc;x.v=s.v;x.amps=s.amps;
 x.sensors=devices&&!overdue&&recent(now,s.power,35000);
 for(int i=0;i<4;i++){x.mm[i]=s.mm[i];x.sensors&=recent(now,s.seen[i],35000);}
 x.alert=!digitalRead(ALERT);
 uint8_t b[12];icm(0x1f,b,12);
 float ax=be(b)/2048.f,ay=be(b+2)/2048.f,az=be(b+4)/2048.f;
 x.gravity=sqrtf(ax*ax+ay*ay+az*az);
 x.roll=atan2f(ay,az);x.pitch=atan2f(-ax,hypotf(ay,az));
 const float gx=be(b+6)*.00106526f,gy=be(b+8)*.00106526f,gz=be(b+10)*.00106526f;
 static float pitch=0,roll=0;
 pitch=.98f*(pitch+.002f*gy)+.02f*x.pitch;roll=.98f*(roll+.002f*gx)+.02f*x.roll;
 Frame f;uint16_t id;
 for(int i=0;canOK&&i<4&&receive(id,f);i++)if(id==INTENT)intent.accept(id,f,now);
 x.link=intent.fresh(now);
 x.vel=intent.last.get(0)*.001f;x.yaw=intent.last.get(2)*.001f;x.owner=intent.last.d[4]&1;
 static bool fold=false;if(x.link&&(intent.last.d[4]&2))fold=true;x.fold=fold;
#ifdef ALICE_WOKWI
 x.link=true;x.vel=.15f;
 static uint32_t deployed=0;
 if(safety.mode==MODE_AUTO_PARK_0W&&!deployed)deployed=now;
 x.supported=deployed&&now-deployed>250000;
#endif
 safety.step(x);
 static float a[6]={};static int32_t prev[2]={};
 if(safety.brake)wheels(true,a);
#ifdef ALICE_WOKWI
 const uint32_t brakeAt=micros();
 static uint32_t start=0,late=0,prior=0,maxPeriod=0;
 if(!cycles)start=now;
 if(overdue)late++;
 if(prior&&now-prior>maxPeriod)maxPeriod=now-prior;
 prior=now;
#endif
 static float speed=0;
 int32_t l=count[0],r=count[1];speed=.9f*speed+.1f*((l-prev[0])+(r-prev[1]))*.055f*6.283185f/(2*.002f*1024);
 prev[0]=l;prev[1]=r;
 float obs[12]={pitch,roll,gy,gx,speed,safety.velocity,gz,safety.yaw};
 for(int i=0;i<4;i++)obs[8+i]=(x.mm[i]-100)/180.f;
 static uint32_t policyAt=0;
 static unsigned policyTicks=0;
 if(!policyAt||int32_t(now-policyAt)>=0){
  if(!policyAt||now-policyAt>=5000)policyAt=now;
  locomotion(obs,a,policyTicks/80.f);
  if(policyTicks<80)policyTicks++;
  policyAt+=5000;
 }
 if(safety.brake){a[2]=a[5]=0;}
 if(!safety.brake)wheels(false,a);
 float targets[]={.3f*a[0]+safety.shift,.3f*a[1],.3f*a[3]+safety.shift,.3f*a[4],0};
 if(safety.allow_heavy_arm_lift&&intent.fresh(now)){
  float lean=clip(int8_t(intent.last.d[5])*.002f,-.24f,.24f);
  targets[0]+=lean;targets[2]+=lean;
 }
 if(safety.mode==MODE_AUTO_PARK_0W){targets[0]=targets[2]=.687014f;targets[1]=targets[3]=-.308741f;targets[4]=-1.710423f;}
 // CAD asks for -1.369710 rad. Respect frozen -1.32 rad travel and withhold lock.
 if(safety.mode==MODE_FOLD_TO_CARRY){targets[0]=targets[2]=.684855f;targets[1]=targets[3]=-1.32f;}
 // Always retain computed outputs for a debugger without enabling hardware actuation.
 static volatile float preview[5] __attribute__((used));
 for(int j=0;j<5;j++)preview[j]=targets[j];
 if(virtualDrive){
  if((safety.flags&(PARKED|LOCKED))||safety.mode==FAULT)sts.torqueOff();
  else sts.goals(1,targets,5);
 }
 static uint8_t old=255;
 if(canOK&&(cycles%5==0||old!=safety.flags)){
  sendFrame(alice::STATUS,safety.status(x,sequence));Frame t;
  t.put(0,int16_t(roll*1000));t.put(2,int16_t(pitch*1000));t.put(4,int16_t(gz*1000));t.seal(ATTITUDE,sequence++);sendFrame(ATTITUDE,t);old=safety.flags;
 }
#ifdef ALICE_WOKWI
 static int phase=0;
 if(phase==0&&safety.mode==NORMAL&&x.mm[0]==100){Serial.println("BOOT PELVIS OK");phase++;}
 if(phase==1&&(safety.flags&FRONT)&&safety.brake&&dropUs){
  uint32_t us=brakeAt-dropUs;Serial.printf("SAMPLE_TO_BRAKE=%lu\n",(unsigned long)(brakeAt-s.seen[0]));Serial.printf("CLIFF BRAKE us=%lu\n",(unsigned long)us);
  if(us<10000)phase++;
 }
 if(phase==2&&x.gravity<.45f&&safety.tuck&&safety.brake){Serial.println("PICKUP BRAKE");phase++;}
 if(phase==3&&safety.mode==MODE_HUNGRY_SEEK_OWNER&&!safety.allow_heavy_arm_lift){Serial.println("HUNGRY LIFT=0");phase++;}
 if(phase==4&&safety.mode==MODE_AUTO_PARK_0W&&targets[4]<-1.7f){Serial.println("PARK DEPLOY");phase++;}
 if(phase==5&&(safety.flags&PARKED)){for(unsigned k=0;k<tick_audit::calls&&k<4;k++){Serial.printf("CALL_SITE=%08lx\n",(unsigned long)tick_audit::origin[k]);}Serial.printf("ALLOCATIONS=%lu\n",(unsigned long)tick_audit::calls);Serial.printf("TICKS=%lu ELAPSED_US=%lu MAX_US=%lu MISSED=%lu\n",(unsigned long)cycles,(unsigned long)(now-start),(unsigned long)maxPeriod,(unsigned long)late);Serial.println("PELVIS PASS");phase++;}
#endif
 cycles++;
}
}
void setup(){
 for(int i=0;i<2;i++){
  pinMode(brk[i],OUTPUT);digitalWrite(brk[i],HIGH);pinMode(dir[i],OUTPUT);
  ledcSetup(i,20000,8);ledcAttachPin(pwm[i],i);ledcWrite(i,0);
  pinMode(encA[i],INPUT_PULLUP);pinMode(encB[i],INPUT_PULLUP);
 }
 attachInterrupt(encA[0],left,RISING);attachInterrupt(encA[1],right,RISING);
 Serial.begin(115200);
 const bool audit=auditProbe();Serial.printf("PROBE=%d\n",audit);
 
#ifdef ALICE_WOKWI
 pinMode(35,INPUT_PULLDOWN);attachInterrupt(35,markDrop,RISING);
#else
 pinMode(USB_PRESENT,INPUT);canOK=canStart();
#endif
 Wire.begin(SDA_PIN,SCL_PIN,400000);Wire.setTimeOut(4);
 for(int p:shutdownPin){pinMode(p,OUTPUT);digitalWrite(p,LOW);}
 pinMode(IMU_INT1,INPUT);pinMode(VBAT_ADC,INPUT);
 pinMode(CS_IMU,OUTPUT);digitalWrite(CS_IMU,HIGH);imu.begin(12,13,11,10);
 uint8_t v=0;icm(0x75,&v,1);bool ok=v==0x47;
 Serial.printf("ICM=%02x\n",v);v=0x0f;icm(0x4e,&v,1,false);delay(50);
 v=0x0f;icm(0x4f,&v,1,false);v=0x0f;icm(0x50,&v,1,false);
 bool power=inaStart(16000);ok&=power;Serial.printf("INA=%d\n",power);
 for(int i=0;i<4;i++){bool got=startTof(i);ok&=got;Serial.printf("TOF %02x=%d\n",0x30+i,got);}
 sts.begin();
 for(int i=1;i<=5;i++){bool got=sts.ping(i);ok&=got;Serial.printf("STS %d=%d\n",i,got);}
 devices=ok&&audit;
 if(ok)xTaskCreatePinnedToCore(sensors,"range",4096,nullptr,3,nullptr,0);
 nextTick=micros()+2000;
}
void loop(){
 int32_t remaining=int32_t(nextTick-micros());
 if(remaining>1150){delay(1);return;}
 if(remaining>0)return;
 uint32_t now=micros();bool over=now-nextTick>=2000;
 nextTick=(over?now:nextTick)+2000;tick_audit::Scope watch;step(now,over);
}
