#include <Wire.h>
#include <SPI.h>
#include "io.h"
#include "allocation_audit.h"
#include "media.h"
using namespace alice;
namespace {
Sts servos;Receiver state,att;Scan scan;Companion c;
uint32_t nextTick=0,cycles=0,lastServo[16]={};
bool devices=false,bus=false;uint8_t imuAddr=0x68;
float arm[8]={},loads[8]={},head[6]={};
int pending=-1; OwnerTrack owner;
#ifdef ALICE_WOKWI
volatile uint32_t micStart=0;
volatile bool hungryEdge=false,foldEdge=false;
void IRAM_ATTR hungryEvent(){hungryEdge=true;}
void IRAM_ATTR foldEvent(){foldEdge=true;}
void IRAM_ATTR micEvent(){micStart=micros();}
Mode injected=NORMAL;
void inject(int b,uint32_t now){
 if(b=='M'){
  memset(media::fr,0,sizeof media::fr);memset(media::lr,0,sizeof media::lr);
  media::fr[40]=media::fr[47]=media::lr[40]=media::lr[49]=0x40000000;
  float a=0;
  if(direction(media::fr,media::lr,64,a)){media::bearing=a;media::voice=now;}
 }
 if(b=='H')injected=MODE_HUNGRY_SEEK_OWNER;
 if(b=='F')injected=MODE_FOLD_TO_CARRY;
}
#endif
bool sampleHead(float *head,float dt){
 uint8_t bytes[12];
 if(!readBytes(imuAddr,0x1f,bytes,12))return false;
 float ax=be(bytes)/2048.f,ay=be(bytes+2)/2048.f,az=be(bytes+4)/2048.f;
 for(int i=0;i<3;i++)head[3+i]=be(bytes+6+2*i)*.00106526f;
 head[0]=.93f*(head[0]+head[3]*dt)+.07f*atan2f(ay,az);
 head[1]=.93f*(head[1]+head[4]*dt)+.07f*atan2f(-ax,hypotf(ay,az));
 head[2]=clip(head[2]*.999f+head[5]*dt,-3.14f,3.14f);
 return az*az+ax*ax+ay*ay>.15f;
}
struct HeadData{uint32_t time=0,pet=0;float angles[6]={},amps=0;bool ok=false;};
portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
HeadData mailbox;
void peripherals(void*){
 HeadData m;int page=0;
 for(;;){
  uint8_t keys=0,io=0;float v=0;
  bool touch=readBytes(PCA,0,&io,1)&&readBytes(TOUCH,3,&keys,1);
  if(touch&&(keys&1))m.pet=micros();
  float dt=clip((micros()-m.time)*1e-6f,.001f,.03f);
  m.ok=ina(v,m.amps,.0015f)&&v>=9&&v<=12.6f&&sampleHead(m.angles,dt)&&touch;
  m.time=micros();
  portENTER_CRITICAL(&lock);mailbox=m;portEXIT_CRITICAL(&lock);
  Mood mood=media::sound;
  if(page%4==0){
   bool hungry=mood==HUNGER;uint8_t pulse=12+8*sinf(m.time*.000005f);
   neopixelWrite(1,hungry?60:0,hungry?23:pulse,0);
  }
  media::render(mood,m.time,page);page=(page+1)%8;
  vTaskDelay(1);
 }
}
void tick(uint32_t now){
 Frame f;uint16_t id;
 for(int j=0;bus&&j<6&&receive(id,f);j++){
  if(id==alice::STATUS)state.accept(id,f,now);
  if(id==ATTITUDE)att.accept(id,f,now);
 }
 float roll=att.last.get(0)*.001f,pitch=att.last.get(2)*.001f;
 for(int i=0;i<320&&Serial2.available();i++){
  int b=Serial2.read();
#ifdef ALICE_WOKWI
  inject(b,now);
#else
  scan.push(b,pitch,roll,now);
#endif
 }
#ifdef ALICE_WOKWI
 static bool injectedMic=false;
 if(micStart&&!injectedMic){inject('M',now);injectedMic=true;}
 if(hungryEdge)injected=MODE_HUNGRY_SEEK_OWNER;
 if(foldEdge)injected=MODE_FOLD_TO_CARRY;
 Frame sim;sim.d[0]=injected;sim.d[1]=injected==NORMAL?LIFT:BRAKE;sim.d[2]=injected==MODE_HUNGRY_SEEK_OWNER?12:80;
 sim.put(3,injected==MODE_HUNGRY_SEEK_OWNER?12150:13600);sim.seal(alice::STATUS,cycles);state.accept(alice::STATUS,sim,now);Frame tilt;tilt.seal(ATTITUDE,cycles);att.accept(ATTITUDE,tilt,now);
#endif
 if(pending>=0&&servos.poll(11+pending,8)){
  const uint8_t *v=servos.rx+5;lastServo[pending]=now;
  if(pending<8){
   arm[pending]=((v[0]+256*v[1])-2048)/651.8986469f;
   if(pending%4==3)arm[pending]=clip(arm[pending]*.0125f,0,.025f);
   loads[pending]=(v[4]+256*(v[5]&3))/1023.f;
  }
 }
 HeadData sample;
 portENTER_CRITICAL(&lock);sample=mailbox;portEXIT_CRITICAL(&lock);
 c.petAt=sample.pet;memcpy(head,sample.angles,sizeof head);
 bool good=sample.ok&&recent(micros(),sample.time,50000)&&devices&&state.fresh(now)&&att.fresh(now)&&digitalRead(ALERT)&&fabsf(sample.amps)<15;
 uint8_t flags=good?state.last.d[1]:uint8_t(TUCK|BRAKE);
 Mode mode=good?Mode(state.last.d[0]):FAULT;
 if(state.last.d[2]<=12||state.last.get(3)<=11000)flags&=~LIFT;
 for(int k=0;k<8;k++)if(!recent(now,lastServo[k],220000)){flags&=~LIFT;loads[k]=1;}
 c.angle=media::bearing;c.voiceAt=media::voice;
 c.update(now,mode,flags,roll,pitch,head,arm,loads);
 media::sound=c.mood;
#ifdef ALICE_WOKWI
 media::synth(c.mood);
 bool audible=false;for(int32_t value:media::stereo)audible|=value!=0;
 digitalWrite(2,audible);
 float cmd[16];memcpy(cmd,c.goals,sizeof cmd);
 cmd[3]*=80;cmd[7]*=80;
 servos.goals(11,cmd,16);
 static int phase=0;static bool compliant=false;
 if(lastServo[3]&&loads[3]>.7f&&recent(now,lastServo[3],30000)&&c.goals[3]==arm[3]&&!compliant){compliant=true;Serial.println("LOAD SOFT STOP");}
 static uint32_t startUs=0,priorUs=0,maxDt=0;
 if(!cycles)startUs=priorUs=now;
 if(now-priorUs>maxDt)maxDt=now-priorUs;
 priorUs=now;
 if(phase==0&&good){Serial.println("BOOT TORSO OK");phase++;}
 if(phase==1&&c.mood==HAPPY&&audible&&c.goals[14]!=c.goals[15]){Serial.println("PET HAPPY");phase++;}
 if(phase==2&&c.mood==ALERTED&&micStart&&fabsf(c.goals[8]-c.goals[9])>.01f){
  unsigned long us=micros()-micStart;Serial.printf("MIC TURN us=%lu\n",us);if(us<50000)phase++;
 }
 if(phase==3&&c.mood==HUNGER){Serial.println("HUNGRY AMBER");phase++;}
 if(phase==4&&compliant&&c.mood==SLEEP&&c.goals[14]>1.2f&&fabsf(c.goals[8]+1.0567f)<.001f){
  for(unsigned k=0;k<tick_audit::calls&&k<4;k++){Serial.printf("CALL_SITE=%08lx\n",(unsigned long)tick_audit::origin[k]);}Serial.printf("ALLOCATIONS=%lu\n",(unsigned long)tick_audit::calls);Serial.printf("TICKS=%lu ELAPSED_US=%lu MAX_US=%lu\n",(unsigned long)cycles,(unsigned long)(now-startUs),(unsigned long)maxDt);Serial.println("FOLD TARGET");Serial.println("TORSO PASS");phase++;
 }
#endif
 pending=cycles%16;servos.request(11+pending);
 if(bus){
  float lean=good&&(flags&LIFT)?-.045f*(fmaxf(arm[0],0)+fmaxf(arm[4],0)):0;
  Frame intent=owner.intent(now,cycles,scan.nearest,good&&recent(now,scan.seen,120000),false,lean);
  sendFrame(INTENT,intent);
 }
 cycles++;
}
}
void setup(){
 Serial.begin(115200);
 const bool audit=auditProbe();Serial.printf("PROBE=%d\n",audit);
 Wire.begin(SDA_PIN,SCL_PIN,100000);Wire.setTimeOut(5);
 pinMode(2,OUTPUT);digitalWrite(2,LOW);
 Serial2.setRxBufferSize(1024);Serial2.begin(230400,SERIAL_8N1,15,-1);
#ifdef ALICE_WOKWI
 pinMode(47,INPUT_PULLDOWN);pinMode(48,INPUT_PULLDOWN);
 attachInterrupt(47,hungryEvent,RISING);attachInterrupt(48,foldEvent,RISING);
 pinMode(21,INPUT_PULLDOWN);attachInterrupt(21,micEvent,RISING);
#else
 bus=canStart();
 ledcSetup(0,30000,8);ledcAttachPin(7,0);ledcWrite(0,0);
 if(media::initAudio())xTaskCreatePinnedToCore(media::audio,"audio",5120,nullptr,3,nullptr,0);
#endif
 uint8_t v=0;bool ok=inaStart(9600)&&media::startEyes();
 if(!readBytes(imuAddr,0x75,&v,1)||v!=0x47)imuAddr=0x69;
 ok&=readBytes(imuAddr,0x75,&v,1)&&v==0x47&&write8(imuAddr,0x4e,15);
 ok&=readBytes(TOUCH,0,&v,1)&&v==0x2e;
 Serial.printf("HEAD=%d\n",ok);servos.begin();
 for(int id=11;id<27;id++){bool seen=servos.ping(id);Serial.printf("STS %d=%d\n",id,seen);ok&=seen;}
 Wire.setClock(400000);
 devices=ok&&audit;if(ok)xTaskCreatePinnedToCore(peripherals,"head",5120,nullptr,2,nullptr,0);
 nextTick=micros()+10000;
}
void loop(){
 int32_t waitUs=int32_t(nextTick-micros());
 if(waitUs>0){if(waitUs>1200)delay(1);return;}
 uint32_t t=micros();nextTick=(t-nextTick>=10000?t:nextTick)+10000;tick_audit::Scope watch;tick(t);
}
