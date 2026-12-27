// XSHUT gates each sensor. Reject address collisions rather than enumerating phantom devices.
#include "wokwi-api.h"
static pin_t enable[4],event;
static uint8_t addr[4]={0x29,0x29,0x29,0x29},sensor,byte;
static uint16_t reg[4];
// Fixture register 0x96 returns a coherent 4x4 scene + acquisition sequence.
// Integrate each view for the entire frame before exposing a changed range.
static bool started,drop,integrating[4],side;
static uint8_t seq[4],snapshot,buffer[16];
static uint16_t zone[4][16];
static pin_t frame[2];
static timer_t phase,drive;
static pin_t brakes[2];
static float velocity,margin;
static int held;
static bool warm;
static void roll(void *unused){
  // Independent longitudinal fixture in mm, sampled from both GPIOs at 2 kHz.
  held=(pin_read(brakes[0]) && pin_read(brakes[1]))?held+1:0;
  float next=velocity-(held>10?2943.0f*.0005f:0);
  if(next<0)next=0;
  margin-=(next+velocity)*.00025f;
  velocity=next;
  if(!velocity)timer_stop(drive);
}
static void integrate(void *unused){
  if(!warm){warm=true;side=false;return;}
  for(unsigned i=side;i<4;i+=2){
    for(unsigned z=0;z<16;z++)zone[i][z]=(integrating[i] && z<4)?280:100;
    integrating[i]=drop && i==0;
    ++seq[i];
  }
  pin_write(frame[side],seq[side]&1);
  side=!side;
}
static timer_t clock;
static void edge(void *unused) {
  drop=!drop;
  pin_write(event,drop);
  if (drop) {
    velocity=350; margin=80; held=0;
    timer_start(drive,500,true);
    timer_start(clock,200000,false);
  }
}
static void shutdown(void *unused,pin_t pin,uint32_t level) {
  if(!level) for(unsigned j=0;j<4;j++) if(enable[j]==pin) addr[j]=0x29;
}
static bool address(void *userdata,uint32_t id,bool read) {
  unsigned hits=0;
  for(unsigned j=0;j<4;j++) if(id==addr[j] && pin_read(enable[j])) { sensor=j; hits++; }
  byte=0;
  return hits==1;
}
static bool write_byte(void *unused,uint8_t x) {
  if (byte==0) reg[sensor]=(uint16_t)x<<8;
  else if(byte==1) reg[sensor]|=x;
  else if(reg[sensor]++==1) addr[sensor]=x&127;
  byte++;
  return true;
}
static uint8_t read_byte(void *unused) {
  uint16_t r=reg[sensor]++;
  if(r==0x96 && !started && !sensor){
    started=true;timer_start(clock,1002050,false); // edge 50 us after FL starts
    timer_start(phase,8350,true);
    side=true; // first right half-offset. Left completes at 16700 us.
  }
  if(r==0x96){snapshot=seq[sensor];for(int z=0;z<16;z++)buffer[z]=zone[sensor][z]/2;}
  if(r>=0x97 && r<0xa7){
    return buffer[r-0x97];
  }
  switch(r) {
    case 1:return addr[sensor];
    case 0x96:return snapshot;
    case 0xa7:return velocity>0?1:0;
    case 0xa8:return margin>0?(uint8_t)(margin*2):0;
    default:return 0;
  }
}
void chip_init(void) {
  const char *labels[]={"FL","FR","RL","RR"};
  for(unsigned j=0;j<4;j++){
    enable[j]=pin_init(labels[j],INPUT_PULLDOWN);
    pin_watch(enable[j],&(pin_watch_config_t){.edge=FALLING,.pin_change=shutdown});
  }
  brakes[0]=pin_init("BL",INPUT_PULLDOWN);brakes[1]=pin_init("BR",INPUT_PULLDOWN);
  drive=timer_init(&(timer_config_t){.callback=roll});
  frame[0]=pin_init("LEFT",OUTPUT_LOW);frame[1]=pin_init("RIGHT",OUTPUT_LOW);
  phase=timer_init(&(timer_config_t){.callback=integrate});
  event=pin_init("DROP",OUTPUT_LOW);
  clock=timer_init(&(timer_config_t){.callback=edge});
  i2c_init(&(i2c_config_t){.sda=pin_init("SDA",INPUT_PULLUP),.scl=pin_init("SCL",INPUT_PULLUP),
    .address=0,.connect=address,.write=write_byte,.read=read_byte});
}
