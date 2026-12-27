// XSHUT gates each sensor. Reject address collisions rather than enumerating phantom devices.
#include "wokwi-api.h"
static pin_t enable[4],event;
static uint8_t addr[4]={0x29,0x29,0x29,0x29},sensor,byte;
static uint16_t reg[4];
static bool started,drop;
static timer_t clock;
static void edge(void *unused) {
  drop=!drop;
  pin_write(event,drop);
  if (drop) timer_start(clock,200000,false);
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
  if(r==0x96 && !started && !sensor){started=true;timer_start(clock,1000000,false);}
  uint16_t distance=drop&&!sensor?280:100;
  switch(r) {
    case 1:return addr[sensor];
    case 0x31:return 0;
    case 0x89:return 9;
    case 0x96:return distance>>8;
    case 0x97:return distance;
    case 0xe5:return 1;
    case 0x10f:return 0xea;
    case 0x110:return 0xcc;
    default:return 0;
  }
}
void chip_init(void) {
  const char *labels[]={"FL","FR","RL","RR"};
  for(unsigned j=0;j<4;j++){
    enable[j]=pin_init(labels[j],INPUT_PULLDOWN);
    pin_watch(enable[j],&(pin_watch_config_t){.edge=FALLING,.pin_change=shutdown});
  }
  event=pin_init("DROP",OUTPUT_LOW);
  clock=timer_init(&(timer_config_t){.callback=edge});
  i2c_init(&(i2c_config_t){.sda=pin_init("SDA",INPUT_PULLUP),.scl=pin_init("SCL",INPUT_PULLUP),
    .address=0,.connect=address,.write=write_byte,.read=read_byte});
}
