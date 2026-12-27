// SPI mode 0, one address byte then sequential reads or writes. Raw accel +/-16 g.
#include "wokwi-api.h"
static pin_t cs,fall;
static spi_dev_t spi;
static uint8_t bytes[128],transfer,reg;
static bool first,reading,started,airborne;
static timer_t clock;
static void edge(void *unused){
  airborne=!airborne;
  pin_write(fall,airborne);
  bytes[0x23]=airborne?0:8;
  if (airborne) timer_start(clock,200000,false);
}
static void done(void *unused,uint8_t *buf,uint32_t size){
  if(!size || pin_read(cs))return;
  if(first){
    reg=transfer&0x7f;
    reading=(transfer&0x80)!=0;
    first=false;
    if(reading && reg==0x1f && !started){started=true;timer_start(clock,1800000,false);}
  }else {
    if(!reading) bytes[reg]=transfer;
    reg=(reg+1)&127;
  }
  transfer=reading?bytes[reg]:0;
  spi_start(spi,&transfer,1);
}
static void select_imu(void *unused,pin_t pin,uint32_t level) {
  if(level) spi_stop(spi);
  else {first=true;transfer=0;spi_start(spi,&transfer,1);}
}
void chip_init(void){
  bytes[0x75]=0x47;
  bytes[0x23]=8;
  bytes[0x2d]=8;
  cs=pin_init("CS",INPUT_PULLUP);
  fall=pin_init("FALL",OUTPUT_LOW);
  spi=spi_init(&(spi_config_t){.mosi=pin_init("MOSI",INPUT),.miso=pin_init("MISO",INPUT),
    .sck=pin_init("SCK",INPUT),.mode=0,.done=done});
  clock=timer_init(&(timer_config_t){.callback=edge});
  pin_watch(cs,&(pin_watch_config_t){.edge=BOTH,.pin_change=select_imu});
}
