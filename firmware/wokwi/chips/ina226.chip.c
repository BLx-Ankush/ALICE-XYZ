// Register transaction fixture. The pack is a stimulus, not a discharge model.
#include "wokwi-api.h"
static uint8_t reg, n;
static uint16_t regs[256], output;
static uint32_t start;
static bool upper;

static bool address(void *data, uint32_t addr, bool read) {
  n=0;
  if (read) {
    uint32_t now=get_sim_nanos()/1000;
    if (!start && reg==2) start=now;
    uint32_t t=now-start;
    uint32_t mv=upper?11400:(t<2600000?13600:t<3400000?12150:10300);
    regs[2]=mv*4/5;
    regs[1]=upper?60:80; // +100 mA equivalent on 1.5 and 2 mOhm shunts
    regs[4]=100;         // 1 mA/LSB
    output=regs[reg];
  }
  return true;
}
static bool write_byte(void *data, uint8_t value) {
  if (!n) reg=value;
  else if (n==1) regs[reg]=(uint16_t)value<<8;
  else regs[reg]|=value;
  n++;
  return true;
}
static uint8_t read_byte(void *data) {return n++?output:output>>8;}
void chip_init(void) {
  upper=attr_read(attr_init("upper",0))!=0;
  regs[0]=0x4127; regs[0xfe]=0x5449; regs[0xff]=0x2260;
  pin_init("ALERT",OUTPUT_HIGH);
  i2c_init(&(i2c_config_t){.sda=pin_init("SDA",INPUT_PULLUP),.scl=pin_init("SCL",INPUT_PULLUP),
    .address=0x40,.connect=address,.write=write_byte,.read=read_byte});
}
