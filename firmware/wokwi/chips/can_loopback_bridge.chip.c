// Fixture transport only. CAN arbitration and microphone acoustics are outside this bridge.
#include "wokwi-api.h"
static uart_dev_t tx;
static pin_t marker[3];
static uint8_t events[]={'M','H','F'};
static timer_t repeat;
static unsigned slot, offset;
static void send_event(void *unused) {
  if(offset++<3){
    pin_write(marker[slot],HIGH);
    uart_write(tx,&events[slot],1);
    timer_start(repeat,10000,false);
  }else pin_write(marker[slot],LOW);
}
static void start(void *id){
  slot=(unsigned)id;offset=0;
  send_event(0);
}
static void ignore(void *unused,uint8_t data){}
void chip_init(void){
  marker[0]=pin_init("MIC",OUTPUT_LOW);marker[1]=pin_init("HUNGRY",OUTPUT_LOW);
  marker[2]=pin_init("FOLD",OUTPUT_LOW);
  repeat=timer_init(&(timer_config_t){.callback=send_event});
  for(unsigned i=0;i<3;i++)
    timer_start(timer_init(&(timer_config_t){.callback=start,.user_data=(void*)i}),3000000+i*1000000,false);
  tx=uart_init(&(uart_config_t){.tx=pin_init("TX",INPUT_PULLUP),.rx=pin_init("RX",INPUT_PULLUP),.rx_data=ignore,.baud_rate=230400});
}
