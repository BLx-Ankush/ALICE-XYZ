// STS packet responder. The RX and TX lines are on the logic side of U5/U6.
#include "wokwi-api.h"
static uart_dev_t uart;
static pin_t direction;
static timer_t reply;
static uint8_t packet[180], answer[72], bank[16][256];
static unsigned n,answer_len,first,last;
static void respond(void *unused){
  if(!pin_read(direction)) uart_write(uart,answer,answer_len);
}
static void apply(uint8_t id,uint8_t addr,uint8_t *data,unsigned len) {
  if(id<first||id>last||addr+len>256)return;
  uint8_t *r=bank[id-first];
  for(unsigned j=0;j<len;j++) r[addr+j]=data[j];
  // Ideal commanded position, deliberately no physical stall or travel model
  if(addr<=42&&addr+len>=44){r[56]=r[42];r[57]=r[43];}
}
static void parse(unsigned size) {
  uint8_t sum=0;
  for(unsigned j=2;j<size;j++)sum+=packet[j];
  if(sum!=255)return;
  const unsigned id=packet[2],ins=packet[4],reg=packet[5];
  if(ins==0x83&&id==254&&size>=8){
    unsigned len=packet[6];
    for(unsigned j=7;j+len<size-1;j+=1+len)apply(packet[j],reg,&packet[j+1],len);
    return;
  }
  if(ins==3&&size>=7){
    if(id==254) for(unsigned j=first;j<=last;j++)apply(j,reg,&packet[6],size-7);
    else apply(id,reg,&packet[6],size-7);
  }
  if(id<first||id>last)return;
  unsigned len=0;
  if(ins==2&&size==8){len=packet[6];if(len>64||reg+len>256)return;}
  else if(ins!=1&&ins!=3)return;
  // Driven left gripper sees 800/1023 indicated load during a closing stroke.
  if(id==14&&ins==2){
    uint32_t us=get_sim_nanos()/1000;
    uint16_t load=us>=1100000&&us<1550000?800:0;
    bank[3][60]=load&255; bank[3][61]=load>>8;
  }
  answer[0]=255;answer[1]=255;answer[2]=id;answer[3]=2+len;answer[4]=0;
  sum=id+2+len;
  for(unsigned i=0;i<len;i++)sum+=(answer[i+5]=bank[id-first][reg+i]);
  answer[5+len]=~sum;
  answer_len=6+len;
  timer_start(reply,90,false);
}
static void rx(void *unused,uint8_t x){
  if(n<2&&x!=255){n=0;return;}
  if(n==2&&x==255)return;
  packet[n++]=x;
  if(n==4&&(packet[3]<2||packet[3]>sizeof packet-4)){n=0;return;}
  if(n>=6&&n==4+packet[3]){parse(n);n=0;}
}
void chip_init(void){
  first=attr_read(attr_init("upper",0))?11:1;
  last=first==1?5:26;
  for(unsigned j=first;j<=last;j++){
    uint8_t *r=bank[j-first];
    r[5]=j; r[43]=r[57]=8;r[62]=115;r[63]=23;
  }
  direction=pin_init("TXEN",INPUT_PULLDOWN);
  reply=timer_init(&(timer_config_t){.callback=respond});
  uart=uart_init(&(uart_config_t){.rx=pin_init("RX",INPUT),.tx=pin_init("TX",INPUT_PULLUP),
    .baud_rate=1000000,.rx_data=rx});
}
