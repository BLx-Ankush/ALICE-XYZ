// Single bus endpoint for the PCA9538, AT42QT1070 and level head ICM-42688-P.
#include "wokwi-api.h"
static uint8_t map[3][256], indexreg[3], id, count;
static pin_t active;
static pin_t observed;
static spi_dev_t eye;
static uint8_t buf[128],page[2],side;
static bool data,selected;
static uint8_t matched[3],sequence;

// Independent display witness. A pulse edge requires a valid page on each eye.
// Compare all 1024 pixels of a page; horizontal eye center may drift by six.
static bool same_page(uint8_t kind,int center){
  for(int x=0;x<128;x++){
    int dx=x-center;
    for(int b=0;b<8;b++){
      int dy=page[side]*8+b-32;
      int residual=dy+9-dx*dx/45;
      bool ink=kind==0?(dx>=-24&&dx<=24&&residual>=-2&&residual<=2):
               kind==1?(dx>=-20&&dx<=20&&dy>=5&&dy<=14):
                       (dx>=-24&&dx<=24&&dy>=-1&&dy<=1);
      if(((buf[x]>>b)&1)!=ink)return false;
    }
  }
  return true;
}
static void completed(void *ignored,uint8_t *raw,uint32_t size){
  if(!selected)return;
  if(!data){
    if(size==3 && (buf[0]&0xf8)==0xb0 && !buf[1] && buf[2]==0x10)page[side]=buf[0]&7;
    return;
  }
  if(size!=128 || sequence>=3 || page[side]!=(sequence?4:3)) return;
  for(int x=58;x<=70;x++)if(same_page(sequence,x)){
    matched[sequence]|=1u<<side;
    if(matched[sequence]==3){
      sequence++;
      pin_write(observed,sequence&1);
    }
    break;
  }
}
static void select_display(uint8_t output){
  if(selected){selected=false;spi_stop(eye);}
  if((output&8)==0 || ((output&3)!=1 && (output&3)!=2))return;
  data=(output&4)!=0;
  side=output&1;
  selected=true;
  for(unsigned i=0;i<128;i++)buf[i]=0;
  spi_start(eye,buf,data?128:3);
}
static void pet(void *unused) {
  map[0][3]^=1;
  pin_write(active,map[0][3]);
  map[0][2]=0x80;
  map[1][0]&=~0x10;
}
static bool address(void *userdata,uint32_t a,bool read){
  switch(a){case 0x1b:id=0;break;case 0x70:id=1;break;case 0x68:id=2;break;default:return false;}
  count=0;
  return true;
}
static bool put(void *unused,uint8_t v){
  if(count++==0)indexreg[id]=v;
  else {
    if(id==1 && indexreg[id]==1)select_display(v);
    map[id][indexreg[id]++]=v;
  }
  return true;
}
static uint8_t get(void *unused){
  uint8_t r=indexreg[id]++;
  if(id==0&&r==3) {map[0][2]=0;map[1][0]|=0x10;}
  return map[id][r];
}
void chip_init(void){
  map[0][0]=0x2e; map[0][1]=0x15;
  map[1][0]=0x30; map[1][3]=0xff;
  map[2][0x75]=0x47;map[2][0x23]=8;map[2][0x2d]=8;
  active=pin_init("PET",OUTPUT_LOW);
  observed=pin_init("DISPLAY",OUTPUT_LOW);
  eye=spi_init(&(spi_config_t){.sck=pin_init("SCK",INPUT),.mosi=pin_init("MOSI",INPUT),
                .miso=NO_PIN,.mode=0,.done=completed});
  i2c_init(&(i2c_config_t){.sda=pin_init("SDA",INPUT_PULLUP),.scl=pin_init("SCL",INPUT_PULLUP),
    .address=0,.connect=address,.write=put,.read=get});
  timer_start(timer_init(&(timer_config_t){.callback=pet}),2000000,false);
  timer_start(timer_init(&(timer_config_t){.callback=pet}),2300000,false);
}
