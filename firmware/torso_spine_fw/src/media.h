#pragma once
#include <driver/i2s.h>
#include "reflex.h"
namespace media {
using namespace alice;
constexpr int samples=64;
volatile Mood sound=CALM;
volatile uint32_t voice=0;
volatile float bearing=0;
int32_t fr[2*samples],lr[2*samples],stereo[2*samples];
void synth(Mood mood){
 static float phase=0,slow=0;
 for(int i=0;i<samples;i++){
  slow+=.00040f;if(slow>6.283185f)slow-=6.283185f;
  float f=mood==HAPPY?85+8*sinf(4*slow):mood==ALERTED?880+200*sinf(slow):mood==HUNGER?61+21*sinf(2*slow):0;
  phase+=f*.00019635f;if(phase>6.283185f)phase-=6.283185f;
  float env=mood==HUNGER?fmaxf(0,sinf(slow)):mood==ALERTED?fmaxf(0,sinf(3*slow)):1;
  int32_t a=f?int32_t((sinf(phase)+.25f*sinf(phase*2))*env*120000000):0;
  stereo[2*i]=stereo[2*i+1]=a;
 }
}
#ifndef ALICE_WOKWI
bool initAudio(){
 i2s_config_t c={};c.mode=i2s_mode_t(I2S_MODE_MASTER|I2S_MODE_RX);c.sample_rate=32000;c.bits_per_sample=I2S_BITS_PER_SAMPLE_32BIT;
 c.channel_format=I2S_CHANNEL_FMT_RIGHT_LEFT;c.communication_format=I2S_COMM_FORMAT_STAND_I2S;
 c.dma_buf_count=6;c.dma_buf_len=samples;c.tx_desc_auto_clear=true;
 i2s_pin_config_t pin={};pin.mck_io_num=-1;pin.bck_io_num=12;pin.ws_io_num=11;pin.data_in_num=13;pin.data_out_num=-1;
 if(i2s_driver_install(I2S_NUM_0,&c,0,nullptr)!=ESP_OK||i2s_set_pin(I2S_NUM_0,&pin)!=ESP_OK)return false;
 c.mode=i2s_mode_t(I2S_MODE_SLAVE|I2S_MODE_RX|I2S_MODE_TX);pin.bck_io_num=40;pin.ws_io_num=41;pin.data_in_num=14;pin.data_out_num=42;
 return i2s_driver_install(I2S_NUM_1,&c,0,nullptr)==ESP_OK&&i2s_set_pin(I2S_NUM_1,&pin)==ESP_OK;
}
void audio(void*){
 for(;;){
  size_t a=0,b=0;
  i2s_read(I2S_NUM_0,fr,sizeof fr,&a,5);i2s_read(I2S_NUM_1,lr,sizeof lr,&b,5);
  float turn=0;
  if(a==sizeof fr&&b==sizeof lr&&direction(fr,lr,samples,turn)){bearing=turn;voice=micros();}
  Mood m=sound;synth(m);digitalWrite(2,m==HAPPY||m==ALERTED||m==HUNGER);
  i2s_write(I2S_NUM_1,stereo,sizeof stereo,&a,3);
 }
}
#endif
SPIClass eyes(FSPI);
bool transfer(int side,bool data,const uint8_t *p,int n){
 if(!write8(PCA,1,8|(side?1:2)|(data?4:0)))return false;
 eyes.beginTransaction(SPISettings(4000000,MSBFIRST,SPI_MODE0));
 eyes.writeBytes(p,n);
 eyes.endTransaction();return write8(PCA,1,11);
}
bool startEyes(){
 eyes.begin(36,-1,35,-1);
 if(!write8(PCA,1,3)||!write8(PCA,3,0x30))return false;
 delay(5);if(!write8(PCA,1,11))return false;
 const uint8_t init[]={0xae,0x20,0x02,0xa8,63,0x8d,0x14,0xa1,0xc8,0x81,0x70,0xaf};
 return transfer(0,false,init,sizeof init)&&transfer(1,false,init,sizeof init);
}
void render(Mood mood,uint32_t t,int page){
 uint8_t cmd[]={uint8_t(0xb0+page),0,0x10},buf[128]={};
 int eye=64+int(6*sinf(t*.000003f)),blink=t%3500000<90000;
 for(int x=0;x<128;x++){
  int dx=x-eye;
  for(int z=0;z<8;z++){
   int dy=8*page+z-32;bool ink=false;
   if(mood==SLEEP||blink)ink=abs(dx)<25&&abs(dy)<2;
   else if(mood==HAPPY)ink=abs(dx)<25&&abs(dy+9-dx*dx/45)<3;
   else if(mood==HUNGER)ink=abs(dx)<21&&dy>=5&&dy<=14;
   else ink=dx*dx+dy*dy<(mood==ALERTED?484:256)&&((dx-5)*(dx-5)+(dy+5)*(dy+5)>13);
   if(ink)buf[x]|=1<<z;
  }
 }
 for(int s=0;s<2;s++){transfer(s,false,cmd,3);transfer(s,true,buf,128);}
}
}
