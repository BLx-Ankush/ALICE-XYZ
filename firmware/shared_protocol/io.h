#pragma once
#include <Arduino.h>
#include <driver/twai.h>
#include <Wire.h>
#include "protocol.h"
namespace alice {
inline bool write8(uint8_t address,uint8_t reg,uint8_t value){
 Wire.beginTransmission(address);Wire.write(reg);Wire.write(value);return Wire.endTransmission()==0;
}
inline bool readBytes(uint8_t addr,uint8_t reg,uint8_t *p,size_t count){
 Wire.beginTransmission(addr);Wire.write(reg);
 if(Wire.endTransmission(false)||Wire.requestFrom(addr,count,true)!=count)return false;
 while(count--)*p++=Wire.read();
 return true;
}
inline int16_t be(const uint8_t *b){return int16_t(uint16_t(b[0])<<8|b[1]);}
inline bool ina(float &v,float &amps,float shunt){
 uint8_t b[2];
 if(!readBytes(INA,2,b,2))return false;
 v=be(b)*.00125f;
 if(!readBytes(INA,1,b,2))return false;
 amps=be(b)*.0000025f/shunt;
 return true;
}
inline bool inaStart(uint16_t limit){
 pinMode(ALERT,INPUT_PULLUP);
 const uint16_t params[]={0x4127,limit,0x8000};
 const uint8_t regs[]={0,7,6};
 for(int i=0;i<3;i++){
  Wire.beginTransmission(INA);Wire.write(regs[i]);Wire.write(uint8_t(params[i]>>8));Wire.write(uint8_t(params[i]));
  if(Wire.endTransmission())return false;
 }
 return true;
}
inline bool canStart(){
 twai_general_config_t g=TWAI_GENERAL_CONFIG_DEFAULT(gpio_num_t(TX),gpio_num_t(RX),TWAI_MODE_NORMAL);
 twai_timing_config_t t=TWAI_TIMING_CONFIG_1MBITS();
 twai_filter_config_t f=TWAI_FILTER_CONFIG_ACCEPT_ALL();
 return twai_driver_install(&g,&t,&f)==ESP_OK&&twai_start()==ESP_OK;
}
inline bool receive(uint16_t &id,Frame &f){
 twai_message_t m={};
 if(twai_receive(&m,0)!=ESP_OK||m.extd||m.rtr||m.data_length_code!=8)return false;
 id=m.identifier;memcpy(f.d,m.data,8);return true;
}
inline void sendFrame(uint16_t id,const Frame &f){
 twai_message_t m={};m.identifier=id;m.data_length_code=8;m.ss=1;memcpy(m.data,f.d,8);
 twai_transmit(&m,0);
}
struct Sts {
 uint8_t buf[100]={},rx[24]={};unsigned used=0;
 void begin(){pinMode(TXEN,OUTPUT);digitalWrite(TXEN,LOW);Serial1.begin(1000000,SERIAL_8N1,SERVO_RX,SERVO_TX);}
 void tx(uint8_t id,uint8_t code,uint8_t n){
  buf[0]=buf[1]=255;buf[2]=id;buf[3]=n+2;buf[4]=code;uint8_t sum=0;
  for(int i=2;i<5+n;i++)sum+=buf[i];
  buf[5+n]=~sum;
  digitalWrite(TXEN,HIGH);Serial1.write(buf,n+6);Serial1.flush();digitalWrite(TXEN,LOW);
 }
 bool poll(uint8_t id,unsigned n){
  for(int i=0;i<32&&Serial1.available();i++){
   int c=Serial1.read();if(c<0)break;
   if(used<2&&c!=255){used=0;continue;}
   rx[used++]=c;
   if(used==4&&(rx[2]!=id||rx[3]!=n+2)){used=0;continue;}
   if(used==n+6){
    used=0;uint8_t sum=0;for(unsigned k=2;k<n+6;k++)sum+=rx[k];
    if(sum==255&&rx[4]==0)return true;
   }
  }
  return false;
 }
 bool ping(int id){
  for(int t=0;t<3;t++){
   used=0;tx(id,1,0);uint32_t start=micros();
   while(uint32_t(micros()-start)<8000)if(poll(id,0))return true;
  }
  return false;
 }
 void request(uint8_t id){used=0;buf[5]=56;buf[6]=8;tx(id,2,2);}
 void torqueOff(){buf[5]=40;buf[6]=0;tx(254,3,2);}
 void goals(int first,const float *rad,int count){
  if(count>16)return;
  buf[5]=42;buf[6]=2;
  for(int i=0;i<count;i++){
   if(!isfinite(rad[i])||fabsf(rad[i])>3.141593f)return;
   int v=int(clip(2048+rad[i]*651.8986469f,0,4095));
   buf[7+3*i]=first+i;buf[8+3*i]=v;buf[9+3*i]=v>>8;
  }
  tx(254,0x83,2+3*count);
 }
};
}
