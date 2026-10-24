#include "blackbox_crc.h"
#include <string.h>
#include <float.h>
_Static_assert(FLT_RADIX==2 && FLT_MANT_DIG==24 && FLT_MAX_EXP==128, "IEEE binary32 required");
uint16_t blackbox_crc16(const uint8_t *p,size_t n) {
 uint16_t crc=0xffff;
 while(n--) { crc ^= (uint16_t)*p++ << 8;
  for(unsigned i=0;i<8;i++) crc=(uint16_t)((crc & 0x8000) ? (crc<<1)^0x1021 : crc<<1);
 } return crc;
}
static void put32(uint8_t *p,uint32_t v) { for(unsigned i=0;i<4;i++) p[i]=(uint8_t)(v>>(8*i)); }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24; }
void blackbox_encode_sample(const FlightSample *s,uint8_t p[BLACKBOX_SAMPLE_BYTES]) {
 put32(p,s->timestamp_ms);
 /* memcpy each scalar's bits; never serialize struct padding. */
 const float *groups[]={s->position,s->velocity,s->attitude,s->gyro,s->accel,&s->altitude,s->motor,&s->battery_voltage};
 const unsigned counts[]={3,3,3,3,3,1,4,1}; unsigned offset=4;
 for(unsigned g=0;g<8;g++) for(unsigned i=0;i<counts[g];i++) {
  uint32_t bits; memcpy(&bits,&groups[g][i],4); put32(p+offset,bits); offset+=4;
 }
 p[88]=(uint8_t)s->flags; p[89]=(uint8_t)(s->flags>>8);
 uint16_t crc=blackbox_crc16(p,90); p[90]=(uint8_t)crc; p[91]=(uint8_t)(crc>>8);
}
bool blackbox_decode_sample(const uint8_t p[BLACKBOX_SAMPLE_BYTES],FlightSample *s) {
 uint16_t crc=(uint16_t)((uint16_t)p[90]|(uint16_t)p[91]<<8);
 if(blackbox_crc16(p,90)!=crc) return false;
 s->timestamp_ms=get32(p);
 float *groups[]={s->position,s->velocity,s->attitude,s->gyro,s->accel,&s->altitude,s->motor,&s->battery_voltage};
 const unsigned counts[]={3,3,3,3,3,1,4,1}; unsigned offset=4;
 for(unsigned g=0;g<8;g++) for(unsigned i=0;i<counts[g];i++) {
  uint32_t bits=get32(p+offset); memcpy(&groups[g][i],&bits,4); offset+=4;
 }
 s->flags=(uint16_t)((uint16_t)p[88]|(uint16_t)p[89]<<8); s->crc=crc; return true;
}
