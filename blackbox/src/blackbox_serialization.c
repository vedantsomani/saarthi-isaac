#include "blackbox.h"
#include <string.h>
static void u32(uint8_t *p,uint32_t v) { for(unsigned i=0;i<4;i++) p[i]=(uint8_t)(v>>(8*i)); }
static void u16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8); }
int blackbox_serialize(const Blackbox *b,BlackboxWrite write,void *ctx) {
 if(!b||!write) return -1;
 uint8_t h[BLACKBOX_HEADER_BYTES]={0}; memcpy(h,"BBX1",4);
 u16(h+4,1);u16(h+6,BLACKBOX_SAMPLE_BYTES);u32(h+8,b->count);
 u32(h+12,BLACKBOX_RATE_HZ);u32(h+16,b->trigger_index);u32(h+20,(uint32_t)b->reason);
 u32(h+24,b->trigger_ms);u32(h+28,b->event_count);u32(h+32,b->config.post_ms);
 u32(h+36,b->event_dropped);u32(h+40,b->frozen?1u:0u);u16(h+44,BLACKBOX_HEADER_BYTES);
 u16(h+46,blackbox_crc16(h,46)); if(write(ctx,h,sizeof(h))) return -2;
 uint8_t data[BLACKBOX_SAMPLE_BYTES];
 for(size_t i=0;i<b->count;i++) {
  const FlightSample *s=blackbox_sample_at(b,i); blackbox_encode_sample(s,data);
  /* Preserve the stored checksum: RAM corruption must not be healed on export. */
  u16(data+90,s->crc); if(write(ctx,data,sizeof(data))) return -2;
 }
 for(uint32_t i=0;i<b->event_count;i++) {
  const BlackboxEvent *e=&b->events[(b->event_start+i)%BLACKBOX_EVENT_CAPACITY];
  u32(data,e->timestamp_ms);u16(data+4,e->event_id);u32(data+6,(uint32_t)e->value);
  u16(data+10,blackbox_crc16(data,10));if(write(ctx,data,BLACKBOX_EVENT_BYTES)) return -2;
 } return 0;
}
