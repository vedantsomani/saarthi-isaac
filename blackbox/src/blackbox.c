#include "blackbox.h"
#include <string.h>
#include <math.h>
BlackboxConfig blackbox_default_config(void) {
 BlackboxConfig c={5000,250,80.0f,12.0f,1.05f,4.0f}; return c;
}
bool blackbox_init(Blackbox *b,const BlackboxConfig *c) {
 if(!b||!c||c->post_ms>BLACKBOX_MAX_POST_SEC*1000u||c->watchdog_ms<BLACKBOX_MIN_PERIOD_MS||c->watchdog_ms>BLACKBOX_MAX_WATCHDOG_MS||
 !isfinite(c->acceleration_limit)||c->acceleration_limit<=0||
 !isfinite(c->angular_rate_limit)||c->angular_rate_limit<=0||
 !isfinite(c->attitude_limit)||c->attitude_limit<=0||
 !isfinite(c->descent_limit)||c->descent_limit<=0) return false;
 memset(b,0,sizeof(*b)); b->config=*c; b->trigger_index=UINT32_MAX; return true;
}
void blackbox_reset(Blackbox *b) { BlackboxConfig c=b->config; (void)blackbox_init(b,&c); }
const FlightSample *blackbox_sample_at(const Blackbox *b,size_t i) { return i<b->count ? &b->samples[(b->start+i)%BLACKBOX_STORAGE] : NULL; }
size_t blackbox_get_count(const Blackbox *b) { return b->count; }
bool blackbox_is_triggered(const Blackbox *b) { return b->reason!=BB_TRIGGER_NONE; }
bool blackbox_event(Blackbox *b,uint32_t t,uint16_t id,int32_t value) {
 if(b->frozen) return false;
 if(b->event_count==BLACKBOX_EVENT_CAPACITY) {
  /* Once triggered preserve event history; report omitted later events. */
  if(b->reason) { b->event_dropped++; return false; }
  b->event_start=(b->event_start+1)%BLACKBOX_EVENT_CAPACITY; b->event_count--;
 }
 BlackboxEvent *e=&b->events[(b->event_start+b->event_count++)%BLACKBOX_EVENT_CAPACITY];
 e->timestamp_ms=t; e->event_id=id; e->value=value; return true;
}
static void trigger_at(Blackbox *b,BlackboxTrigger r,uint32_t t,uint32_t i) {
 if(b->reason||b->frozen||r<=BB_TRIGGER_NONE||r>BB_TRIGGER_INTERNAL_ERROR) return;
 b->reason=r; b->trigger_ms=t; b->trigger_index=i;
 (void)blackbox_event(b,t,BB_EVENT_CRASH_TRIGGER,(int32_t)r);
}
void blackbox_trigger(Blackbox *b,BlackboxTrigger r) {
 trigger_at(b,r,b->has_timestamp?b->last_ms:0,b->count?b->count-1:UINT32_MAX);
 if(b->reason && b->config.post_ms==0) b->frozen=true;
}
void blackbox_tick(Blackbox *b,uint32_t t) {
 if(b->frozen) return;
 if(!b->reason && b->has_timestamp && b->config.watchdog_ms && (uint32_t)(t-b->last_ms)>b->config.watchdog_ms && (uint32_t)(t-b->last_ms)<0x80000000u)
  trigger_at(b,BB_TRIGGER_WATCHDOG,t,UINT32_MAX);
 if(b->reason && (uint32_t)(t-b->trigger_ms)>=b->config.post_ms && (uint32_t)(t-b->trigger_ms)<0x80000000u) b->frozen=true;
}
bool blackbox_push(Blackbox *b,const FlightSample *s) {
 if(!b||!s||b->frozen) return false;
 if(b->has_timestamp && ((uint32_t)(s->timestamp_ms-b->last_ms)<BLACKBOX_MIN_PERIOD_MS || (uint32_t)(s->timestamp_ms-b->last_ms)>=0x80000000u)) return false;
 if(b->reason && (uint32_t)(s->timestamp_ms-b->trigger_ms)>b->config.post_ms) { b->frozen=true; return false; }
 if(!b->reason) {
  BlackboxTrigger r=blackbox_detect(&b->config,s);
  if(b->has_timestamp && b->config.watchdog_ms && (uint32_t)(s->timestamp_ms-b->last_ms)>b->config.watchdog_ms) r=BB_TRIGGER_WATCHDOG;
  else {
   /* <=100 expiration steps at worst (<=25 by default), one in normal 100 Hz
      operation. Rate and watchdog bounds make this independent of capacity. */
   while(b->count && (uint32_t)(s->timestamp_ms-blackbox_sample_at(b,0)->timestamp_ms)>BLACKBOX_HISTORY_SEC*1000u) {
    b->start=(b->start+1)%BLACKBOX_STORAGE; b->count--;
   }
  }
  if(r) trigger_at(b,r,s->timestamp_ms,b->count);
 }
 if(!b->reason) {
  if(b->count>=BLACKBOX_CAPACITY) {
   b->start=(b->start+1)%BLACKBOX_STORAGE; b->count--;
  }
 }
 if(b->count>=BLACKBOX_STORAGE) { b->frozen=true; return false; }
 FlightSample *dst=&b->samples[(b->start+b->count++)%BLACKBOX_STORAGE]; *dst=*s;
 uint8_t encoded[BLACKBOX_SAMPLE_BYTES]; blackbox_encode_sample(dst,encoded);
 dst->crc=(uint16_t)((uint16_t)encoded[90]|(uint16_t)encoded[91]<<8);
 b->last_ms=s->timestamp_ms; b->has_timestamp=true;
 if(b->reason && (uint32_t)(s->timestamp_ms-b->trigger_ms)>=b->config.post_ms) b->frozen=true;
 return true;
}
