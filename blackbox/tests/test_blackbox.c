#include "blackbox.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <float.h>
#include <math.h>
static Blackbox b;
static uint8_t output[BLACKBOX_HEADER_BYTES+BLACKBOX_STORAGE*BLACKBOX_SAMPLE_BYTES+BLACKBOX_EVENT_CAPACITY*BLACKBOX_EVENT_BYTES];
static size_t used;
static int sink(void *ctx,const uint8_t *p,size_t n) { (void)ctx; assert(used+n<=sizeof(output));memcpy(output+used,p,n);used+=n;return 0; }
static int fail(void *ctx,const uint8_t *p,size_t n) { (void)ctx;(void)p;(void)n;return -1; }
static FlightSample sample(uint32_t t) { FlightSample s={0};s.timestamp_ms=t;s.altitude=2;s.position[2]=2;s.flags=BB_FLAG_ACCEL_VALID;return s; }
int main(void) {
 BlackboxConfig c=blackbox_default_config();assert(blackbox_init(&b,&c));
 assert(!blackbox_get_count(&b));assert(!blackbox_sample_at(&b,0));
 assert(blackbox_crc16((const uint8_t *)"123456789",9)==0x29b1);
 for(uint32_t i=0;i<9000;i++) { FlightSample s=sample(i*10); assert(blackbox_push(&b,&s)); }
 assert(b.count==3000 && !b.reason);
 for(uint32_t i=0;i<3000;i++) assert(blackbox_sample_at(&b,i)->timestamp_ms==(6000+i)*10);
 FlightSample impact=sample(90000);impact.accel[2]=100;
 assert(blackbox_push(&b,&impact));assert(b.reason==BB_TRIGGER_HIGH_ACCEL && b.trigger_index==3000);
 blackbox_trigger(&b,BB_TRIGGER_MANUAL);assert(b.reason==BB_TRIGGER_HIGH_ACCEL);
 for(uint32_t i=1;i<=500;i++) { FlightSample s=sample(90000+i*10); assert(blackbox_push(&b,&s)); }
 assert(b.frozen && b.count==3501);assert(!blackbox_push(&b,&impact));
 assert(blackbox_sample_at(&b,0)->timestamp_ms==60000);
 assert(blackbox_sample_at(&b,3500)->timestamp_ms==95000);
 used=0;assert(blackbox_serialize(&b,sink,NULL)==0);assert(!memcmp(output,"BBX1",4));
 assert(blackbox_serialize(&b,fail,NULL)==-2);
 for(uint32_t i=0;i<b.count;i++) { FlightSample decoded;assert(blackbox_decode_sample(output+48+i*92,&decoded));assert(decoded.timestamp_ms==60000+i*10); }
 output[48+12]^=1;FlightSample decoded;assert(!blackbox_decode_sample(output+48,&decoded));
 b.samples[b.start].position[0]+=1;used=0;assert(blackbox_serialize(&b,sink,NULL)==0);
 assert(!blackbox_decode_sample(output+48,&decoded)); /* export cannot hide RAM damage */
 uint8_t bytes[92];FlightSample s=sample(42);blackbox_encode_sample(&s,bytes);assert(blackbox_decode_sample(bytes,&decoded));bytes[91]^=1;assert(!blackbox_decode_sample(bytes,&decoded));
 blackbox_reset(&b);assert(!b.count && !b.frozen && !b.reason && !b.event_count);
 uint32_t base=UINT32_MAX-30009u;
 for(uint32_t i=0;i<3100;i++) { s=sample(base+i*10);assert(blackbox_push(&b,&s)); }
 assert(b.count==3000);blackbox_trigger(&b,BB_TRIGGER_MANUAL);
 uint32_t trigger=b.trigger_ms;
 for(uint32_t i=1;i<=500;i++) { s=sample(trigger+i*10);assert(blackbox_push(&b,&s)); }
 assert(b.frozen && b.reason==BB_TRIGGER_MANUAL);
 blackbox_reset(&b);s=sample(UINT32_MAX-99);assert(blackbox_push(&b,&s));blackbox_trigger(&b,BB_TRIGGER_MANUAL);
 s=sample(4900);assert(blackbox_push(&b,&s));assert(b.frozen);
 blackbox_reset(&b);s=sample(100);assert(blackbox_push(&b,&s));assert(!blackbox_push(&b,&s));s.timestamp_ms=99;assert(!blackbox_push(&b,&s));
 blackbox_tick(&b,400);assert(b.reason==BB_TRIGGER_WATCHDOG);blackbox_tick(&b,5400);assert(b.frozen);
 blackbox_reset(&b);for(unsigned i=0;i<130;i++) assert(blackbox_event(&b,i,BB_EVENT_ARM,(int32_t)i));assert(b.event_count==128);
 blackbox_trigger(&b,BB_TRIGGER_MANUAL);assert(b.event_dropped==1);assert(!blackbox_event(&b,200,BB_EVENT_LAND,0));assert(b.event_dropped==2);
 blackbox_reset(&b);c.post_ms=0;assert(blackbox_init(&b,&c));s=sample(1);s.attitude[0]=2;assert(blackbox_push(&b,&s));assert(b.frozen && b.reason==BB_TRIGGER_ATTITUDE_LIMIT);
 c.post_ms=5001;assert(!blackbox_init(&b,&c));
 s=sample(0);s.gyro[0]=20;c=blackbox_default_config();assert(blackbox_detect(&c,&s)==BB_TRIGGER_HIGH_ANGULAR_RATE);
 s=sample(0);s.velocity[2]=-5;assert(blackbox_detect(&c,&s)==BB_TRIGGER_ALTITUDE_DROP);
 s=sample(0);s.flags=BB_FLAG_COLLISION;assert(blackbox_detect(&c,&s)==BB_TRIGGER_SIM_CRASH);
 blackbox_reset(&b);s=sample(0);assert(blackbox_push(&b,&s));s.timestamp_ms=1;assert(!blackbox_push(&b,&s));
 c.post_ms=0;assert(blackbox_init(&b,&c));blackbox_trigger(&b,BB_TRIGGER_NONE);assert(!b.frozen);
 c=blackbox_default_config();c.watchdog_ms=1001;assert(!blackbox_init(&b,&c));
 c=blackbox_default_config();assert(blackbox_init(&b,&c));
 for(uint32_t i=0;i<3000;i++) {s=sample(i*10);assert(blackbox_push(&b,&s));}
 s=sample(30190);assert(blackbox_push(&b,&s));assert(!b.reason);
 assert(blackbox_sample_at(&b,0)->timestamp_ms==190);
 /* Extreme but finite telemetry must not bypass detection via inf > inf. */
 c=blackbox_default_config();c.acceleration_limit=1e20f;c.angular_rate_limit=1e20f;
 s=sample(0);s.accel[0]=2e20f;assert(blackbox_detect(&c,&s)==BB_TRIGGER_HIGH_ACCEL);
 s=sample(0);s.gyro[0]=2e20f;assert(blackbox_detect(&c,&s)==BB_TRIGGER_HIGH_ANGULAR_RATE);
 s=sample(0);s.accel[0]=5e19f;s.gyro[0]=5e19f;assert(blackbox_detect(&c,&s)==BB_TRIGGER_NONE);
 c.acceleration_limit=FLT_MAX;s=sample(0);s.accel[0]=FLT_MAX;s.accel[1]=FLT_MAX;
 assert(blackbox_detect(&c,&s)==BB_TRIGGER_HIGH_ACCEL);
 c=blackbox_default_config();s=sample(0);s.accel[0]=NAN;
 assert(blackbox_detect(&c,&s)==BB_TRIGGER_INTERNAL_ERROR);
 s.flags=0;s.motor[0]=NAN;s.battery_voltage=NAN;
 assert(blackbox_detect(&c,&s)==BB_TRIGGER_NONE);
 printf("C assertions passed. sample=%zu recorder=%zu events=%zu bytes\n",sizeof(FlightSample),sizeof(Blackbox),sizeof(BlackboxEvent));return 0;
}
