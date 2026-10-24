/* Desktop ABI only. Caller owns each recorder; no singleton and no heap. */
#include "blackbox.h"
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif
API size_t bb_size(void) { return sizeof(Blackbox); }
API size_t bb_sample_size(void) { return sizeof(FlightSample); }
API size_t bb_event_size(void) { return sizeof(BlackboxEvent); }
API int bb_init(Blackbox *b,const BlackboxConfig *c) { return blackbox_init(b,c); }
API int bb_push(Blackbox *b,const FlightSample *s) { return blackbox_push(b,s); }
API void bb_trigger(Blackbox *b,int r) { blackbox_trigger(b,(BlackboxTrigger)r); }
API void bb_tick(Blackbox *b,uint32_t t) { blackbox_tick(b,t); }
API void bb_reset(Blackbox *b) { blackbox_reset(b); }
API uint32_t bb_count(const Blackbox *b) { return b->count; }
API int bb_reason(const Blackbox *b) { return (int)b->reason; }
API int bb_frozen(const Blackbox *b) { return b->frozen; }
API uint32_t bb_trigger_ms(const Blackbox *b) { return b->trigger_ms; }
API int bb_event(Blackbox *b,uint32_t t,uint16_t id,int32_t v) { return blackbox_event(b,t,id,v); }
API int bb_export(const Blackbox *b,BlackboxWrite sink,void *ctx) { return blackbox_serialize(b,sink,ctx); }
API uint16_t bb_crc(const uint8_t *p,size_t n) { return blackbox_crc16(p,n); }
