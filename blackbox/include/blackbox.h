#ifndef BLACKBOX_H
#define BLACKBOX_H
#include "blackbox_types.h"
#include "blackbox_crc.h"
BlackboxConfig blackbox_default_config(void);
bool blackbox_init(Blackbox *bb, const BlackboxConfig *config);
void blackbox_reset(Blackbox *bb);
bool blackbox_push(Blackbox *bb, const FlightSample *sample);
void blackbox_trigger(Blackbox *bb, BlackboxTrigger reason);
void blackbox_tick(Blackbox *bb, uint32_t now_ms);
bool blackbox_is_triggered(const Blackbox *bb);
size_t blackbox_get_count(const Blackbox *bb);
const FlightSample *blackbox_sample_at(const Blackbox *bb, size_t index);
bool blackbox_event(Blackbox *bb, uint32_t timestamp_ms, uint16_t id, int32_t value);
BlackboxTrigger blackbox_detect(const BlackboxConfig *config, const FlightSample *sample);
/* Sink returns zero on success. No filesystem dependency in core. */
typedef int (*BlackboxWrite)(void *context, const uint8_t *data, size_t size);
int blackbox_serialize(const Blackbox *bb, BlackboxWrite sink, void *context);
#endif
