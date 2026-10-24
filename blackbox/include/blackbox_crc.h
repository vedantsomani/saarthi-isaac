#ifndef BLACKBOX_CRC_H
#define BLACKBOX_CRC_H
#include "blackbox_types.h"
uint16_t blackbox_crc16(const uint8_t *data, size_t size);
void blackbox_encode_sample(const FlightSample *sample, uint8_t out[BLACKBOX_SAMPLE_BYTES]);
bool blackbox_decode_sample(const uint8_t in[BLACKBOX_SAMPLE_BYTES], FlightSample *sample);
#endif
