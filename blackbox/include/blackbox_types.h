#ifndef BLACKBOX_TYPES_H
#define BLACKBOX_TYPES_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "blackbox_config.h"
typedef enum {
 BB_TRIGGER_NONE, BB_TRIGGER_MANUAL, BB_TRIGGER_HIGH_ACCEL,
 BB_TRIGGER_HIGH_ANGULAR_RATE, BB_TRIGGER_ATTITUDE_LIMIT,
 BB_TRIGGER_ALTITUDE_DROP, BB_TRIGGER_SIM_CRASH, BB_TRIGGER_WATCHDOG,
 BB_TRIGGER_INTERNAL_ERROR
} BlackboxTrigger;
enum { BB_EVENT_ARM=1, BB_EVENT_DISARM, BB_EVENT_TAKEOFF, BB_EVENT_LAND,
 BB_EVENT_CONTROL_MODE_CHANGE, BB_EVENT_GPS_LOSS, BB_EVENT_COLLISION,
 BB_EVENT_CRASH_TRIGGER, BB_EVENT_RESET, BB_EVENT_FAULT };
enum { BB_FLAG_ACCEL_VALID=1, BB_FLAG_BATTERY_VALID=2, BB_FLAG_MOTORS_VALID=4,
 BB_FLAG_COLLISION=8, BB_FLAG_ACCEL_DERIVED=16, BB_FLAG_SYNTHETIC=32 };
/* ENU position/velocity/acceleration, body gyro, radians; motor thrust in N. */
typedef struct {
 uint32_t timestamp_ms;
 float position[3], velocity[3], attitude[3], gyro[3], accel[3];
 float altitude, motor[4], battery_voltage;
 uint16_t flags, crc;
} FlightSample;
typedef struct { uint32_t timestamp_ms; uint16_t event_id; int32_t value; } BlackboxEvent;
typedef struct {
 uint32_t post_ms, watchdog_ms;
 float acceleration_limit, angular_rate_limit, attitude_limit, descent_limit;
} BlackboxConfig;
typedef struct {
 FlightSample samples[BLACKBOX_STORAGE];
 BlackboxEvent events[BLACKBOX_EVENT_CAPACITY];
 BlackboxConfig config;
 uint32_t start, count, event_start, event_count, trigger_index, trigger_ms;
 uint32_t last_ms, event_dropped;
 BlackboxTrigger reason;
 bool frozen, has_timestamp;
} Blackbox;
_Static_assert(sizeof(float)==4, "binary32 float required");
_Static_assert(sizeof(FlightSample)==BLACKBOX_SAMPLE_BYTES, "unexpected sample ABI");
_Static_assert(offsetof(FlightSample,crc)==90, "unexpected CRC offset");
#endif
