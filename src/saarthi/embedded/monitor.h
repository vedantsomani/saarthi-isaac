#ifndef SAARTHI_MONITOR_H
#define SAARTHI_MONITOR_H
static inline int saarthi_monitor_flight_envelope(float altitude_m, float speed_mps) {
    return altitude_m >= 0.10f && altitude_m <= 30.0f && speed_mps >= 0.0f && speed_mps <= 5.0f;
}
#endif
