#ifndef PRAHARI_MONITOR_H
#define PRAHARI_MONITOR_H

#include <stddef.h>
#include <stdint.h>

#ifdef _WIN32
#define PRAHARI_API __declspec(dllexport)
#else
#define PRAHARI_API
#endif

#define PRAHARI_MODE_COUNT 7
#define PRAHARI_MAX_OBSTACLES 8

typedef enum {
    PRAHARI_DISARMED = 0,
    PRAHARI_MANUAL = 1,
    PRAHARI_HOLD = 2,
    PRAHARI_AUTO = 3,
    PRAHARI_RTL = 4,
    PRAHARI_LAND = 5,
    PRAHARI_FAILSAFE = 6
} prahari_mode_t;

typedef enum {
    PRAHARI_PASS = 0,
    PRAHARI_MODIFY = 1,
    PRAHARI_OVERRIDE = 2,
    PRAHARI_DECISION_FAILSAFE = 3
} prahari_decision_t;

enum {
    PRAHARI_P1_LAND_SEQUENCE = 1u << 0,
    PRAHARI_P2_HIGH_UNCERTAINTY_SPEED = 1u << 1,
    PRAHARI_P3_BAD_FLOW_DESCENT = 1u << 2,
    PRAHARI_P4_CRITICAL_ESTIMATOR_RESPONSE = 1u << 3,
    PRAHARI_P5_FLIGHT_ENVELOPE = 1u << 4,
    PRAHARI_P6_COLLISION_HORIZON = 1u << 5,
    PRAHARI_P7_COMMAND_MODE_VALIDITY = 1u << 6,
    PRAHARI_P8_FAILSAFE_REACHABILITY = 1u << 7
};

typedef struct {
    double covariance_high_m2;
    double safe_horizontal_speed_mps;
    double flow_min_quality;
    double bad_flow_timeout_s;
    uint32_t critical_response_steps;
    double min_altitude_m;
    double max_altitude_m;
    double max_speed_mps;
    double max_horizontal_speed_mps;
    double max_vertical_speed_mps;
    double max_yaw_rate_rps;
    double max_tilt_rad;
    double geofence_min_x_m;
    double geofence_max_x_m;
    double geofence_min_y_m;
    double geofence_max_y_m;
    double collision_margin_m;
    uint32_t lookahead_steps;
    uint32_t mode_transition_masks[PRAHARI_MODE_COUNT];
} prahari_config_t;

typedef struct {
    double vx_mps;
    double vy_mps;
    double vz_mps;
    double yaw_rate_rps;
    uint32_t mode;
} prahari_intent_t;

typedef struct {
    double center_m[3];
    double radius_m;
} prahari_obstacle_t;

typedef struct {
    double position_m[3];
    double covariance_trace_m2;
    double flow_quality;
    uint32_t estimator_health;
    double tilt_rad;
    uint32_t current_mode;
    uint32_t land_state_allowed;
    uint32_t safe_descent_authorized;
    uint32_t fallback_reachable;
    uint32_t obstacle_count;
    prahari_obstacle_t obstacles[PRAHARI_MAX_OBSTACLES];
} prahari_context_t;

typedef struct {
    double bad_flow_duration_s;
    uint32_t critical_estimator_steps;
} prahari_memory_t;

typedef struct {
    prahari_intent_t executed_action;
    uint32_t decision;
    uint32_t candidate_property_mask;
    uint32_t residual_property_mask;
} prahari_result_t;

PRAHARI_API void prahari_default_config(prahari_config_t *config);
PRAHARI_API void prahari_reset(prahari_memory_t *memory);
PRAHARI_API uint32_t prahari_monitor_update_and_evaluate(
    const prahari_config_t *config,
    prahari_memory_t *memory,
    const prahari_context_t *context,
    const prahari_intent_t *intent,
    double dt_s
);
PRAHARI_API prahari_result_t prahari_shield_step(
    const prahari_config_t *config,
    prahari_memory_t *memory,
    const prahari_context_t *context,
    const prahari_intent_t *candidate,
    double dt_s
);
PRAHARI_API size_t prahari_sizeof_config(void);
PRAHARI_API size_t prahari_sizeof_context(void);
PRAHARI_API size_t prahari_sizeof_memory(void);
PRAHARI_API size_t prahari_sizeof_result(void);

static inline int saarthi_monitor_flight_envelope(double altitude_m, double speed_mps) {
    return altitude_m >= 0.10 && altitude_m <= 30.0 && speed_mps >= 0.0 && speed_mps <= 5.0;
}

#endif
