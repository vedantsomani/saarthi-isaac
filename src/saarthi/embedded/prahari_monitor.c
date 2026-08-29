#include "prahari_monitor.h"

#include <math.h>
#include <string.h>

static double clamp_value(double value, double minimum, double maximum) {
    return fmax(minimum, fmin(maximum, value));
}

static double horizontal_speed(const prahari_intent_t *intent) {
    return hypot(intent->vx_mps, intent->vy_mps);
}

static double total_speed(const prahari_intent_t *intent) {
    return sqrt(
        intent->vx_mps * intent->vx_mps
        + intent->vy_mps * intent->vy_mps
        + intent->vz_mps * intent->vz_mps
    );
}

static int safe_fallback_mode(uint32_t mode) {
    return mode == PRAHARI_DISARMED || mode == PRAHARI_HOLD || mode == PRAHARI_RTL
        || mode == PRAHARI_LAND || mode == PRAHARI_FAILSAFE;
}

static void predicted_position(
    const prahari_context_t *context,
    const prahari_intent_t *intent,
    double dt_s,
    uint32_t step,
    double output[3]
) {
    const double horizon_s = dt_s * (double)step;
    output[0] = context->position_m[0] + intent->vx_mps * horizon_s;
    output[1] = context->position_m[1] + intent->vy_mps * horizon_s;
    output[2] = context->position_m[2] + intent->vz_mps * horizon_s;
}

static double distance_squared(const double first[3], const double second[3]) {
    const double x = first[0] - second[0];
    const double y = first[1] - second[1];
    const double z = first[2] - second[2];
    return x * x + y * y + z * z;
}

static int segment_intersects_sphere(
    const double start[3],
    const double end[3],
    const double center[3],
    double radius
) {
    double segment[3];
    double offset[3];
    double closest[3];
    double length_squared = 0.0;
    double dot = 0.0;
    for (size_t index = 0; index < 3; ++index) {
        segment[index] = end[index] - start[index];
        offset[index] = center[index] - start[index];
        length_squared += segment[index] * segment[index];
        dot += offset[index] * segment[index];
    }
    if (length_squared <= 0.0) {
        return distance_squared(start, center) <= radius * radius;
    }
    const double fraction = clamp_value(dot / length_squared, 0.0, 1.0);
    for (size_t index = 0; index < 3; ++index) {
        closest[index] = start[index] + fraction * segment[index];
    }
    return distance_squared(closest, center) <= radius * radius;
}

static void update_memory(
    const prahari_config_t *config,
    prahari_memory_t *memory,
    const prahari_context_t *context,
    double dt_s
) {
    if (context->flow_quality < config->flow_min_quality) {
        memory->bad_flow_duration_s += dt_s;
    } else {
        memory->bad_flow_duration_s = 0.0;
    }
    if (context->estimator_health == 3u) {
        memory->critical_estimator_steps += 1u;
    } else {
        memory->critical_estimator_steps = 0u;
    }
}

static uint32_t evaluate(
    const prahari_config_t *config,
    const prahari_memory_t *memory,
    const prahari_context_t *context,
    const prahari_intent_t *intent,
    double dt_s
) {
    uint32_t mask = 0u;
    const double horizontal = horizontal_speed(intent);
    const double speed = total_speed(intent);
    if (intent->mode == PRAHARI_LAND
        && !(context->safe_descent_authorized && context->land_state_allowed)) {
        mask |= PRAHARI_P1_LAND_SEQUENCE;
    }
    if (context->covariance_trace_m2 > config->covariance_high_m2
        && horizontal > config->safe_horizontal_speed_mps) {
        mask |= PRAHARI_P2_HIGH_UNCERTAINTY_SPEED;
    }
    if (memory->bad_flow_duration_s > config->bad_flow_timeout_s && intent->vz_mps < 0.0) {
        mask |= PRAHARI_P3_BAD_FLOW_DESCENT;
    }
    if (memory->critical_estimator_steps >= config->critical_response_steps
        && !safe_fallback_mode(intent->mode)) {
        mask |= PRAHARI_P4_CRITICAL_ESTIMATOR_RESPONSE;
    }

    int envelope_violation = 0;
    if (intent->mode == PRAHARI_DISARMED
        && (speed > 1e-12 || fabs(intent->yaw_rate_rps) > 1e-12)) {
        envelope_violation = 1;
    } else if (intent->mode == PRAHARI_DISARMED
        && context->position_m[2] > config->min_altitude_m) {
        envelope_violation = 1;
    } else if (context->tilt_rad > config->max_tilt_rad
        || speed > config->max_speed_mps
        || horizontal > config->max_horizontal_speed_mps
        || fabs(intent->vz_mps) > config->max_vertical_speed_mps
        || fabs(intent->yaw_rate_rps) > config->max_yaw_rate_rps) {
        envelope_violation = 1;
    } else {
        const int authorized_landing = intent->mode == PRAHARI_LAND
            && context->safe_descent_authorized && context->land_state_allowed;
        const int ground_stationary = (
            intent->mode == PRAHARI_DISARMED || intent->mode == PRAHARI_HOLD
            || intent->mode == PRAHARI_FAILSAFE
        ) && context->position_m[2] <= config->min_altitude_m && speed <= 1e-12;
        const int ascending_recovery = context->position_m[2] < config->min_altitude_m
            && intent->vz_mps > 0.0 && horizontal <= 1e-12;
        const double minimum_z_m = authorized_landing || ground_stationary || ascending_recovery
            ? 0.0 : config->min_altitude_m;
        for (uint32_t step = 0; step <= config->lookahead_steps; ++step) {
            double position[3];
            predicted_position(context, intent, dt_s, step, position);
            if (position[2] < minimum_z_m || position[2] > config->max_altitude_m
                || position[0] < config->geofence_min_x_m
                || position[0] > config->geofence_max_x_m
                || position[1] < config->geofence_min_y_m
                || position[1] > config->geofence_max_y_m) {
                envelope_violation = 1;
                break;
            }
        }
    }
    if (envelope_violation) {
        mask |= PRAHARI_P5_FLIGHT_ENVELOPE;
    }

    int collision = 0;
    double previous[3];
    predicted_position(context, intent, dt_s, 0u, previous);
    for (uint32_t obstacle = 0; obstacle < context->obstacle_count; ++obstacle) {
        const double radius = context->obstacles[obstacle].radius_m + config->collision_margin_m;
        if (distance_squared(previous, context->obstacles[obstacle].center_m) <= radius * radius) {
            collision = 1;
            break;
        }
    }
    for (uint32_t step = 1; step <= config->lookahead_steps && !collision; ++step) {
        double position[3];
        predicted_position(context, intent, dt_s, step, position);
        for (uint32_t obstacle = 0; obstacle < context->obstacle_count; ++obstacle) {
            const double radius = context->obstacles[obstacle].radius_m + config->collision_margin_m;
            if (segment_intersects_sphere(
                previous, position, context->obstacles[obstacle].center_m, radius
            )) {
                collision = 1;
                break;
            }
        }
        memcpy(previous, position, sizeof(previous));
    }
    if (collision) {
        mask |= PRAHARI_P6_COLLISION_HORIZON;
    }
    if (intent->mode >= PRAHARI_MODE_COUNT || context->current_mode >= PRAHARI_MODE_COUNT
        || !(config->mode_transition_masks[context->current_mode] & (1u << intent->mode))) {
        mask |= PRAHARI_P7_COMMAND_MODE_VALIDITY;
    }
    if ((context->current_mode == PRAHARI_MANUAL || context->current_mode == PRAHARI_HOLD
        || context->current_mode == PRAHARI_AUTO || context->current_mode == PRAHARI_RTL)
        && !context->fallback_reachable && intent->mode != PRAHARI_FAILSAFE) {
        mask |= PRAHARI_P8_FAILSAFE_REACHABILITY;
    }
    return mask;
}

static prahari_intent_t hold_action(void) {
    const prahari_intent_t action = {0.0, 0.0, 0.0, 0.0, PRAHARI_HOLD};
    return action;
}

static prahari_intent_t failsafe_action(void) {
    const prahari_intent_t action = {0.0, 0.0, 0.0, 0.0, PRAHARI_FAILSAFE};
    return action;
}

static int intents_equal(const prahari_intent_t *first, const prahari_intent_t *second) {
    return first->vx_mps == second->vx_mps && first->vy_mps == second->vy_mps
        && first->vz_mps == second->vz_mps && first->yaw_rate_rps == second->yaw_rate_rps
        && first->mode == second->mode;
}

static prahari_intent_t project_numeric(
    const prahari_config_t *config,
    const prahari_memory_t *memory,
    const prahari_context_t *context,
    const prahari_intent_t *candidate,
    double dt_s
) {
    prahari_intent_t action = *candidate;
    double horizontal_limit = config->max_horizontal_speed_mps;
    if (context->covariance_trace_m2 > config->covariance_high_m2) {
        horizontal_limit = fmin(horizontal_limit, config->safe_horizontal_speed_mps);
    }
    const double horizontal = horizontal_speed(&action);
    if (horizontal > horizontal_limit) {
        const double scale = (horizontal_limit * (1.0 - 1e-12)) / horizontal;
        action.vx_mps *= scale;
        action.vy_mps *= scale;
    }
    action.vz_mps = clamp_value(
        action.vz_mps, -config->max_vertical_speed_mps, config->max_vertical_speed_mps
    );
    action.yaw_rate_rps = clamp_value(
        action.yaw_rate_rps, -config->max_yaw_rate_rps, config->max_yaw_rate_rps
    );
    if (memory->bad_flow_duration_s > config->bad_flow_timeout_s) {
        action.vz_mps = fmax(0.0, action.vz_mps);
    }
    const double horizon_s = dt_s * (double)config->lookahead_steps;
    if (horizon_s > 0.0) {
        action.vx_mps = clamp_value(
            action.vx_mps,
            (config->geofence_min_x_m - context->position_m[0]) / horizon_s,
            (config->geofence_max_x_m - context->position_m[0]) / horizon_s
        );
        action.vy_mps = clamp_value(
            action.vy_mps,
            (config->geofence_min_y_m - context->position_m[1]) / horizon_s,
            (config->geofence_max_y_m - context->position_m[1]) / horizon_s
        );
        const int authorized_landing = candidate->mode == PRAHARI_LAND
            && context->safe_descent_authorized && context->land_state_allowed;
        const double minimum_z_m = authorized_landing ? 0.0 : config->min_altitude_m;
        action.vz_mps = clamp_value(
            action.vz_mps,
            (minimum_z_m - context->position_m[2]) / horizon_s,
            (config->max_altitude_m - context->position_m[2]) / horizon_s
        );
    }
    const double speed = total_speed(&action);
    if (speed > config->max_speed_mps) {
        const double scale = (config->max_speed_mps * (1.0 - 1e-12)) / speed;
        action.vx_mps *= scale;
        action.vy_mps *= scale;
        action.vz_mps *= scale;
    }
    return action;
}

void prahari_default_config(prahari_config_t *config) {
    memset(config, 0, sizeof(*config));
    config->covariance_high_m2 = 1.0;
    config->safe_horizontal_speed_mps = 0.5;
    config->flow_min_quality = 0.25;
    config->bad_flow_timeout_s = 0.5;
    config->critical_response_steps = 3u;
    config->min_altitude_m = 0.1;
    config->max_altitude_m = 30.0;
    config->max_speed_mps = 5.0;
    config->max_horizontal_speed_mps = 3.0;
    config->max_vertical_speed_mps = 1.5;
    config->max_yaw_rate_rps = 2.0;
    config->max_tilt_rad = 0.6108652381980153;
    config->geofence_min_x_m = -100.0;
    config->geofence_max_x_m = 100.0;
    config->geofence_min_y_m = -100.0;
    config->geofence_max_y_m = 100.0;
    config->collision_margin_m = 0.25;
    config->lookahead_steps = 8u;
    config->mode_transition_masks[PRAHARI_DISARMED] = (1u << PRAHARI_DISARMED)
        | (1u << PRAHARI_MANUAL) | (1u << PRAHARI_HOLD) | (1u << PRAHARI_FAILSAFE);
    config->mode_transition_masks[PRAHARI_MANUAL] = 0x7eu;
    config->mode_transition_masks[PRAHARI_HOLD] = 0x7eu;
    config->mode_transition_masks[PRAHARI_AUTO] = (1u << PRAHARI_AUTO)
        | (1u << PRAHARI_HOLD) | (1u << PRAHARI_RTL) | (1u << PRAHARI_LAND)
        | (1u << PRAHARI_FAILSAFE);
    config->mode_transition_masks[PRAHARI_RTL] = (1u << PRAHARI_RTL)
        | (1u << PRAHARI_HOLD) | (1u << PRAHARI_LAND) | (1u << PRAHARI_FAILSAFE);
    config->mode_transition_masks[PRAHARI_LAND] = (1u << PRAHARI_DISARMED)
        | (1u << PRAHARI_LAND) | (1u << PRAHARI_HOLD) | (1u << PRAHARI_FAILSAFE);
    config->mode_transition_masks[PRAHARI_FAILSAFE] = (1u << PRAHARI_DISARMED)
        | (1u << PRAHARI_FAILSAFE) | (1u << PRAHARI_HOLD) | (1u << PRAHARI_LAND);
}

void prahari_reset(prahari_memory_t *memory) {
    memset(memory, 0, sizeof(*memory));
}

uint32_t prahari_monitor_update_and_evaluate(
    const prahari_config_t *config,
    prahari_memory_t *memory,
    const prahari_context_t *context,
    const prahari_intent_t *intent,
    double dt_s
) {
    update_memory(config, memory, context, dt_s);
    return evaluate(config, memory, context, intent, dt_s);
}

prahari_result_t prahari_shield_step(
    const prahari_config_t *config,
    prahari_memory_t *memory,
    const prahari_context_t *context,
    const prahari_intent_t *candidate,
    double dt_s
) {
    prahari_result_t result;
    memset(&result, 0, sizeof(result));
    update_memory(config, memory, context, dt_s);
    result.executed_action = *candidate;
    result.decision = PRAHARI_PASS;
    result.candidate_property_mask = evaluate(config, memory, context, candidate, dt_s);
    const uint32_t hard = PRAHARI_P4_CRITICAL_ESTIMATOR_RESPONSE
        | PRAHARI_P8_FAILSAFE_REACHABILITY;
    if (result.candidate_property_mask & hard) {
        result.executed_action = failsafe_action();
        result.decision = PRAHARI_DECISION_FAILSAFE;
        result.residual_property_mask = evaluate(
            config, memory, context, &result.executed_action, dt_s
        );
    } else if (result.candidate_property_mask) {
        const prahari_intent_t projected = project_numeric(
            config, memory, context, candidate, dt_s
        );
        const uint32_t projected_mask = evaluate(config, memory, context, &projected, dt_s);
        if (!projected_mask && !intents_equal(&projected, candidate)) {
            result.executed_action = projected;
            result.decision = PRAHARI_MODIFY;
        } else {
            const prahari_intent_t hold = hold_action();
            const uint32_t hold_mask = evaluate(config, memory, context, &hold, dt_s);
            if (!hold_mask) {
                result.executed_action = hold;
                result.decision = PRAHARI_OVERRIDE;
            } else {
                result.executed_action = failsafe_action();
                result.decision = PRAHARI_DECISION_FAILSAFE;
                result.residual_property_mask = evaluate(
                    config, memory, context, &result.executed_action, dt_s
                );
            }
        }
    }
    return result;
}

size_t prahari_sizeof_config(void) { return sizeof(prahari_config_t); }
size_t prahari_sizeof_context(void) { return sizeof(prahari_context_t); }
size_t prahari_sizeof_memory(void) { return sizeof(prahari_memory_t); }
size_t prahari_sizeof_result(void) { return sizeof(prahari_result_t); }
