from __future__ import annotations

from dataclasses import replace

import pytest

from saarthi.shield import (
    EstimatorHealth,
    FlightMode,
    Geofence,
    ShieldConfig,
    ShieldContext,
)


@pytest.fixture
def shield_config() -> ShieldConfig:
    return ShieldConfig(
        covariance_high_m2=1.0,
        safe_horizontal_speed_mps=0.5,
        flow_min_quality=0.25,
        bad_flow_timeout_s=0.5,
        critical_response_steps=3,
        min_altitude_m=0.1,
        max_altitude_m=10.0,
        max_speed_mps=5.0,
        max_horizontal_speed_mps=3.0,
        max_vertical_speed_mps=1.5,
        max_yaw_rate_rps=2.0,
        max_tilt_rad=0.6,
        geofence=Geofence(-5.0, 5.0, -5.0, 5.0),
        collision_margin_m=0.2,
        lookahead_steps=5,
    )


@pytest.fixture
def nominal_context() -> ShieldContext:
    return ShieldContext(
        position_m=(0.0, 0.0, 2.0),
        velocity_mps=(0.0, 0.0, 0.0),
        position_covariance_diag_m2=(0.1, 0.1, 0.1),
        flow_quality=0.9,
        estimator_health=EstimatorHealth.GOOD,
        tilt_rad=0.1,
        current_mode=FlightMode.AUTO,
        automaton_state="NAVIGATE",
        safe_descent_authorized=False,
        fallback_reachable=True,
        obstacles=(),
    )


@pytest.fixture
def context_with(nominal_context):
    def factory(**changes):
        return replace(nominal_context, **changes)

    return factory

