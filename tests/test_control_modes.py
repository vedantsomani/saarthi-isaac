import math

import pytest

from saarthi.control import (
    BUTTON_COMMANDS, KEY_COMMANDS, CommandKind, ControlMode, FlightCommand,
    FlightCommandAPI,
    GeometricPositionController, button_command, intent_to_physical_setpoint,
    keyboard_command, validate_mode_transition,
)
from saarthi.shield import EstimatorHealth, RuntimeShield, ShieldConfig, ShieldContext, ShieldDecision


def test_preserved_mode_names_and_transition_safety():
    assert tuple(mode.value for mode in ControlMode) == ("DISARMED", "MANUAL", "HOLD", "AUTO", "RTL", "LAND", "FAILSAFE")
    assert not validate_mode_transition(ControlMode.DISARMED, ControlMode.AUTO)
    assert validate_mode_transition(ControlMode.AUTO, ControlMode.HOLD)
    assert not validate_mode_transition(ControlMode.RTL, ControlMode.MANUAL)


def test_keyboard_and_buttons_cover_declared_contract():
    assert set(KEY_COMMANDS) == {"1", "2", "3", "T", "H", "R", "L", "W", "S", "A", "D", "Q", "E", "Z", "X", "SPACE"}
    assert set(BUTTON_COMMANDS) == {"ARM", "TAKEOFF", "MANUAL", "HOLD", "AUTO", "TRIGGER GNSS DENIAL", "RESTORE GNSS", "INJECT GUST", "RETURN HOME", "LAND", "RESET"}
    assert keyboard_command(" ").kind is CommandKind.EMERGENCY_HOLD
    assert button_command("return home").requested_mode is ControlMode.RTL


def test_manual_setpoints_require_arm_and_manual_mode():
    api = FlightCommandAPI()
    rejected = api.dispatch(keyboard_command("W"))
    assert not rejected.accepted and rejected.intent is None
    arm = api.dispatch(button_command("ARM"))
    assert arm.accepted and arm.armed and arm.mode is ControlMode.MANUAL
    motion = api.dispatch(keyboard_command("W"))
    assert motion.accepted and motion.intent is not None
    assert motion.intent.vx_mps == 0.6 and motion.intent.mode_intent is ControlMode.MANUAL
    hold = api.dispatch(keyboard_command(" "))
    assert hold.mode is ControlMode.HOLD and hold.intent is not None and hold.intent.speed_mps == 0.0


def test_emergency_hold_is_rejected_while_disarmed():
    api = FlightCommandAPI()
    result = api.dispatch(keyboard_command(" "))
    assert not result.accepted
    assert result.mode is ControlMode.DISARMED and not result.armed


def test_takeoff_rejects_incompatible_airborne_mode():
    api = FlightCommandAPI(); api.dispatch(button_command("ARM"))
    api.dispatch(button_command("AUTO"))
    result = api.dispatch(button_command("TAKEOFF"))
    assert not result.accepted and result.intent is None
    assert result.mode is ControlMode.AUTO and result.armed


def test_ui_and_keyboard_share_dispatch_authority():
    ui, keyboard = FlightCommandAPI(), FlightCommandAPI()
    ui.dispatch(button_command("ARM")); keyboard.dispatch(button_command("ARM"))
    ui_result = ui.dispatch(button_command("HOLD"))
    key_result = keyboard.dispatch(keyboard_command("H"))
    assert (ui_result.mode, ui_result.intent) == (key_result.mode, key_result.intent)


def test_takeoff_and_manual_commands_never_contain_pose_writes():
    api = FlightCommandAPI()
    result = api.dispatch(keyboard_command("T"))
    assert result.accepted and result.intent is not None and result.intent.vz_mps > 0.0
    assert not any("position" in field or "pose" in field for field in result.intent.__dataclass_fields__)


def test_manual_command_projects_to_controller_wrench_without_teleportation():
    api = FlightCommandAPI()
    api.dispatch(button_command("ARM"))
    result = api.dispatch(keyboard_command("W"))
    assert result.intent is not None
    current_position = (1.0, 2.0, 1.2)
    shield = RuntimeShield(ShieldConfig())
    shield_result = shield.evaluate(
        result.intent,
        ShieldContext(
            position_m=current_position,
            velocity_mps=(0.0, 0.0, 0.0),
            position_covariance_diag_m2=(0.01, 0.01, 0.01),
            flow_quality=1.0,
            estimator_health=EstimatorHealth.GOOD,
            tilt_rad=0.0,
            current_mode=ControlMode.MANUAL,
            automaton_state="READY",
            safe_descent_authorized=False,
            fallback_reachable=True,
        ),
        dt_s=0.05,
        timestamp_s=0.0,
        policy_source="keyboard",
    )
    assert shield_result.decision is ShieldDecision.PASS
    setpoint = intent_to_physical_setpoint(
        shield_result.executed_action, current_position, 0.0, 0.25
    )
    assert current_position == (1.0, 2.0, 1.2)
    assert setpoint.position_enu_m == pytest.approx((1.15, 2.0, 1.2))
    controller = GeometricPositionController(
        position_kp=(1.5, 1.5, 2.0), velocity_kd=(1.5, 1.5, 1.5),
        attitude_kp=(0.007, 0.007, 0.003), angular_kd=(0.001, 0.001, 0.001),
        max_horizontal_accel=2.0, max_thrust_ratio=1.9,
        max_moment=(0.01, 0.01, 0.006),
    )
    wrench = controller.compute(
        current_position, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0), setpoint.position_enu_m, 0.03, setpoint.yaw_rad,
    )
    assert wrench.position_error == pytest.approx(0.15)
    assert all(math.isfinite(value) for value in (wrench.thrust, *wrench.moment, *wrench.motors))


def test_yaw_and_hold_setpoints_are_physical_targets():
    api = FlightCommandAPI(); api.dispatch(button_command("ARM"))
    yaw = api.dispatch(keyboard_command("Q"))
    assert yaw.intent is not None
    yaw_target = intent_to_physical_setpoint(yaw.intent, (0.0, 0.0, 1.0), 0.2, 0.4)
    assert yaw_target.position_enu_m == (0.0, 0.0, 1.0)
    assert yaw_target.yaw_rad == pytest.approx(0.4)
    hold = api.dispatch(button_command("HOLD"))
    assert hold.intent is not None
    held = intent_to_physical_setpoint(hold.intent, (0.4, -0.2, 1.1), -0.3, 0.4)
    assert held.position_enu_m == (0.4, -0.2, 1.1)
    assert held.yaw_rad == pytest.approx(-0.3)


def test_auto_rtl_land_sequence_and_invalid_return_to_manual():
    api = FlightCommandAPI(); api.dispatch(button_command("ARM"))
    assert api.dispatch(button_command("AUTO")).mode is ControlMode.AUTO
    assert api.dispatch(button_command("RETURN HOME")).mode is ControlMode.RTL
    rejected = api.dispatch(button_command("MANUAL"))
    assert not rejected.accepted and rejected.mode is ControlMode.RTL
    assert api.dispatch(button_command("LAND")).mode is ControlMode.LAND
    disarmed = api.dispatch(FlightCommand(CommandKind.SET_MODE, "test", requested_mode=ControlMode.DISARMED))
    assert disarmed.accepted and disarmed.mode is ControlMode.DISARMED and not disarmed.armed


def test_unknown_key_or_button_is_rejected():
    with pytest.raises(ValueError): keyboard_command("F")
    with pytest.raises(ValueError): button_command("MAGIC")
