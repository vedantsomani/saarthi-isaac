from saarthi.autonomy.fsm import FlightState
from saarthi.control import button_command
from saarthi.demo import (
    DashboardSnapshot,
    DemoAudit,
    command_supervisor_rejection,
)
from saarthi.shield import EstimatorHealth, FlightMode, ShieldDecision
from saarthi.sensors import GnssState


def test_snapshot_requires_typed_finite_runtime_values() -> None:
    snapshot = DashboardSnapshot(
        1.0, FlightState.HOVER, FlightMode.HOLD, True,
        (0.0, 0.0, 2.0), (0.0, 0.0, 2.0), GnssState.AVAILABLE,
        0.2, EstimatorHealth.GOOD, 0.8, "REPLAY", 3.0, 5.0,
        ShieldDecision.PASS, 0, 1, 5, 0, "Holding",
    )
    assert snapshot.position_enu_m[2] == 2.0


def test_audit_rejects_success_without_measured_story_evidence() -> None:
    audit = DemoAudit()
    result = audit.acceptance(route_complete=False, collisions=0, safety_violations=0)
    assert not result["fsm_complete"]
    assert not result["shield_intervened"]
    assert not result["inspection_route_complete"]


def test_audit_accepts_complete_ordered_measured_story() -> None:
    audit = DemoAudit()
    for mode in (FlightMode.MANUAL, FlightMode.HOLD, FlightMode.AUTO, FlightMode.RTL, FlightMode.LAND):
        audit.record_mode(mode)
    for state in (
        FlightState.ARM, FlightState.TAKEOFF, FlightState.HOVER,
        FlightState.NAVIGATE, FlightState.RETURN_HOME, FlightState.LAND,
        FlightState.COMPLETE,
    ):
        audit.record_fsm(state)
    audit.record_localization(2.0, GnssState.AVAILABLE, 0.1, 0.9)
    audit.record_localization(3.0, GnssState.DENIED, 0.2, 0.7)
    audit.record_localization(4.0, GnssState.DENIED, 0.4, 0.5)
    audit.record_localization(5.0, GnssState.AVAILABLE, 0.3, 0.9)
    audit.record_shield(ShieldDecision.MODIFY)
    audit.maximum_wind_force_n = 0.02
    audit.findings = 1
    result = audit.acceptance(route_complete=True, collisions=0, safety_violations=0)
    assert all(result.values())


def test_command_supervisor_preserves_safe_land_sequence() -> None:
    land = button_command("LAND")
    assert command_supervisor_rejection(
        land,
        FlightState.NAVIGATE,
    ) == "LAND_REQUIRES_SAFE_DESCENT_SEQUENCE"
    assert command_supervisor_rejection(land, FlightState.RETURN_HOME) is None


def test_command_supervisor_allows_hold_and_bounds_rtl() -> None:
    assert command_supervisor_rejection(button_command("HOLD"), FlightState.NAVIGATE) is None
    assert command_supervisor_rejection(
        button_command("RETURN HOME"),
        FlightState.HOVER,
    ) == "RTL_REQUIRES_ACTIVE_MISSION"
    assert command_supervisor_rejection(
        button_command("RETURN HOME"),
        FlightState.NAVIGATE,
    ) is None
