import math

from saarthi.metrics.mission_metrics import MissionMetrics


def test_error_statistics() -> None:
    metrics = MissionMetrics(total_waypoints=4)
    for error in (1.0, 2.0, 2.0):
        metrics.record_error(error)
    assert metrics.average_error == 5.0 / 3.0
    assert metrics.maximum_error == 2.0
    assert math.isclose(metrics.rmse, math.sqrt(3.0))


def test_summary_and_success_rate() -> None:
    metrics = MissionMetrics(total_waypoints=4)
    metrics.reached_waypoints = 3
    metrics.transition_count = 7
    metrics.collision_count = 1
    metrics.record_error(0.5)
    summary = metrics.summary(True, mission_time=10.0, wall_time=5.0)
    assert summary["mission_success"] is True
    assert summary["waypoint_success_rate"] == 0.75
    assert summary["real_time_factor"] == 2.0
    assert summary["fsm_transitions"] == 7

