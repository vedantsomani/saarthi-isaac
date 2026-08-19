from saarthi.autonomy.mission import MissionManager, Waypoint


def make_mission() -> MissionManager:
    return MissionManager(
        [Waypoint("A", (1.0, 0.0, 2.0), 0.2), Waypoint("B", (1.0, 1.0, 2.0), 0.2)],
        home_hover=(0.0, 0.0, 2.0),
        land=(0.0, 0.0, 0.1),
    )


def test_waypoint_progression() -> None:
    mission = make_mission()
    assert mission.current.name == "A"
    assert mission.update((0.5, 0.0, 2.0)) is None
    assert mission.update((0.9, 0.0, 2.0)) == "A"
    assert mission.current.name == "B"


def test_completion_and_return_home_target() -> None:
    mission = make_mission()
    mission.update((1.0, 0.0, 2.0))
    mission.update((1.0, 1.0, 2.0))
    assert mission.complete
    assert mission.current is None
    assert mission.current_target == (0.0, 0.0, 2.0)
    assert mission.success_rate == 1.0


def test_reset() -> None:
    mission = make_mission()
    mission.update((1.0, 0.0, 2.0))
    mission.reset()
    assert mission.index == 0
    assert mission.reached == []

