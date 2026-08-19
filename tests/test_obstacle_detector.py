import math

from saarthi.sensors.obstacle_detector import Obstacle, ObstacleDetector


def test_forward_obstacle_detection_and_detour() -> None:
    obstacle = Obstacle("blocker", (1.5, 0.0, 1.5), 0.4, 3.0)
    detector = ObstacleDetector([obstacle], safety_distance=0.8, corridor_radius=0.2)
    detected, distance, match = detector.should_avoid((0.4, 0.0, 2.0), (3.0, 0.0, 2.0))
    assert detected
    assert match == obstacle
    assert math.isclose(distance, 0.7)
    detour = detector.avoidance_waypoint((0.4, 0.0, 2.0), (3.0, 0.0, 2.0), obstacle)
    assert detour[1] > obstacle.center[1] + obstacle.radius


def test_off_corridor_obstacle_is_ignored() -> None:
    obstacle = Obstacle("side", (1.0, 2.0, 1.0), 0.3, 3.0)
    detector = ObstacleDetector([obstacle], safety_distance=1.0)
    detected, distance, match = detector.should_avoid((0.0, 0.0, 2.0), (3.0, 0.0, 2.0))
    assert not detected
    assert math.isinf(distance)
    assert match is None

