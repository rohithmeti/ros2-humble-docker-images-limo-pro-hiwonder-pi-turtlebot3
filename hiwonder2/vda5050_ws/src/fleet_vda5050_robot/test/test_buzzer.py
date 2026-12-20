import math

import pytest

pytest.importorskip('rclpy')
from fleet_vda5050_robot.obstacle_buzzer import nearest_in_cone  # noqa: E402

INC = math.radians(1.0)
AMIN = -math.pi


def scan_with(points):
    """360-beam scan (1 deg, starting at -180 deg) with an obstacle at {bearing_deg: range}."""
    r = [float('inf')] * 360
    for deg, dist in points.items():
        r[int(round(deg)) + 180] = dist
    return r


def test_obstacle_ahead_while_driving_forward():
    hit = nearest_in_cone(scan_with({0: 0.30}), AMIN, INC, (0, 0, 0), 0.0, math.radians(30), 0.12, 0.45)
    assert hit is not None and hit[0] == pytest.approx(0.30, abs=1e-6)


def test_wall_beside_the_lane_is_ignored():
    assert nearest_in_cone(scan_with({90: 0.25, -90: 0.25}), AMIN, INC, (0, 0, 0), 0.0, math.radians(30), 0.12, 0.45) is None


def test_behind_is_ignored_and_far_is_ignored():
    assert nearest_in_cone(scan_with({180 - 1: 0.2, 0: 0.80}), AMIN, INC, (0, 0, 0), 0.0, math.radians(30), 0.12, 0.45) is None


def test_mecanum_strafing_left_sees_obstacle_on_the_left():
    hit = nearest_in_cone(scan_with({90: 0.30}), AMIN, INC, (0, 0, 0), math.pi / 2, math.radians(30), 0.12, 0.45)
    assert hit is not None and math.degrees(hit[1]) == pytest.approx(90, abs=1.5)


def test_lidar_mount_offset_is_applied():
    # limo2: lidar 0.10 m forward and turned -10 deg; an obstacle the lidar sees at +10 deg is straight ahead
    hit = nearest_in_cone(scan_with({10: 0.25}), AMIN, INC, (0.10, 0.0, math.radians(-10)), 0.0, math.radians(5), 0.12, 0.45)
    assert hit is not None and hit[0] == pytest.approx(0.35, abs=0.01)


def test_self_hits_and_nan_are_ignored():
    r = scan_with({0: 0.05})
    r[181] = float('nan')
    assert nearest_in_cone(r, AMIN, INC, (0, 0, 0), 0.0, math.radians(30), 0.12, 0.45) is None
