"""Tests for swept envelope and gate width."""

from shapely.geometry import Polygon

from tow_tracker.kinematics.envelope import build_envelope, gate_clearance_width
from tow_tracker.kinematics.simulator import simulate
from tow_tracker.models.maneuver import DriveDirection, ManeuverSegment, Pose, SteerDirection
from tow_tracker.models.vehicle import VehicleParams


def test_envelope_builds():
    params = VehicleParams()
    pose = Pose(0, 0, 0)
    seg = ManeuverSegment(
        direction=DriveDirection.FORWARD,
        steer=SteerDirection.STRAIGHT,
        distance_ft=20.0,
    )
    result = simulate(params, [seg], pose, 0.0)
    env = build_envelope(result, params)
    assert env is not None
    assert env.area > 0


def test_gate_width_on_envelope():
    env = Polygon([(-10, -5), (10, -5), (10, 5), (-10, 5)])
    width = gate_clearance_width(env, 0, 0, 0.0)
    assert width is not None
    assert abs(width - 10.0) < 0.1


def test_envelope_turning():
    """Turning maneuvers produce separate truck/RV bodies — must not crash union."""
    params = VehicleParams()
    pose = Pose(0, 0, 0)
    seg = ManeuverSegment(
        direction=DriveDirection.FORWARD,
        steer=SteerDirection.LEFT,
        distance_ft=30.0,
    )
    result = simulate(params, [seg], pose, 0.0)
    env = build_envelope(result, params)
    assert env is not None
    assert env.is_valid
    assert env.area > 0
