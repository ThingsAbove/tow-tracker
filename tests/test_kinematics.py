"""Tests for truck and fifth-wheel kinematics."""

import math

from tow_tracker.kinematics.simulator import simulate
from tow_tracker.kinematics.truck import advance_truck, steer_to_angle
from tow_tracker.models.maneuver import DriveDirection, ManeuverSegment, Pose, SteerDirection
from tow_tracker.models.vehicle import VehicleParams, format_feet_inches


def test_max_steer_from_turning_radius():
    params = VehicleParams(wheelbase=12.0, min_turning_radius=24.0)
    assert abs(params.max_steer_angle - math.atan(0.5)) < 1e-6


def test_straight_forward_motion():
    params = VehicleParams()
    pose = Pose(0, 0, 0)
    seg = ManeuverSegment(
        direction=DriveDirection.FORWARD,
        steer=SteerDirection.STRAIGHT,
        distance_ft=10.0,
        stop_at_end=False,
    )
    result = simulate(params, [seg], pose, 0.0)
    last = result.truck_path[-1]
    assert abs(last[0] - 10.0) < 0.5
    assert abs(last[1]) < 0.5


def test_left_turn_changes_heading():
    params = VehicleParams(wheelbase=12.0, min_turning_radius=25.0)
    pose = Pose(0, 0, 0)
    seg = ManeuverSegment(
        direction=DriveDirection.FORWARD,
        steer=SteerDirection.LEFT,
        distance_ft=20.0,
        stop_at_end=False,
    )
    result = simulate(params, [seg], pose, 0.0)
    final_heading = result.keyframes[-1].truck.heading
    assert final_heading > 0.1


def test_format_feet_inches():
    assert format_feet_inches(8.5) == "8' 6\""


def test_reverse_segment():
    params = VehicleParams()
    pose = Pose(10, 0, 0)
    seg = ManeuverSegment(
        direction=DriveDirection.REVERSE,
        steer=SteerDirection.STRAIGHT,
        distance_ft=5.0,
        stop_at_end=False,
    )
    result = simulate(params, [seg], pose, 0.0)
    last = result.truck_path[-1]
    assert last[0] < 10.0
