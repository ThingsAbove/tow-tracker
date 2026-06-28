"""Tests for corrected 5th-wheel kinematics."""

import math

from tow_tracker.kinematics.fifth_wheel import hitch_position
from tow_tracker.kinematics.simulator import simulate
from tow_tracker.kinematics.truck import segment_steer_angle
from tow_tracker.models.maneuver import DriveDirection, ManeuverSegment, Pose, SteerDirection
from tow_tracker.models.vehicle import VehicleParams


def test_hitch_at_truck_rear_axle_for_fifth_wheel():
    params = VehicleParams(hitch_offset=0.0)
    truck = Pose(10.0, 20.0, math.radians(30))
    assert hitch_position(truck, params) == (10.0, 20.0)


def test_trailer_rotation_uses_trailer_wheelbase():
    params = VehicleParams(pin_to_rear_axle=20.0, rv_length=36.0, wheelbase=12.0)
    truck = Pose(0, 0, 0)
    seg = ManeuverSegment(
        direction=DriveDirection.FORWARD,
        steer=SteerDirection.LEFT,
        distance_ft=30.0,
        stop_at_end=False,
        steer_angle=math.radians(10),
    )
    result = simulate(params, [seg], truck, 0.0)
    final = result.keyframes[-1]
    assert abs(final.trailer_heading) > 0.05


def test_partial_steer_not_full_lock():
    params = VehicleParams()
    seg = ManeuverSegment(
        direction=DriveDirection.FORWARD,
        steer=SteerDirection.LEFT,
        distance_ft=10.0,
        steer_angle=math.radians(8),
    )
    angle = segment_steer_angle(seg, params)
    assert abs(angle) < params.max_steer_angle - 0.01
