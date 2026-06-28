"""Tests for waypoint rig preview tracking."""

import math

from tow_tracker.kinematics.waypoint_track import preview_waypoints, track_to_waypoint
from tow_tracker.kinematics.waypoint_track import RigState
from tow_tracker.models.maneuver import DriveDirection, Pose
from tow_tracker.models.scene import GateMarker, SiteState, WaypointMarker
from tow_tracker.models.vehicle import VehicleParams


def test_preview_empty_without_entry():
    state = SiteState()
    state.waypoints = [WaypointMarker(pose=Pose(10, 0, 0), label="W1")]
    assert preview_waypoints(state) == []


def test_straight_forward_keeps_trailer_aligned():
    state = SiteState()
    h = math.radians(36)
    state.entry = GateMarker(pose=Pose(0, 0, h), label="Entry")
    state.initial_truck = state.entry.pose
    state.initial_trailer_heading = h
    dist = 60
    state.waypoints = [
        WaypointMarker(
            pose=Pose(dist * math.cos(h), dist * math.sin(h), h),
            label="W1",
            drive=DriveDirection.FORWARD,
        ),
    ]
    preview = preview_waypoints(state)[0]
    assert abs(preview.trailer_heading - preview.truck.heading) < 1e-6


def test_straight_entry_to_waypoint_trailer_parallel():
    """Entry and waypoint on a straight chord — trailer matches truck at stop."""
    state = SiteState()
    h_entry = math.radians(36)
    h_wp = math.radians(27)
    state.entry = GateMarker(pose=Pose(0, 0, h_entry), label="Entry")
    state.initial_truck = state.entry.pose
    state.initial_trailer_heading = h_entry
    state.vehicle = VehicleParams(pin_to_rear_axle=23.0)
    bearing = math.radians(33)
    dist = 55
    state.waypoints = [
        WaypointMarker(
            pose=Pose(dist * math.cos(bearing), dist * math.sin(bearing), h_wp),
            label="W1",
            drive=DriveDirection.FORWARD,
        ),
    ]
    preview = preview_waypoints(state)[0]
    assert abs(preview.trailer_heading - preview.truck.heading) < 1e-6


def test_reverse_straight_leg_aligned():
    params = VehicleParams()
    h = math.radians(10)
    start = RigState(Pose(30.0, 5.0, h), h)
    wp = WaypointMarker(
        pose=Pose(0, 0, h),
        label="W1",
        drive=DriveDirection.REVERSE,
    )
    preview = track_to_waypoint(start, wp, params)
    assert preview.drive == DriveDirection.REVERSE
    assert abs(preview.trailer_heading - preview.truck.heading) < 1e-6
