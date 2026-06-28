"""Tests for waypoint forward/reverse drive direction."""

from tow_tracker.models.maneuver import DriveDirection, Pose
from tow_tracker.models.scene import SiteState, WaypointMarker


def test_waypoint_drive_serialization():
    wp = WaypointMarker(
        pose=Pose(1, 2, 0),
        label="W1",
        drive=DriveDirection.REVERSE,
    )
    restored = WaypointMarker.from_dict(wp.to_dict())
    assert restored.drive == DriveDirection.REVERSE


def test_show_waypoint_rigs_serialization():
    state = SiteState(show_waypoint_rigs=True)
    restored = SiteState.from_dict(state.to_dict())
    assert restored.show_waypoint_rigs is True
