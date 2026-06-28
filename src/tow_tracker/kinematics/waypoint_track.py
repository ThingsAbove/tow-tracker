"""Kinematic tracking between waypoints for rig preview at each stop."""

from __future__ import annotations

import math
from dataclasses import dataclass

from tow_tracker.kinematics.fifth_wheel import (
    advance_trailer_heading_from_hitch_motion,
    hitch_position,
)
from tow_tracker.models.maneuver import DriveDirection, Pose
from tow_tracker.models.scene import SiteState, WaypointMarker
from tow_tracker.models.vehicle import VehicleParams

STEP_FT = 0.5
STRAIGHT_HEADING_TOL = math.radians(20)


@dataclass
class RigState:
    truck: Pose
    trailer_heading: float


@dataclass
class WaypointPreview:
    """Rig pose at a waypoint after tracking from the previous stop."""

    label: str
    truck: Pose
    trailer_heading: float
    drive: DriveDirection


def _normalize(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def _dist(x1: float, y1: float, x2: float, y2: float) -> float:
    return math.hypot(x2 - x1, y2 - y1)


def _bearing(x1: float, y1: float, x2: float, y2: float) -> float:
    return math.atan2(y2 - y1, x2 - x1)


def _travel_bearing(start: Pose, goal: Pose, drive: DriveDirection) -> float:
    bearing = _bearing(start.x, start.y, goal.x, goal.y)
    if drive == DriveDirection.REVERSE:
        bearing = _normalize(bearing + math.pi)
    return bearing


def _is_straight_leg(
    start: RigState,
    goal: Pose,
    drive: DriveDirection,
) -> bool:
    """True when the leg is effectively a straight pull along the chord."""
    travel = _travel_bearing(start.truck, goal, drive)
    start_err = abs(_normalize(start.truck.heading - travel))
    goal_err = abs(_normalize(goal.heading - travel))
    return start_err <= STRAIGHT_HEADING_TOL and goal_err <= STRAIGHT_HEADING_TOL


def track_to_waypoint(
    start: RigState,
    waypoint: WaypointMarker,
    params: VehicleParams,
) -> WaypointPreview:
    """
    Compute rig pose at `waypoint` after traveling from `start`.

    Straight pulls keep the trailer aligned with the truck heading at the stop.
    Turning legs interpolate truck pose along the chord and update trailer
    heading from hitch motion (no path-following steer controller).
    """
    goal = waypoint.pose
    drive = waypoint.drive

    dist = _dist(start.truck.x, start.truck.y, goal.x, goal.y)
    if dist < 1e-6:
        return WaypointPreview(
            label=waypoint.label,
            truck=goal,
            trailer_heading=start.trailer_heading,
            drive=drive,
        )

    if _is_straight_leg(start, goal, drive):
        return WaypointPreview(
            label=waypoint.label,
            truck=goal,
            trailer_heading=goal.heading,
            drive=drive,
        )

    th = start.trailer_heading
    prev_hitch = hitch_position(start.truck, params)
    steps = max(2, int(dist / STEP_FT))
    dh = _normalize(goal.heading - start.truck.heading)

    for i in range(1, steps + 1):
        t = i / steps
        truck = Pose(
            start.truck.x + t * (goal.x - start.truck.x),
            start.truck.y + t * (goal.y - start.truck.y),
            start.truck.heading + t * dh,
        )
        new_hitch = hitch_position(truck, params)
        th = advance_trailer_heading_from_hitch_motion(
            prev_hitch, new_hitch, th, params.pin_to_rear_axle
        )
        prev_hitch = new_hitch

    return WaypointPreview(
        label=waypoint.label,
        truck=goal,
        trailer_heading=th,
        drive=drive,
    )


def preview_waypoints(state: SiteState) -> list[WaypointPreview]:
    """Preview rig at each waypoint tracking from entry / prior waypoint."""
    if not state.waypoints:
        return []

    if state.initial_truck is not None:
        truck = state.initial_truck
    elif state.entry is not None:
        truck = state.entry.pose
    else:
        return []

    trailer_h = (
        state.initial_trailer_heading
        if state.initial_trailer_heading is not None
        else truck.heading
    )

    params = state.vehicle
    rig = RigState(truck, trailer_h)
    previews: list[WaypointPreview] = []

    for wp in state.waypoints:
        preview = track_to_waypoint(rig, wp, params)
        previews.append(preview)
        rig = RigState(preview.truck, preview.trailer_heading)

    return previews
