"""Ackermann bicycle model for truck rear axle."""

from __future__ import annotations

import math

from tow_tracker.models.maneuver import Pose, SteerDirection, ManeuverSegment
from tow_tracker.models.vehicle import VehicleParams


def steer_to_angle(steer: SteerDirection, params: VehicleParams) -> float:
    """Return signed steer angle in radians (+ = left) at full lock."""
    if steer == SteerDirection.STRAIGHT:
        return 0.0
    sign = 1.0 if steer == SteerDirection.LEFT else -1.0
    return sign * params.max_steer_angle


def segment_steer_angle(segment: ManeuverSegment, params: VehicleParams) -> float:
    """Steer angle for a segment; partial when steer_angle is set."""
    if segment.steer_angle is not None:
        limit = params.max_steer_angle
        return max(-limit, min(limit, segment.steer_angle))
    return steer_to_angle(segment.steer, params)


def is_full_lock(steer_angle: float, params: VehicleParams, tol: float = 0.01) -> bool:
    if abs(steer_angle) < 1e-6:
        return False
    return abs(abs(steer_angle) - params.max_steer_angle) < tol


def arc_radius(wheelbase: float, steer_angle: float) -> float:
    """Instantaneous turn radius of rear axle path."""
    if abs(steer_angle) < 1e-9:
        return float("inf")
    return wheelbase / math.tan(steer_angle)


def advance_truck(
    pose: Pose,
    steer_angle: float,
    distance: float,
    wheelbase: float,
) -> Pose:
    """Move truck rear axle along an arc. distance > 0 forward, < 0 reverse."""
    if abs(steer_angle) < 1e-9:
        return Pose(
            x=pose.x + distance * math.cos(pose.heading),
            y=pose.y + distance * math.sin(pose.heading),
            heading=pose.heading,
        )

    r = wheelbase / math.tan(steer_angle)
    d_theta = distance / r
    cx = pose.x - r * math.sin(pose.heading)
    cy = pose.y + r * math.cos(pose.heading)
    new_heading = pose.heading + d_theta
    new_x = cx + r * math.sin(new_heading)
    new_y = cy - r * math.cos(new_heading)
    return Pose(x=new_x, y=new_y, heading=new_heading)


def forward_axle_position(pose: Pose, wheelbase: float) -> tuple[float, float]:
    fx = pose.x + wheelbase * math.cos(pose.heading)
    fy = pose.y + wheelbase * math.sin(pose.heading)
    return fx, fy


def secondary_axle_position(
    pose: Pose, axle_spacing: float
) -> tuple[float, float]:
    """Position of the forward rear axle (ahead of rearmost)."""
    ax = pose.x + axle_spacing * math.cos(pose.heading)
    ay = pose.y + axle_spacing * math.sin(pose.heading)
    return ax, ay
