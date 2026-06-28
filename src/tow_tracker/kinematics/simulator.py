"""Run maneuver sequences and produce paths + keyframes."""

from __future__ import annotations

import math

from tow_tracker.kinematics.fifth_wheel import (
    advance_trailer_heading_from_hitch_motion,
    hitch_position,
    trailer_rear_point,
)
from tow_tracker.kinematics.truck import advance_truck, is_full_lock, segment_steer_angle
from tow_tracker.models.maneuver import (
    DriveDirection,
    Keyframe,
    ManeuverSegment,
    Pose,
    SimulationResult,
    SteerDirection,
)
from tow_tracker.models.vehicle import VehicleParams

STEP_SIZE = 0.25  # feet


def simulate(
    params: VehicleParams,
    maneuvers: list[ManeuverSegment],
    initial_truck: Pose,
    initial_trailer_heading: float | None = None,
    step_size: float = STEP_SIZE,
) -> SimulationResult:
    """Simulate a list of maneuver segments from initial state."""
    trailer_heading = (
        initial_trailer_heading
        if initial_trailer_heading is not None
        else initial_truck.heading
    )
    truck = Pose(initial_truck.x, initial_truck.y, initial_truck.heading)
    cumulative = 0.0
    stop_num = 0
    keyframes: list[Keyframe] = []
    truck_path: list[tuple[float, float]] = [(truck.x, truck.y)]
    rv_path: list[tuple[float, float]] = []

    hx, hy = hitch_position(truck, params)
    rx, ry = trailer_rear_point((hx, hy), trailer_heading, params.rv_length)
    rv_path.append((rx, ry))

    prev_direction: DriveDirection | None = None

    def record_stop(
        steer_angle: float,
        direction: DriveDirection,
        is_stop: bool,
    ) -> None:
        nonlocal stop_num
        sn = 0
        if is_stop:
            stop_num += 1
            sn = stop_num
        keyframes.append(
            Keyframe(
                truck=Pose(truck.x, truck.y, truck.heading),
                trailer_heading=trailer_heading,
                steer_angle=steer_angle,
                drive_direction=direction,
                is_full_lock=is_full_lock(steer_angle, params),
                cumulative_distance=cumulative,
                is_stop=is_stop,
                stop_number=sn,
            )
        )

    for seg_idx, seg in enumerate(maneuvers):
        steer_angle = segment_steer_angle(seg, params)
        signed_dist = seg.distance_ft if seg.direction == DriveDirection.FORWARD else -seg.distance_ft
        remaining = abs(signed_dist)
        step_sign = 1.0 if signed_dist >= 0 else -1.0

        if seg_idx == 0 and prev_direction is None:
            record_stop(steer_angle, seg.direction, is_stop=True)

        if prev_direction is not None and prev_direction != seg.direction:
            record_stop(steer_angle, seg.direction, is_stop=True)

        prev_direction = seg.direction

        while remaining > 1e-9:
            ds = min(step_size, remaining) * step_sign
            old_hitch = hitch_position(truck, params)
            truck = advance_truck(truck, steer_angle, ds, params.wheelbase)
            new_hitch = hitch_position(truck, params)
            trailer_heading = advance_trailer_heading_from_hitch_motion(
                old_hitch, new_hitch, trailer_heading, params.pin_to_rear_axle
            )
            cumulative += abs(ds)
            remaining -= step_size

            truck_path.append((truck.x, truck.y))
            hx, hy = hitch_position(truck, params)
            rx, ry = trailer_rear_point((hx, hy), trailer_heading, params.rv_length)
            rv_path.append((rx, ry))

        if seg.stop_at_end:
            record_stop(steer_angle, seg.direction, is_stop=True)

    if maneuvers:
        last_seg = maneuvers[-1]
        last_steer = segment_steer_angle(last_seg, params)
        keyframes.append(
            Keyframe(
                truck=Pose(truck.x, truck.y, truck.heading),
                trailer_heading=trailer_heading,
                steer_angle=last_steer,
                drive_direction=last_seg.direction,
                is_full_lock=is_full_lock(last_steer, params),
                cumulative_distance=cumulative,
                is_stop=False,
                stop_number=0,
            )
        )

    if not keyframes:
        record_stop(0.0, DriveDirection.FORWARD, is_stop=True)

    return SimulationResult(keyframes=keyframes, truck_path=truck_path, rv_path=rv_path)


def end_pose_after_maneuvers(
    start: Pose,
    trailer_heading: float | None,
    maneuvers: list[ManeuverSegment],
    params: VehicleParams,
) -> tuple[Pose, float]:
    """Return truck pose and trailer heading after executing maneuvers."""
    th = trailer_heading if trailer_heading is not None else start.heading
    if not maneuvers:
        return start, th
    result = simulate(params, maneuvers, start, th)
    kf = result.keyframes[-1]
    return kf.truck, kf.trailer_heading


def vehicle_body_rectangles(
    truck: Pose,
    trailer_heading: float,
    params: VehicleParams,
) -> list[list[tuple[float, float]]]:
    """Return truck and RV rectangle corners as two separate 4-corner lists."""
    def rect_corners(cx: float, cy: float, heading: float, length: float, half_w: float) -> list[tuple[float, float]]:
        cos_h = math.cos(heading)
        sin_h = math.sin(heading)
        pts = [
            (length / 2, half_w),
            (length / 2, -half_w),
            (-length / 2, -half_w),
            (-length / 2, half_w),
        ]
        return [
            (cx + lx * cos_h - ly * sin_h, cy + lx * sin_h + ly * cos_h)
            for lx, ly in pts
        ]

    truck_cx = truck.x + (params.truck_length / 2 - params.front_overhang) * math.cos(truck.heading)
    truck_cy = truck.y + (params.truck_length / 2 - params.front_overhang) * math.sin(truck.heading)
    truck_rect = rect_corners(truck_cx, truck_cy, truck.heading, params.truck_length, params.truck_half_width)

    hx, hy = hitch_position(truck, params)
    rv_cx = hx - (params.rv_length / 2) * math.cos(trailer_heading)
    rv_cy = hy - (params.rv_length / 2) * math.sin(trailer_heading)
    rv_rect = rect_corners(rv_cx, rv_cy, trailer_heading, params.rv_length, params.rv_half_width)

    return [truck_rect, rv_rect]


def vehicle_body_corners(
    truck: Pose,
    trailer_heading: float,
    params: VehicleParams,
) -> list[tuple[float, float]]:
    """Return 8 corners of truck + RV body outline (truck first, then RV)."""
    rects = vehicle_body_rectangles(truck, trailer_heading, params)
    return rects[0] + rects[1]
