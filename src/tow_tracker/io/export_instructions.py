"""Generate operator instruction text from simulation."""

from __future__ import annotations

import math
from pathlib import Path

from tow_tracker.kinematics.envelope import gate_clearance_width
from tow_tracker.kinematics.simulator import simulate
from tow_tracker.models.maneuver import DriveDirection
from tow_tracker.models.scene import SiteState
from tow_tracker.models.vehicle import format_feet_inches, format_heading


def generate_instructions(state: SiteState, envelope=None) -> str:
    lines: list[str] = []
    lines.append("TOW TRACKER — OPERATOR INSTRUCTIONS")
    lines.append("=" * 40)
    lines.append("")

    params = state.vehicle
    if state.entry:
        lines.append(
            f"START: Position truck at Entry ({state.entry.label}) "
            f"facing {format_heading(math.degrees(state.entry.pose.heading))}."
        )
    lines.append("")

    if not state.maneuvers:
        lines.append("No maneuvers defined.")
        return "\n".join(lines)

    initial = state.initial_truck or (state.entry.pose if state.entry else None)
    if initial is None:
        lines.append("Set entry point before generating instructions.")
        return "\n".join(lines)

    result = simulate(
        params,
        state.maneuvers,
        initial,
        state.initial_trailer_heading,
    )

    step = 1
    prev_dir: DriveDirection | None = None
    prev_cumulative = 0.0

    stop_keyframes = [kf for kf in result.keyframes if kf.is_stop and kf.stop_number > 0]
    if not stop_keyframes:
        stop_keyframes = [kf for kf in result.keyframes if kf.is_stop]

    for kf in stop_keyframes:
        steer_deg = math.degrees(abs(kf.steer_angle))
        lock_str = "FULL LOCK " if kf.is_full_lock else ""
        steer_dir = (
            "LEFT" if kf.steer_angle > 0.01 else ("RIGHT" if kf.steer_angle < -0.01 else "STRAIGHT")
        )

        if prev_dir is not None and prev_dir != kf.drive_direction:
            lines.append(f"Step {step}: STOP. Shift to {kf.drive_direction.value.upper()}.")
            step += 1

        segment_dist = kf.cumulative_distance - prev_cumulative
        action = "Drive forward" if kf.drive_direction == DriveDirection.FORWARD else "Back up"

        if kf.stop_number == 1 and step == 1 and prev_dir is None:
            if abs(kf.steer_angle) > 0.01:
                lines.append(
                    f"Step {step}: Wheels {lock_str}{steer_dir} (~{steer_deg:.0f}°). "
                    f"Begin {kf.drive_direction.value}."
                )
            else:
                lines.append(f"Step {step}: Begin {action} with wheels STRAIGHT.")
            step += 1
            prev_dir = kf.drive_direction
            prev_cumulative = kf.cumulative_distance
            continue

        if abs(kf.steer_angle) > 0.01:
            lines.append(
                f"Step {step}: Wheels {lock_str}{steer_dir} (~{steer_deg:.0f}°). "
                f"{action} {format_feet_inches(segment_dist)} to Stop {kf.stop_number}."
            )
        else:
            lines.append(
                f"Step {step}: Wheels STRAIGHT. {action} "
                f"{format_feet_inches(segment_dist)} to Stop {kf.stop_number}."
            )
        step += 1
        prev_dir = kf.drive_direction
        prev_cumulative = kf.cumulative_distance

    lines.append("")
    if state.parking:
        lines.append("FINAL: Align RV front and rear centerline with parking markers P1/P2.")
    if state.exit:
        lines.append(
            f"EXIT: Proceed to exit facing {format_heading(math.degrees(state.exit.pose.heading))}."
        )

    lines.append("")
    lines.append("CLEARANCE REQUIREMENTS")
    lines.append("-" * 24)
    if envelope and state.entry:
        w = gate_clearance_width(
            envelope,
            state.entry.pose.x,
            state.entry.pose.y,
            state.entry.pose.heading,
        )
        if w is not None:
            lines.append(f"Required entry width: {format_feet_inches(w)}")
    if envelope and state.exit:
        w = gate_clearance_width(
            envelope,
            state.exit.pose.x,
            state.exit.pose.y,
            state.exit.pose.heading,
        )
        if w is not None:
            lines.append(f"Required exit width: {format_feet_inches(w)}")

    return "\n".join(lines)


def export_instructions(state: SiteState, path: str | Path, envelope=None) -> None:
    text = generate_instructions(state, envelope)
    Path(path).write_text(text, encoding="utf-8")
