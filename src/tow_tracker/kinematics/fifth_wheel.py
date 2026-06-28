"""5th-wheel hitch and trailer kinematics (double bicycle model).

Truck: bicycle model on rear axle, wheelbase L1 = VehicleParams.wheelbase.
Hitch: kingpin at truck rear axle (hitch_offset ≈ 0 for 5th wheel).
Trailer: pivots at hitch; rotation arm L2 = pin_to_rear_axle (pin to trailer axle).
Overall RV length for clearance = rv_length (pin to rear bumper).
"""

from __future__ import annotations

import math

from tow_tracker.models.maneuver import Pose
from tow_tracker.models.vehicle import VehicleParams


def hitch_position(truck: Pose, params: VehicleParams) -> tuple[float, float]:
    """Kingpin / hitch location. For 5th wheel this is the truck rear axle."""
    offset = params.hitch_offset
    if abs(offset) < 1e-9:
        return truck.x, truck.y
    return (
        truck.x - offset * math.cos(truck.heading),
        truck.y - offset * math.sin(truck.heading),
    )


def advance_trailer_heading_from_hitch_motion(
    old_hitch: tuple[float, float],
    new_hitch: tuple[float, float],
    trailer_heading: float,
    trailer_wheelbase: float,
) -> float:
    """
    Update trailer heading after hitch moves.

    Uses trailer wheelbase L2 (pin to trailer rear axle), not overall RV length.
    """
    dhx = new_hitch[0] - old_hitch[0]
    dhy = new_hitch[1] - old_hitch[1]
    hitch_speed = math.hypot(dhx, dhy)
    if hitch_speed < 1e-12 or trailer_wheelbase < 1e-6:
        return trailer_heading

    hitch_bearing = math.atan2(dhy, dhx)
    beta = hitch_bearing - trailer_heading
    d_phi = -(hitch_speed / trailer_wheelbase) * math.sin(beta)
    return trailer_heading + d_phi


def trailer_rear_point(
    hitch: tuple[float, float], trailer_heading: float, rv_length: float
) -> tuple[float, float]:
    """Rear bumper center from hitch along trailer centerline."""
    hx, hy = hitch
    return (
        hx - rv_length * math.cos(trailer_heading),
        hy - rv_length * math.sin(trailer_heading),
    )
