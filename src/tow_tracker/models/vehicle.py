"""Vehicle parameter definitions."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field


@dataclass
class VehicleParams:
    """Physical dimensions for truck + 5th-wheel RV (all in feet)."""

    min_turning_radius: float = 25.0
    wheelbase: float = 12.0  # L1: truck front axle to rear axle
    rv_length: float = 36.0  # pin to rear bumper (clearance envelope)
    pin_to_rear_axle: float = 4.0  # L2: pin to trailer rear axle (trailer wheelbase)
    hitch_offset: float = 0.0  # truck rear axle to hitch; 0 for 5th wheel
    rear_axle_spacing: float = 4.5

    # Advanced clearance defaults
    truck_width: float = 8.0
    truck_length: float = 22.0
    rv_width: float = 8.0
    mirror_overhang: float = 0.5
    front_overhang: float = 4.0

    @property
    def max_steer_angle(self) -> float:
        """Maximum front wheel steer angle in radians."""
        if self.min_turning_radius <= 0:
            return 0.0
        return math.atan(self.wheelbase / self.min_turning_radius)

    @property
    def max_steer_degrees(self) -> float:
        return math.degrees(self.max_steer_angle)

    @property
    def truck_half_width(self) -> float:
        return self.truck_width / 2.0 + self.mirror_overhang

    @property
    def rv_half_width(self) -> float:
        return self.rv_width / 2.0

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict) -> VehicleParams:
        known = {f.name for f in cls.__dataclass_fields__.values()}  # type: ignore[attr-defined]
        return cls(**{k: v for k, v in data.items() if k in known})


def format_feet_inches(feet: float) -> str:
    """Format a distance in feet as feet and inches string."""
    sign = "-" if feet < 0 else ""
    feet = abs(feet)
    whole = int(feet)
    inches = round((feet - whole) * 12)
    if inches == 12:
        whole += 1
        inches = 0
    return f"{sign}{whole}' {inches}\""


def format_heading(degrees: float) -> str:
    """Format heading in degrees (0–360)."""
    d = degrees % 360.0
    return f"{d:.0f}°"
