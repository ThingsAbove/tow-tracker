"""Maneuver segment and simulation keyframe types."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from enum import Enum
from typing import TYPE_CHECKING, Literal

if TYPE_CHECKING:
    from tow_tracker.models.vehicle import VehicleParams


class SteerDirection(str, Enum):
    STRAIGHT = "straight"
    LEFT = "left"
    RIGHT = "right"


class DriveDirection(str, Enum):
    FORWARD = "forward"
    REVERSE = "reverse"


@dataclass
class ManeuverSegment:
    """One forward or reverse arc segment."""

    direction: DriveDirection = DriveDirection.FORWARD
    steer: SteerDirection = SteerDirection.STRAIGHT
    distance_ft: float = 10.0
    stop_at_end: bool = True
    steer_angle: float | None = None  # radians; None = full lock from steer enum

    def to_dict(self) -> dict:
        d = {
            "direction": self.direction.value,
            "steer": self.steer.value,
            "distance_ft": self.distance_ft,
            "stop_at_end": self.stop_at_end,
        }
        if self.steer_angle is not None:
            d["steer_angle"] = self.steer_angle
        return d

    @classmethod
    def from_dict(cls, data: dict) -> ManeuverSegment:
        sa = data.get("steer_angle")
        return cls(
            direction=DriveDirection(data.get("direction", "forward")),
            steer=SteerDirection(data.get("steer", "straight")),
            distance_ft=float(data.get("distance_ft", 10.0)),
            stop_at_end=bool(data.get("stop_at_end", True)),
            steer_angle=float(sa) if sa is not None else None,
        )


@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0  # radians, 0 = +X, CCW positive

    def to_dict(self) -> dict:
        return {"x": self.x, "y": self.y, "heading": self.heading}

    @classmethod
    def from_dict(cls, data: dict) -> Pose:
        return cls(
            x=float(data.get("x", 0)),
            y=float(data.get("y", 0)),
            heading=float(data.get("heading", 0)),
        )


@dataclass
class Keyframe:
    """State snapshot at a simulation step or stop point."""

    truck: Pose
    trailer_heading: float
    steer_angle: float
    drive_direction: DriveDirection
    is_full_lock: bool
    cumulative_distance: float
    is_stop: bool = False
    stop_number: int = 0

    @property
    def jackknife_angle(self) -> float:
        return self.truck.heading - self.trailer_heading

    def hitch_point(self, params: "VehicleParams") -> tuple[float, float]:
        from tow_tracker.kinematics.fifth_wheel import hitch_position

        return hitch_position(self.truck, params)

    def trailer_rear(self, params: "VehicleParams") -> tuple[float, float]:
        from tow_tracker.kinematics.fifth_wheel import hitch_position, trailer_rear_point

        hx, hy = hitch_position(self.truck, params)
        return trailer_rear_point((hx, hy), self.trailer_heading, params.rv_length)


@dataclass
class SimulationResult:
    """Output of running a maneuver sequence."""

    keyframes: list[Keyframe] = field(default_factory=list)
    truck_path: list[tuple[float, float]] = field(default_factory=list)
    rv_path: list[tuple[float, float]] = field(default_factory=list)
