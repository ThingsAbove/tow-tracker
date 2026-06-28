"""Site scene state: polygon, markers, maneuvers."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

from shapely.geometry import Polygon

from tow_tracker.models.maneuver import DriveDirection, ManeuverSegment, Pose
from tow_tracker.models.vehicle import VehicleParams


@dataclass
class GateMarker:
    """Entry or exit gate centerline point with heading."""

    pose: Pose
    label: str = "Entry"

    def to_dict(self) -> dict:
        return {"pose": self.pose.to_dict(), "label": self.label}

    @classmethod
    def from_dict(cls, data: dict) -> GateMarker:
        return cls(pose=Pose.from_dict(data["pose"]), label=data.get("label", "Entry"))


@dataclass
class ParkingMarker:
    """Final RV parking spot defined by front and rear centerline points."""

    front: tuple[float, float]
    rear: tuple[float, float]

    @property
    def heading(self) -> float:
        import math

        dx = self.front[0] - self.rear[0]
        dy = self.front[1] - self.rear[1]
        return math.atan2(dy, dx)

    def to_dict(self) -> dict:
        return {"front": list(self.front), "rear": list(self.rear)}

    @classmethod
    def from_dict(cls, data: dict) -> ParkingMarker:
        return cls(front=tuple(data["front"]), rear=tuple(data["rear"]))


@dataclass
class WaypointMarker:
    """User-placed waypoint: stop pose, travel heading arrow, and drive direction."""

    pose: Pose
    label: str = ""
    drive: DriveDirection = DriveDirection.FORWARD

    def to_dict(self) -> dict:
        return {
            "pose": self.pose.to_dict(),
            "label": self.label,
            "drive": self.drive.value,
        }

    @classmethod
    def from_dict(cls, data: dict) -> WaypointMarker:
        drive_raw = data.get("drive", "forward")
        try:
            drive = DriveDirection(drive_raw)
        except ValueError:
            drive = DriveDirection.FORWARD
        return cls(
            pose=Pose.from_dict(data["pose"]),
            label=data.get("label", ""),
            drive=drive,
        )


@dataclass
class SiteState:
    """Complete project state."""

    vehicle: VehicleParams = field(default_factory=VehicleParams)
    polygon_coords: list[tuple[float, float]] = field(default_factory=list)
    entry: Optional[GateMarker] = None
    exit: Optional[GateMarker] = None
    parking: Optional[ParkingMarker] = None
    waypoints: list[WaypointMarker] = field(default_factory=list)
    maneuvers: list[ManeuverSegment] = field(default_factory=list)
    initial_truck: Optional[Pose] = None
    initial_trailer_heading: Optional[float] = None
    show_waypoint_rigs: bool = False

    @property
    def polygon(self) -> Optional[Polygon]:
        if len(self.polygon_coords) < 3:
            return None
        return Polygon(self.polygon_coords)

    @property
    def area_sqft(self) -> float:
        p = self.polygon
        return float(p.area) if p else 0.0

    def to_dict(self) -> dict:
        return {
            "vehicle": self.vehicle.to_dict(),
            "polygon_coords": [list(c) for c in self.polygon_coords],
            "entry": self.entry.to_dict() if self.entry else None,
            "exit": self.exit.to_dict() if self.exit else None,
            "parking": self.parking.to_dict() if self.parking else None,
            "waypoints": [w.to_dict() for w in self.waypoints],
            "maneuvers": [m.to_dict() for m in self.maneuvers],
            "initial_truck": self.initial_truck.to_dict() if self.initial_truck else None,
            "initial_trailer_heading": self.initial_trailer_heading,
            "show_waypoint_rigs": self.show_waypoint_rigs,
        }

    @classmethod
    def from_dict(cls, data: dict) -> SiteState:
        state = cls(
            vehicle=VehicleParams.from_dict(data.get("vehicle", {})),
            polygon_coords=[tuple(c) for c in data.get("polygon_coords", [])],
            initial_trailer_heading=data.get("initial_trailer_heading"),
            show_waypoint_rigs=bool(data.get("show_waypoint_rigs", False)),
        )
        if data.get("entry"):
            state.entry = GateMarker.from_dict(data["entry"])
        if data.get("exit"):
            state.exit = GateMarker.from_dict(data["exit"])
        if data.get("parking"):
            state.parking = ParkingMarker.from_dict(data["parking"])
        state.waypoints = [WaypointMarker.from_dict(w) for w in data.get("waypoints", [])]
        state.maneuvers = [ManeuverSegment.from_dict(m) for m in data.get("maneuvers", [])]
        if data.get("initial_truck"):
            state.initial_truck = Pose.from_dict(data["initial_truck"])
        return state
