"""Swept clearance envelope and gate width calculations."""

from __future__ import annotations

import math

from shapely.geometry import LineString, MultiPoint, Polygon
from shapely.ops import unary_union

from tow_tracker.kinematics.simulator import vehicle_body_rectangles
from tow_tracker.models.maneuver import Pose, SimulationResult
from tow_tracker.models.vehicle import VehicleParams


def _valid_polygon(corners: list[tuple[float, float]]) -> Polygon | None:
    """Build a valid polygon from four rectangle corners."""
    if len(corners) < 4:
        return None
    poly = Polygon(corners[:4])
    if poly.is_empty:
        return None
    if not poly.is_valid:
        poly = poly.buffer(0)
        if poly.is_empty:
            return None
        if poly.geom_type == "MultiPolygon":
            poly = max(poly.geoms, key=lambda g: g.area)
    return poly


def _safe_unary_union(polys: list[Polygon]) -> Polygon | None:
    """Union polygons, falling back if GEOS hits invalid topology."""
    if not polys:
        return None
    if len(polys) == 1:
        return polys[0]

    try:
        merged = unary_union(polys)
    except Exception:
        points = [c for poly in polys for c in poly.exterior.coords]
        merged = MultiPoint(points).convex_hull

    if merged.is_empty:
        return None
    if merged.geom_type == "Polygon":
        return merged
    if merged.geom_type == "MultiPolygon":
        return max(merged.geoms, key=lambda g: g.area)
    if hasattr(merged, "convex_hull"):
        return merged.convex_hull
    return None


def build_envelope(
    result: SimulationResult,
    params: VehicleParams,
    sample_every: int = 4,
) -> Polygon | None:
    """Build swept envelope polygon from simulation keyframes."""
    polys: list[Polygon] = []
    keyframes = result.keyframes
    if not keyframes:
        return None

    def add_body_polys(truck: Pose, trailer_heading: float) -> None:
        for corners in vehicle_body_rectangles(truck, trailer_heading, params):
            poly = _valid_polygon(corners)
            if poly is not None:
                polys.append(poly)

    for i, kf in enumerate(keyframes):
        if i % sample_every != 0 and i != len(keyframes) - 1:
            continue
        add_body_polys(kf.truck, kf.trailer_heading)

    for i in range(0, len(result.truck_path), max(1, sample_every * 2)):
        if i >= len(result.rv_path):
            break
        tx, ty = result.truck_path[i]
        if i + 1 < len(result.truck_path):
            nx, ny = result.truck_path[i + 1]
            heading = math.atan2(ny - ty, nx - tx)
        else:
            heading = keyframes[-1].truck.heading if keyframes else 0.0
        rx, ry = result.rv_path[i]
        if i + 1 < len(result.rv_path):
            nrx, nry = result.rv_path[i + 1]
            th = math.atan2(nry - ry, nrx - rx)
        else:
            th = keyframes[-1].trailer_heading if keyframes else heading

        add_body_polys(Pose(tx, ty, heading), th)

    return _safe_unary_union(polys)


def gate_clearance_width(
    envelope: Polygon | None,
    gate_x: float,
    gate_y: float,
    gate_heading: float,
) -> float | None:
    """
    Compute required clearance width at a gate line perpendicular to gate_heading
    passing through (gate_x, gate_y).
    """
    if envelope is None or envelope.is_empty:
        return None

    perp = gate_heading + math.pi / 2
    extent = max(envelope.bounds[2] - envelope.bounds[0], envelope.bounds[3] - envelope.bounds[1]) * 2
    p1 = (gate_x + extent * math.cos(perp), gate_y + extent * math.sin(perp))
    p2 = (gate_x - extent * math.cos(perp), gate_y - extent * math.sin(perp))
    gate_line = LineString([p1, p2])
    intersection = envelope.intersection(gate_line)

    if intersection.is_empty:
        return None

    coords: list[tuple[float, float]] = []
    if intersection.geom_type == "Point":
        return 0.0
    elif intersection.geom_type == "MultiPoint":
        coords = [(p.x, p.y) for p in intersection.geoms]
    elif intersection.geom_type == "LineString":
        coords = list(intersection.coords)
    elif intersection.geom_type == "MultiLineString":
        for line in intersection.geoms:
            coords.extend(list(line.coords))
    elif intersection.geom_type == "GeometryCollection":
        for geom in intersection.geoms:
            if geom.geom_type == "Point":
                coords.append((geom.x, geom.y))
            elif geom.geom_type == "LineString":
                coords.extend(list(geom.coords))

    if len(coords) < 2:
        return None

    perp_dir = (math.cos(perp), math.sin(perp))
    projections = [
        (c[0] - gate_x) * perp_dir[0] + (c[1] - gate_y) * perp_dir[1] for c in coords
    ]
    return max(projections) - min(projections)


def envelope_contained(envelope: Polygon | None, site: Polygon | None) -> bool:
    if envelope is None or site is None:
        return True
    return site.contains(envelope) or site.covers(envelope)
