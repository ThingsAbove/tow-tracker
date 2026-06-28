"""Snap points to polygon boundary and compute edge-aligned headings."""

from __future__ import annotations

import math
from dataclasses import dataclass

import math

from shapely.geometry import Point, Polygon


@dataclass
class EdgeSnap:
    """Result of snapping a point to a polygon edge."""

    x: float
    y: float
    edge_heading: float  # radians, direction along edge (a → b)
    inward_heading: float  # radians, perpendicular into polygon interior
    edge_index: int
    distance: float  # feet from original click to snapped point


def _normalize(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def _point_segment_distance(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> tuple[float, float, float, float]:
    """Return (closest_x, closest_y, t, distance) where t in [0,1] along segment."""
    dx = bx - ax
    dy = by - ay
    len_sq = dx * dx + dy * dy
    if len_sq < 1e-12:
        dist = math.hypot(px - ax, py - ay)
        return ax, ay, 0.0, dist
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / len_sq))
    cx = ax + t * dx
    cy = ay + t * dy
    return cx, cy, t, math.hypot(px - cx, py - cy)


def snap_to_polygon_edge(
    x: float,
    y: float,
    polygon_coords: list[tuple[float, float]],
    max_snap_ft: float = 80.0,
) -> EdgeSnap | None:
    """Snap (x,y) to the nearest point on the polygon boundary."""
    if len(polygon_coords) < 3:
        return None

    poly = Polygon(polygon_coords)
    n = len(polygon_coords)
    best: EdgeSnap | None = None

    for i in range(n):
        ax, ay = polygon_coords[i]
        bx, by = polygon_coords[(i + 1) % n]
        cx, cy, _t, dist = _point_segment_distance(x, y, ax, ay, bx, by)
        if dist > max_snap_ft:
            continue
        edge_heading = math.atan2(by - ay, bx - ax)
        # Two perpendicular candidates; pick the one pointing into the polygon
        for sign in (1.0, -1.0):
            inward = edge_heading + sign * math.pi / 2
            test_x = cx + 2.0 * math.cos(inward)
            test_y = cy + 2.0 * math.sin(inward)
            if poly.contains(Point(test_x, test_y)):
                candidate = EdgeSnap(
                    x=cx,
                    y=cy,
                    edge_heading=edge_heading,
                    inward_heading=inward,
                    edge_index=i,
                    distance=dist,
                )
                if best is None or dist < best.distance:
                    best = candidate
                break

    return best


def slide_along_edge(
    x: float,
    y: float,
    polygon_coords: list[tuple[float, float]],
    edge_index: int,
) -> EdgeSnap | None:
    """Project (x,y) onto a specific polygon edge and return snap info."""
    if len(polygon_coords) < 3 or edge_index < 0:
        return None
    n = len(polygon_coords)
    i = edge_index % n
    ax, ay = polygon_coords[i]
    bx, by = polygon_coords[(i + 1) % n]
    cx, cy, _t, dist = _point_segment_distance(x, y, ax, ay, bx, by)

    poly = Polygon(polygon_coords)
    edge_heading = math.atan2(by - ay, bx - ax)
    inward = edge_heading + math.pi / 2
    test_x = cx + 2.0 * math.cos(inward)
    test_y = cy + 2.0 * math.sin(inward)
    if not poly.contains(Point(test_x, test_y)):
        inward = edge_heading - math.pi / 2

    return EdgeSnap(
        x=cx,
        y=cy,
        edge_heading=edge_heading,
        inward_heading=inward,
        edge_index=i,
        distance=dist,
    )


def outward_heading(snap: EdgeSnap) -> float:
    return _normalize(snap.inward_heading + math.pi)


def edge_segment_coords(
    polygon_coords: list[tuple[float, float]], edge_index: int
) -> tuple[tuple[float, float], tuple[float, float]]:
    n = len(polygon_coords)
    i = edge_index % n
    return polygon_coords[i], polygon_coords[(i + 1) % n]
