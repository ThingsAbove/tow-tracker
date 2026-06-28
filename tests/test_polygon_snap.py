"""Tests for polygon edge snapping."""

import math

from shapely.geometry import Polygon

from tow_tracker.geometry.polygon_snap import (
    outward_heading,
    snap_to_polygon_edge,
    slide_along_edge,
)


def test_snap_to_square_edge():
    # 100x100 ft square centered at origin
    coords = [(-50, -50), (50, -50), (50, 50), (-50, 50)]
    snap = snap_to_polygon_edge(0, -60, coords, max_snap_ft=20)
    assert snap is not None
    assert abs(snap.y - (-50)) < 1.0
    assert abs(snap.x) < 5.0


def test_inward_heading_points_inside():
    coords = [(-50, -50), (50, -50), (50, 50), (-50, 50)]
    snap = snap_to_polygon_edge(0, -60, coords, max_snap_ft=20)
    assert snap is not None
    poly = Polygon(coords)
    test_x = snap.x + 5 * math.cos(snap.inward_heading)
    test_y = snap.y + 5 * math.sin(snap.inward_heading)
    assert poly.contains(__import__("shapely").geometry.Point(test_x, test_y))


def test_outward_opposite_of_inward():
    coords = [(-50, -50), (50, -50), (50, 50), (-50, 50)]
    snap = snap_to_polygon_edge(0, -60, coords, max_snap_ft=20)
    assert snap is not None
    out = outward_heading(snap)
    diff = abs((out - snap.inward_heading + math.pi) % (2 * math.pi) - math.pi)
    assert abs(diff - math.pi) < 0.01 or diff < 0.01


def test_slide_along_edge():
    coords = [(-50, -50), (50, -50), (50, 50), (-50, 50)]
    snap = snap_to_polygon_edge(0, -60, coords, max_snap_ft=20)
    assert snap is not None
    slid = slide_along_edge(30, -55, coords, snap.edge_index)
    assert slid is not None
    assert slid.x > 20
