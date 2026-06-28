"""KML import: WGS84 polygon to local feet."""

from __future__ import annotations

import re
import xml.etree.ElementTree as ET
from pathlib import Path

from pyproj import Transformer


def _parse_coordinates(text: str) -> list[tuple[float, float]]:
    nums = [float(x) for x in re.findall(r"[-+]?\d*\.?\d+", text)]
    coords: list[tuple[float, float]] = []
    for j in range(0, len(nums) - 1, 3):
        lon, lat = nums[j], nums[j + 1]
        coords.append((lon, lat))
    return coords


def _find_polygon_coords(root: ET.Element) -> list[tuple[float, float]]:
    for elem in root.iter("{http://www.opengis.net/kml/2.2}coordinates"):
        coords = _parse_coordinates(elem.text or "")
        if len(coords) >= 3:
            return coords
    for elem in root.iter("coordinates"):
        coords = _parse_coordinates(elem.text or "")
        if len(coords) >= 3:
            return coords
    raise ValueError("No polygon coordinates found in KML file")


def import_kml(path: str | Path) -> list[tuple[float, float]]:
    """
    Import first polygon from KML and return vertices in local feet (x=east, y up=north)
    relative to polygon centroid, oriented for screen display (north at top).
    """
    path = Path(path)
    tree = ET.parse(path)
    root = tree.getroot()
    wgs_coords = _find_polygon_coords(root)

    if wgs_coords[0] == wgs_coords[-1]:
        wgs_coords = wgs_coords[:-1]

    lons = [c[0] for c in wgs_coords]
    lats = [c[1] for c in wgs_coords]
    center_lon = sum(lons) / len(lons)
    center_lat = sum(lats) / len(lats)

    zone = int((center_lon + 180) / 6) + 1
    hemisphere = "north" if center_lat >= 0 else "south"
    epsg = 32600 + zone if hemisphere == "north" else 32700 + zone

    to_utm = Transformer.from_crs("EPSG:4326", f"EPSG:{epsg}", always_xy=True)
    to_feet = 3.28084

    utm_pts = [to_utm.transform(lon, lat) for lon, lat in wgs_coords]
    cx = sum(p[0] for p in utm_pts) / len(utm_pts)
    cy = sum(p[1] for p in utm_pts) / len(utm_pts)

    # Negate Y: UTM northing increases north, but Qt scene Y increases downward.
    # Flipping here keeps the display aligned with Google Earth (north at top).
    return [((x - cx) * to_feet, -(y - cy) * to_feet) for x, y in utm_pts]
