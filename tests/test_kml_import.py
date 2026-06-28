"""Tests for KML import."""

from pathlib import Path

from tow_tracker.io.kml_import import import_kml

SAMPLE_KML = """<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2">
  <Document>
    <Placemark>
      <Polygon>
        <outerBoundaryIs>
          <LinearRing>
            <coordinates>
              -111.549,40.760,0 -111.548,40.760,0 -111.548,40.761,0 -111.549,40.761,0 -111.549,40.760,0
            </coordinates>
          </LinearRing>
        </outerBoundaryIs>
      </Polygon>
    </Placemark>
  </Document>
</kml>
"""


def test_import_kml(tmp_path: Path):
    kml_file = tmp_path / "site.kml"
    kml_file.write_text(SAMPLE_KML)
    coords = import_kml(kml_file)
    assert len(coords) == 4
    xs = [c[0] for c in coords]
    ys = [c[1] for c in coords]
    assert max(xs) - min(xs) > 0
    assert max(ys) - min(ys) > 0


def test_import_kml_north_is_up(tmp_path: Path):
    """Higher latitude (north) should map to smaller scene Y (top of screen)."""
    kml = """<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2">
  <Document><Placemark><Polygon><outerBoundaryIs><LinearRing>
    <coordinates>
      -111.549,40.760,0 -111.548,40.760,0 -111.548,40.762,0 -111.549,40.762,0 -111.549,40.760,0
    </coordinates>
  </LinearRing></outerBoundaryIs></Polygon></Placemark></Document>
</kml>"""
    kml_file = tmp_path / "site.kml"
    kml_file.write_text(kml)
    coords = import_kml(kml_file)
    # Vertex at lat 40.762 (north edge) vs 40.760 (south edge)
    north_y = min(c[1] for c in coords)
    south_y = max(c[1] for c in coords)
    assert north_y < south_y
