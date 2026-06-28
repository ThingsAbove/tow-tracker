# Tow Tracker

Desktop application for visualizing 5th-wheel RV tow paths within a site polygon. Helps plan pull-through turns and backing maneuvers by showing truck and RV centerline tracks, clearance envelopes, wheel angles, and operator instructions.

## Requirements

- Python 3.11+ (3.14 supported)
- macOS or Windows

## Setup

```bash
cd tow-tracker
python -m venv .venv
source .venv/bin/activate   # Windows: .venv\Scripts\activate
pip install -e ".[dev]"
```

## Run

```bash
tow-tracker
# or
python -m tow_tracker.main
```

## Workflow

1. **Import KML** — Draw a polygon in Google Earth outlining your site, save as KML, then use File → Import KML.
2. **Enter vehicle parameters** — Min turning radius, wheelbase, RV length, pinbox-to-rear-axle distance, and rear axle spacing (feet).
3. **Place markers** — Entry/Exit snap to polygon edges. Place waypoints in route order; set **Forward** or **Reverse** for each waypoint (orange = forward, red = reverse). Use the **Waypoints** list to select, delete, or insert after a selected point. **Rotate heading:** panel button, drag the arrow tip, or Shift+drag in Move mode.
4. **Preview rigs at waypoints** — Enable **Show truck + trailer at waypoints** to draw truck and RV outlines at each stop, positioned by kinematic tracking from the prior waypoint (or entry).
5. **Build maneuvers manually** — Add forward/reverse segments in the Maneuvers panel to define the operator path.
6. **Review** — Blue dashed line = truck centerline; orange = RV rear centerline; red fill = clearance envelope; numbered stops show where to stop and reverse.
7. **Export** — PNG site diagram and operator instructions text file (plus project JSON).

## Google Earth KML Tips

- Use **Add Polygon** and draw the usable area boundary.
- Right-click the polygon → **Save Place As** → KML.
- The app uses the first polygon found in the file.
- Coordinates are converted to local feet centered on the polygon.

## Vehicle Parameters

| Parameter | Description |
|-----------|-------------|
| Min turning radius | Tightest turn the **truck** can make (ft); independent of trailer |
| Wheelbase (L1) | Truck front axle to rear axle (ft) |
| RV length | Pinbox to rear bumper along centerline (ft) |
| Pinbox → trailer axle (L2) | Trailer wheelbase: kingpin to trailer rear axle (ft) |
| Rear axle spacing | Distance between truck dual rear axles (ft) |

The hitch sits at the truck rear axle (5th wheel). Trailer rotation uses L2; truck steering uses L1 and min turning radius.

Advanced clearance defaults (truck/RV width, overhangs) can be adjusted in the Advanced panel.

## Packaging (optional)

For standalone distribution:

```bash
pip install pyinstaller
pyinstaller --name tow-tracker --windowed src/tow_tracker/main.py
```

## Tests

```bash
pytest
```
