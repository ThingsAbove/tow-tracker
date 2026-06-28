"""Interactive canvas for site polygon, paths, and markers."""

from __future__ import annotations

import math

from PySide6.QtCore import QPointF, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QFont, QPainter, QPainterPath, QPen, QPolygonF
from PySide6.QtWidgets import (
    QGraphicsEllipseItem,
    QGraphicsItem,
    QGraphicsLineItem,
    QGraphicsPathItem,
    QGraphicsPolygonItem,
    QGraphicsScene,
    QGraphicsSimpleTextItem,
    QGraphicsView,
)

from tow_tracker.geometry.polygon_snap import (
    EdgeSnap,
    edge_segment_coords,
    outward_heading,
    slide_along_edge,
    snap_to_polygon_edge,
)
from tow_tracker.kinematics.envelope import build_envelope, gate_clearance_width
from tow_tracker.kinematics.fifth_wheel import hitch_position
from tow_tracker.kinematics.simulator import end_pose_after_maneuvers, simulate, vehicle_body_corners
from tow_tracker.kinematics.waypoint_track import preview_waypoints
from tow_tracker.models.maneuver import DriveDirection, Pose
from tow_tracker.models.scene import GateMarker, ParkingMarker, SiteState, WaypointMarker
from tow_tracker.models.vehicle import format_feet_inches, format_heading
from tow_tracker.ui import styles


class SiteCanvas(QGraphicsView):
    marker_placed = Signal()
    waypoints_changed = Signal()

    MODE_PAN = "pan"
    MODE_ENTRY = "entry"
    MODE_EXIT = "exit"
    MODE_PARK_FRONT = "park_front"
    MODE_PARK_REAR = "park_rear"
    MODE_WAYPOINT = "waypoint"
    MODE_MOVE_WAYPOINT = "move_waypoint"
    MODE_ROTATE_WAYPOINT = "rotate_waypoint"
    MODE_INSERT_WAYPOINT = "insert_waypoint"

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self._scene = QGraphicsScene(self)
        self.setScene(self._scene)
        self.setRenderHint(QPainter.RenderHint.Antialiasing)
        self.setDragMode(QGraphicsView.DragMode.NoDrag)
        self.setTransformationAnchor(QGraphicsView.ViewportAnchor.AnchorUnderMouse)
        self.setResizeAnchor(QGraphicsView.ViewportAnchor.AnchorUnderMouse)

        self._state = SiteState()
        self._mode = self.MODE_PAN
        self._panning = False
        self._last_pan_pos = QPointF()
        self._park_front: tuple[float, float] | None = None
        self._drag_heading: tuple[float, float] | None = None
        self._pending_gate: GateMarker | None = None
        self._active_edge: EdgeSnap | None = None
        self._pending_waypoint: Pose | None = None
        self._hover_snap: EdgeSnap | None = None
        self._moving_wp_idx: int | None = None
        self._move_heading_only = False
        self._selected_wp_idx: int | None = None
        self._insert_after_index: int = -1

        self._layer_items: list[QGraphicsItem] = []

    def set_state(self, state: SiteState) -> None:
        self._state = state
        if self._selected_wp_idx is not None and self._selected_wp_idx >= len(
            self._state.waypoints
        ):
            self._selected_wp_idx = None
        self.refresh()

    def selected_waypoint_index(self) -> int | None:
        return self._selected_wp_idx

    def select_waypoint(self, index: int) -> None:
        if 0 <= index < len(self._state.waypoints):
            self._selected_wp_idx = index
        else:
            self._selected_wp_idx = None
        self.refresh()

    def set_insert_after_index(self, index: int) -> None:
        """Insert after waypoint at index (-1 = before W1 / after entry)."""
        self._insert_after_index = index

    def delete_waypoint_at(self, index: int) -> None:
        if 0 <= index < len(self._state.waypoints):
            del self._state.waypoints[index]
            self._renumber_waypoints()
            if self._selected_wp_idx is not None:
                if self._selected_wp_idx == index:
                    self._selected_wp_idx = None
                elif self._selected_wp_idx > index:
                    self._selected_wp_idx -= 1
            self.waypoints_changed.emit()
            self.refresh()

    def delete_selected_waypoint(self) -> None:
        if self._selected_wp_idx is not None:
            self.delete_waypoint_at(self._selected_wp_idx)

    def _renumber_waypoints(self) -> None:
        for i, wp in enumerate(self._state.waypoints):
            wp.label = f"W{i + 1}"

    def _default_waypoint_drive(self) -> DriveDirection:
        if self._state.waypoints:
            return self._state.waypoints[-1].drive
        return DriveDirection.FORWARD

    def _insert_waypoint_at(self, index: int, pose: Pose) -> None:
        index = max(0, min(index, len(self._state.waypoints)))
        prev = self._state.waypoints[index - 1].drive if index > 0 else self._default_waypoint_drive()
        self._state.waypoints.insert(
            index, WaypointMarker(pose=pose, label="", drive=prev)
        )
        self._renumber_waypoints()
        self._selected_wp_idx = index
        self.waypoints_changed.emit()
        self.refresh()

    def state(self) -> SiteState:
        return self._state

    def set_mode(self, mode: str) -> None:
        self._mode = mode
        # Keep _park_front when transitioning front → rear
        if mode not in (self.MODE_PARK_FRONT, self.MODE_PARK_REAR):
            self._park_front = None
        if mode == self.MODE_PARK_FRONT:
            self._park_front = None
        self._drag_heading = None
        self._active_edge = None
        self._pending_waypoint = None
        self._hover_snap = None
        if mode not in (self.MODE_MOVE_WAYPOINT, self.MODE_ROTATE_WAYPOINT):
            self._moving_wp_idx = None
            self._move_heading_only = False

    def refresh(self) -> None:
        for item in self._layer_items:
            self._scene.removeItem(item)
        self._layer_items.clear()

        self._draw_polygon()
        self._draw_edge_highlights()
        self._draw_simulation()
        self._draw_markers()
        self._draw_waypoint_rigs()

        if self._state.polygon_coords:
            xs = [c[0] for c in self._state.polygon_coords]
            ys = [c[1] for c in self._state.polygon_coords]
            margin = 50
            self._scene.setSceneRect(min(xs) - margin, min(ys) - margin,
                                     max(xs) - min(xs) + 2 * margin,
                                     max(ys) - min(ys) + 2 * margin)

    def _add(self, item: QGraphicsItem) -> None:
        self._scene.addItem(item)
        self._layer_items.append(item)

    def _draw_polygon(self) -> None:
        if len(self._state.polygon_coords) < 3:
            return
        poly = QPolygonF([QPointF(x, y) for x, y in self._state.polygon_coords])
        fill = QGraphicsPolygonItem(poly)
        fill.setBrush(QBrush(QColor(styles.POLYGON_FILL)))
        fill.setPen(QPen(QColor(styles.POLYGON_STROKE), 1.5))
        self._add(fill)

        p = self._state.polygon
        if p:
            text = QGraphicsSimpleTextItem(
                f"Area: {p.area:.0f} sq ft\n"
                f"Bounds: {format_feet_inches(p.bounds[2]-p.bounds[0])} × "
                f"{format_feet_inches(p.bounds[3]-p.bounds[1])}"
            )
            text.setPos(p.bounds[0], p.bounds[1] - 30)
            self._add(text)

    def _draw_simulation(self) -> None:
        if not self._state.maneuvers:
            return
        initial = self._state.initial_truck
        if initial is None and self._state.entry:
            initial = self._state.entry.pose
        if initial is None:
            return

        result = simulate(
            self._state.vehicle,
            self._state.maneuvers,
            initial,
            self._state.initial_trailer_heading,
        )

        envelope = build_envelope(result, self._state.vehicle)
        if envelope and not envelope.is_empty:
            coords = list(envelope.exterior.coords)
            poly = QPolygonF([QPointF(x, y) for x, y in coords])
            env_item = QGraphicsPolygonItem(poly)
            env_item.setBrush(QBrush(QColor(styles.ENVELOPE_COLOR)))
            env_item.setPen(QPen(Qt.PenStyle.NoPen))
            self._add(env_item)

        self._draw_path(result.truck_path, styles.TRUCK_PATH_COLOR, "Truck")
        self._draw_path(result.rv_path, styles.RV_PATH_COLOR, "RV")

        stop_num = 0
        for kf in result.keyframes:
            if kf.is_stop and kf.stop_number > 0:
                stop_num = kf.stop_number
                r = 3
                ell = QGraphicsEllipseItem(kf.truck.x - r, kf.truck.y - r, 2 * r, 2 * r)
                ell.setBrush(QBrush(QColor(styles.STOP_MARKER_COLOR)))
                ell.setPen(QPen(Qt.GlobalColor.white, 1))
                self._add(ell)
                lbl = QGraphicsSimpleTextItem(str(stop_num))
                lbl.setPos(kf.truck.x + 4, kf.truck.y - 4)
                lbl.setBrush(QBrush(QColor(styles.STOP_MARKER_COLOR)))
                self._add(lbl)

                self._draw_vehicle_outline(kf.truck, kf.trailer_heading)

                if abs(kf.steer_angle) > 0.01:
                    self._draw_wheel_glyph(kf)

    def _draw_path(self, points: list[tuple[float, float]], color: str, _label: str) -> None:
        if len(points) < 2:
            return
        path = QPainterPath()
        path.moveTo(points[0][0], points[0][1])
        for x, y in points[1:]:
            path.lineTo(x, y)

        pen = QPen(QColor(color), 2, Qt.PenStyle.DashLine)
        item = QGraphicsPathItem(path)
        item.setPen(pen)
        self._add(item)

        # Arrow every ~20 points
        for i in range(10, len(points) - 1, 20):
            x0, y0 = points[i - 1]
            x1, y1 = points[i]
            angle = math.atan2(y1 - y0, x1 - x0)
            self._draw_arrow(x1, y1, angle, color)

    def _draw_arrow(self, x: float, y: float, angle: float, color: str) -> None:
        size = 4
        p = QPainterPath()
        p.moveTo(x, y)
        p.lineTo(x - size * math.cos(angle - 0.4), y - size * math.sin(angle - 0.4))
        p.moveTo(x, y)
        p.lineTo(x - size * math.cos(angle + 0.4), y - size * math.sin(angle + 0.4))
        item = QGraphicsPathItem(p)
        item.setPen(QPen(QColor(color), 2))
        self._add(item)

    def _draw_vehicle_outline(self, truck: Pose, trailer_heading: float) -> None:
        corners = vehicle_body_corners(truck, trailer_heading, self._state.vehicle)
        if len(corners) >= 4:
            truck_corners = corners[:4]
            poly = QPolygonF([QPointF(x, y) for x, y in truck_corners])
            item = QGraphicsPolygonItem(poly)
            item.setBrush(QBrush(Qt.GlobalColor.transparent))
            item.setPen(QPen(QColor(styles.TRUCK_PATH_COLOR), 1))
            self._add(item)
        if len(corners) >= 8:
            rv_corners = corners[4:8]
            poly = QPolygonF([QPointF(x, y) for x, y in rv_corners])
            item = QGraphicsPolygonItem(poly)
            item.setBrush(QBrush(Qt.GlobalColor.transparent))
            item.setPen(QPen(QColor(styles.RV_PATH_COLOR), 1))
            self._add(item)

    def _draw_wheel_glyph(self, kf) -> None:
        import math

        params = self._state.vehicle
        fx = kf.truck.x + params.wheelbase * math.cos(kf.truck.heading)
        fy = kf.truck.y + params.wheelbase * math.sin(kf.truck.heading)
        wheel_heading = kf.truck.heading + kf.steer_angle
        length = 5
        x2 = fx + length * math.cos(wheel_heading)
        y2 = fy + length * math.sin(wheel_heading)
        line = QGraphicsLineItem(fx, fy, x2, y2)
        line.setPen(QPen(QColor(styles.WHEEL_GLYPH_COLOR), 3))
        self._add(line)

        steer_deg = math.degrees(abs(kf.steer_angle))
        lock = " FULL LOCK" if kf.is_full_lock else ""
        direction = "L" if kf.steer_angle > 0 else "R"
        lbl = QGraphicsSimpleTextItem(f"{steer_deg:.0f}° {direction}{lock}")
        lbl.setPos(fx + 2, fy + 2)
        font = QFont()
        font.setPointSize(8)
        lbl.setFont(font)
        self._add(lbl)

    def _draw_edge_highlights(self) -> None:
        """Highlight nearest polygon edge when placing entry/exit."""
        snap = self._hover_snap or self._active_edge
        if snap is None or not self._state.polygon_coords:
            return
        if self._mode not in (self.MODE_ENTRY, self.MODE_EXIT):
            return
        a, b = edge_segment_coords(self._state.polygon_coords, snap.edge_index)
        line = QGraphicsLineItem(a[0], a[1], b[0], b[1])
        color = styles.ENTRY_COLOR if self._mode == self.MODE_ENTRY else styles.EXIT_COLOR
        line.setPen(QPen(QColor(color), 4))
        self._add(line)

    def _snap_gate_point(self, x: float, y: float, for_entry: bool) -> tuple[float, float, float, EdgeSnap | None]:
        """Snap to polygon edge; return x, y, heading, snap info."""
        snap = snap_to_polygon_edge(x, y, self._state.polygon_coords)
        if snap:
            heading = snap.inward_heading if for_entry else outward_heading(snap)
            return snap.x, snap.y, heading, snap
        return x, y, 0.0, None

    def _draw_waypoints(self) -> None:
        for i, wp in enumerate(self._state.waypoints):
            x, y = wp.pose.x, wp.pose.y
            h = wp.pose.heading
            selected = i == self._selected_wp_idx or i == self._moving_wp_idx
            r = 5 if selected else 4
            is_rev = wp.drive == DriveDirection.REVERSE
            color = "#ef4444" if is_rev else "#f59e0b"
            dark = "#b91c1c" if is_rev else "#b45309"
            ell = QGraphicsEllipseItem(x - r, y - r, 2 * r, 2 * r)
            ell.setBrush(QBrush(QColor(color)))
            ell.setPen(QPen(QColor(dark) if selected else Qt.GlobalColor.white, 2 if selected else 1))
            self._add(ell)
            x2 = x + 12 * math.cos(h)
            y2 = y + 12 * math.sin(h)
            line = QGraphicsLineItem(x, y, x2, y2)
            line.setPen(QPen(QColor(color), 2))
            self._add(line)
            hr = 3
            handle = QGraphicsEllipseItem(x2 - hr, y2 - hr, 2 * hr, 2 * hr)
            handle.setBrush(QBrush(QColor(dark)))
            self._add(handle)
            tag = "rev" if is_rev else "fwd"
            lbl = QGraphicsSimpleTextItem(
                f"W{i + 1} {format_heading(math.degrees(h))} {tag}"
            )
            lbl.setPos(x + 5, y - 12)
            lbl.setBrush(QBrush(QColor(color)))
            self._add(lbl)

    def _hit_waypoint_heading(self, x: float, y: float, radius: float = 8.0) -> int | None:
        """Hit the arrow tip for heading drag."""
        for i, wp in enumerate(self._state.waypoints):
            hx = wp.pose.x + 12 * math.cos(wp.pose.heading)
            hy = wp.pose.y + 12 * math.sin(wp.pose.heading)
            if math.hypot(x - hx, y - hy) < radius:
                return i
        return None

    def _is_shift_held(self, event) -> bool:
        return bool(event.modifiers() & Qt.KeyboardModifier.ShiftModifier)

    def _begin_waypoint_drag(self, index: int, heading_only: bool) -> None:
        self._moving_wp_idx = index
        self._selected_wp_idx = index
        self._move_heading_only = heading_only

    def _hit_waypoint(self, x: float, y: float, radius: float = 12.0) -> int | None:
        best_i: int | None = None
        best_d = radius
        for i, wp in enumerate(self._state.waypoints):
            d = math.hypot(x - wp.pose.x, y - wp.pose.y)
            if d < best_d:
                best_d = d
                best_i = i
        return best_i

    def _draw_waypoint_rigs(self) -> None:
        if not self._state.show_waypoint_rigs or not self._state.waypoints:
            return

        for preview in preview_waypoints(self._state):
            self._draw_vehicle_outline(preview.truck, preview.trailer_heading)

    def _draw_markers(self) -> None:
        self._draw_waypoints()
        if self._state.entry:
            self._draw_gate(self._state.entry, styles.ENTRY_COLOR, "E")
        if self._state.exit:
            self._draw_gate(self._state.exit, styles.EXIT_COLOR, "X")
        if self._state.parking:
            self._draw_parking(self._state.parking)
        elif self._park_front:
            pt = self._park_front
            r = 3
            ell = QGraphicsEllipseItem(pt[0] - r, pt[1] - r, 2 * r, 2 * r)
            ell.setBrush(QBrush(QColor(styles.PARKING_COLOR)))
            self._add(ell)
            t = QGraphicsSimpleTextItem("P1 (click rear)")
            t.setPos(pt[0] + 4, pt[1] - 4)
            t.setBrush(QBrush(QColor(styles.PARKING_COLOR)))
            self._add(t)

    def _draw_gate(self, gate: GateMarker, color: str, label: str) -> None:
        x, y = gate.pose.x, gate.pose.y
        h = gate.pose.heading
        length = 15
        perp = h + math.pi / 2
        # Centerline arrow
        x2 = x + length * math.cos(h)
        y2 = y + length * math.sin(h)
        line = QGraphicsLineItem(x, y, x2, y2)
        line.setPen(QPen(QColor(color), 2))
        self._add(line)

        # Gate width line
        envelope = None
        if self._state.maneuvers:
            initial = self._state.initial_truck or (self._state.entry.pose if self._state.entry else None)
            if initial:
                result = simulate(
                    self._state.vehicle,
                    self._state.maneuvers,
                    initial,
                    self._state.initial_trailer_heading,
                )
                envelope = build_envelope(result, self._state.vehicle)

        width = gate_clearance_width(envelope, x, y, h) if envelope else None
        gate_half = 20
        gx1 = x + gate_half * math.cos(perp)
        gy1 = y + gate_half * math.sin(perp)
        gx2 = x - gate_half * math.cos(perp)
        gy2 = y - gate_half * math.sin(perp)
        gline = QGraphicsLineItem(gx1, gy1, gx2, gy2)
        gline.setPen(QPen(QColor(color), 1, Qt.PenStyle.DashLine))
        self._add(gline)

        width_str = ""
        if width is not None:
            width_str = f"\n{format_feet_inches(width)} required"
        lbl = QGraphicsSimpleTextItem(
            f"{label} {gate.label} {format_heading(math.degrees(h))}{width_str}"
        )
        lbl.setPos(x + 5, y - 15)
        lbl.setBrush(QBrush(QColor(color)))
        self._add(lbl)

    def _draw_parking(self, parking: ParkingMarker) -> None:
        for pt, lbl in [(parking.front, "P1"), (parking.rear, "P2")]:
            r = 3
            ell = QGraphicsEllipseItem(pt[0] - r, pt[1] - r, 2 * r, 2 * r)
            ell.setBrush(QBrush(QColor(styles.PARKING_COLOR)))
            self._add(ell)
            t = QGraphicsSimpleTextItem(lbl)
            t.setPos(pt[0] + 4, pt[1] - 4)
            t.setBrush(QBrush(QColor(styles.PARKING_COLOR)))
            self._add(t)

        line = QGraphicsLineItem(parking.rear[0], parking.rear[1], parking.front[0], parking.front[1])
        line.setPen(QPen(QColor(styles.PARKING_COLOR), 2, Qt.PenStyle.DashLine))
        self._add(line)

    def wheelEvent(self, event) -> None:
        factor = 1.15 if event.angleDelta().y() > 0 else 1 / 1.15
        self.scale(factor, factor)

    def mousePressEvent(self, event) -> None:
        pos = self.mapToScene(event.position().toPoint())
        x, y = pos.x(), pos.y()

        if event.button() == Qt.MouseButton.MiddleButton or (
            event.button() == Qt.MouseButton.LeftButton
            and self._mode == self.MODE_PAN
        ):
            self._panning = True
            self._last_pan_pos = event.position()
            return

        if event.button() in (Qt.MouseButton.LeftButton, Qt.MouseButton.RightButton):
            if self._mode == self.MODE_ENTRY and event.button() == Qt.MouseButton.LeftButton:
                sx, sy, heading, snap = self._snap_gate_point(x, y, for_entry=True)
                self._active_edge = snap
                self._pending_gate = GateMarker(pose=Pose(sx, sy, heading), label="Entry")
                self._drag_heading = (sx, sy)
            elif self._mode == self.MODE_EXIT and event.button() == Qt.MouseButton.LeftButton:
                sx, sy, heading, snap = self._snap_gate_point(x, y, for_entry=False)
                self._active_edge = snap
                self._pending_gate = GateMarker(pose=Pose(sx, sy, heading), label="Exit")
                self._drag_heading = (sx, sy)
            elif self._mode == self.MODE_WAYPOINT and event.button() == Qt.MouseButton.LeftButton:
                self._pending_waypoint = Pose(x, y, 0.0)
                self._drag_heading = (x, y)
            elif self._mode == self.MODE_INSERT_WAYPOINT and event.button() == Qt.MouseButton.LeftButton:
                self._pending_waypoint = Pose(x, y, 0.0)
                self._drag_heading = (x, y)
            elif self._mode == self.MODE_MOVE_WAYPOINT:
                heading_hit = self._hit_waypoint_heading(x, y)
                body_hit = self._hit_waypoint(x, y)
                if heading_hit is not None or self._is_shift_held(event):
                    idx = heading_hit if heading_hit is not None else body_hit
                    if idx is not None:
                        self._begin_waypoint_drag(idx, heading_only=True)
                elif body_hit is not None:
                    self._begin_waypoint_drag(body_hit, heading_only=False)
                else:
                    self._selected_wp_idx = None
                    self.refresh()
            elif self._mode == self.MODE_ROTATE_WAYPOINT:
                hit = self._hit_waypoint(x, y) or self._hit_waypoint_heading(x, y)
                if hit is not None:
                    self._begin_waypoint_drag(hit, heading_only=True)
            elif self._mode == self.MODE_PARK_FRONT and event.button() == Qt.MouseButton.LeftButton:
                self._park_front = (x, y)
                self._mode = self.MODE_PARK_REAR
                self.refresh()
            elif (
                self._mode == self.MODE_PARK_REAR
                and self._park_front
                and event.button() == Qt.MouseButton.LeftButton
            ):
                self._state.parking = ParkingMarker(front=self._park_front, rear=(x, y))
                self._park_front = None
                self.set_mode(self.MODE_PAN)
                self.marker_placed.emit()
                self.refresh()
            return

        super().mousePressEvent(event)

    def _update_gate_drag(self, pos) -> None:
        if not self._pending_gate or not self._drag_heading:
            return
        if self._active_edge and self._state.polygon_coords:
            slide = slide_along_edge(
                pos.x(), pos.y(), self._state.polygon_coords, self._active_edge.edge_index
            )
            if slide:
                for_entry = self._mode == self.MODE_ENTRY
                heading = slide.inward_heading if for_entry else outward_heading(slide)
                self._pending_gate.pose.x = slide.x
                self._pending_gate.pose.y = slide.y
                self._pending_gate.pose.heading = heading
                self._active_edge = slide
        else:
            x0, y0 = self._drag_heading
            self._pending_gate.pose.heading = math.atan2(pos.y() - y0, pos.x() - x0)
        self.refresh()
        self._draw_gate(
            self._pending_gate,
            styles.ENTRY_COLOR if self._mode == self.MODE_ENTRY else styles.EXIT_COLOR,
            "E" if self._mode == self.MODE_ENTRY else "X",
        )

    def _current_truck_pose(self) -> Pose | None:
        start = self._state.initial_truck
        if start is None and self._state.entry:
            start = self._state.entry.pose
        if start is None:
            return None
        truck, _ = end_pose_after_maneuvers(
            start,
            self._state.initial_trailer_heading,
            self._state.maneuvers,
            self._state.vehicle,
        )
        return truck

    def _finalize_waypoint_pose(self, release_x: float, release_y: float) -> Pose:
        """Set waypoint heading: use drag if meaningful, else continue truck heading."""
        assert self._pending_waypoint and self._drag_heading
        x0, y0 = self._drag_heading
        wp = self._pending_waypoint
        drag = math.hypot(release_x - x0, release_y - y0)
        truck = self._current_truck_pose()
        if drag < 5.0 and truck is not None:
            heading = truck.heading
        elif drag < 5.0:
            heading = math.atan2(release_y - y0, release_x - x0)
        else:
            heading = math.atan2(release_y - y0, release_x - x0)
        return Pose(wp.x, wp.y, heading)

    def _update_waypoint_drag(self, pos) -> None:
        if not self._pending_waypoint or not self._drag_heading:
            return
        x0, y0 = self._drag_heading
        self._pending_waypoint.heading = math.atan2(pos.y() - y0, pos.x() - x0)
        self.refresh()
        x, y = self._pending_waypoint.x, self._pending_waypoint.y
        h = self._pending_waypoint.heading
        r = 4
        ell = QGraphicsEllipseItem(x - r, y - r, 2 * r, 2 * r)
        ell.setBrush(QBrush(QColor("#f59e0b")))
        self._add(ell)
        line = QGraphicsLineItem(x, y, x + 12 * math.cos(h), y + 12 * math.sin(h))
        line.setPen(QPen(QColor("#f59e0b"), 2))
        self._add(line)

    def mouseMoveEvent(self, event) -> None:
        if self._panning:
            delta = event.position() - self._last_pan_pos
            self._last_pan_pos = event.position()
            self.horizontalScrollBar().setValue(
                int(self.horizontalScrollBar().value() - delta.x())
            )
            self.verticalScrollBar().setValue(
                int(self.verticalScrollBar().value() - delta.y())
            )
            return

        pos = self.mapToScene(event.position().toPoint())

        if self._moving_wp_idx is not None:
            wp = self._state.waypoints[self._moving_wp_idx]
            if self._move_heading_only:
                wp.pose.heading = math.atan2(
                    pos.y() - wp.pose.y, pos.x() - wp.pose.x
                )
            else:
                wp.pose.x = pos.x()
                wp.pose.y = pos.y()
            self.refresh()
            super().mouseMoveEvent(event)
            return

        if self._drag_heading and self._pending_gate:
            self._update_gate_drag(pos)
        elif self._drag_heading and self._pending_waypoint:
            self._update_waypoint_drag(pos)
        elif self._mode in (self.MODE_ENTRY, self.MODE_EXIT):
            self._hover_snap = snap_to_polygon_edge(
                pos.x(), pos.y(), self._state.polygon_coords
            )
            self.refresh()
            if self._hover_snap:
                a, b = edge_segment_coords(self._state.polygon_coords, self._hover_snap.edge_index)
                line = QGraphicsLineItem(a[0], a[1], b[0], b[1])
                color = styles.ENTRY_COLOR if self._mode == self.MODE_ENTRY else styles.EXIT_COLOR
                line.setPen(QPen(QColor(color), 3, Qt.PenStyle.DashLine))
                self._add(line)

        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event) -> None:
        if self._panning and event.button() in (
            Qt.MouseButton.LeftButton,
            Qt.MouseButton.MiddleButton,
        ):
            self._panning = False
            return

        if self._pending_gate and self._drag_heading:
            if self._mode == self.MODE_ENTRY:
                self._state.entry = self._pending_gate
                self._state.initial_truck = Pose(
                    self._pending_gate.pose.x,
                    self._pending_gate.pose.y,
                    self._pending_gate.pose.heading,
                )
                self._state.initial_trailer_heading = self._pending_gate.pose.heading
            elif self._mode == self.MODE_EXIT:
                self._state.exit = self._pending_gate
            self._pending_gate = None
            self._drag_heading = None
            self._active_edge = None
            self._hover_snap = None
            self.set_mode(self.MODE_PAN)
            self.marker_placed.emit()
            self.refresh()
            return

        if self._pending_waypoint and self._drag_heading:
            pos = self.mapToScene(event.position().toPoint())
            goal = self._finalize_waypoint_pose(pos.x(), pos.y())
            if self._mode == self.MODE_INSERT_WAYPOINT:
                insert_at = self._insert_after_index + 1
                self._insert_waypoint_at(insert_at, goal)
            else:
                self._state.waypoints.append(
                    WaypointMarker(
                        pose=goal,
                        label=f"W{len(self._state.waypoints) + 1}",
                        drive=self._default_waypoint_drive(),
                    )
                )
                self._renumber_waypoints()
                self._selected_wp_idx = len(self._state.waypoints) - 1
                self.waypoints_changed.emit()
            self._pending_waypoint = None
            self._drag_heading = None
            self.set_mode(self.MODE_PAN)
            self.refresh()
            return

        if self._moving_wp_idx is not None:
            self._moving_wp_idx = None
            self._move_heading_only = False
            self.waypoints_changed.emit()
            self.refresh()
            return

        super().mouseReleaseEvent(event)

    def keyPressEvent(self, event) -> None:
        if event.key() in (Qt.Key.Key_Delete, Qt.Key.Key_Backspace) and self._state.waypoints:
            idx = self._selected_wp_idx
            if idx is None and self._mode in (
                self.MODE_MOVE_WAYPOINT,
                self.MODE_ROTATE_WAYPOINT,
            ):
                idx = len(self._state.waypoints) - 1
            if idx is not None and 0 <= idx < len(self._state.waypoints):
                self.delete_waypoint_at(idx)
                return
        super().keyPressEvent(event)
