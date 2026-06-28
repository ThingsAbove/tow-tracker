"""Main application window."""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QDockWidget,
    QFileDialog,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QStatusBar,
    QToolBar,
    QVBoxLayout,
    QWidget,
)

from tow_tracker.io.export_instructions import export_instructions
from tow_tracker.io.export_png import export_scene_to_png
from tow_tracker.io.kml_import import import_kml
from tow_tracker.io.project_io import load_project, save_project
from tow_tracker.kinematics.envelope import build_envelope
from tow_tracker.kinematics.simulator import simulate
from tow_tracker.models.scene import SiteState
from tow_tracker.ui.canvas import SiteCanvas
from tow_tracker.ui.maneuver_panel import ManeuverPanel
from tow_tracker.ui.params_panel import VehicleParamsPanel
from tow_tracker.ui.waypoint_panel import WaypointPanel


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("Tow Tracker — 5th-Wheel Path Visualization")
        self.resize(1400, 900)

        self._state = SiteState()
        self._project_path: Path | None = None

        self._canvas = SiteCanvas()
        self.setCentralWidget(self._canvas)

        self._params_panel = VehicleParamsPanel()
        params_dock = QDockWidget("Vehicle Parameters", self)
        params_dock.setWidget(self._params_panel)
        self.addDockWidget(Qt.DockWidgetArea.LeftDockWidgetArea, params_dock)

        self._maneuver_panel = ManeuverPanel()
        maneuver_dock = QDockWidget("Maneuvers", self)
        maneuver_dock.setWidget(self._maneuver_panel)
        self.addDockWidget(Qt.DockWidgetArea.RightDockWidgetArea, maneuver_dock)

        self._build_toolbar()
        self._build_marker_panel()
        self.setStatusBar(QStatusBar())

        self._params_panel.params_changed.connect(self._sync_from_panels)
        self._maneuver_panel.maneuvers_changed.connect(self._sync_from_panels)
        self._canvas.marker_placed.connect(self._sync_from_panels)
        self._canvas.waypoints_changed.connect(self._on_waypoints_changed)

        self._canvas.set_state(self._state)
        self._waypoint_panel.set_show_rigs(self._state.show_waypoint_rigs)

    def _build_toolbar(self) -> None:
        tb = QToolBar("Main")
        self.addToolBar(tb)

        for label, slot in [
            ("Import KML", self._import_kml),
            ("Save Project", self._save_project),
            ("Load Project", self._load_project),
            ("Export PNG", self._export_png),
            ("Export Instructions", self._export_instructions),
        ]:
            btn = QPushButton(label)
            btn.clicked.connect(slot)
            tb.addWidget(btn)

    def _build_marker_panel(self) -> None:
        dock = QDockWidget("Markers", self)
        w = QWidget()
        layout = QVBoxLayout(w)

        self._waypoint_panel = WaypointPanel()
        layout.addWidget(self._waypoint_panel)

        for label, mode in [
            ("Place Entry (snap to polygon edge)", SiteCanvas.MODE_ENTRY),
            ("Place Exit (snap to polygon edge)", SiteCanvas.MODE_EXIT),
            ("Place Waypoint at end (click + drag)", SiteCanvas.MODE_WAYPOINT),
            ("Move Waypoint (drag body; Shift+drag = heading)", SiteCanvas.MODE_MOVE_WAYPOINT),
            ("Place Parking (front then rear)", SiteCanvas.MODE_PARK_FRONT),
            ("Pan / Navigate", SiteCanvas.MODE_PAN),
        ]:
            btn = QPushButton(label)
            btn.clicked.connect(lambda checked=False, m=mode: self._canvas.set_mode(m))
            layout.addWidget(btn)

        layout.addWidget(QLabel(
            "Insert After: select in list, click Insert, then click map.\n"
            "Rotate: use panel button, drag arrow tip, or Shift+drag.\n"
            "Delete/Backspace removes selected waypoint."
        ))
        layout.addStretch()
        dock.setWidget(w)
        self.addDockWidget(Qt.DockWidgetArea.LeftDockWidgetArea, dock)

        self._waypoint_panel.delete_requested.connect(self._delete_selected_waypoint)
        self._waypoint_panel.insert_after_requested.connect(self._insert_after_selected)
        self._waypoint_panel.rotate_mode_requested.connect(
            lambda: self._canvas.set_mode(SiteCanvas.MODE_ROTATE_WAYPOINT)
        )
        self._waypoint_panel.selection_changed.connect(self._on_waypoint_list_selection)
        self._waypoint_panel.drive_changed.connect(self._on_waypoint_drive_changed)
        self._waypoint_panel.show_rigs_toggled.connect(self._on_show_rigs_toggled)

    def _sync_from_panels(self) -> None:
        self._state.vehicle = self._params_panel.get_params()
        self._state.maneuvers = self._maneuver_panel.get_maneuvers()
        canvas_state = self._canvas.state()
        self._state.entry = canvas_state.entry
        self._state.exit = canvas_state.exit
        self._state.parking = canvas_state.parking
        self._state.initial_truck = canvas_state.initial_truck
        self._state.initial_trailer_heading = canvas_state.initial_trailer_heading
        self._state.waypoints = canvas_state.waypoints
        self._canvas.set_state(self._state)
        self._waypoint_panel.set_show_rigs(self._state.show_waypoint_rigs)
        self.statusBar().showMessage("Updated", 2000)

    def _on_waypoints_changed(self) -> None:
        """Sync waypoint edits without auto-calculating route."""
        canvas_state = self._canvas.state()
        self._state.waypoints = canvas_state.waypoints
        self._waypoint_panel.set_waypoints(self._state.waypoints)
        sel = self._canvas.selected_waypoint_index()
        if sel is not None:
            self._waypoint_panel.select_index(sel)
        self.statusBar().showMessage(
            f"{len(self._state.waypoints)} waypoint(s)",
            4000,
        )

    def _on_waypoint_list_selection(self, index: int) -> None:
        if index >= 0:
            self._canvas.select_waypoint(index)
            self._canvas.setFocus()

    def _on_waypoint_drive_changed(self, index: int, drive) -> None:
        if 0 <= index < len(self._state.waypoints):
            self._state.waypoints[index].drive = drive
            self._canvas.set_state(self._state)
            self._canvas.select_waypoint(index)
            self._waypoint_panel.set_waypoints(self._state.waypoints)
            self._waypoint_panel.select_index(index)
            tag = "reverse" if drive.value == "reverse" else "forward"
            self.statusBar().showMessage(f"{self._state.waypoints[index].label}: {tag}", 3000)

    def _on_show_rigs_toggled(self, enabled: bool) -> None:
        self._state.show_waypoint_rigs = enabled
        self._canvas.set_state(self._state)
        label = "on" if enabled else "off"
        self.statusBar().showMessage(f"Waypoint rig preview {label}", 3000)

    def _delete_selected_waypoint(self) -> None:
        self._canvas.setFocus()
        idx = self._waypoint_panel.selected_index()
        if idx < 0:
            idx = self._canvas.selected_waypoint_index()
        if idx is not None and idx >= 0:
            self._canvas.delete_waypoint_at(idx)
        elif self._state.waypoints:
            self._canvas.delete_waypoint_at(len(self._state.waypoints) - 1)
        self._on_waypoints_changed()

    def _insert_after_selected(self) -> None:
        idx = self._waypoint_panel.selected_index()
        if idx < 0:
            idx = len(self._state.waypoints) - 1
        self._canvas.set_insert_after_index(idx)
        self._canvas.set_mode(SiteCanvas.MODE_INSERT_WAYPOINT)
        after_label = "entry" if idx < 0 else f"W{idx + 1}"
        self.statusBar().showMessage(
            f"Click map to insert waypoint after {after_label}",
            6000,
        )

    def _import_kml(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "Import KML", "", "KML Files (*.kml);;All Files (*)"
        )
        if not path:
            return
        try:
            coords = import_kml(path)
            self._state.polygon_coords = coords
            self._canvas.set_state(self._state)
            self.statusBar().showMessage(f"Imported {len(coords)} polygon vertices", 5000)
        except Exception as e:
            QMessageBox.critical(self, "Import Error", str(e))

    def _save_project(self) -> None:
        path, _ = QFileDialog.getSaveFileName(
            self, "Save Project", "", "Tow Tracker Project (*.json)"
        )
        if not path:
            return
        if not path.endswith(".json"):
            path += ".json"
        self._sync_from_panels()
        save_project(self._state, path)
        self._project_path = Path(path)
        self.statusBar().showMessage(f"Saved {path}", 3000)

    def _load_project(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "Load Project", "", "Tow Tracker Project (*.json)"
        )
        if not path:
            return
        try:
            self._state = load_project(path)
            self._params_panel.set_params(self._state.vehicle)
            self._maneuver_panel.set_maneuvers(self._state.maneuvers)
            self._canvas.set_state(self._state)
            self._waypoint_panel.set_waypoints(self._state.waypoints)
            self._waypoint_panel.set_show_rigs(self._state.show_waypoint_rigs)
            self._project_path = Path(path)
            self.statusBar().showMessage(f"Loaded {path}", 3000)
        except Exception as e:
            QMessageBox.critical(self, "Load Error", str(e))

    def _get_envelope(self):
        initial = self._state.initial_truck
        if initial is None and self._state.entry:
            initial = self._state.entry.pose
        if not initial or not self._state.maneuvers:
            return None
        result = simulate(
            self._state.vehicle,
            self._state.maneuvers,
            initial,
            self._state.initial_trailer_heading,
        )
        return build_envelope(result, self._state.vehicle)

    def _export_png(self) -> None:
        self._sync_from_panels()
        path, _ = QFileDialog.getSaveFileName(
            self, "Export PNG", "site_plan.png", "PNG Images (*.png)"
        )
        if not path:
            return
        if not path.endswith(".png"):
            path += ".png"
        export_scene_to_png(self._canvas.scene(), path)
        self.statusBar().showMessage(f"Exported {path}", 3000)

    def _export_instructions(self) -> None:
        self._sync_from_panels()
        path, _ = QFileDialog.getSaveFileName(
            self, "Export Instructions", "operator_instructions.txt",
            "Text Files (*.txt);;Markdown (*.md)"
        )
        if not path:
            return
        envelope = self._get_envelope()
        export_instructions(self._state, path, envelope)
        json_path = str(Path(path).with_suffix(".json"))
        save_project(self._state, json_path)
        self.statusBar().showMessage(f"Exported {path} and {json_path}", 5000)
