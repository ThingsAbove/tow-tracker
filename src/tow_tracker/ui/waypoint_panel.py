"""Waypoint list: select, delete, insert-after, forward/reverse."""

from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from tow_tracker.models.maneuver import DriveDirection
from tow_tracker.models.scene import WaypointMarker


class WaypointPanel(QWidget):
    """Manage ordered waypoints."""

    delete_requested = Signal()
    insert_after_requested = Signal()
    selection_changed = Signal(int)
    rotate_mode_requested = Signal()
    drive_changed = Signal(int, DriveDirection)
    show_rigs_toggled = Signal(bool)

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self._waypoints: list[WaypointMarker] = []
        self._list = QListWidget()
        self._list.currentRowChanged.connect(self._on_row_changed)

        delete_btn = QPushButton("Delete Selected")
        delete_btn.clicked.connect(self.delete_requested.emit)
        insert_btn = QPushButton("Insert After Selected")
        insert_btn.clicked.connect(self.insert_after_requested.emit)
        rotate_btn = QPushButton("Rotate Heading (drag arrow)")
        rotate_btn.clicked.connect(self.rotate_mode_requested.emit)

        self._fwd_btn = QPushButton("Forward")
        self._fwd_btn.setCheckable(True)
        self._rev_btn = QPushButton("Reverse")
        self._rev_btn.setCheckable(True)
        self._drive_group = QButtonGroup(self)
        self._drive_group.setExclusive(True)
        self._drive_group.addButton(self._fwd_btn)
        self._drive_group.addButton(self._rev_btn)
        self._fwd_btn.clicked.connect(lambda: self._emit_drive(DriveDirection.FORWARD))
        self._rev_btn.clicked.connect(lambda: self._emit_drive(DriveDirection.REVERSE))

        self._show_rigs = QCheckBox("Show truck + trailer at waypoints")
        self._show_rigs.toggled.connect(self.show_rigs_toggled.emit)

        row = QHBoxLayout()
        row.addWidget(delete_btn)
        row.addWidget(insert_btn)

        drive_row = QHBoxLayout()
        drive_row.addWidget(QLabel("Drive to waypoint:"))
        drive_row.addWidget(self._fwd_btn)
        drive_row.addWidget(self._rev_btn)

        layout = QVBoxLayout(self)
        layout.addWidget(QLabel("Waypoints (in route order)"))
        layout.addWidget(self._list)
        layout.addLayout(row)
        layout.addLayout(drive_row)
        layout.addWidget(self._show_rigs)
        layout.addWidget(rotate_btn)
        layout.addWidget(
            QLabel(
                "Set Forward or Reverse for each waypoint.\n"
                "Enable rig preview to see truck/trailer outlines\n"
                "at each waypoint (no path lines).\n"
                "Move: drag waypoint body.\n"
                "Rotate: use button above, or Shift+drag in Move mode."
            )
        )

    def _emit_drive(self, drive: DriveDirection) -> None:
        row = self._list.currentRow()
        if 0 <= row < len(self._waypoints):
            self.drive_changed.emit(row, drive)

    def _on_row_changed(self, row: int) -> None:
        self._sync_drive_buttons()
        self.selection_changed.emit(row)

    def _sync_drive_buttons(self) -> None:
        row = self._list.currentRow()
        has = 0 <= row < len(self._waypoints)
        self._fwd_btn.setEnabled(has)
        self._rev_btn.setEnabled(has)
        if not has:
            self._fwd_btn.setChecked(False)
            self._rev_btn.setChecked(False)
            return
        if self._waypoints[row].drive == DriveDirection.REVERSE:
            self._rev_btn.setChecked(True)
        else:
            self._fwd_btn.setChecked(True)

    def _label_for(self, wp: WaypointMarker) -> str:
        tag = "rev" if wp.drive == DriveDirection.REVERSE else "fwd"
        return f"{wp.label or 'W?'} ({tag})"

    def set_waypoints(self, waypoints: list[WaypointMarker]) -> None:
        self._waypoints = waypoints
        row = self._list.currentRow()
        self._list.blockSignals(True)
        self._list.clear()
        for wp in waypoints:
            self._list.addItem(self._label_for(wp))
        self._list.blockSignals(False)
        if 0 <= row < self._list.count():
            self._list.setCurrentRow(row)
        self._sync_drive_buttons()

    def selected_index(self) -> int:
        return self._list.currentRow()

    def select_index(self, index: int) -> None:
        if 0 <= index < self._list.count():
            self._list.setCurrentRow(index)
        elif index < 0:
            self._list.clearSelection()
        self._sync_drive_buttons()

    def set_show_rigs(self, enabled: bool) -> None:
        self._show_rigs.blockSignals(True)
        self._show_rigs.setChecked(enabled)
        self._show_rigs.blockSignals(False)
