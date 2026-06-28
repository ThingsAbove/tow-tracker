"""Maneuver list editor panel."""

from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QHBoxLayout,
    QHeaderView,
    QPushButton,
    QTableWidget,
    QVBoxLayout,
    QWidget,
)

from tow_tracker.models.maneuver import DriveDirection, ManeuverSegment, SteerDirection


class ManeuverPanel(QWidget):
    maneuvers_changed = Signal()

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self._table = QTableWidget(0, 4)
        self._table.setHorizontalHeaderLabels(["Direction", "Steer", "Distance (ft)", "Stop"])
        self._table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self._table.cellChanged.connect(self._on_cell_changed)
        self._updating = False

        add_btn = QPushButton("Add Segment")
        add_btn.clicked.connect(self._add_row)
        remove_btn = QPushButton("Remove Selected")
        remove_btn.clicked.connect(self._remove_row)

        btn_row = QHBoxLayout()
        btn_row.addWidget(add_btn)
        btn_row.addWidget(remove_btn)

        layout = QVBoxLayout(self)
        layout.addLayout(btn_row)
        layout.addWidget(self._table)

    def _add_row(self, seg: ManeuverSegment | None = None) -> None:
        seg = seg or ManeuverSegment()
        row = self._table.rowCount()
        self._updating = True
        self._table.insertRow(row)
        self._set_row(row, seg)
        self._updating = False
        self.maneuvers_changed.emit()

    def _remove_row(self) -> None:
        row = self._table.currentRow()
        if row >= 0:
            self._table.removeRow(row)
            self.maneuvers_changed.emit()

    def _set_row(self, row: int, seg: ManeuverSegment) -> None:
        dir_combo = QComboBox()
        dir_combo.addItems([d.value for d in DriveDirection])
        dir_combo.setCurrentText(seg.direction.value)
        dir_combo.currentTextChanged.connect(lambda _: self._emit_if_not_updating())

        steer_combo = QComboBox()
        steer_combo.addItems([s.value for s in SteerDirection])
        steer_combo.setCurrentText(seg.steer.value)
        steer_combo.currentTextChanged.connect(lambda _: self._emit_if_not_updating())

        dist = QDoubleSpinBox()
        dist.setRange(0.5, 500)
        dist.setDecimals(1)
        dist.setValue(seg.distance_ft)
        dist.valueChanged.connect(lambda _: self._emit_if_not_updating())

        from PySide6.QtWidgets import QCheckBox

        stop = QCheckBox()
        stop.setChecked(seg.stop_at_end)
        stop.stateChanged.connect(lambda _: self._emit_if_not_updating())

        self._table.setCellWidget(row, 0, dir_combo)
        self._table.setCellWidget(row, 1, steer_combo)
        self._table.setCellWidget(row, 2, dist)
        self._table.setCellWidget(row, 3, stop)

    def _emit_if_not_updating(self) -> None:
        if not self._updating:
            self.maneuvers_changed.emit()

    def _on_cell_changed(self, row: int, col: int) -> None:
        self._emit_if_not_updating()

    def get_maneuvers(self) -> list[ManeuverSegment]:
        maneuvers = []
        for row in range(self._table.rowCount()):
            dir_w = self._table.cellWidget(row, 0)
            steer_w = self._table.cellWidget(row, 1)
            dist_w = self._table.cellWidget(row, 2)
            stop_w = self._table.cellWidget(row, 3)
            if not all([dir_w, steer_w, dist_w, stop_w]):
                continue
            maneuvers.append(
                ManeuverSegment(
                    direction=DriveDirection(dir_w.currentText()),
                    steer=SteerDirection(steer_w.currentText()),
                    distance_ft=dist_w.value(),
                    stop_at_end=stop_w.isChecked(),
                )
            )
        return maneuvers

    def set_maneuvers(self, maneuvers: list[ManeuverSegment]) -> None:
        self._updating = True
        self._table.setRowCount(0)
        for seg in maneuvers:
            row = self._table.rowCount()
            self._table.insertRow(row)
            self._set_row(row, seg)
        self._updating = False
