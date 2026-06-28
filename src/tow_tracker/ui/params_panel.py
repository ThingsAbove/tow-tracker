"""Vehicle parameters input panel."""

from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QDoubleSpinBox,
    QFormLayout,
    QGroupBox,
    QLabel,
    QPushButton,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

from tow_tracker.models.vehicle import VehicleParams


class VehicleParamsPanel(QWidget):
    params_changed = Signal()

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self._fields: dict[str, QDoubleSpinBox] = {}
        self._build_ui()

    def _spin(self, name: str, label: str, default: float, max_val: float = 200.0) -> QDoubleSpinBox:
        spin = QDoubleSpinBox()
        spin.setRange(0.1, max_val)
        spin.setDecimals(1)
        spin.setSingleStep(0.5)
        spin.setSuffix(" ft")
        spin.setValue(default)
        spin.valueChanged.connect(self._emit)
        self._fields[name] = spin
        return spin

    def _build_ui(self) -> None:
        layout = QVBoxLayout(self)

        required = QGroupBox("Vehicle (required)")
        form = QFormLayout(required)
        form.addRow("Min turning radius", self._spin("min_turning_radius", "", 25.0))
        form.addRow("Wheelbase (truck L1)", self._spin("wheelbase", "", 12.0))
        form.addRow("RV length (pin to bumper)", self._spin("rv_length", "", 36.0))
        form.addRow("Pinbox → trailer axle (L2)", self._spin("pin_to_rear_axle", "", 4.0))
        form.addRow("Rear axle spacing", self._spin("rear_axle_spacing", "", 4.5))
        layout.addWidget(required)

        advanced = QGroupBox("Advanced clearance")
        adv_form = QFormLayout(advanced)
        adv_form.addRow("Truck width", self._spin("truck_width", "", 8.0, 20))
        adv_form.addRow("Truck length", self._spin("truck_length", "", 22.0))
        adv_form.addRow("RV width", self._spin("rv_width", "", 8.0, 20))
        adv_form.addRow("Mirror overhang", self._spin("mirror_overhang", "", 0.5, 5))
        adv_form.addRow("Front overhang", self._spin("front_overhang", "", 4.0))
        layout.addWidget(advanced)

        self._steer_label = QLabel()
        layout.addWidget(self._steer_label)
        layout.addStretch()

    def _emit(self) -> None:
        self._update_steer_label()
        self.params_changed.emit()

    def _update_steer_label(self) -> None:
        p = self.get_params()
        self._steer_label.setText(
            f"Max steer: {p.max_steer_degrees:.1f}° (full lock)"
        )

    def get_params(self) -> VehicleParams:
        return VehicleParams(**{k: w.value() for k, w in self._fields.items()})

    def set_params(self, params: VehicleParams) -> None:
        for k, w in self._fields.items():
            if hasattr(params, k):
                w.blockSignals(True)
                w.setValue(getattr(params, k))
                w.blockSignals(False)
        self._update_steer_label()
