"""Export canvas to PNG."""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import QRectF, Qt
from PySide6.QtGui import QImage, QPainter


def export_scene_to_png(scene, path: str | Path, scale: float = 2.0) -> None:
    path = Path(path)
    rect = scene.itemsBoundingRect().adjusted(-20, -20, 20, 20)
    if rect.isEmpty():
        rect = QRectF(0, 0, 800, 600)

    w = int(rect.width() * scale)
    h = int(rect.height() * scale)
    image = QImage(w, h, QImage.Format.Format_ARGB32)
    image.fill(Qt.GlobalColor.white)

    painter = QPainter(image)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    scene.render(painter, target=QRectF(0, 0, w, h), source=rect)
    painter.end()
    image.save(str(path))
