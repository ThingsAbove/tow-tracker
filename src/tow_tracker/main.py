"""Application entry point."""

from __future__ import annotations

import sys

from PySide6.QtWidgets import QApplication

from tow_tracker.ui.main_window import MainWindow


def main() -> None:
    app = QApplication(sys.argv)
    app.setApplicationName("Tow Tracker")
    window = MainWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
