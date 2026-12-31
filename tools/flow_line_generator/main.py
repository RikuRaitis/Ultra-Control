"""Starts the flow line generator: `py -3 tools/flow_line_generator/main.py [file.svg]`."""
from __future__ import annotations

from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from PySide6.QtWidgets import QApplication

from flow_line_generator.window import Window


def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    window = Window()
    window.show()
    if len(app.arguments()) > 1:
        window.open_file(app.arguments()[1])
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
