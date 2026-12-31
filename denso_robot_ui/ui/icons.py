"""Line icons for buttons without text (Plotter tab, Workspace; user, 2026-12-31), drawn in the
palette's text colour, paler when the button is disabled. The button's text goes to its tooltip and
accessible name."""
from __future__ import annotations

from PySide6.QtCore import QByteArray, QSize, Qt
from PySide6.QtGui import QIcon, QPainter, QPalette, QPixmap
from PySide6.QtSvg import QSvgRenderer
from PySide6.QtWidgets import QApplication, QToolButton

SIZE = 20
# Paths in a 24 × 24 box, stroked 1.8 wide.
PATHS = {
    "add": "M4 3h9l5 5v4 M13 3v5h5 M4 3v18h8 M18 15v7 M14.5 18.5h7",
    "delete": "M4 6h16 M9 6V3h6v3 M6 6l1 15h10l1-15 M10 10v7 M14 10v7",
    "up": "M12 20V5 M6 11l6-6 6 6",
    "down": "M12 4v15 M6 13l6 6 6-6",
    "edit_text": "M3 5V3h11v2 M8.5 3v13 M6.5 16h4 M13 20l1-4 6-6 3 3-6 6z",
    "open": "M3 19V5h6l2 3h8v3 M3 19l3-8h16l-3 8z",
    "save": "M4 4h13l3 3v13H4z M8 4v5h7V4 M7 20v-7h10v7",
}


def line_icon(name):
    palette = QApplication.palette()
    icon = QIcon()
    for mode, group in ((QIcon.Normal, QPalette.Active), (QIcon.Disabled, QPalette.Disabled)):
        colour = palette.color(group, QPalette.ButtonText)
        opacity = 1.0 if mode == QIcon.Normal else 0.45
        svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path d="{PATHS[name]}" fill="none" '
               f'stroke="{colour.name()}" stroke-opacity="{opacity}" stroke-width="1.8" stroke-linecap="round" '
               'stroke-linejoin="round"/></svg>')
        renderer = QSvgRenderer(QByteArray(svg.encode()))
        for scale in (1, 2):  # Sharp on a high-resolution screen too.
            pixmap = QPixmap(SIZE * scale, SIZE * scale)
            pixmap.fill(Qt.transparent)
            painter = QPainter(pixmap)
            renderer.render(painter)
            painter.end()
            pixmap.setDevicePixelRatio(scale)
            icon.addPixmap(pixmap, mode)
    return icon


def icon_button(name, text, tooltip=""):
    """A button that shows only its icon; `text` is in its tooltip and accessible name."""
    button = QToolButton()
    button.setIcon(line_icon(name))
    button.setIconSize(QSize(SIZE, SIZE))
    button.setFixedSize(SIZE + 12, SIZE + 10)
    button.setAccessibleName(text)
    button.setToolTip(f"{text}. {tooltip}" if tooltip else text)
    return button
