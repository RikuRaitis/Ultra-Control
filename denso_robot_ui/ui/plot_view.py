"""Floating top view of the plot: the drawing, the planned pen moves and, while plotting,
the pen tip's actual track from the robot's feedback. No robot is drawn; the camera looks
straight down with a narrow lens, so the view is close to a 2D plan of the paper."""
from __future__ import annotations

import math

import numpy as np
import pyqtgraph.opengl as gl
from PySide6.QtCore import Qt
from PySide6.QtGui import QVector3D
from PySide6.QtWidgets import QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

from .robot_view import (ACTUAL_TRAIL_COLOR, DRAWING_COLOR, DRAWING_OUTLINE_COLOR, JOIN_COLOR, MOVE_COLORS,
                         PEN_DOWN_COLOR, PEN_UP_COLOR, SIM_TRAIL_COLOR, STOP_COLOR, TRACK_UP_COLOR, RobotView)

FOV_DEG = 8.0        # Narrow lens: nearly an orthographic top view.
FIT_MARGIN = 1.15    # The paper area plus this much around it fills the view.
LINE_LAYERS = {      # Key -> colour, width, GL mode (the main view's plotter layers shown here).
    "outline": (DRAWING_OUTLINE_COLOR, 1, "line_strip"),
    "drawing": (DRAWING_COLOR, 1, "lines"),
    "track_up": (TRACK_UP_COLOR, 1, "lines"),
    "sim_trail": (SIM_TRAIL_COLOR, 3, "lines"),
    "track_moves": ((1.0, 0.8, 0.0, 1.0), 2, "lines"),
    "actual_trail": (ACTUAL_TRAIL_COLOR, 2, "line_strip"),
}
POINT_LAYERS = {"pen_down": (PEN_DOWN_COLOR, 8), "pen_up": (PEN_UP_COLOR, 8), "stops": (STOP_COLOR, 5),
                "joins": (JOIN_COLOR, 4), "sim_pen": ((1.0, 1.0, 1.0, 1.0), 10)}
LEGEND = ('<span style="color:#8cff73">■</span> drawing &nbsp; '
          '<span style="color:#ffcc00">■</span><span style="color:#ff33d9">■</span>'
          '<span style="color:#00b3ff">■</span> planned moves (L / C / S) &nbsp; '
          '<span style="color:#ff8c1a">■</span> actual pen tip (live feedback while plotting) &nbsp; '
          'robot X up, Y left')


class TopViewWidget(gl.GLViewWidget):
    """Always looks straight down: dragging (any button) pans, the wheel zooms."""

    def mousePressEvent(self, event):
        self._last = event.position()
        event.accept()

    def mouseMoveEvent(self, event):
        last = getattr(self, "_last", None)
        self._last = event.position()
        if last is None or not event.buttons():
            return
        delta = self._last - last
        self.pan(delta.x(), delta.y(), 0, relative="view")  # Pixels; the paper follows the mouse.
        event.accept()

    def mouseReleaseEvent(self, event):
        self._last = None
        event.accept()


class PlotTopView(QWidget):
    """Mirrors the main view's plotter layers (RobotView.add_plotter_mirror)."""

    def __init__(self, parent=None):
        super().__init__(parent, Qt.Window)
        self.setWindowTitle("Plot top view")
        self.resize(720, 560)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        self.view = TopViewWidget()
        self.view.setBackgroundColor((24, 26, 29))
        layout.addWidget(self.view, 1)
        bottom = QHBoxLayout()
        legend = QLabel(LEGEND); legend.setWordWrap(True)
        self.fit_button = QPushButton("Fit to paper")
        self.fit_button.clicked.connect(self.fit)
        bottom.addWidget(legend, 1); bottom.addWidget(self.fit_button)
        layout.addLayout(bottom)
        grid = gl.GLGridItem()
        grid.setSize(1.2, 1.2)
        grid.setSpacing(0.01, 0.01)
        self.view.addItem(grid)
        self.items = {}
        for key, (color, width, mode) in LINE_LAYERS.items():
            item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=color, width=width, mode=mode,
                                     glOptions="additive")
            self.items[key] = item
        for key, (color, size) in POINT_LAYERS.items():
            self.items[key] = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), color=color, size=size, pxMode=True,
                                                   glOptions="additive")
        for depth, item in enumerate(self.items.values()):
            item.setDepthValue(3 + depth)
            item.setVisible(False)
            self.view.addItem(item)
        self._outline = None
        self.view.opts.update(fov=FOV_DEG, elevation=90.0, azimuth=-90.0, distance=2.0,
                              center=QVector3D(0.3, 0.0, 0.0))

    # ----- Mirror interface (same calls as RobotView) -----
    def set_plotter_layer(self, key, data_mm):
        item = self.items.get(key)
        if item is None:
            return
        if data_mm is None or len(data_mm) == 0:
            item.setVisible(False)
            return
        if key in ("drawing", "track_up", "sim_trail"):
            positions = RobotView._line_pairs(data_mm)
        else:
            positions = np.asarray(data_mm, dtype=float).reshape(-1, 3) / 1000.0
        if positions is None or not len(positions):
            item.setVisible(False)
            return
        item.setData(pos=positions)
        item.setVisible(True)
        if key == "outline":
            first = self._outline is None
            self._outline = positions
            if first:
                self.fit()

    def set_plotter_moves(self, runs_mm):
        item = self.items["track_moves"]
        positions, colors, counts = [], [], {}
        for path, polyline in runs_mm:
            pairs = RobotView._line_pairs([polyline])
            if pairs is None:
                continue
            shade = MOVE_COLORS.get(path, MOVE_COLORS["linear"])[counts.get(path, 0) % 2]
            counts[path] = counts.get(path, 0) + 1
            positions.append(pairs)
            colors.append(np.tile(shade, (len(pairs), 1)))
        if not positions:
            item.setVisible(False)
            return
        item.setData(pos=np.vstack(positions), color=np.vstack(colors))
        item.setVisible(True)

    def clear_plotter_layers(self, *keys):
        for key in keys or self.items:
            if key in self.items:
                self.items[key].setVisible(False)

    # ----- Camera -----
    def fit(self):
        """Look straight down at the paper area (the drawing outline) and fill the view with it."""
        if self._outline is None:
            return
        low, high = self._outline.min(axis=0), self._outline.max(axis=0)
        centre = (low + high) / 2
        aspect = max(self.view.width(), 1) / max(self.view.height(), 1)
        # Robot X runs up the screen and Y across; the lens angle is horizontal.
        across, up = high[1] - low[1], high[0] - low[0]
        width = max(across, up * aspect) * FIT_MARGIN
        distance = max(width, 0.01) / (2 * math.tan(math.radians(FOV_DEG) / 2))
        self.view.opts.update(center=QVector3D(*centre), distance=distance, elevation=90.0, azimuth=180.0,
                              fov=FOV_DEG)
        self.view.update()
