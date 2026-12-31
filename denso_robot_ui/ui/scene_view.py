"""The 3D / 2D scene widget of the robot view (camera, scale bar, compass, flat markers) and
its layer types. RobotView (robot_view.py) fills it with the robot and the plotter layers."""
from __future__ import annotations

import math

import numpy as np
import pyqtgraph.opengl as gl
from pyqtgraph.opengl.GLGraphicsItem import GLGraphicsItem
from OpenGL.GL import GL_DEPTH_COMPONENT, GL_FLOAT, GL_SAMPLES, GL_VIEWPORT, glGetIntegerv, glReadPixels
from PySide6.QtCore import Qt, QPointF, QRectF
from PySide6.QtGui import QVector3D, QColor, QFont, QPainter, QPen

from .view_panel import marker_path, _draw_marker_path

# 2D mode: a narrow lens looking straight down is close to a flat plan of the paper.
TOP_FOV_DEG = 8.0
TOP_FIT_MARGIN = 1.15                     # The paper outline plus this much around it fills the view.
TOP_MIN_DISTANCE = 0.01 / (2 * math.tan(math.radians(TOP_FOV_DEG) / 2))  # About a 1 cm wide view.
TOP_MAX_DISTANCE = 3.0 / (2 * math.tan(math.radians(TOP_FOV_DEG) / 2))   # About a 3 m wide view.
DEFAULT_FOV_DEG = 60.0
TOP_ROTATE_DEG_PER_PX = 0.4   # 2D right-drag: turn per pixel of horizontal movement.
TOP_SNAP_DEG = 15.0           # 2D right-drag with Ctrl: turn in steps from the fitted angle.
BEHIND_M = 0.003  # X-ray off: a marker is hidden when the robot is this much nearer than it.
CLICK_PX = 4  # A press and release this close (pixels) is a click, not a drag.
OVERLAY_MARGIN = 12  # The 3D / 2D switch and the 2D compass: top right, this far from the edges.
COMPASS_SIZE, COMPASS_TOP = 44, 62  # 2D: robot X arrow under the 3D / 2D switch (click: refit).


class ScaledGLViewWidget(gl.GLViewWidget):
    """A perspective view with a centimetre reference at the camera centre depth.

    With Shift held, mouse events go to `shift_handler(kind, event)` (kind: press,
    move, release, wheel) instead of the camera, if a handler is set. A left click without
    Shift that does not move (CLICK_PX) also goes to `click_handler(event)` (selecting a
    workspace object), after the camera had the press; keys go to `key_handler(event)`
    first (Del, Ctrl+Z, Esc), which returns True when it used the key.

    With `top_down` set (2D mode), the camera keeps looking straight down: dragging
    with the left or middle button pans so the plane at the view centre follows the
    mouse, dragging with the right button turns the view around the pressed point
    (Ctrl: in TOP_SNAP_DEG steps from `top_base_azimuth`), and the wheel zooms towards
    the cursor. A compass shows which way robot X points; clicking it calls
    `compass_clicked`.
    """
    shift_handler = None
    click_handler = None
    key_handler = None
    show_scale = True  # The scale panel in the lower left corner.
    marker_layers = ()  # MarkerLayer objects painted over the scene.
    xray = True  # Off: markers with `behind` True and names are hidden where the robot covers them.
    robot_depth = None  # X-ray off: the depth picture of the robots alone (RobotDepth), top row first.
    top_down = False
    top_base_azimuth = 180.0
    top_right_widget = None  # Kept in the top-right corner (the 3D / 2D switch).

    def compass_rect(self):
        return QRectF(self.width() - OVERLAY_MARGIN - COMPASS_SIZE, COMPASS_TOP, COMPASS_SIZE, COMPASS_SIZE)

    def place_top_right(self):
        if self.top_right_widget is not None:
            self.top_right_widget.move(max(0, self.width() - self.top_right_widget.width() - OVERLAY_MARGIN),
                                       OVERLAY_MARGIN)

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        self.place_top_right()
    compass_clicked = None

    def _shift(self, ev):
        return self.shift_handler is not None and bool(ev.modifiers() & Qt.ShiftModifier)

    def mousePressEvent(self, ev):
        self._click_from = ev.position() if ev.button() == Qt.LeftButton and not self._shift(ev) else None
        self._handling = self._shift(ev)
        if self._handling and self.shift_handler("press", ev):
            return
        self._handling = False
        if self.top_down:
            self._pan_from = ev.position()
            self._rotating = None
            if self.compass_rect().contains(ev.position()) and self.compass_clicked is not None:
                self._pan_from = None
                self.compass_clicked()
            elif ev.button() == Qt.RightButton:
                pivot = self.plane_hit(ev.position().x(), ev.position().y())
                if pivot is not None:
                    self._rotating = {"pivot": pivot, "pixel": ev.position(), "azimuth": self.opts["azimuth"]}
            ev.accept()
            return
        super().mousePressEvent(ev)

    def mouseMoveEvent(self, ev):
        if getattr(self, "_handling", False):
            self.shift_handler("move", ev)
            return
        if self.top_down:
            last, self._pan_from = getattr(self, "_pan_from", None), ev.position()
            rotating = getattr(self, "_rotating", None)
            if rotating is not None and last is not None:
                turn = (ev.position().x() - rotating["pixel"].x()) * TOP_ROTATE_DEG_PER_PX
                self.turn_to(rotating["azimuth"] + turn, rotating["pivot"], rotating["pixel"],
                             snap=bool(ev.modifiers() & Qt.ControlModifier))
            elif last is not None and ev.buttons():
                start, now = self.plane_hit(last.x(), last.y()), self.plane_hit(ev.position().x(), ev.position().y())
                if start is not None and now is not None:
                    self.opts["center"] += QVector3D(*(start - now))
                    self.update()
            ev.accept()
            return
        super().mouseMoveEvent(ev)

    def _clicked(self, ev):
        """A left click that did not move: to click_handler."""
        start, self._click_from = getattr(self, "_click_from", None), None
        if start is None or self.click_handler is None or ev.button() != Qt.LeftButton:
            return
        if (ev.position() - start).manhattanLength() <= CLICK_PX:
            self.click_handler(ev)

    def mouseReleaseEvent(self, ev):
        self._clicked(ev)
        if getattr(self, "_handling", False):
            self._handling = False
            self.shift_handler("release", ev)
            return
        if self.top_down:
            self._pan_from = self._rotating = None
            ev.accept()
            return
        super().mouseReleaseEvent(ev)

    def wheelEvent(self, ev):
        if self._shift(ev) and self.shift_handler("wheel", ev):
            return
        if self.top_down:
            delta = ev.angleDelta().y() or ev.angleDelta().x()
            self.zoom_at(ev.position().x(), ev.position().y(), 0.999 ** delta)
            ev.accept()
            return
        super().wheelEvent(ev)

    def keyPressEvent(self, ev):
        if self.key_handler is not None and self.key_handler(ev):
            ev.accept()
            return
        if self.top_down:  # The arrow keys would orbit the camera away from straight down.
            ev.ignore()
            return
        super().keyPressEvent(ev)

    def plane_hit(self, x, y):
        """World point (m) under widget pixel (x, y) on the horizontal plane through the view centre."""
        origin, direction = self.ray(x, y)
        if abs(direction[2]) < 1e-9:
            return None
        return origin + direction * ((self.opts["center"].z() - origin[2]) / direction[2])

    def zoom_at(self, x, y, factor):
        """Scale the camera distance by `factor` (within the 2D limits), keeping the point under (x, y) still."""
        distance = self.opts["distance"]
        factor = min(max(distance * factor, TOP_MIN_DISTANCE), TOP_MAX_DISTANCE) / distance
        hit = self.plane_hit(x, y)
        self.opts["distance"] = distance * factor
        if hit is not None:
            centre = np.array([self.opts["center"].x(), self.opts["center"].y(), self.opts["center"].z()])
            self.opts["center"] = QVector3D(*(hit + (centre - hit) * factor))
        self.update()

    def turn_to(self, azimuth, pivot, pixel, snap=False):
        """Turn the top-down view to `azimuth` (degrees), keeping world point `pivot` at widget `pixel`."""
        if snap:
            base = self.top_base_azimuth
            azimuth = base + round((azimuth - base) / TOP_SNAP_DEG) * TOP_SNAP_DEG
        self.opts["azimuth"] = azimuth
        now = self.plane_hit(pixel.x(), pixel.y())
        if now is not None:
            self.opts["center"] += QVector3D(*(np.asarray(pivot) - now))
        self.update()

    def screen_point(self, world):
        """Widget pixel (x, y) of world point `world` (m)."""
        w, h = max(1, self.width()), max(1, self.height())
        viewport = (0, 0, w, h)
        ndc = (self.projectionMatrix(viewport, viewport) * self.viewMatrix()).map(QVector3D(*world))
        return QPointF((ndc.x() + 1.0) / 2.0 * w, (1.0 - ndc.y()) / 2.0 * h)

    def x_arrow_angle(self):
        """Screen angle (degrees, counter-clockwise from right) in which robot +X points."""
        c = self.opts["center"]
        centre = np.array([c.x(), c.y(), c.z()])
        a, b = self.screen_point(centre), self.screen_point(centre + [self.opts["distance"] * 0.01, 0.0, 0.0])
        return math.degrees(math.atan2(-(b.y() - a.y()), b.x() - a.x()))

    def _paint_compass(self, painter):
        rect = self.compass_rect()
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor(40, 43, 47, 220))
        painter.drawRoundedRect(rect, 8, 8)
        painter.save()
        painter.translate(rect.center())
        painter.rotate(-self.x_arrow_angle())  # Qt turns clockwise; the arrow is drawn pointing right.
        painter.setPen(QPen(QColor(255, 80, 80), 2.5))
        painter.drawLine(QPointF(-12, 0), QPointF(10, 0))
        painter.setBrush(QColor(255, 80, 80))
        painter.setPen(Qt.NoPen)
        painter.drawPolygon([QPointF(15, 0), QPointF(7, -5), QPointF(7, 5)])
        painter.restore()
        painter.setPen(QColor(235, 240, 245))
        painter.setFont(QFont("Segoe UI", 8, QFont.Bold))
        painter.drawText(QRectF(rect.left() + 2, rect.top() + 1, 14, 14), Qt.AlignCenter, "X")

    def ray(self, x, y):
        """World-space (origin, unit direction) in metres through widget pixel (x, y)."""
        w, h = max(1, self.width()), max(1, self.height())
        viewport = (0, 0, w, h)
        matrix = self.projectionMatrix(viewport, viewport) * self.viewMatrix()
        inverse = np.array(matrix.inverted()[0].data(), dtype=float).reshape(4, 4).T
        ndc = np.array([2.0 * x / w - 1.0, 1.0 - 2.0 * y / h])
        near = inverse @ np.array([*ndc, -1.0, 1.0])
        far = inverse @ np.array([*ndc, 1.0, 1.0])
        near, far = near[:3] / near[3], far[:3] / far[3]
        return near, (far - near) / np.linalg.norm(far - near)

    def scale_bar(self):
        cm_per_pixel = self.pixelSize(self.opts["center"]) * 100.0
        available = min(160.0, self.width() - 64.0)
        if available <= 0 or not math.isfinite(cm_per_pixel) or cm_per_pixel <= 0:
            return None
        maximum_cm = available * cm_per_pixel
        magnitude = 10.0 ** math.floor(math.log10(maximum_cm))
        length_cm = max(step * magnitude for step in (1, 2, 5)
                        if step * magnitude <= maximum_cm)
        return length_cm, length_cm / cm_per_pixel

    def add_marker_layer(self, layer):
        self.marker_layers = (*self.marker_layers, layer)
        layer.widget = self

    def behind_robot(self, pos):
        """For each of the (N, 3) points (metres), whether the robot covers it; none with X-ray on."""
        pos = np.asarray(pos, dtype=float).reshape(-1, 3)
        hidden = np.zeros(len(pos), bool)
        depth = self.robot_depth
        if self.xray or depth is None or not len(pos):
            return hidden
        camera = np.array(self.cameraPosition(), dtype=float)
        away = camera - pos
        nearer = pos + away * (BEHIND_M / np.maximum(np.linalg.norm(away, axis=1), 1e-9))[:, None]
        viewport = (0, 0, max(1, self.width()), max(1, self.height()))
        matrix = np.array((self.projectionMatrix(viewport, viewport) * self.viewMatrix()).data(),
                          dtype=float).reshape(4, 4).T
        clip = np.c_[nearer, np.ones(len(pos))] @ matrix.T
        ahead = clip[:, 3] > 1e-9
        ndc = clip[:, :3] / np.where(ahead, clip[:, 3], 1.0)[:, None]
        rows, columns = depth.shape
        inside = ahead & (np.abs(ndc[:, 0]) < 1.0) & (np.abs(ndc[:, 1]) < 1.0)
        column = ((ndc[inside, 0] + 1.0) / 2.0 * columns).astype(int).clip(0, columns - 1)
        row = ((1.0 - ndc[inside, 1]) / 2.0 * rows).astype(int).clip(0, rows - 1)
        hidden[inside] = depth[row, column] < (ndc[inside, 2] + 1.0) / 2.0
        return hidden

    def _paint_markers(self, painter):
        """Markers as flat shapes over the scene (any shape), on top of everything except, with X-ray
        off, where the robot covers one."""
        layers = [layer for layer in self.marker_layers if layer.visible() and len(layer.pos)]
        if not layers:
            return
        w, h = max(1, self.width()), max(1, self.height())
        viewport = (0, 0, w, h)
        matrix = np.array((self.projectionMatrix(viewport, viewport) * self.viewMatrix()).data(),
                          dtype=float).reshape(4, 4).T
        for layer in layers:
            pos = np.asarray(layer.pos, dtype=float).reshape(-1, 3)
            clip = np.c_[pos, np.ones(len(pos))] @ matrix.T
            ahead = clip[:, 3] > 1e-9
            ndc = clip[:, :2] / np.where(ahead, clip[:, 3], 1.0)[:, None]
            x, y = (ndc[:, 0] + 1.0) / 2.0 * w, (1.0 - ndc[:, 1]) / 2.0 * h
            margin = layer.size
            shown = ahead & (x > -margin) & (x < w + margin) & (y > -margin) & (y < h + margin)
            if layer.behind:
                shown &= ~self.behind_robot(pos)
            colors = np.asarray(layer.color, dtype=float)
            if colors.ndim == 1:
                groups = [(tuple(colors), shown)]
            else:
                groups = [(tuple(c), shown & np.all(colors == c, axis=1)) for c in np.unique(colors, axis=0)]
            for color, mask in groups:
                if not mask.any():
                    continue
                centres = [QPointF(px, py) for px, py in zip(x[mask], y[mask])]
                path, stroke = marker_path(layer.marker, centres, layer.size)
                _draw_marker_path(painter, path, stroke, QColor.fromRgbF(*color))

    def paintGL(self):
        super().paintGL()
        if any(layer.visible() for layer in self.marker_layers):
            painter = QPainter(self)
            try:
                painter.setRenderHints(QPainter.Antialiasing)
                self._paint_markers(painter)
            finally:
                painter.end()
        if self.top_down:
            painter = QPainter(self)
            try:
                painter.setRenderHints(QPainter.Antialiasing | QPainter.TextAntialiasing)
                self._paint_compass(painter)
            finally:
                painter.end()
        if not self.show_scale or self.width() < 120 or self.height() < 120:
            return
        scale = self.scale_bar()
        if scale is None:
            return
        length_cm, width = scale
        painter = QPainter(self)
        try:
            painter.setRenderHints(QPainter.Antialiasing | QPainter.TextAntialiasing)
            painter.translate(12, self.height() - 106)
            painter.setPen(Qt.NoPen)
            painter.setBrush(QColor(24, 26, 28, 225))
            painter.drawRoundedRect(QRectF(0, 0, min(240, self.width() - 24), 94), 6, 6)
            painter.setPen(QColor(235, 240, 245))
            painter.setFont(QFont("Segoe UI", 9))
            painter.drawText(QPointF(12, 20), "Scale at view centre")
            painter.setPen(QPen(QColor(235, 240, 245), 2))
            painter.drawLine(QPointF(20, 40), QPointF(20 + width, 40))
            for fraction in (0, 0.5, 1):
                x = 20 + width * fraction
                painter.drawLine(QPointF(x, 35), QPointF(x, 45))
            painter.drawText(QRectF(12, 48, 20, 18), Qt.AlignLeft, "0")
            painter.drawText(QRectF(20 + width - 40, 48, 80, 18), Qt.AlignHCenter,
                             f"{length_cm:g} cm")
            painter.setPen(QColor(190, 200, 210))
            painter.drawText(QPointF(12, 82), "Grid squares: 5 \u00d7 5 cm")
        finally:
            painter.end()


class RobotDepth(GLGraphicsItem):
    """Draws nothing: with X-ray off, keeps the depth picture once the robots are drawn (depth value
    1.5, after theirs and before the lines'), for behind_robot."""

    def __init__(self):
        super().__init__()
        self.setDepthValue(1.5)

    def paint(self):
        view = self.view()
        view.robot_depth = None
        if view.xray or glGetIntegerv(GL_SAMPLES) > 0:  # A multisampled picture can't be read directly.
            return
        x, y, width, height = (int(v) for v in glGetIntegerv(GL_VIEWPORT))
        depth = glReadPixels(x, y, width, height, GL_DEPTH_COMPONENT, GL_FLOAT)
        view.robot_depth = np.asarray(depth, dtype=np.float32).reshape(height, width)[::-1]


class NameLabel(gl.GLTextItem):
    """A point's name, hidden with its point (`at`, metres) behind the robot with X-ray off."""

    def __init__(self, at, **options):
        self.at = np.asarray(at, dtype=float)
        super().__init__(**options)

    def paint(self):
        if not self.view().behind_robot(self.at)[0]:
            super().paint()


class MarkerLayer:
    """Points drawn as flat markers over the scene (see ScaledGLViewWidget._paint_markers).
    Works like a GL scatter item for the view's code: setData, setVisible, visible, pos."""

    behind = True  # Hidden behind the robot with X-ray off; False: always on top (the robot's own markers).

    def __init__(self, color=(1.0, 1.0, 1.0, 1.0), size=8.0, marker="dot"):
        self.pos = np.zeros((0, 3))
        self.color, self.size, self.marker = color, float(size), marker
        self._visible = True
        self.widget = None

    def setData(self, pos=None, color=None, size=None, marker=None):
        if pos is not None:
            self.pos = np.asarray(pos, dtype=float).reshape(-1, 3)
        if color is not None:
            self.color = color
        if size is not None:
            self.size = float(size)
        if marker is not None:
            self.marker = marker
        self._update()

    def setVisible(self, visible):
        self._visible = bool(visible)
        self._update()

    def visible(self):
        return self._visible

    def setDepthValue(self, _value):
        pass

    def _update(self):
        if self.widget is not None:
            self.widget.update()


class TypedLayer:
    """The line items of a layer coloured by type, seen as one item (visible, pos, hide)."""

    def __init__(self, items):
        self.items = items  # Type -> GLLinePlotItem.

    def visible(self):
        return any(item.visible() for item in self.items.values())

    def setVisible(self, visible):
        if not visible:
            for item in self.items.values():
                item.setVisible(False)

    @property
    def pos(self):
        shown = [item.pos for item in self.items.values() if item.visible() and item.pos is not None]
        return np.vstack(shown) if shown else np.zeros((0, 3))

    def setDepthValue(self, _value):
        pass
