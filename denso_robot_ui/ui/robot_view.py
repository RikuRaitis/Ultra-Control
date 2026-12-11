"""VP-6242 OpenGL view, isolated from all RC7 communication."""
from __future__ import annotations

from pathlib import Path
import math
import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from pyqtgraph.opengl import shaders
from pyqtgraph.opengl.GLGraphicsItem import GLOptions
from OpenGL.GL import GL_LEQUAL, GL_LESS, GL_POLYGON_OFFSET_FILL
from PySide6.QtGui import QVector3D, QColor, QFont, QPainter, QPen
from PySide6.QtCore import Qt, QPointF, QRectF, Signal
from PySide6.QtWidgets import QButtonGroup, QHBoxLayout, QPushButton, QVBoxLayout, QWidget

from .robot_model import VP6242Model, tool_pose
from .view_panel import ViewPanel, light_shade, marker_path, rgba, _draw_marker_path

LINK_COLORS = {
    "base_link": (0.28, 0.30, 0.32, 1.0), "link1": (0.82, 0.84, 0.86, 1.0),
    "link2": (0.88, 0.89, 0.90, 1.0), "link3": (0.82, 0.84, 0.86, 1.0),
    "link4": (0.34, 0.36, 0.38, 1.0), "link5": (0.82, 0.84, 0.86, 1.0),
    "link6": (0.20, 0.20, 0.21, 1.0),
}
AXIS_COLORS = ((1.0, 0.2, 0.2), (0.2, 1.0, 0.2), (0.3, 0.5, 1.0))
POINT_COLOR = (1.0, 0.62, 0.1, 1.0)
POINT_UNREACHABLE_COLOR = (1.0, 0.25, 0.25, 1.0)
POINT_PATH_COLOR = (1.0, 0.45, 0.85, 0.9)
DRAWING_OUTLINE_COLOR = (0.55, 1.0, 0.45, 0.35)
TRACK_DOWN_COLOR = (1.0, 0.85, 0.2, 1.0)
TRACK_UP_COLOR = (0.6, 0.65, 0.7, 0.7)
SIM_TRAIL_COLOR = (0.7, 0.45, 1.0, 1.0)  # Purple: unlike the free-curve blue.
# Plot moves by command: a bright and a light shade each, alternating, so the change from
# one move to the next shows even between two moves of the same command.
MOVE_COLORS = {
    "linear": ((1.0, 0.8, 0.0, 1.0), (1.0, 0.94, 0.6, 1.0)),     # Move L: bright / light yellow.
    "arc": ((1.0, 0.2, 0.85, 1.0), (1.0, 0.72, 0.96, 1.0)),      # Move C: bright / light pink.
    "spline": ((0.0, 0.7, 1.0, 1.0), (0.62, 0.9, 1.0, 1.0)),     # Move S: bright / light blue.
}
DRAWING_DISPLAY_STRIDE = 5  # Curve samples are 0.02 mm apart; every 5th (0.1 mm) is plenty on screen.
JOIN_COLOR = (0.65, 0.65, 0.7, 1.0)  # Where one move flows into the next without stopping.
PEN_DOWN_COLOR = (0.3, 1.0, 0.4, 1.0)
PEN_UP_COLOR = (1.0, 0.45, 0.25, 1.0)
PEN_TURN_COLOR = (1.0, 0.88, 0.3, 1.0)  # Where the pen angle changes (Let the pen angle change).
STOP_COLOR = (1.0, 1.0, 1.0, 0.9)
WAYPOINT_COLOR = (1.0, 0.3, 0.3, 1.0)  # Points sent with the drawing moves (Move S pass points, ...).
TOOL_TIP_COLOR = (1.0, 0.1, 0.1, 1.0)
TOOL_TIP_RADIUS_M = 0.004
ACTUAL_TRAIL_COLOR = (1.0, 0.55, 0.1, 1.0)  # The pen tip's actual track while plotting (feedback).
SEARCH_TRAIL_COLOR = (0.2, 1.0, 0.85, 1.0)  # Track generation: waypoints solved for the angle being tried.
SEARCH_FAIL_COLOR = (1.0, 0.15, 0.15, 1.0)
# 2D mode: a narrow lens looking straight down is close to a flat plan of the paper.
TOP_FOV_DEG = 8.0
TOP_FIT_MARGIN = 1.15                     # The paper outline plus this much around it fills the view.
TOP_MIN_DISTANCE = 0.01 / (2 * math.tan(math.radians(TOP_FOV_DEG) / 2))  # About a 1 cm wide view.
TOP_MAX_DISTANCE = 3.0 / (2 * math.tan(math.radians(TOP_FOV_DEG) / 2))   # About a 3 m wide view.
DEFAULT_FOV_DEG = 60.0
TOP_ROTATE_DEG_PER_PX = 0.4   # 2D right-drag: turn per pixel of horizontal movement.
TOP_SNAP_DEG = 15.0           # 2D right-drag with Ctrl: turn in steps from the fitted angle.
OVERLAY_MARGIN = 12  # The 3D / 2D switch and the 2D compass: top right, this far from the edges.
COMPASS_SIZE, COMPASS_TOP = 44, 62  # 2D: robot X arrow under the 3D / 2D switch (click: refit).
VIEW_MODES = ("3d", "2d")
# Plotter layer -> the View panel item whose style it takes. Layers not listed keep their own
# fixed look (the track before its moves are known and the pen-angle search).
LAYER_STYLE = {"outline": "outline", "track_up": "travel", "sim_trail": "sim", "actual_trail": "actual",
               "pen_down": "pen_down", "pen_up": "pen_up", "stops": "stops", "joins": "joins",
               "waypoints": "waypoints", "track_bad": "unreachable", "sim_pen": "sim_pen",
               "pen_turns": "pen_turns", "skipped": "skipped"}
# Layers coloured by type, one line item per type (each type has its own style): prefix, types.
TYPED_LAYERS = {"drawing": ("drawing_", ("line", "arc", "curve")),
                "track_moves": ("move_", ("linear", "arc", "spline"))}
MARKER_LAYERS = {"track_bad": (POINT_UNREACHABLE_COLOR, 7), "sim_pen": ((1.0, 1.0, 1.0, 1.0), 12),
                 "pen_down": (PEN_DOWN_COLOR, 9), "pen_up": (PEN_UP_COLOR, 9), "stops": (STOP_COLOR, 6),
                 "joins": (JOIN_COLOR, 5), "waypoints": (WAYPOINT_COLOR, 5), "search_fail": (SEARCH_FAIL_COLOR, 16),
                 "pen_turns": (PEN_TURN_COLOR, 7)}
OVERLAY_SUFFIXES = ("", "_target")  # Live robot, target preview.

def _register_robot_lighting():
    # Reuse the library's vertex shader so both legacy and modern PyQtGraph
    # OpenGL attribute conventions work with the brighter lighting.
    vertex = shaders.getShaderProgram("shaded").shaders[0]
    modern = "v_normal" in vertex.code
    normal, color = ("v_normal", "v_color") if modern else ("normal", "color")
    shaders.ShaderProgram("robotLighting", [vertex, shaders.FragmentShader("""
        #ifdef GL_ES
        precision mediump float;
        #endif
        varying vec3 NORMAL;
        varying vec4 COLOR;
        void main() {
            vec3 n = normalize(NORMAL);
            float key = max(dot(n, normalize(vec3(0.4, -0.5, 1.0))), 0.0);
            float fill = max(dot(n, normalize(vec3(-0.6, 0.3, 0.5))), 0.0);
            float light = 0.60 + 0.30 * key + 0.20 * fill;
            gl_FragColor = vec4(min(COLOR.rgb * light, vec3(1.0)), COLOR.a);
        }
    """.replace("NORMAL", normal).replace("COLOR", color))])


_register_robot_lighting()


class ScaledGLViewWidget(gl.GLViewWidget):
    """A perspective view with a centimetre reference at the camera centre depth.

    With Shift held, mouse events go to `shift_handler(kind, event)` (kind: press,
    move, release, wheel) instead of the camera, if a handler is set.

    With `top_down` set (2D mode), the camera keeps looking straight down: dragging
    with the left or middle button pans so the plane at the view centre follows the
    mouse, dragging with the right button turns the view around the pressed point
    (Ctrl: in TOP_SNAP_DEG steps from `top_base_azimuth`), and the wheel zooms towards
    the cursor. A compass shows which way robot X points; clicking it calls
    `compass_clicked`.
    """
    shift_handler = None
    show_scale = True  # The scale panel in the lower left corner.
    marker_layers = ()  # MarkerLayer objects painted over the scene.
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

    def mouseReleaseEvent(self, ev):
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

    def _paint_markers(self, painter):
        """Markers as flat shapes over the scene (any shape; always on top, as points were)."""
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


class MarkerLayer:
    """Points drawn as flat markers over the scene (see ScaledGLViewWidget._paint_markers).
    Works like a GL scatter item for the view's code: setData, setVisible, visible, pos."""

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


class RobotView(QWidget):
    """Live feedback and target poses with independent opacity controls."""
    view_mode_changed = Signal(str, str)  # Previous mode, new mode ("3d" / "2d").
    def __init__(self, parent=None):
        super().__init__(parent)
        model_file = Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf"
        self.model = VP6242Model(model_file)
        self.current = {j.name: max(j.lower_deg, min(j.upper_deg, 0.0)) for j in self.model.arm_joints}
        self.target = dict(self.current)
        self._fk_cache = {}  # Link poses by joint values: a feedback with unchanged joints costs no kinematics.
        self._poses_drawn = False
        self.view = ScaledGLViewWidget()
        self.view.setBackgroundColor((24, 26, 28))
        self._target_collision_links = set()
        self.view_mode = "3d"
        self.view.compass_clicked = self.fit_2d
        self.reset_camera()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.view, 1)
        # 3D / 2D camera mode, top right. Clicking a mode again resets (3D) or refits (2D) the camera.
        self.mode_switch = QWidget(self.view)
        self.mode_switch.setObjectName("viewMode")
        self.mode_switch.setStyleSheet(
            "#viewMode { background: rgba(40, 43, 47, 220); border-radius: 8px; }"
            "#viewMode QPushButton { color: white; background: transparent; border: none; border-radius: 5px; "
            "padding: 4px 12px; font-weight: bold; }"
            "#viewMode QPushButton:hover { background: rgba(255, 255, 255, 40); }"
            "#viewMode QPushButton:checked { background: rgba(255, 255, 255, 90); }")
        switch_layout = QHBoxLayout(self.mode_switch)
        switch_layout.setContentsMargins(4, 4, 4, 4); switch_layout.setSpacing(2)
        self.mode_buttons = {}
        group = QButtonGroup(self.mode_switch)
        for mode, text, tip in (("3d", "3D", "Look around in 3D. Click again to reset the 3D camera."),
                                ("2d", "2D", "Look straight down at the drawing: drag to move, wheel to zoom "
                                             "at the cursor. Click again to fit the drawing.")):
            button = QPushButton(text)
            button.setCheckable(True)
            button.setToolTip(tip)
            button.setAccessibleName(f"{text} view")
            button.clicked.connect(lambda _=False, m=mode: self.set_view_mode(m))
            group.addButton(button)
            switch_layout.addWidget(button)
            self.mode_buttons[mode] = button
        self.mode_buttons["3d"].setChecked(True)
        self.mode_switch.adjustSize()
        self.view.top_right_widget = self.mode_switch  # Top right; the 2D compass sits under it.
        self.view.place_top_right()
        # The View panel: every item's visibility and style (see view_panel).
        self.panel = ViewPanel(self.view, top_right_offset=COMPASS_TOP + COMPASS_SIZE - OVERLAY_MARGIN + 8)
        self.panel.style_changed.connect(self.apply_style)
        self.grid_item = grid = gl.GLGridItem()
        grid.setSize(1.2, 1.2)
        grid.setSpacing(0.05, 0.05)
        self.view.addItem(grid)
        axes = gl.GLAxisItem()
        axes.setSize(0.12, 0.12, 0.12)
        self.view.addItem(axes)
        self._add_world_axes()
        self.world_axis_items.append(axes)
        self.solid_items, self.target_items = [], []
        self.full_detail = False  # Simplified meshes (set_full_detail).
        self._robot_alpha = [1.0, 0.55]  # Live, target preview.
        for visual in self.model.simplified_visuals:
            mesh = gl.MeshData(vertexes=visual.vertices, faces=visual.faces)
            color = LINK_COLORS.get(visual.link, (0.75, 0.77, 0.79, 1.0))
            solid = gl.GLMeshItem(meshdata=mesh, smooth=False, drawEdges=False, color=color, shader="robotLighting")
            ghost = gl.GLMeshItem(meshdata=mesh, smooth=False, drawEdges=False,
                                  color=(*color[:3], 0.55), shader="robotLighting", glOptions="translucent")
            ghost.setDepthValue(1)
            self.view.addItem(solid)
            self.view.addItem(ghost)
            self.solid_items.append((visual, solid))
            self.target_items.append((visual, ghost))
        # Tool point in the J6 flange frame (metres) and whether Cartesian targets use it.
        self.tool_offset = np.zeros(3)
        self.cartesian_at_tool = False
        self.joint_center_items = []
        self.tcp_axis_items = []
        self.tool_axis_items = []
        self.tool_link_items = []
        # Red ball at the tool tip of the live robot and the target preview.
        self.tool_tip_items = []
        self._tool_tip_visible = [True, True]  # Live, target preview.
        self._tool_tip_scale = [1.0, 1.0]
        ball = gl.MeshData.sphere(rows=10, cols=20, radius=TOOL_TIP_RADIUS_M)
        for _ in range(2):
            tip = gl.GLMeshItem(meshdata=ball, smooth=True, color=TOOL_TIP_COLOR, shader="shaded",
                                glOptions="opaque")
            tip.setDepthValue(2)
            self.view.addItem(tip)
            self.tool_tip_items.append(tip)
        for alpha in (1.0, 0.45):
            # Tool head: longer, brighter axes than the flange TCP axes, plus a grey
            # flange-to-tool connector. A tool mesh can later attach to the same frame.
            tool_axes = gl.GLLinePlotItem(
                pos=np.zeros((6, 3)), color=self._tool_axis_colors(alpha),
                width=4, mode="lines", glOptions="additive")
            tool_link = gl.GLLinePlotItem(
                pos=np.zeros((2, 3)), color=(0.75, 0.75, 0.78, alpha),
                width=2, mode="lines", glOptions="additive")
            tool_axes.setDepthValue(2)
            tool_link.setDepthValue(2)
            self.view.addItem(tool_link)
            self.view.addItem(tool_axes)
            self.tool_axis_items.append(tool_axes)
            self.tool_link_items.append(tool_link)
        # The tool (Tool tab), live robot and target preview, in the flange frame: its 3D parts,
        # or for a tool without parts the tool box (edges and faint faces).
        self.tool_part_items = [[], []]  # Per robot: (colour, mesh item) per part.
        self.tool_box_corners = None  # 8 × 3, metres, flange frame.
        self.tool_box_items = []
        for _ in range(2):
            edges = gl.GLLinePlotItem(pos=np.zeros((2, 3)), width=2, mode="lines", glOptions="translucent")
            faces = gl.GLMeshItem(vertexes=np.zeros((3, 3)), faces=np.array([[0, 1, 2]]), smooth=False,
                                  drawEdges=False, glOptions="translucent")
            for item in (edges, faces):
                item.setDepthValue(2)
                item.setVisible(False)
                self.view.addItem(item)
            self.tool_box_items.append((edges, faces))
        for alpha in (1.0, 0.45):
            centers = MarkerLayer((1.0, 0.8, 0.15, alpha), 9)
            self.view.add_marker_layer(centers)
            axes = gl.GLLinePlotItem(
                pos=np.zeros((6, 3)),
                color=np.repeat(np.array([(*color, alpha) for color in AXIS_COLORS]), 2, axis=0),
                width=3, mode="lines", glOptions="additive")
            # Draw overlays after the meshes so centers remain visible.
            axes.setDepthValue(2)
            self.view.addItem(axes)
            self.joint_center_items.append(centers)
            self.tcp_axis_items.append(axes)
        # Saved points (tool-head positions) and the estimated path between them.
        self.points_path_item = gl.GLLinePlotItem(
            pos=np.zeros((2, 3)), color=POINT_PATH_COLOR, width=2, mode="lines", glOptions="additive")
        self.points_item = MarkerLayer(POINT_COLOR, 11)
        self.points_path_item.setVisible(False)
        self.points_item.setVisible(False)
        self.points_path_item.setDepthValue(3)
        self.view.addItem(self.points_path_item)
        self.view.add_marker_layer(self.points_item)
        self._points_reachable = []
        self.point_label_items = []
        self._points_visible = True
        self._has_points = self._has_path = False
        # Plotter layers (all positions in mm on input): drawing, track, simulation.
        self.plotter_items = {}
        for key, color, width, mode in (
                ("outline", DRAWING_OUTLINE_COLOR, 1, "line_strip"),
                ("track_up", TRACK_UP_COLOR, 1, "lines"),
                ("skipped", POINT_UNREACHABLE_COLOR, 2, "lines"),
                ("track_down", TRACK_DOWN_COLOR, 2, "lines"),
                ("sim_trail", SIM_TRAIL_COLOR, 3, "lines"),
                ("search_trail", SEARCH_TRAIL_COLOR, 3, "line_strip"),
                ("actual_trail", ACTUAL_TRAIL_COLOR, 2, "line_strip")):
            item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=color, width=width, mode=mode,
                                     glOptions="additive")
            item.setDepthValue(3)
            item.setVisible(False)
            self.view.addItem(item)
            self.plotter_items[key] = item
        # Acceleration: one line coloured along its length (black to red), drawn over the moves.
        item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), width=4, mode="lines", glOptions="translucent")
        item.setDepthValue(4)
        item.setVisible(False)
        self.view.addItem(item)
        self.plotter_items["acceleration"] = item
        self._plotter_gradient = None
        for layer, (_, kinds) in TYPED_LAYERS.items():
            items = {}
            for kind in kinds:
                item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), width=2, mode="lines", glOptions="additive")
                item.setDepthValue(3)
                item.setVisible(False)
                self.view.addItem(item)
                items[kind] = item
            self.plotter_items[layer] = TypedLayer(items)
        for key, (color, size) in MARKER_LAYERS.items():
            layer = MarkerLayer(color, size)
            layer.setVisible(False)
            self.view.add_marker_layer(layer)
            self.plotter_items[key] = layer
        self.update_poses()
        self.apply_all_styles()

    def _add_world_axes(self):
        """Fixed positive world directions at the ground grid's (-X, -Y) corner."""
        origin = np.array([-0.6, -0.6, 0.003])
        self.world_axis_items = []
        directions = np.eye(3)
        for index, (label, rgb) in enumerate(zip("XYZ", AXIS_COLORS)):
            direction = directions[index]
            tip = origin + direction * 0.16
            base = tip - direction * 0.03
            shaft = gl.GLLinePlotItem(
                pos=np.array([origin, base]), color=(*rgb, 1.0),
                width=3, mode="lines")
            # A solid cone makes the arrowhead readable from any camera angle.
            angles = np.linspace(0, 2 * np.pi, 16, endpoint=False)
            u, v = directions[(index + 1) % 3], directions[(index + 2) % 3]
            ring = base + 0.009 * (np.cos(angles)[:, None] * u + np.sin(angles)[:, None] * v)
            vertices = np.vstack([tip, ring, base])
            faces = np.array(
                [[0, i + 1, (i + 1) % 16 + 1] for i in range(16)] +
                [[17, (i + 1) % 16 + 1, i + 1] for i in range(16)])
            head = gl.GLMeshItem(vertexes=vertices, faces=faces, color=(*rgb, 1.0),
                                 smooth=False, shader="balloon")
            text = gl.GLTextItem(pos=tip + direction * 0.025, text=label,
                                 color=QColor.fromRgbF(*rgb), font=QFont("Segoe UI", 11, QFont.Bold))
            for item in (shaft, head, text):
                self.view.addItem(item)
                self.world_axis_items.append(item)

    @staticmethod
    def _tool_axis_colors(alpha):
        return np.repeat(np.array([(*color, alpha) for color in AXIS_COLORS]), 2, axis=0)

    def set_tool(self, offset_mm, cartesian_at_tool):
        """Set the tool point (mm, J6 flange frame) and the Cartesian reference point."""
        self.tool_offset = np.asarray(offset_mm, dtype=float) / 1000.0
        self.cartesian_at_tool = bool(cartesian_at_tool)
        self.update_poses()
        self._show_tool_tips()  # The simulated pen dot depends on where the marker is.

    def set_tool_box(self, corners_mm):
        """Show the tool box: its 8 corners (mm, flange frame, robot.collision order), or None."""
        self.tool_box_corners = None if corners_mm is None else np.asarray(corners_mm, float) / 1000.0
        if self.tool_box_corners is not None:
            c = self.tool_box_corners
            edges = [(a, b) for a in range(8) for b in range(a + 1, 8) if bin(a ^ b).count("1") == 1]
            faces = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
                              [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
            for edge_item, face_item in self.tool_box_items:
                edge_item.setData(pos=c[np.array(edges).ravel()])
                face_item.setMeshData(vertexes=c, faces=faces)
        for index in (0, 1):
            self._apply_tool_box(index)
        self.update_poses()

    def set_full_detail(self, full):
        """Draw the robot with its full meshes (about 55,000 triangles) or the simplified ones
        (about 19,000; the default). The collision check always uses the full meshes."""
        self.full_detail = bool(full)
        visuals = self.model.visuals if self.full_detail else self.model.simplified_visuals
        for items in (self.solid_items, self.target_items):
            for index, (visual, (_, item)) in enumerate(zip(visuals, items)):
                item.setMeshData(meshdata=gl.MeshData(vertexes=visual.vertices, faces=visual.faces))
                items[index] = (visual, item)
        self.update_poses()

    def set_tool_parts(self, meshes):
        """Show the tool's 3D parts: (vertices in mm, flange frame; faces; colour) each."""
        for items in self.tool_part_items:
            for _, item in items:
                self.view.removeItem(item)
            items.clear()
        for vertices_mm, faces, color in meshes:
            data = gl.MeshData(vertexes=np.asarray(vertices_mm, float) / 1000.0, faces=np.asarray(faces))
            for items in self.tool_part_items:
                item = gl.GLMeshItem(meshdata=data, smooth=False, drawEdges=False, shader="robotLighting")
                item.setDepthValue(1)
                self.view.addItem(item)
                items.append((rgba(color), item))
        for index in (0, 1):
            self._apply_tool_box(index)
        self.update_poses()

    def _apply_tool_box(self, index):
        style = self.style("tool_box" + OVERLAY_SUFFIXES[index])
        alpha = self._robot_alpha[index] * style["opacity"]
        color = rgba(style["color"])
        colliding = index == 1 and "tool0" in self._target_collision_links
        if colliding:
            color = (1.0, 0.18, 0.12, 1.0)
        # Parts: their own colour, as opaque as the robot they are on.
        part_alpha = self._robot_alpha[index]
        part_shown = bool(style["visible"]) and part_alpha > 0.0
        for part_color, item in self.tool_part_items[index]:
            rgb = color[:3] if colliding else part_color[:3]
            item.setColor((*rgb, part_alpha))
            item.setGLOptions("opaque" if part_alpha >= 1.0 else "translucent")
            item.setVisible(part_shown)
        edges, faces = self.tool_box_items[index]
        edges.setData(color=(*color[:3], alpha), width=style["width"])
        faces.setColor((*color[:3], alpha * 0.25))
        shown = bool(style["visible"]) and alpha > 0.0 and self.tool_box_corners is not None
        edges.setVisible(shown)
        faces.setVisible(shown)

    def cartesian_offset(self):
        """Tool offset (metres) for Cartesian targets, or None for the J6 flange."""
        return self.tool_offset.copy() if self.cartesian_at_tool else None

    # ----- Styles (View panel) -----
    def style(self, key):
        return self.panel.styles[key]

    def apply_all_styles(self):
        for index in (0, 1):
            self._apply_robot(index)
        self._apply_scene()
        self._apply_points()
        self._redraw_plot()

    def apply_style(self, key):
        """Show an item's changed style (View panel)."""
        target = 1 if key.endswith("_target") else 0
        if key.startswith("robot"):
            self._apply_robot(target)
        elif key.startswith(("flange_axes", "tcp_axes", "tcp_marker", "joint_centers", "tool_box")):
            self._apply_robot_overlays(target)
        elif key in ("grid", "world_axes", "scale_bar"):
            self._apply_scene()
        elif key in ("points", "points_path"):
            self._apply_points()
        else:
            self._redraw_plot()

    def set_item_visible(self, key, visible):
        self.panel.set_style(key, visible=bool(visible))

    def toggle_item(self, key):
        self.panel.toggle(key)

    def _robot_opacity_field(self):
        return "opacity_2d" if self.view_mode == "2d" else "opacity"

    def _apply_robot(self, index):
        suffix = OVERLAY_SUFFIXES[index]
        alpha = self.style("robot" + suffix)[self._robot_opacity_field()]
        items = self.solid_items if index == 0 else self.target_items
        for visual, item in items:
            color = LINK_COLORS.get(visual.link, (0.75, 0.77, 0.79, 1.0))
            if index == 1 and visual.link in self._target_collision_links:
                color = (1.0, 0.18, 0.12, 1.0)
            item.setColor((*color[:3], alpha))
            item.setVisible(alpha > 0.0)
        self._robot_alpha[index] = alpha
        self._order_robots()
        self._apply_robot_overlays(index)

    def _apply_robot_overlays(self, index):
        """Axes, TCP marker and joint centres of one robot; they fade with its body."""
        suffix, alpha = OVERLAY_SUFFIXES[index], self._robot_alpha[index]
        flange = self.style("flange_axes" + suffix)
        self.tcp_axis_items[index].setData(color=self._tool_axis_colors(alpha * flange["opacity"]),
                                           width=flange["width"])
        self.tcp_axis_items[index].setVisible(flange["visible"])
        tcp = self.style("tcp_axes" + suffix)
        self.tool_axis_items[index].setData(color=self._tool_axis_colors(alpha * tcp["opacity"]), width=tcp["width"])
        self.tool_link_items[index].setData(color=(0.75, 0.75, 0.78, alpha * tcp["opacity"]))
        for item in (self.tool_axis_items[index], self.tool_link_items[index]):
            item.setVisible(tcp["visible"])
        marker = self.style("tcp_marker" + suffix)
        self.tool_tip_items[index].setColor(rgba(marker["color"]))
        self._tool_tip_scale[index] = marker["size"] / (TOOL_TIP_RADIUS_M * 1000.0)
        self._tool_tip_visible[index] = marker["visible"]
        centres = self.style("joint_centers" + suffix)
        self.joint_center_items[index].setData(color=rgba(centres["color"], alpha * centres["opacity"]),
                                               size=centres["size"], marker=centres["marker"])
        self.joint_center_items[index].setVisible(centres["visible"] and alpha > 0.0)
        self._apply_tool_box(index)
        self.update_poses()
        self._show_tool_tips()

    def _apply_scene(self):
        grid = self.style("grid")
        self.grid_item.setColor(QColor.fromRgbF(*rgba(grid["color"], grid["opacity"])))
        self.grid_item.setVisible(grid["visible"])
        for item in self.world_axis_items:
            item.setVisible(self.style("world_axes")["visible"])
        self.view.show_scale = self.style("scale_bar")["visible"]
        self.view.update()

    def _apply_points(self):
        points, path = self.style("points"), self.style("points_path")
        if self._has_points:
            colors = np.array([rgba(points["color"], points["opacity"]) if ok else
                               (*POINT_UNREACHABLE_COLOR[:3], points["opacity"]) for ok in self._points_reachable])
            self.points_item.setData(color=colors, size=points["size"], marker=points["marker"])
        self.points_item.setVisible(points["visible"] and self._has_points)
        for item in self.point_label_items:
            item.setVisible(points["visible"])
        self.points_path_item.setData(color=rgba(path["color"], path["opacity"]), width=path["width"])
        self.points_path_item.setVisible(path["visible"] and self._has_path)

    # Older calls, kept: they change the View panel's styles.
    def set_tool_tip_visible(self, visible, index=None):
        """Tool tip ball of the live robot (index 0), the target preview (1), or both."""
        for i in (0, 1) if index is None else (index,):
            self.set_item_visible("tcp_marker" + OVERLAY_SUFFIXES[i], visible)

    def set_tool_axes_visible(self, visible, index=None):
        """Tool axes and flange line of the live robot (index 0), the target (1), or both."""
        for i in (0, 1) if index is None else (index,):
            self.set_item_visible("tcp_axes" + OVERLAY_SUFFIXES[i], visible)

    def set_tcp_axes_visible(self, visible, index=None):
        """Flange axes of the live robot (index 0), the target preview (1), or both."""
        for i in (0, 1) if index is None else (index,):
            self.set_item_visible("flange_axes" + OVERLAY_SUFFIXES[i], visible)

    def set_joint_centers_visible(self, visible):
        for suffix in OVERLAY_SUFFIXES:
            self.set_item_visible("joint_centers" + suffix, visible)

    def set_points_visible(self, visible):
        self.set_item_visible("points", visible)
        self.set_item_visible("points_path", visible)

    def set_world_axes_visible(self, visible):
        self.set_item_visible("world_axes", visible)

    def set_scale_visible(self, visible):
        self.set_item_visible("scale_bar", visible)

    def set_live_opacity(self, alpha):
        """The live robot's opacity in the current camera mode."""
        self.panel.set_style("robot", **{self._robot_opacity_field(): alpha})

    def set_target_opacity(self, alpha):
        self.panel.set_style("robot_target", **{self._robot_opacity_field(): alpha})

    def _show_tool_tips(self):
        for item, alpha, shown in zip(self.tool_tip_items, self._robot_alpha, self._tool_tip_visible):
            item.setVisible(shown and alpha > 0.0)
        pen = self.__dict__.get("_plotter_data", {}).get("sim_pen")
        if pen is not None and hasattr(self, "plotter_items"):
            self.set_plotter_layer("sim_pen", pen)  # Shown only while the target's TCP marker is not.

    def _covers_tcp_marker(self, key):
        """The simulated pen dot sits on the target's TCP marker (when that marks the tool tip,
        not the flange): leave the red ball visible."""
        return key == "sim_pen" and self.cartesian_at_tool and self.tool_tip_items[1].visible()

    def _order_robots(self):
        """Draw the more opaque robot first and let the fainter one draw where the depth is
        equal, so a faint robot in the same pose does not hide the other one."""
        live, target = self._robot_alpha
        lead_first = live >= target
        for items, alpha, lead in ((self.solid_items, live, lead_first), (self.target_items, target, not lead_first)):
            options = dict(GLOptions["opaque" if alpha >= 1.0 else "translucent"])
            options["glDepthFunc"] = (GL_LESS,) if lead else (GL_LEQUAL,)
            options[GL_POLYGON_OFFSET_FILL] = not lead
            if not lead:
                options["glPolygonOffset"] = (-1.0, -1.0)  # Wins where the surfaces coincide.
            for _, item in items:
                item.setGLOptions(options)
                item.setDepthValue(0 if lead else 1)

    def set_target_collisions(self, links):
        self._target_collision_links = set(links)
        for visual, item in self.target_items:
            color = ((1.0, 0.18, 0.12, 1.0) if visual.link in self._target_collision_links else
                     LINK_COLORS.get(visual.link, (0.75, 0.77, 0.79, 1.0)))
            item.setColor((*color[:3], item.opts["color"][3]))
        self._apply_tool_box(1)

    def set_points(self, points_mm, names, reachable, paths_mm):
        """Show point markers with name labels and the path segments between them (mm)."""
        for item in self.point_label_items:
            self.view.removeItem(item)
        self.point_label_items = []
        points = np.asarray(points_mm, dtype=float).reshape(-1, 3) / 1000.0
        self._has_points = len(points) > 0
        self._points_reachable = list(reachable)
        if self._has_points:
            self.points_item.setData(pos=points)
            for name, position, ok in zip(names, points, reachable):
                label = gl.GLTextItem(
                    pos=position + np.array([0.0, 0.0, 0.015]), text=name if ok else f"{name} (unreachable)",
                    color=QColor.fromRgbF(*(POINT_COLOR if ok else POINT_UNREACHABLE_COLOR)),
                    font=QFont("Segoe UI", 10, QFont.Bold))
                label.setDepthValue(3)
                self.view.addItem(label)
                self.point_label_items.append(label)
        # Each polyline becomes line pairs so separate segments are not joined.
        pairs = [np.repeat(np.asarray(p, dtype=float) / 1000.0, 2, axis=0)[1:-1]
                 for p in paths_mm if len(p) >= 2]
        self._has_path = bool(pairs)
        if pairs:
            self.points_path_item.setData(pos=np.vstack(pairs))
        self._apply_points()

    @staticmethod
    def _line_pairs(strokes_mm):
        """Polylines (mm) to GL line pairs (m), keeping separate strokes apart."""
        pairs = [np.repeat(np.asarray(s, dtype=float) / 1000.0, 2, axis=0)[1:-1]
                 for s in strokes_mm if len(s) >= 2]
        return np.vstack(pairs) if pairs else None

    def set_plotter_layer(self, key, data_mm):
        """Show a plotter layer; `data_mm` is a list of polylines (line layers),
        a (5, 3) outline, or an (N, 3) array of points. None or empty hides it.
        The drawing takes (kind, polyline) pairs, kind "line", "arc" or "curve"
        (plain polylines count as lines), coloured by kind."""
        layers = self.__dict__.setdefault("_plotter_data", {})
        first_outline = key == "outline" and layers.get("outline") is None and data_mm is not None and len(data_mm)
        layers[key] = data_mm
        if first_outline and self.view_mode == "2d":
            self.fit_2d()  # A new drawing in 2D mode: show all of it.
        if key == "drawing":
            runs = [run if isinstance(run, tuple) and isinstance(run[0], str) else ("line", run)
                    for run in (data_mm if data_mm is not None else [])]
            self._show_typed_runs("drawing", runs, DRAWING_DISPLAY_STRIDE)
            return
        item = self.plotter_items[key]
        if data_mm is None or len(data_mm) == 0:
            item.setVisible(False)
            return
        if key in ("track_up", "track_down", "sim_trail", "skipped"):
            positions = self._line_pairs(data_mm)
        else:
            positions = np.asarray(data_mm, dtype=float).reshape(-1, 3) / 1000.0
        if positions is None or not len(positions):
            item.setVisible(False)
            return
        item.setData(pos=positions)
        shown = True
        style_key = LAYER_STYLE.get(key)
        if style_key is not None:
            style = self.style(style_key)
            if key in MARKER_LAYERS:
                item.setData(color=rgba(style["color"], style["opacity"]), size=style["size"], marker=style["marker"])
            else:
                item.setData(color=rgba(style["color"], style["opacity"]), width=style["width"])
            shown = style["visible"]
        item.setVisible(shown and not self._covers_tcp_marker(key))

    def _show_typed_runs(self, layer, runs, stride=1):
        """Polylines coloured by type, (type, polyline mm) each, one line item per type: every
        type alternates its style's base colour and light shade; hidden types are left out."""
        prefix, kinds = TYPED_LAYERS[layer]
        grouped = {kind: ([], []) for kind in kinds}
        counts = {}
        for kind, polyline in runs:
            kind = kind if kind in grouped else kinds[0]
            style = self.style(prefix + kind)
            base = rgba(style["color"], style["opacity"])
            shade = base if counts.get(kind, 0) % 2 == 0 else (*light_shade(base), style["opacity"])
            counts[kind] = counts.get(kind, 0) + 1  # Also for hidden types: shades stay put when toggling.
            polyline = np.asarray(polyline, dtype=float)
            if stride > 1 and len(polyline) > stride + 1:
                polyline = np.vstack([polyline[:-1:stride], polyline[-1:]])
            pairs = self._line_pairs([polyline])
            if pairs is None:
                continue
            grouped[kind][0].append(pairs)
            grouped[kind][1].append(np.tile(shade, (len(pairs), 1)))
        for kind, (positions, colors) in grouped.items():
            item, style = self.plotter_items[layer].items[kind], self.style(prefix + kind)
            if positions:
                item.setData(pos=np.vstack(positions), color=np.vstack(colors), width=style["width"])
            item.setVisible(bool(positions) and style["visible"])

    def set_plotter_gradient(self, points_mm, values, full):
        """The acceleration layer: the polyline `points_mm` coloured per point by `values`, black
        at 0 to red at `full` and above. None hides it."""
        self._plotter_gradient = None if points_mm is None else (np.asarray(points_mm, dtype=float),
                                                                 np.asarray(values, dtype=float), float(full))
        item = self.plotter_items["acceleration"]
        style = self.style("acceleration")
        if self._plotter_gradient is None or len(self._plotter_gradient[0]) < 2:
            item.setVisible(False)
            return
        points, values, full = self._plotter_gradient
        level = np.clip(values / max(full, 1e-9), 0.0, 1.0)
        level = (level[:-1] + level[1:]) / 2  # One colour per segment.
        colors = np.zeros((len(level), 4))
        colors[:, 0], colors[:, 3] = level, style["opacity"]
        positions = np.repeat(points / 1000.0, 2, axis=0)[1:-1]
        item.setData(pos=positions, color=np.repeat(colors, 2, axis=0), width=style["width"])
        item.setVisible(bool(style["visible"]))

    def _redraw_plot(self):
        if self.__dict__.get("_plotter_gradient") is not None:
            self.set_plotter_gradient(*self._plotter_gradient)
        for key, data in list(self.__dict__.get("_plotter_data", {}).items()):
            self.set_plotter_layer(key, data)
        if self.__dict__.get("_plotter_moves") is not None:
            self.set_plotter_moves(self._plotter_moves)

    def set_plotter_moves(self, runs_mm):
        """Drawing moves coloured by command: `runs_mm` is a list of (path, polyline mm),
        path "linear", "arc" or "spline"; consecutive moves of one kind alternate shades."""
        self._plotter_moves = runs_mm
        self._show_typed_runs("track_moves", runs_mm)

    def clear_plotter_layers(self, *keys):
        data = self.__dict__.setdefault("_plotter_data", {})
        for key in keys or self.plotter_items:
            self.plotter_items[key].setVisible(False)
            if key != "acceleration":  # Kept in _plotter_gradient, not as a layer.
                data[key] = None
            if key == "track_moves":
                self._plotter_moves = None
            if key == "acceleration":
                self._plotter_gradient = None

    def set_view_mode(self, mode):
        """3D: orbit freely, from the default camera. 2D: straight down, fitted to the drawing."""
        if mode not in VIEW_MODES:
            mode = "3d"
        previous, self.view_mode = self.view_mode, mode
        self.view.top_down = mode == "2d"
        self.panel.set_mode(mode)  # Each mode keeps its own robot opacities.
        for index in (0, 1):
            self._apply_robot(index)
        self.mode_buttons[mode].setChecked(True)
        if mode == "2d":
            self.fit_2d()
        else:
            self.reset_camera()
        if mode != previous:
            self.view_mode_changed.emit(previous, mode)

    def reset_camera(self):
        self.view.opts.update(distance=0.9, elevation=22, azimuth=42, center=QVector3D(0.0, 0.0, 0.28),
                              fov=DEFAULT_FOV_DEG)
        self.view.update()

    def fit_2d(self):
        """Look straight down at the paper outline (or the work area without a drawing) and fill the view."""
        outline = self.__dict__.get("_plotter_data", {}).get("outline")
        azimuth = 180.0  # No drawing: robot X up.
        if outline is not None and len(outline) >= 4:
            points = np.asarray(outline, dtype=float).reshape(-1, 3) / 1000.0
            # The drawing's own X (the outline's first side) runs to the right, as in the file.
            side = points[1, :2] - points[0, :2]
            if np.linalg.norm(side) > 1e-9:
                azimuth = math.degrees(math.atan2(side[1], side[0])) - 90.0
        else:
            points = np.array([[0.0, -0.4, 0.0], [0.6, 0.4, 0.0]])
        # Screen right and up in the world for this azimuth (pyqtgraph: right = azimuth + 90 deg).
        turn = math.radians(azimuth + 90.0)
        right, up = np.array([math.cos(turn), math.sin(turn)]), np.array([-math.sin(turn), math.cos(turn)])
        across, along = points[:, :2] @ right, points[:, :2] @ up
        centre_xy = right * (across.min() + across.max()) / 2 + up * (along.min() + along.max()) / 2
        centre = np.array([*centre_xy, (points[:, 2].min() + points[:, 2].max()) / 2])
        aspect = max(self.view.width(), 1) / max(self.view.height(), 1)
        width = max(np.ptp(across), np.ptp(along) * aspect) * TOP_FIT_MARGIN  # The lens angle is horizontal.
        distance = max(width, 0.01) / (2 * math.tan(math.radians(TOP_FOV_DEG) / 2))
        distance = min(max(distance, TOP_MIN_DISTANCE), TOP_MAX_DISTANCE)
        self.view.top_base_azimuth = azimuth
        self.view.opts.update(center=QVector3D(*centre), distance=distance, elevation=90.0, azimuth=azimuth,
                              fov=TOP_FOV_DEG)
        self.view.update()

    def set_current(self, joints):
        values = {f"joint{i + 1}": float(v) for i, v in enumerate(joints[:6])}
        if values == self.current and self._poses_drawn:
            return  # Feedback repeats the same pose while the arm stands still.
        self.current = values
        self.update_poses()

    def set_target(self, joints):
        values = {f"joint{i + 1}": float(v) for i, v in enumerate(joints[:6])}
        if values == self.target and self._poses_drawn:
            return
        self.target = values
        self.update_poses()

    def link_poses(self, joints):
        """Forward kinematics of a joint dict, cached by its values (do not modify the result)."""
        key = tuple(joints.values())
        poses = self._fk_cache.get(key)
        if poses is None:
            if len(self._fk_cache) >= 8:
                self._fk_cache.clear()
            poses = self._fk_cache[key] = self.model.forward_kinematics(joints)
        return poses

    def current_pose(self, offset=None):
        """The live robot's J6 flange pose, moved by a tool offset (metres) if given."""
        poses = self.link_poses(self.current)
        return tool_pose(poses.get("tool0", poses.get("link6", np.eye(4))), offset)

    def update_poses(self):
        current = self.link_poses(self.current)
        target = self.link_poses(self.target)
        self._poses_drawn = True
        for visual, item in self.solid_items:
            item.setTransform(pg.Transform3D(np.asarray(current[visual.link] @ visual.origin, dtype=float)))
        for visual, item in self.target_items:
            item.setTransform(pg.Transform3D(np.asarray(target[visual.link] @ visual.origin, dtype=float)))
        for poses, centers, axes, tool_axes, tool_link, tip in zip(
                (current, target), self.joint_center_items, self.tcp_axis_items,
                self.tool_axis_items, self.tool_link_items, self.tool_tip_items):
            centers.setData(pos=np.array([
                (poses[joint.parent] @ joint.origin)[:3, 3]
                for joint in self.model.arm_joints
            ]))
            tcp = poses.get("tool0", poses["link6"])
            index = 0 if tip is self.tool_tip_items[0] else 1
            flange = pg.Transform3D(np.asarray(tcp, dtype=float))
            for item in (*self.tool_box_items[index], *(item for _, item in self.tool_part_items[index])):
                item.setTransform(flange)
            axes.setData(pos=self._axis_segments(tcp, 0.06))
            tool = tool_pose(tcp, self.tool_offset)
            tool_axes.setData(pos=self._axis_segments(tool, 0.08))
            tool_link.setData(pos=np.array([tcp[:3, 3], tool[:3, 3]]))
            tip.resetTransform()
            tip.translate(*(tool if self.cartesian_at_tool else tcp)[:3, 3])  # Cartesian target point.
            scale = self._tool_tip_scale[0 if tip is self.tool_tip_items[0] else 1]
            tip.scale(scale, scale, scale)

    @staticmethod
    def _axis_segments(pose, length):
        segments = np.empty((6, 3))
        segments[::2] = pose[:3, 3]
        segments[1::2] = pose[:3, 3] + length * pose[:3, :3].T
        return segments

    def current_tcp_mm(self):
        """The live robot's Cartesian point (tool head or flange, as for targets), mm."""
        return self.current_pose(self.cartesian_offset())[:3, 3] * 1000.0

    def target_tcp_mm(self):
        return self.model.tcp_pose(self.target, self.cartesian_offset())[:3, 3] * 1000.0

    def solve_target_xyz_mm(self, xyz_mm, down_axis=None):
        solution = self.model.solve_tcp_ik(np.asarray(xyz_mm, dtype=float) / 1000.0, self.target,
                                           down_axis=down_axis, tool_offset=self.cartesian_offset())
        self.target = solution.joint_deg
        self.update_poses()
        return [self.target[f"joint{i}"] for i in range(1, 7)], solution
