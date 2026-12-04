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
from PySide6.QtCore import Qt, QPointF, QRectF
from PySide6.QtWidgets import QWidget, QVBoxLayout, QPushButton, QLabel

from .robot_model import VP6242Model, tool_pose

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
DRAWING_COLOR = (0.55, 1.0, 0.45, 0.95)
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
JOIN_COLOR = (0.65, 0.65, 0.7, 1.0)  # Where one move flows into the next without stopping.
PEN_DOWN_COLOR = (0.3, 1.0, 0.4, 1.0)
PEN_UP_COLOR = (1.0, 0.45, 0.25, 1.0)
STOP_COLOR = (1.0, 1.0, 1.0, 0.9)
TOOL_TIP_COLOR = (1.0, 0.1, 0.1, 1.0)
TOOL_TIP_RADIUS_M = 0.004
ACTUAL_TRAIL_COLOR = (1.0, 0.55, 0.1, 1.0)  # The pen tip's actual track while plotting (feedback).
SEARCH_TRAIL_COLOR = (0.2, 1.0, 0.85, 1.0)  # Track generation: waypoints solved for the angle being tried.
SEARCH_FAIL_COLOR = (1.0, 0.15, 0.15, 1.0)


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
    """
    shift_handler = None
    show_scale = True  # The scale panel in the lower left corner.

    def _shift(self, ev):
        return self.shift_handler is not None and bool(ev.modifiers() & Qt.ShiftModifier)

    def mousePressEvent(self, ev):
        self._handling = self._shift(ev)
        if self._handling and self.shift_handler("press", ev):
            return
        self._handling = False
        super().mousePressEvent(ev)

    def mouseMoveEvent(self, ev):
        if getattr(self, "_handling", False):
            self.shift_handler("move", ev)
            return
        super().mouseMoveEvent(ev)

    def mouseReleaseEvent(self, ev):
        if getattr(self, "_handling", False):
            self._handling = False
            self.shift_handler("release", ev)
            return
        super().mouseReleaseEvent(ev)

    def wheelEvent(self, ev):
        if self._shift(ev) and self.shift_handler("wheel", ev):
            return
        super().wheelEvent(ev)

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

    def paintGL(self):
        super().paintGL()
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


class RobotView(QWidget):
    """Live feedback and target poses with independent opacity controls."""
    def __init__(self, parent=None):
        super().__init__(parent)
        model_file = Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf"
        self.model = VP6242Model(model_file)
        self.current = {j.name: max(j.lower_deg, min(j.upper_deg, 0.0)) for j in self.model.arm_joints}
        self.target = dict(self.current)
        self.view = ScaledGLViewWidget()
        self.view.setBackgroundColor((24, 26, 28))
        self.reach_surface_item = None
        self.reach_points_item = None
        self._target_collision_links = set()
        self.reset_camera()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.view, 1)
        self.overlay = QWidget(self.view)
        self.overlay.setObjectName("viewSettings")
        self.overlay.setStyleSheet(
            "#viewSettings { background: rgba(40, 43, 47, 220); border-radius: 8px; }"
            "#viewSettings QCheckBox, #viewSettings QLabel { color: white; }")
        self.overlay_layout = QVBoxLayout(self.overlay)
        self.reset_button = QPushButton("Reset 3D camera")
        self.reset_button.clicked.connect(self.reset_camera)
        self.overlay_layout.addWidget(self.reset_button)
        overlay_position = QVBoxLayout(self.view)
        overlay_position.setContentsMargins(12, 12, 12, 12)
        overlay_position.addWidget(self.overlay, 0, Qt.AlignTop | Qt.AlignRight)
        overlay_position.addStretch()
        # Plot colours, shown while a plotter track is in the view (and the setting is on).
        self.legend = QLabel(self.view)
        self.legend.setObjectName("viewLegend")
        self.legend.setWordWrap(False)  # One entry per line: the label sizes itself to all of them.
        self.legend.setTextFormat(Qt.RichText)
        self.legend.setStyleSheet("#viewLegend { background: rgba(40, 43, 47, 220); border-radius: 8px; "
                                  "color: white; padding: 6px 8px; }")
        self.legend.setVisible(False)
        self._legend_on = True
        overlay_position.addWidget(self.legend, 0, Qt.AlignBottom | Qt.AlignRight)
        grid = gl.GLGridItem()
        grid.setSize(1.2, 1.2)
        grid.setSpacing(0.05, 0.05)
        self.view.addItem(grid)
        axes = gl.GLAxisItem()
        axes.setSize(0.12, 0.12, 0.12)
        self.view.addItem(axes)
        self._add_world_axes()
        self.world_axis_items.append(axes)
        self.solid_items, self.target_items = [], []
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
        for alpha in (1.0, 0.45):
            centers = gl.GLScatterPlotItem(
                pos=np.zeros((6, 3)), color=(1.0, 0.8, 0.15, alpha),
                size=9, pxMode=True, glOptions="additive")
            axes = gl.GLLinePlotItem(
                pos=np.zeros((6, 3)),
                color=np.repeat(np.array([(*color, alpha) for color in AXIS_COLORS]), 2, axis=0),
                width=3, mode="lines", glOptions="additive")
            # Draw overlays after the meshes so centers remain visible.
            centers.setDepthValue(2)
            axes.setDepthValue(2)
            self.view.addItem(centers)
            self.view.addItem(axes)
            self.joint_center_items.append(centers)
            self.tcp_axis_items.append(axes)
        # Saved points (tool-head positions) and the estimated path between them.
        self.points_path_item = gl.GLLinePlotItem(
            pos=np.zeros((2, 3)), color=POINT_PATH_COLOR, width=2, mode="lines", glOptions="additive")
        self.points_item = gl.GLScatterPlotItem(
            pos=np.zeros((1, 3)), color=POINT_COLOR, size=11, pxMode=True, glOptions="additive")
        self.points_path_item.setVisible(False)
        self.points_item.setVisible(False)
        for item in (self.points_path_item, self.points_item):
            item.setDepthValue(3)
            self.view.addItem(item)
        self.point_label_items = []
        self._points_visible = True
        self._has_points = self._has_path = False
        # Plotter layers (all positions in mm on input): drawing, track, simulation.
        self.plotter_items = {}
        for key, color, width, mode in (
                ("outline", DRAWING_OUTLINE_COLOR, 1, "line_strip"),
                ("drawing", DRAWING_COLOR, 2, "lines"),
                ("track_up", TRACK_UP_COLOR, 1, "lines"),
                ("track_down", TRACK_DOWN_COLOR, 2, "lines"),
                ("sim_trail", SIM_TRAIL_COLOR, 3, "lines"),
                ("track_moves", TRACK_DOWN_COLOR, 3, "lines"),
                ("search_trail", SEARCH_TRAIL_COLOR, 3, "line_strip"),
                ("actual_trail", ACTUAL_TRAIL_COLOR, 2, "line_strip")):
            item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=color, width=width, mode=mode,
                                     glOptions="additive")
            self.plotter_items[key] = item
        for key, color, size in (("track_bad", POINT_UNREACHABLE_COLOR, 7),
                                 ("sim_pen", (1.0, 1.0, 1.0, 1.0), 12),
                                 ("pen_down", PEN_DOWN_COLOR, 9),
                                 ("pen_up", PEN_UP_COLOR, 9),
                                 ("stops", STOP_COLOR, 6),
                                 ("joins", JOIN_COLOR, 5),
                                 ("search_fail", SEARCH_FAIL_COLOR, 16)):
            self.plotter_items[key] = gl.GLScatterPlotItem(
                pos=np.zeros((1, 3)), color=color, size=size, pxMode=True, glOptions="additive")
        for item in self.plotter_items.values():
            item.setDepthValue(3)
            item.setVisible(False)
            self.view.addItem(item)
        self.update_poses()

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

    def cartesian_offset(self):
        """Tool offset (metres) for Cartesian targets, or None for the J6 flange."""
        return self.tool_offset.copy() if self.cartesian_at_tool else None

    def set_tool_tip_visible(self, visible, index=None):
        """Tool tip ball of the live robot (index 0), the target preview (1), or both."""
        for i in (0, 1) if index is None else (index,):
            self._tool_tip_visible[i] = bool(visible)
        self._show_tool_tips()

    def _show_tool_tips(self):
        for item, alpha, shown in zip(self.tool_tip_items, self._robot_alpha, self._tool_tip_visible):
            item.setVisible(shown and alpha > 0.0)

    def set_world_axes_visible(self, visible):
        """The coordinate arrows at the grid corner and at the robot base."""
        for item in self.world_axis_items:
            item.setVisible(visible)

    def set_scale_visible(self, visible):
        self.view.show_scale = bool(visible)
        self.view.update()

    def set_legend_text(self, html):
        self.legend.setText(html)

    def set_legend_visible(self, visible):
        self._legend_on = bool(visible)
        self._update_legend()

    def _update_legend(self):
        self.legend.setVisible(self._legend_on and self.plotter_items["track_moves"].visible())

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

    def set_tool_axes_visible(self, visible, index=None):
        """Tool axes and flange line of the live robot (index 0), the target (1), or both."""
        for i in (0, 1) if index is None else (index,):
            self.tool_axis_items[i].setVisible(visible)
            self.tool_link_items[i].setVisible(visible)

    def set_joint_centers_visible(self, visible):
        for item in self.joint_center_items:
            item.setVisible(visible)

    def _set_robot_opacity(self, items, overlay_index, alpha):
        alpha = max(0.0, min(1.0, float(alpha)))
        for visual, item in items:
            color = LINK_COLORS.get(visual.link, (0.75, 0.77, 0.79, 1.0))
            if overlay_index == 1 and visual.link in self._target_collision_links:
                color = (1.0, 0.18, 0.12, 1.0)
            item.setColor((*color[:3], alpha))
            item.setVisible(alpha > 0.0)
        self._robot_alpha[overlay_index] = alpha
        self._order_robots()
        self._show_tool_tips()
        # Preserve the preview's dimmer markers, and fade them with its meshes.
        marker_alpha = alpha if overlay_index == 0 else alpha * (0.45 / 0.55)
        self.joint_center_items[overlay_index].setData(color=(1.0, 0.8, 0.15, marker_alpha))
        self.tcp_axis_items[overlay_index].setData(
            color=np.repeat(np.array([(*color, marker_alpha) for color in AXIS_COLORS]), 2, axis=0))
        self.tool_axis_items[overlay_index].setData(color=self._tool_axis_colors(marker_alpha))
        self.tool_link_items[overlay_index].setData(color=(0.75, 0.75, 0.78, marker_alpha))

    def set_live_opacity(self, alpha):
        self._set_robot_opacity(self.solid_items, 0, alpha)

    def set_target_opacity(self, alpha):
        self._set_robot_opacity(self.target_items, 1, alpha)

    def set_target_collisions(self, links):
        self._target_collision_links = set(links)
        for visual, item in self.target_items:
            color = ((1.0, 0.18, 0.12, 1.0) if visual.link in self._target_collision_links else
                     LINK_COLORS.get(visual.link, (0.75, 0.77, 0.79, 1.0)))
            item.setColor((*color[:3], item.opts["color"][3]))

    def clear_reach_surface(self):
        for item in (self.reach_surface_item, self.reach_points_item):
            if item is not None:
                self.view.removeItem(item)
        self.reach_surface_item = self.reach_points_item = None

    def set_reach_surface(self, surface):
        self.clear_reach_surface()
        if len(surface.faces):
            self.reach_surface_item = gl.GLMeshItem(
                vertexes=surface.vertices, faces=surface.faces, smooth=False,
                color=(0.1, 0.75, 0.95, 0.4), drawEdges=False, glOptions="translucent")
            self.view.addItem(self.reach_surface_item)
        if surface.reachable.any():
            self.reach_points_item = gl.GLScatterPlotItem(
                pos=surface.vertices[surface.reachable], color=(0.2, 0.85, 1., 0.65),
                size=2, pxMode=True, glOptions="translucent")
            self.view.addItem(self.reach_points_item)

    def set_points(self, points_mm, names, reachable, paths_mm):
        """Show point markers with name labels and the path segments between them (mm)."""
        for item in self.point_label_items:
            self.view.removeItem(item)
        self.point_label_items = []
        points = np.asarray(points_mm, dtype=float).reshape(-1, 3) / 1000.0
        self._has_points = len(points) > 0
        if self._has_points:
            colors = np.array([POINT_COLOR if ok else POINT_UNREACHABLE_COLOR for ok in reachable])
            self.points_item.setData(pos=points, color=colors)
            for name, position, ok in zip(names, points, reachable):
                label = gl.GLTextItem(
                    pos=position + np.array([0.0, 0.0, 0.015]), text=name if ok else f"{name} (unreachable)",
                    color=QColor.fromRgbF(*(POINT_COLOR if ok else POINT_UNREACHABLE_COLOR)),
                    font=QFont("Segoe UI", 10, QFont.Bold))
                label.setDepthValue(3)
                label.setVisible(self._points_visible)
                self.view.addItem(label)
                self.point_label_items.append(label)
        # Each polyline becomes line pairs so separate segments are not joined.
        pairs = [np.repeat(np.asarray(p, dtype=float) / 1000.0, 2, axis=0)[1:-1]
                 for p in paths_mm if len(p) >= 2]
        self._has_path = bool(pairs)
        if pairs:
            self.points_path_item.setData(pos=np.vstack(pairs))
        self.set_points_visible(self._points_visible)

    @staticmethod
    def _line_pairs(strokes_mm):
        """Polylines (mm) to GL line pairs (m), keeping separate strokes apart."""
        pairs = [np.repeat(np.asarray(s, dtype=float) / 1000.0, 2, axis=0)[1:-1]
                 for s in strokes_mm if len(s) >= 2]
        return np.vstack(pairs) if pairs else None

    def add_plotter_mirror(self, mirror):
        """Also show the plotter layers in `mirror` (same methods), starting from the current ones."""
        mirrors = self.__dict__.setdefault("_plotter_mirrors", [])
        mirrors.append(mirror)
        for key, data in self.__dict__.get("_plotter_data", {}).items():
            mirror.set_plotter_layer(key, data)
        if self.__dict__.get("_plotter_moves") is not None:
            mirror.set_plotter_moves(self._plotter_moves)

    def remove_plotter_mirror(self, mirror):
        mirrors = self.__dict__.get("_plotter_mirrors", [])
        if mirror in mirrors:
            mirrors.remove(mirror)

    def set_plotter_layer(self, key, data_mm):
        """Show a plotter layer; `data_mm` is a list of polylines (line layers),
        a (5, 3) outline, or an (N, 3) array of points. None or empty hides it."""
        self.__dict__.setdefault("_plotter_data", {})[key] = data_mm
        for mirror in self.__dict__.get("_plotter_mirrors", []):
            mirror.set_plotter_layer(key, data_mm)
        item = self.plotter_items[key]
        if data_mm is None or len(data_mm) == 0:
            item.setVisible(False)
            return
        if key in ("drawing", "track_up", "track_down", "sim_trail"):
            positions = self._line_pairs(data_mm)
        else:
            positions = np.asarray(data_mm, dtype=float).reshape(-1, 3) / 1000.0
        if positions is None or not len(positions):
            item.setVisible(False)
            return
        item.setData(pos=positions)
        item.setVisible(self.__dict__.get("_plot_shown", True))

    def set_plot_visible(self, visible):
        """Show or hide everything the Plotter puts in the view (drawing, track, pen marks,
        simulation and actual track, legend). The data is kept; the top view is unaffected."""
        self._plot_shown = bool(visible)
        if not visible:
            for item in self.plotter_items.values():
                item.setVisible(False)
            self._update_legend()
            return
        for key, data in list(self.__dict__.get("_plotter_data", {}).items()):
            self.set_plotter_layer(key, data)
        if self.__dict__.get("_plotter_moves") is not None:
            self.set_plotter_moves(self._plotter_moves)

    def set_plotter_moves(self, runs_mm):
        """Drawing moves coloured by command: `runs_mm` is a list of (path, polyline mm),
        path "linear", "arc" or "spline"; consecutive moves of one kind alternate shades."""
        self._plotter_moves = runs_mm
        for mirror in self.__dict__.get("_plotter_mirrors", []):
            mirror.set_plotter_moves(runs_mm)
        item = self.plotter_items["track_moves"]
        positions, colors, counts = [], [], {}
        for path, polyline in runs_mm:
            pairs = self._line_pairs([polyline])
            if pairs is None:
                continue
            shades = MOVE_COLORS.get(path, MOVE_COLORS["linear"])
            shade = shades[counts.get(path, 0) % 2]
            counts[path] = counts.get(path, 0) + 1
            positions.append(pairs)
            colors.append(np.tile(shade, (len(pairs), 1)))
        if not positions:
            item.setVisible(False)
            self._update_legend()
            return
        item.setData(pos=np.vstack(positions), color=np.vstack(colors))
        item.setVisible(self.__dict__.get("_plot_shown", True))
        self._update_legend()

    def clear_plotter_layers(self, *keys):
        data = self.__dict__.setdefault("_plotter_data", {})
        for key in keys or self.plotter_items:
            self.plotter_items[key].setVisible(False)
            data[key] = None
            if key == "track_moves":
                self._plotter_moves = None
        for mirror in self.__dict__.get("_plotter_mirrors", []):
            mirror.clear_plotter_layers(*keys)
        self._update_legend()

    def set_points_visible(self, visible):
        self._points_visible = bool(visible)
        self.points_item.setVisible(self._points_visible and self._has_points)
        self.points_path_item.setVisible(self._points_visible and self._has_path)
        for item in self.point_label_items:
            item.setVisible(self._points_visible)

    def set_tcp_axes_visible(self, visible, index=None):
        """TCP axes of the live robot (index 0), the target preview (1), or both."""
        for i in (0, 1) if index is None else (index,):
            self.tcp_axis_items[i].setVisible(visible)

    def reset_camera(self):
        self.view.opts.update(distance=0.9, elevation=22, azimuth=42, center=QVector3D(0.0, 0.0, 0.28))
        self.view.update()

    def set_current(self, joints):
        self.current = {f"joint{i + 1}": float(v) for i, v in enumerate(joints[:6])}
        self.update_poses()

    def set_target(self, joints):
        self.target = {f"joint{i + 1}": float(v) for i, v in enumerate(joints[:6])}
        self.update_poses()

    def update_poses(self):
        current = self.model.forward_kinematics(self.current)
        target = self.model.forward_kinematics(self.target)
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
            axes.setData(pos=self._axis_segments(tcp, 0.06))
            tool = tool_pose(tcp, self.tool_offset)
            tool_axes.setData(pos=self._axis_segments(tool, 0.08))
            tool_link.setData(pos=np.array([tcp[:3, 3], tool[:3, 3]]))
            tip.resetTransform()
            tip.translate(*(tool if self.cartesian_at_tool else tcp)[:3, 3])  # Cartesian target point.

    @staticmethod
    def _axis_segments(pose, length):
        segments = np.empty((6, 3))
        segments[::2] = pose[:3, 3]
        segments[1::2] = pose[:3, 3] + length * pose[:3, :3].T
        return segments

    def current_tcp_mm(self):
        """The live robot's Cartesian point (tool head or flange, as for targets), mm."""
        return self.model.tcp_pose(self.current, self.cartesian_offset())[:3, 3] * 1000.0

    def target_tcp_mm(self):
        return self.model.tcp_pose(self.target, self.cartesian_offset())[:3, 3] * 1000.0

    def solve_target_xyz_mm(self, xyz_mm, down_axis=None):
        solution = self.model.solve_tcp_ik(np.asarray(xyz_mm, dtype=float) / 1000.0, self.target,
                                           down_axis=down_axis, tool_offset=self.cartesian_offset())
        self.target = solution.joint_deg
        self.update_poses()
        return [self.target[f"joint{i}"] for i in range(1, 7)], solution
