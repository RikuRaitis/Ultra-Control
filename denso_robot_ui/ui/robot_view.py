"""VP-6242 OpenGL view, isolated from all RC7 communication."""
from __future__ import annotations

from pathlib import Path
import math
import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from pyqtgraph.opengl import shaders
from pyqtgraph.opengl.GLGraphicsItem import GLOptions
from OpenGL.GL import GL_DEPTH_TEST, GL_FALSE, GL_LEQUAL, GL_LESS, GL_POLYGON_OFFSET_FILL, GL_TRUE, glDepthMask
from PySide6.QtGui import QVector3D, QColor, QFont
from PySide6.QtWidgets import QButtonGroup, QHBoxLayout, QPushButton, QVBoxLayout, QWidget

from .robot_model import VP6242Model, tool_pose
from .scene_view import (COMPASS_SIZE, COMPASS_TOP, DEFAULT_FOV_DEG, OVERLAY_MARGIN, TOP_FIT_MARGIN,
                         TOP_FOV_DEG, TOP_MAX_DISTANCE, TOP_MIN_DISTANCE, MarkerLayer, NameLabel, RobotDepth, ScaledGLViewWidget,
                         TypedLayer)
from .view_help import ViewHelp
from .view_panel import ViewPanel, light_shade, rgba, xray_icon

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
PICKED_COLOR = (1.0, 0.9, 0.2, 1.0)  # What is selected: workspace object, point, surface or paper sheet.
PICK_PX = 10  # A click this near a point's marker selects it.
DRAWING_OUTLINE_COLOR = (0.55, 1.0, 0.45, 0.35)
OBJECT_OUTLINE_COLOR = (0.75, 0.78, 0.82, 0.45)  # Workspace objects that are not selected: thin grey.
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
PEN_TURN_COLOR = (1.0, 0.88, 0.3, 1.0)  # Where the pen angle changes (Turn pen while up / while drawing).
STOP_COLOR = (1.0, 1.0, 1.0, 0.9)
WAYPOINT_COLOR = (1.0, 0.3, 0.3, 1.0)  # Points sent with the drawing moves (Move S pass points, ...).
TOOL_TIP_COLOR = (1.0, 0.1, 0.1, 1.0)
TOOL_TIP_RADIUS_M = 0.004
ACTUAL_TRAIL_COLOR = (1.0, 0.55, 0.1, 1.0)  # The pen tip's actual track while plotting (feedback).
SEARCH_TRAIL_COLOR = (0.2, 1.0, 0.85, 1.0)  # Track generation: waypoints solved for the angle being tried.
SEARCH_FAIL_COLOR = (1.0, 0.15, 0.15, 1.0)
VIEW_MODES = ("3d", "2d")
XRAY_OFF_LIFT_M = 0.001  # X-ray off: lines lifted 1 mm (0.1 mm still let the grid cut gaps in them) off the paper and the grid, so they do not flicker in and out.
# Plotter layer -> the View panel item whose style it takes. Layers not listed keep their own
# fixed look (the track before its moves are known and the pen-angle search).
LAYER_STYLE = {"outline": "outline", "paper": "paper", "reach": "reach", "track_up": "travel", "sim_trail": "sim", "actual_trail": "actual",
               "pen_down": "pen_down", "pen_up": "pen_up", "stops": "stops", "joins": "joins",
               "waypoints": "waypoints", "track_bad": "unreachable", "sim_pen": "sim_pen",
               "pen_turns": "pen_turns", "skipped": "skipped", "pen_estimate": "pen_estimate"}
# Layers coloured by type, one line item per type (each type has its own style): prefix, types.
TYPED_LAYERS = {"drawing": ("drawing_", ("line", "arc", "curve")),
                "track_moves": ("move_", ("linear", "arc", "spline"))}
MARKER_LAYERS = {"track_bad": (POINT_UNREACHABLE_COLOR, 7), "sim_pen": ((1.0, 1.0, 1.0, 1.0), 12),
                 "pen_down": (PEN_DOWN_COLOR, 9), "pen_up": (PEN_UP_COLOR, 9), "stops": (STOP_COLOR, 6),
                 "joins": (JOIN_COLOR, 5), "waypoints": (WAYPOINT_COLOR, 5), "search_fail": (SEARCH_FAIL_COLOR, 16),
                 "pen_turns": (PEN_TURN_COLOR, 7),
                 "start_from": (PICKED_COLOR, 16)}  # Start from move, whatever the View panel hides.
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


class SeeThroughMesh(gl.GLMeshItem):
    """A translucent mesh that leaves the depth alone: what lies behind it and is drawn after it (the
    drawing and the toolpath, X-ray off) still shows; what stands in front of it hides it as usual."""

    def paint(self):
        glDepthMask(GL_FALSE)
        try:
            super().paint()
        finally:
            glDepthMask(GL_TRUE)


class RobotView(QWidget):
    """Live feedback and target poses with independent opacity controls."""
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
        # X-ray (2026-12-16): drawings, toolpaths and tracks show through the robot (on, as
        # before) or are hidden behind it like real objects (off). Not in the 3D / 2D group.
        self.xray = True
        self.xray_button = QPushButton()
        self.xray_button.setCheckable(True)
        self.xray_button.setChecked(True)
        self.xray_button.setAccessibleName("X-ray")
        self.xray_button.toggled.connect(self.set_xray)
        switch_layout.addWidget(self.xray_button)
        self.help = ViewHelp(self)
        self.help_button = QPushButton("?")
        self.help_button.setToolTip("Mouse and keys in this view")
        self.help_button.setAccessibleName("Mouse and keys")
        self.help_button.clicked.connect(lambda: self.help.open_under(self.help_button))
        switch_layout.addWidget(self.help_button)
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
            centers.behind = False  # Inside the robot: X-ray off would always hide them.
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
        self.view.addItem(RobotDepth())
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
        # Surfaces (Surface tab): a faint fill, the outlines and normals, the points and their names.
        self.surface_fill_item = SeeThroughMesh(vertexes=np.zeros((3, 3)), faces=np.array([[0, 1, 2]]), smooth=False,
                                               drawEdges=False, glOptions="translucent")
        self.surface_line_item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), width=2, mode="lines", glOptions="additive")
        self.surface_point_item = MarkerLayer((0.25, 0.82, 0.75, 1.0), 9)
        for item in (self.surface_fill_item, self.surface_line_item):
            item.setDepthValue(3)
            item.setVisible(False)
            self.view.addItem(item)
        self.surface_point_item.setVisible(False)
        self.view.add_marker_layer(self.surface_point_item)
        self.surface_label_items = []
        self._surfaces = []
        self.picked = None  # The item selected in the view (ui/selection.py), other than a workspace object.
        # Plotter layers (all positions in mm on input): drawing, track, simulation.
        self.plotter_items = {}
        self.selected_fill_item = SeeThroughMesh(vertexes=np.zeros((4, 3)), faces=np.array([[0, 1, 2], [0, 2, 3]]),
                                                 smooth=False, drawEdges=False, glOptions="translucent",
                                                 color=(*PICKED_COLOR[:3], 0.16))
        self.selected_fill_item.setDepthValue(3)
        self.selected_fill_item.setVisible(False)
        self.view.addItem(self.selected_fill_item)
        for key, color, width, mode in (
                ("outline", DRAWING_OUTLINE_COLOR, 1, "line_strip"),
                ("outlines", OBJECT_OUTLINE_COLOR, 1, "lines"),  # Workspace objects not selected.
                ("selected", PICKED_COLOR, 4, "line_strip"),  # Round the selected object, whatever the View panel hides.
                ("paper", DRAWING_OUTLINE_COLOR, 1, "line_strip"),
                ("reach", DRAWING_OUTLINE_COLOR, 1, "line_strip"),
                ("track_up", TRACK_UP_COLOR, 1, "lines"),
                ("skipped", POINT_UNREACHABLE_COLOR, 2, "lines"),
                ("pen_estimate", (1.0, 0.82, 0.3, 1.0), 2, "lines"),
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
        self._show_xray()

    def xray_items(self):
        """The lines X-ray applies to: everything but the robots' own axes. Markers and names follow it
        too (ScaledGLViewWidget.behind_robot), the fills in _show_xray."""
        items = [self.points_path_item, self.surface_line_item]
        for key, item in self.plotter_items.items():
            if key == "acceleration":  # Already hidden behind the robot (its dark end would vanish additively).
                continue
            if isinstance(item, TypedLayer):
                items.extend(item.items.values())
            elif isinstance(item, gl.GLLinePlotItem):
                items.append(item)
        return items

    def set_xray(self, xray):
        """X-ray on: the lines show through the robot; off: the robot hides them."""
        self.xray = bool(xray)
        if self.xray_button.isChecked() != self.xray:
            self.xray_button.setChecked(self.xray)  # Calls back here once.
            return
        self._show_xray()

    def _show_xray(self):
        for item in self.xray_items():
            item.setGLOptions("additive" if self.xray else "translucent")
            item.resetTransform()
            if not self.xray:
                item.translate(0.0, 0.0, XRAY_OFF_LIFT_M)
        for item in (self.surface_fill_item, self.selected_fill_item):
            item.setGLOptions({**GLOptions["translucent"], GL_DEPTH_TEST: not self.xray})
        self.view.xray = self.xray
        self.xray_button.setIcon(xray_icon(self.xray))
        self.xray_button.setToolTip(
            "X-ray on: drawings, toolpaths, surfaces and points show through the robot. Click to hide them behind it."
            if self.xray else
            "X-ray off: the robot hides the drawings, toolpaths, surfaces and points behind it. Click to show them through it.")
        self.view.update()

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
        alpha = style["opacity"]  # Its own opacity: shown also when the robot body is hidden.
        color = rgba(style["color"])
        colliding = index == 1 and "tool0" in self._target_collision_links
        if colliding:
            color = (1.0, 0.18, 0.12, 1.0)
        # Parts: their own colour, at the Tool item's opacity.
        part_alpha = alpha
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
        elif key == "surfaces":
            self._apply_surfaces()
        elif key == "reach":  # The tool's, and the surfaces' own.
            self._apply_surfaces()
            self._redraw_plot()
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
        """Axes, TCP marker, tool and joint centres of one robot, each at its own opacity: they stay
        shown when the robot body is hidden (0 %)."""
        suffix = OVERLAY_SUFFIXES[index]
        flange = self.style("flange_axes" + suffix)
        self.tcp_axis_items[index].setData(color=self._tool_axis_colors(flange["opacity"]),
                                           width=flange["width"])
        self.tcp_axis_items[index].setVisible(flange["visible"])
        tcp = self.style("tcp_axes" + suffix)
        self.tool_axis_items[index].setData(color=self._tool_axis_colors(tcp["opacity"]), width=tcp["width"])
        self.tool_link_items[index].setData(color=(0.75, 0.75, 0.78, tcp["opacity"]))
        for item in (self.tool_axis_items[index], self.tool_link_items[index]):
            item.setVisible(tcp["visible"])
        marker = self.style("tcp_marker" + suffix)
        self.tool_tip_items[index].setColor(rgba(marker["color"]))
        self._tool_tip_scale[index] = marker["size"] / (TOOL_TIP_RADIUS_M * 1000.0)
        self._tool_tip_visible[index] = marker["visible"]
        centres = self.style("joint_centers" + suffix)
        self.joint_center_items[index].setData(color=rgba(centres["color"], centres["opacity"]),
                                               size=centres["size"], marker=centres["marker"])
        self.joint_center_items[index].setVisible(centres["visible"])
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
            if self.picked is not None and self.picked[0] == "point" and self.picked[1] < len(colors):
                colors[self.picked[1]] = PICKED_COLOR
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
        for item, shown in zip(self.tool_tip_items, self._tool_tip_visible):
            item.setVisible(shown)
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
                label = NameLabel(
                    position, pos=position + np.array([0.0, 0.0, 0.015]), text=name if ok else f"{name} (unreachable)",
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

    def set_surfaces(self, surfaces):
        """Surfaces (Surface tab): one dict each, see SurfaceTab.view_data."""
        self._surfaces = list(surfaces)
        self._apply_surfaces()

    def _apply_surfaces(self):
        style = self.style("surfaces")
        for item in self.surface_label_items:
            self.view.removeItem(item)
        self.surface_label_items = []
        base = rgba(style["color"], style["opacity"])
        reach_style = self.style("reach")
        reach_color = rgba(reach_style["color"], reach_style["opacity"])
        vertices, faces, face_colors, lines, line_colors, points, point_colors = [], [], [], [], [], [], []
        for data in self._surfaces:
            if not data["visible"]:
                continue
            surface, selected, names = data["surface"], data["selected"], data["names"]
            xyz, centre, normal = data["points"], data["centre"], data["normal"]
            alpha = style["opacity"] * (1.0 if selected else 0.45)
            picked = self.picked == ("surface", surface)
            color = PICKED_COLOR if picked else (*base[:3], alpha)
            # The points' outline, and round it the disc: the plane goes on past both.
            for ring_mm, fill in ((data["outline"], 0.25), (data["disc"], 0.12 if picked else 0.06)):
                if ring_mm is None or len(ring_mm) < 4:
                    continue
                ring = np.asarray(ring_mm, float)[:-1] / 1000.0
                first = sum(len(v) for v in vertices)
                vertices.append(ring)
                for k in range(1, len(ring) - 1):  # A fan: the outline is convex.
                    faces.append([first, first + k, first + k + 1])
                    face_colors.append((*color[:3], alpha * fill))
                pairs = self._line_pairs([np.asarray(ring_mm, float)])
                lines.append(pairs)
                line_colors.append(np.tile(color, (len(pairs), 1)))
            if data["reach"] is not None and reach_style["visible"]:
                pairs = self._line_pairs([data["reach"]])
                lines.append(pairs)
                line_colors.append(np.tile(reach_color, (len(pairs), 1)))
            if centre is not None and normal is not None:
                arrow = np.array([centre, np.asarray(centre) + np.asarray(normal) * 20.0]) / 1000.0
                lines.append(arrow)
                line_colors.append(np.tile(color, (2, 1)))
            xyz = np.asarray(xyz, float).reshape(-1, 3) / 1000.0
            for index, (name, position) in enumerate(zip(names, xyz)):
                points.append(position)
                point_colors.append(PICKED_COLOR if self.picked == ("surface_point", surface, data["items"][index])
                                    else color)
                if selected and style["visible"]:
                    label = NameLabel(position, pos=position + np.array([0.0, 0.0, 0.008]), text=name,
                                          color=QColor.fromRgbF(*base[:3], 1.0), font=QFont("Segoe UI", 9))
                    label.setDepthValue(3)
                    self.view.addItem(label)
                    self.surface_label_items.append(label)
        shown = style["visible"]
        if faces:
            self.surface_fill_item.setMeshData(vertexes=np.vstack(vertices), faces=np.array(faces),
                                               faceColors=np.array(face_colors))
        self.surface_fill_item.setVisible(shown and bool(faces))
        if lines:
            self.surface_line_item.setData(pos=np.vstack(lines), color=np.vstack(line_colors), width=style["width"])
        self.surface_line_item.setVisible(shown and bool(lines))
        if points:
            self.surface_point_item.setData(pos=np.array(points), color=np.array(point_colors), size=9)
        self.surface_point_item.setVisible(shown and bool(points))

    # ----- Selecting in the view (ui/selection.py) -----
    def set_picked(self, picked):
        """Highlight the selected item: ("point", row), ("surface", surface), ("surface_point", surface,
        point), ("paper",) or None."""
        if picked == self.picked:
            return
        self.picked = picked
        self._apply_points()
        self._apply_surfaces()
        self._redraw_layer("paper")

    def _redraw_layer(self, key):
        data = self.__dict__.get("_plotter_data", {}).get(key)
        if data is not None:
            self.set_plotter_layer(key, data)

    def marker_at(self, x, y):
        """The shown point nearest widget pixel (x, y) within PICK_PX, as in set_picked; or None."""
        found, best = None, PICK_PX
        candidates = []
        if self.points_item.visible():
            candidates += [(position, ("point", row)) for row, position in enumerate(self.points_item.pos)]
        if self.style("surfaces")["visible"]:
            for data in self._surfaces:
                if data["visible"]:
                    candidates += [(np.asarray(xyz, float) / 1000.0, ("surface_point", data["surface"], point))
                                   for xyz, point in zip(data["points"], data["items"])]
        for position, item in candidates:
            pixel = self.view.screen_point(position)
            if pixel is None or self.view.behind_robot(position)[0]:
                continue
            distance = math.hypot(pixel.x() - x, pixel.y() - y)
            if distance <= best:
                found, best = item, distance
        return found

    def surface_at(self, x, y):
        """The shown surface under widget pixel (x, y): one whose outline is hit before one whose
        disc is, then the nearest; or None."""
        from ..plotter.surface import DISC_RADIUS_MM, inside_outline
        if not self.style("surfaces")["visible"]:
            return None
        origin, direction = self.view.ray(x, y)
        hits = []
        for data in self._surfaces:
            if not data["visible"] or data["normal"] is None:
                continue
            slope = float(data["normal"] @ direction)
            if abs(slope) < 1e-6:
                continue
            distance = float(data["normal"] @ (np.asarray(data["centre"]) / 1000.0 - origin)) / slope
            if distance <= 0:
                continue
            hit = (origin + distance * direction) * 1000.0
            inside = False
            if data["outline"] is not None:
                plane = data["surface"].plane()
                inside = bool(inside_outline(plane.to_local(hit), plane.to_local(data["outline"][:-1]))[0])
            if inside or np.linalg.norm(hit - data["centre"]) <= DISC_RADIUS_MM:
                hits.append((not inside, distance, data["surface"]))
        return min(hits, key=lambda entry: entry[:2])[2] if hits else None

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
            self._show_typed_runs("drawing", runs)
            return
        item = self.plotter_items[key]
        if key == "selected":  # The outline and a faint fill.
            filled = data_mm is not None and len(data_mm) >= 4
            if filled:
                self.selected_fill_item.setMeshData(vertexes=np.asarray(data_mm, float)[:4] / 1000.0,
                                                    faces=np.array([[0, 1, 2], [0, 2, 3]]))
            self.selected_fill_item.setVisible(filled)
        if data_mm is None or len(data_mm) == 0:
            item.setVisible(False)
            return
        if key in ("track_up", "track_down", "sim_trail", "skipped", "pen_estimate", "outlines"):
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
                if key == "paper" and self.picked == ("paper",):
                    item.setData(color=PICKED_COLOR, width=style["width"] + 1.5)
            shown = style["visible"]
        item.setVisible(shown and not self._covers_tcp_marker(key))

    def _show_typed_runs(self, layer, runs):
        """Polylines coloured by type, (type, polyline mm) each, one line item per type: every
        type alternates its style's base colour and light shade; hidden types are left out."""
        prefix, kinds = TYPED_LAYERS[layer]
        grouped = {kind: [] for kind in kinds}
        for kind, polyline in runs:
            grouped[kind if kind in grouped else kinds[0]].append(polyline)
        for kind, polylines in grouped.items():
            item, style = self.plotter_items[layer].items[kind], self.style(prefix + kind)
            positions = self._line_pairs(polylines)
            if positions is not None:
                base = rgba(style["color"], style["opacity"])
                shades = np.array([base, (*light_shade(base), style["opacity"])])
                counts = [max(2 * len(polyline) - 2, 0) for polyline in polylines]  # Line pairs' points.
                item.setData(pos=positions, color=np.repeat(shades[np.arange(len(polylines)) % 2], counts, axis=0),
                             width=style["width"])
            item.setVisible(positions is not None and style["visible"])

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

    def has_plotter_layer(self, key):
        return self.__dict__.get("_plotter_data", {}).get(key) is not None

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
        self.view_mode = mode
        self.view.top_down = mode == "2d"
        self.panel.set_mode(mode)  # Each mode keeps its own robot opacities.
        for index in (0, 1):
            self._apply_robot(index)
        self.mode_buttons[mode].setChecked(True)
        if mode == "2d":
            self.fit_2d()
        else:
            self.reset_camera()

    def reset_camera(self):
        self.view.opts.update(distance=0.9, elevation=22, azimuth=42, center=QVector3D(0.0, 0.0, 0.28),
                              fov=DEFAULT_FOV_DEG)
        self.view.update()

    def fit_2d(self):
        """Look straight down at the paper outline (or the work area without a drawing) and fill the view."""
        outline = self.__dict__.get("_plotter_data", {}).get("outline")
        others = self.__dict__.get("_plotter_data", {}).get("outlines") or []  # Every workspace object fits.
        azimuth = 180.0  # No drawing: robot X up.
        if outline is not None and len(outline) >= 4:
            points = np.vstack([np.asarray(outline, dtype=float).reshape(-1, 3)]
                               + [np.asarray(o, dtype=float).reshape(-1, 3) for o in others]) / 1000.0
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

    def solve_target_xyz_mm(self, xyz_mm, down_axis=None, down_vector=None):
        solution = self.model.solve_tcp_ik(np.asarray(xyz_mm, dtype=float) / 1000.0, self.target,
                                           down_axis=down_axis, tool_offset=self.cartesian_offset(),
                                           down_vector=down_vector)
        self.target = solution.joint_deg
        self.update_poses()
        return [self.target[f"joint{i}"] for i in range(1, 7)], solution
