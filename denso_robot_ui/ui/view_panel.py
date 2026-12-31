"""The View panel over the 3D view: every view item in collapsible groups, with its colour
or icon. Left click shows or hides an item (a robot body: 0 % or its previous opacity); right
click opens its style menu (opacity, colour, line width, marker type and size, as far as
they apply). The eye after a group's title hides the whole group and brings back what was shown. The panel can be dragged
and snaps to the nearest corner. The styles are plain dicts, saved by the window
(VIEW_ITEMS, VIEW_PANEL in settings.json); the view applies them (RobotView.apply_style).
"""
from __future__ import annotations

from collections import namedtuple
import copy

from PySide6.QtCore import QEvent, QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QIcon, QPainter, QPainterPath, QPen, QPixmap, QPolygonF
from PySide6.QtWidgets import (QColorDialog, QComboBox, QDoubleSpinBox, QFrame, QGridLayout, QHBoxLayout, QLabel,
                               QMenu, QPushButton, QScrollArea, QSlider, QToolButton, QVBoxLayout, QWidget,
                               QWidgetAction)

Item = namedtuple("Item", "key label kind defaults tooltip")

# Which style fields each kind of item has (and the menu offers).
KIND_FIELDS = {
    "robot": ("opacity",),                                 # Robot body: opacity per camera mode.
    "axes": ("visible", "opacity", "width"),               # X / Y / Z axis lines.
    "ball": ("visible", "color", "size"),                  # TCP marker (a ball, size in mm).
    "marker": ("visible", "opacity", "color", "marker", "size"),
    "line": ("visible", "opacity", "color", "width"),
    "dual": ("visible", "opacity", "color", "width"),      # Bright base colour + a light shade, alternating.
    "grid": ("visible", "opacity", "color"),
    "toggle": ("visible",),
    "gradient": ("visible", "opacity", "width"),          # Coloured by a value (black to red).
}
MARKERS = (("dot", "● Dot"), ("circle", "○ Circle"), ("square", "■ Square"), ("diamond", "◆ Diamond"),
           ("triangle", "▲ Triangle"), ("cross", "× Cross"), ("plus", "+ Plus"))
MARKER_KEYS = tuple(key for key, _ in MARKERS)
CORNERS = ("top_left", "top_right", "bottom_left", "bottom_right")
LIGHT_MIX = 0.6  # A dual item's light shade: this far from its base colour towards white.
PANEL_MARGIN = 12


def _robot(key, label, opacity, tooltip):
    # previous_*: the opacity a left click brings back after hiding the body (0 %).
    return Item(key, label, "robot", {"opacity": opacity, "opacity_2d": opacity, "previous_opacity": opacity,
                                      "previous_opacity_2d": opacity}, tooltip)


def _robot_group(suffix, title, robot_opacity, overlay_opacity, who):
    return (suffix and "target" or "actual", title, (
        _robot(f"robot{suffix}", "Robot body", robot_opacity,
               f"The {who} robot. Opacity is kept separately in 3D and 2D."),
        Item(f"flange_axes{suffix}", "Flange axes", "axes", {"visible": True, "opacity": overlay_opacity, "width": 3.0},
             f"J6 flange axes of the {who} robot: X red, Y green, Z blue."),
        Item(f"tcp_axes{suffix}", "TCP axes", "axes", {"visible": True, "opacity": overlay_opacity, "width": 4.0},
             f"TCP (tool tip) axes of the {who} robot and a line from the J6 flange."),
        Item(f"tcp_marker{suffix}", "TCP marker", "ball", {"visible": True, "color": "#ff1a1a", "size": 4.0},
             "Ball at the Cartesian point (TCP or flange, Angles & target tab); size is its radius in mm."),
        Item(f"tool_box{suffix}", "Tool", "line",
             {"visible": True, "opacity": overlay_opacity, "color": "#4fb8ff", "width": 2.0},
             f"The tool on the flange of the {who} robot (Tool tab): its 3D parts in their own colours "
             "(set each in this item's menu: Parts), or the tool box (this colour, width and opacity) for a tool without parts. Red on the "
             "target when the self-collision guard finds it touching the arm."),
        Item(f"joint_centers{suffix}", "Joint centres", "marker",
             {"visible": True, "opacity": overlay_opacity, "color": "#ffcc26", "marker": "dot", "size": 9.0},
             f"Joint centres of the {who} robot."),
    ))


def _line(key, label, color, opacity, width, tooltip, kind="line"):
    return Item(key, label, kind, {"visible": True, "opacity": opacity, "color": color, "width": width}, tooltip)


def _marker(key, label, color, size, tooltip, opacity=1.0, marker="dot"):
    return Item(key, label, "marker",
                {"visible": True, "opacity": opacity, "color": color, "marker": marker, "size": size}, tooltip)


# Groups (key, title, items) in panel order. Overlays (axes, tool, joint centres) keep their own
# opacity, independent of the robot body; the target's default 0.45 is what they had when they
# still faded with its body (0.82 × 0.55).
GROUPS = (
    _robot_group("", "Actual robot", 1.0, 1.0, "live"),
    _robot_group("_target", "Target preview", 0.55, 0.45, "target preview"),
    ("scene", "Scene", (
        Item("grid", "Grid", "grid", {"visible": True, "opacity": 0.3, "color": "#ffffff"},
             "Ground grid, 5 × 5 cm squares."),
        Item("world_axes", "World axes", "toggle", {"visible": True}, "Robot X / Y / Z arrows at the grid corner "
                                                                       "and the robot base."),
        Item("scale_bar", "Scale bar", "toggle", {"visible": True}, "Centimetre scale at the view centre "
                                                                     "(lower left)."),
    )),
    ("points", "Points", (
        _marker("points", "Points", "#ff9e1a", 11.0, "Points from the Points tab (red if unreachable)."),
        _line("points_path", "Path between points", "#ff73d9", 0.9, 2.0,
              "The model's estimate of the tool-head path between the points for the selected path type."),
    )),
    ("surfaces", "Surfaces", (
        _line("surfaces", "Surfaces", "#3fd0c0", 0.8, 2.0,
              "Surfaces from the Surface tab: the outline of each one's points, a circle of 50 cm radius round it (the "
              "collision guard takes the plane without an edge), a faint fill, the points and a 20 mm arrow along "
              "the normal. The selected surface is brighter."),
    )),
    ("drawing", "Drawing", (
        _line("paper", "Paper sheet", "#ffffff", 0.6, 1.5, "The paper size chosen in the Plotter tab "
                                                           "(Advanced settings), where the sheet lies. A visual aid only."),
        _line("reach", "Reach limit", "#ff8c40", 0.7, 1.5, "Where the loaded tool's pen tip reaches the paper "
                                                            "(Tool tab: Reach limit; the tool folder's reach.svg). A guide "
                                                            "only: Generate checks every drawing."),
        _line("outline", "Paper outline", "#8cff73", 0.35, 1.0, "The selected workspace object's bounding rectangle (the others' are thin grey). "
              "The yellow frame of the selection always shows."),
        _line("drawing_line", "Line", "#66ff4d", 0.95, 2.0, "Straight lines in the SVG / DXF.", "dual"),
        _line("drawing_arc", "Arc", "#1ad9c4", 0.95, 2.0, "Circular arcs in the SVG / DXF.", "dual"),
        _line("drawing_curve", "Curve", "#7a9cff", 0.95, 2.0, "Other curves in the SVG / DXF (Béziers, ellipses, "
                                                              "splines).", "dual"),
    )),
    ("toolpath", "Toolpath", (
        _line("move_linear", "Line (Move L)", "#ffcc00", 1.0, 3.0, "Drawing moves sent as Move L.", "dual"),
        _line("move_arc", "Arc (Move C)", "#ff33d9", 1.0, 3.0, "Drawing moves sent as Move C.", "dual"),
        _line("move_spline", "Free curve (Move S)", "#00b3ff", 1.0, 3.0, "Drawing moves sent as Move S.", "dual"),
        _line("travel", "Travel (pen up)", "#99a6b3", 0.7, 1.0, "Pen-up moves: lifts, travel and approach."),
        Item("acceleration", "Acceleration", "gradient", {"visible": False, "opacity": 1.0, "width": 4.0},
             "The pen's acceleration along the toolpath, estimated by the timing model: black is none, red is "
             "the Plot acceleration or more. Counts speeding up, slowing down and bends (speed² / radius). "
             "Not measured on the robot."),
        _marker("waypoints", "Waypoints", "#ff4d4d", 5.0, "Points sent to the robot with the drawing moves "
                                                          "(Move S pass points, Move C via and end, Move L end)."),
        _marker("pen_down", "Pen down", "#4dff66", 9.0, "Where the pen lands on the paper."),
        _marker("pen_up", "Pen up", "#ff7340", 9.0, "Where the pen leaves the paper."),
        _marker("stops", "Full stop", "#ffffff", 6.0, "Where the arm stops completely.", opacity=0.9),
        _marker("joins", "Blend point", "#a6a6b3", 5.0,
                "Where one move flows into the next without stopping (blending)."),
        _marker("unreachable", "Unreachable", "#ff4040", 7.0, "Toolpath waypoints the robot cannot reach."),
        _line("skipped", "Skipped lines", "#ff4040", 0.9, 2.0,
              "The parts of the drawing left out of the toolpath because the robot cannot reach them "
              "(Skip unreachable lines)."),
        _line("pen_estimate", "Estimated pen track", "#ffd24d", 1.0, 2.0,
              "Where the pen is likely to draw with the current settings: corners cut by blending (@P, "
              "from speed and acceleration) or by Round corners (@n), arcs and curves drawn a little inside "
              "at speed. Fitted to a few photos on paper (2026-12-17); an estimate, not measured."),
        _marker("pen_turns", "Pen angle changes", "#ffe14d", 7.0,
                "Waypoints where the pen turns about its own axis (Turn pen while up / while drawing).", marker="diamond"),
    )),
    ("run", "Run", (
        _line("sim", "Simulated pen track", "#b373ff", 1.0, 3.0, "What the simulation has drawn so far."),
        _marker("sim_pen", "Simulated pen", "#ffffff", 12.0, "The simulated pen tip (hidden while the target's "
                                                             "TCP marker shows it)."),
        _line("actual", "Actual pen track", "#ff8c1a", 1.0, 2.0, "The pen tip's track from the robot's feedback "
                                                                  "while plotting."),
    )),
)
ITEMS = {item.key: item for _, _, items in GROUPS for item in items}
GROUP_KEYS = tuple(key for key, _, _ in GROUPS)
GROUP_OF = {item.key: group for group, _, items in GROUPS for item in items}
INSTANCE_GROUPS = ("surfaces",)  # Groups listing single things, one row each, instead of kinds of lines.
GROUP_ITEMS = {group: tuple(item.key for item in items) for group, _, items in GROUPS}


def default_styles():
    return {key: copy.deepcopy(item.defaults) for key, item in ITEMS.items()}


def rgba(hex_color, alpha=1.0):
    """'#rrggbb' to an (r, g, b, a) tuple of floats."""
    color = QColor(hex_color)
    return (color.redF(), color.greenF(), color.blueF(), float(alpha))


def light_shade(rgb):
    """The light partner of a dual item's base colour."""
    return tuple(c + (1.0 - c) * LIGHT_MIX for c in rgb[:3])


def _valid(key, field, value, default):
    """The saved value if it fits the field, otherwise the default."""
    try:
        if field == "visible":
            return bool(value)
        if field in ("opacity", "opacity_2d", "previous_opacity", "previous_opacity_2d"):
            return min(max(float(value), 0.0), 1.0)
        if field == "width":
            return min(max(float(value), 0.5), 12.0)
        if field == "size":
            return min(max(float(value), 1.0), 40.0)
        if field == "marker":
            return value if value in MARKER_KEYS else default
        if field == "color":
            return QColor(value).name() if isinstance(value, str) and QColor(value).isValid() else default
    except (TypeError, ValueError):
        pass
    return default


def load_styles(saved, legacy=None):
    """Styles from saved VIEW_ITEMS, falling back to the older separate settings in `legacy`
    (an object with SHOW_*, LEGEND_HIDDEN and *_ROBOT_OPACITY attributes), then defaults."""
    styles = default_styles()
    if legacy is not None:
        _apply_legacy(styles, legacy)
    for key, values in (saved or {}).items() if isinstance(saved, dict) else ():
        if key in styles and isinstance(values, dict):
            for field, value in values.items():
                if field in styles[key]:
                    styles[key][field] = _valid(key, field, value, styles[key][field])
    return styles


def _apply_legacy(styles, config):
    def get(name, default=None):
        return getattr(config, name, default)

    for suffix, prefix in (("", "LIVE"), ("_target", "TARGET")):
        opacity = get(f"{prefix}_ROBOT_OPACITY")
        if opacity is not None:
            styles[f"robot{suffix}"]["opacity"] = _valid("", "opacity", opacity, 1.0)
            styles[f"robot{suffix}"]["opacity_2d"] = _valid("", "opacity", get(f"{prefix}_ROBOT_OPACITY_2D", opacity),
                                                            1.0)
            for field in ("opacity", "opacity_2d"):
                if styles[f"robot{suffix}"][field]:
                    styles[f"robot{suffix}"]["previous_" + field] = styles[f"robot{suffix}"][field]
        for item, name in (("flange_axes", "SHOW_TCP_AXES"), ("tcp_axes", "SHOW_TOOL_AXES"),
                           ("tcp_marker", "SHOW_TOOL_TIP")):
            value = get(name + suffix.upper(), get(name) if suffix else None)
            if value is not None:
                styles[item + suffix]["visible"] = bool(value)
        if get("SHOW_JOINT_CENTERS") is not None:
            styles["joint_centers" + suffix]["visible"] = bool(get("SHOW_JOINT_CENTERS"))
    for item, name in (("world_axes", "SHOW_WORLD_AXES"), ("scale_bar", "SHOW_SCALE_BAR"),
                       ("points", "SHOW_POINTS"), ("points_path", "SHOW_POINTS")):
        if get(name) is not None:
            styles[item]["visible"] = bool(get(name))
    hidden = get("LEGEND_HIDDEN") or []
    renamed = {"sim": ("sim", "sim_pen")}
    for key in hidden if isinstance(hidden, list) else ():
        for item in renamed.get(key, (key,)):
            if item in styles and "visible" in styles[item]:
                styles[item]["visible"] = False
    if get("SHOW_PLOT") is False:  # The old switch for all of the Plotter's layers.
        for group, _, items in GROUPS:
            if group in ("drawing", "toolpath", "run"):
                for item in items:
                    styles[item.key]["visible"] = False


def load_panel(saved, legacy=None):
    """Panel state (corner, collapsed, collapsed groups, what each group's eye brings back)
    from saved VIEW_PANEL."""
    state = {"corner": "top_left", "collapsed": False, "collapsed_groups": [], "group_restore": {}}
    if legacy is not None and getattr(legacy, "SHOW_VIEW_SETTINGS", None) is False:
        state["collapsed"] = True
    if isinstance(saved, dict):
        if saved.get("corner") in CORNERS:
            state["corner"] = saved["corner"]
        state["collapsed"] = bool(saved.get("collapsed", state["collapsed"]))
        groups = saved.get("collapsed_groups", [])
        state["collapsed_groups"] = [g for g in groups if g in GROUP_KEYS] if isinstance(groups, list) else []
        restore = saved.get("group_restore", {})
        for group, keys in restore.items() if isinstance(restore, dict) else ():
            if group in GROUP_KEYS and isinstance(keys, list):
                state["group_restore"][group] = [k for k in keys if k in GROUP_ITEMS[group]]
    return state


def eye_icon(open_eye, size=16):
    """An open eye (group shown) or a closed one (group hidden)."""
    pixmap = QPixmap(size, size)
    pixmap.fill(Qt.transparent)
    p = QPainter(pixmap)
    p.setRenderHint(QPainter.Antialiasing)
    color = QColor(235, 240, 245) if open_eye else QColor(150, 155, 160)
    p.setPen(QPen(color, 1.5))
    mid, l, r = size / 2, 1.5, size - 1.5
    lower = QPainterPath(QPointF(l, mid)); lower.quadTo(QPointF(mid, mid + size * 0.55), QPointF(r, mid))
    if open_eye:
        upper = QPainterPath(QPointF(l, mid)); upper.quadTo(QPointF(mid, mid - size * 0.55), QPointF(r, mid))
        p.drawPath(upper); p.drawPath(lower)
        p.setBrush(color); p.drawEllipse(QPointF(mid, mid), size * 0.15, size * 0.15)
    else:
        p.drawPath(lower)
        for x, dx in ((mid - size * 0.28, -1.5), (mid, 0.0), (mid + size * 0.28, 1.5)):  # Lashes.
            y = mid + size * 0.2 if x != mid else mid + size * 0.27
            p.drawLine(QPointF(x, y), QPointF(x + dx, y + size * 0.17))
    p.end()
    return QIcon(pixmap)


def xray_icon(xray, size=18):
    """X-ray (2026-12-16): an orange line across a grey box, over it (on: lines show through the
    robot) or cut where it passes behind it (off)."""
    pixmap = QPixmap(size, size)
    pixmap.fill(Qt.transparent)
    p = QPainter(pixmap)
    p.setRenderHint(QPainter.Antialiasing)
    box = QRectF(size * 0.3, size * 0.2, size * 0.4, size * 0.6)
    line = QColor(255, 140, 64)
    p.setPen(QPen(line, 2.0, Qt.SolidLine, Qt.RoundCap))
    y = size * 0.55
    if not xray:  # Behind the box: only the parts either side show.
        p.drawLine(QPointF(1.5, y), QPointF(box.left(), y))
        p.drawLine(QPointF(box.right(), y), QPointF(size - 1.5, y))
    p.setPen(QPen(QColor(235, 240, 245), 1.2))
    p.setBrush(QColor(150, 155, 160, 110 if xray else 255))
    p.drawRoundedRect(box, 2, 2)
    if xray:  # Over the box.
        p.setPen(QPen(line, 2.0, Qt.SolidLine, Qt.RoundCap))
        p.drawLine(QPointF(1.5, y), QPointF(size - 1.5, y))
    p.end()
    return QIcon(pixmap)


# ----- Swatches -----
def paint_marker(painter, marker, center, size, color):
    """One marker of `marker` type, `size` px across, at `center` (QPointF)."""
    path, stroke = marker_path(marker, [center], size)
    _draw_marker_path(painter, path, stroke, color)


def marker_path(marker, centers, size):
    """(QPainterPath of all markers, stroked?) for a list of QPointF centres."""
    path = QPainterPath()
    r = size / 2.0
    for c in centers:
        x, y = c.x(), c.y()
        if marker in ("dot", "circle"):
            path.addEllipse(QPointF(x, y), r, r)
        elif marker == "square":
            path.addRect(QRectF(x - r * 0.85, y - r * 0.85, r * 1.7, r * 1.7))
        elif marker == "diamond":
            path.addPolygon(QPolygonF([QPointF(x, y - r), QPointF(x + r, y), QPointF(x, y + r), QPointF(x - r, y)]))
            path.closeSubpath()
        elif marker == "triangle":
            path.addPolygon(QPolygonF([QPointF(x, y - r), QPointF(x + r * 0.9, y + r * 0.7),
                                       QPointF(x - r * 0.9, y + r * 0.7)]))
            path.closeSubpath()
        elif marker == "cross":
            d = r * 0.75
            path.moveTo(x - d, y - d); path.lineTo(x + d, y + d)
            path.moveTo(x - d, y + d); path.lineTo(x + d, y - d)
        else:  # plus
            path.moveTo(x - r, y); path.lineTo(x + r, y)
            path.moveTo(x, y - r); path.lineTo(x, y + r)
    return path, marker in ("circle", "cross", "plus")


def _draw_marker_path(painter, path, stroke, color):
    if stroke:
        painter.setPen(QPen(color, 2.0))
        painter.setBrush(Qt.NoBrush)
    else:
        painter.setPen(Qt.NoPen)
        painter.setBrush(color)
    painter.drawPath(path)


class Swatch(QWidget):
    """An item's colour boxes or icon; a hidden item gets an X over it."""
    W, H = 28, 16

    def __init__(self, item, style, parent=None):
        super().__init__(parent)
        self.item, self.style = item, style
        self.part_colors = []  # The Tool item with 3D parts: their colours (the first three are shown).
        self.setFixedSize(self.W, self.H)

    def paintEvent(self, _event):
        painter = QPainter(self)
        try:
            painter.setRenderHint(QPainter.Antialiasing)
            self._paint(painter)
            if not self.style.get("visible", True) or (self.item.kind == "robot" and not self._opacity()):
                painter.setPen(QPen(QColor(255, 255, 255), 2))
                painter.drawLine(QPointF(2, 2), QPointF(self.W - 2, self.H - 2))
                painter.drawLine(QPointF(2, self.H - 2), QPointF(self.W - 2, 2))
        finally:
            painter.end()

    def _opacity(self):
        return self.style.get(getattr(self, "opacity_field", "opacity"), 1.0)

    def _paint(self, p):
        kind, s, mid = self.item.kind, self.style, self.H / 2
        if kind == "dual":
            base = rgba(s["color"])
            for index, rgb in enumerate((base[:3], light_shade(base))):
                p.fillRect(QRectF(1 + index * 13, 2, 12, 12), QColor.fromRgbF(*rgb))
        elif self.part_colors:
            for index, color in enumerate(self.part_colors[:3]):
                p.fillRect(QRectF(1 + index * 9, 2, 8, 12), QColor(color))
        elif kind in ("line",):
            p.fillRect(QRectF(1, mid - 2, self.W - 2, 4), QColor(s["color"]))
        elif kind == "gradient":
            for k in range(int(self.W - 2)):
                p.fillRect(QRectF(1 + k, mid - 3, 1, 6), QColor.fromRgbF(k / max(self.W - 3, 1), 0.0, 0.0))
        elif kind == "marker":
            paint_marker(p, s["marker"], QPointF(self.W / 2, mid), min(s["size"], 12.0), QColor(s["color"]))
        elif kind == "ball":
            p.setPen(Qt.NoPen); p.setBrush(QColor(s["color"]))
            p.drawEllipse(QPointF(self.W / 2, mid), 5, 5)
        elif kind == "axes" or self.item.key == "world_axes":
            for index, color in enumerate(("#ff3333", "#33ff33", "#4d80ff")):
                p.setPen(QPen(QColor(color), 2))
                ends = (QPointF(self.W / 2 + 10, mid), QPointF(self.W / 2, mid - 7), QPointF(self.W / 2 - 7, mid + 6))
                p.drawLine(QPointF(self.W / 2, mid), ends[index])
        elif kind == "robot":
            alpha = max(self._opacity(), 0.25)
            p.setPen(Qt.NoPen); p.setBrush(QColor.fromRgbF(0.82, 0.84, 0.86, alpha))
            p.drawRoundedRect(QRectF(9, 1, 7, 9), 2, 2)
            p.drawRoundedRect(QRectF(13, 3, 10, 4), 2, 2)
            p.setBrush(QColor.fromRgbF(0.34, 0.36, 0.38, 1.0))
            p.drawRect(QRectF(6, 10, 13, 5))
        elif kind == "grid":
            p.setPen(QPen(QColor(s["color"]), 1))
            for k in range(4):
                p.drawLine(QPointF(4 + k * 6, 2), QPointF(4 + k * 6, self.H - 2))
            for k in range(3):
                p.drawLine(QPointF(2, 3 + k * 5), QPointF(self.W - 2, 3 + k * 5))
        elif self.item.key == "scale_bar":
            p.setPen(QPen(QColor(235, 240, 245), 2))
            p.drawLine(QPointF(3, mid + 2), QPointF(self.W - 3, mid + 2))
            for x in (3, self.W / 2, self.W - 3):
                p.drawLine(QPointF(x, mid - 2), QPointF(x, mid + 5))


class ItemRow(QWidget):
    """One item: swatch and name. Left click toggles it; right click opens its menu."""

    def __init__(self, panel, item):
        super().__init__()
        self.panel, self.item = panel, item
        layout = QHBoxLayout(self)
        layout.setContentsMargins(14, 0, 0, 0); layout.setSpacing(6)
        self.swatch = Swatch(item, panel.styles[item.key])
        self.label = QLabel(item.label)
        if item.kind == "robot":  # Room for 100 %, so the panel keeps its width.
            self.label.setMinimumWidth(self.label.fontMetrics().horizontalAdvance(item.label + "  100%") + 4)
        layout.addWidget(self.swatch); layout.addWidget(self.label, 1)
        self.setCursor(Qt.PointingHandCursor)
        self.setToolTip(item.tooltip + ("\nClick: hide (0 %) or back to the previous opacity. Right click: opacity."
                                        if item.kind == "robot" else
                                        "\nClick: show or hide. Right click: style." if len(KIND_FIELDS[item.kind]) > 1
                                        else "\nClick: show or hide."))
        self.setAccessibleName(item.label)
        self.refresh()

    def refresh(self):
        style = self.panel.styles[self.item.key]
        self.swatch.style = style
        self.swatch.opacity_field = self.panel.opacity_field(self.item.key)
        text = self.item.label
        if self.item.kind == "robot":
            text += f"  {round(style[self.swatch.opacity_field] * 100)}%"
        self.label.setText(text)
        hidden = not self.panel.is_shown(self.item.key)
        self.label.setStyleSheet("color: rgb(140, 145, 150);" if hidden else "")
        self.swatch.update()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.panel.toggle(self.item.key)
            event.accept()
        elif event.button() == Qt.RightButton:
            self.panel.open_menu(self.item.key, self.mapToGlobal(event.position().toPoint()))
            event.accept()
        else:
            super().mousePressEvent(event)


class InstanceRow(QWidget):
    """One surface under its group: click shows or hides just that one; right click opens the style all share."""

    def __init__(self, panel, group, entry):
        super().__init__()
        self.panel, self.group, self.entry = panel, group, entry
        layout = QHBoxLayout(self)
        layout.setContentsMargins(14, 0, 0, 0); layout.setSpacing(4)
        self.eye = QLabel(); self.label = QLabel(entry["label"])
        self.eye.setPixmap(eye_icon(entry["visible"]).pixmap(14, 14))
        style = "" if entry["visible"] else "color: rgb(140, 145, 150);"
        if entry.get("selected"):
            style = "color: #ffe533; font-weight: 600;"
        self.label.setStyleSheet(style)
        layout.addWidget(self.eye); layout.addWidget(self.label, 1)
        self.setCursor(Qt.PointingHandCursor)
        self.setAccessibleName(entry["label"])
        self.setToolTip("Click: show or hide this one. Right click: the style of all of them.")

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            # After this event: the rows are rebuilt, this one too.
            QTimer.singleShot(0, lambda panel=self.panel, group=self.group, key=self.entry["key"]:
                              panel.instance_clicked.emit(group, key))
            event.accept()
        elif event.button() == Qt.RightButton:
            self.panel.open_menu(GROUP_ITEMS[self.group][0], self.mapToGlobal(event.position().toPoint()))
            event.accept()
        else:
            super().mousePressEvent(event)


class StyleEditor(QWidget):
    """The controls of an item's style menu."""

    def __init__(self, panel, key):
        super().__init__()
        self.panel, self.key = panel, key
        item = ITEMS[key]
        style = panel.styles[key]
        fields = KIND_FIELDS[item.kind]
        grid = QGridLayout(self)
        grid.setContentsMargins(10, 8, 10, 8)
        title = QLabel(f"<b>{item.label}</b>")
        grid.addWidget(title, 0, 0, 1, 3)
        row = 1
        self.controls = {}
        if "opacity" in fields:
            field = panel.opacity_field(key)
            slider = QSlider(Qt.Horizontal); slider.setRange(0, 100); slider.setValue(round(style[field] * 100))
            value = QLabel(f"{slider.value()}%"); value.setMinimumWidth(36)
            slider.valueChanged.connect(lambda v, label=value, f=field: (label.setText(f"{v}%"),
                                                                         panel.set_style(key, **{f: v / 100.0})))
            name = "Opacity" + (" (2D)" if field == "opacity_2d" else " (3D)" if item.kind == "robot" else "")
            grid.addWidget(QLabel(name), row, 0); grid.addWidget(slider, row, 1); grid.addWidget(value, row, 2)
            self.controls["opacity"] = slider
            row += 1
        if "color" in fields:
            button = QPushButton()
            button.setFixedWidth(60)
            self._paint_color_button(button, style["color"])
            button.clicked.connect(lambda: self._pick_color(button))
            grid.addWidget(QLabel("Base colour" if item.kind == "dual" else "Colour"), row, 0)
            grid.addWidget(button, row, 1, 1, 2, Qt.AlignLeft)
            self.controls["color"] = button
            row += 1
        if "width" in fields:
            spin = QDoubleSpinBox(); spin.setRange(0.5, 12.0); spin.setSingleStep(0.5); spin.setSuffix(" px")
            spin.setValue(style["width"])
            spin.valueChanged.connect(lambda v: panel.set_style(key, width=v))
            grid.addWidget(QLabel("Line width"), row, 0); grid.addWidget(spin, row, 1, 1, 2)
            self.controls["width"] = spin
            row += 1
        if "marker" in fields:
            combo = QComboBox()
            for marker, text in MARKERS:
                combo.addItem(text, marker)
            combo.setCurrentIndex(MARKER_KEYS.index(style["marker"]))
            combo.currentIndexChanged.connect(lambda _: panel.set_style(key, marker=combo.currentData()))
            grid.addWidget(QLabel("Marker"), row, 0); grid.addWidget(combo, row, 1, 1, 2)
            self.controls["marker"] = combo
            row += 1
        if "size" in fields:
            spin = QDoubleSpinBox(); spin.setRange(1.0, 40.0); spin.setSingleStep(1.0)
            spin.setDecimals(1 if item.kind == "ball" else 0)
            spin.setSuffix(" mm" if item.kind == "ball" else " px")
            spin.setValue(style["size"])
            spin.valueChanged.connect(lambda v: panel.set_style(key, size=v))
            grid.addWidget(QLabel("Radius" if item.kind == "ball" else "Size"), row, 0)
            grid.addWidget(spin, row, 1, 1, 2)
            self.controls["size"] = spin
            row += 1
        # The Tool item: the colour of each 3D part (tool data, saved in the tool's tool.json).
        self.part_buttons = []
        parts = panel.tool_part_colors() if key.startswith("tool_box") and panel.tool_part_colors else []
        if parts:
            grid.addWidget(QLabel("<b>Parts</b>"), row, 0, 1, 3)
            row += 1
        for index, (name, color) in enumerate(parts):
            button = QPushButton()
            button.setFixedWidth(60)
            button.setAccessibleName(f"Colour of {name}")
            self._paint_color_button(button, color)
            button.clicked.connect(lambda _=False, b=button, i=index: self._pick_part_color(b, i))
            grid.addWidget(QLabel(name), row, 0); grid.addWidget(button, row, 1, 1, 2, Qt.AlignLeft)
            self.part_buttons.append(button)
            row += 1
        reset = QPushButton("Reset to default")
        reset.clicked.connect(self._reset)
        grid.addWidget(reset, row, 0, 1, 3)
        self.controls["reset"] = reset

    @staticmethod
    def _paint_color_button(button, color):
        button.setStyleSheet(f"QPushButton {{ background: {color}; border: 1px solid #888; min-height: 18px; }}")
        button.setToolTip(color)

    def _pick_color(self, button):
        color = QColorDialog.getColor(QColor(self.panel.styles[self.key]["color"]), self.panel, "Colour")
        if color.isValid():
            self._paint_color_button(button, color.name())
            self.panel.set_style(self.key, color=color.name())

    def _pick_part_color(self, button, index):
        color = QColorDialog.getColor(QColor(button.toolTip()), self.panel, "Colour")
        if color.isValid():
            self._paint_color_button(button, color.name())
            self.panel.set_tool_part_color(index, color.name())

    def _reset(self):
        defaults = ITEMS[self.key].defaults
        self.panel.set_style(self.key, **copy.deepcopy(defaults))
        menu = self.panel.menu
        if menu is not None:
            menu.close()


class ViewPanel(QFrame):
    """Collapsible groups of view items over the view; drag the header to move, it snaps to corners."""
    style_changed = Signal(str)  # Item key.
    instance_clicked = Signal(str, object)  # (group, key) of one surface.
    instances_shown = Signal(str, bool)  # (group, show): the eye of a group of single things (surfaces).

    def __init__(self, parent, top_right_offset=0):
        super().__init__(parent)
        # The Tool item's part colours: () -> [(file name, colour)] and (index, colour) -> None,
        # set by the window (Tool tab); None without a tool.
        self.tool_part_colors = None
        self.set_tool_part_color = None
        self.setObjectName("viewPanel")
        self.styles = default_styles()
        self.state = load_panel(None)
        self.mode = "3d"  # Robot opacity is kept per camera mode.
        self.menu = None
        self.top_right_offset = top_right_offset  # Room under the 3D / 2D switch in the top-right corner.
        self._drag = None
        self._apply_background()
        outer = QVBoxLayout(self)
        outer.setContentsMargins(8, 6, 8, 8); outer.setSpacing(2)
        header = QWidget(); header.setObjectName("viewPanelHeader")
        header.setCursor(Qt.OpenHandCursor)
        header.setToolTip("Drag to move; it snaps to the nearest corner.")
        h = QHBoxLayout(header); h.setContentsMargins(0, 0, 0, 0); h.setSpacing(4)
        self.collapse_button = QToolButton(); self.collapse_button.setAutoRaise(True)
        self.collapse_button.setAccessibleName("Collapse the View panel")
        self.collapse_button.clicked.connect(lambda: self.set_collapsed(not self.state["collapsed"]))
        title = QLabel("<b>View</b>")
        h.addWidget(self.collapse_button); h.addWidget(title, 1)
        header.installEventFilter(self)
        title.installEventFilter(self)
        self.header = header
        outer.addWidget(header)
        self.body = QWidget()
        body_layout = QVBoxLayout(self.body); body_layout.setContentsMargins(0, 2, 0, 0); body_layout.setSpacing(1)
        self.group_buttons, self.group_bodies, self.group_eyes, self.rows = {}, {}, {}, {}
        self.instances, self.instance_rows = {}, {}  # Per group: its single things (surfaces).
        for group, title_text, items in GROUPS:
            head = QWidget()
            head_layout = QHBoxLayout(head); head_layout.setContentsMargins(0, 0, 0, 0); head_layout.setSpacing(0)
            eye = QToolButton(); eye.setAutoRaise(True); eye.setFixedSize(22, 20)
            eye.setToolTip(f"Show or hide everything in {title_text}.")
            eye.setAccessibleName(f"Show or hide {title_text}")
            eye.clicked.connect(lambda _=False, g=group: self.toggle_group(g))
            button = QToolButton(); button.setAutoRaise(True)
            button.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
            button.setText(title_text)
            button.setAccessibleName(f"{title_text} group")
            button.clicked.connect(lambda _=False, g=group: self.set_group_collapsed(g, g not in self.collapsed_groups()))
            head_layout.addWidget(button); head_layout.addWidget(eye); head_layout.addStretch(1)
            body_layout.addWidget(head)
            self.group_eyes[group] = eye
            group_body = QWidget()
            g_layout = QVBoxLayout(group_body); g_layout.setContentsMargins(8, 0, 0, 2); g_layout.setSpacing(1)
            for item in items:
                row = ItemRow(self, item)
                g_layout.addWidget(row)
                self.rows[item.key] = row
                if group in INSTANCE_GROUPS:
                    row.hide()  # Its things have the rows (set_instances); it holds only their style.
            body_layout.addWidget(group_body)
            self.group_buttons[group], self.group_bodies[group] = button, group_body
        self.scroll = QScrollArea()
        self.scroll.setWidget(self.body)
        self.scroll.setWidgetResizable(True)
        self.scroll.setFrameShape(QFrame.NoFrame)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        # The scroll bar, when the list is longer than the view, on the left (2026-12-16): the panel
        # sits at the 3D view's top left, so it stays at the view's edge, away from the robot. The
        # rows keep their own left-to-right layout.
        self.scroll.setLayoutDirection(Qt.RightToLeft)
        self.body.setLayoutDirection(Qt.LeftToRight)
        self.scroll.setStyleSheet("QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }")
        outer.addWidget(self.scroll)
        parent.installEventFilter(self)
        self._show_state()

    # ----- Appearance -----
    def _apply_background(self):
        # No box behind the panel (2026-12-12): the items sit straight on the view.
        self.setStyleSheet(
            "#viewPanel { background: transparent; }"
            "#viewPanel QLabel { color: white; }"
            "#viewPanel QToolButton { color: white; border: none; font-weight: bold; }")

    def _show_state(self):
        collapsed = self.state["collapsed"]
        self.scroll.setVisible(not collapsed)
        self.collapse_button.setArrowType(Qt.RightArrow if collapsed else Qt.DownArrow)
        for group, button in self.group_buttons.items():
            folded = group in self.collapsed_groups()
            self.group_bodies[group].setVisible(not folded)
            button.setArrowType(Qt.RightArrow if folded else Qt.DownArrow)
        for group in self.group_eyes:
            self._refresh_eye(group)
        self.place()

    def set_instances(self, group, entries):
        """The group's own things (surfaces), one row each: dicts with key, label, visible, selected."""
        if self.instances.get(group, []) == entries:
            return
        self.instances[group] = entries
        layout = self.group_bodies[group].layout()
        for row in self.instance_rows.pop(group, []):
            layout.removeWidget(row)
            row.hide()
            row.deleteLater()
        rows = self.instance_rows[group] = [InstanceRow(self, group, entry) for entry in entries]
        for row in rows:
            layout.addWidget(row)
            row.show()  # Now, not at the next event: place() leaves hidden rows out of the height.
        self._refresh_eye(group)
        self.place()

    # ----- State -----
    def load(self, styles, state):
        self.styles = styles
        self.state = {**load_panel(None), **state}
        for group in INSTANCE_GROUPS:  # Each surface has its own switch; an older "all hidden" is dropped.
            for key in GROUP_ITEMS[group]:
                self.styles[key]["visible"] = True
        for row in self.rows.values():
            row.refresh()
        self._show_state()

    def style_settings(self):
        return copy.deepcopy(self.styles)

    def panel_settings(self):
        return copy.deepcopy(self.state)

    def collapsed_groups(self):
        return self.state["collapsed_groups"]

    def set_collapsed(self, collapsed):
        self.state["collapsed"] = bool(collapsed)
        self._show_state()

    def set_group_collapsed(self, group, collapsed):
        groups = [g for g in self.state["collapsed_groups"] if g != group]
        if collapsed:
            groups.append(group)
        self.state["collapsed_groups"] = groups
        self._show_state()

    def opacity_field(self, key):
        return "opacity_2d" if ITEMS[key].kind == "robot" and self.mode == "2d" else "opacity"

    def set_mode(self, mode):
        self.mode = mode
        for key, item in ITEMS.items():
            if item.kind == "robot":
                self.rows[key].refresh()
        for group in self.group_eyes:
            self._refresh_eye(group)

    def set_tool_part_colors(self, colors):
        """The Tool items' swatches: one box per 3D part (at most three), or the item's own colour
        for a tool without parts (colors empty)."""
        for key, row in self.rows.items():
            if key.startswith("tool_box") and row.swatch.part_colors != list(colors):
                row.swatch.part_colors = list(colors)
                row.swatch.update()

    def set_style(self, key, **changes):
        style = self.styles[key]
        for field, value in changes.items():
            if field in style:
                style[field] = _valid(key, field, value, style[field])
        self.rows[key].refresh()
        self._refresh_eye(GROUP_OF[key])
        self.style_changed.emit(key)

    def is_shown(self, key):
        """Visible, or for a robot body: above 0 % in the current camera mode."""
        style = self.styles[key]
        if ITEMS[key].kind == "robot":
            return style[self.opacity_field(key)] > 0
        return style.get("visible", True)

    def show(self, key, shown):
        style = self.styles[key]
        if ITEMS[key].kind == "robot":
            field = self.opacity_field(key)
            if shown and not style[field]:
                self.set_style(key, **{field: style["previous_" + field] or ITEMS[key].defaults[field]})
            elif not shown and style[field]:
                self.set_style(key, **{field: 0.0, "previous_" + field: style[field]})
        elif "visible" in style and style["visible"] != bool(shown):
            self.set_style(key, visible=bool(shown))

    def toggle(self, key):
        self.show(key, not self.is_shown(key))

    def group_shown(self, group):
        if group in INSTANCE_GROUPS:
            return any(entry["visible"] for entry in self.instances.get(group, []))
        return any(self.is_shown(key) for key in GROUP_ITEMS[group])

    def toggle_group(self, group):
        """Hide everything in the group, or bring back what was shown before (all, if nothing is known)."""
        if group in INSTANCE_GROUPS:
            self.instances_shown.emit(group, not self.group_shown(group))
            return
        if self.group_shown(group):
            shown = [key for key in GROUP_ITEMS[group] if self.is_shown(key)]
            self.state["group_restore"][group] = shown
            for key in shown:
                self.show(key, False)
        else:
            for key in self.state["group_restore"].pop(group, None) or GROUP_ITEMS[group]:
                self.show(key, True)

    def _refresh_eye(self, group):
        eye = self.group_eyes.get(group)
        if eye is not None:
            shown = self.group_shown(group)
            eye.setIcon(eye_icon(shown))
            eye.setChecked(False)
            eye.setProperty("shown", shown)

    def open_menu(self, key, global_pos=None):
        """The item's style menu (returned, for tests); shown at `global_pos` if given."""
        if self.menu is not None:
            self.menu.close()
        menu = QMenu(self)
        action = QWidgetAction(menu)
        editor = StyleEditor(self, key)
        action.setDefaultWidget(editor)
        menu.addAction(action)
        menu.editor = editor
        self.menu = menu
        if global_pos is not None:
            menu.popup(global_pos)
        return menu

    # ----- Position -----
    def place(self):
        """Fit the panel to its content (at most the view's height) and move it to its corner."""
        parent = self.parentWidget()
        if parent is None:
            return
        corner = self.state["corner"]
        top = PANEL_MARGIN + (self.top_right_offset if corner == "top_right" else 0)
        available = max(80, parent.height() - top - PANEL_MARGIN)
        for body in self.group_bodies.values():
            body.layout().activate()
        self.body.layout().activate()
        content = self.header.sizeHint().height() + 14
        if not self.state["collapsed"]:
            content += self.body.sizeHint().height() + 4
        self.scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff if content <= available else Qt.ScrollBarAsNeeded)
        self.setFixedSize(self.panel_width(), min(content, available))
        x = PANEL_MARGIN if corner.endswith("left") else parent.width() - self.width() - PANEL_MARGIN
        y = top if corner.startswith("top") else parent.height() - self.height() - PANEL_MARGIN
        self.move(max(0, x), max(0, y))
        self.raise_()

    def panel_width(self):
        """The same width whatever is folded or collapsed: the widest row of all groups."""
        rows = [row.sizeHint().width() for row in self.rows.values()]
        heads = [eye.parentWidget().sizeHint().width() for eye in self.group_eyes.values()]
        content = max(rows + heads + [self.header.sizeHint().width()]) + 8  # + item indent.
        scrollbar = self.scroll.verticalScrollBar().sizeHint().width()
        margins = self.layout().contentsMargins()
        return content + scrollbar + margins.left() + margins.right() + 4

    def snap(self):
        """Move to the corner nearest the panel's centre."""
        parent = self.parentWidget()
        centre = self.geometry().center()
        left = centre.x() < parent.width() / 2
        top = centre.y() < parent.height() / 2
        self.state["corner"] = ("top" if top else "bottom") + ("_left" if left else "_right")
        self.place()

    def eventFilter(self, watched, event):
        if watched is self.parentWidget() and event.type() == QEvent.Resize:
            self.place()
        elif watched in (self.header,) or (isinstance(watched, QLabel) and watched.parent() is self.header):
            if event.type() == QEvent.MouseButtonPress and event.button() == Qt.LeftButton:
                self._drag = event.globalPosition().toPoint() - self.pos()
                self.header.setCursor(Qt.ClosedHandCursor)
                return True
            if event.type() == QEvent.MouseMove and self._drag is not None:
                parent = self.parentWidget()
                target = event.globalPosition().toPoint() - self._drag
                target.setX(min(max(0, target.x()), max(0, parent.width() - self.width())))
                target.setY(min(max(0, target.y()), max(0, parent.height() - self.height())))
                self.move(target)
                return True
            if event.type() == QEvent.MouseButtonRelease and self._drag is not None:
                self._drag = None
                self.header.setCursor(Qt.OpenHandCursor)
                self.snap()
                return True
        return super().eventFilter(watched, event)
