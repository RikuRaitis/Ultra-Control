"""One setting per row with its effect and a ? button (Plotter tab, 2026-12-17).

A row is: label, field, a short effect tag ("Accuracy ↑ Speed ↓") and a ? button. The ? shows a
card: what the setting does, its effect, the normal value, what it needs, and what the robot tests
showed. A row whose setting can't be used now shows why in place of its tag ("Needs Blend
moves"). Texts are in PLOTTER_HELP, keyed by the name the row is added with.
"""
from __future__ import annotations

from html import escape

from PySide6.QtCore import QCoreApplication, QPoint
from PySide6.QtWidgets import QGridLayout, QLabel, QToolButton, QToolTip, QWidget

TAG_STYLE = "color: palette(placeholder-text); font-size: 85%;"
REASON_STYLE = TAG_STYLE + " font-style: italic;"
SECTION_STYLE = "font-weight: 600; padding-top: 6px;"


def _tr(text):
    return QCoreApplication.translate("PlotterHelp", text)


# key: (effect tag, what it does, effect, normal, needs / used with, robot tests). "" leaves a line out.
PLOTTER_HELP = {
    # Layout
    "x": ("", "The drawing's centre (the middle of its ink) along robot X.", "", "", "",
          "Shift + drag in the 3D view moves the drawing."),
    "y": ("", "The drawing's centre (the middle of its ink) along robot Y.", "", "", "", ""),
    "rotation": ("", "The drawing's rotation about Z. At 90° the drawing's width runs along robot Y.", "", "", "",
                 "Shift + right-drag in the 3D view rotates the drawing."),
    "scale": ("", "The drawing's size, % of its size in the file (mm).", "Larger: longer plot, may leave the reach.",
              "100%", "", "Shift + wheel in the 3D view scales the drawing."),
    # Paper
    "paper": ("", "A paper sheet in the 3D view, to see that the drawing fits on the real paper.",
              "None: a visual aid only. The toolpath and the plot don't use it.", "", "", ""),
    "paper_x": ("", "The paper's centre along robot X.", "", "", "", ""),
    "paper_y": ("", "The paper's centre along robot Y.", "", "", "", ""),
    "paper_rotation": ("", "The paper's rotation about Z: 0° has the short side along robot X.", "", "", "", ""),
    "paper_height": ("", "The pen tip's Z on the paper, given by hand.",
                     "Every pen-down point is at this height. Calibrate sets the pen length to match it.", "", "", ""),
    "tilt_x": ("", "Tilt of the paper (and the drawing) about X, for paper that isn't flat on the table.", "",
               "0°", "", ""),
    "tilt_y": ("", "Tilt of the paper (and the drawing) about Y.", "", "0°", "", ""),
    "pen_axis": ("", "The tool axis that points into the paper. The pen tip is the TCP set on the Tool tab.", "", "",
                 "Set and locked by the tool's Orientation (Tool tab); with Free it is chosen here.", ""),
    "pen_z": ("", "The pen tip's Z target. Lower the pen onto the paper with it, then press Calibrate.", "", "",
              "The jog steps here never check the ground, so the pen can always reach the paper.", ""),
    "calibrate": ("Accuracy ↑", "Sets the tool's length along the pen so that the pen tip is at Paper height "
                  "where it touches the paper.", "Every plot's pen height follows it.", "",
                  "Lower the pen onto the paper first (Pen Z).",
                  "Calibrate after every pen or holder change: a remount moved the pen tip 7.6 mm (2026-12-17)."),
    "pen_up_height": ("Speed ↓", "Height of the pen above the paper on travel moves between lines.",
                      "Lower is quicker; too low may drag the pen on uneven paper.", "5 mm", "", ""),
    "safe_height": ("", "Height above the paper where the plot starts and ends.", "", "30 mm", "", ""),
    # Toolpath: speed and smoothness
    "draw_speed": ("Speed ↑ Accuracy ↓", "Top pen speed on the paper; curves and corners may be slower.",
                   "Faster cuts corners more: a 90° corner is cut about 1 mm at 80 mm/s (10%) and 3–5 mm at "
                   "160–240 mm/s.", "", "", "Corner cuts measured on paper, 2026-12-17 (C3)."),
    "travel_speed": ("Speed ↑", "Speed of pen-up moves between lines and to the start and end.", "", "",
                     "Used only with Same as draw speed off.", ""),
    "same_speed": ("Speed ↑", "Pen-up moves use the draw speed.",
                   "One speed for the whole plot. A different travel speed sends every move with a speed share, "
                   "which the controller sends more slowly.", "On",
                   "", "A plot with a different travel speed took 48% longer than planned (2026-12-17, B12)."),
    "acceleration": ("Speed ↑ Accuracy ↓", "Acceleration and deceleration while plotting.",
                     "Lower is smoother and keeps arcs and corners closer to the drawing; higher is quicker.",
                     "", "Auto (0) is the controller's own: very slow at low speeds.", ""),
    "units": ("", "Shows speeds in mm/s or as % of the robot's maximum (what the controller takes).",
              "Switching converts the values.", "mm/s", "", ""),
    "blend_moves": ("Speed ↑ Smoothness ↑", "Moves along a line flow into each other without stopping.",
                    "Off stops after every move: slow and jerky, only for troubleshooting.", "On", "", ""),
    "blend_pen_changes": ("No visible effect", "The pen lands and lifts while it moves (DENSO numeric pass @1) "
                          "instead of stopping on the paper.", "Meant to avoid ink dots.", "Off",
                          "Needs Blend moves.",
                          "No ink dots with it off or on; no visible difference on paper (2026-12-17, C1/C2)."),
    "return_to_start": ("", "After the last line the arm moves back to the start position at the safe height.",
                        "Adds the move back (not in the estimated plot time).", "On", "", ""),
    # Accuracy
    "tolerance": ("Speed ↑ Accuracy ↓", "How far the robot's lines and arcs may deviate from the "
                  "drawing.", "Larger gives fewer, longer moves and a steadier pen; 0 keeps every point.", "0.2 mm",
                  "Used when Free curves is off, and by Rotate pen along line.", ""),
    "free_curves": ("Accuracy ↑ Smoothness ↑", "Drawing curves become smooth free curves (Move S) through points "
                    "on the curve, within 0.05 mm.", "One smooth move per curve. Off: curves become lines and arcs within "
                    "Tolerance, and the arm may stop between them.", "On",
                    "Not used with Rotate pen along line (lines only).",
                    "Free curves matched the drawing on paper (2026-12-15)."),
    "arc_moves": ("Accuracy ↑", "Circular arcs become arc moves (Move C).",
                  "Off with Free curves: arcs are part of the free curve; off without: arcs become lines.", "On",
                  "Not used with Rotate pen along line.",
                  "A circle as Move C was slightly rounder than as one free curve, same time (2026-12-15)."),
    "line_moves": ("", "Straight lines in the drawing become line moves (Move L).",
                   "Off (for testing): they are drawn as free curves too. Pen down, pen up and travel are always Move L.",
                   "On", "Can be off only with Free curves. Not used with Rotate pen along line.", ""),
    "sharp_corner": ("", "A join that turns more than this is a sharp corner.",
                     "Free curves end there; with Stop at sharp corners or Corner rounding at sharp corners the arm "
                     "stops or rounds there; Rotate pen along line turns the pen on the spot there.", "40°",
                     "", ""),
    "corner_stops": ("Accuracy ↑ Speed ↓", "The arm stops at corners sharper than Sharp corner.",
                     "Corners exact, but slower. Off: the controller rounds corners a little, more at higher speed.",
                     "Off", "Needs Blend moves; Corner rounding replaces it.",
                     "A 90° corner at 10%: about 1 mm cut without the stop, sharp with it, +0.4 s (2026-12-17, C3)."),
    "corner_rounding": ("Smoothness ↑", "Sharp corners are sent with DENSO numeric pass @n: the arm starts the "
                        "blend before the corner and passes it at Corner distance, without stopping.",
                        "A controlled, even rounding instead of a stop or the controller's own blending.", "Off",
                        "Needs Blend moves.", "@1–@3 at every join looked the same as plain blending (2026-12-15)."),
    "corner_distance": ("", "How far the pen passes from a 90° corner, in steps of 0.35 mm (@1–@100).",
                        "Measured on paper at 10%: 1.0 mm at @3, 3.5 mm at @10.", "1.06 mm (@3)",
                        "Needs Corner rounding.", ""),
    "apply_at": ("", "Sharp corners: @n only where the drawing turns more than Sharp corner. Every join: at every "
                 "join on the paper.", "", "Sharp corners", "Needs Corner rounding.", ""),
    "high_path_accuracy": ("No clear effect", "The controller's High path accuracy mode.",
                           "Meant to keep the pen closer to the path.", "",
                           "The same setting as on the Settings tab.",
                           "No clear gain at corners at 10–30% (2026-12-17, C3)."),
    # Reach
    "skip_unreachable": ("Reach ↑", "Every line is drawn as far as the robot reaches and goes on where it comes "
                         "back within reach. The parts left out are red in the 3D view.",
                         "Draws what it can; off, a drawing with any unreachable part can't be plotted.", "Off", "",
                         "80–97% drawn at the edge of reach, no error (2026-12-17, B10, H1–H3)."),
    "turn_up": ("Reach ↑ Speed ↓", "Where no single pen angle reaches everything, the pen turns between lines.",
                "Reaches more; turning takes time, and lines drawn at different angles meet exactly only if the "
                "tool offset is exact.", "Off", "Not used with Rotate pen along line.",
                "With Skip unreachable lines: 96.5% drawn against 84.4% (2026-12-17, H2)."),
    "turn_drawing": ("Reach ↑ Speed ↓", "Where no single angle reaches a whole line, the pen turns while "
                     "drawing it instead of lifting.", "Reaches more; that line is drawn with lines (Move L) only, "
                     "more slowly.", "Off", "Not used with Rotate pen along line.",
                     "96.5% drawn in one piece (2026-12-17, H3)."),
    "change_config": ("Reach ↑ Speed ↓", "Where a line can't go on in the arm's configuration (J5 would pass "
                      "0°), the pen lifts, the arm changes configuration and the pen comes down again.",
                      "Draws lines that would stop the robot; costs a pen lift each time.", "Off",
                      "Not used with Rotate pen along line.",
                      "A line through J5 = 0° stops the robot with error 607F (2026-12-17)."),
    # Special pens
    "rotate_along": ("Flat nibs, Speed ↓", "The pen turns about its own axis to keep one angle to the line, "
                     "for a pen whose tip isn't round.",
                     "Lines (Move L) only; at sharp corners the arm stops and turns the pen on the spot.", "Off",
                     "Turns off both Turn pen settings, Lift pen to change arm configuration, Free curves, Arcs and Lines.",
                     "VerticalHolder drew the gear with 6507° of pen turning in 257 s at 10% (2026-12-17, V4)."),
    # Diagnostics
    "show_search": ("Generate ↓", "Watch Generate try the pen angles in the 3D view.",
                    "Much slower than normal.", "Off", "", ""),
    "command_list": ("", "Shows every request the plot will send to the controller, in order. Nothing is sent.",
                     "", "", "Needs a toolpath.", ""),
}


def help_html(key):
    """The ? card of setting `key`, as rich text."""
    tag, what, effect, normal, needs, robot = PLOTTER_HELP[key]
    lines = [f"<p>{escape(_tr(what))}</p>"]
    effect = ". ".join(_tr(text) for text in (tag, effect) if text)
    for title, text in ((_tr("Effect"), effect),
                        (_tr("Normal"), normal), (_tr("Needs"), needs), (_tr("On the robot"), robot)):
        if text:
            lines.append(f"<p><b>{escape(title)}:</b> {escape(_tr(text))}</p>")
    if "↑" in tag or "↓" in tag:
        lines.append(f"<p><i>{escape(_tr('The arrows: the effect of turning it on, or of a higher value.'))}</i></p>")
    return "<qt>" + "".join(lines) + "</qt>"


class HelpButton(QToolButton):
    """A ? that shows a setting's card on click (and on hover)."""

    def __init__(self, key, parent=None):
        super().__init__(parent)
        self.key = key
        self.setText("?")
        self.setAutoRaise(True)
        self.setAccessibleName(f"Help: {key}")
        self.setToolTip(help_html(key))
        self.clicked.connect(self.show_help)

    def show_help(self):
        QToolTip.showText(self.mapToGlobal(QPoint(self.width(), 0)), help_html(self.key), self)


class SettingsForm:
    """One setting per row in `grid`: label (column 0), field (1), effect tag (2), ? (3).

    A field without a label (a checkbox, a button) starts in the label column. Without tags a
    field spans the tag column too. Tags stay on one line (user, 2026-12-17)."""

    LABEL, FIELD, TAG, HELP = 0, 1, 2, 3

    def __init__(self, grid: QGridLayout, tags=True):
        self.grid = grid
        self.show_tags = tags
        self.row = grid.rowCount() if grid.count() else 0
        self.tags = {}  # widget -> (tag label, its normal text)
        grid.setColumnStretch(self.FIELD, 1)

    def section(self, title):
        label = QLabel(title)
        label.setStyleSheet(SECTION_STYLE)
        self.grid.addWidget(label, self.row, self.LABEL, 1, 4)
        self.row += 1
        return label

    def add(self, label, widget, key):
        """A setting row; returns its ? button."""
        span = 1 if self.show_tags else 2
        if label is None:
            self.grid.addWidget(widget, self.row, self.LABEL, 1, 1 + span)
        else:
            if not isinstance(label, QWidget):
                label = QLabel(label)
            self.grid.addWidget(label, self.row, self.LABEL)
            self.grid.addWidget(widget, self.row, self.FIELD, 1, span)
        if self.show_tags:
            text = _tr(PLOTTER_HELP[key][0])
            tag = QLabel(text)
            tag.setStyleSheet(TAG_STYLE)
            tag.setObjectName(f"tag_{key}")
            self.grid.addWidget(tag, self.row, self.TAG)
            self.tags[widget] = (tag, text)
        button = HelpButton(key)
        self.grid.addWidget(button, self.row, self.HELP)
        self.row += 1
        return button


def set_usable(form_tags, widget, usable, reason=""):
    """Enable `widget`; when it can't be used, its tag says why."""
    widget.setEnabled(usable)
    entry = form_tags.get(widget)
    if entry is None:
        return
    tag, text = entry
    tag.setText(text if usable or not reason else _tr(reason))
    tag.setStyleSheet(TAG_STYLE if usable or not reason else REASON_STYLE)
