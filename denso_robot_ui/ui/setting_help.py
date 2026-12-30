"""One setting per row with its effect (Plotter tab, 2026-12-17).

A row is: label, field and a short effect tag ("Accuracy ↑ Speed ↓"). Hovering over any of them
shows a card (a ? button of its own until 2026-12-18): what the setting does, its effect, the normal value, what it needs, and what the robot tests
showed. A row whose setting can't be used now shows why in place of its tag ("Needs Blend
moves"). Texts are in PLOTTER_HELP, keyed by the name the row is added with.
"""
from __future__ import annotations

from html import escape
import textwrap

from PySide6.QtCore import QCoreApplication
from PySide6.QtWidgets import QDoubleSpinBox, QGridLayout, QLabel, QWidget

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
    "paper_on": ("", "What the pen draws on: the level paper at Paper height (tilted by Tilt X / Y), or a "
                 "flat surface taught on the Surface tab.",
                 "On a surface the pen stays perpendicular to it; the workspace's X and Y are the robot's X and Y "
                 "tilted onto the surface, through the paper sheet's centre.", "Paper height and Tilt",
                 "A surface with at least 3 points, tilted at most 80°. Paper height and Tilt are the surface's "
                 "then.", "Not yet plotted on the robot."),
    "pen_axis": ("", "The tool axis that points into the paper. The pen tip is the TCP set on the Tool tab.", "", "",
                 "Set and locked by the tool's Orientation (Tool tab); with Free it is chosen here.", ""),
    "pen_z": ("", "The pen tip's Z target. Lower the pen onto the paper with it, then press Calibrate.", "", "",
              "The jog steps move the target, or the robot in Execute, straight away and never check the "
              "paper or the ground, so the pen can always reach the paper. The robot's self-collision guard "
              "still checks them.", ""),
    "turn_to_axis": ("", "Turns the tool so that its axis set on the Tool tab (Orientation) points straight "
                     "down, the pen tip staying where it is.", "Simulate: the target turns. Execute: the robot "
                     "turns from where it is.", "", "A tool Orientation other than Free (Tool tab).", ""),
    "calibrate": ("Accuracy ↑", "Sets the tool's length along the pen so that the pen tip is at Paper height "
                  "where it touches the paper.", "Every plot's pen height follows it. Execute: from the "
                  "robot's pen tip; Simulate: from the target's.", "",
                  "Lower the pen onto the paper first (Pen Z).",
                  "Calibrate after every pen or holder change: a remount moved the pen tip 7.6 mm (2026-12-17)."),
    "pen_up_height": ("Speed ↓", "Height of the pen above the paper on travel moves between lines.",
                      "Lower is quicker; too low may drag the pen on uneven paper.", "5 mm", "", ""),
    "safe_height": ("", "Height above the paper where the plot starts and ends.", "", "30 mm", "", ""),
    # Toolpath: speed and smoothness
    "draw_speed": ("Speed ↑ Accuracy ↓", "Top pen speed on the paper; curves and corners may be slower.",
                   "Faster cuts corners more: a 90° corner is cut about 1 mm at 80 mm/s (10%) and 3–5 mm at "
                   "160–240 mm/s.", "", "", "Corner cuts measured on paper, 2026-12-17 (C3)."),
    "travel_speed": ("Speed ↑", "Speed of pen-up moves between lines and to the start and end.",
                     "Below its lowest speed: Draw (the draw speed), one speed for the whole plot. A different travel "
                     "speed sends every move with a speed share, which the controller sends more slowly.",
                     "Draw", "",
                     "A plot with a different travel speed took 48% longer than planned (2026-12-17, B12)."),
    "acceleration": ("Speed ↑ Accuracy ↓", "Acceleration and deceleration while plotting.",
                     "Lower is smoother and keeps arcs and corners closer to the drawing; higher is quicker. Below "
                     "the lowest value: Auto, then Draw.", "",
                     "Auto is the controller's own: very slow at low speeds. Draw: the same % of the "
                     "robot's maximum as the draw speed (draw 5% gives acceleration 5%).", ""),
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
                  "Used only where the toolpath fits the drawing with lines and arcs: Free curves off, Rotate pen "
                  "along line, and with Free curves the parts drawn while the pen turns (Turn pen while drawing "
                  "with Skip unreachable lines). Lines and arcs of the drawing itself are drawn exactly. N/A: "
                  "nothing uses it now.", ""),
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
    "split_curve": ("Accuracy ↑", "A free curve ends where the drawing's curve segments meet at a turn sharper "
                    "than this, and a new one starts.", "Lower: corners between curves stay sharper, but more free "
                    "curves (the controller keeps 20) and more joins. Higher: one free curve runs through the corner "
                    "and rounds it off. Joins between a curve and a line or arc always end the free curve.", "40°",
                    "Needs Free curves; not used with Rotate pen along line.",
                    "Not yet compared on paper (11.5 T28)."),
    "corner_stops": ("Accuracy ↑ Speed ↓", "The arm stops at corners sharper than the angle: joins between moves "
                     "that turn more than it.", "Corners exact, but slower. Off: the controller rounds corners a "
                     "little, more at higher speed. The angle is used also with the box off: Round corners at sharp "
                     "corners rounds them, Rotate pen along line turns the pen on the spot there.",
                     "Off, 40°", "Stopping needs Blend moves; Corner rounding replaces it.",
                     "A 90° corner at 10%: about 1 mm cut without the stop, sharp with it, +0.4 s (2026-12-17, C3)."),
    "corner_rounding": ("Smoothness ↑", "Sharp corners are sent with DENSO numeric pass @n: the arm starts the "
                        "blend before the corner and passes it at the distance set, without stopping.",
                        "A controlled, even rounding instead of a stop or the controller's own blending. The distance "
                        "is how far the pen passes from a 90° corner, in steps of 0.35 mm (@1–@100); measured on paper "
                        "at 10%: 1.0 mm at @3, 3.5 mm at @10. At: sharp corners only (sharper than the angle in Stop "
                        "corners sharper than) or every join on the paper.", "Off, 1.06 mm (@3), sharp corners",
                        "Needs Blend moves.", "@1–@3 at every join looked the same as plain blending (2026-12-15)."),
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
    # Other: special pens
    "rotate_along": ("Flat nibs, Speed ↓", "The pen turns about its own axis to keep one angle to the line, "
                     "for a pen whose tip isn't round.",
                     "Lines (Move L) only; at sharp corners the arm stops and turns the pen on the spot.", "Off",
                     "Turns off both Turn pen settings, Lift pen to change arm configuration, Free curves, Arcs and Lines.",
                     "VerticalHolder drew the gear with 6507° of pen turning in 257 s at 10% (2026-12-17, V4)."),
    # Other: diagnostics
    "show_search": ("Generate ↓", "Watch Generate try the pen angles in the 3D view.",
                    "Much slower than normal.", "Off", "", ""),
    # Limits
    "speed_limit": ("", "Draw speed, Travel speed and Acceleration go up to 20% of the robot's maximum; their "
                    "sliders end there.", "Off: up to 100%; faster, corners and arcs less accurate.", "On", "", ""),
    "command_list": ("", "Shows every request the plot will send to the controller, in order. Nothing is sent.",
                     "", "", "Needs a toolpath.", ""),
}


CARD_LINE_CHARS = 60  # Help cards break their lines at about this many characters.


def _wrapped(title, text):
    """A card paragraph: `title` in bold (if any), then `text`, broken into lines of about
    CARD_LINE_CHARS (a tooltip would otherwise show each paragraph as one long line)."""
    head = f"{title}: " if title else ""
    lines = textwrap.wrap(head + text, CARD_LINE_CHARS) or [""]
    html = "<br>".join(escape(line) for line in lines)
    if head:
        html = f"<b>{escape(title)}:</b>" + html[len(escape(title)) + 1:]
    return html


def help_html(key, reason=None):
    """The help card of setting `key`, as rich text, its lines broken at about CARD_LINE_CHARS
    (user, 2026-12-18). `reason`: why it can't be used now, shown first."""
    tag, what, effect, normal, needs, robot = PLOTTER_HELP[key]
    lines = [f"<p><i>{_wrapped(_tr('Not available'), _tr(reason))}</i></p>"] if reason else []
    lines.append(f"<p>{_wrapped('', _tr(what))}</p>")
    effect = ". ".join(_tr(text) for text in (tag, effect) if text)
    for title, text in ((_tr("Effect"), effect),
                        (_tr("Normal"), normal), (_tr("Needs"), needs), (_tr("On the robot"), robot)):
        if text:
            lines.append(f"<p>{_wrapped(title, _tr(text))}</p>")
    if "↑" in tag or "↓" in tag:
        lines.append(f"<p><i>{_wrapped('', _tr('The arrows: the effect of turning it on, or of a higher value.'))}</i></p>")
    return "<qt>" + "".join(lines) + "</qt>"


class SettingsForm:
    """One setting per row in `grid`: label (column 0), field (1) and, with `tags`, an effect tag
    (2). The setting's card (help_html: its effect too) shows on hovering over the row (user,
    2026-12-18; a ? button of its own before). The Toolpath page has no tags, to be narrower
    (user, 2026-12-18): there a setting that can't be used says why in its card.

    A field without a label (a checkbox, a button) starts in the label column. Without tags a
    field spans the tag column too. Tags stay on one line (user, 2026-12-17)."""

    LABEL, FIELD, TAG = 0, 1, 2

    def __init__(self, grid: QGridLayout, tags=True):
        self.grid = grid
        self.show_tags = tags
        self.row = grid.rowCount() if grid.count() else 0
        self.tags = {}  # widget -> RowEntry (set_usable)
        grid.setColumnStretch(self.FIELD, 1)

    def section(self, title):
        label = QLabel(title)
        label.setStyleSheet(SECTION_STYLE)
        self.grid.addWidget(label, self.row, self.LABEL, 1, 3)
        self.row += 1
        return label

    def add(self, label, widget, key):
        """A setting row."""
        span = 1 if self.show_tags else 2
        if label is None:
            self.grid.addWidget(widget, self.row, self.LABEL, 1, 1 + span)
        else:
            if not isinstance(label, QWidget):
                label = QLabel(label)
            self.grid.addWidget(label, self.row, self.LABEL)
            self.grid.addWidget(widget, self.row, self.FIELD, 1, span)
        tag = None
        if self.show_tags:
            tag = QLabel(_tr(PLOTTER_HELP[key][0]))
            tag.setStyleSheet(TAG_STYLE)
            tag.setObjectName(f"tag_{key}")
            self.grid.addWidget(tag, self.row, self.TAG)
        entry = RowEntry(key, tag, [w for w in (label, widget, tag) if w is not None])
        entry.show_card()
        self.tags[widget] = entry
        self.row += 1


class RowEntry:
    """A settings row for set_usable: its key, its tag (or None) and the widgets that show its card."""

    def __init__(self, key, tag, widgets):
        self.key, self.tag, self.widgets = key, tag, widgets
        self.text = tag.text() if tag is not None else ""

    def show_card(self, reason=None):
        card = help_html(self.key, reason)
        for widget in self.widgets:
            for one in [widget] + widget.findChildren(QWidget):
                one.setToolTip(card)


class NotApplicableSpin(QDoubleSpinBox):
    """A number field that shows "N/A" while its setting has no effect (set_usable), keeping
    its value for when it has (user, 2026-12-18)."""

    def __init__(self):
        super().__init__()
        self._na, self._suffix = False, ""

    def setSuffix(self, suffix):
        self._suffix = suffix
        super().setSuffix("" if self._na else suffix)

    def set_not_applicable(self, na):
        if na != self._na:
            self._na = na
            super().setSuffix("" if na else self._suffix)  # Shows the text again.

    def not_applicable(self):
        return self._na

    def textFromValue(self, value):
        return _tr("N/A") if self._na else super().textFromValue(value)


class LabelledSpin(QDoubleSpinBox):
    """A number field with words for some values (`labels`: value -> text), shown without the
    unit: Plot acceleration's Same as draw speed (-1) and Auto (0) (2026-12-18)."""

    def __init__(self):
        super().__init__()
        self.labels, self._unit = {}, ""
        self.valueChanged.connect(lambda *_: self._show_unit())

    def setSuffix(self, suffix):
        self._unit = suffix
        self._show_unit()

    def setValue(self, value):
        super().setValue(value)
        self._show_unit()  # Also when set with signals blocked (settings, units change).

    def _label(self, value):
        return next((text for key, text in self.labels.items() if abs(value - key) < 1e-9), None)

    def _show_unit(self):
        super().setSuffix("" if self._label(self.value()) is not None else self._unit)

    def textFromValue(self, value):
        label = self._label(value)
        return label if label is not None else super().textFromValue(value)

    def valueFromText(self, text):
        for key, label in self.labels.items():
            if text.strip().lower() == label.lower():
                return key
        return super().valueFromText(text)

    def validate(self, text, pos):
        from PySide6.QtGui import QValidator
        typed = text.strip().lower()
        for label in self.labels.values():
            if typed and label.lower().startswith(typed):
                return (QValidator.Acceptable if typed == label.lower() else QValidator.Intermediate), text, pos
        return super().validate(text, pos)


def set_usable(form_tags, widget, usable, reason=""):
    """Enable `widget`; when it can't be used, its tag (if any) and its card say why (and a
    NotApplicableSpin shows "N/A")."""
    widget.setEnabled(usable)
    if isinstance(widget, NotApplicableSpin):
        widget.set_not_applicable(not usable)
    entry = form_tags.get(widget)
    if entry is None:
        return
    blocked = not usable and bool(reason)
    if entry.tag is not None:
        entry.tag.setText(_tr(reason) if blocked else entry.text)
        entry.tag.setStyleSheet(REASON_STYLE if blocked else TAG_STYLE)
    entry.show_card(reason if blocked else None)
