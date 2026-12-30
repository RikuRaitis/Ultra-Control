"""Text tab (user, 2026-12-18): write text, see the pen's strokes, send them to the Plotter.

The editor holds the text and its styles (font, size in mm, bold, italic, alignment, and for
outline fonts a fill pattern per letter); the
preview under it draws exactly the strokes the pen will draw (plotter/text.py), at paper
scale, with the text's size. Add to workspace puts the text in the Plotter's workspace as an
object (2026-12-29; before, Send to Plotter replaced the drawing), where placement, Generate and
Simulate work as for any drawing. Edit text (Plotter tab) opens a text object here; Update in
workspace then changes that object, keeping its placement.
"""
from __future__ import annotations

from PySide6.QtCore import QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QPainter, QPainterPath, QPen, QTextCharFormat, QTextCursor, QTextFormat
from PySide6.QtWidgets import (QButtonGroup, QComboBox, QDoubleSpinBox, QFileDialog, QFontComboBox, QGridLayout,
                               QHBoxLayout, QLabel, QPushButton, QSizePolicy, QSplitter, QTextEdit, QToolButton,
                               QVBoxLayout, QWidget)

from .. import config
from ..plotter.text import ALIGNS, FAMILIES, OUTLINE, Paragraph, Run, from_settings, layout, to_settings, to_svg
from ..plotter.text_fill import FILL_INSET_MM, FILL_NAMES, FILLS, MAX_INSET_MM, MIN_SPACING_MM
from ..plotter.workspace import text_name

FAMILY_PROPERTY = QTextFormat.UserProperty + 1  # "Sans", ..., or "outline:<font>".
SIZE_PROPERTY = QTextFormat.UserProperty + 2  # Cap height, mm.
FILL_PROPERTY = QTextFormat.UserProperty + 3  # A FILLS pattern (outline fonts).
FILL_SPACING_PROPERTY = QTextFormat.UserProperty + 4  # mm.
FILL_ANGLE_PROPERTY = QTextFormat.UserProperty + 5  # Degrees.
FILL_INSET_PROPERTY = QTextFormat.UserProperty + 6  # mm.
DEFAULT_FILL = {"fill": "none", "fill_spacing_mm": 1.0, "fill_angle_deg": 45.0, "fill_inset_mm": FILL_INSET_MM}
OUTLINE_ITEM = "Outline font"
# How the editor shows the single-line families (the pen strokes are in the preview).
SHOWN_AS = {"Sans": "Arial", "Serif": "Times New Roman", "Script": "Segoe Script", "Cursive": "Segoe Script",
            "Gothic": "Old English Text MT"}
DEFAULT_SIZE_MM = 10.0
TEXT_NAME = "Text.svg"  # The Plotter's drawing name for sent text.


def _shown_points(size_mm):
    """Editor point size for a cap height: readable at 1 mm and at a poster's 300 mm."""
    return max(8.0, min(28.0, 8.0 + size_mm * 0.6))


class StrokePreview(QWidget):
    """The pen strokes, fitted to the widget, with the text's size."""

    def __init__(self):
        super().__init__()
        self.result = None
        self.setMinimumSize(260, 160)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setAccessibleName("Text preview")

    def show_layout(self, result):
        self.result = result
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor(250, 250, 248))
        result = self.result
        if result is None or not result.strokes:
            painter.setPen(QColor(120, 120, 120))
            painter.drawText(self.rect(), Qt.AlignCenter, self.tr("Write text above: the pen's strokes show here."))
            return
        margin = 16.0
        width, height = max(result.width_mm, 1e-3), max(result.height_mm, 1e-3)
        scale = min((self.width() - 2 * margin) / width, (self.height() - 2 * margin - 18) / height)
        left = (self.width() - width * scale) / 2
        top = (self.height() - 18 - height * scale) / 2
        path = QPainterPath()
        for stroke in result.strokes:
            path.moveTo(QPointF(left + stroke[0, 0] * scale, top + (height - stroke[0, 1]) * scale))
            for x, y in stroke[1:]:
                path.lineTo(QPointF(left + x * scale, top + (height - y) * scale))
        painter.setPen(QPen(QColor(200, 200, 200), 1, Qt.DashLine))
        painter.drawRect(QRectF(left, top, width * scale, height * scale))
        painter.setPen(QPen(QColor(20, 20, 20), max(1.0, 0.4 * scale), Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        painter.drawPath(path)
        painter.setPen(QColor(90, 90, 90))
        painter.drawText(QRectF(0, self.height() - 20, self.width(), 18), Qt.AlignCenter,
                         self.tr("{w:.1f} × {h:.1f} mm").format(w=result.width_mm, h=result.height_mm))


class TextTab(QWidget):
    def __init__(self, window):
        super().__init__()
        self.window = window
        self.result = None
        self._updating = False
        outer = QVBoxLayout(self)

        # Toolbar in three rows (the side panel is narrow): font, line spacing; size, bold, italic,
        # alignment; fill.
        bar, bar2, bar3 = QHBoxLayout(), QHBoxLayout(), QHBoxLayout()
        self.family = QComboBox()
        self.family.addItems(list(FAMILIES) + [OUTLINE_ITEM])
        self.family.setAccessibleName("Font")
        self.family.setToolTip(self.tr(
            "Single-line fonts (Sans to Gothic): the pen draws each stroke once, like handwriting; best for "
            "most text. Outline font: one of this computer's fonts, traced round each letter: the pen draws "
            "every stroke's both edges, so it takes about twice as long; for large headings."))
        self.outline_font = QFontComboBox()
        self.outline_font.setAccessibleName("Outline font")
        self.outline_font.setEnabled(False)
        self.outline_font.setMaximumWidth(220)
        self.size = QDoubleSpinBox()
        self.size.setRange(1.0, 500.0); self.size.setDecimals(1); self.size.setSingleStep(1.0)
        self.size.setSuffix(" mm"); self.size.setValue(DEFAULT_SIZE_MM)
        self.size.setAccessibleName("Text size")
        self.size.setToolTip(self.tr("Height of a capital letter on the paper. The robot's reach limits how "
                                     "large the whole text can be: the Plotter shows what it can't reach."))
        self.bold = self._tool_button(self.tr("B"), self.tr("Bold"), bold=True)
        self.italic = self._tool_button(self.tr("I"), self.tr("Italic"), italic=True)
        self.aligns = QButtonGroup(self)
        align_buttons = []
        for number, (align, text) in enumerate(zip(ALIGNS, (self.tr("Left"), self.tr("Centre"), self.tr("Right")))):
            button = self._tool_button(text, self.tr("Align the line: {a}").format(a=text.lower()))
            self.aligns.addButton(button, number)
            align_buttons.append(button)
        align_buttons[0].setChecked(True)
        self.line_spacing = QDoubleSpinBox()
        self.line_spacing.setRange(0.5, 4.0); self.line_spacing.setDecimals(2); self.line_spacing.setSingleStep(0.1)
        self.line_spacing.setAccessibleName("Line spacing")
        self.line_spacing.setToolTip(self.tr("Space between lines: 1 is normal (baselines 1.6 capital heights "
                                             "apart, for the line's largest text)."))
        self.fill = QComboBox()
        for name in FILLS:
            self.fill.addItem(self.tr(FILL_NAMES[name]), name)
        self.fill.setAccessibleName("Fill")
        self.fill_spacing = QDoubleSpinBox()
        self.fill_spacing.setRange(MIN_SPACING_MM, 20.0); self.fill_spacing.setDecimals(1)
        self.fill_spacing.setSingleStep(0.1); self.fill_spacing.setSuffix(" mm")
        self.fill_spacing.setValue(DEFAULT_FILL["fill_spacing_mm"])
        self.fill_spacing.setAccessibleName("Fill spacing")
        self.fill_spacing.setToolTip(self.tr("Distance between the fill's lines (Solid: one pen line)."))
        self.fill_angle = QDoubleSpinBox()
        self.fill_angle.setRange(0.0, 179.0); self.fill_angle.setDecimals(0); self.fill_angle.setSingleStep(15.0)
        self.fill_angle.setSuffix(" °"); self.fill_angle.setValue(DEFAULT_FILL["fill_angle_deg"])
        self.fill_angle.setAccessibleName("Fill angle")
        self.fill_angle.setToolTip(self.tr("Direction of the fill's lines, from the text's baseline."))
        self.fill_inset = QDoubleSpinBox()
        self.fill_inset.setRange(0.0, MAX_INSET_MM); self.fill_inset.setDecimals(2); self.fill_inset.setSingleStep(0.05)
        self.fill_inset.setSuffix(" mm"); self.fill_inset.setValue(DEFAULT_FILL["fill_inset_mm"])
        self.fill_inset.setAccessibleName("Fill inset")
        self.fill_inset.setToolTip(self.tr("How far inside the letter's outline the fill's lines end "
                                           "(0: up to the outline, which covers their ends)."))
        for row, items in ((bar, ((self.tr("Font"), self.family), (None, self.outline_font),
                                  (self.tr("Line spacing"), self.line_spacing))),
                           (bar2, ((self.tr("Size"), self.size), (None, self.bold), (None, self.italic),
                                   *((None, b) for b in align_buttons))),
                           (bar3, ((self.tr("Fill"), self.fill), (self.tr("Spacing"), self.fill_spacing),
                                   (self.tr("Angle"), self.fill_angle), (self.tr("Inset"), self.fill_inset)))):
            for label, widget in items:
                if label:
                    row.addWidget(QLabel(label))
                row.addWidget(widget)
            row.addStretch()
            outer.addLayout(row)

        # The editor above the preview.
        split = QSplitter(Qt.Vertical)
        self.editor = QTextEdit()
        self.editor.setAcceptRichText(False)  # Pasted text takes the current style.
        self.editor.setAccessibleName("Text")
        self.editor.setPlaceholderText(self.tr("Write the text to plot here."))
        self.preview = StrokePreview()
        split.addWidget(self.editor); split.addWidget(self.preview)
        split.setSizes([200, 300])
        outer.addWidget(split, 1)

        # Status and actions.
        actions = QGridLayout()
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.send_button = QPushButton(self.tr("Add to workspace"))
        self.send_button.setToolTip(self.tr(
            "Add the text to the Plotter's workspace as a new object, beside the selected one. Place it, "
            "Generate and plot it in the Plotter tab."))
        self.update_button = QPushButton(self.tr("Update in workspace"))
        self.update_button.setToolTip(self.tr(
            "Change the text object opened with Edit text (Plotter tab) to this text; it keeps its place."))
        self.update_button.hide()
        self.editing = None  # The workspace text object opened with Edit text.
        self.save_button = QPushButton(self.tr("Save as SVG…"))
        self.save_button.setToolTip(self.tr("Save the pen strokes as an SVG drawing (mm)."))
        actions.addWidget(self.status, 0, 0)
        actions.addWidget(self.save_button, 0, 1)
        actions.addWidget(self.update_button, 0, 2)
        actions.addWidget(self.send_button, 0, 3)
        actions.setColumnStretch(0, 1)
        outer.addLayout(actions)

        self._restore()
        self._timer = QTimer(self, singleShot=True, interval=150)  # Lay out after typing pauses.
        self._timer.timeout.connect(self.refresh)
        self.editor.textChanged.connect(self._timer.start)
        self.editor.currentCharFormatChanged.connect(lambda *_: self._show_format())
        self.editor.cursorPositionChanged.connect(self._show_format)
        self.family.currentIndexChanged.connect(lambda *_: self._apply_family())
        self.outline_font.currentFontChanged.connect(lambda *_: self._apply_family())
        self.size.valueChanged.connect(lambda value: self._apply({SIZE_PROPERTY: float(value)}))
        self.bold.toggled.connect(lambda on: self._apply({"bold": on}))
        self.italic.toggled.connect(lambda on: self._apply({"italic": on}))
        self.fill.currentIndexChanged.connect(lambda *_: (self._show_fill_enabled(),
                                                          self._apply({"fill": self.fill.currentData()})))
        self.fill_spacing.valueChanged.connect(lambda value: self._apply({"fill_spacing_mm": float(value)}))
        self.fill_angle.valueChanged.connect(lambda value: self._apply({"fill_angle_deg": float(value)}))
        self.fill_inset.valueChanged.connect(lambda value: self._apply({"fill_inset_mm": float(value)}))
        self.aligns.idToggled.connect(lambda number, on: self._apply_align(number) if on else None)
        self.line_spacing.valueChanged.connect(lambda *_: self._timer.start())
        self.send_button.clicked.connect(self.send_to_plotter)
        self.update_button.clicked.connect(self.update_in_workspace)
        self.save_button.clicked.connect(self.save_svg)
        self._show_format()
        self.refresh()

    def _tool_button(self, text, tip, bold=False, italic=False):
        button = QToolButton()
        button.setText(text)
        button.setCheckable(True)
        button.setToolTip(tip)
        button.setAccessibleName(tip)
        font = button.font(); font.setBold(bold); font.setItalic(italic); button.setFont(font)
        return button

    # ----- Styles -----
    def _family_value(self):
        if self.family.currentText() == OUTLINE_ITEM:
            return OUTLINE + self.outline_font.currentFont().family()
        return self.family.currentText()

    def _char_format(self, family, size_mm, bold, italic, fill="none", fill_spacing_mm=1.0, fill_angle_deg=45.0,
                     fill_inset_mm=FILL_INSET_MM):
        fmt = QTextCharFormat()
        fmt.setProperty(FAMILY_PROPERTY, family)
        fmt.setProperty(SIZE_PROPERTY, float(size_mm))
        fmt.setProperty(FILL_PROPERTY, fill)
        fmt.setProperty(FILL_SPACING_PROPERTY, float(fill_spacing_mm))
        fmt.setProperty(FILL_ANGLE_PROPERTY, float(fill_angle_deg))
        fmt.setProperty(FILL_INSET_PROPERTY, float(fill_inset_mm))
        fmt.setFontFamilies([family[len(OUTLINE):] if family.startswith(OUTLINE) else SHOWN_AS.get(family, "Arial")])
        fmt.setFontPointSize(_shown_points(size_mm))
        fmt.setFontWeight(QFont.Bold if bold else QFont.Normal)
        fmt.setFontItalic(bool(italic))
        return fmt

    def _apply(self, change):
        """Change the selection's style (or the style typed next)."""
        if self._updating:
            return
        cursor = self.editor.textCursor()
        current = cursor.charFormat() if cursor.hasSelection() else self.editor.currentCharFormat()
        style = self._style_of(current)
        if SIZE_PROPERTY in change:
            style["size_mm"] = change[SIZE_PROPERTY]
        if "family" in change:
            style["family"] = change["family"]
        for key in ("bold", "italic", *DEFAULT_FILL):
            if key in change:
                style[key] = change[key]
        fmt = self._char_format(**style)
        if cursor.hasSelection():
            cursor.mergeCharFormat(fmt)
        self.editor.mergeCurrentCharFormat(fmt)
        self._timer.start()

    def _apply_family(self):
        self.outline_font.setEnabled(self.family.currentText() == OUTLINE_ITEM)
        self._show_fill_enabled()
        self._apply({"family": self._family_value()})

    def _show_fill_enabled(self):
        """Fill works on outline fonts only."""
        outline = self.family.currentText() == OUTLINE_ITEM
        self.fill.setEnabled(outline)
        self.fill_spacing.setEnabled(outline and self.fill.currentData() not in ("none", "solid"))
        self.fill_angle.setEnabled(outline and self.fill.currentData() not in ("none", "circles"))
        self.fill_inset.setEnabled(outline and self.fill.currentData() != "none")
        self.fill.setToolTip(self.tr(
            "Pattern inside the selected letters: the pen draws it first, then the letter's outline. "
            "Fill adds a lot of plot time.") if outline else self.tr("Fill needs an outline font."))

    def _apply_align(self, number):
        if self._updating:
            return
        align = (Qt.AlignLeft, Qt.AlignHCenter, Qt.AlignRight)[number]
        self.editor.setAlignment(align | Qt.AlignAbsolute)
        self._timer.start()

    def _style_of(self, fmt):
        family = fmt.property(FAMILY_PROPERTY)
        size = fmt.property(SIZE_PROPERTY)
        fill = fmt.property(FILL_PROPERTY)
        spacing = fmt.property(FILL_SPACING_PROPERTY)
        angle = fmt.property(FILL_ANGLE_PROPERTY)
        inset = fmt.property(FILL_INSET_PROPERTY)
        number = (int, float)
        return {"family": family if isinstance(family, str) and family else self._family_value(),
                "size_mm": float(size) if isinstance(size, (int, float)) and size else self.size.value(),
                "bold": fmt.fontWeight() >= QFont.Bold, "italic": fmt.fontItalic(),
                "fill": fill if fill in FILLS else DEFAULT_FILL["fill"],
                "fill_spacing_mm": float(spacing) if isinstance(spacing, number) and spacing
                else DEFAULT_FILL["fill_spacing_mm"],
                "fill_angle_deg": float(angle) if isinstance(angle, number) else DEFAULT_FILL["fill_angle_deg"],
                "fill_inset_mm": float(inset) if isinstance(inset, number) else DEFAULT_FILL["fill_inset_mm"]}

    def _show_format(self):
        """The toolbar follows the style at the cursor."""
        style = self._style_of(self.editor.currentCharFormat())
        self._updating = True
        try:
            family = style["family"]
            if family.startswith(OUTLINE):
                self.family.setCurrentText(OUTLINE_ITEM)
                self.outline_font.setCurrentFont(QFont(family[len(OUTLINE):]))
            else:
                self.family.setCurrentText(family if family in FAMILIES else "Sans")
            self.outline_font.setEnabled(family.startswith(OUTLINE))
            self.size.setValue(style["size_mm"])
            self.bold.setChecked(style["bold"])
            self.italic.setChecked(style["italic"])
            self.fill.setCurrentIndex(FILLS.index(style["fill"]))
            self.fill_spacing.setValue(style["fill_spacing_mm"])
            self.fill_angle.setValue(style["fill_angle_deg"])
            self.fill_inset.setValue(style["fill_inset_mm"])
            self._show_fill_enabled()
            align = self.editor.alignment()
            number = 1 if align & Qt.AlignHCenter else 2 if align & Qt.AlignRight else 0
            self.aligns.button(number).setChecked(True)
        finally:
            self._updating = False

    # ----- Text -----
    def paragraphs(self):
        """The editor's text as Paragraphs of Runs."""
        out = []
        block = self.editor.document().begin()
        while block.isValid():
            align = block.blockFormat().alignment()
            paragraph = Paragraph([], "center" if align & Qt.AlignHCenter else "right" if align & Qt.AlignRight
                                  else "left")
            iterator = block.begin()
            while not iterator.atEnd():
                fragment = iterator.fragment()
                if fragment.isValid():
                    style = self._style_of(fragment.charFormat())
                    paragraph.runs.append(Run(fragment.text(), **style))
                iterator += 1
            if not paragraph.runs:  # An empty line keeps the size it was written in.
                style = self._style_of(block.charFormat())
                paragraph.runs.append(Run("", **style))
            out.append(paragraph)
            block = block.next()
        return out

    def set_paragraphs(self, paragraphs, line_spacing=1.0):
        self.editor.clear()
        cursor = self.editor.textCursor()
        for number, paragraph in enumerate(paragraphs):
            if number:
                cursor.insertBlock()
            align = {"center": Qt.AlignHCenter, "right": Qt.AlignRight}.get(paragraph.align, Qt.AlignLeft)
            block = cursor.blockFormat(); block.setAlignment(align | Qt.AlignAbsolute); cursor.setBlockFormat(block)
            for run in paragraph.runs:
                fmt = self._char_format(run.family, run.size_mm, run.bold, run.italic, run.fill,
                                        run.fill_spacing_mm, run.fill_angle_deg, run.fill_inset_mm)
                cursor.setCharFormat(fmt)
                cursor.insertText(run.text, fmt)
        self.editor.setTextCursor(cursor)
        self.line_spacing.setValue(line_spacing)

    def refresh(self):
        """Lay the text out again: the preview and the status."""
        self.result = layout(self.paragraphs(), self.line_spacing.value())
        self.preview.show_layout(self.result)
        has_text = bool(self.result.strokes)
        self.send_button.setEnabled(has_text)
        self.save_button.setEnabled(has_text)
        if not has_text:
            self.status.setText(self.tr("No text to plot."))
            return
        length = sum(float(((s[1:] - s[:-1]) ** 2).sum(axis=1).__pow__(0.5).sum()) for s in self.result.strokes)
        text = self.tr("{w:.1f} × {h:.1f} mm, {n} strokes, {l:.0f} mm of line.").format(
            w=self.result.width_mm, h=self.result.height_mm, n=len(self.result.strokes), l=length)
        if self.result.missing:
            text += " " + self.tr("Not in the font, drawn as ?: {c}").format(c=self.result.missing)
        self.status.setText(text)

    def send_to_plotter(self):
        """Add to workspace: the text as a new workspace object."""
        self.refresh()
        if not self.result.strokes:
            return
        plotter = self.window.plotter
        paragraphs = self.paragraphs()
        obj = plotter.add_object_data(text_name(paragraphs), to_svg(self.result),
                                      text=to_settings(paragraphs, self.line_spacing.value()))
        if obj is not None:
            self.edit_object(obj, load=False)
            self.window.tabs.setCurrentWidget(plotter)

    def edit_object(self, obj, load=True):
        """Work on a workspace text object: Update in workspace changes it (`load`: its text into the editor)."""
        if load and obj.text is not None:
            paragraphs, spacing = from_settings(obj.text)
            self.set_paragraphs(paragraphs, spacing)
            self.refresh()
        self.editing = obj
        self.update_button.setVisible(True)
        self.update_button.setToolTip(self.tr("Change {name} in the workspace to this text; it keeps its "
                                              "place.").format(name=obj.name))

    def update_in_workspace(self):
        self.refresh()
        plotter = self.window.plotter
        if self.editing not in plotter.objects:
            self.editing = None
            self.update_button.hide()
            self.window.message("That text is no longer in the workspace; use Add to workspace")
            return
        if not self.result.strokes:
            return
        paragraphs = self.paragraphs()
        if plotter.update_object_data(self.editing, text_name(paragraphs), to_svg(self.result),
                                      text=to_settings(paragraphs, self.line_spacing.value())):
            self.window.tabs.setCurrentWidget(plotter)

    def save_svg(self):
        self.refresh()
        if not self.result.strokes:
            return
        path, _ = QFileDialog.getSaveFileName(self, self.tr("Save text as SVG"), "text.svg", "SVG (*.svg)")
        if not path:
            return
        try:
            with open(path, "wb") as file:
                file.write(to_svg(self.result))
        except OSError as exc:
            self.window.message(f"Text not saved: {exc}")
            return
        self.window.message(f"Text saved as {path}")

    # ----- Settings -----
    def _restore(self):
        paragraphs, spacing = from_settings(getattr(config, "TEXT_PLOT", None))
        self.line_spacing.setValue(spacing)
        if paragraphs:
            self.set_paragraphs(paragraphs, spacing)
        else:
            self.editor.setCurrentCharFormat(self._char_format("Sans", DEFAULT_SIZE_MM, False, False))

    def settings(self):
        return {"TEXT_PLOT": to_settings(self.paragraphs(), self.line_spacing.value())}
