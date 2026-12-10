"""Reusable value row: name, limits, a slider with an "actual" marker, target and actual
boxes, optional jog step buttons (+10, +1, −1, −10) and a reset-to-actual button.

The mouse wheel changes a value only with Ctrl (small step) or Shift (big step); without
a modifier the wheel scrolls the surrounding scroll area.
"""
from __future__ import annotations

from PySide6.QtCore import QLocale, QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import (QDoubleSpinBox, QFrame, QHBoxLayout, QLabel, QLineEdit, QSlider, QStyle,
                               QStyleOptionSlider, QToolButton)

ACTUAL_COLOR = QColor(255, 159, 26)  # The live robot's value on the slider.
GROOVE_COLOR = QColor(150, 150, 158)
RESET_WIDTH = 24
JOG_STEPS = (10.0, 1.0, -1.0, -10.0)  # Jog step buttons, left of reset (mm or °).
SLIDER_MIN_WIDTH = 60
ROW_SPACING = 4


def value_box_width(widget):
    """Width of the target and actual boxes (the same in every row): what a spin box needs
    for the longest joint (-360.00 °) or Cartesian (-650.0 mm) value in the current style."""
    key = (widget.font().key(), widget.style().name())
    if key not in _BOX_WIDTHS:
        widths = []
        for decimals, suffix in ((2, " °"), (1, " mm")):
            sample = QDoubleSpinBox()  # Never shown: only measured.
            sample.setFont(widget.font())
            sample.setStyle(widget.style())
            sample.setRange(-999.0, 999.0)
            sample.setDecimals(decimals)
            sample.setSuffix(suffix)
            widths.append(sample.minimumSizeHint().width())
            sample.deleteLater()
        _BOX_WIDTHS[key] = max(widths) + 12
    return _BOX_WIDTHS[key]


_BOX_WIDTHS = {}


def wheel_steps(widget, event):
    """Whole wheel notches in `event` (touchpads accumulate), or 0 without Ctrl / Shift."""
    modifiers = event.modifiers()
    if not modifiers & (Qt.ControlModifier | Qt.ShiftModifier):
        return 0, None
    delta = event.angleDelta().y() or event.angleDelta().x()  # Some systems turn Shift+wheel sideways.
    rest = getattr(widget, "_wheel_rest", 0) + delta
    steps = int(rest / 120)
    widget._wheel_rest = rest - steps * 120
    return steps, "big" if modifiers & Qt.ShiftModifier else "small"


class ModifierSpinBox(QDoubleSpinBox):
    """Spin box whose wheel only changes the value with Ctrl (small) or Shift (big step)."""
    wheel_needs_modifier = True  # ui/wheel_guard.py: Ctrl / Shift + wheel works without a click.

    def __init__(self, small_step, big_step, parent=None):
        super().__init__(parent)
        self.small_step, self.big_step = float(small_step), float(big_step)
        self.setFocusPolicy(Qt.StrongFocus)  # The wheel does not take focus.

    def wheelEvent(self, event):
        steps, size = wheel_steps(self, event)
        if size is None:
            event.ignore()  # The scroll area scrolls.
            return
        if steps:
            self.setValue(self.value() + steps * (self.big_step if size == "big" else self.small_step))
        event.accept()


class MarkerSlider(QSlider):
    """Horizontal slider without the filled part, with an optional marker (the actual
    value) drawn under the handle and taller than it, so it shows when they overlap."""
    wheel_needs_modifier = True

    def __init__(self, small_step, big_step, parent=None):
        super().__init__(Qt.Horizontal, parent)
        self.small_step, self.big_step = int(small_step), int(big_step)
        self.setSingleStep(self.small_step)
        self.setPageStep(self.big_step)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setMinimumHeight(28)
        self._marker = None

    def marker(self):
        return self._marker

    def set_marker(self, value):
        """Slider value of the marker, or None to hide it."""
        value = None if value is None else int(round(value))
        if value != self._marker:
            self._marker = value
            self.update()

    def wheelEvent(self, event):
        steps, size = wheel_steps(self, event)
        if size is None:
            event.ignore()
            return
        if steps:
            self.setValue(self.value() + steps * (self.big_step if size == "big" else self.small_step))
        event.accept()

    def _x_for(self, value, groove, handle):
        span = groove.width() - handle.width()
        position = QStyle.sliderPositionFromValue(self.minimum(), self.maximum(),
                                                  min(max(value, self.minimum()), self.maximum()), span)
        return groove.left() + handle.width() / 2 + position

    def paintEvent(self, event):
        option = QStyleOptionSlider()
        self.initStyleOption(option)
        groove = self.style().subControlRect(QStyle.CC_Slider, option, QStyle.SC_SliderGroove, self)
        handle = self.style().subControlRect(QStyle.CC_Slider, option, QStyle.SC_SliderHandle, self)
        palette = self.palette()
        enabled = self.isEnabled()
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        middle = handle.center().y() + 0.5
        left = groove.left() + handle.width() / 2
        right = groove.right() - handle.width() / 2
        painter.setPen(Qt.NoPen)
        groove_color = QColor(GROOVE_COLOR)
        groove_color.setAlpha(170 if enabled else 80)
        painter.setBrush(groove_color)
        painter.drawRoundedRect(QRectF(left, middle - 2, right - left, 4), 2, 2)
        if self._marker is not None:
            x = self._x_for(self._marker, groove, handle)
            color = QColor(ACTUAL_COLOR)
            color.setAlpha(255 if enabled else 140)
            painter.setPen(QPen(color, 3, Qt.SolidLine, Qt.RoundCap))
            reach = handle.height() / 2 + 4
            painter.drawLine(QPointF(x, middle - reach), QPointF(x, middle + reach))
        radius = min(handle.width(), handle.height()) / 2 - 1
        fill = QColor(palette.color(palette.ColorRole.Highlight) if enabled else palette.color(palette.ColorRole.Mid))
        painter.setPen(QPen(palette.color(palette.ColorRole.Base), 2))
        painter.setBrush(fill)
        painter.drawEllipse(QPointF(handle.center().x() + 0.5, middle), radius, radius)
        if self.hasFocus():
            painter.setPen(QPen(fill, 1))
            painter.setBrush(Qt.NoBrush)
            painter.drawEllipse(QPointF(handle.center().x() + 0.5, middle), radius + 3, radius + 3)


class AxisRow(QFrame):
    """One joint or coordinate: name, minimum, slider, maximum, target, actual, reset.

    Only the slider stretches; every other part has a fixed width, the same in every
    row, so rows line up. When the row gets narrow the slider shrinks first (to
    SLIDER_MIN_WIDTH), then the minimum and maximum labels are hidden. `scale` converts
    values to the slider's integer steps.
    """
    reset_requested = Signal()   # Set the target to the actual value.
    step_requested = Signal(float)  # A jog step button: move by this much (row units).

    def __init__(self, name, low, high, *, decimals=2, suffix="", scale=1.0, small_step=1.0,
                 big_step=10.0, limit_suffix="", name_width=None, linked=False, steps=(), parent=None):
        super().__init__(parent)
        self.setObjectName("axisRow")
        self.scale = float(scale)
        self.decimals, self.suffix = decimals, suffix
        self.actual_value = None
        layout = QHBoxLayout(self)
        layout.setContentsMargins(4, 1, 4, 1)
        layout.setSpacing(ROW_SPACING)
        self.name_label = QLabel(name)
        self.name_label.setFixedWidth(name_width or self.fontMetrics().horizontalAdvance("J6") + 8)
        limit_width = self.fontMetrics().horizontalAdvance("-0000°") + 4
        self.minimum_label = QLabel(f"{low:g}{limit_suffix}")
        self.maximum_label = QLabel(f"{high:g}{limit_suffix}")
        for label, alignment in ((self.minimum_label, Qt.AlignRight), (self.maximum_label, Qt.AlignLeft)):
            label.setFixedWidth(limit_width)
            label.setAlignment(alignment | Qt.AlignVCenter)
            label.setStyleSheet("color:#777")
        self.slider = MarkerSlider(round(small_step * self.scale), round(big_step * self.scale))
        self.slider.setRange(round(low * self.scale), round(high * self.scale))
        self.slider.setMinimumWidth(SLIDER_MIN_WIDTH)
        self.spin = ModifierSpinBox(small_step, big_step)
        self.spin.setRange(low, high)
        self.spin.setDecimals(decimals)
        self.spin.setSuffix(suffix)
        self.spin.setAccessibleName(f"{name} target")
        box_width = value_box_width(self)
        self.spin.setFixedWidth(box_width)
        self.actual = QLineEdit("—")
        self.actual.setReadOnly(True)
        self.actual.setFixedWidth(box_width)
        self.actual.setAccessibleName(f"{name} actual")
        self.actual.setToolTip("Actual (live robot); also the orange mark on the slider.")
        self.reset = QToolButton()
        self.reset.setText("↺")
        self.reset.setToolTip(f"Set the {name} target to the actual value")
        self.reset.setAccessibleName(f"Reset {name} to actual")
        self.reset.setEnabled(False)
        self.reset.setFixedWidth(RESET_WIDTH)
        self.reset.clicked.connect(self.reset_requested.emit)
        unit = suffix.strip()
        self.step_buttons = [step_button(step, f"{name} {step:+g} {unit}") for step in steps]
        for button, step in zip(self.step_buttons, steps):
            button.clicked.connect(lambda _=False, value=step: self.step_requested.emit(value))
        for widget in (self.name_label, self.minimum_label):
            layout.addWidget(widget)
        layout.addWidget(self.slider, 1)
        for widget in (self.maximum_label, self.spin, self.actual, *self.step_buttons, self.reset):
            layout.addWidget(widget)
        self._limits_width = 2 * (limit_width + layout.spacing())
        if linked:  # The row keeps its slider and box in step itself.
            self.slider.valueChanged.connect(lambda value: self.spin.setValue(value / self.scale))
            self.spin.valueChanged.connect(lambda *_: self.sync_slider())

    def sync_slider(self):
        """Move the slider to the box's value without signals (after a blocked box update)."""
        self.slider.blockSignals(True)
        self.slider.setValue(round(self.spin.value() * self.scale))
        self.slider.blockSignals(False)

    def _with_limits_width(self):
        hint = super().minimumSizeHint().width()
        return hint if self.minimum_label.isVisibleTo(self) else hint + self._limits_width

    def minimumSizeHint(self):
        """Without the limit labels: they are hidden before the row would need more room."""
        hint = super().minimumSizeHint()
        if self.minimum_label.isVisibleTo(self):
            hint.setWidth(hint.width() - self._limits_width)
        return hint

    def resizeEvent(self, event):
        show = event.size().width() >= self._with_limits_width()
        if show != self.minimum_label.isVisibleTo(self):
            self.minimum_label.setVisible(show)
            self.maximum_label.setVisible(show)
        super().resizeEvent(event)

    def set_actual(self, value):
        """The live robot's value (None: unknown): actual box, slider marker, reset button."""
        value = None if value is None else float(value)
        if value == self.actual_value and value is not None:
            return  # Called on every feedback (20–50 Hz): nothing to redraw.
        self.actual_value = value
        if value is None:
            self.actual.setText("—")
            self.slider.set_marker(None)
        else:
            # Locale format as in the spin boxes (no group separator). Was two throw-away
            # QDoubleSpinBox widgets per call, about 1 ms (code review 2026-12-10).
            locale = QLocale(); locale.setNumberOptions(QLocale.OmitGroupSeparator)
            self.actual.setText(locale.toString(value, "f", 1) + self.suffix)
            self.actual.setToolTip(f"Actual (live robot): {locale.toString(value, 'f', 4)}{self.suffix}. "
                                   "Also the orange mark on the slider.")
            self.slider.set_marker(value * self.scale)
        self.reset.setEnabled(value is not None)



def step_button(step, name):
    """A jog step button as wide as the reset button: "+10", "+1", "−1", "−10"."""
    button = QToolButton()
    button.setText(f"{'+' if step > 0 else '−'}{abs(step):g}")
    font = QFont(button.font())
    font.setPointSizeF(max(6.5, font.pointSizeF() - 1.5))
    button.setFont(font)
    button.setFixedWidth(RESET_WIDTH)
    button.setAccessibleName(f"Jog {name}")
    button.setToolTip(f"Jog {name}")
    return button


class AxisHeader(QFrame):
    """A line that lines up with AxisRow columns: a title where the row names are, an
    optional widget over the target and actual boxes, and an optional button in the
    reset column."""

    def __init__(self, title, widget=None, button=None, step_columns=len(JOG_STEPS), parent=None):
        super().__init__(parent)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(4, 1, 4, 1)
        layout.setSpacing(ROW_SPACING)
        self.title = QLabel(title)
        layout.addWidget(self.title)
        layout.addStretch(1)
        if widget is not None:
            widget.setFixedWidth(2 * value_box_width(self) + ROW_SPACING)
            layout.addWidget(widget)
        layout.addSpacing(step_columns * (RESET_WIDTH + ROW_SPACING))  # Over the jog step buttons.
        if button is not None:
            button.setFixedWidth(RESET_WIDTH)
            layout.addWidget(button)
        else:
            layout.addSpacing(RESET_WIDTH)
