"""Sliders for number fields (Plotter tab, user, 2026-12-18): each field gets a slider on its
left and stays editable on its right. A field's special values (N/A, Same as draw speed, Auto)
have places of their own at the slider's left end, before its lowest number: the first at the very
edge, each marked with a vertical line behind the bar and the handle (user, 2026-12-31; tinted zones
before)."""
from __future__ import annotations

from PySide6.QtCore import QEvent, QObject, QPointF, QSignalBlocker, QTimer, Qt
from PySide6.QtGui import QPainter, QPen
from PySide6.QtWidgets import (QAbstractSpinBox, QBoxLayout, QGridLayout, QHBoxLayout, QSlider, QStyle,
                               QStyleOptionSlider, QWidget)

from .setting_help import NotApplicableSpin

MAX_POSITIONS = 2000   # Slider positions for a field's numbers, at most (the step grows to fit).
ZONE_SHARE = 0.08      # From one special value to the next: this share of the numbers' positions.


class ZoneSlider(QSlider):
    """A horizontal slider with a line at each special value at its left end."""

    def __init__(self):
        super().__init__(Qt.Horizontal)
        self.marks = []  # Positions of the special values.
        self.setFocusPolicy(Qt.StrongFocus)
        self.setMinimumWidth(60)

    def x_of(self, position):
        """The handle's centre (pixels) at a slider position."""
        option = QStyleOptionSlider()
        self.initStyleOption(option)
        style = self.style()
        groove = style.subControlRect(QStyle.CC_Slider, option, QStyle.SC_SliderGroove, self)
        handle = style.subControlRect(QStyle.CC_Slider, option, QStyle.SC_SliderHandle, self)
        return groove.x() + handle.width() / 2 + QStyle.sliderPositionFromValue(
            self.minimum(), self.maximum(), position, max(groove.width() - handle.width(), 1))

    def paintEvent(self, event):
        if self.marks:  # First, so the bar and the handle are drawn over them.
            painter = QPainter(self)
            colour = self.palette().color(self.palette().ColorRole.WindowText)
            colour.setAlpha(150 if self.isEnabled() else 70)
            painter.setPen(QPen(colour, 1.5))
            middle = self.height() / 2
            for position in self.marks:
                x = self.x_of(position)
                painter.drawLine(QPointF(x, middle - 9), QPointF(x, middle + 9))
            painter.end()
        super().paintEvent(event)


class SpinSlider(QWidget):
    """A slider with its number field (`spin`) on the right; both change the same value. The
    slider follows the field's greying, hiding, card and N/A."""

    def __init__(self, spin):
        super().__init__()
        self.spin = spin
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.slider = ZoneSlider()
        self.slider.setAccessibleName(spin.accessibleName() + " slider")
        layout.addWidget(self.slider, 1)
        self._key = None
        self._watch = _FieldWatch(self)
        spin.installEventFilter(self._watch)
        self.slider.valueChanged.connect(self._slid)
        spin.valueChanged.connect(lambda _value: self.refresh())

    def specials(self):
        """[(value or None for N/A, text)] in their order from the left end."""
        spin, out = self.spin, []
        if isinstance(spin, NotApplicableSpin):
            out.append((None, "N/A"))
        for value, text in sorted((getattr(spin, "labels", None) or {}).items()):
            out.append((value, text))
        if spin.specialValueText():
            out.append((spin.minimum(), spin.specialValueText()))
        return out

    def _scale(self):
        """(specials, lowest number, highest, step, zone width in positions)."""
        spin, specials = self.spin, self.specials()
        values = [value for value, _ in specials if value is not None]
        base = 10.0 ** -spin.decimals() if hasattr(spin, "decimals") else 1.0
        if not values:
            low = spin.minimum()
        elif spin.specialValueText():
            low = spin.minimum() + 1.0  # Travel speed: its special value is one below the lowest speed.
        else:
            low = max(values) + base
        high = max(spin.maximum(), low)
        step = base
        for factor in (1, 2, 5, 10, 20, 50, 100, 200, 500, 1000):
            step = base * factor
            if (high - low) / step <= MAX_POSITIONS:
                break
        count = int(round((high - low) / step)) + 1
        zone = max(1, int(round(count * ZONE_SHARE))) if specials else 0
        return specials, low, high, step, zone

    def _not_applicable(self):
        return isinstance(self.spin, NotApplicableSpin) and self.spin.not_applicable()

    def _position(self, value, specials, low, step, zone):
        na = self._not_applicable()
        for number, (special, _) in enumerate(specials):
            if (special is None and na) or (special is not None and not na and abs(value - special) < 1e-9):
                return number * zone
        return len(specials) * zone + int(round((value - low) / step))

    def refresh(self):
        """Range, zones, position, greying and card from the field."""
        spin = self.spin
        specials, low, high, step, zone = self._scale_now = self._scale()
        key = (tuple(specials), low, high, step, zone)
        with QSignalBlocker(self.slider):
            if key != self._key:
                self._key = key
                count = int(round((high - low) / step)) + 1
                self.slider.setRange(0, len(specials) * zone + count - 1)
                self.slider.setPageStep(max(1, int(round(spin.singleStep() / step))))
                self.slider.marks = [n * zone for n in range(len(specials))]
            self.slider.setValue(self._position(spin.value(), specials, low, step, zone))
        self.slider.setEnabled(spin.isEnabled())
        self.slider.setToolTip(spin.toolTip())
        self.setHidden(spin.isHidden())
        self.slider.update()

    def _slid(self, position):
        specials, low, high, step, zone = self._scale_now
        if self._not_applicable():
            self.refresh()
            return
        nearest = int(position / zone + 0.5) if zone else 0  # Between two places: the nearer one.
        if specials and nearest < len(specials):
            value = specials[nearest][0]
            if value is None:  # N/A is shown, not chosen.
                self.refresh()
                return
        else:
            value = min(low + max(position - len(specials) * zone, 0) * step, high)
        self.spin.setValue(value)
        self.refresh()


class _FieldWatch(QObject):
    """Refreshes a SpinSlider when its field is greyed out, hidden, given a card or a new range."""
    EVENTS = (QEvent.EnabledChange, QEvent.ToolTipChange, QEvent.Show, QEvent.Hide, QEvent.Paint)

    def __init__(self, owner):
        super().__init__(owner)
        self.owner = owner
        self._queued = False

    def eventFilter(self, watched, event):
        if event.type() in self.EVENTS and not self._queued:
            self._queued = True  # After the change completes (set_usable sets N/A after greying).
            QTimer.singleShot(0, self._refresh)
        return False

    def _refresh(self):
        self._queued = False
        self.owner.refresh()


def _holder(layout, widget):
    """The layout (nested in `layout`) that holds `widget` directly, or None."""
    if layout is None:
        return None
    if layout.indexOf(widget) >= 0:
        return layout
    for index in range(layout.count()):
        child = layout.itemAt(index).layout()
        found = _holder(child, widget)
        if found is not None:
            return found
    return None


def add_sliders(page, skip=(), own_width=()):
    """Put a slider left of every number field in `page`'s layouts (not those in `skip`, nor
    those in a widget of a class in `skip`). The fields get one width, except those in `own_width`
    (a field in a row with more: Round corners with). Returns the SpinSliders."""
    out = []
    for spin in page.findChildren(QAbstractSpinBox):
        parent = spin.parentWidget()
        if spin in skip or any(isinstance(parent, kind) for kind in skip if isinstance(kind, type)):
            continue
        layout = _holder(parent.layout() if parent is not None else None, spin)
        if not isinstance(layout, (QGridLayout, QBoxLayout)):
            continue
        holder = SpinSlider(spin)
        layout.replaceWidget(spin, holder)
        holder.layout().addWidget(spin)
        if isinstance(layout, QBoxLayout):
            layout.setStretch(layout.indexOf(holder), 1)  # Inside a row (Paper height): the slider stretches.
        holder.refresh()
        out.append(holder)
    # One width for the fields, so the sliders line up (the widest text: Same as draw speed).
    width = max((holder.spin.sizeHint().width() for holder in out if holder.spin not in own_width), default=0)
    for holder in out:
        holder.spin.setFixedWidth(holder.spin.sizeHint().width() if holder.spin in own_width else width)
    return out
