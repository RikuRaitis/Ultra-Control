"""Mouse wheel over a scrolling tab: the page scrolls, values do not change by accident.

Without this, a spin box, combo box or slider that comes under the pointer while the page
scrolls takes the wheel and changes its value (user, 2026-12-10). Now the wheel changes a
field only after the field was clicked (or reached with Tab); the field with focus is
highlighted (FOCUS_STYLE). Otherwise the wheel scrolls the nearest scroll area.

Fields that already change only with Ctrl / Shift + wheel (AxisRow, `wheel_needs_modifier`)
keep that: with a modifier they change without a click, without one the page scrolls.
"""
from __future__ import annotations

from PySide6.QtCore import QEvent, QObject, Qt
from PySide6.QtWidgets import (QAbstractScrollArea, QAbstractSlider, QAbstractSpinBox, QApplication, QComboBox,
                               QScrollBar)

FIELDS = (QAbstractSpinBox, QComboBox, QAbstractSlider)
# The field that takes the wheel: a clear frame, so it is plain which value the wheel changes.
FOCUS_STYLE = ("QAbstractSpinBox:focus, QComboBox:focus { border: 2px solid #2f7de1; border-radius: 3px; }")


def _field(widget):
    """The value field `widget` belongs to (itself or a parent), or None. Stops at a scroll
    area, so lists and open combo box pop-ups keep their own wheel."""
    while widget is not None:
        if isinstance(widget, (QScrollBar, QAbstractScrollArea)):  # A scroll bar is not a field.
            return None
        if isinstance(widget, FIELDS):
            return widget
        widget = widget.parentWidget()
    return None


def _scroll_area(widget):
    widget = widget.parentWidget()
    while widget is not None:
        if isinstance(widget, QAbstractScrollArea):
            return widget
        widget = widget.parentWidget()
    return None


class WheelGuard(QObject):
    """Application event filter (install once, `install()`)."""

    def eventFilter(self, watched, event):
        if event.type() == QEvent.Polish and isinstance(watched, FIELDS) and not isinstance(watched, QScrollBar):
            # Qt gives a WheelFocus widget focus from a real wheel event before any event
            # filter sees it (QApplication::notify), so the guard would always find the field
            # focused (user, 2026-12-10). Fields take focus from a click or Tab only.
            if watched.focusPolicy() & Qt.WheelFocus == Qt.WheelFocus:
                watched.setFocusPolicy(Qt.StrongFocus)
            return False
        if event.type() != QEvent.Wheel or not hasattr(watched, "parentWidget"):
            return False
        field = _field(watched)
        if field is None or field.hasFocus():
            return False
        if getattr(field, "wheel_needs_modifier", False):
            return False  # It changes only with Ctrl / Shift and passes a plain wheel on itself.
        area = _scroll_area(field)
        if area is not None:
            QApplication.sendEvent(area.verticalScrollBar(), event)
        return True  # Never to the field: no value changes without a click first.


_GUARD = None


def install(app=None):
    """Install the guard on the application (once)."""
    global _GUARD
    app = app or QApplication.instance()
    if _GUARD is None and app is not None:
        _GUARD = WheelGuard(app)
        app.installEventFilter(_GUARD)
        for widget in app.allWidgets():  # Already polished before the guard was installed.
            is_field = isinstance(widget, FIELDS) and not isinstance(widget, QScrollBar)
            if is_field and widget.focusPolicy() & Qt.WheelFocus == Qt.WheelFocus:
                widget.setFocusPolicy(Qt.StrongFocus)
    return _GUARD
