"""Colours of the buttons that move the arm and of the Simulate / Execute mode buttons.

Every button keeps Qt's own (Fusion) shape, size and rounding; only the fill and text colour
change, through the button's palette (2026-12-14; before, style sheets gave these buttons a
rounder shape of their own). A disabled button keeps Qt's own disabled look.
"""
from PySide6.QtGui import QColor, QPalette
from PySide6.QtWidgets import QApplication

# Buttons that move the arm: green when the move is only simulated, red when the real arm
# moves (Execute). The same colours as the Simulate / Execute mode buttons (2026-12-10).
MOVE_COLORS = {"simulate": "#247c42", "execute": "#b3261e"}
# Execute is on but the robot cannot take commands (or is being switched on).
WARNING_COLOR = "#e0a000"


def paint_button(button, color=None, text="white", keep_when_disabled=False):
    """Fill `button` with `color` (text in `text`), or back to the default colours (None).
    keep_when_disabled: a disabled button shows a paler `color` (status buttons, whose colour is
    the state) instead of Qt's own disabled look."""
    if (button.property("button_color") or None) == color:
        return
    palette = QApplication.palette(button)
    if color is not None:
        for group in (QPalette.ColorGroup.Active, QPalette.ColorGroup.Inactive):
            palette.setColor(group, QPalette.ColorRole.Button, QColor(color))
            palette.setColor(group, QPalette.ColorRole.ButtonText, QColor(text))
        if keep_when_disabled:
            pale = QColor(color)
            pale = QColor.fromHslF(pale.hslHueF(), pale.hslSaturationF() * 0.6,
                                   min(1.0, pale.lightnessF() + (1.0 - pale.lightnessF()) * 0.45))
            palette.setColor(QPalette.ColorGroup.Disabled, QPalette.ColorRole.Button, pale)
            palette.setColor(QPalette.ColorGroup.Disabled, QPalette.ColorRole.ButtonText,
                             QColor(color).darker(170))  # Readable on the pale fill.
    button.setPalette(palette)
    button.setProperty("button_color", color or "")


def button_color(button):
    """The fill colour paint_button gave the button ("" for the default)."""
    return button.property("button_color") or ""


def paint_mode_button(button, kind, warning=False):
    """Simulate (green) / Execute (red) mode button: plain until checked; yellow on a warning."""
    if not button.isChecked():
        paint_button(button, None)
    elif warning:
        paint_button(button, WARNING_COLOR, "black")
    else:
        paint_button(button, MOVE_COLORS[kind])
