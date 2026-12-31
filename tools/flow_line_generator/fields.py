"""Setting fields: a slider with its number, and a dropdown."""
from __future__ import annotations

from PySide6.QtCore import QSignalBlocker, Qt, Signal
from PySide6.QtWidgets import QCheckBox, QComboBox, QDoubleSpinBox, QGridLayout, QLabel, QSlider, QSpinBox

OWN = " •"   # After the name of a setting that the chosen layer has for itself.


def _quiet(base):
    """The mouse wheel changes the field only after a click on it; otherwise the panel scrolls."""
    class Quiet(base):
        def __init__(self, *args):
            super().__init__(*args)
            self.setFocusPolicy(Qt.StrongFocus)

        def wheelEvent(self, event):
            if self.hasFocus():
                super().wheelEvent(event)
            else:
                event.ignore()
    return Quiet


QuietSlider, QuietCombo = _quiet(QSlider), _quiet(QComboBox)
QuietSpin, QuietDoubleSpin = _quiet(QSpinBox), _quiet(QDoubleSpinBox)


class SliderField(QGridLayout):
    changed = Signal(str, float)

    def __init__(self, setting):
        super().__init__()
        self.setting = setting
        self.factor = 10 ** setting.decimals
        self.label = QLabel(setting.label)
        self.slider = QuietSlider(Qt.Horizontal)
        self.slider.setRange(round(setting.low * self.factor), round(setting.high * self.factor))
        self.slider.setPageStep(max(1, (self.slider.maximum() - self.slider.minimum()) // 20))
        self.spin = QuietDoubleSpin() if setting.decimals else QuietSpin()
        if setting.decimals:
            self.spin.setDecimals(setting.decimals)
            self.spin.setSingleStep(1.0 if setting.high > 5 else 0.05)
        self.spin.setRange(setting.low, setting.high)
        self.spin.setSuffix(setting.unit if setting.unit == "°" else f" {setting.unit}" if setting.unit else "")
        self.spin.setKeyboardTracking(False)
        self.spin.setFixedWidth(84)
        self.slider.setAccessibleName(setting.label + " slider")
        self.spin.setAccessibleName(setting.label)
        self.setHorizontalSpacing(8)
        self.setVerticalSpacing(0)
        self.addWidget(self.label, 0, 0, 1, 2)
        self.addWidget(self.slider, 1, 0)
        self.addWidget(self.spin, 1, 1)
        for widget in self.widgets():
            widget.setToolTip(setting.help)
        self.slider.valueChanged.connect(lambda value: self._set(value / self.factor))
        self.spin.valueChanged.connect(self._set)

    def widgets(self):
        return self.label, self.slider, self.spin

    def _set(self, value):
        self.show_value(value)
        self.changed.emit(self.setting.key, float(value))

    def show_value(self, value):
        with QSignalBlocker(self.slider), QSignalBlocker(self.spin):
            self.slider.setValue(round(value * self.factor))
            self.spin.setValue(value if self.setting.decimals else int(value))

    def set_used(self, used):
        for widget in self.widgets():
            widget.setEnabled(used)

    def set_own(self, own):
        mark(self.label, own)


def mark(label, own):
    """A bold label with a dot: the chosen layer has its own value."""
    text = label.text().removesuffix(OWN)
    label.setText(text + OWN if own else text)
    font = label.font()
    font.setBold(own)
    label.setFont(font)


class ToggleField(QGridLayout):
    """An on/off setting (0 or 1), used like a SliderField."""
    changed = Signal(str, float)

    def __init__(self, setting):
        super().__init__()
        self.setting = setting
        self.box = QCheckBox(setting.label)
        self.box.setToolTip(setting.help)
        self.box.toggled.connect(lambda on: self.changed.emit(setting.key, float(on)))
        self.addWidget(self.box, 0, 0)

    def widgets(self):
        return (self.box,)

    def set_used(self, used):
        self.box.setEnabled(used)

    def show_value(self, value):
        with QSignalBlocker(self.box):
            self.box.setChecked(bool(value))


def field_for(setting):
    return ToggleField(setting) if setting.toggle else SliderField(setting)


def choice_box(choice, changed):
    box = QuietCombo()
    box.addItems(choice.options)
    box.setAccessibleName(choice.label)
    box.setToolTip(choice.help)
    box.currentTextChanged.connect(lambda text: changed(choice.key, text))
    return box
