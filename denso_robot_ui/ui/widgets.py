from PySide6.QtCore import Qt, Signal, QSignalBlocker
from PySide6.QtWidgets import QWidget, QHBoxLayout, QLabel, QSlider, QDoubleSpinBox
from .. import config


class JointRow(QWidget):
    edited = Signal()

    def __init__(self, name):
        super().__init__()
        low, high = config.JOINT_LIMITS[name]
        self.actual = QLabel("Actual: —")
        self.actual.setMinimumWidth(155)
        self.actual.setStyleSheet("color: #145b86; font-family: Consolas")
        self.target = QLabel("Target: 0.00°")
        self.target.setMinimumWidth(160)
        self.target.setStyleSheet("color: #854300; font-family: Consolas")
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(round(low * 100), round(high * 100))
        self.spin = QDoubleSpinBox()
        self.spin.setRange(low, high)
        self.spin.setDecimals(2)
        self.spin.setSingleStep(0.1)
        self.spin.setSuffix(config.JOINT_UNIT)
        self.spin.setMinimumWidth(110)
        self.spin.setKeyboardTracking(False)
        self.slider.valueChanged.connect(lambda value: self.set_target(value / 100, True))
        self.spin.valueChanged.connect(lambda value: self.set_target(value, True))
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 2, 0, 2)
        for widget in (QLabel(name), self.actual, self.target, self.slider, self.spin):
            layout.addWidget(widget, 1 if widget is self.slider else 0)
        self.set_target(self.spin.value())

    def set_target(self, value, user_edit=False):
        with QSignalBlocker(self.spin), QSignalBlocker(self.slider):
            self.spin.setValue(value)
            self.slider.setValue(round(self.spin.value() * 100))
        self.target.setText(f"Target: {self.spin.value():.2f}{config.JOINT_UNIT}")
        if user_edit:
            self.edited.emit()

    def set_actual(self, value):
        self.actual.setText("Actual: —" if value is None else f"Actual: {value:.2f}{config.JOINT_UNIT}")
