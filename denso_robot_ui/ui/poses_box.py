"""Poses box (Settings tab): the preset joint poses and their go-to buttons."""
from __future__ import annotations

from PySide6.QtCore import QSignalBlocker
from PySide6.QtWidgets import (QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit,
                               QPushButton, QVBoxLayout)

from .. import config

PRESET_POSE_COUNT = 4


class PosesBox(QGroupBox):
    """Four named joint poses, each set from the target or the actual pose. Their go-to
    buttons (`button_row`) sit under Simulate / Execute in the window, so they work from
    every tab. The window colours and enables the buttons (UltraWindow._update_controls)."""

    def __init__(self, window):
        super().__init__()
        self.setTitle(self.tr("Poses"))
        self.main = window
        v = QVBoxLayout(self)
        self.grids = []
        note = QLabel(self.tr("Preset poses (joint angles). The pose buttons under Simulate / Execute go to "
                              "them: green in Simulate (moves the target), red in Execute (moves the robot)."))
        note.setWordWrap(True); note.setStyleSheet("color:#777"); v.addWidget(note)
        saved = getattr(config, "PRESET_POSES", None)
        saved = saved if isinstance(saved, list) else []
        self.names, self.spins, self.buttons, self.actual_buttons = [], [], [], []
        self.button_row = QHBoxLayout()
        for index in range(PRESET_POSE_COUNT):
            entry = saved[index] if index < len(saved) and isinstance(saved[index], dict) else {}
            joints = entry.get("joints")
            try:
                joints = [float(v) for v in joints][:6] if joints is not None else None
            except (TypeError, ValueError):
                joints = None
            title = QLabel(self.tr("Pose {n}").format(n=index + 1)); title.setStyleSheet("font-weight: 600;")
            v.addWidget(title)
            g = QGridLayout(); g.setContentsMargins(0, 0, 0, 6); self.grids.append(g)
            name = QLineEdit(str(entry.get("name") or self.tr("Pose {n}").format(n=index + 1)))
            name.setAccessibleName(f"Pose {index + 1} name"); name.setMaxLength(24)
            from_target = QPushButton(self.tr("From target"))
            from_target.setToolTip(self.tr("Set this pose to the target's joint angles."))
            from_actual = QPushButton(self.tr("From actual"))
            from_actual.setToolTip(self.tr("Set this pose to the robot's actual joint angles."))
            self.actual_buttons.append(from_actual)
            g.addWidget(QLabel(self.tr("Name")), 0, 0); g.addWidget(name, 0, 1, 1, 3)
            g.addWidget(from_target, 1, 0, 1, 2); g.addWidget(from_actual, 1, 2, 1, 2)
            spins = []
            for j, (low, high) in enumerate(config.JOINT_LIMITS.values()):
                spin = QDoubleSpinBox(); spin.setRange(low, high); spin.setDecimals(2); spin.setSuffix(" °")
                spin.setButtonSymbols(QDoubleSpinBox.NoButtons); spin.setAccessibleName(f"Pose {index + 1} J{j + 1}")
                spin.setValue(joints[j] if joints else 0.0)
                g.addWidget(QLabel(f"J{j + 1}"), 2 + j // 2, (j % 2) * 2)
                g.addWidget(spin, 2 + j // 2, (j % 2) * 2 + 1)
                spins.append(spin)
            v.addLayout(g)
            button = QPushButton()  # Coloured by UltraWindow._paint_move_buttons.
            button.setMinimumWidth(40)
            button.setProperty("defined", joints is not None)
            self.button_row.addWidget(button, 1)
            self.names.append(name); self.spins.append(spins); self.buttons.append(button)
            name.textChanged.connect(lambda *_, i=index: self.refresh_button(i))
            for spin in spins:
                spin.valueChanged.connect(lambda *_, i=index: self._edited(i))
            from_target.clicked.connect(lambda _=False, i=index: self.set_pose(i, [s.value() for s in window.joint_spins]))
            from_actual.clicked.connect(lambda _=False, i=index: window.snapshot is not None and
                                        self.set_pose(i, window.snapshot.joints[:6]))
            button.clicked.connect(lambda _=False, i=index: self.go_to(i))
            self.refresh_button(index)

    def _edited(self, index):
        self.buttons[index].setProperty("defined", True)
        self.refresh_button(index)

    def refresh_button(self, index):
        button, name = self.buttons[index], self.names[index].text().strip()
        button.setText(name or self.tr("Pose {n}").format(n=index + 1))
        if button.property("defined"):
            angles = ", ".join(f"{s.value():.1f}" for s in self.spins[index])
            button.setToolTip(self.tr("Go to {name}: J1–J6 {angles} °. Simulate plays the move on the target; "
                                      "Execute moves the robot. Always a PTP (joint) move at the Motion box "
                                      "Speed.").format(name=button.text(), angles=angles))
        else:
            button.setToolTip(self.tr("Not set yet: set it on the Settings tab (Poses)."))
        if hasattr(self.main, "test_tab"):  # Built: refresh the enabled state.
            self.main._update_controls()

    def set_pose(self, index, joints):
        for spin, value in zip(self.spins[index], joints):
            with QSignalBlocker(spin):
                spin.setValue(float(value))
        self._edited(index)
        self.main.message(f"Pose {self.buttons[index].text()} set to "
                            f"{[round(float(v), 2) for v in joints[:6]]}")

    def preset_poses(self):
        """[{"name", "joints" or None}] for settings.json."""
        return [{"name": name.text().strip(),
                 "joints": [round(s.value(), 3) for s in spins] if button.property("defined") else None}
                for name, spins, button in zip(self.names, self.spins, self.buttons)]

    def go_to(self, index):
        if not self.buttons[index].property("defined"):
            return
        self.main.move_to_joints([s.value() for s in self.spins[index]], f"Pose {self.buttons[index].text()}")
