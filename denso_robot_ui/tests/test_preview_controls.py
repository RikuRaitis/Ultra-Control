import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from PySide6.QtCore import QSignalBlocker
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.ui.ultra_window import UltraWindow


class PreviewControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def setUp(self):
        self.window = UltraWindow(MockRobotClient(), mock=True)

    def tearDown(self):
        self.window.close()
        deadline = time.monotonic() + 3
        while self.window.thread.isRunning() and time.monotonic() < deadline:
            QTest.qWait(10)
        self.assertFalse(self.window.thread.isRunning())
        self.app.processEvents()

    def assert_cartesian_matches_joints(self):
        window = self.window
        joints = {f"joint{i}": spin.value() for i, spin in enumerate(window.joint_spins, 1)}
        expected = window.robot_view.model.tcp_pose(joints)[:3, 3] * 1000
        np.testing.assert_allclose([spin.value() for spin in window.xyz], expected, atol=0.051)
        self.assertEqual([slider.value() for slider in window.xyz_sliders],
                         [round(spin.value()) for spin in window.xyz])
        self.assertEqual(window.robot_view.target, joints)

    def test_joint_edits_sync_xyz_and_disable_restrictions_without_ik(self):
        window = self.window
        commands = []
        window.move_requested.connect(lambda *args: commands.append(args))
        self.assert_cartesian_matches_joints()
        with patch.object(window.robot_view, "solve_target_xyz_mm") as solve:
            for spin, value in zip(window.joint_spins, [10, 120, 120, 15, 5, 25]):
                with QSignalBlocker(window.axis_down):
                    window.axis_down.setCurrentIndex(1)
                spin.setValue(value)
                self.assertEqual(window.axis_down.currentText(), "None")
                self.assert_cartesian_matches_joints()
            self.assertLess(window.xyz[2].value(), 0)
            with QSignalBlocker(window.axis_down):
                window.axis_down.setCurrentIndex(3)
            window.joint_sliders[0].setValue(200)
            self.assertEqual(window.joint_spins[0].value(), 20)
            self.assertIsNone(window.selected_down_axis())
            self.assert_cartesian_matches_joints()
            solve.assert_not_called()
        self.assertEqual(commands, [])

    def test_cartesian_edit_keeps_restriction_and_updates_joint_sliders(self):
        window = self.window
        with QSignalBlocker(window.axis_down):
            window.axis_down.setCurrentIndex(1)
        original = window.robot_view.solve_target_xyz_mm
        with patch.object(window.robot_view, "solve_target_xyz_mm", wraps=original) as solve:
            window.xyz[0].setValue(200)
            solve.assert_called_once()
            self.assertEqual(solve.call_args.args[1], 2)
        self.assertEqual(window.axis_down.currentText(), "Tool Z down")
        self.assertEqual([slider.value() for slider in window.joint_sliders],
                         [round(spin.value() * 10) for spin in window.joint_spins])

    def test_copy_actual_syncs_pose_and_clears_restriction(self):
        window = self.window
        window.snapshot = SimpleNamespace(joints=[15, -30, 90, 10, 45, 20], motion=None)
        with QSignalBlocker(window.axis_down):
            window.axis_down.setCurrentIndex(2)
        with patch.object(window.robot_view, "solve_target_xyz_mm") as solve:
            window.copy_actual_targets()
            solve.assert_not_called()
        self.assertEqual(window.axis_down.currentText(), "None")
        self.assert_cartesian_matches_joints()

    def test_opacity_is_independent_and_survives_pose_updates(self):
        window = self.window
        view = window.robot_view
        window.target_opacity.setValue(70)
        window.live_opacity.setValue(0)
        self.assertTrue(all(not item.visible() for _, item in view.solid_items))
        self.assertTrue(all(item.visible() and item.opts["color"][3] == 0.7
                            for _, item in view.target_items))
        window.live_opacity.setValue(100)
        self.assertTrue(all(item.visible() and item.opts["color"][3] == 1.
                            for _, item in view.solid_items))
        window.live_opacity.setValue(35)
        window.joint_spins[0].setValue(30)
        self.assertTrue(all(item.opts["color"][3] == 0.35 for _, item in view.solid_items))
        self.assertTrue(all(item.opts["color"][3] == 0.7 for _, item in view.target_items))
        window.target_opacity.setValue(0)
        self.assertTrue(all(not item.visible() for _, item in view.target_items))
        self.assertTrue(all(item.visible() for _, item in view.solid_items))


if __name__ == "__main__":
    unittest.main()
