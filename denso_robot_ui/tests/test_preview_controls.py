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
        from denso_robot_ui import config
        with patch.object(config, "TOOL_DOWN_AXIS", 0), patch.object(config, "LAST_ROBOT_JOINTS", None, create=True):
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
        expected = window.robot_view.model.tcp_pose(
            joints, window.robot_view.cartesian_offset())[:3, 3] * 1000
        np.testing.assert_allclose([spin.value() for spin in window.xyz], expected, atol=0.051)
        self.assertEqual([slider.value() for slider in window.xyz_sliders],
                         [round(spin.value()) for spin in window.xyz])
        self.assertEqual(window.robot_view.target, joints)

    def test_joint_edits_sync_xyz_and_disable_restrictions_without_ik(self):
        window = self.window
        commands = []
        window.move_requested.connect(lambda *args: commands.append(args))
        # Independent of the saved tool settings: the Z check below is for the flange.
        window.set_cartesian_at_tool(False)
        self.assert_cartesian_matches_joints()
        with patch.object(window.robot_view, "solve_target_xyz_mm") as solve:
            for spin, value in zip(window.joint_spins, [10, 120, 120, 15, 5, 25]):
                spin.setValue(value)  # No restriction: only the edited joint changes.
                self.assertEqual(window.axis_down.currentText(), "Free")
                self.assert_cartesian_matches_joints()
            self.assertLess(window.xyz[2].value(), 0)
            for spin, value in zip(window.joint_spins[3:], [15, 5, 25]):
                with QSignalBlocker(window.axis_down):
                    window.axis_down.setCurrentIndex(1)
                spin.setValue(value + 1)  # J4-J6 set the orientation: the restriction goes off.
                self.assertEqual(window.axis_down.currentText(), "Free")
                self.assert_cartesian_matches_joints()
            with QSignalBlocker(window.axis_down):
                window.axis_down.setCurrentIndex(3)
            window.joint_sliders[3].setValue(200)
            self.assertEqual(window.joint_spins[3].value(), 20)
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
        self.assertEqual(window.axis_down.currentText(), "Free")
        self.assert_cartesian_matches_joints()

    def test_move_request_carries_selected_path_type(self):
        window = self.window
        commands = []
        window.move_requested.connect(lambda *args: commands.append(args))
        window.path_type.setCurrentIndex(window.path_type.findData("linear"))
        window.execute.setEnabled(True)
        window.execute_target()
        self.assertEqual(commands[-1][2], "linear")
        self.assertEqual(window.path_type.itemText(0), "PTP (joint)")

    def test_tool_reference_moves_cartesian_point_not_joints(self):
        window = self.window
        view = window.robot_view
        for spin, value in zip(window.tool_offset, (10, 100, 50)):
            spin.setValue(value)
        window.joint_spins[0].setValue(30)
        joints = [spin.value() for spin in window.joint_spins]
        window.set_cartesian_at_tool(False)
        self.assertIsNone(view.cartesian_offset())
        self.assert_cartesian_matches_joints()
        flange_pose = view.model.tcp_pose(view.target)
        flange = [spin.value() for spin in window.xyz]
        window.set_cartesian_at_tool(True)
        self.assertEqual([spin.value() for spin in window.joint_spins], joints)
        self.assert_cartesian_matches_joints()
        expected = np.asarray(flange) + flange_pose[:3, :3] @ np.array([10., 100., 50.])
        np.testing.assert_allclose([spin.value() for spin in window.xyz], expected, atol=0.051)
        self.assertEqual(window.cartesian_reference.currentText(), "TCP")
        window.tool_offset[2].setValue(80)
        self.assertEqual([spin.value() for spin in window.joint_spins], joints)
        self.assert_cartesian_matches_joints()

    def test_cartesian_edit_solves_for_tool_head(self):
        window = self.window
        window.set_cartesian_at_tool(True)
        window.joint_spins[1].setValue(20)
        target = [spin.value() for spin in window.xyz]
        target[0] -= 20
        window.xyz[0].setValue(target[0])
        joints = {f"joint{i}": spin.value() for i, spin in enumerate(window.joint_spins, 1)}
        reached = window.robot_view.model.tcp_pose(joints, window.robot_view.cartesian_offset())[:3, 3] * 1000
        np.testing.assert_allclose(reached, target, atol=1.0)

    def test_tool_axes_follow_tool_point_and_visibility(self):
        window = self.window
        view = window.robot_view
        window.set_cartesian_at_tool(False)
        tcp = view.model.tcp_pose(view.target)
        expected = tcp[:3, 3] + tcp[:3, :3] @ (np.array(window.tool_offset_mm()) / 1000)
        np.testing.assert_allclose(view.tool_axis_items[1].pos[0], expected, atol=1e-9)
        np.testing.assert_allclose(view.tool_link_items[1].pos, [tcp[:3, 3], expected], atol=1e-9)
        window.show_tool_axes.setChecked(True); window.show_tool_axes_target.setChecked(True)  # Not the saved ones.
        window.show_tool_axes.setChecked(False)  # Live robot only.
        self.assertFalse(view.tool_axis_items[0].visible() or view.tool_link_items[0].visible())
        self.assertTrue(view.tool_axis_items[1].visible() and view.tool_link_items[1].visible())
        window.show_tool_axes_target.setChecked(False)
        self.assertTrue(all(not item.visible() for item in view.tool_axis_items + view.tool_link_items))
        window.show_tool_axes.setChecked(True); window.show_tool_axes_target.setChecked(True)
        self.assertTrue(all(item.visible() for item in view.tool_axis_items + view.tool_link_items))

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
