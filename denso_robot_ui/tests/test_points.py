import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import time
import unittest
from unittest.mock import patch

import numpy as np
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from denso_robot_ui import config
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.ui.ultra_window import UltraWindow
from denso_robot_ui.ui.view_panel import default_styles

POSES = ([0., 30., 100., 0., 50., 0.], [25., 45., 85., 10., 40., 15.], [-20., 40., 90., 0., 50., 0.])


class PointsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def setUp(self):
        with patch.object(config, "POINTS", [], create=True), \
                patch.object(config, "VIEW_ITEMS", default_styles(), create=True):
            self.client = MockRobotClient()
            self.window = UltraWindow(self.client, mock=True)
            self.window.execute_mode.setChecked(True)  # Tests drive the mock robot.
        self.window.speed.setValue(100)
        # The guard has its own tests; its path checks would make these runs slow.
        self.window.self_collision_guard.setChecked(False)

    def tearDown(self):
        self.window.close()
        self.wait_for(lambda: not self.window.thread.isRunning())
        self.app.processEvents()

    def wait_for(self, condition, timeout=10):
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            QTest.qWait(10)
        self.assertTrue(condition(), "Timed out waiting for Qt condition")

    def connect_with_motors(self):
        window = self.window
        window.execute_mode.click()  # Connects, starts RobSlave, motors on.
        # 30 s: under a full run the mock connect has twice taken over 10 s (Project_status 10.1 #5).
        self.wait_for(lambda: window.have_state and window._robot_step is None and window.client._motors_on,
                      timeout=30)

    def add_points(self):
        window = self.window
        for pose in POSES:
            window._copy_joint_targets(pose)
            window.add_point_from_target()
        return window.points()

    def tool_xyz(self, joints):
        view = self.window.robot_view
        names = (f"joint{i}" for i in range(1, 7))
        return view.model.tcp_pose(dict(zip(names, joints)), view.tool_offset)[:3, 3] * 1000

    def test_points_are_named_edited_reordered_and_deleted(self):
        window = self.window
        points = self.add_points()
        self.assertEqual([name for name, _ in points], ["A", "B", "C"])
        np.testing.assert_allclose(points[1][1], self.tool_xyz(POSES[1]), atol=0.06)
        window.points_table.selectRow(2)
        window.move_selected_point(-1)
        self.assertEqual([name for name, _ in window.points()], ["A", "C", "B"])
        window.points_table.cellWidget(0, 1).setValue(123.4)
        self.assertEqual(window.points()[0][1][0], 123.4)
        window.points_table.selectRow(0)
        window.delete_selected_point()
        self.assertEqual([name for name, _ in window.points()], ["C", "B"])
        window.add_point_from_target()
        self.assertEqual(window.points()[-1][0], "A")

    def test_show_selected_point_as_target_keeps_restriction(self):
        window = self.window
        self.add_points()
        window._copy_joint_targets(POSES[0])
        window.orientation.setCurrentIndex(0)
        window.points_table.selectRow(1)
        window.preview_selected_point()
        reached = self.tool_xyz([s.value() for s in window.joint_spins])
        np.testing.assert_allclose(reached, window.points()[1][1], atol=1.0)

    def test_run_all_once_reaches_every_point_in_order(self):
        window = self.window
        self.connect_with_motors()
        points = self.add_points()
        commands = []
        window.move_requested.connect(lambda *args: commands.append(args))
        window.path_type.setCurrentIndex(window.path_type.findData("joint"))
        window.run_points.click()
        self.assertIsNotNone(window.sequence)
        self.assertFalse(window.path_type.isEnabled())
        self.assertEqual(window.execute.text(), "Stop")
        self.wait_for(lambda: window.sequence is None, timeout=30)
        self.assertEqual(len(commands), 3)
        self.assertTrue(all(command[2] == "joint" for command in commands))
        for command, (_, xyz) in zip(commands, points):
            np.testing.assert_allclose(self.tool_xyz(command[0]), xyz, atol=1.0)
        np.testing.assert_allclose(self.tool_xyz(self.client._joints), points[-1][1], atol=1.0)
        self.assertIn("complete", window.sequence_status.text())

    def test_cycle_repeats_until_stop(self):
        window = self.window
        self.connect_with_motors()
        self.add_points()
        window.points_table.selectRow(0)
        window.delete_selected_point()  # Two points keep the test quick.
        self.assertEqual(window.cycle_points.text(), "Repeat")
        window.rate.setValue(5)
        rates = []
        window.rate_requested.connect(rates.append)
        window.cycle_points.click()
        self.assertEqual(rates, [20])  # Fast polling while the run is active.
        self.assertEqual(window.cycle_points.text(), "Stop")
        self.assertTrue(window.cycle_points.isEnabled())
        self.wait_for(lambda: window.sequence is not None and window.sequence["cycle"] >= 2, timeout=40)
        window.cycle_points.click()  # Stop
        self.assertIsNone(window.sequence)
        self.assertEqual(window.cycle_points.text(), "Repeat")
        self.assertEqual(rates, [20, 5])  # The Polling setting applies again.
        self.wait_for(lambda: self.client._target is None)
        self.assertIn("stopped by user", window.sequence_status.text())

    def test_sequence_waits_for_settling_after_motion_complete(self):
        window = self.window
        window.sequence = {"names": ["A", "B"], "joints": [(10.0,) * 6, (20.0,) * 6], "index": 0,
                           "repeat": True, "cycle": 1, "phase": "moving", "kind": "Cycle",
                           "moved": True, "last_joints": None}
        sent = []
        window._send_sequence_move = lambda: sent.append(window.sequence["index"])
        window._sequence_feedback((9.5,) * 6)    # MotionComp done, still 0.5° away.
        self.assertEqual(window.sequence["phase"], "settling")
        window._sequence_feedback((9.98,) * 6)   # Within tolerance but still moving.
        self.assertEqual(sent, [])
        window._sequence_feedback((9.985,) * 6)  # Settled on the point.
        self.assertEqual(sent, [1])
        window.sequence.update(phase="moving", last_joints=None)
        with patch("denso_robot_ui.ui.ultra_window.time.monotonic", side_effect=[0.0, 99.0]):
            window._sequence_feedback((15.0,) * 6)
            window._sequence_feedback((15.0,) * 6)
        self.assertIsNone(window.sequence)
        self.assertIn("point B was not reached (off by 5.00°)", window.sequence_status.text())

    def test_go_to_selected_and_unreachable_point_rejected(self):
        window = self.window
        self.connect_with_motors()
        self.add_points()
        commands = []
        window.move_requested.connect(lambda *args: commands.append(args))
        window.points_table.selectRow(0)
        for column, value in zip((1, 2, 3), (650, 650, 900)):
            window.points_table.cellWidget(0, column).setValue(value)
        window.go_point.click()
        self.assertIsNone(window.sequence)
        self.assertEqual(commands, [])
        self.assertIn("not reachable", window.status_message.text())
        window.points_table.selectRow(1)
        window.go_point.click()
        self.wait_for(lambda: window.sequence is None, timeout=20)
        self.assertEqual(len(commands), 1)
        np.testing.assert_allclose(self.tool_xyz(self.client._joints), window.points()[1][1], atol=1.0)

    def test_points_at_current_position_are_skipped_not_rejected(self):
        window = self.window
        self.connect_with_motors()
        window._copy_joint_targets(POSES[0])
        window.add_point_from_target()
        window.add_point_from_target()  # Duplicate of A.
        window._copy_joint_targets(POSES[1])
        window.add_point_from_target()
        commands = []
        window.move_requested.connect(lambda *args: commands.append(args))
        window.run_points.click()
        self.wait_for(lambda: window.sequence is None, timeout=30)
        self.assertIn("complete", window.sequence_status.text())
        self.assertEqual(len(commands), 2)
        # Go to the point the robot is already on: completes without a move.
        window.points_table.selectRow(2)
        window.go_point.click()
        self.wait_for(lambda: window.sequence is None)
        self.assertIn("complete", window.sequence_status.text())
        self.assertEqual(len(commands), 2)
        # A cycle with duplicates keeps going; one with nothing to move stops cleanly.
        window.cycle_points.click()
        self.wait_for(lambda: window.sequence is not None and window.sequence["cycle"] >= 2, timeout=40)
        window.execute.click()
        self.wait_for(lambda: self.client._target is None)
        window.points_table.selectRow(0); window.delete_selected_point()
        window.points_table.selectRow(0); window.delete_selected_point()
        window.points_table.selectRow(0)
        self.wait_for(lambda: window.go_point.isEnabled())
        window.go_point.click()
        self.wait_for(lambda: window.sequence is None, timeout=20)
        self.assertIn("complete", window.sequence_status.text())
        self.wait_for(lambda: window.cycle_points.isEnabled())
        window.cycle_points.click()
        self.wait_for(lambda: window.sequence is None)
        self.assertIn("all points are at the current position", window.sequence_status.text())

    def test_points_and_path_drawn_in_3d_view(self):
        window, view = self.window, self.window.robot_view
        points = self.add_points()
        window.path_type.setCurrentIndex(window.path_type.findData("joint"))
        window.refresh_points_view()
        xyz = [p for _, p in points]
        np.testing.assert_allclose(view.points_item.pos * 1000, xyz, atol=1e-6)
        self.assertEqual([label.text for label in view.point_label_items], ["A", "B", "C"])
        self.assertTrue(view.points_path_item.visible())
        segments = view.points_path_item.pos.reshape(-1, 2, 3) * 1000
        np.testing.assert_allclose(segments[0, 0], xyz[0], atol=1.0)
        np.testing.assert_allclose(segments[-1, 1], xyz[2], atol=1.0)
        # A joint move bends away from the straight lines between the points.
        def off_line(vertices):
            def distance(p, a, b):
                t = np.clip(np.dot(p - a, b - a) / np.dot(b - a, b - a), 0, 1)
                return np.linalg.norm(p - (a + t * (b - a)))
            a, b, c = (np.asarray(p, dtype=float) for p in xyz)
            return max(min(distance(p, a, b), distance(p, b, c)) for p in vertices)
        self.assertGreater(off_line(segments.reshape(-1, 3)), 1.0)
        # The linear path is drawn differently and still ends on the points.
        joint_path = view.points_path_item.pos.copy()
        window.path_type.setCurrentIndex(window.path_type.findData("linear"))
        window.refresh_points_view()
        linear = view.points_path_item.pos.reshape(-1, 2, 3) * 1000
        self.assertFalse(joint_path.shape == view.points_path_item.pos.shape
                         and np.allclose(joint_path, view.points_path_item.pos))
        np.testing.assert_allclose(linear[0, 0], xyz[0], atol=1.0)
        np.testing.assert_allclose(linear[-1, 1], xyz[2], atol=1.0)
        # An unreachable point is red and its segments are left out.
        window.points_table.cellWidget(1, 1).setValue(900)
        window.refresh_points_view()
        self.assertEqual(view.point_label_items[1].text, "B (unreachable)")
        np.testing.assert_allclose(view.points_item.color[1], (1.0, 0.25, 0.25, 1.0))
        self.assertFalse(view.points_path_item.visible())
        view.toggle_item("points")
        self.assertFalse(view.points_item.visible())

    def test_linear_path_keeps_flange_on_a_straight_line(self):
        from denso_robot_ui.ui.point_paths import tool_path_mm
        model = self.window.robot_view.model
        path = tool_path_mm(model, POSES[0], POSES[1], None, "linear")
        start, end = path[0], path[-1]
        direction = (end - start) / np.linalg.norm(end - start)
        self.assertLess(np.linalg.norm(np.cross(path - start, direction), axis=1).max(), 1e-6)
        names = [f"joint{i}" for i in range(1, 7)]
        np.testing.assert_allclose(start, model.tcp_pose(dict(zip(names, POSES[0])))[:3, 3] * 1000)
        np.testing.assert_allclose(end, model.tcp_pose(dict(zip(names, POSES[1])))[:3, 3] * 1000)

    def test_run_buttons_need_ready_controller(self):
        window = self.window
        self.add_points()
        window.points_table.selectRow(0)
        self.assertFalse(window.run_points.isEnabled())
        self.assertFalse(window.go_point.isEnabled())
        self.assertTrue(window.update_point.isEnabled())
        self.assertEqual([window.tabs.tabText(i) for i in range(window.tabs.count())],
                         ["Angles && target", "Plotter", "Text plotting", "Tool", "Points", "Surface", "Self-motion",
                          "Settings", "Test"])
        self.assertIs(window.tabs.currentWidget(), window.joint_page)


if __name__ == "__main__":
    unittest.main()
