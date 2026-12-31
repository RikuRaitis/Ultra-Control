"""Offline geometry and motion-gating checks; no hardware is contacted."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from pathlib import Path
from threading import Event
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from denso_robot_ui.robot.collision import SelfCollisionChecker, boxes_overlap, tool_box_corners_mm
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.robot.motion import MotionRejected, MotionStatus
from denso_robot_ui.robot.robot_worker import RobotWorker
from denso_robot_ui.ui.robot_model import VP6242Model, rpy_matrix
from denso_robot_ui.ui.ultra_window import UltraWindow


CLEAR = [0., 0., 19., 0., 0., 0.]
COLLIDING = [0., 120., 120., 0., 0., 0.]
PATH_START = [0., -113.057, 139.259, 65.685, -81.077, 0.]
PATH_END = [0., -93.701, 20.241, -139.615, -100.651, 0.]
# Arm reaching forward, clear of shoulder/elbow/wrist singularities.
LINEAR_START = [0., 30., 100., 0., 50., 0.]
LINEAR_END = [25., 45., 85., 10., 40., 15.]
_checker = None


def checker():
    global _checker
    if _checker is None:
        model = VP6242Model(Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf")
        _checker = SelfCollisionChecker(model)
    return _checker


class CollisionGeometryTests(unittest.TestCase):
    def test_oriented_box_separation_and_containment(self):
        rotation = rpy_matrix(np.radians([0, 0, 45]))
        half = np.array([1., .1, .1])
        self.assertFalse(boxes_overlap(np.zeros(3), rotation, half,
                                       np.array([-.3, .3, 0]), rotation, half))
        self.assertTrue(boxes_overlap(np.zeros(3), np.eye(3), np.ones(3),
                                      np.zeros(3), rotation, np.ones(3) * .1))

    def test_clear_and_colliding_robot_poses(self):
        guard = checker()
        self.assertEqual(guard.collisions(CLEAR), ())
        self.assertEqual(guard.collisions([-80, -31, 83, 14, 66, 140]), ())
        self.assertIn(("base_link", "link4"), guard.collisions(COLLIDING))

    def test_clear_endpoints_do_not_allow_colliding_path(self):
        guard = checker()
        self.assertEqual(guard.collisions(PATH_START), ())
        self.assertEqual(guard.collisions(PATH_END), ())
        with self.assertRaisesRegex(MotionRejected, "path at"):
            guard.validate_path(PATH_START, PATH_END)

    def test_linear_path_follows_straight_flange_line(self):
        guard = checker()
        start = np.array(LINEAR_START)
        end = np.array(LINEAR_END)
        samples = guard.linear_path(start, end)
        flange = lambda q: guard.model.tcp_pose(guard._joint_dict(q))[:3, 3]
        first, last = flange(start), flange(end)
        direction = (last - first) / np.linalg.norm(last - first)
        for q in samples:
            offset = flange(q) - first
            self.assertLess(np.linalg.norm(offset - direction * (offset @ direction)), 0.0006)
        np.testing.assert_allclose(samples[-1], end, atol=0.5)
        self.assertGreater(len(samples), 10)
        guard.validate_path(start, end, path="linear")

    def test_linear_path_rejects_other_configuration_and_unknown_type(self):
        guard = checker()
        start = np.array(LINEAR_START)
        # Same flange pose with the wrist flipped: no straight line can reach it.
        flipped = start + np.array([0., 0., 0., 180., 0., 180.])
        flipped[4] = -start[4]
        np.testing.assert_allclose(guard.model.tcp_pose(guard._joint_dict(flipped)),
                                   guard.model.tcp_pose(guard._joint_dict(start)), atol=1e-9)
        with self.assertRaisesRegex(MotionRejected, "different arm configuration"):
            guard.validate_path(start, flipped, path="linear")
        with self.assertRaisesRegex(MotionRejected, "Unknown path type"):
            guard.validate_path(start, flipped, path="circle")

    def test_invalid_geometry_solver_failure_and_cancellation(self):
        guard = checker()
        with self.assertRaises(ValueError):
            guard.collisions([float("nan")] * 6)
        with self.assertRaisesRegex(ValueError, "incomplete"):
            SelfCollisionChecker(SimpleNamespace(visuals=[]))
        with patch.object(guard, "_linprog", return_value=SimpleNamespace(status=4)):
            with self.assertRaisesRegex(ValueError, "could not be completed"):
                guard.collisions(COLLIDING)
        with self.assertRaisesRegex(MotionRejected, "cancelled"):
            guard.validate_path(CLEAR, PATH_END, cancelled=lambda: True)

    def test_a_pose_the_solver_cannot_decide_is_decided_by_the_overlap_depth(self):
        # The yes-or-no solve can end without an answer (status 4; seen with the frog drawing).
        guard = checker()
        solve, undecided = guard._linprog, []

        def no_answer(c, **kwargs):
            if len(c) == 3:
                undecided.append(1)
                return SimpleNamespace(status=4)
            return solve(c, **kwargs)

        rng = np.random.default_rng(3)
        poses = [COLLIDING, CLEAR, *(np.array(CLEAR) + rng.uniform(-1, 1, (60, 6)) * [170, 60, 60, 180, 110, 180])]
        expected = [guard.collisions(pose) for pose in poses]
        # Without the quick plane test, which settles most of these before the solve.
        with patch.object(guard, "_linprog", side_effect=no_answer), \
                patch.object(guard, "_plane_between", return_value=False):
            self.assertEqual([guard.collisions(pose) for pose in poses], expected)
        self.assertGreater(len(undecided), 5)
        self.assertTrue(any(expected))


class ClearManyTests(unittest.TestCase):
    """clear_many: the guard's quick tests for many poses at once (10.1 #26)."""

    def test_clear_poses_are_clear_to_the_guard(self):
        from denso_robot_ui import config
        from denso_robot_ui.robot.collision import TOOL_BOX_MM
        guard = SelfCollisionChecker(checker().model)
        guard.set_tool_box(dict(TOOL_BOX_MM))
        limits = np.array([config.JOINT_LIMITS[f"J{i}"] for i in range(1, 7)], float)
        poses = np.random.default_rng(7).uniform(limits[:, 0], limits[:, 1], (400, 6))
        poses = np.vstack([poses, COLLIDING, PATH_START, LINEAR_START, [np.nan] * 6])
        clear = guard.clear_many(poses)
        exact = np.array([np.isfinite(row).all() and not guard.collisions(row) for row in poses])
        self.assertFalse((clear & ~exact).any())  # Never clear where the guard finds a collision.
        self.assertGreater(clear.sum(), 0.8 * exact.sum())  # And most clear poses are found.
        self.assertFalse(clear[-4] or clear[-1])

    def test_doubts_find_the_same_collisions(self):
        from denso_robot_ui import config
        from denso_robot_ui.robot.collision import TOOL_BOX_MM
        guard = SelfCollisionChecker(checker().model)
        guard.set_tool_box(dict(TOOL_BOX_MM))
        limits = np.array([config.JOINT_LIMITS[f"J{i}"] for i in range(1, 7)], float)
        poses = np.random.default_rng(11).uniform(limits[:, 0], limits[:, 1], (200, 6))
        poses = np.vstack([poses, COLLIDING, PATH_START, LINEAR_START])
        found = 0
        with patch.object(SelfCollisionChecker, "_plane_between", return_value=False):
            exact = [guard.collisions(row) for row in poses]  # Every pair, by the last test itself.
        for row, doubts, truth in zip(poses, guard.doubts_many(poses), exact):
            only = () if doubts is None else guard.collisions(row, only=doubts[0], ground=doubts[1])
            self.assertEqual(only, truth)
            self.assertEqual(guard.collisions(row), truth)
            found += bool(truth)
        self.assertGreater(found, 10)

    def test_batch_poses_match_the_model(self):
        guard = checker()
        poses = np.array([LINEAR_START, LINEAR_END, PATH_END])
        many = guard._poses_many(poses)
        for row, joints in enumerate(poses):
            one = guard.model.forward_kinematics(guard._joint_dict(joints))
            for link, pose in one.items():
                np.testing.assert_allclose(many[link][row], pose, atol=1e-12)


class CollisionWorkerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.client = MockRobotClient()
        self.client.connect("mock", 5007)
        self.client.start_robs_slave()
        self.client.set_motors = Mock(wraps=self.client.set_motors)
        self.client.move_joints = Mock(wraps=self.client.move_joints)
        self.worker = RobotWorker(self.client, checker(), True)
        self.messages = []
        self.worker.message.connect(self.messages.append)
        self.addCleanup(self.client.disconnect)

    def assert_no_motion_writes(self):
        self.client.set_motors.assert_not_called()
        self.client.move_joints.assert_not_called()
        self.assertTrue(any("Self-collision" in text for text in self.messages))

    def test_target_and_fresh_current_collision_block_before_motors(self):
        self.worker.move(COLLIDING, 1)
        self.assert_no_motion_writes()
        self.client._joints = list(COLLIDING)
        self.worker.move(CLEAR, 1)
        self.assert_no_motion_writes()
        self.assertTrue(any("current pose" in text for text in self.messages))

    def test_intermediate_collision_blocks_before_motors(self):
        self.client._joints = list(PATH_START)
        self.worker.move(PATH_END, 1)
        self.assert_no_motion_writes()
        self.assertTrue(any("path at" in text for text in self.messages))

    def test_unavailable_or_failing_checker_blocks_motion(self):
        target = list(self.client._joints)
        target[5] += 1
        for guard in (None, Mock(validate_path=Mock(side_effect=RuntimeError("geometry failure")))):
            self.worker.collision_checker = guard
            self.worker.move(target, 1)
            self.assert_no_motion_writes()

    def test_clear_path_and_disabled_guard(self):
        target = list(self.client._joints)
        target[5] += 1
        self.worker.move(target, 1)
        self.client.move_joints.assert_called_once()
        self.client.halt()
        self.worker.set_collision_guard(False)
        self.worker.move(COLLIDING, 1)
        self.assertEqual(self.client.move_joints.call_count, 2)

    def test_linear_path_is_checked_and_sent_as_linear(self):
        self.client._joints = list(LINEAR_START)
        target = list(LINEAR_END)
        guard = Mock(wraps=checker())
        self.worker.collision_checker = guard
        self.worker.move(target, 1, "linear")
        self.assertEqual(guard.validate_path.call_args.kwargs["path"], "linear")
        self.assertEqual(self.client.move_joints.call_args.kwargs, {"path": "linear"})
        self.assertEqual(self.client.last_path, "linear")
        self.client.halt()
        self.client.move_joints.reset_mock()
        self.worker.move(target, 1, "spiral")
        self.client.move_joints.assert_not_called()
        self.assertTrue(any("Unknown path type" in text for text in self.messages))

    def test_changed_pose_after_motor_enable_is_rechecked(self):
        original = self.client.set_motors

        def enable_and_change_pose(enabled):
            message = original(enabled)
            self.client._joints = list(COLLIDING)
            return message

        self.client.set_motors = enable_and_change_pose
        target = list(self.client._joints)
        target[5] += 1
        self.worker.move(target, 1)
        self.client.move_joints.assert_not_called()
        self.assertTrue(any("current pose" in text for text in self.messages))

    def test_pose_change_during_check_rejects_stale_path(self):
        target = list(self.client._joints)
        target[5] += 1
        guard = Mock()
        guard.validate_path.side_effect = lambda *args, **kwargs: setattr(self.client, "_joints", list(COLLIDING))
        self.worker.collision_checker = guard
        self.worker.move(target, 1)
        self.client.set_motors.assert_not_called()
        self.client.move_joints.assert_not_called()
        self.assertTrue(any("Robot moved during" in text for text in self.messages))


class CollisionGuiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def setUp(self):
        self.client = MockRobotClient()
        guard = checker()
        # The window builds its checker on first use, so the patch stays until the test ends.
        patcher = patch("denso_robot_ui.robot.collision.SelfCollisionChecker", return_value=guard)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.addCleanup(guard.set_tool_box, None)  # The window gives the shared checker its tool.
        with patch("denso_robot_ui.config.SELF_COLLISION_GUARD_ENABLED", False), \
                patch("denso_robot_ui.config.PATH_TYPE", "joint", create=True), \
                patch("denso_robot_ui.ui.robot_view.VP6242Model", return_value=guard.model):
            self.window = UltraWindow(self.client, mock=True)
            self.window.execute_mode.setChecked(True)  # Tests drive the mock robot.

    def wait_for(self, predicate):
        deadline = time.monotonic() + 5
        while not predicate() and time.monotonic() < deadline:
            QTest.qWait(10)
        self.assertTrue(predicate(), "Timed out waiting for worker")

    def tearDown(self):
        self.window.close()
        self.wait_for(lambda: not self.window.thread.isRunning())
        self.app.processEvents()

    def test_highlight_move_gating_and_stop_remains_available(self):
        window = self.window
        window.state = "Connected"
        window.have_state = True
        window.snapshot = SimpleNamespace(motion=MotionStatus(True, "ready", False, True, True, True))
        window.self_collision_guard.setChecked(True)
        window._copy_joint_targets(COLLIDING)
        window._flush_collision_preview()  # The preview follows target changes after at most 50 ms.
        self.assertFalse(window.execute.isEnabled())
        self.assertIn("possible self-collision", window.collision_status.text())
        window.robot_view.set_target_opacity(0.3)
        red_links = [item for visual, item in window.robot_view.target_items if visual.link == "link4"]
        self.assertTrue(all(item.opts["color"] == (1., .18, .12, .3) for item in red_links))
        window.move_pending = True
        window._update_controls()
        self.assertEqual(window.execute.text(), "Stop")
        self.assertTrue(window.execute.isEnabled())
        window.move_pending = False
        window._update_controls()
        window.self_collision_guard.setChecked(False)
        self.assertTrue(window.execute.isEnabled())
        self.assertTrue(all(item.opts["color"][0] != 1. for item in red_links))

    def test_tool_tab_box_reaches_the_checker_and_the_tool(self):
        window = self.window
        self.assertEqual(window.tool_box_mm(), {"x_up": 90.0, "x_down": 80.0, "y": 50.0, "z": 60.0,
                                                "x_offset": 0.0, "y_offset": 0.0, "z_offset": 0.0})
        guard = window.collision_checker()
        np.testing.assert_allclose(guard.tool_shapes_mm[0], tool_box_corners_mm(window.tool_box_mm()))
        window.tool_box["x_up"].setValue(120.0)
        self.assertEqual(guard.tool_shapes_mm[0][:, 0].min(), -120.0)
        self.assertEqual(window.tool_tab.tool.box_mm["x_up"], 120.0)  # Saved with the tool.
        window.tool_box["z"].setValue(0.0)  # No volume: no box.
        self.assertEqual(guard.tool_shapes_mm, [])
        self.assertIsNone(window.tool_points_mm())

    def test_tool_box_drawn_on_the_flange_and_red_when_it_collides(self):
        window = self.window
        view = window.robot_view
        view.set_item_visible("tool_box_target", True)  # Whatever the user's saved View panel says.
        view.set_item_visible("tool_box", True)
        view.panel.set_style("robot_target", opacity=0.55)
        view.panel.set_style("robot", **{view._robot_opacity_field(): 1.0})
        edges, faces = view.tool_box_items[1]
        self.assertTrue(edges.visible())
        np.testing.assert_allclose(view.tool_box_corners.min(axis=0), [-0.09, -0.025, 0.0])
        flange = view.link_poses(view.target)["tool0"]
        np.testing.assert_allclose(edges.transform().matrix(), flange, atol=1e-6)  # Follows the flange.
        view.set_target_collisions({"link4", "tool0"})
        self.assertEqual(tuple(np.round(faces.opts["color"][:3], 2)), (1.0, 0.18, 0.12))
        view.set_target_collisions(set())
        self.assertNotEqual(tuple(np.round(faces.opts["color"][:3], 2)), (1.0, 0.18, 0.12))
        window.tool_box["z"].setValue(0.0)  # No volume: not drawn.
        self.assertFalse(edges.visible())
        view.set_item_visible("tool_box_target", False)
        window.tool_box["z"].setValue(60.0)
        self.assertFalse(edges.visible())
        self.assertTrue(view.tool_box_items[0][0].visible())  # The live robot's box stays.

    def test_checker_failure_blocks_move(self):
        window = self.window
        window.state = "Connected"
        window.have_state = True
        window.snapshot = SimpleNamespace(motion=MotionStatus(True, "ready", False, True, True, True))
        window._collision_checker = None
        window._collision_setup_error = "missing geometry"
        window.self_collision_guard.setChecked(True)
        self.assertFalse(window.execute.isEnabled())
        self.assertIn("missing geometry", window.collision_status.text())

    def test_stop_interrupts_preflight_before_motor_or_move(self):
        window = self.window
        window.connection_button.click()
        self.wait_for(lambda: window.have_state)
        window.self_collision_guard.setChecked(True)
        window.joint_spins[5].setValue(window.joint_spins[5].value() + 1)
        started = Event()

        def validate(*args, cancelled):
            started.set()
            while not cancelled():
                time.sleep(.002)
            raise MotionRejected("Move cancelled during self-collision check")

        with patch.object(checker(), "validate_path", side_effect=validate):
            window.execute.click()
            self.wait_for(started.is_set)
            self.assertEqual(window.execute.text(), "Stop")
            window.execute.click()
            self.wait_for(lambda: not window.move_pending)
        self.assertFalse(self.client._motors_on)
        self.assertIsNone(self.client._target)


class ToolBoxTests(unittest.TestCase):
    """The pen holder as a box on the flange (Tool tab), until there is a 3D model of it."""

    PLOTTING = [-4.7, 96.5, 66.6, 10.8, 95.0, -176.9]  # Pen down on the paper, wrist bent 95°.

    @classmethod
    def setUpClass(cls):
        from denso_robot_ui.robot.collision import TOOL_BOX_MM
        cls.guard = SelfCollisionChecker(checker().model)
        cls.guard.ground_check = False  # The default box reaches 3 mm past the pen tip (test_tool tests the ground).
        cls.default = dict(TOOL_BOX_MM)

    def tearDown(self):
        self.guard.set_tool_box(None)

    def test_default_box_corners(self):
        from denso_robot_ui.robot.collision import tool_box_corners_mm
        corners = tool_box_corners_mm(self.default)
        np.testing.assert_allclose(corners.min(axis=0), [-90, -25, 0])
        np.testing.assert_allclose(corners.max(axis=0), [80, 25, 60])
        self.assertIsNone(tool_box_corners_mm(None))

    def test_box_on_the_flange_is_clear_while_plotting(self):
        self.guard.set_tool_box(self.default)
        self.assertEqual(self.guard.collisions(self.PLOTTING), ())  # link5 behind the flange face is skipped.

    def test_box_reaching_into_the_arm_is_found_and_named(self):
        from denso_robot_ui.robot.collision import pairs_text
        self.guard.set_tool_wrist_check(True)
        self.addCleanup(self.guard.set_tool_wrist_check, False)
        self.guard.set_tool_box({**self.default, "z_offset": -150.0})  # Back through the wrist.
        pairs = self.guard.collisions(self.PLOTTING)
        self.assertIn(("link5", "tool0"), pairs)
        self.assertIn("link5 / tool", pairs_text(pairs))
        self.guard.set_tool_box(None)
        self.assertEqual(self.guard.collisions(self.PLOTTING), ())

    def test_wrist_check_is_a_setting(self):
        box = {**self.default, "z_offset": -2.0}  # Just behind the flange face: touches link5's envelope.
        self.guard.set_tool_box(box)
        self.assertNotIn(("link5", "tool0"), self.guard.collisions(self.PLOTTING))  # Off by default.
        self.guard.set_tool_wrist_check(True)
        self.addCleanup(self.guard.set_tool_wrist_check, False)
        self.assertIn(("link5", "tool0"), self.guard.collisions(self.PLOTTING))
        self.assertEqual(self.guard.tool_box_mm, box)
        self.guard.set_tool_box({**self.default, "z_offset": -0.0001})  # On the face (rounding): never reaches it.
        self.assertNotIn(("link5", "tool0"), self.guard.collisions(self.PLOTTING))

    def test_long_box_hits_the_arm_with_the_wrist_bent(self):
        self.guard.set_tool_box({**self.default, "x_up": 200.0})
        self.assertTrue(any("tool0" in pair for pair in self.guard.collisions(self.PLOTTING)))


if __name__ == "__main__":
    unittest.main()
