import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import time
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from denso_robot_ui.ui.button_styles import button_color
from denso_robot_ui import config
from denso_robot_ui.robot.collision import SelfCollisionChecker
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.tests import make_test_tool
from denso_robot_ui.ui import motion_preview, self_motion_tab as sm
from denso_robot_ui.ui.robot_model import VP6242Model, tool_pose
from denso_robot_ui.ui.ultra_window import UltraWindow, tool_axis_error
from denso_robot_ui.ui.view_panel import default_styles

OFFSET = np.array([0.05, 0.0, 0.01])
LIMITS = list(config.JOINT_LIMITS.values())
TOLERANCE_MM = 0.01
SIMULATE_TOLERANCE_MM = 0.1


def tip(model, joints, offset=OFFSET):
    return tool_pose(model.tcp_pose(dict(zip(sm.NAMES, [float(v) for v in joints]))), offset)[:3, 3]


class PlanningTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = VP6242Model(Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf")
        cls.checker = SelfCollisionChecker(cls.model)

    def seed(self, axis, xyz=(0.30, 0.0, 0.20)):
        """A pose with tool `axis` straight down, the tip at `xyz`."""
        solution = self.model.solve_tcp_ik(np.asarray(xyz), {f"joint{i}": v for i, v in enumerate(
            (0, 30, 90, 0, 60, 0), 1)}, down_axis=axis, tool_offset=OFFSET)
        self.assertTrue(solution.converged)
        return [solution.joint_deg[name] for name in sm.NAMES]

    def check_step(self, seed, axis, tilt, rng):
        tcp = tip(self.model, seed)
        points, planned = sm.plan_step(self.model, self.checker, seed, tcp, OFFSET, axis, tilt, rng, LIMITS)
        self.assertTrue(np.allclose(points[0], seed))
        # The pen tip stays put at every point of the free curve (solved exactly) ...
        for joints in points:
            self.assertLess(np.linalg.norm(tip(self.model, joints) - tcp) * 1000, TOLERANCE_MM)
        # ... and close to it at the poses Simulate shows between them (joint space, points CURVE_STEP_DEG apart).
        self.assertEqual(len(planned), 1)  # One move, eased in and out once.
        self.assertLessEqual(len(points), sm.MAX_CURVE_POINTS)
        for elapsed in np.linspace(0, motion_preview.total_s(planned), 120):
            self.assertLess(np.linalg.norm(tip(self.model, motion_preview.pose_at(planned, elapsed)) - tcp) * 1000,
                            SIMULATE_TOLERANCE_MM)
        # The tool axis ends inside the cone; the joints keep clear of their limits and of J5 = 0.
        self.assertLessEqual(tool_axis_error(self.model, points[-1], axis), tilt + 0.01)
        for joints in points[1:]:
            for value, (low, high) in zip(joints, LIMITS):
                self.assertTrue(low + sm.LIMIT_MARGIN_DEG <= value <= high - sm.LIMIT_MARGIN_DEG)
            self.assertGreaterEqual(abs(joints[4]), sm.J5_MIN_DEG)
        self.assertTrue(sm.is_lively(np.abs(np.asarray(points) - np.asarray(seed)).max(axis=0)))
        return points

    def test_tip_fixed_and_tool_axis_in_cone_for_every_orientation_and_limit(self):
        for axis in (2, 0, 1):
            for tilt in (0.0, 30.0, 90.0):
                rng = np.random.default_rng(7 + axis)
                seed = self.seed(axis)
                for _ in range(3):  # Steps chain: each starts where the last ended.
                    seed = self.check_step(seed, axis, tilt, rng)[-1]

    def test_zero_tilt_only_turns_the_tool_about_its_axis(self):
        seed = self.seed(2)
        points = self.check_step(seed, 2, 0.0, np.random.default_rng(3))
        for joints in points:
            self.assertLess(tool_axis_error(self.model, joints, 2), 0.01)

    def test_start_outside_the_cone_comes_back_in(self):
        seed = self.seed(2)
        tilted = [seed[0], seed[1], seed[2], seed[3], seed[4] + 25.0, seed[5]]  # About 25° off down.
        self.assertGreater(tool_axis_error(self.model, tilted, 2), 15.0)
        rng = np.random.default_rng(4)
        points = self.check_step(tilted, 2, 10.0, rng)
        self.assertLessEqual(tool_axis_error(self.model, points[-1], 2), 10.01)

    def test_gives_up_with_a_reason_when_no_target_is_valid(self):
        seed = self.seed(2)
        with patch.object(sm, "is_lively", return_value=False):
            with self.assertRaises(sm.SelfMotionError) as raised:
                sm.plan_step(self.model, self.checker, seed, tip(self.model, seed), OFFSET, 2, 30.0,
                             np.random.default_rng(1), LIMITS)
        self.assertIn(f"no valid target after {sm.MAX_DRAWS} draws", str(raised.exception))
        self.assertIn("too little joint motion", str(raised.exception))

    def test_collisions_and_limit_margins_reject_a_draw(self):
        seed = self.seed(2)
        tcp = tip(self.model, seed)
        with patch.object(self.checker, "collisions", return_value=(("link1", "link4"),)):
            with self.assertRaises(sm.SelfMotionError) as raised:
                sm.plan_step(self.model, self.checker, seed, tcp, OFFSET, 2, 30.0, np.random.default_rng(1), LIMITS)
        self.assertIn("collision", str(raised.exception))
        tight = [(-3.0, 3.0)] * 6  # Margins leave no room.
        with self.assertRaises(sm.SelfMotionError) as raised:
            sm.plan_step(self.model, self.checker, seed, tcp, OFFSET, 2, 30.0, np.random.default_rng(1), tight)
        self.assertIn("joint limit", str(raised.exception))

    def test_free_keeps_the_tip_fixed_and_turns_freely(self):
        rng = np.random.default_rng(11)
        seed = self.seed(2)
        tcp = tip(self.model, seed)
        for _ in range(3):
            points, _ = sm.plan_step(self.model, self.checker, seed, tcp, OFFSET, None, 0.0, rng, LIMITS)
            for joints in points:
                self.assertLess(np.linalg.norm(tip(self.model, joints) - tcp) * 1000, 0.01)
            self.assertTrue(sm.is_lively(np.abs(np.asarray(points) - np.asarray(seed)).max(axis=0)))
            seed = points[-1]

    def test_random_turn_stays_within_its_limit(self):
        from scipy.spatial.transform import Rotation
        rng = np.random.default_rng(2)
        current = Rotation.from_rotvec([0.3, -0.2, 1.0]).as_matrix()
        for _ in range(50):
            turned = sm.random_turn(rng, current)
            angle = np.degrees(Rotation.from_matrix(current.T @ turned).magnitude())
            self.assertLessEqual(angle, sm.FREE_TURN_DEG + 1e-9)

    def test_a_step_turns_smoothly_through_several_orientations(self):
        """2026-12-15: one free curve per step, through STEP_KEYS orientations, points evenly spaced."""
        seed = self.seed(2)
        tcp = tip(self.model, seed)
        rng = np.random.default_rng(3)
        for _ in range(50):  # Draws as plan_step makes them; some turn too far or leave the reach.
            current, keys = self.model.tcp_pose(dict(zip(sm.NAMES, seed)))[:3, :3], []
            for _ in range(3):
                current = sm.random_orientation(rng, 2, 30.0, current)
                keys.append(current)
            try:
                points, turn = sm.smooth_waypoints(self.model, seed, tcp, OFFSET, keys)
                break
            except sm.SelfMotionError:
                continue
        else:
            self.fail("no draw gave a smooth path")
        from scipy.spatial.transform import Rotation
        rotations = Rotation.from_matrix([self.model.tcp_pose(dict(zip(sm.NAMES, q)))[:3, :3] for q in points])
        steps = np.degrees((rotations[:-1].inv() * rotations[1:]).magnitude())
        self.assertLessEqual(steps.max(), sm.CURVE_STEP_DEG + 0.05)
        self.assertLess(steps.max() - steps.min(), 0.2)  # Even: a steady turn rate on the robot.
        self.assertAlmostEqual(float(steps.sum()), turn, delta=0.5)
        np.testing.assert_allclose(rotations[-1].as_matrix(), keys[-1], atol=1e-6)

    def test_a_step_starts_the_way_the_step_before_ended(self):
        """2026-12-16: steps run on into each other; a step planned with the step before's last
        turn (lead) leaves the seed in about that direction, with the pen tip fixed."""
        seed = self.seed(2)
        tcp = tip(self.model, seed)
        rng = np.random.default_rng(4)
        from scipy.spatial.transform import Rotation
        start = Rotation.from_matrix(self.model.tcp_pose(dict(zip(sm.NAMES, seed)))[:3, :3])
        lead = (start * Rotation.from_rotvec([0.0, -np.radians(sm.CURVE_STEP_DEG), 0.0])).as_matrix()  # Turning about tool +Y.
        for _ in range(50):
            current, keys = start.as_matrix(), []
            for _ in range(3):
                current = sm.random_orientation(rng, 2, 30.0, current)
                keys.append(current)
            try:
                with_lead, _ = sm.smooth_waypoints(self.model, seed, tcp, OFFSET, keys, lead=lead)
                plain, _ = sm.smooth_waypoints(self.model, seed, tcp, OFFSET, keys)
                break
            except sm.SelfMotionError:
                continue
        else:
            self.fail("no draw gave a smooth path")
        for points in (with_lead, plain):
            for q in points:
                self.assertLess(np.linalg.norm(tip(self.model, q) - tcp) * 1000, 0.01)
        incoming = (Rotation.from_matrix(lead).inv() * start).as_rotvec()

        def bend(points):  # Angle between the incoming turn and the first turn of the step.
            first = (start.inv() * Rotation.from_matrix(self.model.tcp_pose(dict(zip(sm.NAMES, points[1])))[:3, :3])).as_rotvec()
            return np.degrees(np.arccos(np.clip(incoming @ first / np.linalg.norm(incoming) / np.linalg.norm(first), -1, 1)))
        self.assertLess(bend(with_lead), bend(plain))
        self.assertLess(bend(with_lead), 45.0)

    def test_the_turn_leaves_the_way_the_step_before_ended(self):
        """2026-12-16: steps join without a corner (the turn's direction is continuous)."""
        from scipy.spatial.transform import Rotation
        rng = np.random.default_rng(4)
        keys = Rotation.from_rotvec(np.radians(25) * rng.normal(size=(4, 3)) / np.sqrt(3))
        incoming = np.array([0.0, 0.6, 0.8])
        samples = sm.hermite_turn(keys, incoming)
        first = (samples[0].inv() * samples[1]).as_rotvec()
        self.assertGreater(first @ incoming / np.linalg.norm(first), np.cos(np.radians(1.0)))
        # It passes through every key; inside, the direction turns gradually (no corner).
        for key in keys:
            self.assertLess(np.degrees(np.min((samples.inv() * key).magnitude())), 0.01)
        steps = [(a.inv() * b).as_rotvec() for a, b in zip(samples[:-1], samples[1:])]
        bends = [np.degrees(np.arccos(np.clip(u @ v / np.linalg.norm(u) / np.linalg.norm(v), -1, 1)))
                 for u, v in zip(steps, steps[1:])]
        self.assertLess(max(bends), 5.0)  # Samples about 0.1° apart.

    def test_simulate_steps_run_on_at_even_speed(self):
        """2026-12-16: only the first step eases in; the steps after it run at even speed, so
        the target does not slow to rest at the joins."""
        frames = np.linspace(0.0, 10.0, 11)[:, None] * np.ones(6)
        planned = [(frames, 2.0)]
        speed = lambda ease, t: (motion_preview.pose_at(planned, t + 1e-3, ease)[0]  # noqa: E731
                                 - motion_preview.pose_at(planned, t - 1e-3, ease)[0]) / 2e-3
        self.assertAlmostEqual(speed("none", 0.01), 5.0, places=3)
        self.assertAlmostEqual(speed("none", 1.99), 5.0, places=3)
        self.assertLess(speed("in", 0.01), 0.2)        # From rest ...
        self.assertAlmostEqual(speed("in", 1.999), 5.0, delta=0.05)  # ... to the even speed.
        self.assertLess(speed("both", 1.99), 0.2)      # Other moves still stop gently.

    def test_a_step_is_paced_by_the_flange_as_the_robot_runs_it(self):
        """Robot 2026-12-17 (B8): the RC7 runs a free curve at the flange's linear speed, whatever
        the joints do; a step takes its flange path at the run's speed, and Simulate plays the
        flange at an even speed."""
        seed = self.seed(0)
        tcp = tip(self.model, seed)
        points, planned = sm.plan_step(self.model, self.checker, seed, tcp, OFFSET, 0, 30.0,
                                       np.random.default_rng(2), LIMITS, None, 40.0)
        seconds = planned[0][1]
        path_mm = sm.flange_path(self.model, points)[-1]
        self.assertGreaterEqual(seconds, path_mm / 40.0 - 1e-9)
        times = np.linspace(0.0, seconds, 401)
        along = sm.flange_path(self.model, [motion_preview.pose_at(planned, t, "none") for t in times])
        self.assertLess(np.abs(along - along[-1] * times / seconds).max(), 0.01 * along[-1])

    def test_one_run_speed_turns_the_tool_as_the_plot_model_does(self):
        """Robot 2026-12-17: a speed share per step stopped the RC7 (60D0); the run's one speed
        keeps the tool turning, on its lever round the pen tip, at the plot model's turn rate."""
        from denso_robot_ui.plotter.timing import SPEED_MM_S_PER_PERCENT, TURN_DEG_S_PER_PERCENT
        lever = np.array([0.0741, 0.0, 0.0224])  # HorizontalHolder: about 77 mm.
        speed = sm.run_speed(10.0, lever)
        self.assertAlmostEqual(speed, 5.1, delta=0.05)
        turn = np.degrees(speed * SPEED_MM_S_PER_PERCENT / (np.linalg.norm(lever) * 1000))
        self.assertAlmostEqual(turn, 10.0 * TURN_DEG_S_PER_PERCENT, delta=0.5)
        self.assertEqual(sm.run_speed(10.0, [0.0, 0.0, 0.174]), 10.0)  # A long lever: the speed itself.
        self.assertEqual(sm.run_speed(10.0, [0.0, 0.0, 0.0]), 1.0)  # Never under 1% ...
        self.assertEqual(sm.run_speed(0.5, [0.0, 0.0, 0.0]), 0.5)  # ... unless the speed itself is.

    def test_legs_are_short_enough_for_the_tolerance(self):
        for turn in (1.0, 20.0, 60.0):
            legs = sm.leg_count(turn, OFFSET)
            radius_mm = np.linalg.norm(OFFSET) * 1000
            self.assertLessEqual(radius_mm * (1 - np.cos(np.radians(turn / legs / 2))), sm.TCP_TOLERANCE_MM)
        self.assertEqual(sm.leg_count(40.0, np.zeros(3)), 4)  # No offset: the flange does not move.


class SelfMotionWindowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def setUp(self):
        with patch.object(config, "POINTS", [], create=True), \
                patch.object(config, "VIEW_ITEMS", default_styles(), create=True), \
                patch.object(config, "TOOL_PATH", str(make_test_tool(tcp_mm=list(OFFSET * 1000)))), \
                patch.object(config, "SELF_MOTION_ORIENTATION", None, create=True), \
                patch.object(config, "SELF_MOTION_TILT_LIMIT_DEG", sm.DEFAULT_TILT_LIMIT_DEG, create=True):
            self.client = MockRobotClient()
            self.window = UltraWindow(self.client, mock=True)
        self.window.speed.setValue(100)
        self.tab = self.window.self_motion
        self.tab.rng = np.random.default_rng(5)
        self.client._joints = [0.0, 30.0, 90.0, 0.0, 60.0, 0.0]  # The mock's tool points down.
        self.window.preview_rate = 4.0  # Play the previews quickly.
        self.window.tabs.setCurrentWidget(self.tab)

    def tearDown(self):
        self.window.close()
        self.wait_for(lambda: not self.window.thread.isRunning())
        self.app.processEvents()

    def wait_for(self, condition, timeout=20):
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            QTest.qWait(10)
        self.assertTrue(condition(), "Timed out waiting for Qt condition; messages: " + " | ".join(self.window.recent_messages))

    def connect_with_motors(self):
        window = self.window
        window.execute_mode.click()
        self.wait_for(lambda: window.have_state and window._robot_step is None and window.client._motors_on)

    def tip(self, joints):
        return tip(self.window.robot_view.model, joints)

    def test_tab_defaults_and_terms(self):
        window, tab = self.window, self.tab
        self.assertEqual(window.tabs.tabText(window.tabs.indexOf(tab)), "Self-motion")
        self.assertEqual([tab.orientation.itemText(i) for i in range(tab.orientation.count())],
                         ["Free", "Tool Z down", "Tool X down", "Tool Y down"])
        self.assertEqual((tab.orientation.currentText(), tab.tilt.value()), ("Tool Z down", 30))
        self.assertEqual((tab.tilt.minimum(), tab.tilt.maximum()), (0, 90))
        self.assertIn(tab.start_button, window.move_buttons())

    def test_orientation_defaults_to_the_jog_tab_unless_it_is_free(self):
        window = self.window
        window.axis_down.setCurrentIndex(3)  # Tool Y down.
        with patch.object(config, "SELF_MOTION_ORIENTATION", None, create=True):
            tab = type(self.tab)(window)
            self.assertEqual(tab.orientation.currentText(), "Tool Y down")
        window.axis_down.setCurrentIndex(0)  # Free.
        with patch.object(config, "SELF_MOTION_ORIENTATION", None, create=True):
            tab = type(self.tab)(window)
            self.assertEqual(tab.orientation.currentText(), "Tool Z down")

    def test_free_disables_the_tilt_limit_and_is_saved(self):
        tab = self.tab
        tab.orientation.setCurrentIndex(tab.orientation.findText("Free"))
        self.assertFalse(tab.tilt.isEnabled())
        self.assertEqual(tab.settings()["SELF_MOTION_ORIENTATION"], 0)
        tab.orientation.setCurrentIndex(tab.orientation.findText("Tool Z down"))
        self.assertTrue(tab.tilt.isEnabled())
        with patch.object(config, "SELF_MOTION_ORIENTATION", 0, create=True):
            loaded = type(tab)(self.window)
        self.assertEqual(loaded.orientation.currentText(), "Free")
        self.assertFalse(loaded.tilt.isEnabled())

    def test_settings_are_saved_and_loaded(self):
        self.tab.orientation.setCurrentIndex(2)  # Tool X down.
        self.tab.tilt.setValue(12)
        self.assertEqual(self.tab.settings(), {"SELF_MOTION_ORIENTATION": 2, "SELF_MOTION_TILT_LIMIT_DEG": 12})
        with patch.object(config, "SELF_MOTION_ORIENTATION", 3, create=True), \
                patch.object(config, "SELF_MOTION_TILT_LIMIT_DEG", 55, create=True):
            loaded = type(self.tab)(self.window)
        self.assertEqual((loaded.orientation.currentText(), loaded.tilt.value()), ("Tool Y down", 55))

    def test_simulate_keeps_the_tip_fixed_until_stop(self):
        window, tab = self.window, self.tab
        window._copy_joint_targets([0, 30, 90, 0, 60, 0])
        tcp = self.tip([s.value() for s in window.joint_spins])
        shown = []
        original = window.robot_view.set_target
        window.robot_view.set_target = lambda joints: (shown.append(list(joints)), original(joints))[1]
        self.assertTrue(window.execute.isEnabled())
        self.assertEqual(window.execute.text(), "Simulate")
        window.execute.click()  # The Motion box button starts it.
        self.assertTrue(tab.running)
        self.assertEqual(window.execute.text(), "Stop")
        self.wait_for(lambda: tab.steps >= 3)
        self.assertEqual(window.execute.text(), "Stop")
        shown_before_stop = len(shown)
        window.execute.click()  # Stop.
        self.assertFalse(tab.running)
        self.assertIsNone(window._preview_move)
        self.assertEqual(window.execute.text(), "Simulate")
        steps = tab.steps
        QTest.qWait(300)
        self.assertEqual(tab.steps, steps)  # Nothing goes on after Stop.
        self.assertGreater(shown_before_stop, 6)
        # The joint boxes round to 0.01° (about 0.04 mm at the tip) where a step ends; the steps
        # themselves are planned from unrounded joints (PlanningTests: 0.01 mm).
        for joints in shown:
            self.assertLess(np.linalg.norm(self.tip(joints) - tcp) * 1000, 0.05)
        spins = [s.value() for s in window.joint_spins]
        self.assertLess(np.linalg.norm(self.tip(spins) - tcp) * 1000, 0.05)
        self.assertLessEqual(tool_axis_error(window.robot_view.model, spins, 2), 30.0 + 0.01)
        self.assertTrue(any("Self-motion started" in text for text in window.recent_messages))
        self.assertIn("Self-motion stopped by user", window.status_message.text())

    def test_simulate_stops_with_a_message_when_no_target_is_found(self):
        window, tab = self.window, self.tab
        window._copy_joint_targets([0, 30, 90, 0, 60, 0])
        from concurrent.futures import ThreadPoolExecutor
        tab.shutdown()
        tab._pool = ThreadPoolExecutor(max_workers=1)  # In this process, where the patch applies.
        with patch.object(sm, "plan_step", side_effect=sm.SelfMotionError("no valid target after 40 draws (test)")):
            tab.start()
            self.wait_for(lambda: not tab.running)  # Planned in the background.
        self.assertIn("Self-motion stopped: no valid target after 40 draws", window.status_message.text())

    def test_does_not_start_at_the_wrist_singularity(self):
        window, tab = self.window, self.tab
        window._copy_joint_targets([0, -35, 130.6, 0, 0, 0])  # J5 = 0: no draw can succeed.
        tab.start()
        self.assertFalse(tab.running)
        self.assertIsNone(window._preview_move)
        self.assertIn("wrist singularity", window.status_message.text())

    def test_leaving_the_tab_stops_it(self):
        window, tab = self.window, self.tab
        window._copy_joint_targets([0, 30, 90, 0, 60, 0])
        tab.start()
        self.assertTrue(tab.running)
        window.tabs.setCurrentWidget(window.joint_page)
        self.assertFalse(tab.running)
        self.assertIsNone(window._preview_move)

    def test_execute_sends_one_free_curve_per_step_with_the_tip_fixed_until_stop(self):
        window, tab, client = self.window, self.tab, self.client
        self.connect_with_motors()
        sent = []
        for name in ("move_joints", "queue_move"):
            original = getattr(client, name)

            def record(*args, _original=original, **kwargs):
                sent.append((list(args[0]), kwargs.get("path", "joint")))
                return _original(*args, **kwargs)
            setattr(client, name, record)
        start = tip(window.robot_view.model, window.snapshot.joints[:6])
        self.wait_for(lambda: window.execute.isEnabled())
        self.assertEqual(window.execute.text(), "Execute")
        self.assertEqual(button_color(window.execute), "#b3261e")  # Red: the real arm moves.
        self.assertEqual(button_color(tab.start_button), "#b3261e")
        window.execute.click()
        self.assertTrue(tab.running, " | ".join(window.recent_messages))
        self.wait_for(lambda: window.sequence is not None, timeout=30)
        run = window.sequence
        self.wait_for(lambda: len(sent) >= 3 and tab.steps >= 3, timeout=60)
        # One open-ended run: each step is added while the one before runs, and queued blended
        # behind it (2026-12-16: no stop between steps).
        self.assertIs(window.sequence, run)
        self.assertTrue(run["open"])
        self.assertTrue(all(run["blends"]))
        self.assertEqual(window.execute.text(), "Stop")
        window.execute.click()  # Stop.
        self.assertFalse(tab.running)
        self.wait_for(lambda: window.sequence is None and not window.move_pending)
        self.assertEqual({path for _, path in sent}, {"spline"})
        # One speed for the whole run, no speed share on any step (2026-12-17: a share per step
        # changed RobSlave's SPEED during a passed move and the controller stopped, 60D0).
        self.assertEqual(run["speed"], sm.run_speed(window.speed.value(), window.robot_view.tool_offset))
        self.assertIsNone(run["shares"])
        self.assertTrue(client.shares and all(v is None for v in client.shares))
        for joints, _ in sent:
            self.assertLess(np.linalg.norm(self.tip(joints) - start) * 1000, TOLERANCE_MM)
            self.assertLessEqual(tool_axis_error(window.robot_view.model, joints, 2), 30.0 + 0.5)
        count = len(sent)
        QTest.qWait(300)
        self.assertEqual(len(sent), count)  # Nothing is sent after Stop.
        self.assertTrue(any("Self-motion stopped by user" in text for text in window.recent_messages))

    def test_execute_ends_when_the_controller_is_lost(self):
        window, tab = self.window, self.tab
        self.connect_with_motors()
        self.wait_for(lambda: window.execute.isEnabled())
        tab.start()
        self.assertTrue(tab.running)
        self.wait_for(lambda: window.sequence is not None)
        window.set_status("Error")
        self.assertFalse(tab.running)
        self.assertIsNone(window.sequence)


if __name__ == "__main__":
    unittest.main()
