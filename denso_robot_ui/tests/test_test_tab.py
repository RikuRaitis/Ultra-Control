"""Test tab (Move S trial): client guards with a fake wire, and the tab on the mock robot."""
import os
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication, QMessageBox

from denso_robot_ui import config
from denso_robot_ui.robot.denso_client import DensoRobotClient
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.robot.motion import MotionRejected, MotionUncertain
from denso_robot_ui.ui.test_tab import DEFAULTS, arc_points, curve_points, fill, path_length, pose_text
from denso_robot_ui.ui.ultra_window import UltraWindow


class Refused(Exception):
    hresult = -2147024809  # 0x80070057 E_INVALIDARG


class Busy(Exception):
    hresult = -2147418108  # 0x80010004


class HelperTests(unittest.TestCase):
    def test_templates_become_literals_or_text(self):
        pose = (300.0, 0.0, 200.0, 180.0, 0.0, 90.0, 5)
        self.assertEqual(pose_text(pose), "P(300.000, 0.000, 200.000, 180.000, 0.000, 90.000, 5)")
        self.assertEqual(pose_text(pose[:6], blend=True), "@P P(300.000, 0.000, 200.000, 180.000, 0.000, 90.000)")
        self.assertEqual(fill("{path}", path=3), 3)
        self.assertEqual(fill('[{path}, {index}, "{pose}"]', path=1, index=2, pose="P(1, 2)"), [1, 2, "P(1, 2)"])
        self.assertEqual(fill("@0 {path}", path=1), "@0 1")

    def test_curve_starts_at_start_and_keeps_orientation(self):
        start = (300.0, 10.0, 200.0, 180.0, 0.0, 90.0, 5)
        points = curve_points(start, "+Y", 40.0, 10.0, 9)
        self.assertEqual(points[0], start)
        self.assertAlmostEqual(points[-1][1], 50.0)
        self.assertAlmostEqual(points[-1][0], 300.0)
        self.assertAlmostEqual(points[2][0], 300.0 - 10.0)  # Quarter period swings sideways.
        self.assertTrue(all(p[2:] == start[2:] for p in points))
        self.assertGreater(path_length(points), 40.0)

    def test_arcs_form_an_s_of_two_semicircles(self):
        start = (300.0, 10.0, 200.0, 180.0, 0.0, 90.0, 5)
        (via1, mid), (via2, end) = arc_points(start, "+X", 40.0)
        self.assertEqual(via1[:3], (310.0, 20.0, 200.0))
        self.assertEqual(mid[:3], (320.0, 10.0, 200.0))
        self.assertEqual(via2[:3], (330.0, 0.0, 200.0))
        self.assertEqual(end[:3], (340.0, 10.0, 200.0))
        self.assertEqual(end[3:], start[3:])


class ClientTests(unittest.TestCase):
    def setUp(self):
        self.patch = patch("denso_robot_ui.robot.denso_client.RC7Client")
        self.wire = self.patch.start().return_value
        self.addCleanup(self.patch.stop)
        self.wire.gettimeout.return_value = 3.0
        self.values = {"@CURRENT_ANGLE": [0.0] * 6, "@CURRENT_POSITION": [0.0] * 7, "@SERVO_ON": 1,
                       "@STATUS": 3, "@EXTSPEED": 50.0, "@MODE": 4, "@AUTO_ENABLE": 1, "@PROTECTIVE_STOP": 1}
        for name in ("robot_getvariable", "controller_getvariable", "task_getvariable"):
            getattr(self.wire, name).side_effect = lambda handle, name, option: name
        self.wire.variable_getvalue.side_effect = lambda handle: self.values[handle]
        self.comp = 1
        self.sent = []
        self.values.update({"@EXTACCEL": 25.0, "@EXTDECEL": 25.0})
        def execute(robot, command, param=None):
            if command == "MotionComp":
                return self.comp
            if command == "ExtSpeed":
                self.sent.append([p.value for p in param])
                self.values["@EXTSPEED"] = param[0].value
                # Measured RC7 rule: the speed alone sets accel/decel to speed² / 100.
                accel = param[1].value if len(param) > 1 else param[0].value ** 2 / 100
                decel = param[2].value if len(param) > 2 else accel
                self.values["@EXTACCEL"], self.values["@EXTDECEL"] = accel, decel
        self.wire.robot_execute.side_effect = execute
        self.client = DensoRobotClient()
        self.client.connect("fake", 5007)

    def test_acceleration_is_sent_with_speed_and_auto_resets_it(self):
        # Auto: the speed alone, sent once per session even when the speed matches,
        # because another client may have left an explicit acceleration.
        self.client.test_prepare(50.0)
        self.assertEqual(self.sent, [[50.0]])
        self.assertEqual(self.values["@EXTACCEL"], 25.0)
        self.client.test_prepare(50.0)
        self.assertEqual(len(self.sent), 1)  # Nothing changed: nothing sent.
        # Explicit: all three values, verified; unchanged values are not resent.
        self.client.acceleration = 60.0
        self.client.test_prepare(10.0)
        self.assertEqual(self.sent[-1], [10.0, 60.0, 60.0])
        self.client.test_prepare(10.0)
        self.assertEqual(len(self.sent), 2)
        # Back to Auto: the speed alone resets acceleration to speed² / 100.
        self.client.acceleration = None
        self.client.test_prepare(10.0)
        self.assertEqual(self.sent[-1], [10.0])
        self.assertEqual(self.values["@EXTACCEL"], 1.0)
        # A controller that does not take the acceleration blocks the move.
        self.client.acceleration = 60.0
        self.wire.robot_execute.side_effect = lambda robot, command, param=None: 1 if command == "MotionComp" else None
        with self.assertRaises(MotionRejected):
            self.client.test_prepare(10.0)

    def test_refused_move_is_rejected_not_uncertain(self):
        self.client.test_prepare(10.0)
        self.wire.robot_move.side_effect = Refused()
        with self.assertRaises(MotionRejected):
            self.client.test_move(4, 1, "NEXT")
        self.assertFalse(self.client._motion_active)
        self.assertFalse(self.client._motion_uncertain)
        # A move that gets no reply leaves the outcome unknown.
        self.wire.robot_move.side_effect = TimeoutError()
        with self.assertRaises(MotionUncertain):
            self.client.test_move(4, 1, "NEXT")
        self.assertTrue(self.client._motion_uncertain)

    def test_queued_moves_retry_busy_and_stop_ends_run(self):
        self.client.test_prepare(10.0)
        self.assertEqual(self.values["@EXTSPEED"], 10.0)
        self.client.test_move(2, "@P P(1)", "NEXT")
        self.comp = 0
        self.wire.robot_move.side_effect = [Busy(), None]
        self.client.test_move(2, "@0 P(2)", "NEXT", queued=True)
        self.assertEqual(self.wire.robot_move.call_count, 3)
        self.assertTrue(self.client._continuous)
        self.client.halt()
        with self.assertRaises(MotionRejected):
            self.client.test_move(2, "@0 P(3)", "NEXT", queued=True)

    def test_controller_info_reports_refusals_and_releases_handles(self):
        self.values["@VERSION"] = "3.40"
        self.wire.controller_getname.return_value = "RC7M"
        self.wire.controller_getvariablenames.return_value = ["@VERSION", "@CUSTOM"]
        self.values["@CUSTOM"] = 7
        self.wire.robot_getvariablenames.side_effect = Refused()
        self.wire.controller_getextensionnames.side_effect = Refused()
        released = []
        self.wire.variable_release.side_effect = released.append
        # Unknown names are refused by the controller.
        self.wire.variable_getvalue.side_effect = lambda handle: (
            self.values[handle] if handle in self.values else (_ for _ in ()).throw(Refused()))
        lines = dict(self.client.read_controller_info())
        self.assertEqual(lines["Controller name"], "RC7M")
        self.assertEqual(lines["Controller @VERSION"], "3.40")
        self.assertEqual(lines["Controller @CUSTOM"], 7)
        self.assertEqual(lines["Robot variable names"], "not available (HRESULT 0x80070057)")
        self.assertEqual(lines["Robot @TYPE_NAME"], "not available (HRESULT 0x80070057)")
        self.assertIn("@CUSTOM", released)
        self.assertIn("@TYPE_NAME", released)
        self.wire.robot_move.assert_not_called()
        # No reply at all: the session is out of step, so the error propagates.
        self.wire.controller_getname.side_effect = TimeoutError()
        with self.assertRaises(TimeoutError):
            self.client.read_controller_info()

    def test_commands_only_without_motion_and_prepare_requires_ready(self):
        self.client.test_execute("SetSplinePoint", [1, 1, "P(1)"])
        self.client._motion_active = True
        with self.assertRaises(MotionRejected):
            self.client.test_execute("SetSplinePoint", [1, 2, "P(2)"])
        self.client._motion_active = False
        self.values["@SERVO_ON"] = 0
        with self.assertRaises(MotionRejected):
            self.client.test_prepare(10.0)
        self.wire.robot_move.assert_not_called()


class TabTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def setUp(self):
        with patch.object(config, "MOVE_S_TEST", dict(DEFAULTS), create=True):
            self.client = MockRobotClient()
            self.window = UltraWindow(self.client, mock=True)
            self.window.execute_mode.setChecked(True)  # Tests drive the mock robot.
        self.tab = self.window.test_tab
        self.confirm = patch.object(QMessageBox, "question", return_value=QMessageBox.Yes)
        self.confirm.start()
        self.addCleanup(self.confirm.stop)

    def tearDown(self):
        self.window.close()
        self.wait_for(lambda: not self.window.thread.isRunning())

    def wait_for(self, condition, timeout=10):
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            self.app.processEvents()
            time.sleep(0.01)
        self.assertTrue(condition(), "Timed out waiting for Qt condition")

    def connect_with_motors(self):
        self.window.connection_button.click()
        self.wait_for(lambda: self.window.have_state)
        self.window.request_motor(True)
        self.wait_for(lambda: not self.window.motor_pending and self.window.snapshot.motion.ready)

    def test_register_run_move_s_and_chain_on_mock(self):
        tab = self.tab
        self.assertEqual(self.window.tabs.tabText(self.window.tabs.count() - 1), "Test")
        self.assertFalse(tab.use_current.isEnabled())
        self.connect_with_motors()
        tab.use_current_position()
        self.assertTrue(tab.move_s_button.isEnabled())
        tab.count.setValue(4)
        tab.register_button.click()
        self.wait_for(lambda: tab.running is None)
        commands = self.client.test_commands
        self.assertEqual(commands[0], ("execute", "ClrSplinePoint", 1))
        self.assertEqual([c[1] for c in commands[1:]], ["SetSplinePoint"] * 4)
        self.assertEqual(commands[2][2][:2], [1, 2])
        self.assertTrue(commands[2][2][2].startswith("P("))
        self.assertIn("Register points: done", tab.log_view.toPlainText())
        # Move S: one Robot_Move with the path number, timed until motion completes.
        tab.move_s_button.click()
        self.wait_for(lambda: tab.running is None)
        self.assertEqual(self.client.test_commands[-1], ("move", 4, 1, "NEXT"))
        self.assertIn("Move S: motion complete in", tab.log_view.toPlainText())
        # The mock does not follow the curve, so the start check still passes for the chain.
        self.wait_for(lambda: tab.chain_button.isEnabled())
        tab.chain_button.click()
        self.wait_for(lambda: tab.running is None)
        moves = [c for c in self.client.test_commands if c[0] == "move"][1:]
        self.assertEqual([m[1] for m in moves], [2, 2, 2])
        self.assertTrue(moves[0][2].startswith("@P P(") and moves[-1][2].startswith("@0 P("))
        self.assertIn("Move L chain: motion complete in", tab.log_view.toPlainText())
        # Arcs: two Move C with a [via, end] array; pass motion on the first only.
        self.wait_for(lambda: tab.arc_button.isEnabled())
        tab.arc_button.click()
        self.wait_for(lambda: tab.running is None)
        arcs = [c for c in self.client.test_commands if c[0] == "move"][-2:]
        self.assertEqual([a[1] for a in arcs], [3, 3])
        self.assertTrue(arcs[0][2][0].startswith("P(") and arcs[0][2][1].startswith("@P P("))
        self.assertTrue(arcs[1][2][1].startswith("@0 P("))
        self.assertIn("Move C arcs: motion complete in", tab.log_view.toPlainText())
        self.assertEqual(tab.settings()["MOVE_S_TEST"]["points"], 4)

    def test_read_controller_info_logs_without_confirmation(self):
        self.window.connection_button.click()
        self.wait_for(lambda: self.window.have_state)
        self.assertTrue(self.tab.info_button.isEnabled())
        QMessageBox.question.reset_mock()
        self.tab.info_button.click()
        self.wait_for(lambda: self.tab.running is None)
        QMessageBox.question.assert_not_called()
        self.assertIn("Controller name: MOCK RC7M", self.tab.log_view.toPlainText())

    def test_refusal_is_logged_and_bad_template_sends_nothing(self):
        tab = self.tab
        self.connect_with_motors()
        tab.use_current_position()
        tab.point_argument.setText("[{path}, {missing}]")
        tab.register_button.click()
        self.assertIn("template error", tab.log_view.toPlainText())
        self.assertIsNone(tab.running)
        with patch.object(self.client, "test_execute", side_effect=Refused("refused")):
            tab.probe_command.setText("SomeCommand")
            tab.probe_argument.setText("[1, 'a']")
            tab.probe_button.click()
            self.wait_for(lambda: tab.running is None)
        self.assertIn("controller replied HRESULT 0x80070057", tab.log_view.toPlainText())
        self.assertEqual(self.window.state, "Connected")


if __name__ == "__main__":
    unittest.main()
