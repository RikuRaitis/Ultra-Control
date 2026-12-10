"""All motion tests use a fake wire or mock robot. No hardware is contacted."""
from ctypes import c_float, c_short
import struct
import time
import unittest
from unittest.mock import Mock, patch

from denso_robot_ui.robot.denso_client import DensoRobotClient
from denso_robot_ui.robot.motion import MotionRejected, MotionUncertain
from denso_robot_ui.robot.rc7_transport import RC7Client


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.patch = patch("denso_robot_ui.robot.denso_client.RC7Client")
        self.factory = self.patch.start()
        self.addCleanup(self.patch.stop)
        self.wire = self.factory.return_value
        self.wire.gettimeout.return_value = 3.0
        self.values = {
            "@CURRENT_ANGLE": [-80., -31., 83., 14., 66., 140., 0., 0.],
            "@CURRENT_POSITION": [0., 0., 0., 0., 0., 0., 5.],
            "@SERVO_ON": 1, "@STATUS": 3, "@EXTSPEED": 50.,
            "@MODE": 4, "@AUTO_ENABLE": 1, "@PROTECTIVE_STOP": 1,
        }
        self.wire.robot_getvariable.side_effect = lambda robot, name, option: name
        self.wire.controller_getvariable.side_effect = lambda controller, name, option: name
        self.wire.task_getvariable.side_effect = lambda task, name, option: name
        self.wire.variable_getvalue.side_effect = lambda handle: self.values[handle]
        self.wire.robot_execute.side_effect = self.execute
        self.client = DensoRobotClient()
        self.client.connect("fake", 5007)
        self.targets = self.values["@CURRENT_ANGLE"][:6]
        self.targets[5] += 0.5

    def execute(self, robot, command, param=None):
        if command == "MotionComp":
            return 1
        if command == "ExtSpeed":
            self.assertEqual(len(param), 1)
            self.assertIsInstance(param[0], c_float)
            self.values["@EXTSPEED"] = param[0].value
        elif command == "Motor":
            self.assertIsInstance(param, c_short)
            self.values["@SERVO_ON"] = param.value
        elif command != "MotionSkip":
            self.fail(f"Unexpected write: {command}")

    def reads_of(self, name):
        return [c.args[0] for c in self.wire.variable_getvalue.call_args_list].count(name)

    def test_poll_reads_slow_prerequisites_at_a_lower_rate(self):
        now = [100.0]
        with patch("denso_robot_ui.robot.denso_client.time.monotonic", lambda: now[0]):
            first = self.client.poll_motion_status()
            for _ in range(4):
                now[0] += 0.02  # 50 Hz
                status = self.client.poll_motion_status()
            self.assertEqual(self.reads_of("@MODE"), 1)
            self.assertEqual(self.reads_of("@PROTECTIVE_STOP"), 1)
            self.assertEqual(self.reads_of("@STATUS"), 1)
            self.assertEqual(self.reads_of("@SERVO_ON"), 5)  # Motors are read on every poll.
            self.assertEqual(status, first)  # The snapshot keeps every field.
            # A change shows up once the slow values are due; a command reads them fresh.
            self.values["@PROTECTIVE_STOP"] = 0
            self.assertTrue(self.client.poll_motion_status().safety_ok)
            self.assertFalse(self.client.motion_status().safety_ok)
            now[0] += self.client.SLOW_READ_S
            self.assertFalse(self.client.poll_motion_status().safety_ok)

    def test_poll_still_detects_a_lost_prerequisite_during_motion(self):
        self.client.move_joints(self.targets, 1.)
        now = [time.monotonic() + 1.0]
        with patch("denso_robot_ui.robot.denso_client.time.monotonic", lambda: now[0]):
            self.wire.robot_execute.side_effect = lambda robot, command, param=None: 0                 if command == "MotionComp" else self.execute(robot, command, param)
            self.client.poll_motion_status()
            self.values["@AUTO_ENABLE"] = 0
            now[0] += self.client.SLOW_READ_S
            with self.assertRaises(MotionUncertain):
                self.client.poll_motion_status()

    def test_handles_are_fetched_once_and_released_on_disconnect(self):
        for _ in range(3):
            self.client.motion_status()
        self.assertEqual([c.args[1] for c in self.wire.controller_getvariable.call_args_list].count("@MODE"), 1)
        self.assertEqual([c.args[1] for c in self.wire.robot_getvariable.call_args_list].count("@SERVO_ON"), 1)
        released = self.wire.variable_release.call_count
        self.client.disconnect()
        self.assertGreater(self.wire.variable_release.call_count, released)
        self.assertEqual(self.client._variables, {})

    def test_disconnect_after_timeout_closes_without_releasing_handles(self):
        self.client.motion_status()
        self.wire.timed_out = True
        self.wire.reset_mock()
        self.client.disconnect()
        self.wire.variable_release.assert_not_called()
        self.wire.robot_release.assert_not_called()
        self.wire.service_stop.assert_not_called()
        self.wire.close.assert_called_once()
        self.assertFalse(self.client.is_connected())

    def test_disconnect_after_timeout_during_motion_reports_unsent_stop(self):
        self.client.move_joints(self.targets, 1.)
        self.wire.timed_out = True
        self.wire.reset_mock()
        with self.assertRaisesRegex(RuntimeError, "Stop NOT confirmed"):
            self.client.disconnect()
        self.wire.robot_execute.assert_not_called()  # No MotionSkip on a stream that timed out.
        self.wire.close.assert_called_once()

    def test_timed_out_request_marks_the_transport(self):
        client = RC7Client.__new__(RC7Client)
        client._serial, client._timeout, client._sock = 1, 0.1, Mock()
        self.assertFalse(client.timed_out)
        with patch("denso_robot_ui.robot.rc7_transport.BCAPClient._send_and_recv", side_effect=TimeoutError):
            with self.assertRaises(TimeoutError):
                client._send_and_recv(1, [])
        self.assertTrue(client.timed_out)

    def test_request_stop_blocks_further_sends_from_any_thread(self):
        self.client.move_joints(self.targets, 1., path="linear", blend=True)
        self.client.request_stop()
        with self.assertRaises(MotionRejected):
            self.client.queue_move(self.targets, self.targets, 1., path="linear")

    def test_stop_robs_slave_requires_motors_off_and_confirms_reset(self):
        with self.assertRaises(MotionRejected):
            self.client.stop_robs_slave()
        self.wire.task_stop.assert_not_called()
        self.values["@SERVO_ON"] = 0
        self.wire.task_stop.side_effect = lambda *args: self.values.update({"@STATUS": 2})
        self.client.stop_robs_slave()
        self.wire.task_stop.assert_called_once_with(self.client._task, 4, "")
        status = self.client.motion_status()
        self.assertFalse(status.motors_on)
        self.assertFalse(status.robs_slave_running)
        self.assertTrue(status.safety_ok)

    def test_stop_robs_slave_blocks_active_motion_and_unconfirmed_stop(self):
        self.values["@SERVO_ON"] = 0
        self.client._motion_active = True
        with self.assertRaises(MotionRejected):
            self.client.stop_robs_slave()
        self.wire.task_stop.assert_not_called()
        self.client._motion_active = False
        with patch("denso_robot_ui.config.ROBSLAVE_STOP_TIMEOUT_SECONDS", 0):
            with self.assertRaises(MotionUncertain):
                self.client.stop_robs_slave()

    def test_feedback_fields_do_not_depend_on_readiness_message(self):
        self.values["@SERVO_ON"] = 0
        status = self.client.motion_status()
        self.assertFalse(status.motors_on)
        self.assertTrue(status.robs_slave_running)
        self.assertTrue(status.safety_ok)
        self.values["@PROTECTIVE_STOP"] = 0
        self.assertFalse(self.client.motion_status().safety_ok)

    def test_linear_move_uses_comp_2_with_same_joint_pose(self):
        self.assertIn("Linear", self.client.move_joints(self.targets, 1., path="linear"))
        self.wire.robot_move.assert_called_once_with(
            self.client._robot, 2,
            "@0 J(-80.00000000,-31.00000000,83.00000000,14.00000000,66.00000000,140.50000000)", "NEXT")

    def test_continuous_moves_use_pass_motion_and_never_change_speed(self):
        self.comp = 0  # Robot moving until the test says otherwise.
        self.wire.robot_execute.side_effect = lambda robot, command, param=None: (
            self.comp if command == "MotionComp" else self.execute(robot, command, param))
        self.comp = 1
        self.client.move_joints(self.targets, 1., path="linear", blend=True)
        self.comp = 0
        following = list(self.targets); following[5] += 0.5
        reads = self.wire.variable_getvalue.call_count
        self.assertIn("queued", self.client.queue_move(following, self.targets, 1., path="linear", blend=False))
        # While moving, a queued send is one controller request (polling checks safety).
        self.assertEqual(self.wire.variable_getvalue.call_count, reads)
        poses = [c.args[2] for c in self.wire.robot_move.call_args_list]
        self.assertEqual(poses, [
            "@P J(-80.00000000,-31.00000000,83.00000000,14.00000000,66.00000000,140.50000000)",
            "@0 J(-80.00000000,-31.00000000,83.00000000,14.00000000,66.00000000,141.00000000)"])
        # A different speed during the run is rejected; ExtSpeed is never sent mid-motion.
        with self.assertRaises(MotionRejected):
            self.client.queue_move(self.targets, following, 2., path="linear")
        self.assertEqual(self.wire.robot_move.call_count, 2)
        # Stop: MotionSkip repeats while the robot keeps moving (a queued move started).
        self.client.halt()
        with patch("denso_robot_ui.robot.denso_client.time.monotonic", return_value=1e9):
            self.client.motion_status()
        commands = [c.args[1] for c in self.wire.robot_execute.call_args_list]
        self.assertEqual(commands.count("MotionSkip"), 2)
        with self.assertRaises(MotionRejected):  # Nothing more is queued after Stop.
            self.client.queue_move(self.targets, following, 1., path="linear")
        self.comp = 1
        self.assertFalse(self.client.motion_status().moving)

    def test_busy_controller_retries_continuous_move_and_stop(self):
        class Busy(Exception):
            hresult = -2147418108  # 0x80010004, seen from the RC7 with a move waiting.

        self.comp = 1
        self.skip_busy = 0
        def execute(robot, command, param=None):
            if command == "MotionSkip" and self.skip_busy:
                self.skip_busy -= 1
                raise Busy()
            return self.comp if command == "MotionComp" else self.execute(robot, command, param)
        self.wire.robot_execute.side_effect = execute
        self.client.move_joints(self.targets, 1., path="linear", blend=True)
        self.comp = 0
        following = list(self.targets); following[5] += 0.5
        self.wire.robot_move.side_effect = [Busy(), Busy(), None]
        self.client.queue_move(following, self.targets, 1., path="linear", blend=True)
        self.assertEqual(self.wire.robot_move.call_count, 4)  # First move + 2 busy + accepted.
        self.assertFalse(self.client._motion_uncertain)
        # Stop cancels a send that is waiting for room; nothing is marked uncertain.
        third = list(following); third[5] += 0.5
        self.wire.robot_move.side_effect = Busy()
        with self.assertRaises(MotionRejected):
            self.client.queue_move(third, following, 1., path="linear", cancelled=lambda: True)
        self.assertFalse(self.client._motion_uncertain)
        # MotionSkip is retried until the controller takes it.
        self.skip_busy = 3
        self.client.halt()
        skips = [c for c in self.wire.robot_execute.call_args_list if c.args[1] == "MotionSkip"]
        self.assertEqual(len(skips), 4)
        # Any other controller error on a move is still uncertain and never retried.
        self.client._stop_requested = False
        self.wire.robot_move.side_effect = RuntimeError("other")
        calls = self.wire.robot_move.call_count
        with self.assertRaises(MotionUncertain):
            self.client.queue_move(third, following, 1., path="linear")
        self.assertEqual(self.wire.robot_move.call_count, calls + 1)

    def test_unknown_path_type_sends_nothing(self):
        with self.assertRaises(MotionRejected):
            self.client.move_joints(self.targets, 1., path="circle")
        self.wire.robot_move.assert_not_called()
        self.wire.robot_execute.assert_not_called()

    def test_single_documented_joint_move_and_speed_type(self):
        self.client.move_joints(self.targets, 1.)
        self.wire.robot_move.assert_called_once_with(
            self.client._robot, 1,
            "@0 J(-80.00000000,-31.00000000,83.00000000,14.00000000,66.00000000,140.50000000)", "NEXT")
        commands = [c.args[1] for c in self.wire.robot_execute.call_args_list]
        self.assertEqual(commands, ["MotionComp", "ExtSpeed"])
        self.assertEqual(self.values["@EXTSPEED"], 1.)
        with self.assertRaises(MotionRejected):
            self.client.move_joints(self.targets, 1.)
        # Inspect actual upstream serializer: VT_ARRAY | VT_R4, not R8/VARIANT.
        c = RC7Client.__new__(RC7Client)
        c._sock = None
        packet = c._serialize_arg([c_float(1.)])
        self.assertEqual(struct.unpack_from("<H", packet)[0], 0x2004)

    def test_motor_off_or_dormant_task_prevents_all_motion_writes(self):
        for key, value in (("@SERVO_ON", 0), ("@STATUS", 1), ("@STATUS", 2), ("@STATUS", 6)):
            with self.subTest(key=key, value=value):
                old = self.values[key]
                self.values[key] = value
                with self.assertRaises(MotionRejected):
                    self.client.move_joints(self.targets, 1.)
                self.values[key] = old
        self.wire.robot_execute.assert_not_called()
        self.wire.robot_move.assert_not_called()

    def test_protective_stop_blocks_motion_before_any_write(self):
        for value in (0, -1, 2, None):
            with self.subTest(value=value):
                self.values["@PROTECTIVE_STOP"] = value
                self.assertFalse(self.client.motion_status().ready)
                with self.assertRaisesRegex(MotionRejected, "Protective Stop input is not ON"):
                    self.client.move_joints(self.targets, 1.)
        self.wire.robot_execute.assert_not_called()
        self.wire.robot_move.assert_not_called()

    def test_protective_stop_on_permits_readiness(self):
        self.assertTrue(self.client.motion_status().ready)

    def test_protective_stop_open_during_motion_loses_readiness(self):
        self.client.move_joints(self.targets, 1.)
        self.values["@PROTECTIVE_STOP"] = 0
        with self.assertRaisesRegex(MotionUncertain, "Protective Stop input is not ON"):
            self.client.motion_status()

    def test_limits_speed_nan_and_extra_axes(self):
        for targets, speed in (
            ([float("nan")] + self.targets[1:], 1.),
            ([0.] * 6, 1.),
            (self.targets[:2] + [18.] + self.targets[3:], 1.),
            (self.targets[:5] + [361.], 1.),
            (self.targets, 100.1), (self.targets, float("nan")),
        ):
            with self.subTest(targets=targets, speed=speed), self.assertRaises(ValueError):
                self.client.move_joints(targets, speed)
        self.values["@CURRENT_ANGLE"][6] = 1.
        with self.assertRaises(MotionRejected):
            self.client.move_joints(self.targets, 1.)
        self.wire.robot_execute.assert_not_called()
        self.wire.robot_move.assert_not_called()

    def test_move_over_one_degree_sends_selected_targets(self):
        self.targets[0] += 20.
        self.targets[5] = 142.
        self.client.move_joints(self.targets, 1.)
        self.wire.robot_move.assert_called_once_with(
            self.client._robot, 1,
            "@0 J(-60.00000000,-31.00000000,83.00000000,14.00000000,66.00000000,142.00000000)", "NEXT")

    def test_requested_speed_replaces_existing_lower_speed(self):
        self.values["@EXTSPEED"] = 0.5
        self.client.move_joints(self.targets, 1.)
        self.assertEqual([c.args[1] for c in self.wire.robot_execute.call_args_list], ["MotionComp", "ExtSpeed"])
        self.assertEqual(self.values["@EXTSPEED"], 1.)

    def test_full_speed_limit_is_accepted(self):
        self.values["@EXTSPEED"] = 100.
        self.client.move_joints(self.targets, 100.)
        self.wire.robot_move.assert_called_once()
        self.assertEqual(self.values["@EXTSPEED"], 100.)

    def test_speed_readback_failure_does_not_move(self):
        self.wire.robot_execute.side_effect = lambda *args: 1
        with self.assertRaisesRegex(MotionRejected, "speed verification"):
            self.client.move_joints(self.targets, 1.)
        self.wire.robot_move.assert_not_called()

    def test_timeout_is_not_retried_and_disconnect_requests_stop(self):
        self.wire.robot_move.side_effect = TimeoutError("lost reply")
        with self.assertRaises(MotionUncertain):
            self.client.move_joints(self.targets, 1.)
        self.assertEqual(self.wire.robot_move.call_count, 1)
        self.assertFalse(self.client.motion_status().ready)
        self.client.disconnect()
        self.assertIn("MotionSkip", [c.args[1] for c in self.wire.robot_execute.call_args_list])
        self.wire.close.assert_called_once()

    def test_halt_and_completion_polling(self):
        self.client.move_joints(self.targets, 1.)
        self.wire.robot_execute.side_effect = lambda robot, cmd, param=None: 0 if cmd == "MotionComp" else None
        self.assertTrue(self.client.motion_status().moving)
        self.client.halt()
        self.wire.robot_execute.assert_called_with(self.client._robot, "MotionSkip")
        self.wire.robot_execute.side_effect = self.execute
        self.assertTrue(self.client.motion_status().ready)

    def test_long_running_motion_keeps_polling_until_controller_reports_complete(self):
        self.client.move_joints(self.targets, 1.)
        self.wire.robot_execute.side_effect = lambda robot, cmd, param=None: 0 if cmd == "MotionComp" else None
        status = self.client.motion_status()
        self.assertTrue(status.moving)
        self.assertEqual(status.reason, "Moving…")

    def test_start_robs_slave_uses_cyclic_mode_only_and_verifies_status(self):
        self.values["@STATUS"] = 1
        def start(task, mode, option):
            self.assertEqual(mode, 2)
            self.assertEqual(option, "")
            self.values["@STATUS"] = 3
        self.wire.task_start.side_effect = start
        self.assertIn("started", self.client.start_robs_slave())
        self.wire.task_start.assert_called_once_with(self.client._task, 2, "")

    def test_start_robs_slave_does_not_resume_suspended_tasks(self):
        self.values["@STATUS"] = 6
        with self.assertRaises(MotionRejected):
            self.client.start_robs_slave()
        self.wire.task_start.assert_not_called()

    def test_start_robs_slave_access_denied_is_recoverable(self):
        class AccessDenied(Exception):
            hresult = -2147024891  # 0x80070005
        self.values["@STATUS"] = 1
        self.wire.task_start.side_effect = AccessDenied()
        with self.assertRaisesRegex(MotionRejected, "Check the pendant error"):
            self.client.start_robs_slave()
        self.assertTrue(self.client.is_connected())

    def test_motor_command_uses_i2_and_verifies_servo_feedback(self):
        self.values["@SERVO_ON"] = 0
        self.assertIn("ON confirmed", self.client.set_motors(True))
        self.wire.robot_execute.assert_called_once()
        self.assertEqual(self.wire.robot_execute.call_args.args[:2], (self.client._robot, "Motor"))
        self.assertIsInstance(self.wire.robot_execute.call_args.args[2], c_short)
        self.assertEqual(self.wire.robot_execute.call_args.args[2].value, 1)
        self.assertEqual(self.values["@SERVO_ON"], 1)
        self.assertIn("OFF confirmed", self.client.set_motors(False))
        self.assertEqual(self.wire.robot_execute.call_args.args[:2], (self.client._robot, "Motor"))
        self.assertEqual(self.wire.robot_execute.call_args.args[2].value, 0)
        c = RC7Client.__new__(RC7Client)
        c._sock = None
        packet = c._serialize_arg(c_short(1))
        self.assertEqual(struct.unpack_from("<H", packet)[0], 2)

    def test_motor_on_requires_running_robs_slave_and_no_packet_is_sent(self):
        self.values["@STATUS"] = 1
        self.values["@SERVO_ON"] = 0
        with self.assertRaises(MotionRejected):
            self.client.set_motors(True)
        self.wire.robot_execute.assert_not_called()


if __name__ == "__main__":
    unittest.main()
