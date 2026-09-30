import socket
import threading
import time
import unittest
from unittest.mock import patch, Mock
from denso_robot_ui.robot.denso_client import DensoRobotClient
from denso_robot_ui.robot.models import numeric_values
from denso_robot_ui.robot.rc7_transport import RC7Client


class ClientTests(unittest.TestCase):
    def test_reads_and_cleanup_order(self):
        with patch("denso_robot_ui.robot.denso_client.RC7Client") as factory:
            wire = factory.return_value
            wire.controller_connect.return_value = 1
            wire.controller_getrobot.return_value = 2
            wire.robot_getvariable.side_effect = [3, 4]
            wire.variable_getvalue.return_value = [1., 2., 3., 4., 5., 6., 7., 8.]
            client = DensoRobotClient()
            client.connect("example", 5007)
            wire.controller_connect.assert_called_once_with("", "", "", "")
            self.assertEqual(len(client.get_joint_positions()), 8)
            self.assertEqual(len(client.get_pose()), 8)
            wire.reset_mock()
            client.disconnect()
            self.assertEqual([call[0] for call in wire.mock_calls],
                             ["variable_release", "variable_release", "robot_release",
                              "controller_disconnect", "service_stop", "close"])
            self.assertEqual(wire.variable_release.call_args_list[0].args, (4,))
            self.assertFalse(client.is_connected())

    def test_partial_connect_cleanup_and_disabled_motion_never_sends(self):
        with patch("denso_robot_ui.robot.denso_client.RC7Client") as factory:
            wire = factory.return_value
            wire.robot_getvariable.side_effect = [3, RuntimeError("joint lookup failed")]
            client = DensoRobotClient()
            with self.assertRaisesRegex(RuntimeError, "joint lookup failed"):
                client.connect("example", 5007)
            wire.variable_release.assert_called_once_with(3)
            wire.robot_release.assert_called_once()
            wire.close.assert_called_once()
            self.assertFalse(client.is_connected())
            wire.reset_mock()
            with self.assertRaises(ConnectionError):
                client.move_joints([0] * 6, 1)
            with self.assertRaises(ConnectionError):
                client.halt()
            self.assertEqual(wire.mock_calls, [])

    def test_release_failure_does_not_skip_remaining_cleanup(self):
        with patch("denso_robot_ui.robot.denso_client.RC7Client") as factory:
            wire = factory.return_value
            client = DensoRobotClient()
            client.connect("example", 5007)
            wire.variable_release.side_effect = RuntimeError("release failed")
            with self.assertRaisesRegex(RuntimeError, "cleanup operation"):
                client.disconnect()
            wire.robot_release.assert_called_once()
            wire.service_stop.assert_called_once()
            wire.close.assert_called_once()

    def test_bad_data_rejected_without_dropping_extra(self):
        for value in ([0] * 5, [0] * 5 + [float("nan")], [0] * 5 + [True]):
            with self.assertRaises(ValueError):
                numeric_values(value, 6, "test")
        self.assertEqual(len(numeric_values(range_list := list(range(8)), 6, "test")), len(range_list))

    def test_rc7_service_has_zero_wire_arguments(self):
        c = RC7Client.__new__(RC7Client)
        c._sock = None
        with patch.object(c, "_send_and_recv") as send:
            c.service_start()
            send.assert_called_once_with(1, [])

    def test_fragmented_receive_eof_and_timeout(self):
        c = RC7Client.__new__(RC7Client)
        c._sock, peer = socket.socketpair()
        c._timeout = 0.15
        try:
            def send():
                peer.sendall(b"ab")
                time.sleep(0.02)
                peer.sendall(b"cdeNEXT")
            sender = threading.Thread(target=send)
            sender.start()
            self.assertEqual(c._recv_with_select(5), b"abcde")
            self.assertEqual(c._recv_with_select(4), b"NEXT")
            sender.join()
            with self.assertRaises(TimeoutError):
                c._recv_with_select(1)
            peer.close()
            with self.assertRaises(ConnectionError):
                c._recv_with_select(1)
        finally:
            c.close()
            peer.close()

    def test_timeout_never_reuses_move_serial_for_stop(self):
        from denso_robot_ui.robot.rc7_transport import BCAPClient
        c = RC7Client.__new__(RC7Client)
        c._sock = Mock()
        c._timeout = 0.1
        c._serial = 9
        try:
            with patch.object(BCAPClient, "_send_and_recv", side_effect=TimeoutError):
                with self.assertRaises(TimeoutError):
                    c._send_and_recv(72, [])
                self.assertEqual(c._serial, 10)
            def rejected(*args):
                c._serial += 1  # Upstream already advanced on a received error.
                raise ValueError("received error response")
            with patch.object(BCAPClient, "_send_and_recv", side_effect=rejected):
                with self.assertRaises(ValueError):
                    c._send_and_recv(64, [])
                self.assertEqual(c._serial, 11)
        finally:
            c._sock = None


if __name__ == "__main__":
    unittest.main()
