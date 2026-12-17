import unittest

from denso_robot_ui.robot.denso_client import DensoRobotClient


class InternalSpeedTests(unittest.TestCase):
    """Robot 2026-12-17: after a 60D0 during a move with a speed share, moves ran at 24.6% of
    their speed until the controller was switched off. The client reads @SPEED and warns."""

    def client(self, value):
        client = DensoRobotClient.__new__(DensoRobotClient)
        client._robot_value = value if callable(value) else (lambda name: value)
        return client

    def test_a_low_internal_speed_is_warned_about(self):
        with self.assertLogs("denso_robot_ui.robot.denso_client", "WARNING") as logs:
            self.assertEqual(self.client(24.6).internal_speed(), 24.6)
        self.assertIn("24.6%", logs.output[0])

    def test_full_speed_and_an_unreadable_value_only_log(self):
        with self.assertLogs("denso_robot_ui.robot.denso_client", "INFO") as logs:
            self.assertEqual(self.client(100.0).internal_speed(), 100.0)

            def refused(name):
                raise OSError("refused")
            self.assertIsNone(self.client(refused).internal_speed())
        self.assertFalse(any("WARNING" in line for line in logs.output))


if __name__ == "__main__":
    unittest.main()
