"""Corner rounding: DENSO numeric pass @n (denso_client pass helpers, command list). The marks on the
track and the Plotter settings: test_plotter.py, test_corner_rounding_settings."""
import unittest

from denso_robot_ui.robot.command_list import controller_commands
from denso_robot_ui.robot.denso_client import DensoRobotClient, MAX_PASS_N, pass_code, pass_n, pass_text


class PassTests(unittest.TestCase):
    def test_pass_helpers(self):
        self.assertEqual([pass_n(v) for v in (None, False, True, 1, 7, MAX_PASS_N)], [None, None, None, 1, 7, 100])
        self.assertEqual([pass_code(v) for v in (False, True, 3)], [0, -1, 3])
        self.assertEqual([pass_text(v) for v in (False, True, 3)], ["@0", "@P", "@3"])
        for bad in (0, -2, MAX_PASS_N + 1):
            with self.assertRaises(ValueError):
                pass_n(bad)
        self.assertTrue(DensoRobotClient._pose_text((1, 2, 3, 4, 5, 6), 7).startswith("@7 J(1.00000000,"))

    def test_command_list_sends_the_numeric_pass(self):
        rows = controller_commands(["a", "b", "c"], [(0,) * 6, (1,) * 6, (2,) * 6], ["linear", "arc", "linear"],
                                   blends=[4, 4, 4], vias=[None, (0.5,) * 6, None])
        moves = [r for r in rows if r.request == "Robot_Move"]
        self.assertTrue(moves[0].value.startswith('"@4 J('))
        self.assertTrue(moves[1].value.startswith('"@0 J('))  # The last move stops.
        arc = next(r for r in rows if r.name == "T0")
        self.assertEqual(arc.value, "[1002, 2, 0, 2, 0, 4, 3, 1, 0, -1]")  # Path option (6th value) = n.
        self.assertIn("numeric pass @4", arc.meaning)


if __name__ == "__main__":
    unittest.main()
