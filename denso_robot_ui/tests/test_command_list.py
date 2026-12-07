"""Command list: the table matches what DensoRobotClient really sends over b-CAP."""
import os
import re
import unittest
from ctypes import c_float
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np

from denso_robot_ui.robot.command_list import controller_commands
from denso_robot_ui.robot.denso_client import DensoRobotClient
from denso_robot_ui.tests.test_arcs import FakeRobSlave


def numbers(text):
    return [float(v) for v in re.findall(r"-?\d+(?:\.\d+)?(?:e-?\d+)?", text)]


class CommandListTests(unittest.TestCase):
    def setUp(self):
        self.patch = patch("denso_robot_ui.robot.denso_client.RC7Client")
        self.wire = self.patch.start().return_value
        self.addCleanup(self.patch.stop)
        self.wire.gettimeout.return_value = 3.0
        self.values = {"@CURRENT_ANGLE": [-80., -31., 83., 14., 66., 140., 0., 0.],
                       "@CURRENT_POSITION": [0.] * 6 + [5.], "@SERVO_ON": 1, "@STATUS": 3, "@EXTSPEED": 20.,
                       "@MODE": 4, "@AUTO_ENABLE": 1, "@PROTECTIVE_STOP": 1}
        self.robslave = FakeRobSlave(self.values)
        self.values["J4"] = [0.0] * 6
        for name in ("robot_getvariable", "controller_getvariable", "task_getvariable"):
            getattr(self.wire, name).side_effect = lambda owner, name, option: name
        self.wire.variable_getvalue.side_effect = lambda handle: self.values[handle]
        self.wire.variable_putvalue.side_effect = self.robslave.put
        self.comp = 1
        self.wire.robot_execute.side_effect = lambda robot, command, param=None: (
            self.comp if command == "MotionComp" else
            self.values.__setitem__("@EXTSPEED", param[0].value) if command == "ExtSpeed" else None)
        self.client = DensoRobotClient()
        self.client.connect("fake", 5007)
        self.wire.reset_mock()

    def sent(self):
        """Requests on the wire, in order: (request, target, values)."""
        result = []
        for name, args, _ in self.wire.mock_calls:
            if name == "robot_move":
                result.append(("Robot_Move", f"comp {args[1]}", args[2]))
            elif name == "robot_execute" and args[1] == "ExtSpeed":
                result.append(("Robot_Execute", "ExtSpeed", [v.value for v in args[2]]))
            elif name == "variable_putvalue":
                result.append(("Variable_PutValue", args[0], [v.value if isinstance(v, c_float) else v
                                                              for v in args[1]]))
        return result

    def test_table_matches_what_the_client_sends(self):
        here = np.array(self.values["@CURRENT_ANGLE"][:6])
        step = lambda k: (here + [0.3 * k, 0.1 * k, 0, 0, 0, 0]).tolist()  # noqa: E731
        curve = [(here + [0.3 * 3 + 0.05 * k, 0.3 + 0.02 * k, 0, 0, 0, 0]).tolist() for k in range(6)]
        joints = [step(1), step(2), step(3), curve[-1], (np.array(curve[-1]) + [0.4, 0, 0, 0, 0, 0]).tolist()]
        paths = ["joint", "linear", "arc", "spline", "linear"]
        blends = [False, True, False, True, False]
        arc_via = (np.array(step(2)) + [0.15, 0.08, 0, 0, 0, 0]).tolist()
        vias = [None, None, arc_via, curve, None]
        shares = [None, None, 50.0, 50.0, 50.0]
        speed = 20.0

        self.client.move_joints(joints[0], speed, path=paths[0])
        self.comp = 0  # Moving: the rest are queued behind the running move.
        for i in range(1, len(joints)):
            self.client.queue_move(joints[i], joints[i - 1], speed, path=paths[i], blend=blends[i],
                                   via=vias[i], share=shares[i])
        sent = self.sent()
        rows = controller_commands([f"m{i}" for i in range(5)], joints, paths, blends, vias, shares, speed)
        self.assertEqual([(r.request, r.name) for r in rows], [(s[0], s[1]) for s in sent])
        for row, (_, _, value) in zip(rows, sent):
            if isinstance(value, str):  # Robot_Move pose text.
                self.assertEqual(row.value, f'"{value}", "NEXT"')
            else:
                np.testing.assert_allclose(numbers(row.value), value, atol=1e-4, err_msg=row.meaning)

    def test_acceleration_is_in_the_speed_set_up(self):
        rows = controller_commands(["start"], [[0.0] * 6], ["joint"], speed=30.0, acceleration=40.0)
        self.assertEqual((rows[0].request, rows[0].name, rows[0].value), ("Robot_Execute", "ExtSpeed", "[30, 40, 40]"))
        self.assertEqual(rows[1].value, '"@0 J(0.00000000,0.00000000,0.00000000,0.00000000,0.00000000,0.00000000)", '
                                        '"NEXT"')


if __name__ == "__main__":
    unittest.main()
