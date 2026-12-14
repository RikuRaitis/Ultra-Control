"""The controller requests a run sends, as a readable list (Plotter: Command list).

Built with the same rules and constants as DensoRobotClient, which sends them over b-CAP
(DENSO's binary protocol on TCP, ORiN b-CAP Python client in vendor/orin_bcap):

- Joint (PTP) moves, and linear moves at the run's full speed, are b-CAP Robot_Move
  requests: comp 1 (PTP) or 2 (linear), the pose as text "@0 J(...)" or "@P J(...)"
  (@P: pass motion into the next move), option "NEXT" (return without waiting).
- Arc moves (Move C), free curves (Move S) and linear moves with a speed share are
  written into controller variables with Variable_PutValue: the joint poses into J2-J4,
  then the command into T0. The RobSlave program on the controller takes T0 and runs
  the move. T0 = [command, pose type, ...] as float32 (see DensoRobotClient.RBS_*).
- Before the first move, Robot_Execute "ExtSpeed" sets the run's external speed (and
  acceleration and deceleration when set).

What the list cannot know in advance: a move to where the arm already is is skipped
(except a closed free curve); a free curve already defined is not defined again; the
curve numbers 1-20 rotate from where the last run left them (shown from 1 here).
"""
from __future__ import annotations

from dataclasses import dataclass

from .denso_client import DensoRobotClient as Client, pass_code, pass_n, pass_text


@dataclass
class Command:
    move: int          # 1-based move number; 0 for run set-up.
    label: str         # The move's name (Plotter label), or "run".
    request: str       # b-CAP request: Robot_Move, Robot_Execute or Variable_PutValue.
    name: str          # Robot_Move: "comp 1/2"; Robot_Execute: command; Variable_PutValue: variable.
    value: str         # What is sent, as text.
    meaning: str       # What it does.


def _joints(values):
    return "J(" + ", ".join(f"{float(v):.4f}" for v in values[:6]) + ")"


def _t0(values):
    return "[" + ", ".join(f"{float(v):g}" for v in values) + "]"


def controller_commands(names, joints, paths, blends=None, vias=None, shares=None, speed=100.0, acceleration=None):
    """Commands for a run of moves, in the order they are sent (see the module docstring).

    names[i]: move i's name; joints[i]: its joint target; paths[i]: "joint", "linear", "arc" or "spline";
    blends[i]: move i passes into move i + 1; vias[i]: the arc's via joints or the free
    curve's joint points; shares[i]: % of `speed` for linear and arc moves (None: full);
    acceleration: % (None or 0: automatic, speed² / 100)."""
    count = len(joints)
    blends = blends or [False] * count
    vias = vias or [None] * count
    shares = shares if shares and any(v is not None for v in shares) else [None] * count
    rows = []
    if acceleration:
        rows.append(Command(0, "run", "Robot_Execute", "ExtSpeed", f"[{speed:g}, {acceleration:g}, {acceleration:g}]",
                            "External speed, acceleration and deceleration (%) for the whole run"))
    else:
        rows.append(Command(0, "run", "Robot_Execute", "ExtSpeed", f"[{speed:g}]",
                            "External speed (%) for the whole run; acceleration automatic (speed² / 100)"))
    curve_turn = 0
    for index, (target, path) in enumerate(zip(joints, paths)):
        number, label = index + 1, names[index]
        blend = blends[index] if blends[index] and index + 1 < count else False
        code = pass_code(blend)
        share = shares[index]
        speed_value = Client._check_share(share)
        motion = (f"numeric pass {pass_text(blend)} into the next move" if pass_n(blend) else
                  "pass motion into the next move" if blend else "stops on the target")
        if path in ("joint", "linear") and share is None:
            comp = Client.PATH_COMP[path]
            rows.append(Command(number, label, "Robot_Move", f"comp {comp}", f'"{Client._pose_text(target, blend)}", "NEXT"',
                                f"{'PTP (Move P)' if path == 'joint' else 'Linear (Move L)'}, {motion}"))
        elif path == "linear":
            rows.append(Command(number, label, "Variable_PutValue", f"J{Client.RBS_END}", _joints(target), "End pose"))
            rows.append(Command(number, label, "Variable_PutValue", "T0",
                                _t0([Client.RBS_MOVE_L, Client.RBS_POSE_J, code, Client.RBS_END, 0, 0, 0, 1,
                                     speed_value, -1]),
                                f"RobSlave Move L at {share:g}% of the run speed, {motion}"))
        elif path == "arc":
            rows.append(Command(number, label, "Variable_PutValue", f"J{Client.RBS_VIA}", _joints(vias[index]),
                                "Via pose (passed through)"))
            rows.append(Command(number, label, "Variable_PutValue", f"J{Client.RBS_END}", _joints(target), "End pose"))
            rows.append(Command(number, label, "Variable_PutValue", "T0",
                                _t0([Client.RBS_MOVE_C, Client.RBS_POSE_J, 0, Client.RBS_VIA, 0, code,
                                     Client.RBS_END, 1, speed_value, -1]),
                                f"RobSlave Move C{'' if share is None else f' at {share:g}% of the run speed'}, {motion}"))
        elif path == "spline":
            curve = Client.SPLINE_CURVES[curve_turn % len(Client.SPLINE_CURVES)]
            curve_turn += 1
            points = vias[index] or []
            rows.append(Command(number, label, "Variable_PutValue", "T0",
                                _t0([Client.RBS_CLR_SPLINE, curve] + [0] * 7 + [-1]),
                                f"RobSlave ClrSplinePoint: clear free curve {curve} "
                                "(defined while the previous move runs)"))
            for point_number, point in enumerate(points, 1):
                rows.append(Command(number, label, "Variable_PutValue", f"J{Client.RBS_SPLINE_POINT}", _joints(point),
                                    f"Pass point {point_number} of {len(points)}"))
                rows.append(Command(number, label, "Variable_PutValue", "T0",
                                    _t0([Client.RBS_SET_SPLINE, curve, Client.RBS_POSE_J, Client.RBS_SPLINE_POINT]
                                        + [0] * 5 + [-1]),
                                    f"RobSlave SetSplinePoint: add it to free curve {curve}"))
            rows.append(Command(number, label, "Variable_PutValue", "T0",
                                _t0([Client.RBS_MOVE_S, 0, code, curve, 0, 0, 0, 1, speed_value, -1]),
                                f"RobSlave Move S along free curve {curve}"
                                f"{'' if share is None else f' at {share:g}% of the run speed'}, {motion}; "
                                f"ends at {_joints(target)}"))
        else:
            raise ValueError(f"Unknown path type {path!r}")
    return rows
