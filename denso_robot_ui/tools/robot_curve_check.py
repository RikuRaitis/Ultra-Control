"""Robot test T19 (Project_status.md, Robot tests): how many free curves (Move S) the RC7 keeps.

T19 (2026-12-11): the RC7 keeps curves 1-20; the app now uses 1-20 in turn. Originally the app used 1-3 (only those were tried on 2026-12-03). If the controller
has more, every curve of a drawing can be defined before the plot starts, and no curve point has
to wait for RobSlave's command slot while the arm moves (the pauses before free curves).

No motion. Needs the app disconnected (one b-CAP client). Starts RobSlave, then:
  1. ClrSplinePoint for curve 4, 5, ... up to --max: the first refused or failing number ends it.
  2. With --fill: SetSplinePoint --points points (the arm's current joints) into every curve
     found, to see whether the controller limits the total number of points.
Then clears the curves it used, stops RobSlave and disconnects. An invalid number may raise a
controller error that stops RobSlave (clear it on the pendant). Motors are not switched.

    python -X utf8 -m denso_robot_ui.tools.robot_curve_check [--max 20] [--fill --points 200]
"""
import argparse
import time

from .. import config
from ..logging_setup import setup_logging
from ..robot.denso_client import DensoRobotClient


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--max", type=int, default=20, help="Highest curve number to try")
    parser.add_argument("--fill", action="store_true", help="Also fill every curve found with points")
    parser.add_argument("--points", type=int, default=200, help="Points per curve with --fill (1-200)")
    args = parser.parse_args()
    setup_logging()
    config.load_settings()
    client = DensoRobotClient()
    client.connect(config.CONTROLLER_IP, int(config.CONTROLLER_PORT))
    never = lambda: False  # noqa: E731
    found = []
    try:
        print(client.start_robs_slave())
        for curve in range(1, args.max + 1):
            try:
                client._rbs_run([client.RBS_CLR_SPLINE, curve] + [0] * 7 + [-1], never)
            except Exception as exc:
                print(f"curve {curve}: refused or failed: {exc}")
                break
            found.append(curve)
            print(f"curve {curve}: ClrSplinePoint accepted")
        print(f"Curves accepted: 1-{found[-1] if found else 0}")
        if args.fill and found:
            joints = list(client.get_joint_positions()[:6])
            total, started = 0, time.monotonic()
            for curve in found:
                try:
                    for _ in range(max(1, min(200, args.points))):
                        client._rbs_put(f"J{client.RBS_SPLINE_POINT}", joints)
                        client._rbs_run([client.RBS_SET_SPLINE, curve, client.RBS_POSE_J, client.RBS_SPLINE_POINT]
                                        + [0] * 5 + [-1], never)
                        total += 1
                except Exception as exc:
                    print(f"curve {curve}: point refused after {total} points in all: {exc}")
                    break
                print(f"curve {curve}: {args.points} points; {total} in all, "
                      f"{1000 * (time.monotonic() - started) / total:.1f} ms per point")
        for curve in found:
            try:
                client._rbs_run([client.RBS_CLR_SPLINE, curve] + [0] * 7 + [-1], never)
            except Exception as exc:
                print(f"clearing curve {curve} failed: {exc}")
                break
    finally:
        try:
            print(client.stop_robs_slave())
        finally:
            client.disconnect()


if __name__ == "__main__":
    main()
