"""Robot check T21 (Project_status.md 11.4): can feedback come from a second b-CAP connection?

The app reads feedback on the same connection and thread that sends the moves, so a send that
waits (RobSlave behind the running move) can delay a read. A second connection, read on its own
thread, would never wait for a send. This script finds out whether the RC7M allows that. It
only reads (@CURRENT_ANGLE, @CURRENT_POSITION): no RobSlave, no motors, no motion, no variable
writes.

    py -3 -X utf8 -m denso_robot_ui.tools.robot_feedback_check              (prints the plan; no connection)
    py -3 -X utf8 -m denso_robot_ui.tools.robot_feedback_check --two        (stage A)
    py -3 -X utf8 -m denso_robot_ui.tools.robot_feedback_check --alongside --seconds 90   (stage B)

Stage A (--two), app closed or disconnected: opens two connections itself and reads both at
once, on two threads, for --seconds (default 10). Reports whether the second connection was
accepted, each connection's read rate and gaps, and any error.

Stage B (--alongside), the app connected (Execute) and plotting with the pen lifted: opens one
connection beside the app's and reads at --hz (default 50) for --seconds. Saves the samples
under logs/probes and reports the rate and gaps. Compare them with the app's own plot recording
(logs/plots, the same minutes): if the script has no gaps where the app has them, a separate
feedback connection fixes the gaps. Watch the app for any warning or stop while it runs.
"""
import argparse
import csv
import threading
import time

import numpy as np

from .. import config
from ..logging_setup import LOG_DIR
from ..robot.rc7_transport import RC7Client

GAP_S = 0.1  # A step between samples longer than this counts as a gap.


class Session:
    """One read-only b-CAP connection: the app's connect sequence without anything that writes."""

    def __init__(self, label):
        self.label, self.client, self.cleanup, self.samples, self.error = label, None, [], [], None

    def open(self, ip, port):
        c = self.client = RC7Client(ip, port, config.TIMEOUT_SECONDS)
        c.service_start()
        self.cleanup.append((c.service_stop, ()))
        controller = c.controller_connect("", "", "", "")
        self.cleanup.append((c.controller_disconnect, (controller,)))
        robot = c.controller_getrobot(controller, config.ROBOT_NAME, "")
        self.cleanup.append((c.robot_release, (robot,)))
        self.joints = c.robot_getvariable(robot, "@CURRENT_ANGLE", "")
        self.cleanup.append((c.variable_release, (self.joints,)))
        self.pose = c.robot_getvariable(robot, "@CURRENT_POSITION", "")
        self.cleanup.append((c.variable_release, (self.pose,)))

    def read(self, seconds, hz, start):
        """Read joints and pose until `seconds` after `start`; hz 0: as fast as the link allows."""
        step = 1.0 / hz if hz else 0.0
        try:
            following = time.monotonic()
            while time.monotonic() - start < seconds:
                joints = list(self.client.variable_getvalue(self.joints))[:6]
                pose = list(self.client.variable_getvalue(self.pose))[:6]
                self.samples.append((time.monotonic() - start, joints, pose))
                following += step
                pause = following - time.monotonic()
                if pause > 0:
                    time.sleep(pause)
                else:
                    following = time.monotonic()
        except Exception as exc:  # Reported, never retried on this session.
            self.error = f"{type(exc).__name__}: {exc}"

    def close(self):
        for function, args in reversed(self.cleanup):
            try:
                function(*args)
            except Exception as exc:
                print(f"  {self.label}: close step {function.__name__} failed: {exc}")
        self.cleanup.clear()
        if self.client is not None:
            try:
                self.client.close()
            except Exception:
                pass

    def report(self):
        if self.error and not self.samples:
            return f"{self.label}: no samples; {self.error}"
        t = np.array([s[0] for s in self.samples])
        if len(t) < 2:
            return f"{self.label}: {len(t)} samples" + (f"; {self.error}" if self.error else "")
        dt = np.diff(t)
        gaps = dt[dt > GAP_S]
        return (f"{self.label}: {len(t)} samples in {t[-1] - t[0]:.1f} s; median step {np.median(dt) * 1000:.0f} ms, "
                f"95% {np.percentile(dt, 95) * 1000:.0f} ms, longest {dt.max():.2f} s; {len(gaps)} gaps over "
                f"{GAP_S:g} s ({gaps.sum():.1f} s)" + (f"; ERROR {self.error}" if self.error else ""))


def save(session, name):
    folder = LOG_DIR / "probes"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{time.strftime('%Y%m%d-%H%M%S')}_{name}.csv"
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["t", "wall"] + [f"j{i}" for i in range(1, 7)] + ["x", "y", "z", "rx", "ry", "rz"])
        offset = time.time() - time.monotonic()  # Wall clock, to line up with app.log and logs/plots.
        for t, joints, pose in session.samples:
            writer.writerow([f"{t:.4f}", f"{session.started + offset + t:.4f}"] +
                            [f"{v:.5f}" for v in joints] + [f"{v:.4f}" for v in pose])
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--two", action="store_true", help="Stage A: two connections from this script")
    mode.add_argument("--alongside", action="store_true", help="Stage B: one connection beside the app's")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--hz", type=float, default=50.0, help="Read rate per connection (0: as fast as possible)")
    args = parser.parse_args(argv)
    ip, port = config.CONTROLLER_IP, int(config.CONTROLLER_PORT)
    if not (args.two or args.alongside):
        print(f"Plan (nothing connected): --two opens two read-only connections to {ip}:{port} and reads both "
              f"for {args.seconds:g} s; --alongside opens one beside the app's. Reads only.")
        return 0
    sessions = [Session("connection 1"), Session("connection 2")] if args.two else [Session("beside the app")]
    opened = []
    try:
        for session in sessions:
            print(f"Opening {session.label} to {ip}:{port} ...")
            try:
                session.open(ip, port)
            except Exception as exc:
                print(f"  REFUSED or failed: {type(exc).__name__}: {exc}")
                session.close()
                return 1
            opened.append(session)
            print("  open: @CURRENT_ANGLE and @CURRENT_POSITION acquired")
        start = time.monotonic()
        for session in opened:
            session.started = start
        threads = [threading.Thread(target=s.read, args=(args.seconds, args.hz, start), daemon=True) for s in opened]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(args.seconds + 15)
        for session in opened:
            print(session.report())
        if len(opened) == 2 and all(s.samples for s in opened):
            first, second = (np.array(s.samples[-1][1]) for s in opened)
            print(f"Last joints differ by {np.abs(first - second).max():.4f}° between the connections (arm still: ~0)")
        if args.alongside and opened[0].samples:
            print(f"Saved {save(opened[0], 'feedback_beside_app')}")
        return 0 if all(not s.error for s in opened) else 1
    finally:
        for session in opened:
            session.close()
        print("Closed.")


if __name__ == "__main__":
    raise SystemExit(main())
