"""Step D1 (Project_status.md 10.1 #6): does the app ever freeze when it is closed?

    python -X utf8 -m denso_robot_ui.tools.robot_close_check [--times 4] [--go | --mock]

Starts the real app (its window shows for a few seconds) --times times: connect, wait for
feedback, disconnect, close; every second time it is closed while still connected. Measures the
time from close to the end of the process, and after TIMEOUT_S writes every thread's stack to
logs/close_check_<n>.txt and ends it. Connecting starts RobSlave; the motors stay off and the arm
does not move. Neither --go nor --mock: prints what it would do. settings.json is not written.
"""
import argparse
import faulthandler
import subprocess
import sys
import time

from .robot_plot_check import REPO

TIMEOUT_S = 20
SLOW_S = 5.0


def child(number, mock):
    """One life of the app, as main.py runs it, but without saving settings."""
    from PySide6.QtCore import QCoreApplication, Qt, QTimer
    from PySide6.QtWidgets import QApplication
    from ..logging_setup import setup_logging
    from ..ui.tool_tab import ToolTab
    from ..ui.ultra_window import UltraWindow
    if mock:
        from ..robot.mock_client import MockRobotClient as Client
    else:
        setup_logging()
        from ..robot.denso_client import DensoRobotClient as Client
    ToolTab.AUTOSAVE = False
    QCoreApplication.setAttribute(Qt.AA_ShareOpenGLContexts)
    app = QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    window = UltraWindow(Client(), mock=mock)
    window.show()
    (REPO / "logs").mkdir(exist_ok=True)
    stacks = open(REPO / "logs" / f"close_check_{number}.txt", "w", encoding="utf-8")
    give_up = time.monotonic() + 40
    stage = ["connect"]

    def close():
        print(f"CLOSE {time.time():.3f}", flush=True)
        faulthandler.dump_traceback_later(TIMEOUT_S, exit=True, file=stacks)
        window.close()

    def tick():
        if stage[0] == "connect" and window.state == "Connected" and window.have_state:
            print("connected, feedback received", flush=True)
            if number % 2 == 0:
                stage[0] = "closing"
                QTimer.singleShot(1000, close)
            else:
                stage[0] = "disconnect"
                QTimer.singleShot(1000, window.disconnect_robot)
        elif stage[0] == "disconnect" and window.state == "Disconnected":
            stage[0] = "closing"
            QTimer.singleShot(500, close)
        elif stage[0] != "closing" and time.monotonic() > give_up:
            print(f"FAILED to {stage[0]}: {window.state}", flush=True)
            stage[0] = "closing"
            close()
    timer = QTimer(); timer.timeout.connect(tick); timer.start(50)
    QTimer.singleShot(500, window.connect_robot)
    app.exec()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--times", type=int, default=4)
    parser.add_argument("--go", action="store_true", help="Connect to the robot's controller")
    parser.add_argument("--mock", action="store_true", help="Mock client (checks the script only)")
    parser.add_argument("--child", type=int, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.child is not None:
        return child(args.child, args.mock)
    if not (args.go or args.mock):
        print(f"DRY RUN: would start the app {args.times} times, connect (starts RobSlave), and close it. Add --go.")
        return 0
    bad = 0
    for number in range(1, args.times + 1):
        how = "closed while connected" if number % 2 == 0 else "disconnected, then closed"
        command = [sys.executable, "-X", "utf8", "-m", "denso_robot_ui.tools.robot_close_check", "--child", str(number)]
        result = subprocess.run(command + (["--mock"] if args.mock else []), cwd=REPO, capture_output=True, text=True,
                                encoding="utf-8", timeout=120)
        ended = time.time()
        lines = result.stdout.splitlines()
        closed = [float(line.split()[1]) for line in lines if line.startswith("CLOSE ")]
        took = ended - closed[0] if closed else None
        fine = took is not None and took < SLOW_S and result.returncode == 0 and not any("FAILED" in x for x in lines)
        bad += not fine
        print(f"{number}. {how}: {'-' if took is None else f'{took:.1f}'} s to end, exit code {result.returncode}: "
              f"{'ok' if fine else 'PROBLEM'}", flush=True)
        if not fine:
            print("   " + " | ".join(lines[-3:]) + f"\n   stacks: logs/close_check_{number}.txt\n   "
                  + result.stderr[-800:], flush=True)
        else:
            (REPO / "logs" / f"close_check_{number}.txt").unlink(missing_ok=True)
    print("PASS" if not bad else f"{bad} of {args.times} had a problem")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
