"""What the robot test scripts share: the app's own window without a screen, connected, with
waits that stop the robot on any warning, time-out, script error or Ctrl+C, and a clean end (motors off, RobSlave
stopped, disconnect). settings.json is never written."""
from __future__ import annotations

import logging
import os
import sys
import time
import traceback
from pathlib import Path

import numpy as np

STILL_DEG, STILL_S, STILL_SAMPLES = 0.01, 0.3, 3  # Standing still: no joint moves more, this long.


class Session:
    def __init__(self, name, go=False, mock=False, tool=None):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from PySide6.QtWidgets import QApplication
        from ..logging_setup import setup_logging
        from ..ui.tool_tab import ToolTab
        from ..ui.ultra_window import UltraWindow
        ToolTab.AUTOSAVE = False
        if tool is not None:  # Not whichever tool is saved: the one on the flange.
            from .. import config
            folder = Path(__file__).resolve().parents[2] / "Plotter tools" / tool
            if not (folder / "tool.json").is_file():
                raise SystemExit(f"--tool: no such tool: {folder}")
            config.TOOL_PATH = f"Plotter tools/{tool}"
        self.name, self.go = name, go
        self.log_path = None if mock else setup_logging()
        self.log = logging.getLogger(name.lower().replace(" ", "_"))
        self.app = QApplication.instance() or QApplication([])
        if mock:
            from ..robot.mock_client import MockRobotClient as Client
        else:
            from ..robot.denso_client import DensoRobotClient as Client
        self.window = UltraWindow(Client(), mock=mock)
        if tool is not None and self.window.tool_tab.tool.name != tool:
            raise SystemExit(f"--tool: {tool} was not loaded, but {self.window.tool_tab.tool.name}")
        self.warnings = []
        original = self.window.message

        def watched(text, level=None):
            original(text, level)
            if level is not None and level >= logging.WARNING or level is None and any(
                    word in text.lower() for word in ("rejected", "error", "not sent", "failed", "no safe way")):
                self.warnings.append(text)
        self.window.message = watched
        sys.excepthook = self._crashed  # Also Ctrl+C: never leave the motors on.

    def _crashed(self, kind, error, trace):
        sys.excepthook = sys.__excepthook__
        traceback.print_exception(kind, error, trace)
        self.abort("stopped with Ctrl+C" if issubclass(kind, KeyboardInterrupt) else f"script error: {error}")

    def say(self, text):
        print(f"{time.strftime('%H:%M:%S')}  {text}", flush=True)
        self.log.info("%s: %s", self.name, text)

    def spin(self, seconds):
        self._until(lambda: False, seconds)

    def _until(self, condition, timeout):
        """Run the app until `condition`; False on time-out. Warnings are left for wait()."""
        end = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > end:
                return False
            self.app.processEvents(); time.sleep(0.01)
        return True

    def wait(self, condition, timeout, what):
        if not self._until(lambda: self.warnings or condition(), timeout):
            self.abort(f"time-out waiting for {what}")
        if self.warnings:
            self.abort(f"warning during {what}: {self.warnings[-1]}")

    def connect(self):
        window = self.window
        window.connect_robot()
        self.wait(lambda: window.state == "Connected" and window.have_state, 20, "connection and feedback")
        self.spin(0.5)  # The app restores the saved drawing once it runs.
        self.wait(lambda: window.plotter.worker is None, 120, "the saved toolpath to restore")

    def execute_mode(self):
        self.window.execute_mode.click()
        self.wait(lambda: self.window._can_run, 40, "Execute (RobSlave and motors)")
        self.say("Execute ready: RobSlave running, motors on")

    def time_to_still(self, timeout=15.0):
        """Seconds from now until the arm stands still, from fresh feedback samples only
        (2026-12-15: while halt() waited, no feedback came and the arm looked still); None if it
        never does, or when the connection is lost (no feedback: 2026-12-17 V2b crashed here)."""
        window, began = self.window, time.monotonic()
        if window.snapshot is None:
            return None
        joints, last = np.array(window.snapshot.joints[:6], float), window.snapshot
        since, fresh = None, 0
        while time.monotonic() < began + timeout:
            self.app.processEvents(); time.sleep(0.01)
            if window.snapshot is None:
                return None
            if window.snapshot is last:
                continue
            last = window.snapshot
            now = np.array(last.joints[:6], float)
            if np.abs(now - joints).max() > STILL_DEG:
                joints, since, fresh = now, None, 0
            elif since is None:
                since, fresh = time.monotonic(), 1
            else:
                fresh += 1
                if time.monotonic() - since >= STILL_S and fresh >= STILL_SAMPLES:
                    return since - began
        return None

    def finish(self, code=0):
        window = self.window
        if window.state == "Connected":
            if self.go and window.execute_mode.isChecked():
                window.simulate_mode.click()  # Motors off, RobSlave stopped.
                self._until(lambda: window._robot_step is None, 15)
            window.disconnect_robot()
            self._until(lambda: window.state == "Disconnected", 10)
        self.say(f"Ended ({window.state}).")
        window.self_motion.shutdown()  # Its planning process: os._exit would leave it running.
        logging.shutdown()
        os._exit(code)  # Skip the app's save on close: settings.json stays as it is.

    def abort(self, reason):
        self.say(f"ABORT: {reason}")
        if self.window.state == "Connected":
            self.window.stop()
            self.spin(1.0)
        self.finish(1)
