import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import logging
from pathlib import Path
import tempfile
import time
import unittest

from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from denso_robot_ui import logging_setup
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.ui.ultra_window import UltraWindow


class LoggingTests(unittest.TestCase):
    def test_log_files_stay_within_10_mb(self):
        self.assertLessEqual(logging_setup.MAX_FILE_BYTES * (logging_setup.BACKUP_COUNT + 1),
                             10 * 1024 * 1024)
        with tempfile.TemporaryDirectory() as directory:
            log_file = Path(directory) / "app.log"
            for old in ("app.log.2", "app.log.3"):  # From the former 3-backup setup.
                (Path(directory) / old).write_text("old", encoding="utf-8")
            handler_backup = (logging_setup.MAX_FILE_BYTES, logging_setup._installed_handler)
            try:
                logging_setup.MAX_FILE_BYTES = 20_000
                logging_setup.setup_logging(log_file)
                self.assertFalse((Path(directory) / "app.log.2").exists())
                self.assertFalse((Path(directory) / "app.log.3").exists())
                line = "x" * 200
                for _ in range(1000):
                    logging.getLogger("test").info(line)
                files = list(Path(directory).glob("app.log*"))
                self.assertEqual(len(files), 2)
                self.assertLessEqual(sum(f.stat().st_size for f in files), 2 * 20_000 + 1000)
            finally:
                logging_setup._installed_handler.close()
                logging.getLogger().removeHandler(logging_setup._installed_handler)
                logging_setup.MAX_FILE_BYTES, logging_setup._installed_handler = handler_backup


class StatusBarMessageTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def setUp(self):
        self.window = UltraWindow(MockRobotClient(), mock=True)
        self.window.execute_mode.setChecked(True)  # Tests drive the mock robot.

    def tearDown(self):
        self.window.close()
        deadline = time.monotonic() + 3
        while self.window.thread.isRunning() and time.monotonic() < deadline:
            QTest.qWait(10)
        self.app.processEvents()

    def test_messages_go_to_status_bar_and_log(self):
        window = self.window
        self.assertFalse(hasattr(window, "log"))
        with self.assertLogs("denso_robot_ui.ui.ultra_window", level="INFO") as logs:
            window.message("Move rejected: test")
            window.message("Ready for a joint move")
        self.assertIn("WARNING", logs.output[0])
        self.assertIn("INFO", logs.output[1])
        self.assertIn("Ready for a joint move", window.status_message.text())
        self.assertIn("Move rejected: test", window.status_message.toolTip())
        window.set_status("Error")
        self.assertEqual(window.controller_state.text(), "Controller: Error")


if __name__ == "__main__":
    unittest.main()
