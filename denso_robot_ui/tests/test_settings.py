import json
import os
from pathlib import Path
import tempfile
import subprocess
import sys
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QTimer
from PySide6.QtGui import QFont, QFontDatabase
from PySide6.QtWidgets import QApplication
from denso_robot_ui import config, main
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.ui.ultra_window import UltraWindow


class SettingsTests(unittest.TestCase):
    def test_exit_and_reload(self):
        app = QApplication.instance() or QApplication([])
        font = Path("C:/Windows/Fonts/segoeui.ttf")
        if font.exists():
            QFontDatabase.addApplicationFont(str(font))
            app.setFont(QFont("Segoe UI", 9))
        app.setQuitOnLastWindowClosed(True)
        original = config.SETTINGS_PATH
        with tempfile.TemporaryDirectory() as directory:
            settings = Path(directory) / "settings.json"
            settings.write_bytes(original.read_bytes())
            with patch.object(config, "SETTINGS_PATH", settings):
                windows = []

                def make_window(*args, **kwargs):
                    window = UltraWindow(*args, **kwargs)
                    # Offscreen Windows Qt cannot render an OpenGL widget.
                    window.robot_view.hide()
                    windows.append(window)
                    window.ip.setText("192.0.2.42")
                    window.port.setValue(5010)
                    window.rate.setValue(7)
                    window.speed.setValue(2.5)
                    window.show_joint_centers.setChecked(False)
                    window.show_tcp_axes.setChecked(False)
                    window.live_opacity.setValue(25)
                    window.target_opacity.setValue(70)
                    window.axis_down.setCurrentIndex(2)
                    window.self_collision_guard.setChecked(True)
                    QTimer.singleShot(100, window.close)
                    return window

                with patch.object(main, "QApplication", return_value=app), \
                        patch.object(main, "UltraWindow", side_effect=make_window), \
                        patch("sys.argv", ["main", "--mock"]):
                    self.assertEqual(main.main(), 0)
                self.assertFalse(windows[0].thread.isRunning())
                saved = json.loads(settings.read_text(encoding="utf-8"))
                self.assertEqual(saved["CONTROLLER_IP"], "192.0.2.42")
                self.assertFalse(saved["USE_MOCK_ROBOT"])
                self.assertEqual(saved["LIVE_ROBOT_OPACITY"], 0.25)
                self.assertEqual(saved["TARGET_ROBOT_OPACITY"], 0.70)
                self.assertTrue(saved["SELF_COLLISION_GUARD_ENABLED"])
                self.assertEqual(saved["JOINT_LIMITS"],
                                 json.loads(original.read_text(encoding="utf-8"))["JOINT_LIMITS"])
                # Restart in a fresh process, matching a real application restart.
                script = """
import sys
from pathlib import Path
from unittest.mock import patch
from PySide6.QtWidgets import QApplication
from denso_robot_ui import config
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.ui.ultra_window import UltraWindow
config.SETTINGS_PATH = Path(sys.argv[1])
config.load_settings()
app = QApplication([])
class PreviewWindow(UltraWindow):
    def _start_worker(self):
        pass
restored = PreviewWindow(MockRobotClient(), mock=True)
assert restored.ip.text() == '192.0.2.42'
assert restored.port.value() == 5010
assert restored.rate.value() == 7
assert restored.speed.value() == 2.5
assert restored.axis_down.currentIndex() == 2
assert restored.live_opacity.value() == 25
assert restored.target_opacity.value() == 70
assert restored.self_collision_guard.isChecked()
assert all(item.opts['color'][3] == 0.25 for _, item in restored.robot_view.solid_items)
assert all(item.opts['color'][3] == 0.70 for _, item in restored.robot_view.target_items)
assert not hasattr(restored, "motion")
assert not restored.show_joint_centers.isChecked()
assert not restored.show_tcp_axes.isChecked()
assert all(not item.visible() for item in
           restored.robot_view.joint_center_items + restored.robot_view.tcp_axis_items)
"""
                subprocess.run([sys.executable, '-c', script, str(settings)], check=True)
        config.load_settings()


if __name__ == "__main__":
    unittest.main()
