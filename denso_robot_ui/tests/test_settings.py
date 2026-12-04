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
            drawing = Path(directory) / "square.svg"
            drawing.write_text('<svg xmlns="http://www.w3.org/2000/svg" width="20mm" height="10mm" '
                               'viewBox="0 0 20 10"><rect width="20" height="10"/></svg>', encoding="utf-8")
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
                    window.show_tool_axes.setChecked(False)
                    window.show_tool_tip.setChecked(False)
                    window.show_tool_tip_target.setChecked(False)
                    window.show_tool_axes_target.setChecked(True)
                    window.show_tcp_axes_target.setChecked(False)
                    window.show_scale.setChecked(False)
                    window.show_world_axes.setChecked(False)
                    window.show_legend.setChecked(False)
                    window.show_points.setChecked(False)
                    window.plotter.load_file(str(drawing))
                    window.plotter.travel_lift.setValue(7)
                    window.plotter.curves.setCurrentIndex(window.plotter.curves.findData("arc"))
                    window.plotter.draw_speed.setValue(35)
                    window.plotter.travel_speed.setValue(90)
                    window.plotter.plot_acceleration.setValue(40)
                    window.plotter.place_spins["rz"].setValue(30)
                    window.set_cartesian_at_tool(False)
                    window.path_type.setCurrentIndex(window.path_type.findData("linear"))
                    while window.points_table.rowCount():
                        window.points_table.removeRow(0)
                    window._append_point("Home", [250.0, -10.5, 300.0])
                    window._append_point("B", [200.0, 50.0, 150.0])
                    for spin, value in zip(window.tool_offset, (5, -20, 75)):
                        spin.setValue(value)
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
                self.assertFalse(saved["SHOW_TOOL_AXES"])
                self.assertFalse(saved["SHOW_TOOL_TIP"])
                self.assertFalse(saved["SHOW_TOOL_TIP_TARGET"] or saved["SHOW_TCP_AXES_TARGET"])
                self.assertFalse(saved["SHOW_SCALE_BAR"] or saved["SHOW_WORLD_AXES"] or saved["SHOW_LEGEND"])
                self.assertTrue(saved["SHOW_TOOL_AXES_TARGET"])
                self.assertFalse(saved["SHOW_POINTS"])
                self.assertEqual(saved["PLOTTER_TRAVEL_LIFT_MM"], 7)
                self.assertEqual(saved["PLOTTER_CURVES"], "arc")
                self.assertEqual(saved["PLOTTER_DRAW_SPEED_PERCENT"], 35)
                self.assertEqual(saved["PLOTTER_TRAVEL_SPEED_PERCENT"], 90)
                self.assertEqual(saved["PLOTTER_ACCELERATION_PERCENT"], 40)
                self.assertEqual(saved["PLOTTER_PLACEMENT"]["rz"], 30)
                self.assertEqual(saved["PLOTTER_DRAWING"]["name"], "square.svg")
                self.assertEqual(saved["PLOTTER_FILE"], str(drawing))
                # The drawing is restored from settings even after the file is gone.
                drawing.unlink()
                self.assertFalse(saved["CARTESIAN_TARGET_AT_TOOL"])
                self.assertEqual(saved["TOOL_OFFSET_MM"], [5.0, -20.0, 75.0])
                self.assertEqual(saved["PATH_TYPE"], "linear")
                self.assertEqual(saved["POINTS"], [{"name": "Home", "x": 250.0, "y": -10.5, "z": 300.0},
                                                   {"name": "B", "x": 200.0, "y": 50.0, "z": 150.0}])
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
assert not restored.show_tool_axes.isChecked()
assert not restored.show_tool_tip.isChecked()
assert not restored.show_tcp_axes_target.isChecked() and restored.show_tool_axes_target.isChecked()
assert not restored.show_scale.isChecked() and not restored.robot_view.view.show_scale
assert not restored.show_world_axes.isChecked()
assert not any(item.visible() for item in restored.robot_view.world_axis_items)
assert not restored.show_legend.isChecked()
assert not any(item.visible() for item in restored.robot_view.tool_tip_items)
assert not restored.show_points.isChecked()
assert restored.plotter.travel_lift.value() == 7
assert restored.plotter.curve_mode() == "arc"
assert restored.plotter.draw_speed.value() == 35
assert restored.plotter.travel_speed.value() == 90
assert restored.plotter.plot_acceleration.value() == 40
assert restored.plotter.place_spins["rz"].value() == 30
assert restored.plotter.drawing is not None and len(restored.plotter.drawing.strokes) == 1
assert restored.plotter.file_label.text().startswith("square.svg: 1 lines, "), restored.plotter.file_label.text()
assert not restored.cartesian_at_tool()
assert restored.tool_offset_mm() == [5.0, -20.0, 75.0]
assert restored.path_type.currentData() == 'linear'
assert restored.points() == [('Home', [250.0, -10.5, 300.0]), ('B', [200.0, 50.0, 150.0])], restored.points()
assert restored.robot_view.cartesian_offset() is None
assert not restored.robot_view.tool_axis_items[0].visible() and not restored.robot_view.tool_link_items[0].visible()
assert restored.robot_view.tool_axis_items[1].visible()  # The target's tool axes have their own setting.
assert all(not item.visible() for item in
           restored.robot_view.joint_center_items + restored.robot_view.tcp_axis_items)
assert not restored.robot_view.legend.isVisible()
"""
                subprocess.run([sys.executable, '-c', script, str(settings)], check=True)
        config.load_settings()


if __name__ == "__main__":
    unittest.main()
