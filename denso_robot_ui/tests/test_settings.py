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
from denso_robot_ui.tests import make_test_tool
from denso_robot_ui.ui.tool_tab import ToolTab
from denso_robot_ui.ui.ultra_window import UltraWindow
from denso_robot_ui.ui.view_panel import default_styles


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
            start = json.loads(original.read_text(encoding="utf-8"))
            start["VIEW_MODE"] = "3d"  # The robot opacities below are the 3D ones.
            start["PLOTTER_SPEED_UNITS"] = "mm/s"  # The speeds below are set in mm/s, whatever the user saved.
            settings.write_text(json.dumps(start), encoding="utf-8")
            drawing = Path(directory) / "square.svg"
            drawing.write_text('<svg xmlns="http://www.w3.org/2000/svg" width="20mm" height="10mm" '
                               'viewBox="0 0 20 10"><rect width="20" height="10"/></svg>', encoding="utf-8")
            tool = make_test_tool(folder=Path(directory) / "tool")
            start["TOOL_OFFSET_MM"] = [1.0, 2.0, 3.0]  # Old settings: replaced by the tool's tool.json.
            settings.write_text(json.dumps(start), encoding="utf-8")
            with patch.object(config, "SETTINGS_PATH", settings), patch.object(config, "VIEW_MODE", "3d", create=True), \
                    patch.object(config, "PLOTTER_SPEED_UNITS", "mm/s", create=True), \
                    patch.object(config, "TOOL_PATH", str(tool), create=True), patch.object(ToolTab, "AUTOSAVE", True):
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
                    view = window.robot_view
                    view.panel.load(default_styles(), {"corner": "top_right", "collapsed": False, "collapsed_groups": []})  # Start from the defaults, not the saved styles.
                    view.set_joint_centers_visible(False)
                    view.set_tcp_axes_visible(False, 0)
                    view.panel.set_style("robot", opacity=0.25, opacity_2d=0.5)
                    view.panel.set_style("robot_target", opacity=0.7)
                    window.orientation.setCurrentIndex(1)
                    window.self_collision_guard.setChecked(True)
                    view.set_tool_axes_visible(False, 0)
                    view.set_tool_tip_visible(False)
                    view.set_tool_axes_visible(True, 1)
                    view.set_tcp_axes_visible(False, 1)
                    view.set_scale_visible(False)
                    view.set_world_axes_visible(False)
                    view.set_points_visible(False)
                    view.panel.set_style("waypoints", marker="cross", size=9.0, color="#00ff00")
                    view.panel.set_style("travel", width=3.5, opacity=0.4)
                    view.panel.set_group_collapsed("toolpath", True)
                    view.panel.set_collapsed(True)
                    window.plotter.load_file(str(drawing))
                    window.plotter.travel_lift.setValue(7)
                    window.plotter.arc_moves.setChecked(True)  # Not from the local settings.json.
                    window.plotter.free_curves.setChecked(False)
                    window.plotter.speed_limit.setChecked(False)  # Saved off: 280 mm/s is above 20%.
                    window.plotter.draw_speed.setValue(280)
                    window.plotter.travel_speed.setValue(720)
                    window.plotter.plot_acceleration.setValue(2000)
                    window.plotter.place_spins["rz"].setValue(30)
                    window.self_motion.orientation.setCurrentIndex(3)  # Tool Y down.
                    window.self_motion.tilt.setValue(45)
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
                self.assertTrue(saved["SELF_COLLISION_GUARD_ENABLED"])
                items = saved["VIEW_ITEMS"]
                self.assertEqual((items["robot"]["opacity"], items["robot"]["opacity_2d"]), (0.25, 0.5))
                self.assertEqual(items["robot_target"]["opacity"], 0.70)
                for key in ("tcp_axes", "tcp_marker", "tcp_marker_target", "flange_axes_target", "scale_bar",
                            "world_axes", "points", "joint_centers", "flange_axes"):
                    self.assertFalse(items[key]["visible"], key)
                self.assertTrue(items["tcp_axes_target"]["visible"])
                self.assertEqual(items["waypoints"],
                                 {"visible": True, "color": "#00ff00", "opacity": 1.0, "marker": "cross", "size": 9.0}
                                 | {k: v for k, v in items["waypoints"].items() if k == "opacity"})
                self.assertEqual((items["travel"]["width"], items["travel"]["opacity"]), (3.5, 0.4))
                self.assertTrue(saved["VIEW_PANEL"]["collapsed"])
                self.assertIn("toolpath", saved["VIEW_PANEL"]["collapsed_groups"])
                self.assertEqual(saved["PLOTTER_TRAVEL_LIFT_MM"], 7)
                self.assertEqual((saved["PLOTTER_FREE_CURVES"], saved["PLOTTER_ARC_MOVES"]), (False, True))
                self.assertFalse(saved["PLOTTER_LIMIT_SPEED"])
                self.assertEqual(saved["PLOTTER_DRAW_SPEED_MM_S"], 280)
                self.assertEqual(saved["PLOTTER_TRAVEL_SPEED_MM_S"], 720)
                self.assertEqual(saved["PLOTTER_ACCELERATION_MM_S2"], 2000)
                self.assertEqual(saved["PLOTTER_PLACEMENT"]["rz"], 30)
                [entry] = saved["PLOTTER_WORKSPACE"]["objects"]
                self.assertEqual((entry["name"], entry["file"], entry["rotation"]), ("square.svg", str(drawing), 30))
                # The drawing is restored from settings even after the file is gone.
                drawing.unlink()
                self.assertNotIn("CARTESIAN_TARGET_AT_TOOL", saved)  # Follows the Tool tab (2026-12-16).
                # The TCP is the tool's (tool.json); settings.json keeps which tool was loaded.
                self.assertEqual(json.loads((tool / "tool.json").read_text(encoding="utf-8"))["tcp_mm"],
                                 [5.0, -20.0, 75.0])
                self.assertEqual(saved["TOOL_PATH"], str(tool.resolve()))
                self.assertNotIn("TOOL_OFFSET_MM", saved)
                self.assertNotIn("TOOL_BOX_MM", saved)
                self.assertEqual(saved["PATH_TYPE"], "linear")
                self.assertEqual((saved["SELF_MOTION_ORIENTATION"], saved["SELF_MOTION_TILT_LIMIT_DEG"]), (3, 45))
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
app.processEvents()  # The saved drawing loads once the window runs (after_show).
assert restored.ip.text() == '192.0.2.42'
assert restored.port.value() == 5010
assert restored.rate.value() == 7
assert restored.speed.value() == 2.5
assert restored.orientation_text() == "Perpendicular to Ground"
assert restored.self_collision_guard.isChecked()
assert all(item.opts['color'][3] == 0.25 for _, item in restored.robot_view.solid_items)
assert all(item.opts['color'][3] == 0.70 for _, item in restored.robot_view.target_items)
assert not hasattr(restored, "motion")
styles = restored.robot_view.panel.styles
assert not restored.robot_view.view.show_scale
assert not any(item.visible() for item in restored.robot_view.world_axis_items)
assert not any(item.visible() for item in restored.robot_view.tool_tip_items)
assert not restored.robot_view.points_item.visible() and not styles["points"]["visible"]
assert styles["waypoints"]["marker"] == "cross" and styles["waypoints"]["size"] == 9.0
assert styles["travel"]["width"] == 3.5
assert restored.robot_view.panel.state["collapsed"] and not restored.robot_view.panel.scroll.isVisibleTo(restored.robot_view.panel)
assert "toolpath" in restored.robot_view.panel.state["collapsed_groups"]
assert restored.plotter.travel_lift.value() == 7
assert restored.plotter.curve_mode() == "arc"
assert restored.plotter.draw_speed.value() == 280
assert restored.plotter.travel_speed.value() == 720
assert not restored.plotter.travel_at_draw_speed()
assert restored.plotter.plot_acceleration.value() == 2000
assert restored.plotter.place_spins["rz"].value() == 30
assert restored.plotter.drawing is not None and len(restored.plotter.drawing.strokes) == 1
assert restored.plotter.file_label.text().startswith("square.svg: 1 lines, "), restored.plotter.file_label.text()
assert restored.cartesian_at_tool()  # A tool is loaded: its TCP.
assert restored.tool_offset_mm() == [5.0, -20.0, 75.0]
assert restored.path_type.currentData() == 'linear'
assert restored.self_motion.orientation.currentText() == 'Tool Y down' and restored.self_motion.tilt.value() == 45
assert restored.points() == [('Home', [250.0, -10.5, 300.0]), ('B', [200.0, 50.0, 150.0])], restored.points()
assert restored.robot_view.cartesian_offset() is not None
assert not restored.robot_view.tool_axis_items[0].visible() and not restored.robot_view.tool_link_items[0].visible()
assert restored.robot_view.tool_axis_items[1].visible()  # The target's tool axes have their own setting.
assert all(not item.visible() for item in
           restored.robot_view.joint_center_items + restored.robot_view.tcp_axis_items)
"""
                subprocess.run([sys.executable, '-c', script, str(settings)], check=True)
        config.load_settings()


if __name__ == "__main__":
    unittest.main()
