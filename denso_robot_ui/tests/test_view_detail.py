"""Settings tab: full-detail robot model in the 3D view (VIEW_FULL_DETAIL_ROBOT)."""
import os
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from denso_robot_ui import config
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.ui.ultra_window import UltraWindow


def faces(items):
    return sum(len(item.opts["meshdata"].faces()) for _, item in items)


class FullDetailTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def make_window(self, full):
        with patch.object(config, "VIEW_FULL_DETAIL_ROBOT", full, create=True):
            window = UltraWindow(MockRobotClient(), mock=True)
        self.addCleanup(self.close, window)
        return window

    def close(self, window):
        window.close()
        deadline = time.monotonic() + 5
        while window.thread.isRunning() and time.monotonic() < deadline:
            QTest.qWait(10)

    def test_checkbox_switches_the_robot_meshes_and_is_saved(self):
        window = self.make_window(False)
        view, model = window.robot_view, window.robot_view.model
        simplified = sum(len(v.faces) for v in model.simplified_visuals)
        full = sum(len(v.faces) for v in model.visuals)
        self.assertLess(simplified, full)
        self.assertEqual(faces(view.solid_items), simplified)
        window.full_detail_robot.setChecked(True)
        self.assertEqual((faces(view.solid_items), faces(view.target_items)), (full, full))
        with patch.object(config, "save_settings") as save:
            window.save_settings()
        self.assertTrue(save.call_args.kwargs["VIEW_FULL_DETAIL_ROBOT"])
        window.full_detail_robot.setChecked(False)
        self.assertEqual(faces(view.target_items), simplified)

    def test_saved_setting_is_used_at_start(self):
        window = self.make_window(True)
        self.assertTrue(window.full_detail_robot.isChecked())
        self.assertEqual(faces(window.robot_view.solid_items),
                         sum(len(v.faces) for v in window.robot_view.model.visuals))


if __name__ == "__main__":
    unittest.main()
