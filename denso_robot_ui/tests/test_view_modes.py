import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import unittest

import numpy as np
from PySide6.QtCore import QPointF, Qt
from PySide6.QtGui import QKeyEvent, QWheelEvent
from PySide6.QtCore import QPoint
from PySide6.QtWidgets import QApplication

from denso_robot_ui.ui.robot_view import TOP_FOV_DEG, TOP_MIN_DISTANCE, RobotView

# A 200 x 100 mm paper outline (closed), centred at X 300, Y 50 mm, on Z 100 mm.
OUTLINE = [[200, 0, 100], [400, 0, 100], [400, 100, 100], [200, 100, 100], [200, 0, 100]]


class ViewModeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.view = RobotView()
        self.view.resize(800, 600)
        self.view.show()
        self.app.processEvents()
        self.gl = self.view.view

    def tearDown(self):
        self.view.close()

    def centre(self):
        c = self.gl.opts["center"]
        return np.array([c.x(), c.y(), c.z()])

    def test_starts_in_3d(self):
        self.assertEqual(self.view.view_mode, "3d")
        self.assertFalse(self.gl.top_down)
        self.assertTrue(self.view.mode_buttons["3d"].isChecked())

    def test_2d_looks_straight_down_at_the_drawing(self):
        self.view.set_plotter_layer("outline", OUTLINE)
        self.view.mode_buttons["2d"].click()
        self.assertEqual(self.view.view_mode, "2d")
        self.assertTrue(self.gl.top_down)
        self.assertAlmostEqual(self.gl.opts["elevation"], 90.0)
        self.assertAlmostEqual(self.gl.opts["fov"], TOP_FOV_DEG)
        np.testing.assert_allclose(self.centre(), [0.3, 0.05, 0.1], atol=1e-9)

    def test_2d_without_drawing_shows_the_work_area(self):
        self.view.set_view_mode("2d")
        self.assertAlmostEqual(self.gl.opts["elevation"], 90.0)
        np.testing.assert_allclose(self.centre()[:2], [0.3, 0.0], atol=1e-9)

    def test_first_drawing_in_2d_is_fitted(self):
        self.view.set_view_mode("2d")
        self.view.set_plotter_layer("outline", OUTLINE)
        np.testing.assert_allclose(self.centre(), [0.3, 0.05, 0.1], atol=1e-9)
        # Moving the paper afterwards (placement drag) keeps the camera where the user put it.
        self.view.set_plotter_layer("outline", [[x + 50, y, z] for x, y, z in OUTLINE])
        np.testing.assert_allclose(self.centre(), [0.3, 0.05, 0.1], atol=1e-9)

    def test_wheel_zooms_towards_the_cursor(self):
        self.view.set_plotter_layer("outline", OUTLINE)
        self.view.set_view_mode("2d")
        x, y = 600, 150  # Away from the centre.
        under = self.gl.plane_hit(x, y)
        distance = self.gl.opts["distance"]
        event = QWheelEvent(QPointF(x, y), QPointF(x, y), QPoint(0, 0), QPoint(0, 240), Qt.NoButton,
                            Qt.NoModifier, Qt.NoScrollPhase, False)
        self.gl.wheelEvent(event)
        self.assertLess(self.gl.opts["distance"], distance)
        np.testing.assert_allclose(self.gl.plane_hit(x, y), under, atol=1e-4)  # 0.1 mm: Qt matrices are float32.
        self.assertAlmostEqual(self.gl.opts["elevation"], 90.0)

    def test_zoom_stops_close_to_the_paper(self):
        self.view.set_view_mode("2d")
        for _ in range(50):
            self.gl.zoom_at(400, 300, 0.5)
        self.assertAlmostEqual(self.gl.opts["distance"], TOP_MIN_DISTANCE)

    def test_arrow_keys_do_not_orbit_in_2d(self):
        self.view.set_view_mode("2d")
        self.gl.keyPressEvent(QKeyEvent(QKeyEvent.KeyPress, Qt.Key_Left, Qt.NoModifier))
        self.gl.evalKeyState()
        self.assertAlmostEqual(self.gl.opts["azimuth"], 180.0)

    def test_3d_resets_the_camera(self):
        self.view.set_view_mode("2d")
        self.gl.zoom_at(400, 300, 0.5)
        self.view.mode_buttons["3d"].click()
        self.assertEqual(self.view.view_mode, "3d")
        self.assertFalse(self.gl.top_down)
        self.assertAlmostEqual(self.gl.opts["elevation"], 22.0)
        self.assertAlmostEqual(self.gl.opts["fov"], 60.0)
        self.assertAlmostEqual(self.gl.opts["distance"], 0.9)

    def test_unknown_saved_mode_falls_back_to_3d(self):
        self.view.set_view_mode("top")
        self.assertEqual(self.view.view_mode, "3d")


if __name__ == "__main__":
    unittest.main()
