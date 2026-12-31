import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import unittest

import numpy as np
from PySide6.QtCore import QPointF, Qt
from PySide6.QtGui import QKeyEvent, QWheelEvent
from PySide6.QtCore import QPoint
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QLabel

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

    def test_help_button_lists_the_controls_until_closed(self):
        self.assertFalse(self.view.help.isVisible())
        self.view.help_button.click()
        self.assertTrue(self.view.help.isVisible())
        texts = {label.text() for label in self.view.help.findChildren(QLabel)}
        for control in ("Left-drag", "Arrow keys", "Ctrl + right-drag", "Shift + wheel"):
            self.assertIn(control, texts)
        self.assertEqual(self.view.view_mode, "3d")  # Not one of the mode buttons.
        QTest.keyClick(self.view.help, Qt.Key_Escape)
        self.assertFalse(self.view.help.isVisible())

    def test_xray_button_hides_the_lines_behind_the_robot_when_off(self):
        """2026-12-16: on (default) the lines show through the robot (no depth test); off they
        are depth-tested, lifted XRAY_OFF_LIFT_M off the paper; the 3D / 2D mode is unchanged."""
        from OpenGL.GL import GL_DEPTH_TEST
        from denso_robot_ui.ui.robot_view import XRAY_OFF_LIFT_M

        def depth_tested(item):
            return item._GLGraphicsItem__glOpts[GL_DEPTH_TEST]

        def lift(item):
            return item.transform().column(3).z()
        outline, path = self.view.plotter_items["outline"], self.view.points_path_item
        self.assertTrue(self.view.xray)
        self.assertTrue(self.view.xray_button.isChecked())
        self.assertFalse(depth_tested(outline))
        self.view.xray_button.click()
        self.assertFalse(self.view.xray)
        for item in (outline, path, *self.view.plotter_items["drawing"].items.values()):
            self.assertTrue(depth_tested(item))
            self.assertAlmostEqual(lift(item), XRAY_OFF_LIFT_M)
        self.assertTrue(depth_tested(self.view.surface_line_item))
        self.assertTrue(depth_tested(self.view.surface_fill_item))
        self.assertIn("X-ray off", self.view.xray_button.toolTip())
        self.assertEqual(self.view.view_mode, "3d")  # Not one of the mode buttons.
        self.view.set_xray(True)
        self.assertTrue(self.view.xray_button.isChecked())
        self.assertFalse(depth_tested(outline))
        self.assertAlmostEqual(lift(outline), 0.0)
        for item in (self.view.surface_line_item, self.view.surface_fill_item, self.view.selected_fill_item):
            self.assertFalse(depth_tested(item))

    def test_markers_and_names_behind_the_robot_follow_xray(self):
        view = self.view.view
        eye, centre = np.array(view.cameraPosition()), np.array(view.opts["center"].toTuple())
        near, far = eye + 0.3 * (centre - eye), eye + 1.2 * (centre - eye)
        pixels = np.ones((50, 60), np.float32)
        view.robot_depth = pixels
        self.view.set_xray(False)
        self.assertEqual(view.behind_robot([near, far]).tolist(), [False, False])  # No robot there.
        matrix = np.array((view.projectionMatrix((0, 0, view.width(), view.height()), (0, 0, view.width(), view.height()))
                           * view.viewMatrix()).data()).reshape(4, 4).T
        clip = matrix @ [*centre, 1.0]
        pixels[:] = (clip[2] / clip[3] + 1.0) / 2.0  # The robot at the view's centre depth.
        self.assertEqual(view.behind_robot([near, far, centre]).tolist(), [False, True, False])
        self.view.set_xray(True)
        self.assertFalse(view.behind_robot([near, far]).any())
        self.assertFalse(any(layer.behind for layer in self.view.joint_center_items))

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

    def drag(self, button, start, end, modifiers=Qt.NoModifier):
        from PySide6.QtGui import QMouseEvent
        for kind, at, buttons in ((QMouseEvent.MouseButtonPress, start, button), (QMouseEvent.MouseMove, end, button),
                                  (QMouseEvent.MouseButtonRelease, end, Qt.NoButton)):
            event = QMouseEvent(kind, QPointF(*at), QPointF(*at), button, buttons, modifiers)
            {QMouseEvent.MouseButtonPress: self.gl.mousePressEvent, QMouseEvent.MouseMove: self.gl.mouseMoveEvent,
             QMouseEvent.MouseButtonRelease: self.gl.mouseReleaseEvent}[kind](event)

    def test_2d_fit_lines_up_with_the_drawing(self):
        # The drawing turned 90 degrees: its own X (first outline side) runs along robot +Y.
        turned = [[300 - (y - 50), 50 + (x - 300), z] for x, y, z in OUTLINE]
        self.view.set_plotter_layer("outline", turned)
        self.view.set_view_mode("2d")
        centre = self.centre()
        right = self.gl.plane_hit(500, 300) - centre  # Screen right, from the view centre.
        np.testing.assert_allclose(right[:2] / np.linalg.norm(right[:2]), [0.0, 1.0], atol=1e-3)
        np.testing.assert_allclose(centre, [0.3, 0.05, 0.1], atol=1e-9)
        self.assertAlmostEqual(self.gl.x_arrow_angle(), -90.0, places=3)  # Robot X points down the screen.

    def test_right_drag_turns_around_the_pressed_point(self):
        self.view.set_plotter_layer("outline", OUTLINE)
        self.view.set_view_mode("2d")
        azimuth, pivot = self.gl.opts["azimuth"], self.gl.plane_hit(500, 200)
        self.drag(Qt.RightButton, (500, 200), (550, 260))
        self.assertAlmostEqual(self.gl.opts["azimuth"], azimuth + 50 * 0.4)
        np.testing.assert_allclose(self.gl.plane_hit(500, 200), pivot, atol=1e-4)  # The pressed point stays put.
        self.assertAlmostEqual(self.gl.opts["elevation"], 90.0)

    def test_ctrl_right_drag_snaps_from_the_fitted_angle(self):
        self.view.set_plotter_layer("outline", OUTLINE)
        self.view.set_view_mode("2d")
        base = self.gl.opts["azimuth"]
        self.drag(Qt.RightButton, (400, 300), (455, 300), Qt.ControlModifier)  # 22 degrees -> 15.
        self.assertAlmostEqual(self.gl.opts["azimuth"], base + 15.0)

    def test_left_drag_still_pans(self):
        self.view.set_view_mode("2d")
        azimuth, grabbed = self.gl.opts["azimuth"], self.gl.plane_hit(300, 300)
        self.drag(Qt.LeftButton, (300, 300), (360, 340))
        self.assertAlmostEqual(self.gl.opts["azimuth"], azimuth)
        np.testing.assert_allclose(self.gl.plane_hit(360, 340), grabbed, atol=1e-4)

    def test_compass_click_refits(self):
        self.view.set_plotter_layer("outline", OUTLINE)
        self.view.set_view_mode("2d")
        fitted = (self.gl.opts["azimuth"], self.gl.opts["distance"], *self.centre())
        self.drag(Qt.RightButton, (500, 200), (600, 200))
        self.gl.zoom_at(300, 300, 0.5)
        centre = self.gl.compass_rect().center()  # Under the 3D / 2D switch, top right (since 2026-12-12).
        self.drag(Qt.LeftButton, (centre.x(), centre.y()), (centre.x(), centre.y()))
        np.testing.assert_allclose((self.gl.opts["azimuth"], self.gl.opts["distance"], *self.centre()), fitted,
                                   atol=1e-9)

    def test_unknown_saved_mode_falls_back_to_3d(self):
        self.view.set_view_mode("top")
        self.assertEqual(self.view.view_mode, "3d")


if __name__ == "__main__":
    unittest.main()
