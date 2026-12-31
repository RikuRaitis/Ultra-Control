"""Workspace: several drawings and texts placed and plotted together (plotter/workspace.py,
ui/workspace_box.py; user, 2026-12-29)."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from PySide6.QtCore import QEvent, Qt
from PySide6.QtGui import QKeyEvent
from PySide6.QtTest import QTest

from denso_robot_ui.plotter.drawing import DrawingError, parse_drawing
from denso_robot_ui.plotter.track import build_track, order_strokes
from denso_robot_ui.plotter.workspace import (WorkObject, combine, object_at, workspace_from_dict,
                                              workspace_to_dict)
from denso_robot_ui.tests import test_plotter  # The module, not its TestCase: no second collection.
from denso_robot_ui.tests.test_plotter import SQUARE_SVG, FakeMouse


# A 20 mm square and a circle of radius 5 mm (an arc in the drawing's own segments).
SHAPES_SVG = (b'<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="20mm" viewBox="0 0 40 20">'
              b'<path d="M0 0 H20 V20 H0 Z" fill="none" stroke="black"/>'
              b'<circle cx="32" cy="10" r="5" fill="none" stroke="black"/></svg>')


def _object(data=SHAPES_SVG, name="shapes.svg", **placement):
    drawing = parse_drawing(name if name.endswith(".svg") else "Text.svg", data)
    return WorkObject(name, data, drawing, **placement)


class WorkspaceModelTests(unittest.TestCase):
    def test_placement_moves_turns_and_scales_exactly(self):
        obj = _object(x=100.0, y=-50.0, rotation=90.0, scale=2.0)
        drawing = combine([obj])
        center = obj.drawing.center
        for own, placed in zip(obj.drawing.strokes, drawing.strokes):
            offset = (own - center) * 2.0
            expected = np.column_stack([-offset[:, 1], offset[:, 0]]) + (100.0, -50.0)  # 90° counterclockwise.
            np.testing.assert_allclose(placed, expected, atol=1e-9)
        np.testing.assert_allclose(obj.to_object(obj.to_workspace(obj.drawing.strokes[0])), obj.drawing.strokes[0],
                                   atol=1e-9)

    def test_arcs_stay_arcs(self):
        obj = _object(x=10.0, y=20.0, rotation=33.0, scale=1.5)
        own = [piece for path in obj.drawing.paths for piece in path]
        placed = [piece for path in combine([obj]).paths for piece in path]
        self.assertEqual([p.kind for p in own], [p.kind for p in placed])
        arcs = [p.points for p in placed if p.kind == "arc"]
        self.assertTrue(arcs)
        points = np.vstack(arcs)
        centre = points.mean(axis=0)
        np.testing.assert_allclose(np.linalg.norm(points - centre, axis=1), 7.5, atol=0.01)  # r 5 mm × 1.5.

    def test_many_curves_measure_the_drawing_once(self):
        """2026-12-31: the centre was worked out from all points again for every piece placed, so
        a drawing of 17 000 curves froze the app for minutes."""
        curves = " ".join(f"C {i} 5 {i + 1} -5 {i + 1} 0" for i in range(300))
        data = (f'<svg xmlns="http://www.w3.org/2000/svg" width="300mm" height="20mm" viewBox="0 -10 300 20">'
                f'<path d="M 0 0 {curves}"/></svg>').encode()
        obj = _object(data, "curves.svg", x=5.0)
        self.assertEqual(len(obj.drawing.paths[0]), 300)
        real, sizes = np.vstack, []
        with patch("denso_robot_ui.plotter.drawing.np.vstack", side_effect=lambda a: sizes.append(len(a)) or real(a)):
            combine([obj])
        self.assertLessEqual(len(sizes), 1)

    def test_cubic_length_matches_svgelements(self):
        import svgelements as se
        from denso_robot_ui.plotter.drawing import MM_PER_PX, _length_mm
        for points in ((0, 0, 10, 40, 60, -40, 80, 5), (0, 0, 1, 0, 2, 0, 3, 0), (0, 0, 90, 80, -60, 80, 30, 0)):
            curve = se.CubicBezier(*[complex(*points[i:i + 2]) for i in range(0, 8, 2)])
            self.assertAlmostEqual(_length_mm(curve, se), curve.length(error=1e-6) * MM_PER_PX, delta=0.02)

    def test_groups_and_plot_order(self):
        """Objects are drawn one after another in list order, also where their lines lie mixed."""
        left, right = _object(SQUARE_SVG, "a.svg", x=0.0), _object(SQUARE_SVG, "b.svg", x=15.0)
        drawing = combine([left, right])
        self.assertEqual(drawing.stroke_groups, [0] * len(left.drawing.strokes) + [1] * len(right.drawing.strokes))
        self.assertEqual(len(drawing.path_groups), len(drawing.paths))
        strokes = [np.array([[0.0, 0.0], [1.0, 0.0]]), np.array([[2.0, 0.0], [3.0, 0.0]]),
                   np.array([[4.0, 0.0], [5.0, 0.0]]), np.array([[6.0, 0.0], [7.0, 0.0]])]
        ordered = order_strokes(strokes, groups=[1, 0, 1, 0])
        self.assertEqual([s[:, 0].min() for s in ordered], [2.0, 6.0, 4.0, 0.0])  # Object 0, then object 1 (either way round).
        self.assertEqual([s[0, 0] for s in order_strokes(strokes)], [0.0, 2.0, 4.0, 6.0])
        lines = [np.column_stack([s, np.zeros(2)]) for s in strokes]
        track = build_track(lines, [0, 0, 1], 10.0, 5.0, groups=[1, 0, 1, 0])
        lowest = [track.points[track.stroke == n][:, 0].min() for n in range(1, 5)]
        self.assertEqual([round(x) for x in lowest], [2, 6, 4, 0])  # Which line each stroke of the track is.

    def test_hit_test_prefers_the_smaller_object(self):
        big, small = _object(SQUARE_SVG, "big.svg", scale=10.0), _object(SQUARE_SVG, "small.svg", scale=0.5)
        self.assertIs(object_at([big, small], (300.0, 0.0)), small)
        self.assertIs(object_at([big, small], (300.0 + 4 * big.size[0], 0.0)), big)
        self.assertIsNone(object_at([big, small], (900.0, 0.0)))

    def test_file_round_trip(self):
        text = {"line_spacing": 1.0, "paragraphs": []}
        objects = [_object(x=1.0, y=2.0, rotation=3.0, scale=0.5), _object(SQUARE_SVG, "Text: Hi", kind="text",
                                                                           text=text, x=-4.0)]
        saved = json.loads(json.dumps(workspace_to_dict(objects, objects[1], {"z": 2.0, "rx": 0.0, "ry": 1.0}, 10**6)))
        restored, selected, paper, problems = workspace_from_dict(saved)
        self.assertEqual(problems, [])
        self.assertIs(selected, restored[1])
        self.assertEqual(paper, {"z": 2.0, "rx": 0.0, "ry": 1.0})
        for before, after in zip(objects, restored):
            self.assertEqual((after.name, after.kind, after.text, after.data, after.placement()),
                             (before.name, before.kind, before.text, before.data, before.placement()))

    def test_large_files_by_path_and_missing_ones_left_out(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "big.svg"
            path.write_bytes(SHAPES_SVG)
            obj = _object(file_path=str(path))
            saved = workspace_to_dict([obj, _object(SQUARE_SVG, "square.svg")], None, {"z": 0.0}, max_bytes=10)
            self.assertEqual(saved["objects"][0]["file"], str(path))
            self.assertNotIn("content", saved["objects"][0])
            self.assertIn("content", saved["objects"][1])  # No file to point to: copied whatever its size.
            self.assertNotIn("file", saved["objects"][1])
            restored, selected, _, problems = workspace_from_dict(saved)
            self.assertEqual(restored[0].data, SHAPES_SVG)
            self.assertEqual(restored[0].file_path, str(path))
            self.assertIs(selected, restored[0])
        restored, _, _, problems = workspace_from_dict(saved)  # The file is gone now.
        self.assertEqual([o.name for o in restored], ["square.svg"])
        self.assertEqual(len(problems), 1)
        with self.assertRaises(DrawingError):
            workspace_from_dict({"objects": []})


class WorkspaceTabTests(unittest.TestCase):
    setUpClass = classmethod(test_plotter.PlotterTabTests.setUpClass.__func__)
    setUp = test_plotter.PlotterTabTests.setUp
    tearDown = test_plotter.PlotterTabTests.tearDown
    wait_for = test_plotter.PlotterTabTests.wait_for

    def add_two(self):
        plotter = self.plotter
        first = plotter.add_file(str(self.svg))
        shapes = Path(self.directory.name) / "shapes.svg"
        shapes.write_bytes(SHAPES_SVG)
        second = plotter.add_file(str(shapes))
        return first, second

    def look_down_at(self, obj):
        """The camera straight above `obj`; the view's centre pixel is its centre."""
        gl_view = self.window.robot_view.view
        self.window.show()
        QTest.qWait(50)
        gl_view.opts.update(elevation=90, azimuth=0, distance=0.8)
        z = self.plotter.frame().z / 1000.0
        gl_view.opts["center"].setX(obj.x / 1000.0); gl_view.opts["center"].setY(obj.y / 1000.0)
        gl_view.opts["center"].setZ(z)
        return gl_view.width() / 2, gl_view.height() / 2

    def test_objects_placed_separately_and_plotted_in_order(self):
        plotter = self.plotter
        first, second = self.add_two()
        self.assertEqual(plotter.objects, [first, second])
        self.assertIs(plotter.selected, second)
        self.assertGreater(abs(second.y - first.y), 20)  # Added beside the first one.
        plotter.place_spins["rz"].setValue(45.0)
        plotter.scale.setValue(50.0)
        self.assertEqual((second.rotation, second.scale, first.rotation, first.scale), (45.0, 0.5, 0.0, 1.0))
        plotter.select_object(first)
        self.assertEqual(plotter.place_spins["rz"].value(), 0.0)
        self.assertEqual(plotter.drawing.name, "Workspace (2 objects)")
        plotter.move_object(1)
        self.assertEqual(plotter.objects, [second, first])
        self.assertEqual(plotter.object_list.count(), 2)
        self.assertTrue(plotter.object_list.item(0).text().startswith("1. shapes.svg"))

    def test_select_move_delete_and_undo_in_the_view(self):
        plotter = self.plotter
        first, second = self.add_two()
        cx, cy = self.look_down_at(first)
        self.window.handle_view_click(FakeMouse(cx, cy))
        self.assertIs(plotter.selected, first)
        before = (second.x, second.y)
        self.assertTrue(plotter.handle_view_mouse("press", FakeMouse(cx, cy)))
        plotter.handle_view_mouse("move", FakeMouse(cx + 40, cy))
        plotter.handle_view_mouse("release", FakeMouse(cx + 40, cy))
        self.assertGreater(math.hypot(first.x - 300, first.y), 5)  # Moved,
        self.assertEqual((second.x, second.y), before)  # the other one not.
        self.window.handle_view_click(FakeMouse(5, 5))  # Empty space: nothing selected.
        self.assertIsNone(plotter.selected)
        self.assertFalse(plotter.scale.isEnabled())
        plotter.select_object(first)
        view = self.window.robot_view.view
        view.keyPressEvent(QKeyEvent(QEvent.KeyPress, Qt.Key_Delete, Qt.NoModifier))
        self.assertEqual(plotter.objects, [second])
        view.keyPressEvent(QKeyEvent(QEvent.KeyPress, Qt.Key_Z, Qt.ControlModifier))
        self.assertEqual(plotter.objects, [first, second])
        self.assertIs(plotter.selected, first)
        view.keyPressEvent(QKeyEvent(QEvent.KeyPress, Qt.Key_Escape, Qt.NoModifier))
        self.assertIsNone(plotter.selected)

    def test_not_while_simulating(self):
        plotter = self.plotter
        first, second = self.add_two()
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=120)
        self.assertIsNotNone(plotter.solution, plotter.track_status.text())
        plotter.start_simulation()
        self.assertIsNotNone(plotter.sim)
        self.assertFalse(plotter.remove_object(first))
        self.window.handle_view_key(QKeyEvent(QEvent.KeyPress, Qt.Key_Delete, Qt.NoModifier))
        self.assertEqual(plotter.objects, [first, second])
        plotter.stop_simulation()

    def test_generate_and_simulate_two_drawings_and_a_text(self):
        plotter, text_tab = self.plotter, self.window.text_tab
        first, second = self.add_two()
        text_tab.editor.clear()  # The editor restores the saved text.
        text_tab.editor.setFocus()
        text_tab.editor.insertPlainText("Hi")
        text_tab.send_button.click()
        self.assertEqual([o.kind for o in plotter.objects], ["drawing", "drawing", "text"])
        text = plotter.objects[2]
        self.assertTrue(text.name.startswith("Text: Hi"))
        plotter.sim_rate = 50.0
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=180)
        self.assertIsNotNone(plotter.solution, plotter.track_status.text())
        down = plotter.track.points[plotter.track.down]
        # Objects in list order: the pen starts on the first object and ends on the text.
        self.assertTrue(first.contains(down[0, :2]))
        self.assertTrue(text.contains(down[-1, :2]))
        plotter.start_simulation()
        self.wait_for(lambda: plotter.sim is None, timeout=120)
        # Edit text: the object changes, its place stays.
        place = (text.x, text.y)
        plotter.select_object(text)
        plotter.edit_text_button.click()
        self.assertIs(text_tab.editing, text)
        text_tab.editor.insertPlainText("!")
        text_tab.update_button.click()
        self.assertEqual(len(plotter.objects), 3)
        self.assertTrue(text.name.startswith("Text: Hi!"))
        self.assertEqual((text.x, text.y), place)

    def test_saved_in_settings_and_in_a_file(self):
        plotter = self.plotter
        first, second = self.add_two()
        second.rotation = 30.0
        saved = plotter.settings()
        self.assertIsNone(saved["PLOTTER_DRAWING"])
        workspace = saved["PLOTTER_WORKSPACE"]
        self.assertEqual([o["name"] for o in workspace["objects"]], ["square.svg", "shapes.svg"])
        path = Path(self.directory.name) / "plot.workspace.json"
        self.assertTrue(plotter.save_workspace(str(path)))
        plotter.remove_object(first)
        plotter.plot_at_height(12.0)
        self.assertTrue(plotter.open_workspace(str(path)))
        self.assertEqual([o.name for o in plotter.objects], ["square.svg", "shapes.svg"])
        self.assertEqual(plotter.objects[1].rotation, 30.0)
        self.assertEqual(plotter.frame().z, 50.0)  # The surface from the file.
        self.assertFalse(plotter.undo_remove())  # Opening a workspace clears the undo list.

    def test_older_settings_become_one_object(self):
        """Settings from before the workspace (PLOTTER_DRAWING) restore as a workspace of one."""
        from unittest.mock import patch
        from denso_robot_ui import config
        stored = {"name": "square.svg", "encoding": "utf-8", "text": SQUARE_SVG.decode()}
        self.window.close()
        with patch.object(config, "PLOTTER_WORKSPACE", None, create=True), \
                patch.object(config, "PLOTTER_DRAWING", stored, create=True), \
                patch.object(config, "PLOTTER_PLACEMENT", {"x": 250, "y": 10, "z": 5, "rz": 30, "scale": 2.0},
                             create=True):
            from denso_robot_ui.robot.mock_client import MockRobotClient
            from denso_robot_ui.ui.ultra_window import UltraWindow
            self.window = UltraWindow(MockRobotClient(), mock=True)
            self.plotter = self.window.plotter
            self.plotter.restore_saved()
        [obj] = self.plotter.objects
        self.assertEqual((obj.name, obj.x, obj.y, obj.rotation, obj.scale), ("square.svg", 250.0, 10.0, 30.0, 2.0))


if __name__ == "__main__":
    unittest.main()
