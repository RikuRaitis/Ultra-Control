import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import dataclasses
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

import ezdxf
import numpy as np
from PySide6.QtCore import QPointF, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QCheckBox, QLabel, QScrollArea, QToolButton, QWidget

from denso_robot_ui import config
from denso_robot_ui.plotter.drawing import DrawingError, load_drawing, parse_dxf, parse_svg
from denso_robot_ui.plotter.track import Placement, build_track, order_strokes, place, robot_moves, simplify
from denso_robot_ui.plotter.solve import J5_MIN_DEG, TrackSolution, pen_angle_deg
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.ui.plotter_tab import TrackBuilder, TrackWorker
from denso_robot_ui.ui.ultra_window import UltraWindow
from denso_robot_ui.ui.view_panel import default_styles

SQUARE_SVG = b"""<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="20mm" viewBox="0 0 80 40">
  <g transform="translate(20,10)"><rect x="0" y="0" width="40" height="20"/></g>
  <text x="0" y="0">ignored</text>
</svg>"""


def set_curve_mode(plotter, mode):
    """Tick the Move types for a toolpath mode: "spline", "arc" or "line"."""
    plotter.free_curves.setChecked(mode == "spline")
    plotter.arc_moves.setChecked(mode in ("spline", "arc"))


def dxf_bytes(doc):
    stream = io.StringIO()
    doc.write(stream)
    return stream.getvalue().encode()


class DrawingTests(unittest.TestCase):
    def test_svg_units_transforms_and_y_flip(self):
        strokes, skipped = parse_svg(SQUARE_SVG)
        self.assertEqual(skipped, {"text": 1})
        self.assertEqual(len(strokes), 1)
        # viewBox 80 units = 40 mm; translate(20,10) user units; SVG Y is flipped.
        np.testing.assert_allclose(strokes[0].min(axis=0), [10.0, -15.0], atol=1e-4)
        np.testing.assert_allclose(strokes[0].max(axis=0), [30.0, -5.0], atol=1e-4)

    def test_svg_path_commands_and_compact_arc_flags(self):
        svg = (b'<svg xmlns="http://www.w3.org/2000/svg" width="96px" height="96px" viewBox="0 0 96 96">'
               b'<path d="M0 0a5 5 0 1010 0M20 0h10v10H20zM40 0q5 10 10 0t10 0"/></svg>')
        strokes, _ = parse_svg(svg)
        self.assertEqual(len(strokes), 3)
        scale = 25.4 / 96
        arc = strokes[0] / scale
        np.testing.assert_allclose(np.linalg.norm(arc - [5.0, 0.0], axis=1), 5.0, atol=1e-6)
        np.testing.assert_allclose(arc[-1], [10.0, 0.0], atol=1e-9)
        square = strokes[1] / scale
        np.testing.assert_allclose(square[[0, 1, 2, 3, 4]], [[20, 0], [30, 0], [30, -10], [20, -10], [20, 0]])
        # T reflects the Q control point: the second hump bends the other way.
        wave = strokes[2] / scale
        self.assertGreater(wave[:, 1].max(), 4.0)
        self.assertLess(wave[:, 1].min(), -4.0)

    def test_dxf_entities_blocks_layers_and_units(self):
        doc = ezdxf.new()
        doc.header["$INSUNITS"] = 5  # Centimetres.
        msp = doc.modelspace()
        msp.add_line((0, 0), (10, 0))
        # Bulge 1 = counter-clockwise half circle from (0,0) to (2,0) cm: below the chord.
        msp.add_lwpolyline([(0, 0, 0, 0, 1), (2, 0)], format="xyseb")
        msp.add_circle((5, 5), 1)
        msp.add_arc((0, 0), 2, 0, 90)
        msp.add_text("ignored")
        block = doc.blocks.new("MARK")
        block.add_line((0, 0), (1, 0))
        msp.add_blockref("MARK", (20, 0), dxfattribs={"rotation": 90})
        doc.layers.add("HIDDEN").off()
        msp.add_line((0, 50), (1, 50), dxfattribs={"layer": "HIDDEN"})
        strokes, skipped = parse_dxf(dxf_bytes(doc))
        self.assertEqual(skipped, {"TEXT": 1, "hidden layer": 1})
        self.assertEqual(len(strokes), 5)
        np.testing.assert_allclose(strokes[0], [[0, 0], [100, 0]])  # cm -> mm
        half = strokes[1]
        np.testing.assert_allclose(np.linalg.norm(half - [10.0, 0.0], axis=1), 10.0, atol=0.05)
        self.assertLess(half[:, 1].min(), -9.9)
        np.testing.assert_allclose(np.linalg.norm(strokes[2] - [50.0, 50.0], axis=1), 10.0, atol=0.05)
        arc = strokes[3]
        np.testing.assert_allclose(arc[0], [20, 0], atol=1e-6)
        np.testing.assert_allclose(arc[-1], [0, 20], atol=1e-6)
        # The block's line, rotated 90° and inserted at (20, 0) cm.
        np.testing.assert_allclose(strokes[4], [[200, 0], [200, 10]], atol=1e-6)

    def test_binary_dxf_and_sample_files(self):
        testdata = Path(__file__).resolve().parents[2] / "testdata"
        binary = testdata / "ezdxf" / "bin_dxf_r12.dxf"
        self.assertTrue(binary.read_bytes().startswith(b"AutoCAD Binary DXF"))
        drawing = load_drawing(binary)
        self.assertEqual(len(drawing.strokes), 1)  # Three lines meeting end to end: joined.
        self.assertEqual(len(drawing.paths), 1)  # Exact free-curve segments too.
        with self.assertRaisesRegex(DrawingError, "No lines"):  # Binary, read, but only a TEXT.
            load_drawing(testdata / "ezdxf" / "bin_dxf_r2000.dxf")
        # Every sample with lines loads (from ezdxf, MIT, and an involute gear, CC0). Lines
        # meeting end to end are one line: the gear's 410 entities are its outline and bore.
        for name, strokes in (("ezdxf/forms.dxf", 40), ("ezdxf/usa.dxf", 56), ("ezdxf/POLI-ALL210_12.DXF", 30),
                              ("ezdxf/6_closed_loop_with_arcs.dxf", 1), ("ezdxf/AC1003_LINE_Example.dxf", 2),
                              ("involute-gear-20-teeth.dxf", 2)):
            self.assertEqual(len(load_drawing(testdata / name).strokes), strokes, name)

    def test_load_errors(self):
        with tempfile.TemporaryDirectory() as directory:
            for name, data in (("a.txt", b"x"), ("b.svg", b"<html/>"), ("c.svg", b"<svg"),
                               ("d.dxf", b"AutoCAD Binary DXF\r\n\x1a\x00rest"),
                               ("e.svg", b'<svg xmlns="http://www.w3.org/2000/svg"><text>x</text></svg>')):
                path = Path(directory) / name
                path.write_bytes(data)
                with self.assertRaises(DrawingError, msg=name):
                    load_drawing(path)


class TrackTests(unittest.TestCase):
    def test_place_rotates_scales_and_centres(self):
        strokes = [np.array([[0.0, 0.0], [10.0, 0.0]])]
        placement = Placement(x=300, y=10, z=40, rz=90, scale=2.0)
        placed = place(strokes, np.array([5.0, 0.0]), placement)[0]
        np.testing.assert_allclose(placed, [[300, 0, 40], [300, 20, 40]], atol=1e-9)
        tilted = Placement(rx=90)
        np.testing.assert_allclose(tilted.normal(), [0, -1, 0], atol=1e-12)

    def test_track_lifts_and_order(self):
        first = np.array([[0, 0, 0], [10, 0, 0]], dtype=float)
        second = np.array([[30, 0, 0], [11, 0, 0]], dtype=float)  # Nearer by its end: reversed.
        self.assertTrue(np.allclose(order_strokes([first, second])[1][0], [11, 0, 0]))
        track = build_track([first, second], [0, 0, 1], start_lift_mm=30, travel_lift_mm=5)
        np.testing.assert_allclose(track.points[0], [0, 0, 30])
        np.testing.assert_allclose(track.points[-1], [30, 0, 30])
        self.assertFalse(track.down[0])
        self.assertEqual(track.stroke_count, 2)
        np.testing.assert_allclose(track.draw_length_mm, 29.0)
        drawn = track.points[1:][track.down[1:]]
        np.testing.assert_allclose(drawn[:, 2], 0.0)
        travel_heights = track.points[~track.down][:, 2]
        self.assertIn(5.0, np.round(travel_heights, 6))
        self.assertLessEqual(np.linalg.norm(np.diff(track.points, axis=0), axis=1).max(), 10.0 + 1e-9)

    def test_simplify_keeps_corners_within_tolerance(self):
        angles = np.linspace(0, np.pi / 2, 200)
        arc = np.column_stack((50 * np.cos(angles), 50 * np.sin(angles), np.zeros(200)))
        simple = simplify(arc, 0.1)
        self.assertLess(len(simple), 30)
        np.testing.assert_allclose(simple[[0, -1]], arc[[0, -1]])
        line = np.array([[0, 0, 0], [1, 0, 0], [2, 0, 0], [2, 1, 0]], dtype=float)
        np.testing.assert_allclose(simplify(line, 0.1), [[0, 0, 0], [2, 0, 0], [2, 1, 0]])

    def test_robot_moves_are_joint_to_start_then_linear_between_keys(self):
        first = np.array([[0, 0, 0], [10, 0, 0], [10, 5, 0]], dtype=float)
        second = np.array([[30, 0, 0], [40, 0, 0]], dtype=float)
        track = build_track([first, second], [0, 0, 1], start_lift_mm=30, travel_lift_mm=5)
        count = len(track.points)
        joints = np.zeros((count, 6))
        joints[:, 0] = np.arange(count)  # A distinct joint target for every waypoint.
        solution = TrackSolution(joints, np.ones(count, bool), np.zeros(count, bool), [])
        moves = robot_moves(track, solution)
        self.assertEqual([m.path for m in moves], ["joint"] + ["linear"] * (len(moves) - 1))
        tips = [track.points[m.point_index] for m in moves]
        # The pen comes down to 1 mm above the paper, stops, then goes straight down.
        expected = [[0, 0, 30], [0, 0, 1], [0, 0, 0], [10, 0, 0], [10, 5, 0], [10, 5, 5], [30, 0, 5],
                    [30, 0, 1], [30, 0, 0], [40, 0, 0], [40, 0, 30]]
        np.testing.assert_allclose(tips, expected)
        self.assertEqual([m.label for m in moves],
                         ["start position", "approach, line 1/2", "pen down, line 1/2", "line 1/2", "line 1/2",
                          "pen up, line 1/2", "pen up, line 2/2", "approach, line 2/2", "pen down, line 2/2",
                          "line 2/2", "end position"])
        self.assertEqual(moves[3].joints[0], float(moves[3].point_index))
        # Without continuous motion only the moves in the air blend: the lift into the travel
        # and the travel into the approach.
        self.assertEqual([m.blend for m in moves],
                         [False, False, False, False, False, True, True, False, False, False, False])
        # Stops at pen changes send the next move ahead; the corner on the paper does not.
        self.assertEqual([m.ahead for m in moves],
                         [False, True, True, False, True, False, False, True, True, True, False])
        # Blend pen down and up (against ink dots): the pen lands and lifts with @1, no stop.
        moves = robot_moves(track, solution, pen_pass=1)
        self.assertEqual([type(m.blend) is int and m.blend for m in moves],
                         [False, False, 1, False, 1, False, False, False, 1, 1, False])
        self.assertEqual([m.ahead for m in moves],
                         [False, True, False, False, False, False, False, True, False, False, False])

    def test_continuous_blends_only_gentle_bends_inside_a_line(self):
        angles = np.radians([0, 10, 20, 30])
        arc = np.column_stack((100 * np.cos(angles), 100 * np.sin(angles), np.zeros(4)))
        corner = np.vstack([arc, arc[-1] + [0, -50, 0]])  # Sharp turn after the arc.
        track = build_track([corner], [0, 0, 1], start_lift_mm=30, travel_lift_mm=5, tolerance=0)
        count = len(track.points)
        joints = np.zeros((count, 6))
        joints[:, 0] = np.arange(count)
        solution = TrackSolution(joints, np.ones(count, bool), np.zeros(count, bool), [])
        moves = robot_moves(track, solution, continuous=True)
        self.assertEqual([m.label for m in moves],
                         ["start position", "approach, line 1/1", "pen down, line 1/1", "line 1/1", "line 1/1",
                          "line 1/1", "line 1/1", "end position"])
        # Pen down stops; the arc's 10° bends blend; the sharp corner and the last side stop.
        self.assertEqual([m.blend for m in moves], [False, False, False, True, True, False, False, False])


class FakeMouse:
    def __init__(self, x, y, button=Qt.LeftButton, wheel=0):
        self._pos, self._button, self._wheel = QPointF(x, y), button, wheel

    def position(self):
        return self._pos

    def button(self):
        return self._button

    def angleDelta(self):
        return QPointF(0, self._wheel).toPoint()


class PlotterTabTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.svg = Path(self.directory.name) / "square.svg"
        self.svg.write_bytes(SQUARE_SVG)
        settings = {  # Fixed values, so the user's settings.json does not leak into the tests.
            "PLOTTER_FILE": "",
            "VIEW_ITEMS": default_styles(),
            "PLOTTER_DRAWING": None,
            "PLOTTER_WORKSPACE": None,
            "PLOTTER_CONTINUOUS": False,
            "PLOTTER_RETURN_TO_START": True,
            "PLOTTER_SHOW_SEARCH": False,
            "PLOTTER_SIMPLIFY_MM": 0.2,
            "PLOTTER_STOP_AT_CORNERS": False,
            "PLOTTER_CORNER_ROUNDING": False,
            "PLOTTER_CORNER_PASS_N": 3,
            "PLOTTER_CORNER_PASS_ALL": False,
            "PLOTTER_BLEND_PEN_CHANGES": False,
            "PLOTTER_SHARP_CORNER_DEG": 40.0,
            "PLOTTER_SPLIT_CURVE_DEG": 40.0,
            "PLOTTER_DRAW_SPEED_MM_S": 800.0,
            "PLOTTER_SAME_SPEED": False,
            "PLOTTER_SAME_ACCELERATION": False,
            "PLOTTER_SPEED_UNITS": "mm/s",
            "PLOTTER_FREE_CURVES": True,
            "PLOTTER_ARC_MOVES": True,
            "PLOTTER_LINE_MOVES": True,
            "PLOTTER_TURN_PEN_UP": False,
            "PLOTTER_TURN_PEN_DRAWING": False,
            "PLOTTER_ROTATE_ALONG_LINE": False,
            "PLOTTER_SKIP_UNREACHABLE": False,
            "PLOTTER_TRAVEL_SPEED_MM_S": 800.0,
            "PLOTTER_ACCELERATION_MM_S2": 2500.0,
            "PLOTTER_PLACEMENT": {"x": 300, "y": 0, "z": 50},
            "PLOTTER_PAPER": None,
            "HIGH_PATH_ACCURACY": False,
            # Not from the user's settings.json either (2026-12-17: Pen-up and Safe height 10 mm and
            # Lift pen to change arm configuration on there failed two reach tests run alone).
            "PLOTTER_START_LIFT_MM": 10.0,  # 30 mm starts these tests in the other wrist configuration.
            "PLOTTER_TRAVEL_LIFT_MM": 5.0,
            "PLOTTER_CHANGE_CONFIG": False,
            "PLOTTER_TURN_PEN": False,
            "PLOTTER_TOOLPATH": None,
        }
        with patch.multiple(config, create=True, **settings):
            self.window = UltraWindow(MockRobotClient(), mock=True)
            self.window.execute_mode.setChecked(True)  # Tests drive the mock robot.
        self.window.resize(1200, 800)
        self.plotter = self.window.plotter

    def tearDown(self):
        self.window.close()
        deadline = time.monotonic() + 10
        while (self.window.thread.isRunning() or self.plotter.worker is not None) and time.monotonic() < deadline:
            self.app.processEvents()
            time.sleep(0.01)
        self.app.processEvents()
        self.directory.cleanup()

    def wait_for(self, condition, timeout=30):
        # QTest.qWait keeps the GIL while it sleeps and starves the solver thread;
        # time.sleep releases it, like the application's event loop.
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            self.app.processEvents()
            time.sleep(0.01)
        self.assertTrue(condition(), "Timed out waiting for Qt condition")

    def test_paper_sheet_is_shown_where_it_lies_and_saved(self):
        """2026-12-16: a paper size in the 3D view, a visual aid only."""
        plotter = self.plotter
        self.assertEqual(plotter.paper_size.currentData(), "None")
        self.assertIsNone(plotter.paper_outline())
        self.assertFalse(self.window.robot_view.plotter_items["paper"].visible())
        plotter.paper_size.setCurrentIndex(plotter.paper_size.findData("A4"))
        plotter.paper_spins["x"].setValue(250); plotter.paper_spins["y"].setValue(-20)
        plotter.paper_spins["rz"].setValue(90)
        corners = plotter.paper_outline()[:4]
        self.assertTrue(self.window.robot_view.plotter_items["paper"].visible())
        np.testing.assert_allclose(corners.mean(axis=0), [250, -20, 50], atol=1e-6)  # At the paper height.
        sides = np.linalg.norm(np.diff(plotter.paper_outline(), axis=0), axis=1)
        np.testing.assert_allclose(sorted(sides), [210, 210, 297, 297], atol=1e-6)
        np.testing.assert_allclose(np.ptp(corners[:, 0]), 297, atol=1e-6)  # 90°: the long side along X.
        for key, value in (("x", 300), ("y", 0), ("rz", 0)):
            plotter.paper_spins[key].setValue(value)
        saved = plotter.settings()["PLOTTER_PAPER"]
        self.assertEqual(saved, {"size": "A4", "x": 300, "y": 0, "rz": 0})

    def test_shift_drag_on_the_paper_moves_and_rotates_it(self):
        """2026-12-16: Shift + drag on the paper outside the drawing moves the paper; on the
        drawing it still moves the drawing."""
        plotter = self.plotter
        plotter.load_file(str(self.svg))
        plotter.paper_size.setCurrentIndex(plotter.paper_size.findData("A3"))  # 297 x 420 mm.
        for key, value in (("x", 300), ("y", 0), ("rz", 0)):  # Under the drawing (300, 0).
            plotter.paper_spins[key].setValue(value)
        drawing_before = plotter.placement()
        hits = []

        class Press:
            def __init__(self, button):
                self._button = button

            def button(self):
                return self._button
        with patch.object(plotter, "_plane_hit", lambda ev, placement: np.array(hits[-1], float)):
            hits.append((300 + 120, 150, 50))  # On the paper, far outside the small drawing.
            self.assertTrue(plotter.handle_view_mouse("press", Press(Qt.LeftButton)))
            hits.append((300 + 130, 160, 50))
            plotter.handle_view_mouse("move", None)
            plotter.handle_view_mouse("release", None)
            self.assertEqual([plotter.paper_spins[k].value() for k in ("x", "y")], [310, 10])
            self.assertEqual(plotter.placement().as_dict(), drawing_before.as_dict())  # The drawing stays.
            hits.append((310 + 100, 10, 50))  # Rotate about the paper's centre by 90°.
            plotter.handle_view_mouse("press", Press(Qt.RightButton))
            hits.append((310, 10 + 100, 50))
            plotter.handle_view_mouse("move", None)
            plotter.handle_view_mouse("release", None)
            self.assertAlmostEqual(plotter.paper_spins["rz"].value(), 90.0, places=1)
            hits.append((300, 0, 50))  # On the drawing: the drawing is grabbed, not the paper.
            self.assertFalse(plotter._grab_paper(None))

    def test_high_path_accuracy_is_one_setting_in_both_tabs(self):
        window, mirror = self.window, self.plotter.high_path_accuracy
        self.assertFalse(mirror.isChecked())
        mirror.click()
        self.assertTrue(window.high_path_accuracy.isChecked())
        window.high_path_accuracy.setChecked(False)
        self.assertFalse(mirror.isChecked())
        self.assertEqual(mirror.isEnabled(), window.high_path_accuracy.isEnabled())

    def test_plot_stopped_by_a_problem_is_shown(self):
        plotter = self.plotter
        plotter.run_ended("Plot", "Plot continuous move to line 2/8 was rejected", True)
        self.assertIn("e45b4a", plotter.track_status.styleSheet())
        self.assertTrue(plotter._stop_box.isVisible())
        self.assertIn("line 2/8", plotter._stop_box.text())
        plotter._stop_box.close()
        plotter.run_ended("Plot", "Plot stopped by user", False)
        self.assertEqual(plotter.track_status.styleSheet(), "")
        plotter.run_ended("Run", "Run stopped", True)  # Point runs are not the plotter's.
        self.assertEqual(plotter.track_status.styleSheet(), "")

    def test_skip_unreachable_lines(self):
        plotter, view = self.plotter, self.window.robot_view
        # Two 20 mm lines 1 m apart: with the drawing's centre at X 810 mm the first is at
        # X 300 mm (reachable) and the second at X 1300 mm (out of reach).
        svg = Path(self.directory.name) / "two.svg"
        svg.write_text('<svg xmlns="http://www.w3.org/2000/svg" width="1020mm" height="10mm" '
                       'viewBox="0 0 1020 10"><path d="M0 5 H20"/><path d="M1000 5 H1020"/></svg>',
                       encoding="utf-8")
        plotter.load_file(str(svg))
        plotter.place_spins["x"].setValue(810.0)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=120)
        self.assertFalse(plotter.solution.reachable)  # Off (normal): nothing can be plotted.
        plotter.skip_unreachable.setChecked(True)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=120)
        self.assertTrue(plotter.solution.reachable, plotter.track_status.text())
        self.assertEqual(plotter.track.stroke_count, 1)
        self.assertIn("50.0 % of the drawing within reach; 0.02 m in 1 part left out", plotter.track_status.text())
        self.assertLess(plotter.track.points[:, 0].max(), 400.0)  # Only the reachable line.
        self.assertTrue(view.plotter_items["skipped"].visible())
        self.assertGreater(view.plotter_items["skipped"].pos[:, 0].min() * 1000, 1290.0)
        self.assertTrue(plotter.can_simulate())
        # Saved with the toolpath; the next Generate restores it without solving.
        saved = plotter._toolpath_setting()
        self.assertEqual(len(saved["plan"]["pieces"]), 1)
        points = plotter.track.points.copy()
        with patch.object(config, "PLOTTER_TOOLPATH", saved, create=True):
            plotter.generate_track()
            self.wait_for(lambda: plotter.worker is None, timeout=30)
        self.assertIn("restored", plotter.track_status.text())
        np.testing.assert_allclose(plotter.track.points, points)
        self.assertTrue(view.plotter_items["skipped"].visible())
        plotter.skip_unreachable.setChecked(False)  # Changes the toolpath: generate again.
        self.assertIsNone(plotter.solution)
        self.assertFalse(view.plotter_items["skipped"].visible())
        # Nothing within reach: says so, and nothing can be plotted.
        plotter.skip_unreachable.setChecked(True)
        plotter.place_spins["x"].setValue(-900.0)
        plotter.place_spins["y"].setValue(900.0)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=120)
        self.assertFalse(plotter.solution.reachable)
        self.assertIn("No line of the drawing can be plotted", plotter.track_status.text())
        self.assertEqual(len(plotter.solution.failed), len(plotter.track.points))

    def test_a_line_is_cut_where_the_reach_ends(self):
        plotter, view = self.plotter, self.window.robot_view
        svg = Path(self.directory.name) / "long.svg"  # 400 mm along X, half of it out of reach.
        svg.write_text('<svg xmlns="http://www.w3.org/2000/svg" width="400mm" height="10mm" '
                       'viewBox="0 0 400 10"><path d="M0 5 H400"/></svg>', encoding="utf-8")
        plotter.load_file(str(svg))
        plotter.place_spins["x"].setValue(480.0)
        plotter.skip_unreachable.setChecked(True)
        for turn in (False, True):
            plotter.turn_up.setChecked(turn)
            plotter.turn_drawing.setChecked(turn)
            plotter.generate_track()
            self.wait_for(lambda: plotter.worker is None, timeout=120)
            self.assertTrue(plotter.solution.reachable, plotter.track_status.text())
            drawn = plotter.track.points[plotter.track.down]
            self.assertGreater(drawn[:, 0].max() - drawn[:, 0].min(), 50.0)
            self.assertLess(drawn[:, 0].max(), 500.0)
            # Red is exactly the rest of the line.
            red = view.plotter_items["skipped"].pos[:, 0] * 1000
            self.assertAlmostEqual(red.max(), 680.0, delta=0.1)
            left = sum(float(np.ptp(part[:, 0])) for part in plotter._skipped_strokes)
            self.assertAlmostEqual(left + plotter.solution.plan["drawn_mm"], 400.0, delta=0.1)
            self.assertTrue(any(abs(part[:, 0].min() - drawn[:, 0].max()) < 0.1 for part in plotter._skipped_strokes))
            self.assertTrue(plotter.can_simulate())
            if not turn:  # One straight move (Move L) draws it.
                moves = plotter.robot_moves(plotter.solution)
                self.assertEqual(sum(bool(plotter.track.down[move.point_index]) for move in moves), 1)

    def test_load_place_generate_and_simulate(self):
        plotter, view = self.plotter, self.window.robot_view
        self.assertEqual(self.window.tabs.tabText(self.window.tabs.indexOf(plotter)), "Plotter")
        self.assertFalse(plotter.generate_button.isEnabled())
        plotter.load_file(str(self.svg))
        self.assertIn("1 lines, 20.0 × 10.0 mm", plotter.file_label.text())
        self.assertEqual(plotter.file_edit.text(), str(self.svg))  # The path, with Browse beside it.
        plotter.file_edit.setText(str(self.svg) + ".missing")
        plotter.file_edit.returnPressed.emit()  # A path that does not exist: not loaded, the field shows the file.
        self.assertEqual(plotter.file_edit.text(), str(self.svg))
        self.assertTrue(view.plotter_items["drawing"].visible())
        np.testing.assert_allclose(view.plotter_items["outline"].pos[0] * 1000, [290, -5, 50], atol=1e-3)
        self.assertFalse(plotter.can_simulate())
        plotter.generate_button.click()
        self.assertEqual(plotter.generate_button.text(), "Cancel")
        self.wait_for(lambda: plotter.worker is None)
        self.assertTrue(plotter.solution.reachable, plotter.track_status.text())
        self.assertIn("Toolpath ready", plotter.track_status.text())
        # Drawing moves are shown by command (the square: four lines), with pen markers.
        self.assertFalse(view.plotter_items["track_down"].visible())
        self.assertTrue(view.plotter_items["track_moves"].visible())
        self.assertTrue(view.plotter_items["pen_down"].visible() and view.plotter_items["pen_up"].visible())
        self.assertTrue(view.plotter_items["stops"].visible())  # The square's corners.
        # Waypoints sent with the drawing moves: the end of each of the four Move L sides.
        self.assertTrue(view.plotter_items["waypoints"].visible())
        self.assertEqual(len(view.plotter_items["waypoints"].pos), 4)
        self.assertRegex(plotter.estimate_label.text(), r"^Estimated plot time \d+\.\d s")
        self.assertFalse(view.plotter_items["track_bad"].visible())
        self.assertFalse(view.plotter_items["pen_turns"].visible())  # One pen angle: no changes.
        # The solved joints put the pen tip on every waypoint.
        names = [f"joint{i}" for i in range(1, 7)]
        for index in (0, len(plotter.track.points) // 2, -1):
            tip = view.model.tcp_pose(dict(zip(names, plotter.solution.joints[index])), view.tool_offset)
            np.testing.assert_allclose(tip[:3, 3] * 1000, plotter.track.points[index], atol=1.0)
        target = [s.value() for s in self.window.joint_spins]
        plotter.sim_rate = 20  # The simulation runs in real time; the test speeds it up.
        self.window.simulate_mode.click()
        self.window.tabs.setCurrentWidget(plotter)  # The Motion box button simulates this toolpath.
        self.assertEqual(self.window.execute.text(), "Simulate")
        self.window.execute.click()
        self.assertIsNotNone(plotter.sim)
        self.assertEqual(self.window.execute.text(), "Stop")
        # While it plays the targets show its pose: no mode change and no move may send it
        # (review 2026-12-14: Execute sent a running simulation's pose).
        self.assertFalse(self.window.execute_mode.isEnabled() or self.window.simulate_mode.isEnabled())
        self.assertTrue(self.window.simulating())
        self.assertFalse(self.window._robot_can_take("Jog step"))
        sent = []
        self.window.move_requested.connect(lambda *args: sent.append(args))
        self.window.execute_target()
        self.assertEqual(sent, [])
        # Progress over the bottom of the 3D view: percent and time remaining.
        self.wait_for(lambda: not plotter.progress.isHidden(), timeout=5)
        self.assertRegex(plotter.progress.label.text(), r"^Simulation \d+ % · \d+:\d\d remaining$")
        self.assertTrue(plotter.progress.sent_label.isHidden())  # A simulation sends nothing.
        bottom = plotter.progress.geometry().bottom()
        self.assertGreater(bottom, self.window.robot_view.view.height() - 30)
        # Angles & target follows the simulated pose (joints and X/Y/Z) while it plays.
        shown = [s.value() for s in self.window.joint_spins]
        np.testing.assert_allclose(shown, [view.target[n] for n in names], atol=0.006)
        self.assertGreater(np.abs(np.array(shown) - target).max(), 0.1)
        np.testing.assert_allclose([s.value() for s in self.window.xyz], view.target_tcp_mm(), atol=0.06)
        self.window.preview_rate = 20.0
        self.wait_for(lambda: plotter.sim is None, timeout=20)
        self.assertTrue(plotter.progress.isHidden())
        self.assertEqual(plotter.track_status.text(),
                         f"Simulation complete in {plotter.timeline.total_s:.1f} s (estimated plot time).")
        self.assertTrue(view.plotter_items["sim_trail"].visible())
        # The target stays at the plot's end; the square ends above its start, so (as on the robot)
        # there is no return to play (2026-12-14).
        self.assertIsNone(self.window._preview_move)
        end = plotter.solution.joints[-1]
        np.testing.assert_allclose([s.value() for s in self.window.joint_spins], end, atol=0.006)  # Field precision.
        # A plot that ends elsewhere: Return to start plays the way back at Travel speed, not a jump.
        solution = plotter.solution
        joints = np.array(solution.joints, dtype=float); joints[-1][0] += 10.0
        plotter.solution = dataclasses.replace(solution, joints=joints)
        try:
            plotter._simulate_return()
            self.assertIsNotNone(self.window._preview_move)
            np.testing.assert_allclose(self.window._preview_move["planned"][0][0][0], joints[-1], atol=0.01)
            self.wait_for(lambda: self.window._preview_move is None, timeout=30)
        finally:
            plotter.solution = solution
        start = plotter.robot_moves(plotter.solution)[0].joints
        np.testing.assert_allclose([s.value() for s in self.window.joint_spins], start, atol=0.006)
        np.testing.assert_allclose([view.target[n] for n in names], start, atol=0.006)
        target = list(start)
        # Stop: the target stays where the simulation stopped, as the real arm does (2026-12-14).
        plotter.sim_rate = 1
        self.window.execute.click()
        self.assertIsNotNone(plotter.sim)
        plotter.sim["t"] = plotter.timeline.total_s / 2
        plotter._sim_step()
        stopped = [s.value() for s in self.window.joint_spins]
        self.window.execute.click()  # Stop.
        self.assertIsNone(plotter.sim)
        self.assertEqual(plotter.track_status.text(), "Simulation stopped.")
        np.testing.assert_allclose([s.value() for s in self.window.joint_spins], stopped, atol=1e-9)
        np.testing.assert_allclose([view.target[n] for n in names], stopped, atol=1e-6)
        self.assertGreater(np.abs(np.array(stopped) - target).max(), 0.1)
        # Changing the placement drops the track.
        plotter.place_spins["x"].setValue(310)
        self.assertIsNone(plotter.solution)
        self.assertFalse(view.plotter_items["track_down"].visible())
        self.assertFalse(plotter.can_simulate())

    def test_show_search_steps_through_the_pen_angles_in_3d(self):
        from denso_robot_ui.ui import plotter_tab
        plotter, view = self.plotter, self.window.robot_view
        names = [f"joint{i}" for i in range(1, 7)]
        target = [s.value() for s in self.window.joint_spins]
        plotter.load_file(str(self.svg))
        self.assertFalse(plotter.show_search.isChecked())
        plotter.show_search.setChecked(True)
        self.assertTrue(plotter.settings()["PLOTTER_SHOW_SEARCH"])
        seen, show = [], plotter._show_search_step

        def record(worker, info):
            show(worker, info)
            seen.append((info["event"], view.plotter_items["search_trail"].visible(),
                         [view.target[n] for n in names]))

        pauses = {name: 0.0 for name in ("SEARCH_SCREEN_POINT_S", "SEARCH_SOLVE_POINT_S", "SEARCH_START_S",
                                         "SEARCH_RESULT_S", "SEARCH_FRAME_S")}
        with patch.multiple(plotter_tab, **pauses), patch.object(plotter, "_show_search_step", record):
            plotter.generate_track()
            self.wait_for(lambda: plotter.worker is None, timeout=90)
        self.assertTrue(plotter.solution.reachable, plotter.track_status.text())
        events = [event for event, _, _ in seen]
        self.assertIn("start", events)
        self.assertEqual(events[-1], "result")  # The full solve of the chosen angle.
        self.assertTrue(any(event == "point" and trail for event, trail, _ in seen))
        starts = [joints for event, _, joints in seen if event == "start"]
        self.assertFalse(np.allclose(starts[0], target))  # The target robot shows each start pose.
        text = plotter.search_label.text()
        self.assertIn("Quick checks", text)
        self.assertIn("Full solves", text)
        self.assertIn(f"{plotter.solution.pen_angle_deg:.0f}°", text.split("Full solves")[1])
        # Done: the search layers go and the target robot returns to the user's target.
        self.assertFalse(view.plotter_items["search_trail"].visible())
        self.assertFalse(view.plotter_items["search_fail"].visible())
        np.testing.assert_allclose([view.target[n] for n in names], target, atol=1e-9)
        plotter.place_spins["x"].setValue(310)
        self.assertEqual(plotter.search_label.text(), "")

    def test_saved_toolpath_is_reused_while_nothing_changes(self):
        plotter = self.plotter
        plotter.load_file(str(self.svg))
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=90)
        self.assertTrue(plotter.solution.reachable, plotter.track_status.text())
        solved = plotter.solution
        saved = plotter.settings()["PLOTTER_TOOLPATH"]
        self.assertIsInstance(saved["joints"], str)
        with patch.object(config, "PLOTTER_TOOLPATH", saved, create=True):
            plotter.place_spins["x"].setValue(310)  # Changed and back: the same toolpath again.
            plotter.place_spins["x"].setValue(300)
            self.assertIsNone(plotter.solution)
            plotter.generate_track()
            self.assertIsInstance(plotter.worker, TrackBuilder)  # Built off the UI thread.
            self.wait_for(lambda: plotter.worker is None, timeout=30)  # Nothing solved.
            self.assertIn("restored from settings", plotter.track_status.text())
            np.testing.assert_array_equal(plotter.solution.joints, solved.joints)
            self.assertEqual(plotter.solution.pen_angle_deg, solved.pen_angle_deg)
            self.assertTrue(plotter.can_simulate())
            # Another placement solves again; at startup (saved only) nothing is solved.
            plotter.place_spins["x"].setValue(310)
            plotter.generate_track(saved_only=True)
            self.wait_for(lambda: plotter.worker is None, timeout=30)
            self.assertIsNone(plotter.solution)
            self.assertIsNone(plotter.track)
            plotter.generate_track()
            self.wait_for(lambda: isinstance(plotter.worker, TrackWorker), timeout=30)
            plotter.generate_or_cancel()
            self.wait_for(lambda: plotter.worker is None, timeout=30)
        self.assertIsNone(plotter.settings()["PLOTTER_TOOLPATH"])  # No current toolpath: none saved.

    def test_turning_the_guard_on_drops_an_unchecked_toolpath(self):
        plotter, window = self.plotter, self.window
        window.self_collision_guard.setChecked(False)
        plotter.load_file(str(self.svg))
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=90)
        self.assertTrue(plotter.solution.reachable)
        self.assertFalse(plotter.solution.collision_checked)
        window.self_collision_guard.setChecked(True)  # Free curves would be refused mid-plot.
        self.assertIsNone(plotter.solution)
        self.assertIn("generate the toolpath again", plotter.track_status.text())

    def test_letting_the_pen_angle_change_reaches_what_one_angle_does_not(self):
        """2026-12-11: Suunto logo at 500 % with Tool X down failed at every single pen angle
        although each waypoint could be jogged to (jogging lets the pen angle change). With the
        self-collision guard on, the arm then folds into its base on the near lines: the guard
        is off here, as in the other solve tests."""
        plotter, window = self.plotter, self.window
        window.self_collision_guard.setChecked(False)
        for spin, value in zip(window.tool_offset, (50.0, 0.0, 10.0)):
            spin.setValue(value)
        plotter.pen_axis.setCurrentIndex(plotter.pen_axis.findData(0))
        plotter.load_file(str(Path(__file__).resolve().parents[2] / "testdata" / "Suunto-Logo.svg"))
        plotter.set_placement(Placement(x=216.4, y=-18.3, z=0.0, rz=90.0, scale=5.0))
        self.assertFalse(plotter.turn_up.isChecked() or plotter.turn_drawing.isChecked())  # Off by default.
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=120)
        self.assertFalse(plotter.solution.reachable)
        self.assertIn("with the pen at the same angle", plotter.track_status.text())
        plotter.turn_drawing.setChecked(True)
        self.assertIsNone(plotter.solution)  # The option changes the toolpath.
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=300)
        solution = plotter.solution
        self.assertTrue(solution.reachable, plotter.track_status.text())
        self.assertEqual(plotter._skipped_strokes, [])  # All of it, without Skip unreachable lines.
        self.assertGreater(solution.pen_angle_change_deg, 1.0)
        self.assertIn("The pen angle changes by", plotter.track_status.text())
        self.assertEqual(len(solution.joints), len(plotter.track.points))
        turns = window.robot_view.plotter_items["pen_turns"]  # Legend: Pen angle changes.
        self.assertTrue(turns.visible())
        self.assertGreater(len(turns.pos), 0)
        saved = plotter.settings()
        self.assertTrue(saved["PLOTTER_TURN_PEN_DRAWING"])
        self.assertFalse(saved["PLOTTER_TURN_PEN_UP"])
        self.assertTrue(saved["PLOTTER_TOOLPATH"]["plan"])
        with patch.object(config, "PLOTTER_TOOLPATH", saved["PLOTTER_TOOLPATH"], create=True):
            plotter.invalidate_track()
            plotter.generate_track(saved_only=True)  # Restored at startup, not solved again.
            self.wait_for(lambda: plotter.worker is None, timeout=30)
        self.assertTrue(plotter.solution.reachable and plotter.solution.plan)
        self.assertEqual(len(plotter.solution.joints), len(plotter.track.points))

    def test_rotate_pen_along_line_keeps_one_angle_to_the_line(self):
        plotter, window = self.plotter, self.window
        window.self_collision_guard.setChecked(False)
        plotter.load_file(str(self.svg))  # A 20 x 10 mm rectangle: four 90 degree corners.
        self.assertFalse(plotter.rotate_along.isChecked())  # Off by default.
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=120)
        fixed_key, fixed_s = plotter._solution_key, plotter.timeline.total_s
        self.assertTrue(plotter.turn_up.isEnabled() and plotter.turn_drawing.isEnabled())
        plotter.rotate_along.setChecked(True)
        self.assertFalse(plotter.turn_up.isEnabled() or plotter.turn_drawing.isEnabled())
        self.assertIsNone(plotter.solution)  # The option changes the toolpath.
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=300)
        solution, track = plotter.solution, plotter.track
        self.assertTrue(solution.reachable, plotter.track_status.text())
        self.assertTrue(solution.along_line and solution.lines_only)
        self.assertNotEqual(plotter._solution_key, fixed_key)
        self.assertIn("The pen follows the line", plotter.track_status.text())
        self.assertEqual({move.path for move in plotter.robot_moves(solution)[1:]}, {"linear"})
        # The pen's angle minus the line's direction is the same at every waypoint.
        poses = window.robot_view.model.kinematics.forward(np.radians(solution.joints), None)
        axis, direction = plotter.pen_axis.currentData(), -plotter.placement().normal()
        pen = np.array([pen_angle_deg(pose[:3, :3], axis, direction) for pose in poses])
        relative = (pen - track.pen_angle - solution.pen_angle_deg + 180.0) % 360.0 - 180.0
        np.testing.assert_allclose(relative, 0.0, atol=0.2)
        # At each sharp corner the pen turns on the spot (waypoints at the same place), at most 10 degrees a step.
        on_spot = np.flatnonzero(np.linalg.norm(np.diff(track.points, axis=0), axis=1) < 1e-9) + 1
        self.assertGreaterEqual(len(on_spot), 3 * 9)  # Three inner corners, 90 degrees each.
        self.assertTrue(track.key[on_spot].all())
        self.assertLessEqual(np.abs(np.diff(track.pen_angle)).max(), 10.0 + 1e-6)
        # With Blend moves on, the steps of a turn flow into each other; the arm stops only
        # before and after it.
        plotter.continuous.setChecked(True)
        moves = plotter.robot_moves(solution)
        same = lambda a, b: np.allclose(track.points[a.point_index], track.points[b.point_index])
        inner = [m for p, m, n in zip(moves, moves[1:], moves[2:]) if same(p, m) and same(m, n)]
        self.assertGreaterEqual(len(inner), 3 * 8)
        self.assertTrue(all(m.blend for m in inner))
        # The estimate waits for the pen's turns (robot T25: about 3 °/s per % of speed).
        self.assertGreater(plotter.timeline.total_s, fixed_s + 1.0)
        saved = plotter.settings()
        self.assertTrue(saved["PLOTTER_ROTATE_ALONG_LINE"])
        self.assertTrue(saved["PLOTTER_TOOLPATH"]["along_line"])
        with patch.object(config, "PLOTTER_TOOLPATH", saved["PLOTTER_TOOLPATH"], create=True):
            plotter.invalidate_track()
            plotter.generate_track()  # Restored, not solved again.
            self.wait_for(lambda: plotter.worker is None, timeout=30)
        self.assertIn("restored", plotter.track_status.text())
        self.assertTrue(plotter.solution.along_line)
        self.assertEqual(len(plotter.solution.joints), len(plotter.track.points))

    def test_rotate_pen_along_line_draws_a_gear_with_the_pen_on_j6(self):
        """Tooth roots turn the pen 30 degrees in 1.4 mm. Placed where J5 stays clear of 0°: nearer the
        base (x 193) J5 passes 0°, which the robot refuses in a line (607F, 2026-12-17)."""
        plotter, window = self.plotter, self.window
        window.self_collision_guard.setChecked(False)
        for spin, value in zip(window.tool_offset, (0.0, 0.0, 160.0)):  # As VerticalHolder.
            spin.setValue(value)
        plotter.pen_axis.setCurrentIndex(plotter.pen_axis.findData(2))
        plotter.load_file(str(Path(__file__).parents[2] / "testdata" / "involute-gear-20-teeth.dxf"))
        for name, value in (("x", 300.0), ("y", 0.0), ("z", 0.0), ("rz", 90.0)):
            plotter.place_spins[name].setValue(value)
        plotter.scale.setValue(150.0)
        plotter.rotate_along.setChecked(True)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=300)
        solution, track = plotter.solution, plotter.track
        self.assertTrue(solution.reachable, plotter.track_status.text())
        self.assertTrue(solution.along_line)
        self.assertEqual(len(solution.joints), len(track.points))
        self.assertLessEqual(np.abs(np.diff(track.pen_angle)).max(), 10.0 + 1e-6)
        self.assertGreaterEqual(np.abs(solution.joints[:, 4]).min(), J5_MIN_DEG)  # One wrist figure.
        self.assertTrue((solution.joints[:, 4] > 0).all() or (solution.joints[:, 4] < 0).all())
        self.assertLess(np.abs(solution.joints[:, 3]).max(), 5.0)  # J4 stays still.
        self.assertLessEqual(np.abs(np.diff(solution.joints, axis=0)).max(), 15.0)
        # Every turning waypoint ends a robot move, so the pen stays on the line.
        moves = plotter.robot_moves(solution)
        ends = np.array([move.point_index for move in moves])
        self.assertLessEqual(np.abs(np.diff(track.pen_angle[ends])).max(), 10.0 + 1e-6)

    def test_unreachable_track_is_reported(self):
        plotter = self.plotter
        plotter.load_file(str(self.svg))
        plotter.place_spins["x"].setValue(800)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=90)  # Unreachable waypoints solve slowly.
        self.assertFalse(plotter.solution.reachable)
        self.assertIn("not reachable", plotter.track_status.text())
        self.assertIn("checking stopped after 20", plotter.track_status.text())
        self.assertTrue(self.window.robot_view.plotter_items["track_bad"].visible())
        self.assertFalse(plotter.can_simulate())

    def test_paper_below_the_ground_is_refused_at_once(self):
        plotter, window = self.plotter, self.window
        window.self_collision_guard.setChecked(True)
        window.ground_check.setChecked(True)
        plotter.load_file(str(self.svg))
        plotter.place_spins["z"].setValue(-3.0)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=10)
        self.assertIsNone(plotter.solution)
        self.assertIn("below the ground", plotter.track_status.text())
        self.assertFalse(plotter.can_simulate())

    def test_calibrate_sets_the_pen_length_and_settings(self):
        plotter, view, window = self.plotter, self.window.robot_view, self.window
        window.simulate_mode.click()  # Calibrate from the target.
        pen_down = [1.66, 64.83, 109.09, 13.55, -84.01, -1.43]  # Tool X points straight down.
        for spin, value in zip(window.tool_offset, (50.0, 0.0, 10.0)):  # Pen along tool X.
            spin.setValue(value)
        window._copy_joint_targets(pen_down)
        paper = plotter.pen_target_z() - 12.0  # The pen touches 12 mm lower than the model says.
        plotter.place_spins["z"].setValue(paper)
        plotter.calibrate_pen()
        self.assertEqual(plotter.pen_axis.currentData(), 0)
        self.assertAlmostEqual(window.tool_offset[0].value(), 62.0, delta=0.2)
        self.assertAlmostEqual(plotter.pen_target_z(), plotter.place_spins["z"].value(), delta=0.06)
        self.assertAlmostEqual(plotter.pen_row.spin.value(), plotter.pen_target_z(), places=1)
        self.assertAlmostEqual(plotter.place_spins["z"].value(), round(paper, 1), places=6)  # Unchanged.
        plotter.load_file(str(self.svg))
        plotter.travel_lift.setValue(7)
        saved = plotter.settings()
        self.assertEqual(saved["PLOTTER_WORKSPACE"]["objects"][0]["file"], str(self.svg))
        self.assertEqual(saved["PLOTTER_TRAVEL_LIFT_MM"], 7)
        self.assertEqual(saved["PLOTTER_PLACEMENT"]["x"], 300)
        # Inside the repository the path is saved relative to it (no absolute paths in a public
        # settings.json, 2026-12-18) and read back from there.
        inside = Path(__file__).resolve().parents[2] / "testdata" / "robot_tests" / "T14_corners.svg"
        plotter.load_file(str(inside))
        workspace = plotter.settings()["PLOTTER_WORKSPACE"]
        self.assertEqual(workspace["objects"][0]["file"], "testdata/robot_tests/T14_corners.svg")
        with patch.object(config, "PLOTTER_WORKSPACE", workspace, create=True):
            plotter._restore_drawing()
        self.assertEqual(Path(plotter.file_path), inside)
        plotter.load_file(str(self.svg))
        with patch.object(config, "PLOTTER_FILE", "testdata/robot_tests/T14_corners.svg", create=True), \
                patch.object(config, "PLOTTER_DRAWING", None, create=True), \
                patch.object(config, "PLOTTER_WORKSPACE", None, create=True):  # Settings from before the workspace.
            plotter._restore_drawing()
        self.assertEqual(Path(plotter.file_path), inside)

    def test_calibrate_selects_the_axis_pointing_into_the_paper(self):
        plotter, view = self.plotter, self.window.robot_view
        self.window.simulate_mode.click()  # Calibrate from the target.
        names = [f"joint{i}" for i in range(1, 7)]
        for spin, value in zip(self.window.tool_offset, (50.0, 0.0, 10.0)):  # Pen along tool X.
            spin.setValue(value)
        pen_down = [1.66, 64.83, 109.09, 13.55, -84.01, -1.43]  # Tool X points straight down.
        self.window._copy_joint_targets(pen_down)
        plotter.place_spins["z"].setValue(plotter.pen_target_z())  # The pen touches where the model says.
        plotter.pen_axis.setCurrentIndex(plotter.pen_axis.findData(1))  # Wrong: Tool Y.
        plotter.calibrate_pen()
        self.assertEqual(plotter.pen_axis.currentData(), 0)
        self.assertAlmostEqual(self.window.tool_offset[0].value(), 50.0, delta=0.1)
        plotter.load_file(str(self.svg))
        placement = plotter.placement()
        plotter.set_placement(Placement(**{**placement.as_dict(), "x": 365.0, "y": -8.0}))
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None)
        self.assertTrue(plotter.solution.reachable, plotter.track_status.text())
        paper_z = plotter.place_spins["z"].value()
        for joints in plotter.solution.joints:
            flange = view.model.tcp_pose(dict(zip(names, joints)))[2, 3] * 1000
            self.assertGreater(flange, paper_z + 45)  # The 50 mm pen stays upright.

    def test_line_tolerance_and_corner_stop_settings(self):
        plotter = self.plotter
        self.assertEqual(plotter.tolerance.value(), 0.2)
        self.assertFalse(plotter.corner_stops.isChecked())  # Off by default: no stops on the paper.
        self.assertFalse(plotter.corner_stops.isEnabled())  # Without Blend moves every move stops.
        plotter.continuous.setChecked(True)
        self.assertTrue(plotter.corner_stops.isEnabled())
        set_curve_mode(plotter, "line")
        plotter.load_file(str(self.svg))
        with patch("denso_robot_ui.ui.plotter_tab.build_track", wraps=build_track) as build:
            plotter.tolerance.setValue(0.5)
            plotter.generate_track()
            self.wait_for(lambda: build.called, timeout=30)
            self.assertEqual(build.call_args.kwargs["tolerance"], 0.5)
        self.wait_for(lambda: plotter.worker is None)
        # The square's 90 degree corners: passed through without corner stops, stopped at with them.
        on_paper = lambda: [m.blend for m in plotter.robot_moves(plotter.solution)  # noqa: E731
                            if m.drawing and plotter.track.down[m.point_index]][:-1]
        self.assertTrue(all(on_paper()))
        plotter.corner_stops.setChecked(True)
        self.assertFalse(any(on_paper()))
        self.assertTrue(plotter.sharp_corner.isEnabled())
        plotter.sharp_corner.setValue(95)  # 90 degree corners are no longer sharp: passed through.
        self.assertTrue(all(on_paper()))
        plotter.tolerance.setValue(0.3)
        self.assertIsNone(plotter.track)  # The track depends on the tolerance.
        saved = plotter.settings()
        self.assertEqual((saved["PLOTTER_SIMPLIFY_MM"], saved["PLOTTER_STOP_AT_CORNERS"],
                          saved["PLOTTER_SHARP_CORNER_DEG"]), (0.3, True, 95))

    def test_split_free_curves_angle_is_its_own(self):
        """Split free curves at: where free curves end, apart from the stop angle (user, 2026-12-18)."""
        plotter = self.plotter
        set_curve_mode(plotter, "spline")
        self.assertTrue(plotter.split_curve.isEnabled())
        plotter.load_file(str(self.svg))
        plotter.split_curve.setValue(70); plotter.sharp_corner.setValue(120)
        with patch("denso_robot_ui.ui.plotter_tab.build_track", wraps=build_track) as build:
            plotter.generate_track()
            self.wait_for(lambda: build.called, timeout=30)
            self.assertEqual(build.call_args.kwargs["corner_deg"], 70.0)
        self.wait_for(lambda: plotter.worker is None)
        self.assertIsNotNone(plotter.track)
        plotter.sharp_corner.setValue(100)  # Only the stops: the free curves stay.
        self.assertIsNotNone(plotter.track)
        plotter.split_curve.setValue(60)
        self.assertIsNone(plotter.track)
        self.assertEqual(plotter.settings()["PLOTTER_SPLIT_CURVE_DEG"], 60)
        set_curve_mode(plotter, "line")
        self.assertFalse(plotter.split_curve.isEnabled())
        self.assertIn("Needs Free curves", plotter.split_curve.toolTip())

    def test_corner_rounding_settings(self):
        plotter = self.plotter
        self.assertFalse(plotter.corner_rounding.isChecked())  # Off by default.
        self.assertFalse(plotter.corner_rounding.isEnabled())  # Needs Blend moves.
        self.assertFalse(plotter.corner_pass.isEnabled())
        plotter.continuous.setChecked(True)
        set_curve_mode(plotter, "line")
        plotter.load_file(str(self.svg))
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None)
        on_paper = lambda: [m.blend for m in plotter.robot_moves(plotter.solution)  # noqa: E731
                            if m.drawing and plotter.track.down[m.point_index]][:-1]
        plotter.corner_stops.setChecked(True)
        plotter.corner_rounding.setChecked(True)
        self.assertFalse(plotter.corner_stops.isEnabled())  # Corner rounding replaces the stops.
        self.assertTrue(plotter.corner_pass.isEnabled() and plotter.sharp_corner.isEnabled())
        plotter.corner_pass.setValue(2.0)  # mm: the nearest step is @6 (2.12 mm).
        self.assertEqual(plotter.corner_pass_n.text(), "@6")
        plotter._snap_corner_pass()
        self.assertAlmostEqual(plotter.corner_pass.value(), 2.12)
        self.assertEqual(set(on_paper()), {6})  # The square's 90° corners: @6.
        plotter.sharp_corner.setValue(95)  # No longer sharp: pass motion @P.
        self.assertEqual(set(on_paper()), {True})
        plotter.corner_pass_scope.setCurrentIndex(1)  # Every join.
        self.assertFalse(plotter.sharp_corner.isEnabled())
        self.assertEqual(set(on_paper()), {6})
        saved = plotter.settings()
        self.assertEqual((saved["PLOTTER_CORNER_ROUNDING"], saved["PLOTTER_CORNER_PASS_N"],
                          saved["PLOTTER_CORNER_PASS_ALL"]), (True, 6, True))
        plotter.continuous.setChecked(False)  # Without blending every move stops.
        self.assertFalse(any(on_paper()))
        self.assertFalse(plotter.corner_pass.isEnabled())

    def test_corner_rounding_reaches_the_mock_robot(self):
        # The numeric pass travels through the run engine, the signals and the worker to the client.
        window, plotter = self.window, self.plotter
        window.self_collision_guard.setChecked(False)
        window.speed.setValue(100)
        plotter.continuous.setChecked(True)
        plotter.corner_rounding.setChecked(True)
        plotter.corner_pass.setValue(5 * 0.354)
        set_curve_mode(plotter, "line")
        plotter.load_file(str(self.svg))
        window.connection_button.click()
        self.wait_for(lambda: window.have_state, timeout=10)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None)
        plotter.start_button.click()
        self.wait_for(lambda: window.sequence is None, timeout=60)
        window.client.passes.clear()
        plotter.plot_or_stop()
        self.wait_for(lambda: window.sequence is None, timeout=120)
        self.assertRegex(plotter.track_status.text(), r"^Plot complete in")
        self.assertEqual(window.client.passes.count(5), 3)  # The square's three corners before its end.

    def test_drawing_is_stored_in_settings_and_restored_without_the_file(self):
        self.plotter.load_file(str(self.svg))
        stored = self.plotter.settings()["PLOTTER_WORKSPACE"]
        [entry] = stored["objects"]
        self.assertEqual(entry["name"], "square.svg")
        self.assertEqual(entry["content"].encode(entry["encoding"]), SQUARE_SVG)
        self.svg.unlink()  # The workspace keeps the file's content.
        self.window.close()
        with patch.object(config, "PLOTTER_WORKSPACE", stored, create=True):
            window = UltraWindow(MockRobotClient(), mock=True)
            window.execute_mode.setChecked(True)
            self.assertIsNone(window.plotter.drawing)  # Not in the constructor: the window shows sooner.
            self.app.processEvents()  # The saved drawing loads once the window runs, not in the constructor.
        try:
            self.assertIsNotNone(window.plotter.drawing)
            self.assertIn("square.svg: 1 lines,", window.plotter.file_label.text())  # Size as placed follows.
        finally:
            window.close()
            self.wait_for(lambda: not window.thread.isRunning(), timeout=10)

    def test_move_to_start_and_plot_on_mock_robot(self):
        window, plotter = self.window, self.plotter
        client = window.client
        window.self_collision_guard.setChecked(False)
        window.speed.setValue(100)
        paths = []
        original = client.move_joints

        queue = client.queue_move

        def record(targets, speed, path="joint"):
            paths.append(path)
            return original(targets, speed, path=path)

        def record_queued(*args, **kwargs):
            paths.append(kwargs.get("path", "joint"))
            return queue(*args, **kwargs)

        client.move_joints = record
        client.queue_move = record_queued
        plotter.load_file(str(self.svg))
        window.connection_button.click()
        self.wait_for(lambda: window.have_state, timeout=10)
        self.assertFalse(plotter.can_plot())  # No track yet.
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None)
        self.assertTrue(plotter.solution.reachable, plotter.track_status.text())
        self.assertTrue(plotter.start_button.isEnabled())
        plotter.start_button.click()
        self.assertTrue(plotter.plotting)
        self.assertFalse(plotter.can_plot())
        self.wait_for(lambda: window.sequence is None, timeout=60)
        self.assertEqual(plotter.track_status.text(), "Move to plot start complete")
        # Up, across and down (plotter/start_path.py); the crossing is a joint move.
        to_start = list(paths)
        self.assertIn("joint", to_start)
        self.assertLessEqual(set(to_start), {"joint", "linear"})
        # The same flange pose: the run may turn J6 or flip the wrist to stay near the arm (nearest_wrist).
        from denso_robot_ui.plotter.start_path import NAMES
        model = window.robot_view.model
        reached, planned = (model.tcp_pose(dict(zip(NAMES, [float(v) for v in q[:6]])))
                            for q in (window.snapshot.joints, plotter.solution.joints[0]))
        np.testing.assert_allclose(reached, planned, atol=2e-3)
        view = self.window.robot_view
        view.set_view_mode("2d")  # Straight down at the paper, fitted to the drawing.
        self.assertTrue(view.view.top_down and view.mode_buttons["2d"].isChecked())
        self.assertAlmostEqual(view.view.opts["elevation"], 90.0)
        outline = np.asarray(view._plotter_data["outline"], dtype=float) / 1000.0
        centre = view.view.opts["center"]
        np.testing.assert_allclose([centre.x(), centre.y()], (outline.min(axis=0) + outline.max(axis=0))[:2] / 2,
                                   atol=1e-6)
        from PySide6.QtGui import QMouseEvent
        grabbed = view.view.plane_hit(100, 100)
        for kind, x in ((QMouseEvent.MouseButtonPress, 100), (QMouseEvent.MouseMove, 150)):
            event = QMouseEvent(kind, QPointF(x, 100), QPointF(x, 100), Qt.LeftButton, Qt.LeftButton, Qt.NoModifier)
            (view.view.mousePressEvent if x == 100 else view.view.mouseMoveEvent)(event)
        view.view.mouseReleaseEvent(QMouseEvent(QMouseEvent.MouseButtonRelease, QPointF(150, 100), QPointF(150, 100),
                                                Qt.LeftButton, Qt.NoButton, Qt.NoModifier))
        # The paper follows the mouse: the point grabbed is now under the cursor.
        np.testing.assert_allclose(view.view.plane_hit(150, 100), grabbed, atol=1e-4)
        self.assertAlmostEqual(view.view.opts["elevation"], 90.0)  # Still straight down.
        plotter.plot_or_stop()
        self.assertTrue(plotter.plotting)
        self.assertFalse(plotter.setup_boxes[1].isEnabled())
        self.assertRegex(plotter.progress.label.text(), r"^Plot \d+ % · \d+:\d\d remaining$")
        self.assertFalse(plotter.progress.isHidden())
        # Under the bar: the moves sent to the robot so far (user, 2026-12-29).
        self.assertFalse(plotter.progress.sent_label.isHidden())
        total = len(window.sequence["joints"])
        self.assertRegex(plotter.progress.sent_label.text(), rf"^Sent to the robot: \d+ of {total} moves$")
        shown, sent = [], []
        self.wait_for(lambda: shown.append(plotter.progress.bar.value()) or sent.append(
            plotter.progress.sent_bar.value()) or window.sequence is None, timeout=120)
        self.assertGreater(max(shown), 0)
        self.assertEqual(shown, sorted(shown))  # Never goes back during the run.
        self.assertEqual(sent, sorted(sent))
        self.assertEqual(max(sent), total)  # Every move was sent.
        self.assertTrue(plotter.progress.isHidden())
        self.assertRegex(plotter.track_status.text(), r"^Plot complete in \d+\.\d s$")
        # Already at the start, so the plot is only linear moves: approach, pen down, the
        # rectangle's four sides and the final lift. The square ends above its start, so
        # there is no move back to the start.
        self.assertEqual(paths, to_start + ["linear"] * 7)
        reached = model.tcp_pose(dict(zip(NAMES, [float(v) for v in window.snapshot.joints[:6]])))
        np.testing.assert_allclose(reached, planned, atol=2e-3)  # Back above the start, same pose.
        self.assertTrue(plotter.setup_boxes[1].isEnabled())
        self.assertTrue(self.window.robot_view.plotter_items["sim_trail"].visible())
        # The pen tip's actual track from feedback, along the drawn square.
        self.assertGreater(len(plotter.actual_trail), 5)
        self.assertTrue(self.window.robot_view.plotter_items["actual_trail"].visible())
        drawn = np.array(plotter.actual_trail)
        self.assertLess(np.abs(drawn[:, 2] - plotter.place_spins["z"].value()).min(), 0.5)
        view.set_view_mode("3d")

    def test_progress_after_the_toolpath_was_dropped_is_ignored(self):
        plotter = self.plotter
        plotter.load_file(str(self.svg))
        plotter.generate_track()
        self.wait_for(lambda: isinstance(plotter.worker, TrackWorker), timeout=30)
        worker = plotter.worker
        plotter.invalidate_track("Settings changed")  # E.g. the placement edited while solving.
        errors = []
        with patch.object(sys, "excepthook", lambda *args: errors.append(args)):
            worker.progress.emit(50)  # Queued updates still arrive from the old solve.
            self.app.processEvents()
        self.assertEqual(errors, [])
        self.wait_for(lambda: plotter.worker is None)

    def test_an_error_while_generating_is_not_shown_as_cancelled(self):
        plotter = self.plotter
        plotter.load_file(str(self.svg))
        with patch("denso_robot_ui.ui.plotter_tab.solve_track_best", side_effect=ValueError("no answer")):
            plotter.generate_track()
            self.wait_for(lambda: plotter.worker is None, timeout=30)
        self.assertEqual(plotter.track_status.text(), "Toolpath generation failed: no answer")
        self.assertIsNone(plotter.track)
        plotter.generate_track()
        self.wait_for(lambda: plotter.solution is not None, timeout=60)

    def test_cancel_or_settings_change_while_the_track_builds(self):
        plotter = self.plotter
        plotter.load_file(str(self.svg))
        plotter.generate_track()  # Returns at once: the track builds off the UI thread.
        self.assertIsInstance(plotter.worker, TrackBuilder)
        self.assertEqual(plotter.generate_button.text(), "Cancel")
        plotter.generate_or_cancel()
        self.wait_for(lambda: plotter.worker is None, timeout=30)
        self.assertIsNone(plotter.track)
        self.assertEqual(plotter.track_status.text(), "Toolpath generation cancelled.")
        plotter.generate_track()
        plotter.invalidate_track("Settings changed")  # E.g. the placement edited while building.
        self.wait_for(lambda: plotter.worker is None, timeout=30)
        self.assertIsNone(plotter.track)
        self.assertEqual(plotter.track_status.text(), "Settings changed")

    def test_go_to_start_in_simulate_mode_sets_the_target(self):
        window, plotter = self.window, self.plotter
        plotter.speed_limit.setChecked(False)  # Speeds above the 20% limit.
        window.simulate_mode.setChecked(True)
        plotter.load_file(str(self.svg))
        self.assertFalse(plotter.start_button.isEnabled())  # No toolpath yet.
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None)
        self.assertTrue(plotter.start_button.isEnabled())  # No robot needed in Simulate.
        sent = []
        window.move_requested.connect(lambda *args: sent.append(args))
        window.preview_rate = 20.0  # Play the travel quickly.
        previous = [s.value() for s in window.joint_spins]
        # Draw faster than Travel: as on the robot, joint legs run at the plot's external speed
        # (the faster one), linear legs at Travel (review 2026-12-14).
        plotter.draw_speed.setValue(240.0); plotter.travel_speed.setValue(80.0)  # 30% and 10%.
        calls = []
        original = window._start_preview
        window._start_preview = lambda *args, **kwargs: (calls.append(kwargs), original(*args, **kwargs))[1]
        plotter.start_button.click()
        del window._start_preview
        self.assertEqual((calls[0]["speed"], calls[0]["joint_speed"]), (10.0, 30.0))
        start = plotter.robot_moves(plotter.solution)[0].joints
        np.testing.assert_allclose(window._simulated_target, start, atol=0.01)  # The target is set...
        # ...and the target robot travels there (up, across, down), as the arm would; no jump:
        self.assertIsNotNone(window._preview_move)  # the first frame is the previous pose.
        np.testing.assert_allclose([s.value() for s in window.joint_spins], previous, atol=0.01)
        names = [f"joint{i}" for i in range(1, 7)]
        np.testing.assert_allclose(window._preview_move["planned"][0][0][0], previous, atol=0.01)
        self.wait_for(lambda: window._preview_move is None, timeout=30)
        np.testing.assert_allclose([window.robot_view.target[n] for n in names], start, atol=0.01)
        self.assertEqual(sent, [])
        self.assertIsNone(window.sequence)

    def test_return_to_start_can_be_turned_off(self):
        window, plotter = self.window, self.plotter
        self.assertTrue(plotter.return_to_start.isChecked())  # Default on.
        plotter.return_to_start.setChecked(False)
        self.assertFalse(plotter.settings()["PLOTTER_RETURN_TO_START"])
        line = Path(self.directory.name) / "line.svg"  # Open: it ends away from its start.
        line.write_bytes(b'<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="20mm" '
                         b'viewBox="0 0 40 20"><path d="M 0,0 L 40,20"/></svg>')
        plotter.load_file(str(line))
        window.connection_button.click()
        self.wait_for(lambda: window.have_state, timeout=10)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None)
        names = []
        original = window.start_moves

        def record(kind, labels, *args, **kwargs):
            names[:] = labels
            return original(kind, labels, *args, **kwargs)

        window.start_moves = record
        plotter.plot_or_stop()
        self.assertTrue(names)
        self.assertNotIn("return to start", names)
        window.stop()
        self.wait_for(lambda: window.sequence is None, timeout=30)
        plotter.return_to_start.setChecked(True)
        plotter.plot_or_stop()
        self.assertEqual(names[-1], "return to start")
        window.stop()
        self.wait_for(lambda: window.sequence is None, timeout=30)

    def test_real_plot_saves_its_feedback(self):
        from denso_robot_ui.plotter.recording import analyse
        window, plotter = self.window, self.plotter
        window.self_collision_guard.setChecked(False)
        drawing = Path(self.directory.name) / "line.svg"
        drawing.write_bytes(b'<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="20mm" '
                            b'viewBox="0 0 40 20"><path d="M 5 10 L 35 10"/></svg>')
        plotter.load_file(str(drawing))
        window.connection_button.click()
        self.wait_for(lambda: window.have_state, timeout=10)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=60)
        root = Path(self.directory.name) / "logs"
        with patch("denso_robot_ui.ui.plot_run.LOG_DIR", root):
            window.mock = False  # Only plots on the real robot are recorded.
            try:
                plotter.plot_or_stop()
                self.wait_for(lambda: window.sequence is None, timeout=120)
            finally:
                window.mock = True
        folders = list((root / "plots").glob("*_line"))
        self.assertEqual(len(folders), 1)
        info = json.loads((folders[0] / "run.json").read_text(encoding="utf-8"))
        self.assertEqual(info["drawing"], str(drawing))
        self.assertGreater(info["estimate_s"], 0)
        result = analyse(folders[0])
        self.assertGreater(result["samples"], 3)
        # Simulate and start-only runs are not recorded.
        plotter.run_on_robot(start_only=True)
        self.wait_for(lambda: window.sequence is None, timeout=60)
        self.assertEqual(len(list((root / "plots").glob("*"))), 1)

    def test_continuous_plot_queues_moves_along_a_curve(self):
        window, plotter = self.window, self.plotter
        client = window.client
        window.self_collision_guard.setChecked(False)
        window.speed.setValue(100)
        corners = [(20 + 15 * math.cos(a), 20 + 15 * math.sin(a)) for a in np.radians(np.arange(0, 361, 15))]
        path = "M " + " L ".join(f"{x:.3f},{y:.3f}" for x, y in corners)
        circle = Path(self.directory.name) / "circle.svg"
        circle.write_bytes(f'<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="40mm" '
                           f'viewBox="0 0 40 40"><path d="{path}"/></svg>'.encode())
        plotter.load_file(str(circle))
        plotter.continuous.setChecked(True)
        set_curve_mode(plotter, "line")  # About the chain of straight pieces.
        self.assertTrue(plotter.settings()["PLOTTER_CONTINUOUS"])
        queued = []
        original = client.queue_move
        client.queue_move = lambda *args, **kwargs: (queued.append(args[0]), original(*args, **kwargs))[1]
        window.connection_button.click()
        self.wait_for(lambda: window.have_state, timeout=10)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=60)
        self.assertTrue(plotter.solution.reachable, plotter.track_status.text())
        moves = robot_moves(plotter.track, plotter.solution, continuous=True)
        # The 3D view marks where one line flows into the next without stopping.
        self.assertTrue(window.robot_view.plotter_items["joins"].visible())
        # The estimated pen track: the blended chain, its joins cut a little inside (pen_estimate).
        estimate = window.robot_view._plotter_data["pen_estimate"]
        self.assertTrue(window.robot_view.plotter_items["pen_estimate"].visible())
        drawn = np.vstack([plotter.track.points[i] for i in range(len(plotter.track.points)) if plotter.track.down[i]])
        self.assertEqual(len(estimate), 1)
        low, high = drawn[:, :2].min(0), drawn[:, :2].max(0)
        self.assertTrue((estimate[0][:, :2] >= low - 1e-6).all() and (estimate[0][:, :2] <= high + 1e-6).all())
        plotter.plot_or_stop()
        self.assertTrue(any("continuous" in text for text in window.recent_messages))
        self.wait_for(lambda: window.sequence is None, timeout=120)
        self.assertRegex(plotter.track_status.text(), r"^Plot complete in \d+\.\d s$")
        # Every blended move was sent with pass motion. Moves after a blended one are queued
        # while it runs; if the robot already stopped, the chain restarts from rest.
        self.assertEqual(client.passes.count(True), sum(m.blend for m in moves))
        self.assertGreater(len(queued), 5)
        self.assertLessEqual(len(queued), sum(m.blend or m.ahead for m in moves))
        np.testing.assert_allclose(window.snapshot.joints, plotter.solution.joints[-1], atol=0.1)
        # Stop during a continuous run also drops the queued move.
        plotter.draw_speed.setValue(40)  # 5%.
        plotter.travel_speed.setValue(40)
        count = len(queued)
        plotter.plot_or_stop()
        self.wait_for(lambda: len(queued) > count + 2, timeout=120)
        plotter.plot_or_stop()
        self.assertFalse(plotter.plotting)
        self.wait_for(lambda: client._target is None and not client._queue, timeout=5)

    def test_plot_speeds_and_acceleration(self):
        """Drawing moves get their share of the run's external speed (the faster of the two);
        travel runs at full speed; the plot acceleration applies only during the run."""
        window, plotter = self.window, self.plotter
        plotter.speed_limit.setChecked(False)  # Speeds above the 20% limit.
        client = window.client
        window.self_collision_guard.setChecked(False)
        window.acceleration.setValue(20)
        plotter.load_file(str(self.svg))
        plotter.continuous.setChecked(True)
        plotter.draw_speed.setValue(320)  # 40% of the controller's speed.
        plotter.travel_speed.setValue(640)  # 80%.
        plotter.plot_acceleration.setValue(3300)  # 60% at 55 mm/s² per %.
        speeds, accelerations = [], []
        for name in ("move_joints", "queue_move"):
            original = getattr(client, name)
            setattr(client, name, lambda *args, _original=original, _name=name, **kwargs: (
                speeds.append(args[1] if _name == "move_joints" else args[2]),
                accelerations.append(client.acceleration), _original(*args, **kwargs))[2])
        window.connection_button.click()
        self.wait_for(lambda: window.have_state, timeout=10)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None)
        self.assertTrue(plotter.solution.reachable, plotter.track_status.text())
        moves = robot_moves(plotter.track, plotter.solution, continuous=True)
        plotter.plot_or_stop()
        self.wait_for(lambda: window.sequence is None, timeout=120)
        self.assertRegex(plotter.track_status.text(), r"^Plot complete in ")
        self.assertEqual(client.runs_begun, 1)  # The plot cleared any Stop and restarted the curve numbers.
        self.assertEqual(set(speeds), {80.0})
        self.assertEqual(set(accelerations), {60.0})
        expected = [None if m.path == "joint" else (50.0 if m.drawing else 100.0) for m in moves]
        self.assertEqual(client.shares, expected)
        # Approach; pen down, 4 sides; lift.
        self.assertEqual([m.drawing for m in moves[1:]], [False] + [True] * 5 + [False])
        self.wait_for(lambda: client.acceleration == 20.0, timeout=5)  # Restored after the run.
        saved = plotter.settings()
        self.assertEqual((saved["PLOTTER_DRAW_SPEED_MM_S"], saved["PLOTTER_TRAVEL_SPEED_MM_S"],
                          saved["PLOTTER_ACCELERATION_MM_S2"]), (320.0, 640.0, 3300.0))
        self.assertNotIn("PLOTTER_SIM_SPEED_MM_S", saved)

    def test_command_list_shows_every_request(self):
        from PySide6.QtWidgets import QDialog, QTableWidget
        plotter = self.plotter
        self.window.self_collision_guard.setChecked(False)
        plotter.load_file(str(self.svg))
        self.assertFalse(plotter.commands_button.isEnabled())  # No toolpath yet.
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=120)
        self.assertTrue(plotter.commands_button.isEnabled(), plotter.track_status.text())
        plotter.commands_button.click()
        dialog = next(w for w in plotter.findChildren(QDialog) if w.isVisible())
        table = dialog.findChild(QTableWidget)
        moves = plotter.run_plan()[0]
        self.assertGreaterEqual(table.rowCount(), len(moves) + 1)  # Speed set-up plus at least one per move.
        self.assertEqual(table.item(0, 3).text(), "ExtSpeed")
        self.assertEqual(table.item(table.rowCount() - 1, 0).text(), str(len(moves)))
        dialog.close()

    def test_speeds_in_percent_are_read_as_mm_s(self):
        values = dict(config.__dict__)
        for key in ("PLOTTER_DRAW_SPEED_MM_S", "PLOTTER_TRAVEL_SPEED_MM_S", "PLOTTER_ACCELERATION_MM_S2",
                    "PLOTTER_SAME_SPEED", "PLOTTER_SAME_ACCELERATION", "PLOTTER_SPEED_UNITS"):  # Settings from before these keys.
            values.pop(key, None)
        old = {"PLOTTER_DRAW_SPEED_PERCENT": 10.0, "PLOTTER_TRAVEL_SPEED_PERCENT": 50.0,
               "PLOTTER_ACCELERATION_PERCENT": 20, "PLOTTER_LIMIT_SPEED": False}  # 50%: above the 20% limit.
        with patch.dict(config.__dict__, values | old, clear=True):
            window = UltraWindow(MockRobotClient(), mock=True)
            try:
                tab = window.plotter
                self.assertEqual((tab.draw_speed.value(), tab.travel_speed.value(), tab.plot_acceleration.value()),
                                 (80.0, 400.0, 1100.0))  # 20% at 55 mm/s² per %.
                self.assertEqual(tab.speed_percents(), (10.0, 50.0, 20.0))
            finally:
                window.close()

    def test_speed_limit_caps_fields_and_sliders(self):
        """Limits: Limit speed and acceleration to 20%, on by default (user, 2026-12-18)."""
        from denso_robot_ui.plotter.timing import accel_mm_s2, speed_mm_s
        tab = self.plotter
        self.assertTrue(tab.speed_limit.isChecked())
        self.assertIn(tab.speed_limit, tab.page_boxes["limits"].findChildren(QCheckBox))
        tab.speed_units.setCurrentIndex(tab.speed_units.findData("mm/s"))
        self.assertEqual(tab.draw_speed.maximum(), speed_mm_s(20))
        self.assertEqual(tab.plot_acceleration.maximum(), accel_mm_s2(20))
        slider = next(h.slider for h in tab.spin_sliders if h.spin is tab.draw_speed)
        slider.setValue(slider.maximum())
        self.assertEqual(tab.draw_speed.value(), speed_mm_s(20))
        tab.speed_units.setCurrentIndex(tab.speed_units.findData("%"))
        self.assertEqual((tab.draw_speed.maximum(), tab.travel_speed.maximum(), tab.plot_acceleration.maximum()),
                         (20.0, 20.0, 20.0))
        tab.speed_limit.setChecked(False)
        self.assertEqual(tab.draw_speed.maximum(), 100.0)
        tab.draw_speed.setValue(50); tab.plot_acceleration.setValue(40)
        self.assertFalse(tab.settings()["PLOTTER_LIMIT_SPEED"])
        tab.speed_limit.setChecked(True)  # Values above the limit come down to it.
        self.assertEqual(tab.speed_percents()[0], 20.0)
        self.assertEqual(tab.speed_percents()[2], 20.0)
        self.assertTrue(tab.settings()["PLOTTER_LIMIT_SPEED"])

    def test_speed_units_and_same_speed(self):
        tab = self.plotter
        tab.speed_limit.setChecked(False)  # Speeds above the 20% limit.
        tab.draw_speed.setValue(160); tab.travel_speed.setValue(400); tab.plot_acceleration.setValue(1100)
        tab.speed_units.setCurrentIndex(tab.speed_units.findData("%"))
        self.assertEqual((tab.draw_speed.value(), tab.travel_speed.value(), tab.plot_acceleration.value()),
                         (20.0, 50.0, 20.0))
        self.assertEqual(tab.draw_speed.suffix(), " %")
        self.assertEqual(tab.speed_percents(), (20.0, 50.0, 20.0))
        tab.draw_speed.setValue(25)
        self.assertEqual(tab.speeds_mm_s(), (200.0, 400.0, 1100.0))
        saved = tab.settings()
        self.assertEqual((saved["PLOTTER_DRAW_SPEED_MM_S"], saved["PLOTTER_SPEED_UNITS"]), (200.0, "%"))
        tab.plot_acceleration.setValue(0)  # Auto stays Auto in either units.
        tab.speed_units.setCurrentIndex(tab.speed_units.findData("mm/s"))
        self.assertEqual((tab.draw_speed.value(), tab.travel_speed.value(), tab.plot_acceleration.value()),
                         (200.0, 400.0, 0.0))
        self.assertEqual(tab.draw_speed.suffix(), " mm/s")
        self.assertFalse(tab.travel_at_draw_speed())
        tab.travel_speed.setValue(tab.travel_speed.minimum())  # Below its lowest speed: Same as draw speed.
        self.assertEqual(tab.travel_speed.text(), "Draw")
        self.assertTrue(tab.travel_at_draw_speed())
        tab.draw_speed.setValue(120)
        self.assertEqual(tab.speed_percents()[:2], (15.0, 15.0))
        self.assertTrue(tab.settings()["PLOTTER_SAME_SPEED"])
        tab.speed_units.setCurrentIndex(tab.speed_units.findData("%"))  # Stays so in %.
        self.assertTrue(tab.travel_at_draw_speed())
        self.assertEqual(tab.travel_speed.text(), "Draw")
        tab.travel_speed.setValue(30)
        self.assertFalse(tab.travel_at_draw_speed())
        self.assertEqual(tab.speed_percents()[:2], (15.0, 30.0))
        self.assertFalse(tab.settings()["PLOTTER_SAME_SPEED"])

    def test_acceleration_same_as_draw_speed(self):
        """Plot acceleration below Auto: Same as draw speed, the draw speed's % (user, 2026-12-18)."""
        tab = self.plotter
        tab.speed_limit.setChecked(False)  # Speeds above the 20% limit.
        spin = tab.plot_acceleration
        spin.setValue(0)
        self.assertEqual(spin.text(), "Auto")
        self.assertEqual(tab.speed_percents()[2], 0)
        spin.stepDown()
        self.assertEqual(spin.text(), "Draw")
        self.assertTrue(tab.acceleration_at_draw_speed())
        tab.speed_units.setCurrentIndex(tab.speed_units.findData("%"))
        tab.draw_speed.setValue(5)
        self.assertAlmostEqual(tab.speed_percents()[2], 5.0)
        self.assertEqual(spin.text(), "Draw")  # Kept in %.
        tab.draw_speed.setValue(30)
        self.assertAlmostEqual(tab.speed_percents()[2], 30.0)
        self.assertTrue(tab.settings()["PLOTTER_SAME_ACCELERATION"])
        tab.speed_units.setCurrentIndex(tab.speed_units.findData("mm/s"))
        self.assertTrue(tab.acceleration_at_draw_speed())
        spin.setValue(1100)
        self.assertEqual(spin.text().replace("\u00a0", " "), "1100 mm/s²")
        self.assertFalse(tab.settings()["PLOTTER_SAME_ACCELERATION"])

    def test_move_types_are_checkboxes(self):
        plotter = self.plotter
        self.assertEqual(plotter.curve_mode(), "spline")
        self.assertTrue(plotter.line_moves.isChecked() and plotter.line_moves.isEnabled())
        plotter.line_moves.setChecked(False)  # For testing: drawn lines as free curves too.
        self.assertFalse(plotter.settings()["PLOTTER_LINE_MOVES"])
        plotter.free_curves.setChecked(False)  # Without free curves, lines must be Move L.
        self.assertTrue(plotter.line_moves.isChecked())
        self.assertFalse(plotter.line_moves.isEnabled())
        plotter.free_curves.setChecked(True)
        self.assertTrue(plotter.line_moves.isEnabled())
        plotter.arc_moves.setChecked(False)
        self.assertEqual(plotter.curve_mode(), "spline")  # Arcs become part of the free curves.
        plotter.free_curves.setChecked(False)
        self.assertEqual(plotter.curve_mode(), "line")
        plotter.arc_moves.setChecked(True)
        self.assertEqual(plotter.curve_mode(), "arc")

    def test_settings_rotate_pen_along_line_uses_stay_usable(self):
        """Rotate pen along line uses Sharp corner (pen turns on the spot) and Tolerance (lines
        only); the Move types do nothing with it (2026-12-17: Sharp corner and Tolerance were
        greyed out, the Move types not)."""
        plotter = self.plotter
        plotter.continuous.setChecked(True)
        plotter.corner_stops.setChecked(False); plotter.corner_rounding.setChecked(False)
        set_curve_mode(plotter, "line")
        self.assertFalse(plotter.sharp_corner.isEnabled())  # Nothing uses it.
        plotter.free_curves.setChecked(True)
        self.assertFalse(plotter.tolerance.isEnabled())  # Free curves follow the drawing.
        plotter.tolerance.setValue(0.35)
        self.assertEqual(plotter.tolerance.text(), "N/A")
        self.assertEqual(plotter.tolerance.value(), 0.35)  # Kept for when it is used again.
        # With Free curves, the parts drawn while the pen turns are lines within Tolerance.
        plotter.skip_unreachable.setChecked(True); plotter.turn_drawing.setChecked(True)
        self.assertTrue(plotter.tolerance.isEnabled())
        self.assertEqual(plotter.tolerance.text(), "0.35 mm".replace(".", plotter.tolerance.locale().decimalPoint()))
        plotter.turn_drawing.setChecked(False)
        self.assertFalse(plotter.tolerance.isEnabled())
        plotter.rotate_along.setChecked(True)
        self.assertTrue(plotter.sharp_corner.isEnabled() and plotter.tolerance.isEnabled())
        self.assertFalse(plotter.free_curves.isEnabled() or plotter.arc_moves.isEnabled())
        # No effect tags on the Toolpath page: the card says why (user, 2026-12-18).
        self.assertIsNone(plotter.findChild(QLabel, "tag_free_curves"))
        self.assertIn("Rotate pen along line is on", plotter.free_curves.toolTip())
        plotter.rotate_along.setChecked(False)
        self.assertTrue(plotter.free_curves.isEnabled())
        self.assertNotIn("Rotate pen along line is on", plotter.free_curves.toolTip())
        self.assertIn("Accuracy ↑", plotter.free_curves.toolTip())  # The effect, in the card.
        plotter.continuous.setChecked(False)
        self.assertIn("Needs Blend moves", plotter.corner_rounding.toolTip())
        self.assertIn("Needs Blend moves", plotter.corner_pass.toolTip())  # Also on the fields of its row.

    def test_old_curves_setting_is_read(self):
        values = dict(config.__dict__)
        for key in ("PLOTTER_FREE_CURVES", "PLOTTER_ARC_MOVES"):
            values.pop(key, None)
        for old, expected in (("spline", (True, True)), ("arc", (False, True)), ("line", (False, False))):
            with patch.dict(config.__dict__, values | {"PLOTTER_CURVES": old}, clear=True):
                window = UltraWindow(MockRobotClient(), mock=True)
                try:
                    tab = window.plotter
                    self.assertEqual((tab.free_curves.isChecked(), tab.arc_moves.isChecked()), expected, old)
                finally:
                    window.close()

    def test_path_field_shows_the_whole_file_name(self):
        from denso_robot_ui.ui.path_edit import shortened
        advance = len  # One pixel per character.
        path = "C:/Users/someone/OneDrive/Desktop/Ultra Control/testdata/TestVectorImage_v1.dxf"
        self.assertEqual(shortened(path, 200, advance), path)  # Fits: as it is.
        short = shortened(path, 40, advance)
        self.assertLessEqual(len(short), 40)
        self.assertTrue(short.endswith("/TestVectorImage_v1.dxf") and short.startswith("C:/Us") and "…" in short)
        field = self.plotter.file_edit
        field.setText(path)
        self.assertEqual(field.text(), path)  # The full path, whatever is shown.

    def test_turn_tool_to_its_axis(self):
        """Calibration: Turn tool to its axis sets the Orientation lock to the tool's axis (Simulate:
        the target turns)."""
        from types import SimpleNamespace
        from denso_robot_ui.ui.button_styles import MOVE_COLORS, button_color
        window, plotter = self.window, self.plotter
        # One row, Calibrate on the right (user, 2026-12-18), coloured by mode as the move buttons.
        self.assertIs(plotter.axis_button.parentWidget(), plotter.calibrate_button.parentWidget())
        row = plotter.axis_button.parentWidget().layout()
        self.assertLess(row.indexOf(plotter.axis_button), row.indexOf(plotter.calibrate_button))
        self.assertIn("pen tip", plotter.calibrate_button.toolTip())
        self.assertIn("Orientation", plotter.axis_button.toolTip())
        window.execute_mode.click(); window._update_controls_now()
        for button in (plotter.axis_button, plotter.calibrate_button):
            self.assertEqual(button_color(button), MOVE_COLORS["execute"])
        window.simulate_mode.click(); window._update_controls_now()
        for button in (plotter.axis_button, plotter.calibrate_button):
            self.assertEqual(button_color(button), MOVE_COLORS["simulate"])
        window.axis_down.setCurrentIndex(0)
        with patch.object(window.tool_tab, "tool", SimpleNamespace(down_axis=2)):
            self.plotter.axis_button.click()
        self.assertEqual(window.selected_down_axis(), 2)  # Tool Z down.
        with patch.object(window.tool_tab, "tool", SimpleNamespace(down_axis=None)):
            self.plotter.axis_button.click()
        self.assertIn("Orientation is Free", window.recent_messages[-1])

    def test_number_fields_have_sliders(self):
        """Plotter tab (user, 2026-12-18): a slider left of every number field, the field editable on
        its right; special values in zones at the slider's left end; Pen Z without a slider."""
        from PySide6.QtWidgets import QAbstractSpinBox
        from denso_robot_ui.ui.spin_slider import SpinSlider
        window, plotter = self.window, self.plotter
        self.assertNotIn("Plotter test", [window.tabs.tabText(i) for i in range(window.tabs.count())])
        holders = {s.spin: s for s in plotter.findChildren(SpinSlider)}
        for spin in plotter.findChildren(QAbstractSpinBox):
            if spin.isVisibleTo(plotter) and spin not in (plotter.pen_row.spin, plotter.corner_pass):
                self.assertIn(spin, holders, spin.accessibleName())
                self.assertIs(spin.parentWidget(), holders[spin])  # The field on the slider's right.
                self.assertFalse(spin.isReadOnly())
        self.assertNotIn(plotter.pen_row.spin, holders)
        self.assertIn(plotter.z_row.spin, holders)  # Paper height: the same columns as the other rows.
        self.assertFalse(plotter.z_row.slider.isVisibleTo(plotter))
        self.assertEqual(plotter.z_row.spin.width(), plotter.draw_speed.width())
        self.assertLess(plotter.corner_pass.width(), plotter.draw_speed.width())  # Round corners: its own width,
        self.assertNotIn(plotter.corner_pass, holders)  # and no slider.
        steps = plotter.pen_row.layout()  # The jog steps stay together: the free width is before the Z.
        self.assertIsNotNone(steps.itemAt(steps.indexOf(plotter.pen_row.spin) - 1).spacerItem())
        for button in plotter.pen_row.step_buttons:  # On a line of their own under the Z (a narrower tab).
            self.assertIs(button.parentWidget(), plotter.pen_steps)
        self.assertEqual(plotter.corner_stops.text(), "Stop corners sharper")
        grid = plotter.file_label.parentWidget().layout()  # The object's details under its file's path.
        self.assertEqual(grid.getItemPosition(grid.indexOf(plotter.file_label))[1], 1)
        self.assertTrue(plotter.file_label.wordWrap())
        self.assertIs(grid.itemAtPosition(0, 0).widget(), plotter.object_list)  # Workspace: the list first,
        self.assertEqual(grid.itemAtPosition(3, 0).widget().text(), "File")  # the file under its buttons.
        self.assertFalse(plotter.pen_row.slider.isVisibleTo(plotter))
        row = plotter.axis_button.parentWidget().layout()
        self.assertIsNotNone(row.itemAt(0).spacerItem())  # The buttons at the right edge.
        travel = holders[plotter.travel_speed]
        travel.slider.setValue(0)  # Its zone: Same as draw speed.
        self.assertTrue(plotter.travel_at_draw_speed())
        self.assertEqual(len(travel.slider.zones), 1)
        travel.slider.setValue(travel.slider.maximum())
        self.assertEqual(plotter.travel_speed.value(), plotter.travel_speed.maximum())
        accel = holders[plotter.plot_acceleration]
        self.assertEqual(len(accel.slider.zones), 2)
        accel.slider.setValue(accel.slider.zones[0][0])
        self.assertTrue(plotter.acceleration_at_draw_speed())
        accel.slider.setValue(accel.slider.zones[1][0])
        self.assertEqual(plotter.plot_acceleration.value(), 0.0)  # Auto.
        accel.slider.setValue(accel.slider.zones[1][1] + 1)
        self.assertGreater(plotter.plot_acceleration.value(), 0.0)
        plotter.draw_speed.setValue(plotter.draw_speed.minimum())  # Typed in the field: the slider follows.
        self.assertEqual(holders[plotter.draw_speed].slider.value(), 0)
        tolerance = holders[plotter.tolerance]
        plotter.tolerance.set_not_applicable(True); plotter.tolerance.setEnabled(False); tolerance.refresh()
        self.assertLessEqual(tolerance.slider.value(), tolerance.slider.zones[0][1])
        self.assertFalse(tolerance.slider.isEnabled())
        plotter.tolerance.set_not_applicable(False); plotter.tolerance.setEnabled(True); tolerance.refresh()
        self.assertTrue(tolerance.slider.isEnabled())
        plotter._usable_state()

    def test_tab_layout(self):
        """One page (user, 2026-12-18; sub-tabs before): Workspace (Drawing until 2026-12-29), Calibration, Toolpath, Paper sheet,
        Paper height and pen, Limits; every setting one per row, its card on hover."""
        plotter = self.plotter
        layout_box, speeds, advanced, pen_box, cal_box = plotter.setup_boxes
        self.assertFalse(hasattr(plotter, "sub_tabs"))
        boxes = plotter.page_boxes
        order = [plotter.layout().itemAt(i).widget() for i in range(len(boxes))]
        self.assertEqual(order, [boxes[k] for k in ("workspace", "calibration", "toolpath", "paper", "pen", "limits")])
        self.assertEqual([box.title() for box in order],
                         ["Workspace", "Calibration", "Toolpath", "Paper sheet", "Paper height and pen", "Limits"])
        for widget in (plotter.place_spins["x"], plotter.place_spins["rz"], plotter.scale, plotter.file_edit):
            self.assertTrue(boxes["workspace"].isAncestorOf(widget))
        self.assertTrue(boxes["workspace"].isAncestorOf(plotter.object_list))
        # Calibration: Pen Z (its Z and jog steps), Calibrate, Turn tool to its axis; no Pen axis.
        for widget in (plotter.pen_row, plotter.calibrate_button, plotter.axis_button, *plotter.pen_row.step_buttons):
            self.assertTrue(cal_box.isAncestorOf(widget))
        self.assertFalse(plotter.pen_row.slider.isVisibleTo(plotter) or plotter.pen_axis.isVisibleTo(plotter))
        self.assertFalse(pen_box.isAncestorOf(plotter.pen_row))
        for widget in (plotter.z_row, plotter.place_spins["rx"], plotter.travel_lift, plotter.start_lift):
            self.assertTrue(pen_box.isAncestorOf(widget), widget.accessibleName())
        self.assertTrue(boxes["paper"].isAncestorOf(plotter.paper_size))
        self.assertTrue(boxes["toolpath"].isAncestorOf(speeds) and speeds.isAncestorOf(plotter.draw_speed))
        # Generate toolpath and Go to start: under the scrolling page, always in view.
        holder = self.window.tabs.scroll_area(self.window.tabs.indexOf(plotter))
        self.window.tabs.setCurrentWidget(plotter)
        for button in (plotter.commands_button, plotter.generate_button, plotter.start_button):
            self.assertFalse(holder.isAncestorOf(button))
            self.assertTrue(plotter.footer.isAncestorOf(button) and button.isVisibleTo(self.window))
        for widget in (plotter.tolerance, plotter.sharp_corner, plotter.skip_unreachable,
                       plotter.rotate_along, plotter.show_search):
            self.assertTrue(boxes["toolpath"].isAncestorOf(widget))
        # No ? buttons: a setting's card shows on hovering over its label, field or tag.
        self.assertEqual([b for b in plotter.findChildren(QToolButton) if b.text() == "?"], [])
        cards = [w for w in plotter.findChildren(QWidget) if "<p>" in w.toolTip()]
        self.assertGreaterEqual(len(cards), 2 * 35)
        for widget in (plotter.tolerance, plotter.travel_speed, plotter.free_curves, plotter.place_spins["x"]):
            self.assertIn("<p>", widget.toolTip())
        # The cards wrap into short lines, not one long line each (user, 2026-12-18).
        import html, re
        from denso_robot_ui.ui.setting_help import CARD_LINE_CHARS, PLOTTER_HELP, help_html
        for key in PLOTTER_HELP:
            for line in re.split(r"<br>|</p>", help_html(key)):
                self.assertLessEqual(len(html.unescape(re.sub(r"<[^>]+>", "", line))), CARD_LINE_CHARS, key)
        self.assertTrue(plotter.advanced.isVisibleTo(plotter))
        # Toolpath messages go to the status bar (and the log), not the tab.
        self.assertFalse(plotter.track_status.isVisibleTo(plotter))
        plotter.track_status.setText("Toolpath test message")
        self.assertIn("Toolpath test message", self.window.status_message.text())
        self.assertTrue(plotter.free_curves.isVisibleTo(plotter) and plotter.continuous.isVisibleTo(plotter))
        # No horizontal scroll bar: no scroll area of its own inside the window's tab, so the tab
        # can't get narrower than the widest sub-tab needs (user, 2026-12-17).
        self.assertEqual(plotter.findChildren(QScrollArea), [])
        self.assertGreaterEqual(holder.minimumSizeHint().width(), plotter.minimumSizeHint().width())
        plotter.place_spins["z"].setValue(109.2)
        self.assertAlmostEqual(plotter.place_spins["z"].value(), 109.2)

    def test_plot_draws_curves_as_free_curves(self):
        window, plotter = self.window, self.plotter
        client = window.client
        window.self_collision_guard.setChecked(False)
        oval = Path(self.directory.name) / "oval.svg"  # Not a circle: circles are arcs (Move C).
        oval.write_bytes(b'<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="40mm" '
                         b'viewBox="0 0 40 40"><ellipse cx="20" cy="20" rx="15" ry="10"/></svg>')
        plotter.load_file(str(oval))
        self.assertEqual(plotter.curve_mode(), "spline")  # The default.
        sent = []
        for name in ("move_joints", "queue_move"):
            original = getattr(client, name)
            setattr(client, name, lambda *args, _original=original, **kwargs: (
                sent.append((kwargs.get("path", "joint"), kwargs.get("via"))), _original(*args, **kwargs))[1])
        window.connection_button.click()
        self.wait_for(lambda: window.have_state, timeout=10)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=180)
        self.assertTrue(plotter.solution.reachable, plotter.track_status.text())
        self.assertIn("1 free curves", plotter.track_status.text())
        moves = plotter.robot_moves(plotter.solution)
        plotter.plot_or_stop()
        self.wait_for(lambda: window.sequence is None, timeout=120)
        self.assertRegex(plotter.track_status.text(), r"^Plot complete in ")
        curves = [via for path, via in sent if path == "spline"]
        self.assertEqual(len(curves), 1, (sent and [p for p, _ in sent], list(window.recent_messages)[-12:]))
        expected = next(m.points for m in moves if m.path == "spline")
        np.testing.assert_allclose(np.array(curves[0], float), np.array(expected), atol=1e-9)
        # Defined ahead, while the arm moved to the start.
        self.assertEqual(client.prepared, [len(expected)])

    def test_plot_draws_curves_as_arcs(self):
        window, plotter = self.window, self.plotter
        client = window.client
        window.self_collision_guard.setChecked(False)
        window.speed.setValue(100)
        circle = Path(self.directory.name) / "round.svg"
        circle.write_bytes(b'<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="40mm" '
                           b'viewBox="0 0 40 40"><circle cx="20" cy="20" r="15"/></svg>')
        plotter.load_file(str(circle))
        plotter.continuous.setChecked(True)
        set_curve_mode(plotter, "arc")
        self.assertEqual((plotter.settings()["PLOTTER_FREE_CURVES"], plotter.settings()["PLOTTER_ARC_MOVES"]),
                         (False, True))
        sent = []
        for name in ("move_joints", "queue_move"):
            original = getattr(client, name)
            setattr(client, name, lambda *args, _original=original, **kwargs: (
                sent.append((kwargs.get("path", "joint"), kwargs.get("via"))), _original(*args, **kwargs))[1])
        window.connection_button.click()
        self.wait_for(lambda: window.have_state, timeout=10)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=60)
        self.assertTrue(plotter.solution.reachable, plotter.track_status.text())
        self.assertIn("2 arcs", plotter.track_status.text())
        moves = robot_moves(plotter.track, plotter.solution, continuous=True)
        plotter.plot_or_stop()
        self.wait_for(lambda: window.sequence is None, timeout=120)
        self.assertRegex(plotter.track_status.text(), r"^Plot complete in \d+\.\d s$")
        arcs = [via for path, via in sent if path == "arc"]
        self.assertEqual(len(arcs), 2)
        expected = [m.via for m in moves if m.path == "arc"]

        def same_pose(actual, wanted, atol):  # The run may turn J6 by a whole turn (nearest_wrist).
            difference = np.subtract(np.array(actual, float), np.array(wanted, float))
            difference[..., 5] = (difference[..., 5] + 180.0) % 360.0 - 180.0
            np.testing.assert_allclose(difference, 0.0, atol=atol)
        same_pose(arcs, expected, 1e-9)
        same_pose(window.snapshot.joints[:6], plotter.solution.joints[-1], 0.1)

    def test_plot_keeps_the_arms_flipped_wrist_and_checks_it_first(self):
        """Robot 2026-12-15: with the arm's wrist on the other side, the plot flips its wrist
        (same poses) instead of swinging round; the guard then refused its free curve because
        the flipped plot was not checked in advance. Now it is checked and runs."""
        window, plotter = self.window, self.plotter
        client = window.client
        window.self_collision_guard.setChecked(True)
        window.speed.setValue(100)
        circle = Path(self.directory.name) / "round.svg"
        circle.write_bytes(b'<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="40mm" '
                           b'viewBox="0 0 40 40"><circle cx="20" cy="20" r="15"/></svg>')
        plotter.load_file(str(circle))
        set_curve_mode(plotter, "spline")
        window.connection_button.click()
        self.wait_for(lambda: window.have_state, timeout=10)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=60)
        self.assertTrue(plotter.solution.collision_checked, plotter.track_status.text())
        start = [float(v) for v in plotter.solution.joints[0]]
        offset = -180.0 if start[3] > 0 else 180.0
        flipped = start[:3] + [start[3] + offset, -start[4], start[5] + offset]
        if not (-160.0 <= flipped[3] <= 160.0 and -360.0 <= flipped[5] <= 360.0):
            self.skipTest("this toolpath cannot flip its wrist within the limits")
        client._joints = list(flipped)  # The arm waits with its wrist on the other side.
        self.wait_for(lambda: abs(window.snapshot.joints[4] - flipped[4]) < 0.01, timeout=10)
        sent = []
        original = client.move_joints
        client.move_joints = lambda *args, **kwargs: (sent.append(list(args[0])), original(*args, **kwargs))[1]
        with self.assertLogs("denso_robot_ui.ui.plotter_tab", "INFO") as logs:
            plotter.plot_or_stop()
            self.wait_for(lambda: window.sequence is None, timeout=120)
        self.assertRegex(plotter.track_status.text(), r"^Plot complete in \d+\.\d s$")
        self.assertTrue(any("Flipped wrist checked for self-collision" in line and "clear" in line
                            for line in logs.output), logs.output)
        self.assertLess(sent[0][4] * start[4], 0)  # Sent with the arm's (flipped) J5 sign.

    def test_stop_ends_plot(self):
        window, plotter = self.window, self.plotter
        window.self_collision_guard.setChecked(False)
        plotter.load_file(str(self.svg))
        window.connection_button.click()
        self.wait_for(lambda: window.have_state, timeout=10)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None)
        plotter.plot_or_stop()
        self.assertTrue(plotter.plotting)
        plotter.plot_or_stop()
        self.assertFalse(plotter.plotting)
        self.assertEqual(plotter.track_status.text(), "Plot stopped by user")
        self.wait_for(lambda: window.client._target is None, timeout=5)

    def test_shift_mouse_moves_rotates_and_scales_in_the_view(self):
        plotter, gl_view = self.plotter, self.window.robot_view.view
        plotter.load_file(str(self.svg))
        self.window.show()
        QTest.qWait(50)
        # Look straight down so screen moves map onto the drawing plane.
        gl_view.opts.update(elevation=90, azimuth=0, distance=0.8)
        gl_view.opts["center"].setX(0.3); gl_view.opts["center"].setY(0.0); gl_view.opts["center"].setZ(0.05)
        cx, cy = gl_view.width() / 2, gl_view.height() / 2
        self.assertTrue(plotter.handle_view_mouse("press", FakeMouse(cx, cy)))
        plotter.handle_view_mouse("move", FakeMouse(cx + 40, cy))
        plotter.handle_view_mouse("release", FakeMouse(cx + 40, cy))
        placement = plotter.placement()
        self.assertGreater(np.hypot(placement.x - 300, placement.y), 5)
        self.assertAlmostEqual(placement.z, 50, places=6)
        # Right-drag from near one corner of the square (Shift + drag works on the object) round its centre.
        obj = plotter.selected
        centre, corner = np.array([obj.x, obj.y]), obj.outline()[2]
        start, end = centre + 0.8 * (corner - centre), centre + 0.8 * (obj.outline()[3] - centre)
        z = placement.z / 1000.0
        a, b = (gl_view.screen_point([*(p / 1000.0), z]) for p in (start, end))
        self.assertTrue(plotter.handle_view_mouse("press", FakeMouse(a.x(), a.y(), Qt.RightButton)))
        plotter.handle_view_mouse("move", FakeMouse(b.x(), b.y()))
        plotter.handle_view_mouse("release", FakeMouse(b.x(), b.y()))
        self.assertGreater(abs(plotter.place_spins["rz"].value()), 1)
        self.assertAlmostEqual(plotter.place_spins["rx"].value(), 0, places=3)
        self.assertTrue(plotter.handle_view_mouse("wheel", FakeMouse(cx, cy, wheel=240)))
        self.assertAlmostEqual(plotter.scale.value(), 100 * 1.05 ** 2, places=1)


if __name__ == "__main__":
    unittest.main()
