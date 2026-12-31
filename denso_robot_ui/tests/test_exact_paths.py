"""Exact free-curve tracks: the drawing's own segments (lines, circular arcs, curves) become
Move L, Move C and Move S without simplifying."""
import io
import math
import unittest

import numpy as np
from scipy.interpolate import CubicSpline

from denso_robot_ui.plotter.drawing import parse_drawing
from denso_robot_ui.plotter.track import (Placement, build_track, curve_bounds, curve_points, place_paths,
                                          robot_moves, runs, smooth_points, stretches, SPLINE_GROWTH,
                                          SPLINE_MAX_STEP_MM, SPLINE_TOLERANCE_MM)
from denso_robot_ui.plotter.solve import TrackSolution

SVG = (b'<svg xmlns="http://www.w3.org/2000/svg" width="100mm" height="100mm" viewBox="0 0 100 100">'
       b'<path d="M 10 10 L 40 10 L 40 40"/>'                      # Two lines, a 90 degree corner.
       b'<path d="M 10 60 A 15 15 0 0 1 40 60"/>'                  # A circular half circle.
       b'<path d="M 50 50 L 60 50 C 70 50 70 70 80 70 L 90 70"/>'  # Line, S-curve, line: all tangent.
       b'</svg>')


def solved(track):
    joints = np.arange(len(track.points) * 6, dtype=float).reshape(-1, 6) * 0.01
    return TrackSolution(joints, np.ones(len(joints), bool), np.zeros(len(joints), bool), [])


def bezier(p0, p1, p2, p3, t):
    t = np.asarray(t)[:, None]
    return (1 - t) ** 3 * p0 + 3 * (1 - t) ** 2 * t * p1 + 3 * (1 - t) * t ** 2 * p2 + t ** 3 * p3


class ReaderTests(unittest.TestCase):
    def test_svg_segments_keep_their_kind(self):
        drawing = parse_drawing("shapes.svg", SVG)
        kinds = [[piece.kind for piece in path] for path in drawing.paths]
        self.assertEqual(kinds, [["line", "line"], ["arc"], ["line", "curve", "line"]])
        arc = drawing.paths[1][0].points
        center = (arc[0] + arc[-1]) / 2
        np.testing.assert_allclose(np.linalg.norm(arc - center, axis=1), 15.0, atol=1e-4)
        np.testing.assert_allclose(drawing.paths[0][0].points, [[10, -10], [40, -10]], atol=1e-4)  # Y up.

    def test_dxf_arcs_are_arcs(self):
        import ezdxf
        doc = ezdxf.new()
        doc.header["$INSUNITS"] = 4
        msp = doc.modelspace()
        msp.add_line((0, 0), (10, 0))
        msp.add_arc((0, 0), 10, 0, 90)
        msp.add_circle((50, 50), 5)
        msp.add_spline([(0, 0), (10, 10), (20, 0), (30, 10)])
        stream = io.StringIO()
        doc.write(stream)
        drawing = parse_drawing("parts.dxf", stream.getvalue().encode())
        # The spline, line and arc meet end to end: one line; the circle is the other.
        kinds = sorted(sorted({piece.kind for piece in path}) for path in drawing.paths)
        self.assertEqual(kinds, [["arc"], ["arc", "curve", "line"]])
        self.assertEqual(len(drawing.strokes), 2)

    def test_lines_meeting_end_to_end_are_one_line(self):
        """An outline kept as separate polylines (TestVectorImage_v1.dxf, 2026-12-10) is
        one line, so the pen does not lift where they meet; reversed ones are turned."""
        import ezdxf
        doc = ezdxf.new()
        doc.header["$INSUNITS"] = 4
        msp = doc.modelspace()
        msp.add_lwpolyline([(0, 0), (0, 40)])
        msp.add_lwpolyline([(0, 50), (0, 40)])  # Drawn the other way.
        msp.add_lwpolyline([(0, 50), (30, 50), (30, 0)])
        msp.add_lwpolyline([(30, 0), (0, 0.005)])  # Closes the outline within 0.01 mm.
        msp.add_line((100, 0), (110, 0))  # Apart: its own line.
        stream = io.StringIO()
        doc.write(stream)
        drawing = parse_drawing("outline.dxf", stream.getvalue().encode())
        self.assertEqual(len(drawing.strokes), 2)
        self.assertEqual(len(drawing.paths), 2)
        outline = max(drawing.strokes, key=len)
        self.assertAlmostEqual(drawing.length_mm, 40 + 10 + 30 + 50 + 30 + 10, places=2)
        steps = np.linalg.norm(np.diff(outline, axis=0), axis=1)
        self.assertLess(steps.max(), 50.01)  # Joined end to end: no jump across the drawing.
        path = max(drawing.paths, key=len)
        for piece, following in zip(path, path[1:]):
            np.testing.assert_allclose(piece.points[-1], following.points[0], atol=0.01)


class MirroredDxfArcTests(unittest.TestCase):
    def test_arc_in_a_mirrored_block_is_where_the_stroke_is(self):
        """Arc points in world coordinates (code review 2026-12-10): a block inserted with
        xscale=-1 used to put the exact-mode arc at the mirrored position."""
        import ezdxf
        doc = ezdxf.new()
        doc.header["$INSUNITS"] = 4  # mm
        block = doc.blocks.new("B")
        block.add_arc((10, 0), 5, 0, 90)
        doc.modelspace().add_blockref("B", (0, 0), dxfattribs={"xscale": -1})
        stream = io.StringIO(); doc.write(stream)
        drawing = parse_drawing("mirrored.dxf", stream.getvalue().encode())
        stroke = drawing.strokes[0]
        arc = drawing.paths[0][0].points
        ends = sorted(map(tuple, np.round([stroke[0], stroke[-1]], 3)))
        self.assertEqual(sorted(map(tuple, np.round([arc[0], arc[-1]], 3))), ends)


class ExactTrackTests(unittest.TestCase):
    def track(self, svg=SVG):
        drawing = parse_drawing("shapes.svg", svg)
        placement = Placement(x=300, y=0, z=50)
        paths = place_paths(drawing.paths, drawing.center, placement)
        return build_track(None, placement.normal(), 30, 5, splines=True, paths3d=paths), paths

    def test_lines_arcs_and_curves_become_l_c_and_s(self):
        track, _ = self.track()
        moves = robot_moves(track, solved(track))
        drawn = [m.path for m in moves if m.drawing and track.down[m.point_index]]
        # 180° in two arcs; the lines joining the S-curve smoothly stay lines.
        self.assertEqual(sorted(drawn), ["arc", "arc", "linear", "linear", "linear", "linear", "spline"])

    def test_smooth_joins_keep_lines_and_arcs_exact(self):
        # A rounded rectangle: four sides and four corner arcs, all tangent.
        svg = (b'<svg xmlns="http://www.w3.org/2000/svg" width="60mm" height="40mm" viewBox="0 0 60 40">'
               b'<rect x="5" y="5" width="50" height="30" rx="5" ry="5"/></svg>')
        track, _ = self.track(svg)
        drawn = [m.path for m in robot_moves(track, solved(track)) if m.drawing and track.down[m.point_index]]
        self.assertNotIn("spline", drawn)
        self.assertEqual(drawn.count("linear"), 4)

    def test_runs_split_a_stretch_by_type(self):
        line, arc, curve = ("line", None), ("arc", None), ("curve", None)
        self.assertEqual([[k for k, _ in run] for run in runs([line, curve, curve, arc, curve, line])],
                         [["line"], ["curve", "curve"], ["arc"], ["curve"], ["line"]])

    def test_runs_of_short_lines_are_refitted_with_arcs_and_lines(self):
        """Robot 2026-12-15 (10.1 #19): a gear of 0.46 mm DXF lines crawled, one Move L per 64 ms."""
        short = lambda x: ("line", np.array([[x, 0.0, 0.0], [x + 0.5, 0.0, 0.0]]))
        long_line = ("line", np.array([[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]]))
        kinds = lambda group: [[k for k, _ in run] for run in runs(group)]
        self.assertEqual(kinds([long_line, short(10), short(10.5), short(11), long_line]),
                         [["line"], ["short", "short", "short"], ["line"]])
        self.assertEqual(kinds([short(0), short(0.5), long_line]), [["line"], ["line"], ["line"]])  # Two: kept.
        # On the paper: a circle drawn as 1 mm lines becomes arcs (Move C), no free curves.
        angles = np.radians(np.linspace(0, 60, 22))
        circle = np.column_stack((20 * np.cos(angles), 20 * np.sin(angles), np.zeros(22)))
        track = build_track(None, [0, 0, 1], 30, 5, splines=True,
                            paths3d=[[("line", circle[i:i + 2]) for i in range(21)]])
        drawn = [m.path for m in robot_moves(track, solved(track)) if m.drawing and track.down[m.point_index]]
        self.assertNotIn("spline", drawn)
        self.assertIn("arc", drawn)
        self.assertLess(len(drawn), 5)

    def test_more_than_20_free_curves_leaves_20_and_refits_the_smallest(self):
        """Robot 2026-12-15 (10.1 #23): the arm waited 53 times for curves defined during the plot."""
        def wave(x, length):
            t = np.linspace(0, 1, 400)
            return [("curve", np.column_stack((x + length * t, 0.1 * length * np.sin(2 * np.pi * t), 0 * t)))]

        def drawn(paths, **options):
            track = build_track(None, [0, 0, 1], 30, 5, splines=True, paths3d=paths, **options)
            return track, [m.path for m in robot_moves(track, solved(track))
                           if m.drawing and track.down[m.point_index]]
        small = [wave(50.0 * k, 8.0) for k in range(25)]
        self.assertEqual(drawn(small[:20])[1].count("spline"), 20)
        track, paths = drawn(small[:24] + [wave(2000.0, 4.0)])
        self.assertEqual(paths.count("spline"), 20)
        self.assertGreater(paths.count("arc"), 0)
        # The 4 mm one is among those refitted, within SHORT_LINE_FIT_MM of the drawing.
        near = track.points[(track.points[:, 0] > 1999) & track.down]
        self.assertLess(np.abs(near[:, 1] - 0.4 * np.sin(2 * np.pi * (near[:, 0] - 2000) / 4)).max(), 0.08)
        self.assertEqual(drawn([wave(50.0 * k, 30.0) for k in range(25)])[1].count("spline"), 25)  # Long: kept.
        self.assertEqual(drawn(small, arc_moves=False)[1].count("spline"), 20)

    def test_corners_come_from_where_segments_meet(self):
        _, paths = self.track()
        by_kind = {tuple(kind for kind, _ in path): path for path in paths}
        self.assertEqual(len(stretches(by_kind[("line", "line")], 40)), 2)  # The 90° corner.
        self.assertEqual(len(stretches(by_kind[("line", "curve", "line")], 40)), 1)  # Tangent joins.
        self.assertEqual(len(stretches(by_kind[("line", "line")], 95)), 1)

    def test_arc_waypoints_lie_on_the_circle(self):
        track, paths = self.track()
        arc = next(points for path in paths for kind, points in path if kind == "arc")
        center = (arc[0] + arc[-1]) / 2
        on_arc = track.points[track.via[track.via >= 0]]
        np.testing.assert_allclose(np.linalg.norm(on_arc - center, axis=1), 15.0, atol=1e-4)

    def test_curve_points_are_on_the_curve_graded_and_close(self):
        controls = [np.array(p, float) for p in ((0, 0, 0), (10, 0, 0), (10, 20, 0), (30, 20, 0))]
        dense = bezier(*controls, np.linspace(0, 1, 20001))
        lead = np.array([[-20.0, 0, 0], [0, 0, 0]])
        points = curve_points([("line", lead), ("curve", dense)])
        gaps = np.linalg.norm(np.diff(points, axis=0), axis=1)
        self.assertLessEqual(gaps.max(), SPLINE_MAX_STEP_MM * 1.3)
        self.assertTrue((gaps[1:] <= SPLINE_GROWTH * gaps[:-1] + 1e-6).all())
        self.assertTrue((gaps[:-1] <= SPLINE_GROWTH * gaps[1:] + 1e-6).all())
        self.assertTrue(any(np.allclose(p, [0, 0, 0]) for p in points))  # The piece boundary.
        # A smooth curve through them stays on the true Bézier (stand-in for the controller's).
        u = np.concatenate([[0], np.cumsum(gaps)])
        smooth = CubicSpline(u, points, axis=0)(np.linspace(0, u[-1], 5000))
        truth = np.vstack([np.linspace(lead[0], lead[1], 20001), dense])
        nearest = np.min(np.linalg.norm(smooth[:, None, :2] - truth[None, ::10, :2], axis=2), axis=1)
        self.assertLess(nearest.max(), SPLINE_TOLERANCE_MM + 0.01)
        self.assertLess(len(points), 40)  # Few points: the controller takes about 10 ms per point.

    def assert_drawn_within_tolerance(self, points, truth):
        """Each Move S piece as the preview draws it against the drawing, both ways."""
        from scipy.spatial import cKDTree
        bounds = curve_bounds(len(points))
        drawn = np.vstack([smooth_points("spline", points[a:b + 1], step=0.02)[0] for a, b in zip(bounds, bounds[1:])])
        self.assertLess(cKDTree(truth).query(drawn)[0].max(), SPLINE_TOLERANCE_MM + 0.01)
        self.assertLess(cKDTree(drawn).query(truth)[0].max(), SPLINE_TOLERANCE_MM + 0.01)

    def test_random_curves_stay_within_tolerance(self):
        # Measured every 0.02 mm, five times finer than curve_points' own check.
        rng = np.random.default_rng(1)
        for size in (1, 5, 30, 5, 30, 30):
            controls = np.column_stack([rng.uniform(-size, size, (4, 2)), np.zeros(4)])
            dense = bezier(*controls, np.linspace(0, 1, 6001))
            with self.subTest(size=size):
                self.assert_drawn_within_tolerance(curve_points([("curve", dense)]), dense)

    def test_closed_curve_is_checked_as_the_preview_draws_it(self):
        t = np.linspace(0, 2 * math.pi, 40001)
        ellipse = np.c_[40 * np.cos(t), 15 * np.sin(t), np.zeros_like(t)]
        points = curve_points([("curve", ellipse)])
        np.testing.assert_allclose(points[-1], points[0], atol=1e-9)
        self.assert_drawn_within_tolerance(points, ellipse)

    def test_long_curve_is_checked_per_move_s_piece(self):
        x = np.linspace(0, 1000, 400001)
        wave = np.c_[x, 3 * np.sin(x / 2), np.zeros_like(x)]
        points = curve_points([("curve", wave)])
        self.assertGreater(len(curve_bounds(len(points))), 2)  # More than one Move S.
        self.assert_drawn_within_tolerance(points, wave)

    def test_circle_is_drawn_with_arcs(self):
        svg = (b'<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="40mm" viewBox="0 0 40 40">'
               b'<circle cx="20" cy="20" r="15"/></svg>')
        track, _ = self.track(svg)
        drawn = [m.path for m in robot_moves(track, solved(track)) if m.drawing and track.down[m.point_index]]
        self.assertEqual(set(drawn), {"arc"})

    def test_without_arc_moves_a_circle_is_one_free_curve(self):
        drawing = parse_drawing("round.svg", b'<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="40mm" '
                                             b'viewBox="0 0 40 40"><circle cx="20" cy="20" r="15"/></svg>')
        placement = Placement(x=300, y=0, z=50)
        track = build_track(None, placement.normal(), 30, 5, splines=True, arc_moves=False,
                            paths3d=place_paths(drawing.paths, drawing.center, placement))
        drawn = [m.path for m in robot_moves(track, solved(track)) if m.drawing and track.down[m.point_index]]
        self.assertEqual(drawn, ["spline"])

    def test_without_line_moves_drawn_lines_are_free_curves(self):
        drawing = parse_drawing("shapes.svg", SVG)
        placement = Placement(x=300, y=0, z=50)
        track = build_track(None, placement.normal(), 30, 5, splines=True, line_moves=False,
                            paths3d=place_paths(drawing.paths, drawing.center, placement))
        moves = robot_moves(track, solved(track))
        drawn = [m.path for m in moves if m.drawing and track.down[m.point_index]]
        self.assertNotIn("linear", drawn)  # The corner's sides and the S-curve's lead lines.
        self.assertIn("linear", [m.path for m in moves if not track.down[m.point_index]])  # Pen moves stay L.

    def test_lines_in_a_free_curve_get_points_along_them(self):
        # Without Lines (L), runs() passes drawn lines on as "curve": long straight sides
        # next to a bend still need points along them, or the curve bulges off the line.
        controls = [np.array(p, float) for p in ((40, 0, 0), (50, 0, 0), (50, 10, 0), (50, 20, 0))]
        bend = bezier(*controls, np.linspace(0, 1, 20001))
        lead, tail = np.array([[0.0, 0, 0], [40, 0, 0]]), np.array([[50.0, 20, 0], [50, 60, 0]])
        group = runs([("line", lead), ("curve", bend), ("line", tail)], lines=False)
        self.assertEqual(len(group), 1)
        points = curve_points(group[0])
        truth = np.vstack([np.linspace(lead[0], lead[1], 4001), bend, np.linspace(tail[0], tail[1], 4001)])
        self.assert_drawn_within_tolerance(points, truth)

    def test_ellipse_is_one_closed_free_curve(self):
        svg = (b'<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="40mm" viewBox="0 0 40 40">'
               b'<ellipse cx="20" cy="20" rx="15" ry="10"/></svg>')
        track, _ = self.track(svg)
        moves = robot_moves(track, solved(track))
        curves = [m for m in moves if m.path == "spline"]
        self.assertEqual(len(curves), 1)
        np.testing.assert_allclose(track.points[curves[0].point_index], track.points[curves[0].spline_start],
                                   atol=1e-9)  # Closed: ends where it starts.
        xy = track.points[track.down][:, :2]  # The drawing lies in a plane of constant Z.
        centre = (xy.min(axis=0) + xy.max(axis=0)) / 2
        np.testing.assert_allclose((((xy - centre) / [15.0, 10.0]) ** 2).sum(axis=1), 1.0, atol=1e-3)


class DisplayCurveTests(unittest.TestCase):
    def test_arcs_and_free_curves_are_drawn_as_curves(self):
        from denso_robot_ui.plotter.track import smooth_points
        centre = np.array([300.0, 0.0, 50.0])
        on_circle = lambda angles, r: np.array([centre + r * np.array([math.cos(a), math.sin(a), 0]) for a in angles])
        dense, index = smooth_points("arc", on_circle((0.0, 0.8, 1.6), 10.0))  # Start, via, end.
        np.testing.assert_allclose(np.linalg.norm(dense - centre, axis=1), 10.0, atol=1e-9)
        self.assertGreater(len(dense), 20)
        self.assertEqual((index[0], index[-1]), (0.0, 2.0))
        dense, index = smooth_points("spline", on_circle(np.linspace(0, 2, 6), 20.0))
        self.assertLess(np.abs(np.linalg.norm(dense - centre, axis=1) - 20.0).max(), 0.05)
        self.assertTrue((np.diff(index) >= 0).all())
        line = np.array([[0.0, 0, 0], [10, 0, 0], [20, 0, 0]])
        np.testing.assert_allclose(smooth_points("linear", line)[0], line)


if __name__ == "__main__":
    unittest.main()
