"""Exact free-curve tracks: the drawing's own segments (lines, circular arcs, curves) become
Move L, Move C and Move S without simplifying."""
import io
import math
import unittest

import numpy as np
from scipy.interpolate import CubicSpline

from denso_robot_ui.plotter.drawing import parse_drawing
from denso_robot_ui.plotter.track import (Placement, TrackSolution, build_track, curve_points, place_paths,
                                          robot_moves, stretches, SPLINE_GROWTH, SPLINE_MAX_STEP_MM,
                                          SPLINE_TOLERANCE_MM)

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
        kinds = sorted(path[0].kind for path in drawing.paths)
        self.assertEqual(kinds, ["arc", "arc", "curve", "line"])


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
        self.assertEqual(sorted(drawn), ["arc", "arc", "linear", "linear", "spline"])  # 180° in two arcs.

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

    def test_circle_is_one_closed_free_curve(self):
        svg = (b'<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="40mm" viewBox="0 0 40 40">'
               b'<circle cx="20" cy="20" r="15"/></svg>')
        track, _ = self.track(svg)
        moves = robot_moves(track, solved(track))
        curves = [m for m in moves if m.path == "spline"]
        self.assertEqual(len(curves), 1)
        np.testing.assert_allclose(track.points[curves[0].point_index], track.points[curves[0].spline_start],
                                   atol=1e-9)  # Closed: ends where it starts.
        drawn = track.points[track.down]
        # Points are spaced unevenly, so fit the centre (the drawing lies in a plane of constant Z).
        xy = drawn[:, :2]
        solution = np.linalg.lstsq(np.c_[2 * xy, np.ones(len(xy))], (xy ** 2).sum(axis=1), rcond=None)[0]
        np.testing.assert_allclose(np.linalg.norm(xy - solution[:2], axis=1), 15.0, atol=1e-3)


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
