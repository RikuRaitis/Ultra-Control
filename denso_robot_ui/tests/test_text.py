"""Text plotting (Text tab, plotter/text.py; user, 2026-12-18)."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import unittest
from unittest.mock import patch

import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtGui import QTextCursor
from PySide6.QtWidgets import QApplication

from denso_robot_ui import config
from denso_robot_ui.plotter.drawing import parse_drawing
from denso_robot_ui.plotter.text import (FAMILIES, OUTLINE, Paragraph, Run, from_settings, layout, load_font,
                                         to_settings, to_svg)
from denso_robot_ui.plotter.text_fill import FILL_INSET_MM, FILLS, _edges, distance, fill_strokes, winding
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.ui.ultra_window import UltraWindow


class TextLayoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_every_font_has_ascii_and_a_cap_height(self):
        for family, files in FAMILIES.items():
            for name in filter(None, files):
                glyphs, cap, base = load_font(name)
                self.assertTrue(all(chr(c) in glyphs for c in range(32, 127)), name)
                self.assertGreater(cap, 0, name)

    def test_size_is_the_capital_height(self):
        result = layout([Paragraph([Run("H", size_mm=12.5)])])
        self.assertAlmostEqual(result.height_mm, 12.5, places=6)
        wide = layout([Paragraph([Run("HHHH", size_mm=5)])]).width_mm
        self.assertAlmostEqual(layout([Paragraph([Run("HHHH", size_mm=50)])]).width_mm, 10 * wide, places=6)

    def test_lines_alignment_and_accents(self):
        result = layout([Paragraph([Run("Hyvää päivää, Åke!")]),
                         Paragraph([Run("x", size_mm=10)], "right")])
        self.assertEqual(result.missing, "")
        points = np.vstack(result.strokes)
        self.assertAlmostEqual(points[:, 0].min(), 0.0)
        self.assertAlmostEqual(points[:, 1].min(), 0.0)
        self.assertAlmostEqual(points[:, 0].max(), result.width_mm)
        self.assertGreater(result.height_mm, 10 * 1.6)  # Two lines.
        self.assertEqual(layout([Paragraph([Run("€")])]).missing, "€")  # Drawn as ?.

    def test_bold_italic_and_outline(self):
        plain = layout([Paragraph([Run("Il")])])
        slanted = layout([Paragraph([Run("Il", italic=True)])])
        self.assertGreater(slanted.width_mm, plain.width_mm)
        self.assertGreater(len(layout([Paragraph([Run("Il", bold=True)])]).strokes), len(plain.strokes))
        outline = layout([Paragraph([Run("O", family=OUTLINE + "Arial", size_mm=20)])])
        self.assertTrue(outline.strokes)
        self.assertTrue(all(np.allclose(s[0], s[-1]) for s in outline.strokes))  # Closed outlines.

    def test_svg_loads_as_a_drawing_in_mm(self):
        result = layout([Paragraph([Run("Ultra Control", size_mm=8)])])
        drawing = parse_drawing("Text.svg", to_svg(result))
        self.assertEqual(len(drawing.strokes), len(result.strokes))
        corners = np.vstack([np.asarray(s, float)[:, :2] for s in drawing.strokes])
        np.testing.assert_allclose(corners.max(axis=0) - corners.min(axis=0),
                                   (result.width_mm, result.height_mm), atol=0.01)

    def test_settings_round_trip(self):
        paragraphs = [Paragraph([Run("a", "Serif", 4.0, True, False), Run("b", "Script", 6.0)], "center")]
        restored, spacing = from_settings(to_settings(paragraphs, 1.3))
        self.assertEqual((restored, spacing), (paragraphs, 1.3))
        self.assertEqual(from_settings({"paragraphs": [{"runs": [{}]}]}), ([], 1.0))


# The user's own Plotter workspace stays out of these tests.
NO_WORKSPACE = {"PLOTTER_WORKSPACE": None, "PLOTTER_DRAWING": None, "PLOTTER_FILE": "", "PLOTTER_TOOLPATH": None}


def _square(low, high, clockwise=False):
    points = np.array([(low, low), (high, low), (high, high), (low, high), (low, low)], float)
    return points[::-1] if clockwise else points


class FillTests(unittest.TestCase):
    """Fill patterns inside outline letters (plotter/text_fill.py; user, 2026-12-29)."""

    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def assert_inside(self, strokes, polygons, margin=FILL_INSET_MM):
        edges = _edges(polygons)
        for stroke in strokes:
            dense = np.vstack([a + np.linspace(0, 1, 20)[:, None] * (b - a) for a, b in zip(stroke[:-1], stroke[1:])])
            self.assertTrue((winding(dense[1:-1], edges) != 0).all())  # The ends may lie on the outline.
            self.assertGreaterEqual(distance(stroke[[0, -1]], edges).min(), margin * 0.99 - 1e-9)

    def test_every_pattern_stays_inside_a_square(self):
        square = [_square(0.0, 10.0)]
        for fill in FILLS[1:]:
            strokes = fill_strokes(square, fill, 1.0, 30.0)
            self.assertTrue(strokes, fill)
            self.assert_inside(strokes, square)
        self.assertEqual(fill_strokes(square, "none"), [])

    def test_hatch_lines_run_one_way(self):
        """No joins between fill lines (user, 2026-12-29: they made a zigzag): every hatch line is
        its own stroke, all drawn in the same direction."""
        square = [_square(0.0, 10.0)]
        for angle in (0.0, 30.0, 135.0):
            strokes = fill_strokes(square, "hatch", 1.0, angle)
            directions = np.array([(s[-1] - s[0]) / np.linalg.norm(s[-1] - s[0]) for s in strokes])
            self.assertTrue(all(len(s) == 2 for s in strokes))
            np.testing.assert_allclose(directions, np.tile(directions[0], (len(strokes), 1)), atol=1e-9)
        rows = np.unique(np.round(np.vstack(fill_strokes(square, "hatch", 1.0, 0.0))[:, 1], 6))
        np.testing.assert_allclose(np.diff(rows), 1.0, atol=1e-9)  # Horizontal lines 1 mm apart.
        self.assertEqual(len(rows), 9)  # y 1 to 9: the lines at 0 and 10 are on the outline.

    def test_inset_is_the_users_setting(self):
        """Fill lines run up to the outline by default (user, 2026-12-30); Inset moves their ends in."""
        square = [_square(0.0, 10.0)]
        self.assertEqual(FILL_INSET_MM, 0.0)
        flush = fill_strokes(square, "hatch", 1.0, 0.0)
        self.assertAlmostEqual(min(s[:, 0].min() for s in flush), 0.0, places=6)
        inset = fill_strokes(square, "hatch", 1.0, 0.0, 0.5)
        self.assert_inside(inset, square, 0.5)
        self.assertAlmostEqual(min(s[:, 0].min() for s in inset), 0.5, delta=0.05)
        saved = to_settings([Paragraph([Run("A", OUTLINE + "Arial", 20.0, fill="hatch", fill_inset_mm=0.4)])], 1.0)
        self.assertEqual(from_settings(saved)[0][0].runs[0].fill_inset_mm, 0.4)
        del saved["paragraphs"][0]["runs"][0]["fill_inset_mm"]  # Saved before the setting existed.
        self.assertEqual(from_settings(saved)[0][0].runs[0].fill_inset_mm, 0.0)

    def test_the_hole_stays_empty(self):
        ring = [_square(0.0, 20.0), _square(6.0, 14.0, clockwise=True)]  # An O: the inner outline turns back.
        for fill in FILLS[1:]:
            strokes = fill_strokes(ring, fill, 1.0, 45.0)
            self.assert_inside(strokes, ring)
            points = np.vstack(strokes)
            hole = (points > 6.0 + FILL_INSET_MM * 0.99 + 1e-6) & (points < 14.0 - FILL_INSET_MM * 0.99 - 1e-6)
            self.assertFalse(hole.all(axis=1).any(), fill)

    def test_outline_letters_filled_one_by_one(self):
        font = OUTLINE + "Arial"
        plain = layout([Paragraph([Run("OH", family=font, size_mm=20)])])
        filled = layout([Paragraph([Run("O", family=font, size_mm=20, fill="hatch"),
                                    Run("H", family=font, size_mm=20)])])
        self.assertGreater(len(filled.strokes), len(plain.strokes))
        self.assertAlmostEqual(filled.width_mm, plain.width_mm, places=3)
        closed = [s for s in filled.strokes if np.allclose(s[0], s[-1])]
        self.assertEqual(len(closed), len(plain.strokes))  # The outlines are unchanged.
        self.assertFalse(np.allclose(filled.strokes[0][0], filled.strokes[0][-1]))  # Fill before outline.
        o_outline = [s for s in closed if s[:, 0].max() < plain.width_mm / 2]
        self.assert_inside([s for s in filled.strokes if not np.allclose(s[0], s[-1])], o_outline)
        single = layout([Paragraph([Run("OH", size_mm=20, fill="solid")])])  # Single-line: no fill.
        self.assertEqual(len(single.strokes), len(layout([Paragraph([Run("OH", size_mm=20)])]).strokes))

    def test_fill_settings(self):
        paragraphs = [Paragraph([Run("a", OUTLINE + "Arial", 30.0, fill="wave", fill_spacing_mm=2.0,
                                     fill_angle_deg=10.0), Run("b", OUTLINE + "Arial", 30.0)])]
        self.assertEqual(from_settings(to_settings(paragraphs, 1.0))[0], paragraphs)
        old = {"paragraphs": [{"runs": [{"text": "a", "family": "Sans"}]}]}  # Saved before fill.
        self.assertEqual(from_settings(old)[0][0].runs[0].fill, "none")
        bad = {"paragraphs": [{"runs": [{"text": "a", "fill": "zebra"}]}]}
        self.assertEqual(from_settings(bad)[0][0].runs[0].fill, "none")


class TextTabTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        with patch.object(config, "TEXT_PLOT", None, create=True), patch.multiple(config, create=True, **NO_WORKSPACE):
            self.window = UltraWindow(MockRobotClient(), mock=True)
        self.tab = self.window.text_tab

    def tearDown(self):
        self.window.close()

    def test_styles_and_send_to_plotter(self):
        tab = self.tab
        self.assertIn("Text plotting", [self.window.tabs.tabText(i) for i in range(self.window.tabs.count())])
        tab.editor.setFocus()
        tab.size.setValue(5.0)
        tab.editor.insertPlainText("Small")
        tab.editor.textCursor().insertBlock()
        tab.size.setValue(20.0)
        tab.bold.setChecked(True)
        tab.family.setCurrentText("Serif")
        tab.aligns.button(1).click()  # Centre.
        tab.editor.insertPlainText("Big")
        paragraphs = tab.paragraphs()
        self.assertEqual([[r.text for r in p.runs] for p in paragraphs], [["Small"], ["Big"]])
        small, big = paragraphs[0].runs[0], paragraphs[1].runs[0]
        self.assertEqual((small.family, small.size_mm, small.bold), ("Sans", 5.0, False))
        self.assertEqual((big.family, big.size_mm, big.bold, paragraphs[1].align), ("Serif", 20.0, True, "center"))
        tab.refresh()
        self.assertIn("mm", tab.status.text())
        tab.send_button.click()  # Add to workspace.
        plotter = self.window.plotter
        self.assertEqual([o.name for o in plotter.objects], ["Text: Small Big"])
        self.assertEqual(plotter.objects[0].kind, "text")
        length = sum(np.linalg.norm(np.diff(s, axis=0), axis=1).sum() for s in tab.result.strokes)
        self.assertAlmostEqual(plotter.drawing.length_mm, length, delta=0.01 * length)  # Touching strokes join.
        self.assertEqual(self.window.tabs.tabText(self.window.tabs.currentIndex()), "Plotter")
        [entry] = plotter.settings()["PLOTTER_WORKSPACE"]["objects"]
        self.assertEqual((entry["name"], entry["kind"]), ("Text: Small Big", "text"))
        self.assertTrue(tab.update_button.isVisibleTo(tab))  # The added text is the one Update changes.
        saved = tab.settings()["TEXT_PLOT"]
        self.assertEqual(from_settings(saved)[0], paragraphs)

    def test_fill_letter_by_letter(self):
        tab = self.tab
        tab.editor.setFocus()
        tab.editor.insertPlainText("abc")
        self.assertFalse(tab.fill.isEnabled())  # Single-line font.
        cursor = tab.editor.textCursor()
        cursor.select(QTextCursor.Document)
        tab.editor.setTextCursor(cursor)
        tab.family.setCurrentText("Outline font")
        self.assertTrue(tab.fill.isEnabled())
        cursor.setPosition(1)
        cursor.setPosition(2, QTextCursor.KeepAnchor)  # The b.
        tab.editor.setTextCursor(cursor)
        tab.fill.setCurrentIndex(FILLS.index("cross-hatch"))
        tab.fill_spacing.setValue(2.5)
        runs = tab.paragraphs()[0].runs
        self.assertEqual([(r.text, r.fill) for r in runs], [("a", "none"), ("b", "cross-hatch"), ("c", "none")])
        self.assertEqual(runs[1].fill_spacing_mm, 2.5)
        cursor.setPosition(2)
        tab.editor.setTextCursor(cursor)  # The toolbar follows the cursor.
        self.assertEqual(tab.fill.currentData(), "cross-hatch")
        self.assertEqual(from_settings(tab.settings()["TEXT_PLOT"])[0], tab.paragraphs())

    def test_restores_saved_text(self):
        saved = to_settings([Paragraph([Run("Hei", "Gothic", 7.0, False, True)], "right")], 1.5)
        self.window.close()
        with patch.object(config, "TEXT_PLOT", saved, create=True), patch.multiple(config, create=True, **NO_WORKSPACE):
            self.window = UltraWindow(MockRobotClient(), mock=True)
        tab = self.window.text_tab
        self.assertEqual(tab.paragraphs(), [Paragraph([Run("Hei", "Gothic", 7.0, False, True)], "right")])
        self.assertEqual(tab.line_spacing.value(), 1.5)
        self.assertTrue(tab.preview.result.strokes)


if __name__ == "__main__":
    unittest.main()
