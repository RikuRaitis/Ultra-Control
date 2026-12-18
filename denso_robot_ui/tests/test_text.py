"""Text plotting (Text tab, plotter/text.py; user, 2026-12-18)."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import unittest
from unittest.mock import patch

import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication

from denso_robot_ui import config
from denso_robot_ui.plotter.drawing import parse_drawing
from denso_robot_ui.plotter.text import (FAMILIES, OUTLINE, Paragraph, Run, from_settings, layout, load_font,
                                         to_settings, to_svg)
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


class TextTabTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        with patch.object(config, "TEXT_PLOT", None, create=True):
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
        tab.send_button.click()
        plotter = self.window.plotter
        self.assertEqual(plotter.drawing.name, "Text.svg")
        length = sum(np.linalg.norm(np.diff(s, axis=0), axis=1).sum() for s in tab.result.strokes)
        self.assertAlmostEqual(plotter.drawing.length_mm, length, delta=0.01 * length)  # Touching strokes join.
        self.assertEqual(self.window.tabs.tabText(self.window.tabs.currentIndex()), "Plotter")
        self.assertEqual(plotter.settings()["PLOTTER_DRAWING"]["name"], "Text.svg")
        saved = tab.settings()["TEXT_PLOT"]
        self.assertEqual(from_settings(saved)[0], paragraphs)

    def test_restores_saved_text(self):
        saved = to_settings([Paragraph([Run("Hei", "Gothic", 7.0, False, True)], "right")], 1.5)
        self.window.close()
        with patch.object(config, "TEXT_PLOT", saved, create=True):
            self.window = UltraWindow(MockRobotClient(), mock=True)
        tab = self.window.text_tab
        self.assertEqual(tab.paragraphs(), [Paragraph([Run("Hei", "Gothic", 7.0, False, True)], "right")])
        self.assertEqual(tab.line_spacing.value(), 1.5)
        self.assertTrue(tab.preview.result.strokes)


if __name__ == "__main__":
    unittest.main()
