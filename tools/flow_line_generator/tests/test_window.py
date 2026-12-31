"""The window: fields, handles, undo and files."""
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest import mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from PySide6.QtCore import QPoint, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QMessageBox

from flow_line_generator import svg
from flow_line_generator.presets import PRESET_GROUPS, PRESETS
from flow_line_generator.settings import MODIFIER_TYPES
from flow_line_generator.window import Window


class WindowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.window = Window()
        self.window.show()
        self.app.processEvents()

    def tearDown(self):
        self.window.saved = self.window.art.to_json()
        self.window.close()
        self.window.deleteLater()

    def settle(self):
        self.window._settle()
        self.app.processEvents()

    def test_slider_number_and_live_preview(self):
        window = self.window
        field = window.sliders["key_lines"]
        field.slider.setValue(5)
        self.settle()
        self.assertEqual(field.spin.value(), 5)
        self.assertEqual(len(window.drawing.lines), 5 + 4 * 16)
        field.spin.setValue(6)
        self.assertEqual(field.slider.value(), 6)
        window.live_box.setChecked(False)
        field.spin.setValue(3)
        self.settle()
        self.assertEqual(len(window.drawing.lines), 5 + 4 * 16)
        self.assertIn("press Generate", window.status.text())
        window.generate_button.click()
        self.assertEqual(len(window.drawing.lines), 3 + 2 * 16)

    def test_unused_sliders_are_grey(self):
        window = self.window
        self.assertFalse(window.sliders["smoothness"].slider.isEnabled())
        window.choice_boxes["shape"].setCurrentText("Smooth")
        self.assertTrue(window.sliders["smoothness"].slider.isEnabled())
        self.assertFalse(window.sliders["modifier_strength"].spin.isEnabled())
        window.add_button.click()
        self.assertTrue(window.sliders["modifier_strength"].spin.isEnabled())

    def test_add_drag_and_delete_on_the_page(self):
        window, view = self.window, self.window.view
        place = view.mapFromScene(60, 90)
        QTest.mouseDClick(view.viewport(), Qt.LeftButton, Qt.NoModifier, place)
        self.assertEqual(len(window.art.modifiers), 1)
        self.assertAlmostEqual(window.art.modifiers[0]["x"], 60, delta=1)
        QTest.mousePress(view.viewport(), Qt.LeftButton, Qt.NoModifier, place)
        for step in (10, 25, 40):
            QTest.mouseMove(view.viewport(), place + QPoint(step, step))
            self.app.processEvents()
        QTest.mouseRelease(view.viewport(), Qt.LeftButton, Qt.NoModifier, place + QPoint(40, 40))
        moved = view.mapToScene(place + QPoint(40, 40))
        self.assertAlmostEqual(window.art.modifiers[0]["x"], moved.x(), delta=1)
        self.assertAlmostEqual(window.modifier_fields["y"].spin.value(), moved.y(), delta=1)
        QTest.keyClick(view, Qt.Key_Right)
        self.assertAlmostEqual(window.art.modifiers[0]["x"], moved.x() + 1, delta=1)
        QTest.keyClick(view, Qt.Key_Delete)
        self.assertEqual(window.art.modifiers, [])

    def test_every_type_has_its_fields(self):
        window = self.window
        window.add_button.click()
        for name, kind in MODIFIER_TYPES.items():
            window.type_box.setCurrentText(name)
            self.app.processEvents()
            self.assertEqual(list(window.modifier_fields), [s.key for s in kind.sliders])
            last = window.modifier_fields[kind.sliders[-1].key]
            if name == "Swirl":
                last.box.click()
                self.assertEqual(window.art.modifiers[0]["clockwise"], 0)
            else:
                last.slider.setValue(30)
                self.assertEqual(window.art.modifiers[0][last.setting.key], 30)
        self.assertEqual(window.modifier_fields["x"].spin.maximum(), 210)

    def test_settings_of_one_layer(self):
        window = self.window
        self.assertFalse(window.layer_box.isEnabled())
        window.sliders["layers"].spin.setValue(3)
        self.assertEqual(window.layer_box.count(), 4)
        window.show_layer(1)
        window.sliders["swing"].spin.setValue(30)
        window.choice_boxes["layout"].setCurrentText("Ribbons")
        self.settle()
        self.assertEqual(window.art.layer_values, {1: {"swing": 30, "layout": "Ribbons"}})
        self.assertEqual((window.art["swing"], window.art["layout"]), (4, "Sheet"))
        self.assertTrue(window.sliders["swing"].label.font().bold())
        self.assertFalse(window.sliders["points"].slider.isEnabled())
        self.assertFalse(window.choice_boxes["paper"].isEnabled())
        self.assertFalse(window.text_fields["name"].isEnabled())
        self.assertIn("•", window.layer_box.itemText(2))
        window.show_layer(-1)
        self.assertEqual(window.sliders["swing"].spin.value(), 4)
        self.assertEqual(window.choice_boxes["layout"].currentText(), "Sheet")
        self.assertFalse(window.sliders["swing"].label.font().bold())
        window.show_layer(1)
        self.assertEqual(window.sliders["swing"].spin.value(), 30)
        window.sliders["swing"].spin.setValue(4)  # The shared value: shared again.
        self.assertEqual(window.art.layer_values, {1: {"layout": "Ribbons"}})
        window.reset_layer_button.click()
        self.assertEqual(window.art.layer_values, {})
        self.assertFalse(window.reset_layer_button.isEnabled())
        window.undo()
        self.assertEqual(window.art.layer_values, {1: {"swing": 30, "layout": "Ribbons"}})
        window._preset_chosen(window.preset_box.findText("Flow sheet"))
        self.assertEqual((window.layer, window.layer_box.currentText()), (-1, "All layers"))

    def test_scale_and_move(self):
        window, view = self.window, self.window.view
        window.add_modifier(60, 90)
        window.sliders["scale_x"].spin.setValue(50)
        self.assertEqual(window.sliders["scale_y"].spin.value(), 50)
        window.sliders["scale_y"].slider.setValue(60)
        self.assertEqual(window.art.scale(), (0.6, 0.6))
        window.sliders["scale_linked"].box.click()
        window.sliders["scale_x"].spin.setValue(50)
        window.sliders["move_y"].spin.setValue(20)
        self.assertEqual(window.art.scale(), (0.5, 0.6))
        self.assertEqual(window.art.modifiers[0]["x"], 60)
        handle = view.handles[0]  # Where the artwork is now.
        self.assertAlmostEqual(handle.pos().x(), 105 + (60 - 105) * 0.5)
        self.assertAlmostEqual(handle.pos().y(), 148.5 + (90 - 148.5) * 0.6 + 20)
        view.setFocus()
        QTest.keyClick(view, Qt.Key_Right)  # 1 mm on the page.
        self.assertAlmostEqual(window.art.modifiers[0]["x"], 62)
        QTest.mouseDClick(view.viewport(), Qt.LeftButton, Qt.NoModifier, view.mapFromScene(120, 180))
        self.assertAlmostEqual(window.art.modifiers[1]["x"], 135, delta=2)
        self.assertAlmostEqual(view.handles[1].pos().y(), 180, delta=1)

    def test_undo_and_redo(self):
        window = self.window
        start = window.art.to_json()
        window.scatter_button.click()
        self.settle()
        window.sliders["swing"].spin.setValue(20)  # Not settled yet: Undo takes it back all the same.
        window.undo()
        self.assertEqual(len(window.art.modifiers), 8)
        self.assertEqual(window.sliders["swing"].spin.value(), 4)
        window.undo()
        self.assertEqual(window.art.to_json(), start)
        self.assertFalse(window.undo_action.isEnabled())
        window.redo()
        window.redo()
        self.assertEqual(window.art["swing"], 20)

    def test_surprise_me(self):
        window = self.window
        window.choice_boxes["paper"].setCurrentText("A5")
        window.sliders["line_width"].spin.setValue(0.7)
        before = window.art.to_json()
        window.surprise_action.trigger()
        self.assertNotEqual(window.art.to_json(), before)
        self.assertEqual((window.art["paper"], window.art["line_width"]), ("A5", 0.7))
        self.assertEqual(window.seed_spin.value(), window.art.seed)
        window.undo()
        self.assertEqual(window.art.to_json(), before)

    def test_name_and_artist(self):
        window = self.window
        window.text_fields["name"].setText("Fire")
        window.text_fields["artist"].setText("Åsa ☃")
        self.settle()
        self.assertTrue(window.drawing.text)
        self.assertTrue(window.missing_label.isVisibleTo(window))
        self.assertIn("☃", window.missing_label.text())
        window._preset_chosen(window.preset_box.findText("Fire"))
        window.surprise_me()
        self.assertEqual((window.art["name"], window.text_fields["artist"].text()), ("Fire", "Åsa ☃"))
        window.undo()
        window.undo()
        window.undo()
        self.assertEqual(window.text_fields["name"].text(), "")

    def test_every_preset_is_in_the_list_under_a_heading(self):
        box = self.window.preset_box
        items = [box.model().item(n) for n in range(1, box.count())]
        self.assertEqual([i.text() for i in items if i.isEnabled()], list(PRESETS))
        self.assertEqual([i.text() for i in items if not i.isEnabled()], list(PRESET_GROUPS))
        before = self.window.art.to_json()
        self.window._preset_chosen(box.findText("Nature"))
        self.assertEqual(self.window.art.to_json(), before)

    def test_every_setting_is_in_the_window(self):
        window = self.window
        shown = set(window.sliders) | set(window.choice_boxes) | set(window.text_fields)
        self.assertEqual(shown, set(window.art.values))

    def test_smaller_paper_keeps_modifiers_on_the_page(self):
        window = self.window
        window.add_modifier(200, 290)
        window.choice_boxes["paper"].setCurrentText("A5")
        self.assertEqual((window.art.modifiers[0]["x"], window.art.modifiers[0]["y"]), (148, 210))

    def test_a_hundred_modifiers_at_most(self):
        window = self.window
        window.scatter_count.setValue(100)
        window.scatter_button.click()
        self.assertFalse(window.add_button.isEnabled())
        window.view.add_at.emit(50, 50)
        self.assertEqual(len(window.art.modifiers), 100)

    def test_heavy_drawing_comes_from_the_background(self):
        window = self.window
        window.scatter_count.setValue(60)
        window.scatter_button.click()
        window._quick_draw()
        self.assertEqual(window.drawing.lines and len(window.drawing.lines), 205)
        before = window.drawing
        window._settle()
        self.assertEqual(window.status.text(), "Drawing…")
        for _ in range(400):
            if window.drawing is not before:
                break
            self.app.processEvents()
            time.sleep(0.05)  # Not QTest.qWait: it keeps the other thread from running.
        self.assertTrue(window.drawing is not before)
        self.assertIn("lines", window.status.text())
        shown = window.drawing
        window.draw()
        stale = window.job
        window.clear_button.click()  # The page never goes back to an older drawing.
        window._quick_draw()
        window.worker.submit(int).result(20)  # The older drawing has ended.
        self.app.processEvents()
        self.assertNotEqual(window.job, stale)
        self.assertEqual(len(window.drawing.lines), 205)
        self.assertTrue(window.drawing is not shown)
        self.assertTrue(all(len(line) < 700 for line in window.drawing.lines))

    def test_failed_save_is_reported(self):
        with tempfile.TemporaryDirectory() as folder, mock.patch.object(QMessageBox, "warning") as warning:
            self.assertFalse(self.window.save_file(Path(folder, "missing", "a.svg")))
        warning.assert_called_once()

    def test_save_and_open(self):
        window = self.window
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, "art.svg")
            window.scatter_button.click()
            self.assertTrue(window.isWindowModified())
            self.assertTrue(window.save_file(path))
            self.assertFalse(window.isWindowModified())
            art = window.art.to_json()
            window.clear_button.click()
            self.assertTrue(window.open_file(path))
            self.assertEqual(window.art.to_json(), art)
            self.assertEqual(path.read_text(encoding="utf-8"), svg.to_svg(window.art))
            path.write_text("<svg/>", encoding="utf-8")
            with mock.patch.object(QMessageBox, "warning") as warning:
                self.assertFalse(window.open_file(path))
            warning.assert_called_once()
            self.assertEqual(window.art.to_json(), art)

    def test_closing_asks_about_changes(self):
        window = self.window
        window.add_button.click()
        with mock.patch.object(QMessageBox, "question", return_value=QMessageBox.Cancel):
            self.assertFalse(window.close())
        with mock.patch.object(QMessageBox, "question", return_value=QMessageBox.Discard):
            self.assertTrue(window.close())


if __name__ == "__main__":
    unittest.main()
