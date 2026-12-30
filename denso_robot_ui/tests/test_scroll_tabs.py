"""Tab titles that wrap onto more rows (user, 2026-12-30: no scroll buttons beside the titles)."""
import unittest

from PySide6.QtWidgets import QApplication, QLabel, QVBoxLayout, QWidget

from denso_robot_ui.ui.scroll_tabs import ScrollTabs


class TabTitlesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_titles_follow_the_tabs_and_wrap(self):
        side = QWidget(); layout = QVBoxLayout(side)
        tabs = ScrollTabs(); layout.addWidget(tabs.titles); layout.addWidget(tabs, 1)
        names = ["Angles && target", "Plotter", "Text plotting", "Tool", "Points", "Self-motion", "Settings", "Test"]
        pages = [QLabel(name) for name in names]
        for page, name in zip(pages, names):
            tabs.addTab(page, name)
        titles = tabs.titles
        self.assertFalse(tabs.tabBar().isVisibleTo(side))
        self.assertEqual([b.text() for b in titles.buttons()], names)
        self.assertEqual(titles.buttons()[0].accessibleName(), "Angles & target")
        titles.buttons()[2].click()
        self.assertIs(tabs.currentWidget(), pages[2])
        tabs.setCurrentIndex(4)
        self.assertTrue(titles.buttons()[4].isChecked())
        tabs.tabBar().moveTab(0, 7)
        self.assertEqual(titles.buttons()[7].text(), "Angles && target")
        self.assertTrue(titles.buttons()[3].isChecked())  # Points moved to index 3 and is still current.
        side.resize(300, 400); side.show(); self.app.processEvents()
        rows = {b.y() for b in titles.buttons()}
        self.assertGreater(len(rows), 1)  # Narrow: the titles wrap.
        side.resize(1400, 400); self.app.processEvents()
        self.assertEqual(len({b.y() for b in titles.buttons()}), 1)
        side.close()


if __name__ == "__main__":
    unittest.main()
