"""Tabs whose pages scroll on their own: the tab bar stays in view and only a page that is
taller than the space scrolls. Pages never scroll sideways; each page's minimum width
sets the panel's minimum width."""
from __future__ import annotations

from PySide6.QtCore import QSize, Qt
from PySide6.QtWidgets import QFrame, QScrollArea, QTabWidget


class PageScroll(QScrollArea):
    """Vertical-only scroll area whose minimum width fits its page and the scroll bar."""

    def __init__(self, page):
        super().__init__()
        self.setWidgetResizable(True)
        self.setFrameShape(QFrame.NoFrame)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setWidget(page)

    def minimumSizeHint(self):
        hint = super().minimumSizeHint()
        page = self.widget()
        width = page.minimumSizeHint().width() + self.verticalScrollBar().sizeHint().width() + 2 * self.frameWidth()
        return QSize(max(hint.width(), width), hint.height())


class ScrollTabs(QTabWidget):
    """QTabWidget that wraps each page in a PageScroll. widget(), currentWidget(),
    indexOf() and setCurrentWidget() work with the pages themselves."""

    def addTab(self, page, title):
        return super().addTab(PageScroll(page), title)

    def _page(self, holder):
        return holder.widget() if isinstance(holder, PageScroll) else holder

    def widget(self, index):
        return self._page(super().widget(index))

    def currentWidget(self):
        return self._page(super().currentWidget())

    def scroll_area(self, index):
        return super().widget(index)

    def indexOf(self, page):
        for index in range(self.count()):
            if super().widget(index) is page or self.widget(index) is page:
                return index
        return -1

    def setCurrentWidget(self, page):
        index = self.indexOf(page)
        if index >= 0:
            self.setCurrentIndex(index)
