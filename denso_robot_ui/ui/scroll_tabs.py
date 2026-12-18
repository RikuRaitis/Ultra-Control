"""Tabs whose pages scroll on their own: the tab bar stays in view and only a page that is
taller than the space scrolls. Pages never scroll sideways; each page's minimum width
sets the panel's minimum width. A page may have a footer that stays in view under it."""
from __future__ import annotations

from PySide6.QtCore import QSize, Qt
from PySide6.QtWidgets import QFrame, QScrollArea, QTabWidget, QVBoxLayout, QWidget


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


class PageHolder(QWidget):
    """A PageScroll with a footer under it that does not scroll."""

    def __init__(self, page, footer):
        super().__init__()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        self.scroll = PageScroll(page)
        layout.addWidget(self.scroll, 1)
        layout.addWidget(footer)


class ScrollTabs(QTabWidget):
    """QTabWidget that wraps each page in a PageScroll (with `footer`, a PageHolder).
    widget(), currentWidget(), indexOf() and setCurrentWidget() work with the pages
    themselves; scroll_area() gives the PageScroll."""

    def addTab(self, page, title, footer=None):
        return super().addTab(PageScroll(page) if footer is None else PageHolder(page, footer), title)

    def _page(self, holder):
        if isinstance(holder, PageHolder):
            return holder.scroll.widget()
        return holder.widget() if isinstance(holder, PageScroll) else holder

    def widget(self, index):
        return self._page(super().widget(index))

    def currentWidget(self):
        return self._page(super().currentWidget())

    def scroll_area(self, index):
        holder = super().widget(index)
        return holder.scroll if isinstance(holder, PageHolder) else holder

    def indexOf(self, page):
        for index in range(self.count()):
            if super().widget(index) is page or self.widget(index) is page:
                return index
        return -1

    def setCurrentWidget(self, page):
        index = self.indexOf(page)
        if index >= 0:
            self.setCurrentIndex(index)
