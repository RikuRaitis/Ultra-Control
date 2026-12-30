"""Tabs whose pages scroll on their own: the tab bar stays in view and only a page that is
taller than the space scrolls. Pages never scroll sideways; each page's minimum width
sets the panel's minimum width. A page may have a footer that stays in view under it.

The tab titles wrap onto more rows when the panel is narrow (user, 2026-12-30: no scroll buttons
beside the titles). Qt's QTabBar has one row only, so it stays hidden and keeps the tabs, their
order and the current tab; TabTitles shows them as buttons in a FlowLayout above the pages."""
from __future__ import annotations

from PySide6.QtCore import QSize, Qt
from PySide6.QtWidgets import QButtonGroup, QFrame, QScrollArea, QTabWidget, QToolButton, QVBoxLayout, QWidget

from .flow_layout import FlowLayout

TITLE_STYLE = """
QToolButton { border: 1px solid palette(mid); border-bottom: none; border-top-left-radius: 4px;
              border-top-right-radius: 4px; padding: 4px 10px; background: palette(button); }
QToolButton:hover:!checked { background: palette(midlight); }
QToolButton:checked { background: palette(highlight); color: palette(highlighted-text); }
"""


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


class TabTitles(QWidget):
    """The tab titles of a QTabWidget as buttons that wrap onto more rows."""

    def __init__(self, tabs):
        super().__init__()
        self.tabs = tabs
        self.setStyleSheet(TITLE_STYLE)
        self.flow = FlowLayout(self, spacing=2, row_spacing=2)
        self.group = QButtonGroup(self)
        self.group.setExclusive(True)
        self.group.idClicked.connect(tabs.setCurrentIndex)
        tabs.currentChanged.connect(self._show_current)
        tabs.tabBar().tabMoved.connect(lambda *_: self.rebuild())

    def buttons(self):
        return self.group.buttons()

    def rebuild(self):
        for button in self.group.buttons():
            self.group.removeButton(button)
            self.flow.removeWidget(button)
            button.deleteLater()
        for index in range(self.tabs.count()):
            button = QToolButton()
            button.setText(self.tabs.tabText(index))  # "&&" shows one "&", as on the tab bar.
            button.setCheckable(True)
            button.setToolTip(self.tabs.tabToolTip(index))
            button.setAccessibleName(button.text().replace("&&", "&"))
            button.setFocusPolicy(Qt.TabFocus)
            self.group.addButton(button, index)
            self.flow.addWidget(button)
        self._show_current(self.tabs.currentIndex())
        self.updateGeometry()

    def _show_current(self, index):
        button = self.group.button(index)
        if button is not None:
            button.setChecked(True)


class ScrollTabs(QTabWidget):
    """QTabWidget that wraps each page in a PageScroll (with `footer`, a PageHolder).
    widget(), currentWidget(), indexOf() and setCurrentWidget() work with the pages
    themselves; scroll_area() gives the PageScroll. Put `titles` (TabTitles) above it: the
    QTabBar is hidden."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.tabBar().hide()
        self.titles = TabTitles(self)

    def addTab(self, page, title, footer=None):
        return super().addTab(PageScroll(page) if footer is None else PageHolder(page, footer), title)

    def tabInserted(self, index):
        super().tabInserted(index)
        self.titles.rebuild()

    def tabRemoved(self, index):
        super().tabRemoved(index)
        self.titles.rebuild()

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
