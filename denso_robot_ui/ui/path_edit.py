"""A file path field that shows the whole file name (user, 2026-12-18): when the path is too long,
the start of the folders, "…", then the file name ("C:/Users/ab…/drawing.svg"). While the field
has focus it holds the full path, to edit as before. text() is always the full path."""
from __future__ import annotations

from PySide6.QtWidgets import QLineEdit

ELLIPSIS = "…"


def shortened(path, width, advance):
    """`path` fitting `width` pixels (`advance`: text -> pixels): the file name whole, the start
    of the folders before it, "…" between them."""
    if advance(path) <= width:
        return path
    cut = max(path.rfind("/"), path.rfind("\\"))
    folders, name = (path[:cut], path[cut:]) if cut >= 0 else ("", path)
    room = width - advance(ELLIPSIS + name)
    keep = 0
    while keep < len(folders) and advance(folders[:keep + 1]) <= room:
        keep += 1
    return folders[:keep] + ELLIPSIS + name


class PathEdit(QLineEdit):
    def __init__(self, *args):
        super().__init__(*args)
        self._full = super().text()

    def text(self):
        return super().text() if self.hasFocus() else self._full

    def setText(self, text):
        self._full = text
        self._show()

    def _show(self):
        if self.hasFocus():
            shown = self._full
        else:
            room = self.contentsRect().width() - self.textMargins().left() - self.textMargins().right() - 8
            shown = shortened(self._full, room, self.fontMetrics().horizontalAdvance)
        if shown != super().text():
            super().setText(shown)
            self.setCursorPosition(0)

    def focusInEvent(self, event):
        super().setText(self._full)
        super().focusInEvent(event)

    def focusOutEvent(self, event):
        self._full = super().text()
        super().focusOutEvent(event)
        self._show()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._show()
