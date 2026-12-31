"""A layout that places items in a row and wraps them onto the next line when the
width runs out (Qt's flow layout example). Used where a row of controls should stay on
one line when there is room, without forcing the panel wider."""
from __future__ import annotations

from PySide6.QtCore import QMargins, QPoint, QRect, QSize, Qt
from PySide6.QtWidgets import QHBoxLayout, QLayout, QLabel, QSizePolicy, QWidget


class FlowLayout(QLayout):
    def __init__(self, parent=None, spacing=8, row_spacing=6, justify=False):
        super().__init__(parent)
        self._items = []
        self._spacing, self._row_spacing = spacing, row_spacing
        self._justify = justify  # Every row from the left edge to the right one, the rows about as full.
        self.setContentsMargins(QMargins(0, 0, 0, 0))

    def addItem(self, item):
        self._items.append(item)

    def count(self):
        return len(self._items)

    def itemAt(self, index):
        return self._items[index] if 0 <= index < len(self._items) else None

    def takeAt(self, index):
        return self._items.pop(index) if 0 <= index < len(self._items) else None

    def expandingDirections(self):
        return Qt.Orientation(0)

    def hasHeightForWidth(self):
        return True

    def heightForWidth(self, width):
        return self._arrange(QRect(0, 0, width, 0), apply=False)

    def setGeometry(self, rect):
        super().setGeometry(rect)
        self._arrange(rect, apply=True)

    def sizeHint(self):
        width = sum(item.sizeHint().width() for item in self._items) + self._spacing * max(0, len(self._items) - 1)
        height = max((item.sizeHint().height() for item in self._items), default=0)
        margins = self.contentsMargins()
        return QSize(width + margins.left() + margins.right(), height + margins.top() + margins.bottom())

    def minimumSize(self):
        size = QSize()
        for item in self._items:
            size = size.expandedTo(item.minimumSize())
        margins = self.contentsMargins()
        return size + QSize(margins.left() + margins.right(), margins.top() + margins.bottom())

    def _arrange(self, rect, apply):
        margins = self.contentsMargins()
        area = rect.adjusted(margins.left(), margins.top(), -margins.right(), -margins.bottom())
        y = area.y()
        for number, row in enumerate(self._rows(area.width())):
            if number:
                y += self._row_spacing
            widths = [min(item.sizeHint().width(), area.width()) for item in row]
            free = area.width() - sum(widths) - self._spacing * (len(row) - 1)
            if self._justify and free > 0:
                widths = [width + free * (k + 1) // len(row) - free * k // len(row) for k, width in enumerate(widths)]
            x = area.x()
            for item, width in zip(row, widths):
                if apply:
                    item.setGeometry(QRect(QPoint(x, y), QSize(width, item.sizeHint().height())))
                x += width + self._spacing
            y += max(item.sizeHint().height() for item in row)
        return y - rect.y() + margins.bottom()

    def _rows(self, width):
        """The items in rows no wider than `width`; justified, as few rows as fit, about as full."""
        items = [item for item in self._items if not item.isEmpty()]
        rows = self._wrap(items, width)
        if self._justify and len(rows) > 1:
            low, high = 0, width
            while low < high:  # The narrowest width that still needs no more rows.
                middle = (low + high) // 2
                if len(self._wrap(items, middle)) <= len(rows):
                    high = middle
                else:
                    low = middle + 1
            rows = self._wrap(items, high)
        return rows

    def _wrap(self, items, width):
        rows, used = [], 0
        for item in items:
            wide = item.sizeHint().width()
            if rows and used + self._spacing + wide <= width:
                rows[-1].append(item)
                used += self._spacing + wide
            else:
                rows.append([item])
                used = wide
        return rows


def labelled(text, widget, tooltip=None):
    """A label and a widget kept together as one flow item."""
    box = QWidget()
    row = QHBoxLayout(box)
    row.setContentsMargins(0, 0, 0, 0)
    row.setSpacing(6)
    label = QLabel(text)
    if tooltip:
        label.setToolTip(tooltip)
    row.addWidget(label)
    row.addWidget(widget)
    box.setSizePolicy(QSizePolicy.Maximum, QSizePolicy.Fixed)
    return box
