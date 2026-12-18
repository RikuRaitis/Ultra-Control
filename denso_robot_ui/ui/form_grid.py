"""Settings grids whose columns start at the same place, also across group boxes (2026-12-14).

A settings grid alternates label and field columns: label, field (one pair per row) or label,
field, label, field (two pairs). align_columns gives every label column the width of the widest
label in that column across all the grids, and lets the field columns share the rest equally, so
fields line up from one box to the next. Grids inside boxes of the same width line up exactly.
"""
from PySide6.QtWidgets import QGridLayout, QLabel, QWidget

LABEL_COLUMNS = (0, 2)
FIELD_COLUMNS = (1, 3)


def _label_width(grid, column, kinds=(QLabel,)):
    width = 0
    for index in range(grid.count()):
        row, col, _rows, cols = grid.getItemPosition(index)
        widget = grid.itemAt(index).widget()
        if col == column and cols == 1 and isinstance(widget, kinds) and not widget.isHidden():
            width = max(width, widget.sizeHint().width())
    return width


def align_columns(grids, label_columns=LABEL_COLUMNS, field_columns=FIELD_COLUMNS, kinds=(QLabel,)):
    """Give the label columns of `grids` one width each and the field columns equal stretch.
    `kinds`: the widgets whose width counts in a label column (a checkbox before its field)."""
    grids = [grid for grid in grids if isinstance(grid, QGridLayout)]
    for column in label_columns:
        width = max((_label_width(grid, column, kinds) for grid in grids), default=0)
        for grid in grids:
            grid.setColumnMinimumWidth(column, width)
            grid.setColumnStretch(column, 0)
    for grid in grids:
        for column in field_columns:
            grid.setColumnStretch(column, 1)


def pairs(grid, items, start_row=0, columns=2):
    """Label + widget pairs, `columns` pairs per row. A None label lets the widget span its
    pair; a None item leaves the place empty. Returns the next free row."""
    for index, item in enumerate(items):
        row, column = start_row + index // columns, (index % columns) * 2
        if item is None:
            continue
        label, widget = item
        if label is None:
            grid.addWidget(widget, row, column, 1, 2)
        else:
            if not isinstance(label, QWidget):
                label = QLabel(label)
            grid.addWidget(label, row, column); grid.addWidget(widget, row, column + 1)
    return start_row + (len(items) + columns - 1) // columns
