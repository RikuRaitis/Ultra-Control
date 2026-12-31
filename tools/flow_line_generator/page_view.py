"""The page: the drawing, and the modifiers as handles that can be dragged."""
from __future__ import annotations

import numpy as np
from PySide6.QtCore import QPointF, QRectF, QSignalBlocker, Qt, Signal
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF, QTransform
from PySide6.QtWidgets import QGraphicsItem, QGraphicsScene, QGraphicsView
import shiboken6

HANDLE_PX = 9
COLOURS = {"Pinch": "#c62828", "Spread": "#1565c0", "Push": "#2e7d32", "Fold": "#6a1b9a", "Swirl": "#00796b",
           "Wave": "#b45309", "Calm": "#546e7a"}


def polygon(line):
    """A QPolygonF of an (n, 2) array, without a Python loop."""
    out = QPolygonF()
    out.resize(len(line))
    buffer = shiboken6.VoidPtr(out.data(), len(line) * 16, True)
    np.frombuffer(buffer, dtype=np.float64)[:] = np.ascontiguousarray(line, dtype=np.float64).ravel()
    return out


class DrawingItem(QGraphicsItem):
    """The paper and the pen lines. Kept as a picture, so moving a handle doesn't redraw them."""

    def __init__(self):
        super().__init__()
        self.page, self.polygons, self.width = QRectF(0, 0, 210, 297), [], 0.3
        self.setCacheMode(QGraphicsItem.DeviceCoordinateCache)

    def show_drawing(self, drawing, width):
        self.prepareGeometryChange()
        self.page = QRectF(0, 0, *drawing.page)
        self.polygons = [polygon(line) for line in drawing.lines + drawing.text]
        self.width = width
        self.update()

    def boundingRect(self):
        return self.page.adjusted(-1, -1, 1, 1)

    def paint(self, painter, _option, _widget=None):
        painter.fillRect(self.page, Qt.white)
        painter.setPen(QPen(QColor("#9e9e9e"), 0))
        painter.drawRect(self.page)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setPen(QPen(Qt.black, self.width, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        painter.setClipRect(self.page)
        for line in self.polygons:
            painter.drawPolyline(line)


class HandleItem(QGraphicsItem):
    """One modifier: a dot of the same size at every zoom, with its number."""

    def __init__(self, view, index, modifier):
        super().__init__()
        self.view, self.index, self.kind = view, index, modifier.kind
        self.setFlags(QGraphicsItem.ItemIsMovable | QGraphicsItem.ItemIsSelectable
                      | QGraphicsItem.ItemIgnoresTransformations | QGraphicsItem.ItemSendsGeometryChanges)
        self.setCursor(Qt.SizeAllCursor)
        self.setZValue(2)
        self.setToolTip(f"{index + 1} {modifier.kind}")

    def boundingRect(self):
        size = HANDLE_PX + 3
        return QRectF(-size, -size, 2 * size, 2 * size)

    def shape(self):
        path = QPainterPath()
        path.addEllipse(QPointF(0, 0), HANDLE_PX + 1, HANDLE_PX + 1)
        return path

    def paint(self, painter, _option, _widget=None):
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setPen(QPen(QColor("#ffb300") if self.isSelected() else Qt.white, 3 if self.isSelected() else 1.5))
        painter.setBrush(QColor(COLOURS[self.kind]))
        painter.drawEllipse(QPointF(0, 0), HANDLE_PX, HANDLE_PX)
        font = painter.font()
        font.setPixelSize(10)
        font.setBold(True)
        painter.setFont(font)
        painter.setPen(Qt.white)
        painter.drawText(QRectF(-12, -12, 24, 24), Qt.AlignCenter, str(self.index + 1))

    def itemChange(self, change, value):
        if change == QGraphicsItem.ItemPositionChange and not self.view.filling:
            return QPointF(*self.view.art.place(*self.view.inside(value)))
        if change == QGraphicsItem.ItemPositionHasChanged and not self.view.filling:
            self.view.moved.emit(self.index, *self.view.inside(self.pos()))
        return super().itemChange(change, value)


class AreaItem(QGraphicsItem):
    """The area of the selected modifier, with a line for its angle."""

    def __init__(self):
        super().__init__()
        self.size, self.angle, self.colour, self.has_angle = (0.0, 0.0), 0.0, QColor(), False
        self.setZValue(1)

    def show_modifier(self, modifier, art):
        self.prepareGeometryChange()
        self.setVisible(modifier is not None)
        if modifier is None:
            return
        values = modifier.values
        self.size = values["radius"], values["radius"] * values.get("stretch", 100) / 100.0
        # 0° is straight across the lines.
        self.angle = values.get("angle", 0) + (90 if art["direction"] == "Horizontal" else 0)
        self.has_angle = "angle" in values
        self.colour = QColor(COLOURS[modifier.kind])
        self.setPos(*art.place(values["x"], values["y"]))
        self.setTransform(QTransform.fromScale(*art.scale()))
        self.update()

    def boundingRect(self):
        reach = max(self.size) + 2
        return QRectF(-reach, -reach, 2 * reach, 2 * reach)

    def shape(self):
        return QPainterPath()  # Clicks go through it.

    def paint(self, painter, _option, _widget=None):
        painter.setRenderHint(QPainter.Antialiasing)
        fill = QColor(self.colour)
        fill.setAlpha(28)
        pen = QPen(self.colour, 1.5, Qt.DashLine)
        pen.setCosmetic(True)
        painter.setPen(pen)
        painter.setBrush(fill)
        painter.rotate(self.angle)
        painter.drawEllipse(QPointF(0, 0), *self.size)
        if self.has_angle:
            painter.drawLine(QPointF(0, 0), QPointF(self.size[0], 0))


class PageView(QGraphicsView):
    moved = Signal(int, float, float)      # A handle was dragged or nudged: index, x, y.
    picked = Signal(int)                   # A handle was clicked: index, or -1 for none.
    add_at = Signal(float, float)          # Double-click on the empty page.
    delete_pressed = Signal()

    def __init__(self):
        super().__init__()
        self.setScene(QGraphicsScene(self))
        self.setAccessibleName("Page")
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)  # Wheel zooms, middle button moves.
        self.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setBackgroundBrush(QColor("#d9dbde"))
        self.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
        self.setResizeAnchor(QGraphicsView.AnchorViewCenter)
        self.drawing, self.area = DrawingItem(), AreaItem()
        self.scene().addItem(self.drawing)
        self.scene().addItem(self.area)
        self.area.hide()
        self.handles, self.art = [], None
        self.filling = False
        self._fitted, self._pan = True, None
        self.scene().selectionChanged.connect(self._selection_changed)

    def show_drawing(self, drawing, width):
        old = self.drawing.page.size()
        self.drawing.show_drawing(drawing, width)
        if self.drawing.page.size() != old:
            self.fit()

    def inside(self, place):
        """The modifier's x and y for a place on the screen's page: before Scale and Move, on the page."""
        return tuple(min(max(value, 0.0), size)
                     for value, size in zip(self.art.unplace(place.x(), place.y()), self.art.page_mm()))

    def show_modifiers(self, art, selected, handles=True):
        """Handles for all modifiers, where Scale and Move put them. They are kept when only places
        changed, so a drag goes on."""
        self.art, modifiers = art, art.modifiers
        self.filling = True
        with QSignalBlocker(self.scene()):
            if [m.kind for m in modifiers] != [h.kind for h in self.handles]:
                for handle in self.handles:
                    self.scene().removeItem(handle)
                self.handles = [HandleItem(self, n, m) for n, m in enumerate(modifiers)]
                for handle in self.handles:
                    self.scene().addItem(handle)
            for n, (handle, modifier) in enumerate(zip(self.handles, modifiers)):
                handle.setPos(*art.place(modifier["x"], modifier["y"]))
                handle.setSelected(n == selected)
                handle.setZValue(3 if n == selected else 2)
                handle.setVisible(handles)
        self.filling = False
        shown = handles and 0 <= selected < len(modifiers)
        self.area.show_modifier(modifiers[selected] if shown else None, art)
        self.viewport().update()

    def _selection_changed(self):
        if not self.filling:
            chosen = self.scene().selectedItems()
            self.picked.emit(chosen[0].index if chosen else -1)

    def fit(self):
        self._fitted = True
        page = self.drawing.page
        self.setSceneRect(page.adjusted(-page.width(), -page.height(), page.width(), page.height()))
        self.fitInView(page.adjusted(-6, -6, 6, 6), Qt.KeepAspectRatio)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self._fitted:
            self.fit()

    def wheelEvent(self, event):
        scale = self.transform().m11() * 1.0015 ** event.angleDelta().y()
        if 0.3 <= scale <= 60:
            self._fitted = False
            self.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
            factor = scale / self.transform().m11()
            self.setTransform(QTransform(self.transform()).scale(factor, factor))
        event.accept()

    def mousePressEvent(self, event):
        if event.button() == Qt.MiddleButton:
            self._pan = event.position()
            self.viewport().setCursor(Qt.ClosedHandCursor)
        elif event.button() == Qt.LeftButton:
            super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self._pan is None:
            return super().mouseMoveEvent(event)
        step, self._pan = event.position() - self._pan, event.position()
        self._fitted = False
        self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() - round(step.x()))
        self.verticalScrollBar().setValue(self.verticalScrollBar().value() - round(step.y()))

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MiddleButton:
            self._pan = None
            self.viewport().unsetCursor()
        else:
            super().mouseReleaseEvent(event)

    def mouseDoubleClickEvent(self, event):
        place = self.mapToScene(event.position().toPoint())
        on_handle = isinstance(self.itemAt(event.position().toPoint()), HandleItem)
        if event.button() == Qt.LeftButton and not on_handle and self.drawing.page.contains(place):
            self.add_at.emit(*self.inside(place))

    def keyPressEvent(self, event):
        steps = {Qt.Key_Left: (-1, 0), Qt.Key_Right: (1, 0), Qt.Key_Up: (0, -1), Qt.Key_Down: (0, 1)}
        chosen = [handle for handle in self.handles if handle.isSelected()]
        if event.key() in (Qt.Key_Delete, Qt.Key_Backspace):
            self.delete_pressed.emit()
        elif event.key() in steps and chosen:
            size = 10.0 if event.modifiers() & Qt.ShiftModifier else 1.0
            dx, dy = steps[event.key()]
            chosen[0].setPos(chosen[0].pos() + QPointF(dx * size, dy * size))
        else:
            super().keyPressEvent(event)
