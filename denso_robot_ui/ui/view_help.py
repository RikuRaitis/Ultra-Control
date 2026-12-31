"""The "?" button's pop-up over the 3D view: every mouse and key control of the view. The
controls themselves are in scene_view.py and pyqtgraph's GLViewWidget (3D camera),
plotter_tab.handle_view_mouse (Shift: paper sheet), workspace_box.py (workspace objects: click, Shift,
Del, Ctrl+Z, Esc) and view_panel.py; keep HELP in step with them."""
from __future__ import annotations

from PySide6.QtCore import QPoint, Qt
from PySide6.QtWidgets import QFrame, QGridLayout, QLabel

from .scene_view import TOP_SNAP_DEG

# (section title, ((control, what it does), ...))
HELP = (
    ("3D view", (
        ("Left-drag", "Orbit"),
        ("Middle-drag", "Pan along the ground"),
        ("Ctrl + left-drag", "Pan across the screen"),
        ("Ctrl + middle-drag", "Pan sideways and up / down"),
        ("Wheel", "Zoom"),
        ("Ctrl + wheel", "Wider or narrower lens"),
        ("Arrow keys", "Orbit (click the view first)"),
        ("3D button again", "Reset the camera"),
        ("X-ray button (box with a line)", "Drawings, toolpaths, surfaces and points show through the robot (on) or hide behind it (off); also in 2D"),
    )),
    ("2D view", (
        ("Left-drag or middle-drag", "Pan"),
        ("Right-drag", "Turn the view"),
        ("Ctrl + right-drag", f"Turn the view in {TOP_SNAP_DEG:g}° steps"),
        ("Wheel", "Zoom at the cursor"),
        ("Click the X compass or 2D again", "Fit the drawing"),
    )),
    ("Workspace objects (3D and 2D, not while simulating or plotting)", (
        ("Click an object", "Select it (empty space: none)"),
        ("Click a point, the paper or a surface", "Select it; its tab shows it too"),
        ("Shift + left-drag on an object", "Move it"),
        ("Shift + right-drag on an object", "Rotate it"),
        ("Shift + wheel", "Scale the object under the cursor (else the selected one)"),
        ("Del", "Delete what is selected (click the view first)"),
        ("Ctrl + Z", "Bring back what was deleted last"),
        ("Esc", "Clear the selection"),
    )),
    ("Paper sheet (3D and 2D, not while simulating)", (
        ("Shift + left-drag on the paper", "Move the paper (outside every object)"),
        ("Shift + right-drag on the paper", "Rotate the paper (outside every object)"),
    )),
    ("View list", (
        ("Click an item", "Show or hide it"),
        ("Right-click an item", "Change its style"),
        ("Click an eye", "Show or hide the group"),
        ("Click a surface's name", "Show or hide that surface (right-click: style of all)"),
        ("Drag the list's title", "Move the list to another corner"),
    )),
)


class ViewHelp(QFrame):
    """Closes on a click anywhere else or Esc."""

    def __init__(self, parent=None):
        super().__init__(parent, Qt.Popup)
        self.setAttribute(Qt.WA_NoMouseReplay)  # A click on "?" while open only closes it.
        self.setObjectName("viewHelp")
        self.setAccessibleName("Mouse and keys")
        self.setStyleSheet("#viewHelp { background: rgb(40, 43, 47); border: 1px solid rgb(95, 100, 106); }"
                           "#viewHelp QLabel { color: rgb(235, 240, 245); }"
                           "#viewHelp QLabel[role='title'] { font-weight: bold; }"
                           "#viewHelp QLabel[role='control'] { color: rgb(255, 204, 64); }")
        grid = QGridLayout(self)
        grid.setContentsMargins(14, 12, 14, 12)
        grid.setHorizontalSpacing(18); grid.setVerticalSpacing(3)
        row = 0
        for title, controls in HELP:
            if row:
                grid.setRowMinimumHeight(row, 8)
                row += 1
            grid.addWidget(self._label(title, "title"), row, 0, 1, 2)
            row += 1
            for control, action in controls:
                grid.addWidget(self._label(control, "control"), row, 0)
                grid.addWidget(self._label(action, "action"), row, 1)
                row += 1

    @staticmethod
    def _label(text, role):
        label = QLabel(text)
        label.setProperty("role", role)
        return label

    def open_under(self, button):
        """Show below `button`, right edges in line, kept on its screen."""
        self.adjustSize()
        corner = button.mapToGlobal(QPoint(button.width(), button.height() + 8))
        screen = button.screen().availableGeometry()
        x = min(corner.x() - self.width(), screen.right() - self.width())
        y = min(corner.y(), screen.bottom() - self.height())
        self.move(max(screen.left(), x), max(screen.top(), y))
        self.show()
