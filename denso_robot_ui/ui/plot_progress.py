"""Plot progress bar drawn over the bottom of the 3D view while the robot plots."""
from PySide6.QtCore import QEvent, Qt
from PySide6.QtWidgets import QFrame, QLabel, QProgressBar, QVBoxLayout

MAX_WIDTH = 480
MARGIN = 12


def remaining_text(seconds):
    seconds = max(0, int(round(seconds)))
    hours, rest = divmod(seconds, 3600)
    minutes, seconds = divmod(rest, 60)
    return f"{hours}:{minutes:02d}:{seconds:02d}" if hours else f"{minutes}:{seconds:02d}"


class PlotProgressOverlay(QFrame):
    """Percent done and time remaining, centred at the bottom of `parent` (the 3D view).
    Mouse events pass through to the view."""

    def __init__(self, parent):
        super().__init__(parent)
        self.setObjectName("plotProgress")
        self.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.setStyleSheet(
            "#plotProgress { background: rgba(40, 43, 47, 200); border-radius: 8px; }"
            "#plotProgress QLabel { color: white; }"
            "#plotProgress QProgressBar { background: rgba(255, 255, 255, 40); border: none; border-radius: 3px; }"
            "#plotProgress QProgressBar::chunk { background: #4a90d9; border-radius: 3px; }")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 6, 10, 8)
        layout.setSpacing(4)
        self.label = QLabel()
        self.bar = QProgressBar()
        self.bar.setRange(0, 1000)
        self.bar.setTextVisible(False)
        self.bar.setFixedHeight(6)
        layout.addWidget(self.label)
        layout.addWidget(self.bar)
        parent.installEventFilter(self)
        self.hide()

    def set_progress(self, title, fraction, remaining_s):
        fraction = min(max(float(fraction), 0.0), 1.0)
        # QProgressBar.setValue repaints at once, which over the 3D view took about 18 ms on the main
        # thread; with updates off it only marks the bar for the next paint (2026-12-17).
        self.bar.setUpdatesEnabled(False)
        self.bar.setValue(int(round(fraction * 1000)))
        self.bar.setUpdatesEnabled(True)
        self.label.setText(self.tr("{title} {percent} % · {remaining} remaining").format(
            title=title, percent=int(fraction * 100), remaining=remaining_text(remaining_s)))
        if self.isHidden():
            self.show()
            self.place()
            self.raise_()

    def place(self):
        parent = self.parentWidget()
        width = min(MAX_WIDTH, max(200, parent.width() - 2 * MARGIN))
        self.resize(width, self.sizeHint().height())
        self.move((parent.width() - width) // 2, parent.height() - self.height() - MARGIN)

    def eventFilter(self, watched, event):
        if watched is self.parentWidget() and event.type() == QEvent.Resize and self.isVisible():
            self.place()
        return False
