"""Item pictures, and the icon each item gets on the table."""

import os

from PySide6.QtWidgets import QWidget, QLabel, QVBoxLayout, QProgressBar
from PySide6.QtCore import Qt, QVariantAnimation, QEasingCurve
from PySide6.QtGui import QPainter, QPixmap, QColor, QFont, QBrush, QPen

from config_looks import ASSET_MAP

_ASSETS_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "assets")

_base_pixmap_cache: dict[tuple, QPixmap | None] = {}


def load_base_pixmap(item_type, state) -> QPixmap | None:
    """Load (and cache) the image for an item's (type, stage), or None if missing."""
    key = (item_type, state)
    if key in _base_pixmap_cache:
        return _base_pixmap_cache[key]

    pixmap = None
    name = ASSET_MAP.get(item_type, {}).get(state) if item_type else None
    if name:
        path = os.path.join(_ASSETS_DIR, name)
        if os.path.exists(path):
            loaded = QPixmap(path)
            if not loaded.isNull():
                pixmap = loaded

    _base_pixmap_cache[key] = pixmap  # cache the miss too
    return pixmap


def _make_placeholder(tag_id: int, size: int) -> QPixmap:
    """A drawn stand-in (warm circle with the id) used when art is missing."""
    px = QPixmap(size, size)
    px.fill(Qt.transparent)
    p = QPainter(px)
    p.setRenderHint(QPainter.Antialiasing)
    p.setBrush(QBrush(QColor("#dbe4f0")))
    p.setPen(QPen(QColor("#2563eb"), 2))
    p.drawEllipse(2, 2, size - 4, size - 4)
    p.setPen(QColor("#1d4ed8"))
    f = QFont()
    f.setBold(True)
    f.setPointSize(max(8, size // 4))
    p.setFont(f)
    p.drawText(px.rect(), Qt.AlignCenter, str(tag_id))
    p.end()
    return px


class _ItemImage(QLabel):
    """Item picture that paints a colored 'destination' ring on top of itself.

    ring_color is None (no ring), a "#rrggbb" hex string (solid ring), or the
    sentinel "green_yellow" (half-and-half ring for items with two destinations).
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.ring_color = None
        self._ready = False
        self._pulse_alpha = 1.0
        self._pulse = QVariantAnimation(self)
        self._pulse.setKeyValueAt(0.0, 0.3)
        self._pulse.setKeyValueAt(0.5, 1.0)
        self._pulse.setKeyValueAt(1.0, 0.3)
        self._pulse.setDuration(900)
        self._pulse.setLoopCount(-1)
        self._pulse.setEasingCurve(QEasingCurve.InOutSine)
        self._pulse.valueChanged.connect(self._on_pulse)

    def _on_pulse(self, v):
        self._pulse_alpha = float(v)
        self.update()

    def set_ready(self, ready):
        if ready == self._ready:
            return
        self._ready = ready
        if ready:
            self._pulse.start()
        else:
            self._pulse.stop()
            self.update()

    def paintEvent(self, event):
        super().paintEvent(event)
        if self._ready:
            w = 5
            inset = w // 2 + 1
            rect = self.rect().adjusted(inset, inset, -inset, -inset)
            p = QPainter(self)
            p.setRenderHint(QPainter.Antialiasing)
            c = QColor("#22c55e")
            c.setAlphaF(self._pulse_alpha)
            p.setPen(QPen(c, w))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(rect)
            p.end()
            return
        if not self.ring_color:
            return
        w = 4
        inset = w // 2 + 1
        rect = self.rect().adjusted(inset, inset, -inset, -inset)

        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        if self.ring_color == "green_yellow":
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor("#22c55e"), w))
            p.drawArc(rect, 45 * 16, 180 * 16)
            p.setPen(QPen(QColor("#facc15"), w))
            p.drawArc(rect, 225 * 16, 180 * 16)
            p.end()
            return
        else:
            p.setPen(QPen(QColor(self.ring_color), w))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(rect)
        p.end()


class TagIcon(QWidget):
    """A single item on the table: its image, with a thin scan bar underneath."""

    def __init__(self, tag_id: int, parent=None):
        super().__init__(parent)
        self.tag_id = tag_id

        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(3)

        self.img = _ItemImage()
        self.img.setStyleSheet("background-color: rgba(255, 0, 0, 0)")
        self.img.setAlignment(Qt.AlignCenter)

        self.bar = QProgressBar()
        self.bar.setObjectName("ScanBar")
        self.bar.setRange(0, 100)
        self.bar.setTextVisible(False)
        self.bar.setFixedHeight(8)
        self.bar.hide()

        lay.addWidget(self.img)
        lay.addWidget(self.bar)

        self.img_size = 0
        self._appearance = None  # (item_type, state, size, color) currently drawn
        # normalized position on the table (0..1), set by TableView
        self.nx = 0.5
        self.ny = 0.5

    def set_appearance(self, item_type, state, img_size: int, color=None):
        """Pick the image from the item's (type, stage); redraw only on change."""
        key = (item_type, state, img_size, color)
        if key == self._appearance:
            return
        self._appearance = key
        self.img_size = img_size
        self.img.setFixedSize(img_size, img_size)
        self.bar.setFixedWidth(img_size)

        # Colored ring = the station this item should be taken to next.
        self.img.ring_color = color

        base = load_base_pixmap(item_type, state)
        if base is None:
            pm = _make_placeholder(self.tag_id, img_size)
        else:
            pm = base.scaled(
                img_size, img_size, Qt.KeepAspectRatio, Qt.SmoothTransformation
            )
        self.img.setPixmap(pm)
        self.adjustSize()

    def set_ready(self, ready):
        self.img.set_ready(ready)

    def set_progress(self, progress, burning=False, combining=False):
        if progress is None:
            self.bar.hide()
            return
        self.bar.show()
        p = max(0.0, min(1.0, float(progress)))
        self.bar.setValue(int((1.0 - p) * 100) if burning else int(p * 100))
        if self.bar.property("burning") != burning or self.bar.property("combining") != combining:
            self.bar.setProperty("burning", burning)
            self.bar.setProperty("combining", combining)
            self.bar.style().unpolish(self.bar)
            self.bar.style().polish(self.bar)
