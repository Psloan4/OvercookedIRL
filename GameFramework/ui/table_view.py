"""The table drawn to scale: the station zones, with item icons on top."""

from PySide6.QtWidgets import (
    QWidget, QLabel, QVBoxLayout, QHBoxLayout,
    QSizePolicy, QGraphicsOpacityEffect,
)
from PySide6.QtCore import Qt, QRect, QTimer
from PySide6.QtGui import QPainter, QColor, QBrush, QPen

from ui.item_icons import TagIcon
from config import TABLE_CM, TABLE_REGION, STATION_DEFS
from config_looks import STATION_COLORS


class StationZone(QWidget):
    """
    A station drawn as a region on the table (not a separate card). Shows the
    station name, a READY/SCANNING pill, and a corner line with the detected
    tags + current item stage.
    """

    def __init__(self, station_name: str, parent=None):
        super().__init__(parent)
        self.station_name = station_name
        self.setObjectName("StationZone")
        self.setAttribute(Qt.WA_StyledBackground, True)

        self.zone_color = None      # signature station colour (set by TableView)
        self._scanning = False
        self._reset_flash = False

        lay = QVBoxLayout(self)
        lay.setContentsMargins(12, 10, 12, 10)
        lay.setSpacing(4)

        top = QHBoxLayout()
        top.setContentsMargins(0, 0, 0, 0)

        self.name = QLabel(f"{station_name}")
        self.name.setObjectName("ZoneName")

        # Player-presence glyph for gated stations (2a/2b). Hidden for stations
        # that don't require a player; dimmed when the player has stepped away.
        self.player_glyph = QLabel("\N{STANDING PERSON}")
        self.player_glyph.setObjectName("PlayerGlyph")
        self.player_glyph.setAlignment(Qt.AlignCenter)
        self._glyph_opacity = QGraphicsOpacityEffect(self.player_glyph)
        self.player_glyph.setGraphicsEffect(self._glyph_opacity)
        self.player_glyph.hide()

        self.pill = QLabel("READY")
        self.pill.setObjectName("PillReady")
        self.pill.setAlignment(Qt.AlignCenter)

        top.addWidget(self.name)
        top.addStretch(1)
        top.addWidget(self.player_glyph)
        top.addWidget(self.pill)

        # corner info (detected tags + item stage) pinned to the bottom-left
        self.info = QLabel("")
        self.info.setObjectName("ZoneInfo")
        self.info.setWordWrap(True)
        self.info.setAlignment(Qt.AlignLeft | Qt.AlignBottom)

        lay.addLayout(top)
        lay.addStretch(1)
        lay.addWidget(self.info)

        self.normalized_rect = (0.0, 0.0, 1.0, 1.0)  # set by TableView
        self._restyle()

    @staticmethod
    def _rgba(hex_color: str, alpha: float) -> str:
        h = hex_color.lstrip("#")
        r, g, b = int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16)
        return f"rgba({r}, {g}, {b}, {alpha})"

    def set_zone_color(self, color):
        self.zone_color = color
        self._restyle()

    def _restyle(self):
        """Tint the zone with its station colour, emphasised by scan/reset state."""
        # Zones only ever take a solid hex; fall back to neutral for anything else.
        color = self.zone_color if str(self.zone_color or "").startswith("#") else "#c4cdda"
        if self._reset_flash:
            border, bg = "2px solid #dc2626", self._rgba("#dc2626", 0.18)
        elif self._scanning:
            border, bg = f"2px solid {color}", self._rgba(color, 0.30)
        else:
            border, bg = f"1px solid {color}", self._rgba(color, 0.12)
        self.setStyleSheet(
            f"QWidget#StationZone {{ background: {bg}; border: {border}; border-radius: 12px; }}"
        )

    def _set_pill(self, scanning: bool, gated: bool, present: bool):
        # "STEP IN" takes priority: a gated station with no player can't scan.
        if gated and not present:
            new_obj, text = "PillNoPlayer", "STEP IN"
        elif scanning:
            new_obj, text = "PillScan", "SCANNING"
        else:
            new_obj, text = "PillReady", "READY"

        if self.pill.objectName() != new_obj:
            self.pill.setObjectName(new_obj)
            self.pill.setText(text)
            self.pill.style().unpolish(self.pill)
            self.pill.style().polish(self.pill)

        if self._scanning != scanning:
            self._scanning = scanning
            self._restyle()

    def _set_player_glyph(self, gated: bool, present: bool):
        if not gated:
            self.player_glyph.hide()
            return
        self.player_glyph.show()
        # Solid when a player is standing here; faded when they've stepped away.
        self._glyph_opacity.setOpacity(1.0 if present else 0.25)

    def _flash_reset(self):
        """Briefly outline the zone red to show a scan was lost to leaving."""
        self._reset_flash = True
        self._restyle()
        QTimer.singleShot(600, self._clear_reset_flash)

    def _clear_reset_flash(self):
        self._reset_flash = False
        self._restyle()

    def update_status(self, status: dict, item_handler):
        scans = status.get("scans") or {}
        gated = status.get("gated", False)
        present = status.get("player_present", True)

        self._set_pill(len(scans) > 0, gated, present)
        self._set_player_glyph(gated, present)

        if status.get("reset_by_player"):
            self._flash_reset()

        lines = []
        if scans:
            lines.append(f"Scanning: {len(scans)}")
        ids = status.get("ids")
        if ids:
            lines.append(f"Tags: {list(ids)}")
    #For Debugging purposes, will likely be removed later
        combine_ready = status.get("combine_ready")
        if combine_ready:
            lines.append(f"Ready to combine: {list(combine_ready.keys())}")
    #-----
        self.info.setText("\n".join(lines))

    def reset(self):
        self._set_pill(False, False, True)
        self._clear_reset_flash()
        self.player_glyph.hide()
        self.info.setText("")


class TableView(QWidget):
    """
    Draws the physical table to scale, splits it into the station zones (from
    STATION_DEFS), and places item icons where their tags actually are.
    Positions arrive as normalized (0..1) table coordinates, so this widget
    never needs to know about cameras or pixels.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("TableView")
        self.setAttribute(Qt.WA_StyledBackground, True)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        self._aspect = TABLE_CM[0] / TABLE_CM[1]
        self._icons: dict[int, TagIcon] = {}
        self._table_rect = QRect()

        # Station zones, positioned from STATION_DEFS mapped through TABLE_REGION
        # into normalized table coordinates (same space the tags map into).
        tx, ty, tw, th = TABLE_REGION
        self._zones: dict[str, StationZone] = {}
        for d in STATION_DEFS:
            zone = StationZone(d["name"], self)
            zone.set_zone_color(STATION_COLORS.get(d["id"]))
            zone.normalized_rect = (
                (d["x"] - tx) / tw,
                (d["y"] - ty) / th,
                d["w"] / tw,
                d["h"] / th,
            )
            self._zones[d["id"]] = zone
            zone.show()

    def _compute_table_rect(self) -> QRect:
        """Largest rectangle matching the real table's aspect, centered."""
        margin = 18
        avail_w = max(1, self.width() - 2 * margin)
        avail_h = max(1, self.height() - 2 * margin)

        if avail_w / avail_h > self._aspect:
            th = avail_h
            tw = int(th * self._aspect)
        else:
            tw = avail_w
            th = int(tw / self._aspect)

        tx = (self.width() - tw) // 2
        ty = (self.height() - th) // 2
        return QRect(tx, ty, tw, th)

    def paintEvent(self, event):
        self._table_rect = self._compute_table_rect()
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setBrush(QBrush(QColor("#eef2f8")))   # light blue-gray tabletop
        p.setPen(QPen(QColor("#c4cdda"), 3))
        p.drawRoundedRect(self._table_rect, 14, 14)
        p.end()
        self._reposition()

    def update_tags(self, render_list: list[dict]):
        """
        render_list: [{"id": int, "nx": float, "ny": float, "progress": float|None}]
        Creates/updates/removes icons to match exactly what's on the table.
        """
        self._table_rect = self._compute_table_rect()
        icon_size = max(28, int(self._table_rect.width() * 0.09))

        seen = set()
        for entry in render_list:
            tid = entry["id"]
            seen.add(tid)

            icon = self._icons.get(tid)
            if icon is None:
                icon = TagIcon(tid, self)
                self._icons[tid] = icon
                icon.show()

            icon.set_appearance(entry.get("type"), entry.get("state"), icon_size, entry.get("color"))
            icon.set_progress(entry.get("progress"), entry.get("burning", False), entry.get("combining", False))
            icon.set_ready(entry.get("ready", False))
            icon.nx = entry["nx"]
            icon.ny = entry["ny"]
            icon.raise_()  # keep items above the station zones

        for tid in list(self._icons.keys()):
            if tid not in seen:
                self._icons[tid].deleteLater()
                del self._icons[tid]

        self._reposition()

    def update_stations(self, statuses: dict[str, dict], item_handler):
        """statuses: {station id: status_dict} — drives each zone's pill/info."""
        for station_id, zone in self._zones.items():
            if station_id in statuses:
                zone.update_status(statuses[station_id], item_handler)

    def _reposition(self):
        r = self._table_rect

        gap = 3
        for zone in self._zones.values():
            nx, ny, nw, nh = zone.normalized_rect
            zone.setGeometry(
                int(r.x() + nx * r.width()) + gap,
                int(r.y() + ny * r.height()) + gap,
                max(1, int(nw * r.width()) - 2 * gap),
                max(1, int(nh * r.height()) - 2 * gap),
            )

        for icon in self._icons.values():
            cx = r.x() + icon.nx * r.width()
            cy = r.y() + icon.ny * r.height()
            x = int(cx - icon.width() / 2)
            y = int(cy - icon.img_size / 2)  # center the image on the point
            icon.move(x, y)

    def reset(self):
        for icon in self._icons.values():
            icon.deleteLater()
        self._icons.clear()
        for zone in self._zones.values():
            zone.reset()
        self.update()
