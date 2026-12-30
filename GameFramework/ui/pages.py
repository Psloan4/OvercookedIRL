"""The three pages of the main window: start, game and end."""

from PySide6.QtWidgets import QWidget, QLabel, QVBoxLayout, QHBoxLayout, QPushButton
from PySide6.QtCore import Qt

from ui.final_window import FinalStationWindow
from ui.orders import OrderRail
from ui.table_view import TableView
from config_cameras import DELIVERY_REGION


def fmt_mmss(seconds: int) -> str:
    seconds = max(0, int(seconds))
    m = seconds // 60
    s = seconds % 60
    return f"{m}:{s:02d}"


class StartPage(QWidget):
    def __init__(self, on_start_clicked):
        super().__init__()
        outer = QVBoxLayout(self)
        outer.setContentsMargins(32, 32, 32, 32)
        outer.setSpacing(28)

        title = QLabel("OvercookedIRL")
        title.setObjectName("Title")
        title.setStyleSheet("font-size: 140px; font-weight: 900;")
        outer.addWidget(title)

        subtitle = QLabel("Press Start to begin a 2-minute round.")
        subtitle.setObjectName("Subtitle")
        subtitle.setStyleSheet("font-size: 56px; font-weight: 700;")
        outer.addWidget(subtitle)

        outer.addStretch(1)

        btn = QPushButton("START ROUND")
        btn.clicked.connect(on_start_clicked)
        btn.setStyleSheet("font-size: 52px; font-weight: 900; padding: 22px 32px;")
        btn.setFixedHeight(140)
        outer.addWidget(btn)


class EndPage(QWidget):
    def __init__(self, on_restart_clicked):
        super().__init__()
        outer = QVBoxLayout(self)
        outer.setContentsMargins(32, 32, 32, 32)
        outer.setSpacing(28)

        title = QLabel("TIME’S UP!")
        title.setObjectName("Title")
        title.setStyleSheet("font-size: 140px; font-weight: 900;")
        outer.addWidget(title)

        score_card = QWidget()
        score_card.setObjectName("Card")
        score_card.setAttribute(Qt.WA_StyledBackground, True)

        score_layout = QVBoxLayout(score_card)
        score_layout.setContentsMargins(28, 28, 28, 28)
        score_layout.setSpacing(10)

        score_label = QLabel("FINAL SCORE")
        score_label.setObjectName("HudLabel")
        score_label.setStyleSheet(
            "font-size: 44px; font-weight: 900; letter-spacing: 2px;"
        )

        self.final_score_value = QLabel("0")
        self.final_score_value.setObjectName("HudValue")
        self.final_score_value.setStyleSheet("font-size: 180px; font-weight: 900;")

        score_layout.addWidget(score_label)
        score_layout.addWidget(self.final_score_value)

        outer.addWidget(score_card)
        outer.addStretch(1)

        btn = QPushButton("PLAY AGAIN")
        btn.clicked.connect(on_restart_clicked)
        btn.setStyleSheet("font-size: 52px; font-weight: 900; padding: 22px 32px;")
        btn.setFixedHeight(140)
        outer.addWidget(btn)

    def set_score(self, points: int):
        self.final_score_value.setText(str(points))


class GamePage(QWidget):
    """One big table view: a top bar holds the order tickets (left), points
    (center), and time (right); the table fills the rest of the page."""

    def __init__(self, show_delivery=False):
        super().__init__()
        root = QVBoxLayout(self)
        root.setContentsMargins(16, 16, 16, 16)
        root.setSpacing(16)

        self.order_rail = OrderRail()
        self.points_block, self.points_value = self._make_hud_block("POINTS", "0")
        self.time_block, self.time_value = self._make_hud_block("TIME LEFT", "2:00")

        # Match ticket-card size to the HUD blocks' natural height so every
        # card in the top bar lines up.
        hud_height = self.points_block.sizeHint().height()
        self.points_block.setFixedHeight(hud_height)
        self.time_block.setFixedHeight(hud_height)
        self.order_rail.set_card_size(hud_height)

        top_row = QHBoxLayout()
        top_row.setSpacing(16)
        top_row.addWidget(self.order_rail)
        top_row.addStretch(1)
        top_row.addWidget(self.points_block)
        top_row.addStretch(1)
        top_row.addWidget(self.time_block)
        root.addLayout(top_row)

        self.table_view = TableView()

        # Optionally embed the delivery station as a narrow panel to the left of
        # the table (opt-in).
        self.delivery_panel = None
        if show_delivery:
            self.delivery_panel = FinalStationWindow(DELIVERY_REGION, embedded=True)
            bottom = QHBoxLayout()
            bottom.setSpacing(16)
            bottom.addWidget(self.delivery_panel, 1)  # ~25% width
            bottom.addWidget(self.table_view, 3)      # table keeps the rest
            root.addLayout(bottom)
        else:
            root.addWidget(self.table_view)

        # Full-page "get ready" overlay
        self.countdown_overlay = QLabel("", self)
        self.countdown_overlay.setObjectName("CountdownOverlay")
        self.countdown_overlay.setAlignment(Qt.AlignCenter)
        self.countdown_overlay.setStyleSheet(
            "QLabel#CountdownOverlay {"
            " background-color: rgba(15, 23, 42, 210);"
            " color: #f8fafc;"
            "}"
        )
        self.countdown_overlay.hide()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.countdown_overlay.setGeometry(self.rect())

    def show_countdown(self, n: int):
        self.countdown_overlay.setGeometry(self.rect())
        self.countdown_overlay.setText(
            "<div style='font-size:72px; font-weight:900; letter-spacing:8px;'>GET READY</div>"
            f"<div style='font-size:300px; font-weight:900;'>{n}</div>"
        )
        self.countdown_overlay.raise_()
        self.countdown_overlay.show()

    def show_paused(self):
        self.countdown_overlay.setGeometry(self.rect())
        self.countdown_overlay.setText(
            "<div style='font-size:180px; font-weight:900; letter-spacing:8px;'>PAUSED</div>"
            "<div style='font-size:44px; font-weight:700;'>"
            "Space to resume &nbsp;&bull;&nbsp; R to reset</div>"
        )
        self.countdown_overlay.raise_()
        self.countdown_overlay.show()

    def hide_countdown(self):
        self.countdown_overlay.hide()

    def _make_hud_block(self, label_text: str, value_text: str):
        block = QWidget(self)
        block.setObjectName("Card")
        block.setAttribute(Qt.WA_StyledBackground, True)

        # Horizontal layout => a wide, short card (label beside the value).
        lay = QHBoxLayout(block)
        lay.setContentsMargins(34, 12, 34, 12)
        lay.setSpacing(24)

        lbl = QLabel(label_text)
        lbl.setObjectName("HudLabel")
        lbl.setStyleSheet("font-size: 40px; font-weight: 900; letter-spacing: 2px;")

        val = QLabel(value_text)
        val.setStyleSheet("font-size: 76px; font-weight: 900;")

        lay.addWidget(lbl)
        lay.addWidget(val, 0, Qt.AlignVCenter)
        return block, val

    def set_points(self, points: int):
        self.points_value.setText(str(points))

    def set_time_left(self, seconds: int):
        self.time_value.setText(fmt_mmss(seconds))

    def update_tags(self, render_list: list[dict]):
        self.table_view.update_tags(render_list)

    def update_orders(self, orders: list):
        self.order_rail.update_orders(orders)

    def update_stations(self, statuses: dict[str, dict], item_handler):
        self.table_view.update_stations(statuses, item_handler)

    def reset_station_cards(self):
        self.table_view.reset()
