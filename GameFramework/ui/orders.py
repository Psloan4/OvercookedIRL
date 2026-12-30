"""The strip of open orders across the top of the game page."""

from PySide6.QtWidgets import QWidget, QLabel, QVBoxLayout, QHBoxLayout, QSizePolicy
from PySide6.QtCore import Qt

from ui.item_icons import load_base_pixmap
from config_looks import COMPLETE_STATE_ITEM_TYPE


class OrderTicket(QWidget):
    """A single pending-order card showing the target dish's finished icon."""

    def __init__(self, order_type: str, card_size: int, parent=None):
        super().__init__(parent)
        self.setObjectName("Card")
        self.setAttribute(Qt.WA_StyledBackground, True)
        self.setFixedSize(card_size, card_size)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setAlignment(Qt.AlignCenter)

        icon = QLabel()
        icon.setAlignment(Qt.AlignCenter)
        icon_size = int(card_size * 0.6)
        # Generic "ice_cream" orders have no asset of their own; default the
        # card photo to vanilla (any flavor still completes the order).
        if order_type == "ice_cream":
            item_type, icon_state = "CONE", "vanilla"
        else:
            item_type, icon_state = COMPLETE_STATE_ITEM_TYPE.get(order_type), order_type
        pixmap = load_base_pixmap(item_type, icon_state)
        if pixmap is not None:
            icon.setPixmap(pixmap.scaled(
                icon_size, icon_size, Qt.KeepAspectRatio, Qt.SmoothTransformation))
        else:
            icon.setText(order_type)
        lay.addWidget(icon)


class OrderRail(QWidget):
    """Horizontal strip of pending-order tickets, oldest on the left.

    Tickets are keyed by object identity (not order.time) so an existing
    card is reused in place rather than torn down every tick. Sized to its
    content (not Expanding) so it packs left instead of fighting the outer
    row's stretches for space.
    """

    MAX_VISIBLE = 6

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        self.card_size = 96

        self._lay = QHBoxLayout(self)
        self._lay.setContentsMargins(0, 0, 0, 0)
        self._lay.setSpacing(12)

        # "ORDERS" heading so the strip reads as a to-do list, not decoration.
        self._header = QLabel("ORDERS")
        self._header.setObjectName("HudLabel")
        self._header.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        self._header.setStyleSheet(
            "font-size: 40px; font-weight: 900; letter-spacing: 2px; padding-right: 8px;"
        )
        self._lay.addWidget(self._header)

        self._lay.addStretch(1)

        self._tickets: dict[int, OrderTicket] = {}

    def set_card_size(self, size: int):
        """Match ticket-card dimensions to the HUD blocks (points/time)."""
        self.card_size = size
        self.setFixedHeight(size)
        for ticket in self._tickets.values():
            ticket.setFixedSize(size, size)

    def update_orders(self, orders: list):
        seen = set()
        for order in orders[:self.MAX_VISIBLE]:
            key = id(order)
            seen.add(key)
            if key not in self._tickets:
                ticket = OrderTicket(order.type, self.card_size, self)
                self._tickets[key] = ticket
                self._lay.insertWidget(self._lay.count() - 1, ticket)
                ticket.show()

        for key in list(self._tickets.keys()):
            if key not in seen:
                ticket = self._tickets.pop(key)
                self._lay.removeWidget(ticket)
                ticket.deleteLater()
