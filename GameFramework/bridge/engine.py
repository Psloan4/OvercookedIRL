"""The rules of OvercookedIRL, driven by observations instead of cameras.

This is the live game's rule set with the camera taken out. It builds the real
Station objects and reuses item.py / order.py / delivery.py / final_station.py
untouched, so rules cannot drift from the game. What it does NOT own is the
physical world: where items are and where players stand arrive each tick as
observations from whatever simulates bodies -- Godot today, aruco tags in the
live game.

Coordinates are the same full-frame pixel space config.py uses for station
rects, so STATION_DEFS is the single source of truth for geometry too.
"""

from __future__ import annotations

import os
import random

from config import (
    STATION_DEFS,
    FINAL_STATION_DEF,
    FINAL_STATION_TABLE_RECT,
    FINAL_STATION_CM,
    FINAL_STATION_SECTIONS,
    GAME_SECONDS,
    GRACE_SECONDS,
    STATION_COLORS,
    STAGE_COLORS,
    PLAYER_ZONES,
    TABLE_REGION,
    TABLE_CM,
    ASSET_MAP,
    COMPLETE_STATE_ITEM_TYPE,
    COMPLETE_STATES,
    IDS,
)
from rules.actions import NAME_TO_STYPE
from rules.final_station import FinalStation
from rules.item import ItemHandler
from rules.order import OrderHandler
from rules.station import build_stations

# ASSET_MAP's filenames live here. Sent as an absolute path because Godot's
# res:// can't reach outside its own project -- the client loads them at
# runtime instead of importing them, so there is only ever one copy.
ASSETS_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "assets"
).replace("\\", "/")

# Tags that are real food. Player head tags and the camera's phantom tag 17
# never become items.
FOOD_TAGS = tuple(t for t, kind in IDS.items() if kind not in ("PLAYER", "THE GHOST"))


def order_icons() -> dict:
    """Order type -> the picture its ticket shows, as the live game picks it.

    Same rule as OrderTicket in ui/orders.py: generic "ice_cream" orders
    have no art of their own, so they show vanilla (any flavour completes it).
    """
    icons = {}
    for order_type in COMPLETE_STATES:
        if order_type == "ice_cream":
            item_type, state = "CONE", "vanilla"
        else:
            item_type, state = COMPLETE_STATE_ITEM_TYPE.get(order_type), order_type
        name = ASSET_MAP.get(item_type, {}).get(state)
        if name:
            icons[order_type] = name
    return icons


def bridge_final_def() -> dict:
    """FINAL_STATION_DEF with its delivery-camera crop swapped for the board's
    place in table space -- the one frame observations arrive in."""
    x, y, w, h = FINAL_STATION_TABLE_RECT
    return {**FINAL_STATION_DEF, "x": x, "y": y, "w": w, "h": h}


def client_config() -> dict:
    """The subset of config.py a body simulator needs: geometry and cosmetics.

    Sent once on connect so Godot builds its stations, zones, colours and
    sprites from config.py rather than a hand-kept copy. The semantic rules
    (recipes, combinations, burn paths, order weights) are deliberately absent
    -- the client never interprets them, this engine does.
    """
    return {
        "game_seconds": GAME_SECONDS,
        "grace_seconds": GRACE_SECONDS,
        "table_cm": list(TABLE_CM),
        "table_region": list(TABLE_REGION),
        "stations": [
            {
                "stype": NAME_TO_STYPE[d["name"]],
                "name": d["name"],
                "x": d["x"], "y": d["y"], "w": d["w"], "h": d["h"],
                "player_zone": d.get("player_zone"),
                "color": d.get("color"),
            }
            for d in STATION_DEFS
        ],
        "final_station": {
            **{k: bridge_final_def()[k] for k in ("x", "y", "w", "h", "color")},
            "cm": list(FINAL_STATION_CM),
            "sections": list(FINAL_STATION_SECTIONS),
        },
        "player_zones": {k: dict(v) for k, v in PLAYER_ZONES.items()},
        "station_colors": dict(STATION_COLORS),
        "stage_colors": dict(STAGE_COLORS),
        "assets": {k: dict(v) for k, v in ASSET_MAP.items()},
        "assets_dir": ASSETS_DIR,
        "order_icons": order_icons(),
        "food_tags": list(FOOD_TAGS),
        "tag_types": {str(t): IDS[t] for t in FOOD_TAGS},
    }


class Engine:
    """One game's worth of rules. The caller owns the clock and the bodies."""

    def __init__(self, debug=False):
        self.debug = debug
        self.now = 0.0
        self.points = 0
        self.started = False
        clock = lambda: self.now
        self.items = ItemHandler()
        self.orders = OrderHandler(DEBUG=debug, clock=clock)
        self.stations = build_stations(self.items, clock, debug)
        # feed_relay is None: we only ever call process(), never _tick().
        self.final = FinalStation(None, self.items, self.orders, bridge_final_def())

    def start(self, seed=None):
        """Begin the round. Items are created lazily, exactly as the camera
        does when it first sees a tag.

        seed: seeds the global `random` that item.py and order.py draw from,
        so a logged round replays exactly.
        """
        if seed is not None:
            random.seed(seed)
        self.points = 0
        self.now = 0.0
        self.items.clear()
        self.orders.clear()
        for st in self.stations.values():
            st.reset()
        self.final.reset()
        self.orders.start_game()
        self.started = True

    def tick(self, now: float, tags, players: dict) -> dict:
        """Advance the rules to game time `now`.

        tags:    iterable of (tag_id, x, y) in full-frame pixel coords.
        players: {zone_key: bool}. Missing zones are treated as present, the
                 same fail-open the live game uses for a dead camera.
        """
        if not self.started:
            self.start()
        self.now = float(now)
        tags = [(int(t), float(x), float(y)) for t, x, y in tags]

        statuses, scans, burning, combining, combine_ready = {}, {}, {}, {}, set()
        for stype, st in self.stations.items():
            ids = [t for (t, x, y) in tags if st.contains(x, y)]
            present = players.get(st.player_zone, True)
            status = st._tick(ids, present)
            statuses[stype] = status
            scans.update(status.get("scans", {}))
            burning.update(status.get("burning", {}))
            combining.update(status.get("combining", {}))
            combine_ready.update(status.get("combine_ready", {}))

        final_status = self.final.process(tags)
        for record in final_status.get("delivered_items", []):
            self.points += record["points"]

        self.orders._tick()

        return {
            "now": self.now,
            "points": self.points,
            "time_left": max(0.0, GAME_SECONDS - self.now),
            "items": {
                str(t): {"state": it.state, "type": it.type}
                for t, it in self.items.items.items()
            },
            "scans": {str(t): p for t, p in scans.items()},
            "burning": {str(t): b for t, b in burning.items() if b},
            "combining": {str(t): c for t, c in combining.items() if c},
            "combine_ready": [str(t) for t in combine_ready],
            "stations": {
                k: {
                    "state": s["state"],
                    "player_present": s.get("player_present", True),
                    "ids": [str(i) for i in s.get("ids", [])],
                    "completed": [str(i) for i in s.get("completed", [])],
                }
                for k, s in statuses.items()
            },
            "orders": [{"type": o.type, "time": o.time} for o in self.orders.orders],
            "delivered": final_status.get("delivered_items", []),
            "delivery_scans": {str(t): p for t, p in final_status.get("scans", {}).items()},
        }
