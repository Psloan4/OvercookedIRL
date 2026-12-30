"""How to make each order: the steps the in-game Instructions screen shows.

The rules (config.py, station.py) decide what an item becomes; this file
only describes those rules for players. bridge.tests.recipes_test runs every
recipe here through the real rules engine, step by step, so the screen
can't tell players something the game doesn't do.

When an order comes back into rotation (a weight above 0 in
COMPLETE_STATES), add its recipe here; recipes_test fails until you do.
"""

from __future__ import annotations

from config import (ASSET_MAP, COMPLETE_STATES, FINAL_STATION_DEF,
                    STATION_COLORS, STATION_DEFS)

STATION_NAMES = {"1": "Cooking", "2a": "Slicing", "2b": "Assembling",
                 "3": "Plating", "4": "Delivery"}
DELIVERY = "4"


def step(takes, at, makes=None, says=""):
    """Put `takes` (item states) at station `at`; they become `makes`."""
    return {"takes": list(takes), "at": at, "makes": makes, "says": says}


RECIPES = {
    "complete_burger": {
        "name": "Burger",
        "steps": [
            step(["raw_patty"], "1", "cooked_patty", "Cook the patty"),
            step(["cheese_block"], "2a", "sliced_cheese", "Slice the cheese"),
            step(["cooked_patty", "sliced_cheese"], "2b", "assembled_burger",
                 "Put both on Assembling. The cheese is used up: put it on "
                 "Delivery to get a fresh block"),
            step(["assembled_burger"], "3", "complete_burger", "Plate it"),
            step(["complete_burger"], DELIVERY, None, "Deliver it"),
        ],
    },
    "complete_fries": {
        "name": "Fries",
        "steps": [
            step(["raw_potato"], "2a", "sliced_fries", "Slice the potato"),
            step(["sliced_fries"], "1", "cooked_fries", "Cook the fries"),
            step(["cooked_fries"], "3", "complete_fries", "Plate them"),
            step(["complete_fries"], DELIVERY, None, "Deliver them"),
        ],
    },
    "ice_cream": {
        "name": "Ice cream",
        "steps": [
            # Plating scoops a random flavour; any flavour fills the order.
            step(["cone"], "3", "vanilla", "Scoop it (you get a random flavour; any one counts)"),
            step(["vanilla"], DELIVERY, None, "Deliver it"),
        ],
    },
}

# Shown under the recipes.
TIPS = [
    "Slicing, Assembling and Plating only work while you stand at them. "
    "Cooking works on its own.",
    "Don't leave food waiting: it burns on Cooking, and ice cream melts on "
    "Plating.",
    "Delivery is also the bin: put burnt, melted or used-up food there to "
    "clear it and get a fresh one back.",
]

# Nicer names than the state ids for a few items.
LABELS = {
    "complete_burger": "burger",
    "complete_fries": "fries",
    "vanilla": "ice cream",
    "sliced_fries": "sliced potato",
}


def active_orders() -> list[str]:
    """Orders the game can currently ask for."""
    return [o for o, weight in COMPLETE_STATES.items() if weight > 0]


def label(state: str) -> str:
    return LABELS.get(state, state.replace("_", " "))


def art(state: str) -> str | None:
    """The picture file for an item state, from ASSET_MAP."""
    for pictures in ASSET_MAP.values():
        if state in pictures:
            return pictures[state]
    return None


def seconds(s) -> float | None:
    """About how long a step takes: one scan per item, and on Assembling
    one more once the two have combined. None for Delivery (instant)."""
    if s["at"] == DELIVERY:
        return None
    scan = next(d["scan_time"] for d in STATION_DEFS
                if d["name"] == STATION_NAMES[s["at"]])
    return scan * (len(s["takes"]) + 1 if len(s["takes"]) > 1 else 1)


def _gated(stype) -> bool:
    return any(d.get("player_zone") == stype for d in STATION_DEFS)


def for_client() -> dict:
    """What the Instructions screen draws: the open orders' recipes, with
    pictures, station names and colours resolved, plus the tips."""
    colors = {**STATION_COLORS, DELIVERY: FINAL_STATION_DEF["color"]}
    item = lambda state: {"state": state, "label": label(state), "art": art(state)}
    out = []
    for order in active_orders():
        r = RECIPES.get(order)
        if r is None:
            continue        # recipes_test catches this
        out.append({
            "order": order,
            "name": r["name"],
            "art": art(r["steps"][-1]["takes"][0]),
            "steps": [{
                "says": s["says"],
                "takes": [item(t) for t in s["takes"]],
                "makes": item(s["makes"]) if s["makes"] else None,
                "station": {"id": s["at"], "name": STATION_NAMES[s["at"]],
                            "color": colors[s["at"]]},
                "seconds": seconds(s),
                "stand": _gated(s["at"]),
            } for s in r["steps"]],
        })
    return {"recipes": out, "tips": TIPS}
