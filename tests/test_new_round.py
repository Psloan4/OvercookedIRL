"""A new round starts clean, whatever was going on when the last one ended."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "GameFramework"))

from bridge.engine import Engine
from rules.item import ItemHandler
from rules.station import build_stations

SLICING = (250, 180)        # a point on the Slicing station
AT_SLICING = {"2a": True, "2b": False, "3": False}


def play(engine, start, end, tags):
    """Someone stands at Slicing, with these tags on it."""
    for tick in range(int((end - start) * 20)):
        state = engine.tick(start + tick / 20, [(tag, *SLICING) for tag in tags], AT_SLICING)
    return state


def test_station_takes_other_food_next_round():
    engine = Engine()
    engine.start(seed=1)
    play(engine, 147, 150, [9])         # time runs out with potato 9 half sliced
    engine.start(seed=2)
    state = play(engine, 0, 6, [10])
    assert state["items"]["10"]["state"] == "sliced_fries"


def test_block_left_on_a_station():
    now = 1000.0
    items = ItemHandler()
    plating = build_stations(items, clock=lambda: now)["3"]
    items.create_item(9)
    items.advance_item(9)
    items.advance_item(9)
    assert items.item_state(9) == "cooked_fries"
    plating._tick([9], True)            # being plated when the round is reset

    items.clear()
    plating.reset()
    items.create_item(9)
    for _ in range(120):
        now += 0.05
        plating._tick([9], True)
    assert items.item_state(9) == "raw_potato"      # Plating does nothing to these
