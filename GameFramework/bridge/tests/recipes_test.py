"""Every recipe on the Instructions screen, followed step by step through the
real rules engine. Run: python -m bridge.tests.recipes_test

For each open order: put each step's items at its station, with a player at
every gated station, and check they become what the screen says within about
the time it shows. Delivering must score. Fails too if an open order has no
recipe in bridge.recipes.
"""

from __future__ import annotations

import sys

from rules import order as order_mod
from bridge import recipes
from bridge.tests.selftest import Rig
from config import ICE_CREAM_FLAVORS, IDS, RECIPIES
from config_looks import STAGE_COLORS, STATION_COLORS

FOOD = (0, 1, 2, 3, 6, 7, 9, 10)
# In the lane above the table, on no station. (selftest's TABLE spot is
# actually on Plating.)
OFF = (300.0, 60.0)

SLACK = 2.0          # seconds past the shown time before a step counts as stuck
results = []


def check(ok, what):
    results.append(ok)
    print(f"  {'ok  ' if ok else 'FAIL'} {what}")


def same(state, wanted):
    """Ice cream comes out a random flavour; any one is what the screen means."""
    if wanted in ICE_CREAM_FLAVORS:
        return state in ICE_CREAM_FLAVORS
    return state == wanted


def current(r, tag):
    """A block no station has seen yet is still in its starting state."""
    return r.state(tag) or RECIPIES[IDS[tag]][0][0]


def follow(order):
    r = Rig()
    r.e.orders.clear()
    o = order_mod.Order(0.0)
    o.type = order
    r.e.orders.orders.append(o)
    r.e.orders.order_num = 1
    # Every food block waits off the stations.
    for tag in FOOD:
        r.place(tag, OFF)
    r.run(0.3)

    for s in recipes.RECIPES[order]["steps"]:
        used = []
        for want in s["takes"]:
            tag = next((t for t in FOOD
                        if t not in used and same(current(r, t), want)), None)
            if tag is None:
                check(False, f"{s['says']!r}: nothing is {want}")
                return
            used.append(tag)
            ring = STAGE_COLORS.get(current(r, tag))
            check(ring in (STATION_COLORS[s["at"]], "green_yellow"),
                  f"  {current(r, tag)}'s ring points to {recipes.STATION_NAMES[s['at']]}")
            r.place(tag, s["at"])
        name = recipes.STATION_NAMES[s["at"]]
        if s["at"] == recipes.DELIVERY:
            before = r.last["points"]
            r.run(0.5)
            check(r.last["points"] > before,
                  f"{s['says']!r}: {', '.join(s['takes'])} scores at Delivery "
                  f"({before} -> {r.last['points']})")
            continue
        limit = recipes.seconds(s) + SLACK
        took, done = 0.0, None
        while took < limit and done is None:
            r.run(0.25)
            took += 0.25
            done = next((t for t in used if same(r.state(t), s["makes"])), None)
        check(done is not None,
              f"{s['says']!r}: {' + '.join(s['takes'])} at {name} -> {s['makes']} "
              f"in {took:.1f}s (screen says ~{recipes.seconds(s):.0f}s)")
        if done is None:
            return
        # What's left over (the used-up cheese) goes in the bin, as the
        # screen says, and must come back as a fresh block.
        for t in used:
            if t != done:
                r.place(t, recipes.DELIVERY)
                r.run(0.5)
                check(r.state(t) in ("cheese_block", "raw_patty", "raw_potato", "cone"),
                      f"  leftover binned at Delivery comes back as {r.state(t)}")
                r.place(t, OFF)
        r.place(done, OFF)
        r.run(0.1)


def main():
    for order in recipes.active_orders():
        print(order)
        if order not in recipes.RECIPES:
            check(False, f"{order} is an open order with no recipe in bridge.recipes")
            continue
        follow(order)
    shown = recipes.for_client()
    check(all(i["art"] for r in shown["recipes"] for s in r["steps"]
              for i in s["takes"] + ([s["makes"]] if s["makes"] else [])),
          "every item on the screen has a picture")
    print("PASS" if all(results) else f"FAIL ({results.count(False)} checks)")
    return all(results)


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
