"""Drive the executor against a stand-in for Godot's bodies, with no Godot.

A small tank-drive model of bridge_player.gd (same speeds, arm, drop, grab
radius, one frame of command lag, a solid table to slide along) runs the
macro actions, and the real rules Engine scores what lands where. Checks:

  * GOTO reaches every station's spot without entering the table
  * PICK -> GOTO -> PLACE carries an item into each station's rect
  * a body carrying something walks straight to a free slot, with no
    sidestep before putting it down
  * a burger cooks end to end by macro actions alone

Run: python -m bridge.tests.executor_test
"""

from __future__ import annotations

import math

from bridge import macro
from bridge.engine import Engine, FOOD_TAGS
from bridge.executor import Executor
from config import FINAL_STATION_SECTIONS, IDS

DT = 1.0 / 60.0
MOVE_SPEED = 535.5     # bridge_player.gd
TURN_SPEED = 3.5


class Body:
    def __init__(self, name, x, y):
        self.name, self.x, self.y, self.rot = name, x, y, 0.0
        self.carrying = None

    def obs(self):
        return {"x": self.x, "y": self.y, "rot": self.rot,
                "carrying": self.carrying, "zone": None}


class World:
    """Bodies + item positions, stepped like bridge_map.gd's physics frame."""

    def __init__(self, players=("p1",)):
        self.now = 0.0
        tx, ty, tw, th = macro.TX, macro.TY, macro.TW, macro.TH
        spawn = {"p1": (tx + tw * 0.25, ty - 90.0), "p2": (tx + tw * 0.75, ty + th + 90.0)}
        self.bodies = {p: Body(p, *spawn[p]) for p in players}
        self.items = {}
        x0, y0, x1, y1 = macro.BOARD
        sec = (y1 - y0) / len(FINAL_STATION_SECTIONS)
        slots = {}
        for t in FOOD_TAGS:
            kind = IDS[t]
            row = FINAL_STATION_SECTIONS.index(kind)
            k = slots.get(kind, 0)
            slots[kind] = k + 1
            self.items[t] = [x0 + (x1 - x0) * (0.30 + 0.40 * k), y0 + sec * (row + 0.5)]
        self._cmd = {p: {} for p in players}
        self.engine = Engine()
        self.engine.start(seed=1)
        self.state = self.engine.tick(0.0, [], {})
        self.max_intrusion = 0.0

    def zones(self):
        present = {z: False for z in ("2a", "2b", "3")}
        for b in self.bodies.values():
            best, best_d = None, macro.PRESENCE_REACH
            for s in macro.GATED:
                d = _dist_to_rect(b.x, b.y, macro._RECT[s])
                if d < best_d:
                    best, best_d = s, d
            if best:
                present[best] = True
        return present

    def observe(self, choices=None):
        tags = [[t, x, y] for t, (x, y) in self.items.items()]
        return {"now": self.now, "tags": tags, "players": self.zones(),
                "bodies": {p: b.obs() for p, b in self.bodies.items()},
                "choices": choices or {}}

    def apply(self, name, cmd):
        """Held until the next command, as Godot does; grab is one press."""
        self._cmd[name] = cmd

    def tick(self):
        for p, b in self.bodies.items():
            c = self._cmd[p]
            if c.get("grab"):
                self._grab(b)
                c = dict(c, grab=False)
                self._cmd[p] = c
            b.rot += float(c.get("turn", 0.0)) * TURN_SPEED * DT
            v = float(c.get("throttle", 0.0)) * MOVE_SPEED * DT
            nx, ny = b.x + math.sin(b.rot) * v, b.y - math.cos(b.rot) * v
            # move_and_slide against the table: keep whichever axis is free.
            if not _hits(nx, ny):
                b.x, b.y = nx, ny
            elif not _hits(nx, b.y):
                b.x = nx
            elif not _hits(b.x, ny):
                b.y = ny
            self.max_intrusion = max(self.max_intrusion, _intrusion(b.x, b.y))
            if b.carrying is not None:
                self.items[b.carrying] = [b.x + math.sin(b.rot) * macro.DROP,
                                          b.y - math.cos(b.rot) * macro.DROP]
        self.now += DT
        obs = self.observe()
        self.state = self.engine.tick(self.now, obs["tags"], obs["players"])
        return obs

    def _grab(self, b):
        if b.carrying is not None:
            b.carrying = None
            return
        tip = (b.x + math.sin(b.rot) * macro.ARM, b.y - math.cos(b.rot) * macro.ARM)
        held = {o.carrying for o in self.bodies.values()}
        best, best_d = None, macro.GRAB_RADIUS
        for t, (x, y) in self.items.items():
            d = math.hypot(x - tip[0], y - tip[1])
            if t not in held and d < best_d:
                best, best_d = t, d
        b.carrying = best


def _dist_to_rect(x, y, r):
    cx, cy = min(max(x, r[0]), r[2]), min(max(y, r[1]), r[3])
    return math.hypot(x - cx, y - cy)


def _intrusion(x, y):
    """How far a body's circle overlaps the table, px (0 = clear)."""
    return max(0.0, macro.BODY_RADIUS - _dist_to_rect(x, y, macro.TABLE)) \
        if not macro.in_rect(x, y, macro.TABLE) else macro.BODY_RADIUS


def _hits(x, y):
    return _intrusion(x, y) > 0.0


def run(world, name, action, limit=15.0):
    """Run one action to completion; returns (status, reason, seconds)."""
    ex = Executor(name)
    ex.start(action)
    obs = world.observe()
    t0 = world.now
    while ex.status == "running" and world.now - t0 < limit:
        if action != macro.STOP and action not in macro.legal(obs, world.state, name) \
                and world.now == t0:
            return "illegal", action, 0.0
        world.apply(name, ex.step(obs))
        obs = world.tick()
    for _ in range(3):              # let the last command settle
        world.apply(name, ex.step(obs))
        obs = world.tick()
    return ex.status, ex.reason, world.now - t0


def check(cond, msg):
    print(("  ok   " if cond else "  FAIL ") + msg)
    return bool(cond)


def main():
    ok = True
    w = World()
    print("GOTO every station")
    for s in macro.STATIONS:
        st, why, secs = run(w, "p1", f"GOTO:{s}")
        b = w.bodies["p1"]
        at = macro.station_at(b.obs())
        ok &= check(st == "done" and at == s,
                    f"GOTO:{s} -> {st} {why} in {secs:.1f}s, at {at}")
    ok &= check(w.max_intrusion < 1.0, f"never entered the table "
                f"(max overlap {w.max_intrusion:.1f}px)")

    print("PICK -> GOTO -> PLACE into each station")
    for s, tag in (("1", 0), ("2a", 2), ("2b", 9), ("3", 6)):
        w = World()
        steps = [f"PICK:{tag}", f"GOTO:{s}", macro.PLACE]
        res = [run(w, "p1", a) for a in steps]
        x, y = w.items[tag]
        ok &= check(all(r[0] == "done" for r in res) and macro.where(x, y) == s,
                    f"#{tag} -> {s}: {[r[0] + (' ' + r[1] if r[1] else '') for r in res]}"
                    f" lands in {macro.where(x, y)}")

    print("no sidestep when the middle is taken")
    for s in macro.STATIONS:
        # Items to fill the first slots with; #0 is the one being carried.
        for taken in range(1, 3):
            w = World()
            for tag, sp in zip((2, 3), macro.SPOTS[s][:taken]):
                w.items[tag] = list(sp.drop)
            run(w, "p1", "PICK:0")
            obs = w.observe()
            mark = [m for m in macro.markers(obs, w.state, "p1", [f"GOTO:{s}"], False)][0]
            st1, _, _ = run(w, "p1", f"GOTO:{s}")
            b = w.bodies["p1"]
            x, y, rot = b.x, b.y, b.rot
            st2, why, secs = run(w, "p1", macro.PLACE)
            step, turned = math.hypot(b.x - x, b.y - y), abs(b.rot - rot)
            ok &= check(st1 == st2 == "done" and b.carrying is None
                        and step < 8.0 and turned < 0.2
                        and math.hypot(x - mark[1], y - mark[2]) < 8.0,
                        f"{s} with {taken} there: PLACE moved {step:.1f}px, turned "
                        f"{math.degrees(turned):.0f} deg, {secs:.1f}s {why}")

    w = World()
    run(w, "p1", "PICK:0")
    ex, obs = Executor("p1"), w.observe()
    ex.start("GOTO:2b")
    middle = macro.SPOTS["2b"][0]
    for i in range(int(20.0 / DT)):
        if i == 30:                 # while it is still walking
            w.items[2] = list(middle.drop)
        w.apply("p1", ex.step(obs))
        obs = w.tick()
        if ex.status != "running":
            break
    b = w.bodies["p1"]
    ok &= check(ex.status == "done" and any(
        math.hypot(b.x - sp.x, b.y - sp.y) < 8.0 for sp in macro.SPOTS["2b"][1:]),
        "middle filled on the way: heads for an end instead")

    print("burger by macro actions")
    w = World()
    w.engine.orders.clear()
    from rules import order as order_mod
    o = order_mod.Order(0.0)
    o.type = "complete_burger"
    w.engine.orders.orders.append(o)
    w.engine.orders.order_num = 1

    def do(*actions):
        for a in actions:
            st, why, _ = run(w, "p1", a, limit=30.0)
            if st != "done":
                print(f"    {a}: {st} {why}")
                return False
        return True

    def wait(seconds):
        for _ in range(int(seconds / DT)):
            w.apply("p1", {})
            w.tick()

    def state(tag):
        return w.state["items"].get(str(tag), {}).get("state")

    good = do("PICK:2", "GOTO:2a", "PLACE")
    wait(4.5)                    # p1 is standing at Slicing, so it scans
    print(f"    cheese: {state(2)}")
    good &= do("PICK:2", "GOTO:2b", "PLACE", "PICK:0", "GOTO:1", "PLACE")
    wait(12.5)                   # Cooking is ungated; it burns 12s after that
    print(f"    patty: {state(0)}")
    good &= do("PICK:0", "GOTO:2b", "PLACE")
    for _ in range(10):          # combine, then cheese_patty scans again here
        if state(0) == "assembled_burger":
            break
        wait(1.0)
    print(f"    patty: {state(0)}  cheese: {state(2)}")
    burger = 0
    good &= do(f"PICK:{burger}", "GOTO:3", "PLACE")
    wait(4.5)
    print(f"    burger: {state(burger)}")
    good &= do(f"PICK:{burger}", "GOTO:4", "PLACE")
    wait(0.5)
    ok &= check(good and w.state["points"] > 0,
                f"burger delivered, {w.state['points']} points")

    print("queued actions")
    from bridge.executor import Controller

    def drive(w, c, limit=30.0):
        obs = w.observe()
        t0 = w.now
        while (c.status == "running" or c.queue) and w.now - t0 < limit:
            w.apply("p1", c.step(obs))
            c.end_tick()
            obs = w.tick()
        return w.now - t0

    w = World()
    c = Controller("p1")
    offered = macro.panel(w.observe(), w.state, "p1")["legal"]
    for a in ("PICK:2", "GOTO:2a", "PLACE"):
        c.apply({"op": "add", "action": a})
        offered = macro.panel(w.observe(), w.state, "p1", c.current, c.status,
                              c.reason, c.queue)["legal"]
        if a == "GOTO:2a":
            ok &= check(macro.PLACE in offered,
                        "PLACE offered once PICK + GOTO are queued")
    secs = drive(w, c)
    x, y = w.items[2]
    ok &= check(c.status == "done" and macro.where(x, y) == "2a",
                f"three clicks queued at once -> #2 on Slicing in {secs:.1f}s")

    w = World()
    c = Controller("p1")
    for a in ("PICK:2", "PICK:3", "GOTO:1"):
        c.apply({"op": "add", "action": a})
    drive(w, c)
    ok &= check(c.status == "failed" and not c.queue
                and "dropped 1 queued" in c.reason,
                f"a failed step drops the rest: {c.current} {c.reason!r}")

    w = World()
    c = Controller("p1")
    c.apply({"op": "add", "action": "GOTO:3"})
    c.apply({"op": "add", "action": "GOTO:2b"})
    obs = w.observe()
    for _ in range(20):
        w.apply("p1", c.step(obs))
        obs = w.tick()
    e = c.apply({"op": "now", "action": "GOTO:1"})
    drive(w, c)
    ok &= check(e["queue"] == [] and macro.station_at(w.bodies["p1"].obs()) == "1",
                "'now' replaces the running action and the queue")

    c = Controller("p1")
    for a in ("GOTO:1",) * (macro.QUEUE_MAX + 2):
        e = c.apply({"op": "add", "action": a})
    ok &= check(len(c.queue) == macro.QUEUE_MAX and e.get("dropped") == "queue full",
                f"queue caps at {macro.QUEUE_MAX}")
    e = c.apply({"op": "remove", "index": 0})
    ok &= check(len(c.queue) == macro.QUEUE_MAX - 1 and e["action"] == "GOTO:1",
                "remove takes an entry out")

    print("clicks on the map")
    w = World()
    c = Controller("p1")
    obs = w.observe()
    e1 = c.apply({"op": "add", "target": "item:2", "via": "map"}, obs, w.state)
    e2 = c.apply({"op": "add", "target": "station:2a", "via": "map"}, obs, w.state)
    ok &= check(e1["actions"] == ["PICK:2"] and e2["actions"] == ["GOTO:2a", "PLACE"]
                and e2["via"] == "map",
                f"item then station while holding -> {e1['actions']} + {e2['actions']}")
    p = macro.panel(obs, w.state, "p1", c.current, c.status, c.reason, c.queue)
    ok &= check([m[0] for m in p["markers"]] == [0, 1, 2],
                f"markers for running + 2 queued: {p['markers']}")
    drive(w, c)
    x, y = w.items[2]
    ok &= check(macro.where(x, y) == "2a", "two map clicks put #2 on Slicing")

    w = World()
    c = Controller("p1")
    obs = w.observe()
    c.apply({"op": "add", "target": "item:2", "via": "map"}, obs, w.state)
    e = c.apply({"op": "add", "target": "item:3", "via": "map"}, obs, w.state)
    n = c.current_notice(obs["now"])
    ok &= check(e.get("dropped") == "hands full" and n and n["target"] == "item:3",
                f"item click with full hands: dropped, notice {n and n['text']!r}")
    e = c.apply({"op": "add", "target": "station:1", "via": "map"}, obs, w.state)
    ok &= check(e["actions"] == ["GOTO:1", "PLACE"], "station after a pick -> go + place")
    e = c.apply({"op": "add", "target": "station:2b", "via": "map"}, obs, w.state)
    ok &= check(e["actions"] == ["GOTO:2b"], "station with empty hands -> just go")

    print("Planner bot, one full round")
    from bridge.bots import Planner
    w = World()
    bot, ex = Planner("p1"), Executor("p1")
    obs = w.observe()
    decisions = 0
    while w.now < 150.0:
        pick = bot.act({**obs, "macro": {"p1": ex.snapshot()}}, w.state).get("action")
        if pick:
            decisions += 1
            ex.start(pick)
        w.apply("p1", ex.step(obs))
        obs = w.tick()
    ok &= check(w.state["points"] > 0,
                f"{w.state['points']} points from {decisions} decisions")

    print("PASS" if ok else "FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
