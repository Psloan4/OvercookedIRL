"""Policies that drive a body in place of the keyboard.

    python -m bridge.server --players 1 --p1-bot bridge.bots:Seek

A policy is any class the server can build as Policy(name) -- name is the
body it drives, "p1" or "p2" -- with:

  act(obs, state) -> {"throttle": -1..1, "turn": -1..1, "grab": bool}
      Called once per tick with the observe message Godot just sent (now,
      tags, players, and per-body "bodies" pose and "inputs") and the engine
      snapshot that tick produced -- the same pair a game log stores per line,
      so a model trained on logs sees exactly this at play time.
      throttle/turn hold like a held key until the next answer; grab is one
      press (pick up if empty-handed, else put down), so send it once rather
      than every tick or the body grabs and drops on alternate frames.
  reset(seed)   optional; called at the start of every round.
  info()        optional; extra fields for this body in the log header.
  drain()       optional; a list to save on this tick's log line, under
                obs["thinking"][name]. See bridge.llm.

"pkg.module:Class:a:b" builds Class(name, "a", "b").

A policy with `level = "macro"` answers at the decision level instead:

  act(obs, state) -> {"action": "PICK:3"} to start an action (bridge.macro),
                     or {} to let the running one carry on
      obs["macro"][name] says what its executor is doing ("action", "status"
      running | done | failed | idle, "reason"), and bridge.macro.legal()
      lists what it may start. The server's Executor does the driving. See
      Planner.

Coordinates are config.py's full-frame pixels. A body faces
(sin rot, -cos rot): rot 0 is up the screen, positive turns clockwise.

Godot applies a command a frame or two after the observation it answers, the
same lag a human has between seeing and pressing.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

from rules import actions as actions_mod
from bridge import macro

# Godot sizes the body off the Cooking station and puts the grab point at the
# arm tip (bridge_map.gd BODY_*, bridge_player.gd NOSE_*); macro mirrors both.
ARM_REACH = macro.ARM
GRAB_SLACK = 25.0


class Idle:
    """Stands still. A placeholder body for a human to play around."""

    def __init__(self, name):
        self.name = name

    def act(self, obs, state):
        return {"throttle": 0.0, "turn": 0.0, "grab": False}


class Seek:
    """Walks to the nearest loose item, picks it up, carries it a moment and
    puts it down, then goes for another. No idea of recipes -- it exists to
    show the obs -> command loop closes, and as a template for a real policy.
    """

    HOLD_SECONDS = 1.5
    COOLDOWN = 0.4   # a grab's effect takes a frame or two to show in obs

    def __init__(self, name):
        self.name = name
        self.reset()

    def reset(self, seed=None):
        self._last_grab = -1e9
        self._picked_at = None
        self._skip = None    # the item just put down, so it moves on

    def act(self, obs, state):
        me = obs.get("bodies", {}).get(self.name)
        if me is None:
            return {}
        now = obs["now"]
        cooling = now - self._last_grab < self.COOLDOWN

        if me["carrying"] is not None:
            if self._picked_at is None:
                self._picked_at = now
            if now - self._picked_at > self.HOLD_SECONDS and not cooling:
                self._skip = me["carrying"]
                self._picked_at = None
                return self._press(now)
            return {"throttle": 0.3, "turn": 0.4}
        self._picked_at = None

        held = {b["carrying"] for b in obs["bodies"].values()}
        loose = [(t, x, y) for t, x, y in obs["tags"]
                 if t not in held and t != self._skip]
        if not loose:
            return {}
        _, tx, ty = min(loose, key=lambda t: math.hypot(t[1] - me["x"],
                                                        t[2] - me["y"]))
        dx, dy = tx - me["x"], ty - me["y"]
        dist = math.hypot(dx, dy)
        err = _wrap(math.atan2(dx, -dy) - me["rot"])

        if abs(dist - ARM_REACH) < GRAB_SLACK and abs(err) < 0.3 and not cooling:
            return self._press(now)
        # Turn first, then close in until the arm tip is over the item.
        throttle = max(-0.5, min(1.0, (dist - ARM_REACH) / 120.0))
        if abs(err) > 0.6:
            throttle = 0.0
        return {"throttle": throttle, "turn": max(-1.0, min(1.0, err * 2.0))}

    def _press(self, now):
        self._last_grab = now
        return {"throttle": 0.0, "turn": 0.0, "grab": True}


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Planner:
    """Decision-level baseline: each time its body is free, take actions.py's
    best-ranked move and run it as PICK -> GOTO -> PLACE (a WAIT is a GOTO and
    then standing there). Stays put while a scan runs at the gated station it
    is attending, since walking off resets it.

        python -m bridge.server --players 1 --p1-bot bridge.bots:Planner
    """

    level = "macro"

    def __init__(self, name):
        self.name = name
        self.reset()

    def reset(self, seed=None):
        self._queue = []

    def act(self, obs, state):
        me = (obs.get("bodies") or {}).get(self.name)
        if me is None:
            return {}
        ex = (obs.get("macro") or {}).get(self.name, {})
        if ex.get("status") == "running":
            return {}
        if ex.get("status") == "failed":
            self._queue = []
        legal = macro.legal(obs, state, self.name)
        while self._queue:
            nxt = self._queue.pop(0)
            if nxt in legal or nxt.startswith("GOTO"):
                return {"action": nxt}
            self._queue = []
        if me.get("carrying") is not None:
            self._queue = self._place_plan(obs, state, me["carrying"])
            return {"action": self._queue.pop(0)}
        if self._attending_scan(me, state):
            return {}
        plan = self._fresh_plan(obs, state, legal, me)
        if not plan:
            return {}
        self._queue = plan
        return {"action": self._queue.pop(0)}

    # ---------------- planning ----------------

    def _ranked(self, obs, state):
        bodies = obs.get("bodies") or {}
        others = {b.get("carrying") for n, b in bodies.items() if n != self.name}
        items = [{"id": t, "state": state["items"].get(str(t), {}).get("state")}
                 for t, _, _ in obs.get("tags") or () if t not in others]
        items = [it for it in items if it["state"]]
        orders = [SimpleNamespace(**o) for o in state.get("orders", [])]
        return actions_mod.available_actions(items, orders, _station_status(state))

    def _fresh_plan(self, obs, state, legal, me):
        full = {s for s in macro.STATIONS if not macro.free_spots(s, obs)}
        pos = {t: (x, y) for t, x, y in obs.get("tags") or ()}

        def at(tag):
            return macro.where(*pos[tag]) if tag in pos else None

        ranked = self._ranked(obs, state)
        # A full station blocks everything headed there, so clear it first.
        ranked.sort(key=lambda a: a.tag is None or at(a.tag) not in full)
        for a in ranked:
            dest = actions_mod._DEST_TO_STYPE.get(a.dest)
            if a.verb == "WAIT":
                if a.ready and macro.station_at(me) == dest:
                    continue        # already here and attending
                return [f"GOTO:{dest}"]
            if dest in full:
                continue
            tag = a.tag if a.tag is not None else self._find(obs, state, a.item_state)
            if tag is None or f"PICK:{tag}" not in legal:
                continue
            if a.kind == "deliver" and not a.wanted and at(tag) not in full:
                continue            # a discard for points it can't score
            return [f"PICK:{tag}", f"GOTO:{dest}", macro.PLACE]
        return []

    def _place_plan(self, obs, state, tag):
        """Holding something with no plan (a failed step): put it where it
        goes next if there's room, or back on the board."""
        for a in self._ranked(obs, state):
            dest = actions_mod._DEST_TO_STYPE.get(a.dest)
            if a.verb == "MOVE" and a.tag == tag and macro.free_spots(dest, obs, tag):
                return [f"GOTO:{dest}", macro.PLACE]
        return ["GOTO:4", macro.PLACE]

    @staticmethod
    def _find(obs, state, item_state):
        """A loose item in item_state, for a START (which names no tag)."""
        held = {b.get("carrying") for b in (obs.get("bodies") or {}).values()}
        for t, _, _ in sorted(obs.get("tags") or ()):
            if t not in held and state["items"].get(str(t), {}).get("state") == item_state:
                return t
        return None

    def _attending_scan(self, me, state):
        s = macro.station_at(me)
        if s not in macro.GATED:
            return False
        ids = (state.get("stations", {}).get(s) or {}).get("ids", [])
        scans, burning = state.get("scans", {}), state.get("burning", {})
        # combine_ready isn't held for: it waits on a partner someone has to
        # fetch, and that someone is this body.
        return any(t in scans and not burning.get(t) for t in ids)


def _station_status(state):
    """The engine snapshot's stations, in the shape actions.py reads."""
    scans = state.get("scans", {})
    burning = state.get("burning", {})
    ready = set(state.get("combine_ready", []))
    out = {}
    for stype, st in (state.get("stations") or {}).items():
        ids = [int(t) for t in st.get("ids", [])]
        out[stype] = {
            "gated": stype in macro.GATED,
            "player_present": st.get("player_present", True),
            "ids": ids,
            "scans": {t: scans[str(t)] for t in ids if str(t) in scans},
            "burning": {t: True for t in ids if burning.get(str(t))},
            "combine_ready": {t: True for t in ids if str(t) in ready},
        }
    return out
