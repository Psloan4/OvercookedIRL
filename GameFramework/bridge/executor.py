"""Turns one macro action (see bridge.macro) into throttle / turn / grab.

    ex = Executor("p1")
    ex.start("PICK:3")
    command = ex.step(obs)          # every tick, until ex.status != "running"

The body is a tank drive (bridge_player.gd): throttle along its facing, turn
about its centre, grab toggles pick-up / put-down at the arm tip. The table is
solid, so paths go around it through four corner waypoints (a visibility graph
-- start, goal and the corners, shortest by Dijkstra). Everything is in
config.py's full-frame pixels, which is the frame obs reports bodies in.

A new start() replaces whatever is running. status is idle | running | done |
failed, with `reason` saying why a failure happened.
"""

from __future__ import annotations

import heapq
import math

from bridge import macro

# Grown table the centre of a body must stay out of, and the ring of corners a
# path detours through.
_BLOCK = macro.BODY_RADIUS + 1.0
_CORNER = macro.BODY_RADIUS + 40.0

POS_TOL = 5.0            # final position, px
HEAD_TOL = 0.035         # final heading, rad
PASS_TOL = 30.0          # an intermediate waypoint counts as reached
GRAB_WAIT = 0.6          # s for a grab's effect to show up in obs
STUCK_SECONDS = 2.5      # no progress for this long while driving -> failed
TIMEOUT = 20.0


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _clamp(v, lo=-1.0, hi=1.0):
    return max(lo, min(hi, v))


def _blocked(x, y):
    return macro.in_rect(x, y, macro.TABLE, _BLOCK)


def _clear(a, b, step=4.0):
    """True if the straight segment a->b keeps a body off the table."""
    n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
    for i in range(1, n):
        f = i / n
        if _blocked(a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f):
            return False
    return True


def _corners():
    x0, y0, x1, y1 = macro.TABLE
    c = _CORNER
    return [(x0 - c, y0 - c), (x1 + c, y0 - c), (x1 + c, y1 + c), (x0 - c, y1 + c)]


def plan(start, goal) -> list[tuple[float, float]]:
    """Waypoints from start to goal (goal last, start excluded)."""
    pre = []
    if _blocked(*start):
        # Pushed into the table's margin: step straight out first.
        x0, y0, x1, y1 = macro.TABLE
        x, y = start
        out = min(((x - x0, (x0 - _BLOCK - 2, y)), (x1 - x, (x1 + _BLOCK + 2, y)),
                   (y - y0, (x, y0 - _BLOCK - 2)), (y1 - y, (x, y1 + _BLOCK + 2))))
        start = out[1]
        pre = [start]
    if _clear(start, goal):
        return pre + [goal]
    nodes = [start, goal] + _corners()
    dist = {0: 0.0}
    prev = {}
    heap = [(0.0, 0)]
    while heap:
        d, i = heapq.heappop(heap)
        if i == 1:
            break
        if d > dist.get(i, math.inf):
            continue
        for j in range(1, len(nodes)):
            if j == i or not _clear(nodes[i], nodes[j]):
                continue
            nd = d + math.dist(nodes[i], nodes[j])
            if nd < dist.get(j, math.inf):
                dist[j] = nd
                prev[j] = i
                heapq.heappush(heap, (nd, j))
    if 1 not in prev:
        return pre + [goal]          # nothing better; let the body slide
    path, j = [], 1
    while j != 0:
        path.append(nodes[j])
        j = prev[j]
    return pre + path[::-1]


class Executor:
    def __init__(self, name):
        self.name = name
        self.reset()

    def reset(self):
        self.current = None
        self.status = "idle"
        self.reason = ""
        self._phase = None
        self._path = []
        self._pose = None           # (x, y, rot) to end at
        self._target_tag = None
        self._grab_at = None
        self._started = 0.0
        self._best = math.inf
        self._best_at = 0.0
        self._retried = False

    def snapshot(self) -> dict:
        return {"action": self.current, "status": self.status, "reason": self.reason}

    def start(self, action_id):
        """Begin action_id, replacing whatever was running. Lazy: the plan is
        made on the next step(), where the body's pose is known."""
        self.reset()
        self.current = action_id
        self.status = "running"
        self._phase = "plan"

    # ---------------- per tick ----------------

    def step(self, obs) -> dict:
        if self.status != "running":
            return {}
        body = (obs.get("bodies") or {}).get(self.name)
        if body is None:
            return {}
        now = float(obs.get("now", 0.0))
        verb, arg = macro.parse(self.current)

        if self._phase == "plan":
            self._started = now
            err = self._plan(verb, arg, obs, body)
            if err:
                return self._fail(err)
            if verb == "STOP":
                return self._done()
        if now - self._started > TIMEOUT:
            return self._fail("timed out")

        if verb == "PICK":
            tag = self._target_tag
            if body.get("carrying") == tag:
                return self._done()
            held = {b.get("carrying") for n, b in obs["bodies"].items() if n != self.name}
            if tag in held:
                return self._fail("the other body took it")
            if body.get("carrying") is not None and self._phase != "confirm":
                return self._fail("hands full")

        if self._phase == "drive":
            cmd = self._drive(body, now)
            if cmd is not None:
                return cmd
            self._phase = "turn"
        if self._phase == "turn":
            err = wrap(self._pose[2] - body["rot"])
            if abs(err) > HEAD_TOL:
                return {"throttle": 0.0, "turn": _turn(err)}
            if verb == "GOTO":
                return self._done()
            self._phase = "press"
        if self._phase == "press":
            self._phase = "confirm"
            self._grab_at = now
            return {"throttle": 0.0, "turn": 0.0, "grab": True}
        if self._phase == "confirm":
            carrying = body.get("carrying")
            if verb == "PLACE" and carrying is None:
                return self._done()
            if verb == "PICK" and carrying is not None and carrying != self._target_tag:
                return self._fail(f"picked up #{carrying} instead")
            if now - self._grab_at > GRAB_WAIT:
                if not self._retried:
                    self._retried = True
                    self._phase = "press"
                    return {"throttle": 0.0, "turn": 0.0}
                return self._fail("grab missed")
            return {"throttle": 0.0, "turn": 0.0}
        return {"throttle": 0.0, "turn": 0.0}

    # ---------------- helpers ----------------

    def _plan(self, verb, arg, obs, body):
        here = (body["x"], body["y"])
        if verb == "STOP":
            return None
        if verb == "GOTO":
            if arg not in macro.SPOTS:
                return f"no station {arg!r}"
            sp = macro.SPOTS[arg][0]
            self._pose = (sp.x, sp.y, sp.rot)
        elif verb == "PICK":
            tag = int(arg)
            self._target_tag = tag
            if body.get("carrying") is not None:
                return "hands full"
            pos = {t: (x, y) for t, x, y in obs.get("tags") or ()}
            if tag not in pos:
                return f"#{tag} not on the table"
            a = macro.approach(*pos[tag], body)
            if a is None:
                return f"#{tag} is out of reach"
            self._pose = a
        elif verb == "PLACE":
            if body.get("carrying") is None:
                return "nothing to place"
            s = macro.station_at(body)
            if s is None:
                return "not at a station"
            sp = self._free_spot(s, obs, body)
            if sp is None:
                return f"{macro.STATION_NAME[s]} is full"
            self._pose = (sp.x, sp.y, sp.rot)
        else:
            return f"unknown action {self.current!r}"
        self._path = plan(here, self._pose[:2])
        self._phase = "drive"
        self._best, self._best_at = math.inf, obs.get("now", 0.0)
        return None

    def _free_spot(self, stype, obs, body):
        """Nearest slot at the station whose drop point has no item on it."""
        free = macro.free_spots(stype, obs, body.get("carrying"))
        if not free:
            return None
        return min(free, key=lambda sp: math.hypot(body["x"] - sp.x, body["y"] - sp.y))

    def _drive(self, body, now):
        """Command toward the next waypoint, or None once at the last one."""
        x, y, rot = body["x"], body["y"], body["rot"]
        while self._path:
            wx, wy = self._path[0]
            last = len(self._path) == 1
            d = math.hypot(wx - x, wy - y)
            if d < (POS_TOL if last else PASS_TOL):
                self._path.pop(0)
                self._best = math.inf
                self._best_at = now
                continue
            break
        else:
            return None

        if d < self._best - 3.0:
            self._best, self._best_at = d, now
        elif now - self._best_at > STUCK_SECONDS:
            self._fail("blocked")
            return {"throttle": 0.0, "turn": 0.0}

        err = wrap(macro.heading(wx - x, wy - y) - rot)
        if last and d < 40.0 and abs(err) > math.pi / 2:
            # Overshot a little: back up rather than turning around.
            back = wrap(err - math.pi)
            return {"throttle": -_clamp(d / 120.0, 0.12, 1.0), "turn": _turn(back)}
        if abs(err) > 0.35:
            return {"throttle": 0.0, "turn": _turn(err)}
        speed = _clamp(d / 120.0, 0.12, 1.0) if last else 1.0
        return {"throttle": speed * math.cos(err), "turn": _turn(err)}

    def _done(self):
        self.status = "done"
        self._phase = None
        return {"throttle": 0.0, "turn": 0.0}

    def _fail(self, reason):
        self.status = "failed"
        self.reason = reason
        self._phase = None
        return {"throttle": 0.0, "turn": 0.0}


def _turn(err):
    """Proportional turn with a floor, so small errors still close."""
    t = _clamp(err * 2.5)
    if 0.0 < abs(t) < 0.08:
        t = math.copysign(0.08, t)
    return t
