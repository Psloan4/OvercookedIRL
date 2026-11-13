"""Click-to-act: the high-level actions a body can take, and where they lead.

    STOP            cancel whatever is running and stand still
    GOTO:<stype>    walk to a station ("1" "2a" "2b" "3", or "4" the board) and
                    face it; standing at a gated one is how a body attends it
    PICK:<tag>      walk to that item and pick it up
    PLACE           put what you hold down at the station you are standing at

VOCAB is fixed (every station, every tag in FOOD_TAGS), so a model can output a
class index and `legal()` gives the mask. The panel in Godot, the executor and
dataset.py all read legality from here, so none of them can disagree.

Geometry mirrors bridge_map.gd / bridge_player.gd, in config.py's full-frame
pixels (the frame obs reports bodies in). The table is solid; the board is not.
"""

from __future__ import annotations

import math

from bridge.engine import FOOD_TAGS, bridge_final_def
from config import (FINAL_STATION_SECTIONS, IDS, STAGE_COLORS, STATION_COLORS,
                    STATION_DEFS, TABLE_REGION)
from actions import NAME_TO_STYPE

# --- Vocabulary -------------------------------------------------------------

STATIONS = ("1", "2a", "2b", "3", "4")
STATION_NAME = {NAME_TO_STYPE[d["name"]]: d["name"] for d in STATION_DEFS}
STATION_NAME["4"] = "Delivery"

STOP = "STOP"
PLACE = "PLACE"
VOCAB = ((STOP,)
         + tuple(f"GOTO:{s}" for s in STATIONS)
         + tuple(f"PICK:{t}" for t in sorted(FOOD_TAGS))
         + (PLACE,))
INDEX = {a: i for i, a in enumerate(VOCAB)}


def parse(action_id: str) -> tuple[str, str | None]:
    """"PICK:3" -> ("PICK", "3"); "PLACE" -> ("PLACE", None)."""
    verb, _, arg = str(action_id).partition(":")
    return verb, (arg or None)


# --- Body and world geometry --------------------------------------------------

# bridge_map.gd: a third of the Cooking station's short side, tripled in area.
_COOK = next(d for d in STATION_DEFS if d["name"] == "Cooking")
BODY_RADIUS = min(_COOK["w"], _COOK["h"]) / 3.0 * 0.5 * math.sqrt(3.0)
# bridge_player.gd: NOSE_LEN 0.9, NOSE_INSET 0.85, DROP_CLEARANCE 28,
# GRAB_RADIUS = BridgeItem.SIZE.x * 0.5 + 12 (SIZE 46).
ARM = BODY_RADIUS * (1.0 + 0.9 * 0.85)
DROP = BODY_RADIUS + 28.0
GRAB_RADIUS = 46 * 0.5 + 12.0
PRESENCE_REACH = 70.0               # bridge_map.gd

# Gap left between the body and the table edge when parked at a station: the
# drop point then lands DROP - (r + PARK_GAP) inside the edge (~24 px).
PARK_GAP = 4.0
STANDOFF = BODY_RADIUS + PARK_GAP
# A body this close to a parking spot counts as standing at that station.
AT_RADIUS = 60.0
# Deepest an item can sit inside the table edge and still be grabbed.
MAX_REACH_DEPTH = (ARM - BODY_RADIUS) + GRAB_RADIUS - 6.0

TX, TY, TW, TH = TABLE_REGION
TABLE = (TX, TY, TX + TW, TY + TH)                  # x0, y0, x1, y1
_F = bridge_final_def()
BOARD = (_F["x"], _F["y"], _F["x"] + _F["w"], _F["y"] + _F["h"])

# Outward normal of the table edge each station touches.
_NORMAL = {"1": (-1.0, 0.0), "2a": (0.0, -1.0), "2b": (0.0, 1.0), "3": (1.0, 0.0)}
_RECT = {NAME_TO_STYPE[d["name"]]: (d["x"], d["y"], d["x"] + d["w"], d["y"] + d["h"])
         for d in STATION_DEFS}
_RECT["4"] = BOARD
GATED = {NAME_TO_STYPE[d["name"]] for d in STATION_DEFS if d.get("player_zone")}


class Spot:
    """Where a body stands to put something down: its centre, the heading it
    faces (rot, Godot's convention: 0 up, clockwise positive) and the point
    an item it releases lands on."""

    def __init__(self, stype, x, y, rot, drop):
        self.stype, self.x, self.y, self.rot, self.drop = stype, x, y, rot, drop

    def __repr__(self):
        return f"Spot({self.stype}, {self.x:.0f},{self.y:.0f})"


def heading(dx, dy) -> float:
    """rot that faces along (dx, dy). A body faces (sin rot, -cos rot)."""
    return math.atan2(dx, -dy)


def _station_spots(stype) -> list[Spot]:
    """Slots along the station's outer edge, at least an item and a bit apart,
    middle first: three on the short Slicing / Assembling edges, five on the
    long Cooking / Plating ones. GOTO parks at the middle; PLACE takes a free
    one.
    """
    x0, y0, x1, y1 = _RECT[stype]
    if stype == "4":
        # The board is floor, not furniture: face it from the lane side and
        # drop on a section divider midway between the two columns, or on any
        # block's resting place (bridge_map.gd's layout) that is empty -- a
        # delivered or binned block stays where it was dropped, so without the
        # resting places the board would fill up.
        cx = (x0 + x1) / 2.0
        n = len(FINAL_STATION_SECTIONS)
        sec = (y1 - y0) / n
        drops = [(cx, y0 + sec * k) for k in (2, 3, 1, 4)]
        drops += [(x0 + (x1 - x0) * f, y0 + sec * (row + 0.5))
                  for row in range(n) for f in (0.70, 0.30)]
        return [Spot(stype, dx + DROP, dy, heading(-1, 0), (dx, dy))
                for dx, dy in drops]
    nx, ny = _NORMAL[stype]
    spots = []
    fracs = (0.5, 0.2, 0.8) if ny else (0.5, 0.3, 0.7, 0.1, 0.9)
    for f in fracs:
        if nx:   # left / right edge, slots run down it
            ex = x0 if nx < 0 else x1
            ey = y0 + (y1 - y0) * f
        else:    # top / bottom edge, slots run along it
            ex = x0 + (x1 - x0) * f
            ey = y0 if ny < 0 else y1
        cx, cy = ex + nx * STANDOFF, ey + ny * STANDOFF
        spots.append(Spot(stype, cx, cy, heading(-nx, -ny),
                          (cx - nx * DROP, cy - ny * DROP)))
    return spots


SPOTS = {s: _station_spots(s) for s in STATIONS}


def in_rect(x, y, r, pad=0.0) -> bool:
    return r[0] - pad <= x <= r[2] + pad and r[1] - pad <= y <= r[3] + pad


def station_at(body) -> str | None:
    """The station whose parking spot the body is standing on, if any."""
    best, best_d = None, AT_RADIUS
    for s, spots in SPOTS.items():
        for sp in spots:
            d = math.hypot(body["x"] - sp.x, body["y"] - sp.y)
            if d < best_d:
                best, best_d = s, d
    return best


SLOT_CLEAR = 40.0       # an item this close to a slot's drop point fills it


def free_spots(stype, obs, ignore=None) -> list[Spot]:
    """The station's slots with nothing sitting on the drop point. `ignore` is
    a tag not to count (the one being carried there)."""
    held = {b.get("carrying") for b in (obs.get("bodies") or {}).values()}
    tags = [(x, y) for t, x, y in obs.get("tags") or ()
            if t != ignore and t not in held]
    return [sp for sp in SPOTS[stype]
            if all(math.hypot(x - sp.drop[0], y - sp.drop[1]) > SLOT_CLEAR
                   for x, y in tags)]


def where(x, y) -> str | None:
    """Station (stype) containing a point, or None for the floor."""
    for s in STATIONS:
        if in_rect(x, y, _RECT[s]):
            return s
    return None


def approach(x, y, body=None):
    """(cx, cy, rot) a body stands at to grab an item at (x, y), or None if it
    can't be reached. On the table: from the nearest edge, as straight on as the
    table allows. Off it (board, floor): an arm's length away, from the side the
    body is on when that is clear of the table, else from the lane side.
    """
    if in_rect(x, y, TABLE):
        depths = {(-1.0, 0.0): x - TABLE[0], (1.0, 0.0): TABLE[2] - x,
                  (0.0, -1.0): y - TABLE[1], (0.0, 1.0): TABLE[3] - y}
        (nx, ny), depth = min(depths.items(), key=lambda kv: kv[1])
        if depth > MAX_REACH_DEPTH:
            return None
        off = max(ARM - depth, STANDOFF)
        ex, ey = (x, y)
        if nx:
            ex = TABLE[0] if nx < 0 else TABLE[2]
        else:
            ey = TABLE[1] if ny < 0 else TABLE[3]
        cx, cy = ex + nx * off, ey + ny * off
        return cx, cy, heading(-nx, -ny)

    dirs = []
    if body is not None:
        dx, dy = body["x"] - x, body["y"] - y
        d = math.hypot(dx, dy)
        if d > 1e-6:
            dirs.append((dx / d, dy / d))
    # Board items: from the lane (+x) first, then the other axes.
    dirs += [(1.0, 0.0), (0.0, -1.0), (0.0, 1.0), (-1.0, 0.0)]
    for ux, uy in dirs:
        cx, cy = x + ux * ARM, y + uy * ARM
        if not in_rect(cx, cy, TABLE, BODY_RADIUS + PARK_GAP):
            return cx, cy, heading(-ux, -uy)
    return None


# --- Legality and labels -------------------------------------------------------

def _pretty(state):
    return str(state or "?").replace("_", " ")


def _item_state(state, tag):
    if tag is None:
        return None
    it = (state or {}).get("items", {}).get(str(tag))
    if it:
        return it.get("state")
    return IDS.get(int(tag), "?").lower()


def legal(obs, state, me) -> list[str]:
    """Actions `me` may start now, in VOCAB order."""
    bodies = obs.get("bodies") or {}
    body = bodies.get(me)
    if body is None:
        return []
    out = [STOP] + [f"GOTO:{s}" for s in STATIONS]
    carrying = body.get("carrying")
    if carrying is None:
        held = {b.get("carrying") for b in bodies.values()}
        for t, x, y in sorted(obs.get("tags") or ()):
            if t in held or t not in FOOD_TAGS:
                continue
            if approach(x, y, body) is not None:
                out.append(f"PICK:{t}")
    else:
        s = station_at(body)
        if s is not None and free_spots(s, obs, carrying):
            out.append(PLACE)
    return out


def labels(obs, state, me, ids) -> dict[str, str]:
    """Button text for each action id."""
    bodies = obs.get("bodies") or {}
    body = bodies.get(me) or {}
    pos = {t: (x, y) for t, x, y in obs.get("tags") or ()}
    out = {}
    for a in ids:
        verb, arg = parse(a)
        if verb == "STOP":
            out[a] = "Stop"
        elif verb == "GOTO":
            out[a] = f"{STATION_NAME[arg]} ({arg})"
        elif verb == "PICK":
            t = int(arg)
            x, y = pos.get(t, (None, None))
            s = where(x, y) if x is not None else None
            at = STATION_NAME[s] if s else "floor"
            out[a] = f"{_pretty(_item_state(state, t))} @ {at}  #{t}"
        elif verb == "PLACE":
            # Also asked after a place finishes (it is still `current`), when
            # the hands are empty again.
            s = station_at(body)
            held = body.get("carrying")
            what = f" {_pretty(_item_state(state, held))}" if held is not None else ""
            out[a] = f"Place{what} @ {STATION_NAME.get(s, '?')}" if s else f"Place{what}"
    return out


# cooked_fries goes on to two stations (Plating for fries, Assembling for
# cheese fries); STAGE_COLORS marks it "green_yellow" and the arena draws a
# split ring. A button gets one colour, the arena's flat tint for it.
_SPLIT_COLOR = "#9acd32"


def colors(obs, state, me, ids) -> dict[str, str]:
    """Station colour for each action that involves one, in the colours the
    arena uses: GOTO and PLACE get their station's (config.STATION_COLORS);
    PICK gets the station the item goes to next (config.STAGE_COLORS), the
    same colour as the ring drawn around that item. The button text already
    says where the item is now. STOP and finished-with items get none."""
    body = (obs.get("bodies") or {}).get(me) or {}
    out = {}
    for a in ids:
        verb, arg = parse(a)
        c = None
        if verb == "GOTO":
            c = STATION_COLORS.get(arg)
        elif verb == "PLACE":
            c = STATION_COLORS.get(station_at(body)) if body else None
        elif verb == "PICK":
            c = STAGE_COLORS.get(_item_state(state, int(arg)))
            if c is not None and not str(c).startswith("#"):
                c = _SPLIT_COLOR
        if c:
            out[a] = c
    return out


def panel(obs, state, me, current=None, status="idle", reason="") -> dict:
    """What the Godot panel shows for one body; rides on the state reply."""
    ids = legal(obs, state, me)
    shown = ids if current is None or current in ids else ids + [current]
    return {"legal": ids, "labels": labels(obs, state, me, shown),
            "colors": colors(obs, state, me, shown),
            "current": current, "status": status, "reason": reason}
