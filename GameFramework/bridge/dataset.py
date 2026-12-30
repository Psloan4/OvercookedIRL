"""Game logs -> imitation-learning examples, one per body per decision.

    python -m bridge.dataset                         # logs/*.jsonl.gz -> logs/dataset.npz
    python -m bridge.dataset logs/a.jsonl.gz -o a.npz --every 6

Each example is one body's point of view: featurize(obs, state, me) of the
obs/state pair a log line stores, and the throttle/turn/grab that body acted
on. A bot's act() gets that same pair, so a learned policy calls featurize()
at play time and sees exactly what it was trained on.

Point of view, not player name: "me" is the body acting, "partner" the other
one. A solo round gives one example per decision with the partner block zeroed
and partner_present 0; a two-player round gives two, one from each side. So
solo and paired rounds, p1 and p2, share one training set, and one model can
drive either body.

Positions are centred on the table and scaled by SCALE. Items and the partner
also appear in my frame (fwd = ahead of me, right = to my right), which is
what steering needs and doesn't care which lane a body started in.

--every N keeps every Nth tick (60 Hz logs; 6 -> 10 decisions/s). Throttle and
turn are the window's first tick; grab is whether it was pressed anywhere in
the window, so no press is dropped. A policy trained this way should hold its
throttle/turn for N ticks and send each grab once.

--labels macro gives one example per decision instead, labelled with a
bridge.macro action (A = index into `actions`, `mask` = what was legal then):
the recorded clicks of a click-to-act body, or, for a keyboard body,
decisions read back out of its grabs (`inferred` = 1). Same X either way, so
old keyboard rounds become decision-level data too.
"""

from __future__ import annotations

import argparse
import glob
import math
import os

import numpy as np

from bridge import logger, macro
from bridge.executor import ops as executor_ops
from bridge.engine import FOOD_TAGS
from config import (COMBINATIONS, COMPLETE_STATES, GAME_SECONDS,
                    ICE_CREAM_FLAVORS, PLAYER_ZONES, RECIPIES, STATION_DEFS,
                    TABLE_REGION)
from rules.actions import NAME_TO_STYPE

_tx, _ty, _tw, _th = TABLE_REGION
CENTRE = (_tx + _tw / 2.0, _ty + _th / 2.0)
SCALE = 300.0

ZONES = tuple(PLAYER_ZONES)                       # gated stations, by zone key
STYPES = tuple(NAME_TO_STYPE[d["name"]] for d in STATION_DEFS)
ORDER_TYPES = tuple(COMPLETE_STATES)
MAX_ORDERS = 5


def _states():
    """Every item state the rules can produce, from config.py, in a fixed order."""
    out = ["inert"]
    for steps in RECIPIES.values():
        out += [s for step in steps for s in step]
    for c in COMBINATIONS:
        out += [s for step in c["states"] for s in step]
    out += list(COMPLETE_STATES)
    out += [f + "_melted" for f in ICE_CREAM_FLAVORS]
    return tuple(dict.fromkeys(out))


STATES = _states()
_STATE_INDEX = {s: i for i, s in enumerate(STATES)}


def _feature_names():
    n = ["time_left"]
    n += ["me_x", "me_y", "me_sin", "me_cos", "me_carrying"]
    n += [f"me_zone_{z}" for z in ZONES]
    n += ["partner_present", "partner_x", "partner_y", "partner_fwd",
          "partner_right", "partner_rel_sin", "partner_rel_cos",
          "partner_carrying"]
    n += [f"partner_zone_{z}" for z in ZONES]
    for s in STYPES:
        n += [f"st{s}_scanning", f"st{s}_attended"]
    for t in FOOD_TAGS:
        p = f"item{t}_"
        n += [p + k for k in ("present", "x", "y", "fwd", "right", "held_me",
                              "held_partner", "scan", "burning",
                              "combine_ready", "delivery_scan", "state_other")]
        n += [p + "state_" + s for s in STATES]
    for i in range(MAX_ORDERS):
        n += [f"order{i}_present", f"order{i}_age"]
        n += [f"order{i}_{o}" for o in ORDER_TYPES]
    return tuple(n)


FEATURES = _feature_names()
ACTIONS = ("throttle", "turn", "grab")


def featurize(obs, state, me) -> np.ndarray:
    """One body's view of a tick, laid out as FEATURES. obs/state are what
    Policy.act() receives (and what one log line stores); me is "p1" or "p2"."""
    f = []
    bodies = obs.get("bodies", {})
    b = bodies[me]
    mx, my, rot = float(b["x"]), float(b["y"]), float(b["rot"])
    fwd = (math.sin(rot), -math.cos(rot))
    right = (math.cos(rot), math.sin(rot))

    def absolute(x, y):
        return [(x - CENTRE[0]) / SCALE, (y - CENTRE[1]) / SCALE]

    def mine(x, y):
        dx, dy = x - mx, y - my
        return [(dx * fwd[0] + dy * fwd[1]) / SCALE,
                (dx * right[0] + dy * right[1]) / SCALE]

    def zone(z):
        return [float(z == k) for k in ZONES]

    f.append(float(state.get("time_left", 0.0)) / GAME_SECONDS)
    f += absolute(mx, my) + [math.sin(rot), math.cos(rot),
                             float(b.get("carrying") is not None)]
    f += zone(b.get("zone"))

    others = [n for n in bodies if n != me]
    p = bodies[others[0]] if others else None
    if p is None:
        f += [0.0] * (8 + len(ZONES))
    else:
        px, py, prot = float(p["x"]), float(p["y"]), float(p["rot"])
        f += [1.0] + absolute(px, py) + mine(px, py)
        f += [math.sin(prot - rot), math.cos(prot - rot),
              float(p.get("carrying") is not None)]
        f += zone(p.get("zone"))

    stations = state.get("stations", {})
    for s in STYPES:
        st = stations.get(s, {})
        f += [float(st.get("state") == "scanning"),
              float(bool(st.get("player_present", True)))]

    where = {int(t): (float(x), float(y)) for t, x, y in obs.get("tags", [])}
    items = state.get("items", {})
    scans = state.get("scans", {})
    burning = state.get("burning", {})
    ready = set(state.get("combine_ready", []))
    delivery = state.get("delivery_scans", {})
    held_me = b.get("carrying")
    held_partner = p.get("carrying") if p is not None else None
    for t in FOOD_TAGS:
        k = str(t)
        onehot = [0.0] * len(STATES)
        if t not in where:
            f += [0.0] * 12 + onehot
            continue
        x, y = where[t]
        s = items.get(k, {}).get("state")
        i = _STATE_INDEX.get(s)
        if i is not None:
            onehot[i] = 1.0
        f += [1.0] + absolute(x, y) + mine(x, y)
        f += [float(held_me == t), float(held_partner == t),
              float(scans.get(k, 0.0)), float(bool(burning.get(k))),
              float(k in ready), float(delivery.get(k, 0.0)),
              float(s is not None and i is None)]
        f += onehot

    now = float(state.get("now", obs.get("now", 0.0)))
    orders = state.get("orders", [])[:MAX_ORDERS]
    for i in range(MAX_ORDERS):
        if i < len(orders):
            o = orders[i]
            f += [1.0, (now - float(o["time"])) / GAME_SECONDS]
            f += [float(o["type"] == t) for t in ORDER_TYPES]
        else:
            f += [0.0] * (2 + len(ORDER_TYPES))

    return np.asarray(f, dtype=np.float32)


def action(inputs) -> np.ndarray:
    return np.asarray([float(inputs.get("throttle", 0.0)),
                       float(inputs.get("turn", 0.0)),
                       float(bool(inputs.get("grab")))], dtype=np.float32)


def _load(path):
    lines = list(logger.read(path))
    if not lines or lines[0].get("kind") != "header":
        raise ValueError(f"{path}: no header")
    header = lines[0]
    if header.get("schema") not in logger.SCHEMAS:
        raise ValueError(f"{path}: schema {header.get('schema')}, "
                         f"expected one of {logger.SCHEMAS}")
    # The reset tick carries no bodies; nothing acted on it.
    ticks = [(i, l) for i, l in enumerate(lines)
             if l.get("kind") == "tick" and l["obs"].get("bodies")]
    return header, ticks


def _driven(entry) -> bool:
    """A body whose throttle/turn/grab came from software -- a bot, or the
    executor behind a click panel -- rather than a person's keys."""
    return entry.get("kind") == "bot" or entry.get("control") == "actions"


def from_log(path, every=1, include_bots=False):
    """(header, {player: (X, A, ticks)}) for one log, motor labels. Bodies
    whose motor commands came from software (bots, click-to-act executors)
    are left out unless include_bots, so a dataset imitates people's hands."""
    header, ticks = _load(path)
    roster = header.get("players", {})
    out = {}
    for me in roster:
        if _driven(roster[me]) and not include_bots:
            continue
        X, A, T = [], [], []
        for w in range(0, len(ticks), every):
            window = ticks[w:w + every]
            i, first = window[0]
            if me not in first["obs"]["bodies"]:
                continue
            a = action(first["obs"].get("inputs", {}).get(me, {}))
            a[2] = float(any(l["obs"].get("inputs", {}).get(me, {}).get("grab")
                             for _, l in window))
            X.append(featurize(first["obs"], first["state"], me))
            A.append(a)
            T.append(i)
        if X:
            out[me] = (np.stack(X), np.stack(A), np.asarray(T, dtype=np.int32))
    return header, out


# --- Decision-level (macro) labels ----------------------------------------------

def _mask(obs, state, me, chosen, plan=()) -> np.ndarray:
    """What was on offer: legal once `plan` (what was running and queued when
    the click was made) has run, as the panel showed it."""
    m = np.zeros(len(macro.VOCAB), dtype=bool)
    for a in macro.legal_after(obs, state, me, plan):
        m[macro.INDEX[a]] = True
    # The click was made against the panel a frame or two earlier (and an
    # inferred one against no panel at all), so the action taken always
    # counts as available.
    m[macro.INDEX[chosen]] = True
    return m


def _clicked(ticks, me, when="click", kind="human"):
    """[(index into ticks, action id, plan, via, click)] from a log's choices.

    when="click": one per action clicked (queued or done now), on the tick of
    the click, with the plan it was queued behind -- the moment the player
    decided. A map click that meant GO TO + PLACE gives two, sharing `click`
    (the second planned behind the first). when="start": one per action
    begun, on the tick it began, with no plan -- the moment an agent acting
    one step at a time would decide; `via` is then unknown (""). Logs from
    before queueing record no starts; there a click was a start.

    via is where the click came from: "panel", "map" or "bot" (older logs
    don't say: "panel" for a person, "bot" for a bot).
    """
    out = []
    click = 0
    default_via = "bot" if kind == "bot" else "panel"
    for k, (_, l) in enumerate(ticks):
        o = l["obs"]
        m = (o.get("macro") or {}).get(me) or {}
        if when == "start" and "started" in m:
            if m["started"]:
                out.append((k, m["started"], (), "", click))
                click += 1
            continue
        for op in executor_ops((o.get("choices") or {}).get(me)):
            if op.get("op", "now") not in ("add", "now") or op.get("dropped"):
                continue
            actions = op.get("actions") or ([op["action"]] if op.get("action") else [])
            plan = tuple(op.get("queue", ()))
            for j, a in enumerate(actions):
                out.append((k, a, plan + tuple(actions[:j]),
                            op.get("via", default_via), click))
            if actions:
                click += 1
    return out


def _inferred(ticks, me):
    """[(index into ticks, action id, (), "inferred", event)] read back out of
    a keyboard round.

    Every grab that changes what the body holds is an event: picking up #t
    is PICK:t; a put-down that lands on a station is GOTO:<station> then
    PLACE. PICK and the GOTO after it are dated to the tick after the previous
    event, PLACE to the release itself, since a keyboard log can't say when
    the player made up their mind. A put-down off every station has no macro
    equivalent and is dropped.
    """
    out = []
    since = 0                       # first tick after the last event
    for k in range(len(ticks) - 1):
        obs, nxt = ticks[k][1]["obs"], ticks[k + 1][1]["obs"]
        if not (obs.get("inputs", {}).get(me) or {}).get("grab"):
            continue
        before = (obs["bodies"].get(me) or {}).get("carrying")
        after = ((nxt.get("bodies") or {}).get(me) or {}).get("carrying")
        if before == after:
            continue
        event = len({e[4] for e in out})
        if before is None:
            out.append((since, f"PICK:{after}", (), "inferred", event))
        else:
            pos = {t: (x, y) for t, x, y in nxt.get("tags") or ()}
            s = macro.where(*pos[before]) if before in pos else None
            if s is not None:
                out.append((since, f"GOTO:{s}", (), "inferred", event))
                out.append((k, macro.PLACE, (), "inferred", event))
        since = k + 1
    return out


def from_log_macro(path, include_bots=False, when="click"):
    """(header, {player: (X, A, M, ticks, inferred, via, click)}) for one log,
    one example per decision. Click-to-act bodies give their recorded choices
    (dated by `when`, see _clicked); keyboard bodies give decisions inferred
    from their grabs (inferred=1). Bots are left out unless include_bots.
    via and click say where each came from and which ones one click made."""
    header, ticks = _load(path)
    roster = header.get("players", {})
    out = {}
    for me in roster:
        kind = roster[me].get("kind")
        if kind == "bot" and not include_bots:
            continue
        live = roster[me].get("control") == "actions"
        events = _clicked(ticks, me, when, kind) if live else _inferred(ticks, me)
        X, A, M, T, V, C = [], [], [], [], [], []
        for k, a, plan, via, click in events:
            if a not in macro.INDEX:
                continue
            i, l = ticks[k]
            if me not in l["obs"]["bodies"]:
                continue
            X.append(featurize(l["obs"], l["state"], me))
            A.append(macro.INDEX[a])
            M.append(_mask(l["obs"], l["state"], me, a, plan))
            T.append(i)
            V.append(via)
            C.append(click)
        if X:
            out[me] = (np.stack(X), np.asarray(A, dtype=np.int32), np.stack(M),
                       np.asarray(T, dtype=np.int32),
                       np.full(len(X), not live, dtype=bool),
                       np.asarray(V), np.asarray(C, dtype=np.int32))
    return header, out


def build(paths, every=1, include_bots=False, strict_rules=False, labels="motor",
          when="click"):
    """Stacks every log's examples. Returns the arrays np.savez writes."""
    current = logger.rules_hash()
    X, A, M, E, P, T, I, files, skipped = [], [], [], [], [], [], [], [], []
    V, C = [], []
    for path in paths:
        try:
            if labels == "macro":
                header, views = from_log_macro(path, include_bots, when)
            else:
                header, views = from_log(path, every, include_bots)
        except (ValueError, KeyError) as e:
            skipped.append(f"{os.path.basename(path)}: {e}")
            continue
        stale = header.get("rules_hash") != current
        if stale and strict_rules:
            skipped.append(f"{os.path.basename(path)}: rules "
                           f"{header.get('rules_hash')} != current {current}")
            continue
        ep = len(files)
        files.append(path)
        for me, view in views.items():
            if labels == "macro":
                x, a, m, t, inf, via, click = view
                M.append(m)
                I.append(inf)
                V.append(via)
                C.append(click)
            else:
                x, a, t = view
            X.append(x)
            A.append(a)
            E.append(np.full(len(x), ep, dtype=np.int32))
            P.append(np.full(len(x), me))
            T.append(t)
        n = sum(len(v[0]) for v in views.values())
        print(f"  {os.path.basename(path)}  {'+'.join(views) or '-'}  "
              f"{n} examples{'  (older rules)' if stale else ''}")
    for s in skipped:
        print(f"  skipped {s}")
    if not X:
        raise SystemExit("no examples")
    data = {
        "X": np.concatenate(X), "A": np.concatenate(A),
        "episode": np.concatenate(E), "player": np.concatenate(P),
        "tick": np.concatenate(T),
        "features": np.asarray(FEATURES),
        "files": np.asarray(files), "every": np.int32(every),
        "rules_hash": np.asarray(current), "labels": np.asarray(labels),
        "decision_time": np.asarray(when),
    }
    if labels == "macro":
        data["mask"] = np.concatenate(M)
        data["inferred"] = np.concatenate(I)
        # Where each decision came from (panel / map / bot / inferred, "" for
        # --decision-time start), and which click made it: a map click that
        # meant GO TO + PLACE gives two rows with one click number. Unique
        # with episode and player.
        data["via"] = np.concatenate(V)
        data["click"] = np.concatenate(C)
        data["actions"] = np.asarray(macro.VOCAB)
    else:
        data["actions"] = np.asarray(ACTIONS)
    return data


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="*",
                    help="log files (default: every log in the log dir)")
    ap.add_argument("-o", "--out", default=None,
                    help="default logs/dataset.npz (motor) or logs/macro.npz")
    ap.add_argument("--labels", default="motor", choices=("motor", "macro"),
                    help="motor: throttle/turn/grab per tick window; "
                         "macro: one bridge.macro action per decision")
    ap.add_argument("--every", type=int, default=6,
                    help="motor only: keep every Nth tick (default 6: 10/s)")
    ap.add_argument("--decision-time", default="click", choices=("click", "start"),
                    help="macro only: date a queued action by its click "
                         "(default) or by when it began")
    ap.add_argument("--include-bots", action="store_true",
                    help="also learn from bot-driven bodies")
    ap.add_argument("--strict-rules", action="store_true",
                    help="skip logs recorded under different rules")
    a = ap.parse_args()
    paths = a.logs or sorted(glob.glob(os.path.join(logger.DEFAULT_DIR,
                                                    "*.jsonl.gz")))
    out = a.out or os.path.join(logger.DEFAULT_DIR, "dataset.npz"
                                if a.labels == "motor" else "macro.npz")
    data = build(paths, a.every, a.include_bots, a.strict_rules, a.labels,
                 a.decision_time)
    np.savez_compressed(out, **data)
    X, A = data["X"], data["A"]
    solo = float((X[:, FEATURES.index("partner_present")] == 0).mean())
    head = (f"{len(X)} examples x {X.shape[1]} features from "
            f"{len(data['files'])} logs, {solo:.0%} solo")
    if a.labels == "macro":
        inf = int(data["inferred"].sum())
        print(f"{head}, {len(X) - inf} clicked + {inf} inferred decisions, "
              f"{len(macro.VOCAB)} actions -> {out}")
    else:
        print(f"{head}, {int(A[:, 2].sum())} grabs -> {out}")
