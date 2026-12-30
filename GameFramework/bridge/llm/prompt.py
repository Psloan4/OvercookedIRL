"""What a model reads (the fixed instructions, and the kitchen right now) and the
form its answer must take."""

from __future__ import annotations

from bridge import macro, recipes
from bridge.engine import FOOD_TAGS
from config import COMBINATIONS, GAME_SECONDS, STATION_DEFS

MAX_TASKS = 4

_DEF = {stype: d for stype, d in zip(("1", "2a", "2b", "3"), STATION_DEFS)}

SCHEMA = {
    "type": "object",
    "properties": {
        "note": {"type": "string",
                 "description": "Your plan in at most 12 words."},
        "tasks": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {
                    "do": {"type": "string", "enum": ["move", "attend"]},
                    "item": {"type": ["integer", "null"],
                             "description": "Item number for move; null for attend."},
                    "station": {"type": "string", "enum": list(macro.STATIONS)},
                },
                "required": ["do", "item", "station"],
                "additionalProperties": False,
            },
        },
    },
    "required": ["note", "tasks"],
    "additionalProperties": False,
}


def instructions() -> str:
    """The fixed part of the prompt. Recipes and times come from recipes.py
    and config.py, so they follow the game when it changes."""
    names = macro.STATION_NAME
    lines = [
        "You are a cook in a fast two-player cooking game. Your partner is the "
        "other cook. You share one score, so work as a team: do the jobs your "
        "partner is not doing, and don't touch what they are using.",
        f"A round lasts {GAME_SECONDS} seconds. Each delivered order scores 10.",
        "",
        "STATIONS",
    ]
    for s, d in _DEF.items():
        about = f"{s} {names[s]}: {d['scan_time']} s per item."
        if s in macro.GATED:
            about += (" Works only while a cook (either of you) stands there, on "
                      "one item at a time; walking away loses the progress.")
        else:
            about += " Works by itself, on several items at once."
        spoils = sorted({say(st["makes"]) for o in recipes.active_orders()
                         for st in recipes.RECIPES[o]["steps"]
                         if st["at"] == s and st["makes"] in d["burn_type"]})
        if spoils:
            about += (f" Take {' and '.join(spoils)} away once done: ruined "
                      f"{d.get('burn_time', d['scan_time'])} s later.")
        lines.append(about)
    lines += [
        "4 Delivery: hand in finished orders. Also the bin: anything burnt, "
        "melted, trash or unwanted put here comes back as a fresh ingredient. "
        "Ingredients start here.",
        "",
        "RECIPES (item -> station -> result)",
    ]
    for order in recipes.active_orders():
        r = recipes.RECIPES[order]
        steps = []
        for s in r["steps"]:
            what = " + ".join(say(t) for t in s["takes"])
            made = f" -> {say(s['makes'])}" if s["makes"] else ""
            steps.append(f"{what} -> {s['at']} {names[s['at']]}{made}")
        lines.append(f"{r['name']}: " + "; ".join(steps))
    lines += [
        "On Assembling the patty keeps its number and becomes the burger; the "
        "cheese turns into trash, to be taken to Delivery.",
        "Ice cream comes out vanilla, chocolate or strawberry; any of them "
        "fills the order.",
        "",
        "YOUR ANSWER",
        f"Up to {MAX_TASKS} tasks, done in order:",
        '- move: carry an item to a station, e.g. {"do":"move","item":2,'
        '"station":"2a"}. If the item is still being worked on where it is, '
        "you stand there until it is done and then take it, so slicing and "
        "carrying on is two moves in a row. You carry one item at a time; if "
        "you are already holding something, move that first.",
        '- attend: stand at a station until the food there is done, e.g. '
        '{"do":"attend","item":null,"station":"3"}.',
        "Each task takes about 3 to 6 seconds plus any waiting. Don't stand "
        "waiting for Cooking when there is something else to do.",
        "Give the tasks that come after the one marked as being finished, "
        "without repeating it. Your answer replaces your earlier plan, so "
        "list again whatever you still mean to do, and keep to that plan "
        "unless something changed. An empty list means stay where you are.",
        "The game keeps running while you think, so decide quickly.",
    ]
    return "\n".join(lines)


def say(state) -> str:
    return recipes.label(str(state or "?"))


def _state_of(state, tag):
    return (state.get("items", {}).get(str(tag)) or {}).get("state")


def unfinished(state, tags, tag) -> bool:
    """Is this item, where it lies, still going to turn into something? True
    also while it waits its turn or for a cook to stand there; False once it
    is only burning, or needs an ingredient that isn't there. tags is
    {tag: (x, y)}."""
    if tag not in tags:
        return False
    s = macro.where(*tags[tag])
    d = _DEF.get(s)
    st = _state_of(state, tag)
    if d is None or st not in d["type"] or st in d["burn_type"]:
        return False
    if st not in d["combinable"]:
        return True
    here = {_state_of(state, t) for t, p in tags.items()
            if t != tag and macro.where(*p) == s}
    return any((st == c["base"] and c["add_on"] in here)
               or (st == c["add_on"] and c["base"] in here) for c in COMBINATIONS)


def _place(body) -> str:
    s = macro.station_at(body)
    return f"at {macro.STATION_NAME[s]} ({s})" if s else "walking"


def task_text(task) -> str:
    if task["do"] == "move":
        return f"move #{task['item']} to {macro.STATION_NAME[task['station']]}"
    return f"attend {macro.STATION_NAME[task['station']]}"


def _action_text(action) -> str:
    verb, arg = macro.parse(action)
    return {"PICK": f"pick up #{arg}",
            "GOTO": f"go to {macro.STATION_NAME.get(arg, arg)}",
            "PLACE": "put it down", "STOP": "stop"}.get(verb, str(action))


def pending(status) -> list[str]:
    """A body's running action and its queue, from its executor's snapshot."""
    status = status or {}
    running = [status["action"]] if status.get("status") == "running" else []
    return running + list(status.get("queue") or ())


def describe(obs, state, me, current=None, waiting=False, plan=(), recent=()) -> str:
    """The changing part of the prompt: the kitchen right now."""
    bodies = obs.get("bodies") or {}
    held = {b.get("carrying"): n for n, b in bodies.items()
            if b.get("carrying") is not None}
    hands = lambda b: "hands empty" if b.get("carrying") is None else \
        f"holding #{b['carrying']} {say(_state_of(state, b['carrying']))}"

    orders = [recipes.RECIPES.get(o["type"], {}).get("name", o["type"])
              for o in state.get("orders", [])]
    out = [f"Time left: {state.get('time_left', 0):.0f} s. Score: {state.get('points', 0)}.",
           "Open orders, oldest first: " + (", ".join(orders) or "none"), ""]

    body = bodies[me]
    out.append(f"YOU: {_place(body)}, {hands(body)}.")
    if current is not None:
        out.append(f"  Now: {task_text(current)} "
                   + ("(waiting for food: repeat it first to keep waiting, or leave it out to go)" if waiting
                      else "(being finished)"))
    if plan:
        out.append("  Your earlier plan after that: "
                   + "; ".join(task_text(t) for t in plan))
    for name, b in bodies.items():
        if name == me:
            continue
        out.append(f"PARTNER: {_place(b)}, {hands(b)}.")
        todo = pending((obs.get("macro") or {}).get(name))
        if todo:
            out.append("  They are going to: " + ", then ".join(map(_action_text, todo)))

    out += ["", "ITEMS"]
    scans, burning = state.get("scans", {}), state.get("burning", {})
    tags = {t: (x, y) for t, x, y in obs.get("tags") or ()}
    for t in sorted(tags):
        if t not in FOOD_TAGS:
            continue
        st = _state_of(state, t)
        line = f"#{t} {say(st)}: "
        if t in held:
            line += "in your hands" if held[t] == me else "in your partner's hands"
        else:
            s = macro.where(*tags[t])
            line += f"on {macro.STATION_NAME[s]} ({s})" if s else "on the floor"
            d, done = _DEF.get(s), scans.get(str(t))
            if done is not None and d is not None:
                if burning.get(str(t)):
                    left = (1 - done) * d.get("burn_time", d["scan_time"])
                    line += f", ready, ruined in {left:.0f} s"
                else:
                    line += f", done in {(1 - done) * d['scan_time']:.0f} s"
            elif unfinished(state, tags, t):
                line += ", not started" + (
                    " (needs a cook standing there)" if s in macro.GATED else "")
        out.append(line)
    if recent:
        out += ["", "JUST HAPPENED"] + list(recent)
    return "\n".join(out)
