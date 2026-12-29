"""A cook run by a Claude or OpenAI model, playing live beside a person.

    python -m bridge.server --p1-control actions --p1 alice --p2-bot bridge.llm:ClaudePlayer
    python -m bridge.server --p1 alice --p2-bot bridge.llm:ClaudePlayer:claude-sonnet-5-5:low
    python -m bridge.server --p1 alice --p2-bot bridge.llm:OpenAIPlayer:gpt-6.2-sol:low
    python -m bridge.host --p2-bot bridge.llm:ClaudePlayer      # person on a lab computer

    python -m bridge.llm check [MODEL] [EFFORT]   # is the key good, how fast is it
    python -m bridge.llm report [LOG]             # how the model did in a round

Claude needs `pip install anthropic` and an API key in ANTHROPIC_API_KEY (or
an `ant auth login` sign-in). OpenAI needs `pip install openai` and
OPENAI_API_KEY. A key saved for good can go in OVERCOOKED_ANTHROPIC_KEY or
OVERCOOKED_OPENAI_KEY instead, which only this game reads.

The game never waits for the model. A request runs on its own thread while the
body carries on, and the work is split in two:

  the model   decides what to do, as a short list of tasks: move an item to a
              station, or attend a station. It is asked again when the list
              runs low and when something changes (the partner clicks something
              new, an order arrives, food finishes, a task fails).
  this file   carries tasks out as PICK / GOTO / PLACE, the same actions a
              clicking player has. It decides nothing about cooking. It only
                * waits for food to finish where it is before lifting it
                * gives up a task when the partner has the item, or is already
                  on the way to pick it up
                * drops the rest of the list when a task fails, and asks again

These rules are the same for every model, so differences in play come from the
model. If a request fails the body stands still until the next one works; there
is no scripted cook to fall back on, since that would score for the model.

Every request is saved in the game log, on the tick it was answered, under
obs["thinking"][player]: why it was asked, the text sent, the answer, how long
it took, the tokens, and how long the body stood idle because of it.
"""

from __future__ import annotations

import glob
import hashlib
import importlib
import json
import os
import queue
import statistics
import sys
import threading
import time

from bridge import macro, recipes
from bridge.engine import FOOD_TAGS
from config import BASE_STATES, COMBINATIONS, GAME_SECONDS, STATION_DEFS

DEFAULT_EFFORT = "low"
# "none" is no thinking, where the model allows it. "default" sends no effort
# at all, for models that don't take one.
EFFORTS = ("none", "minimal", "low", "medium", "high", "xhigh", "max", "default")

MAX_TASKS = 4
MIN_GAP = 1.0           # s between requests, however much is happening
IDLE_RETRY = 2.0        # s before asking again when the model chose to wait
REQUEST_TIMEOUT = 20.0  # s before a request is given up on
RECENT = 6              # events the model is reminded of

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


# ---------------- what the model reads ----------------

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
        spoils = sorted({_say(st["makes"]) for o in recipes.active_orders()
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
            what = " + ".join(_say(t) for t in s["takes"])
            made = f" -> {_say(s['makes'])}" if s["makes"] else ""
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


def _say(state) -> str:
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


def _task_text(task) -> str:
    if task["do"] == "move":
        return f"move #{task['item']} to {macro.STATION_NAME[task['station']]}"
    return f"attend {macro.STATION_NAME[task['station']]}"


def _action_text(action) -> str:
    verb, arg = macro.parse(action)
    return {"PICK": f"pick up #{arg}",
            "GOTO": f"go to {macro.STATION_NAME.get(arg, arg)}",
            "PLACE": "put it down", "STOP": "stop"}.get(verb, str(action))


def _pending(status) -> list[str]:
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
        f"holding #{b['carrying']} {_say(_state_of(state, b['carrying']))}"

    orders = [recipes.RECIPES.get(o["type"], {}).get("name", o["type"])
              for o in state.get("orders", [])]
    out = [f"Time left: {state.get('time_left', 0):.0f} s. Score: {state.get('points', 0)}.",
           "Open orders, oldest first: " + (", ".join(orders) or "none"), ""]

    body = bodies[me]
    out.append(f"YOU: {_place(body)}, {hands(body)}.")
    if current is not None:
        out.append(f"  Now: {_task_text(current)} "
                   + ("(waiting for food: repeat it first to keep waiting, or leave it out to go)" if waiting
                      else "(being finished)"))
    if plan:
        out.append("  Your earlier plan after that: "
                   + "; ".join(_task_text(t) for t in plan))
    for name, b in bodies.items():
        if name == me:
            continue
        out.append(f"PARTNER: {_place(b)}, {hands(b)}.")
        todo = _pending((obs.get("macro") or {}).get(name))
        if todo:
            out.append("  They are going to: " + ", then ".join(map(_action_text, todo)))

    out += ["", "ITEMS"]
    scans, burning = state.get("scans", {}), state.get("burning", {})
    tags = {t: (x, y) for t, x, y in obs.get("tags") or ()}
    for t in sorted(tags):
        if t not in FOOD_TAGS:
            continue
        st = _state_of(state, t)
        line = f"#{t} {_say(st)}: "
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


# ---------------- asking without stopping the game ----------------

class Background:
    """Runs one call at a time on its own thread. poll() returns None until it
    is done, then (result, error, seconds) once. A call abandoned by drop()
    is ignored when it comes back."""

    def __init__(self, call):
        self.call = call
        self._box = None

    def start(self, text, now):
        box = self._box = queue.Queue()

        def work():
            t0 = time.perf_counter()
            result, error = None, None
            try:
                result = self.call(text)
            except Exception as e:      # any failure is the player's to report
                error = f"{type(e).__name__}: {_reason(e)}"
            box.put((result, error, time.perf_counter() - t0))
        threading.Thread(target=work, daemon=True).start()

    def poll(self, now):
        try:
            answer = self._box.get_nowait() if self._box else None
        except queue.Empty:
            return None
        if answer is not None:
            self._box = None
        return answer

    def drop(self):
        self._box = None


class TaskPlayer:
    """Plays from task lists. Subclasses supply call(text), which returns
    ({"note", "tasks"}, usage) and may take as long as it likes."""

    level = "macro"
    label = "tasks"

    def __init__(self, name):
        self.name = name
        self.thinker = Background(self.call)
        self.reset()

    def call(self, text):
        raise NotImplementedError

    def reset(self, seed=None):
        self.thinker.drop()
        self.current = None         # the task being carried out
        self.plan = []              # tasks after it
        self._waiting = False       # current is only waiting for food
        self._issued = None         # action handed to the executor
        self._asked = None          # the request in flight, as it'll be logged
        self._asked_at = -1e9
        self._finished = []         # tasks finished since that request
        self._events = {"round started"}    # reasons to ask
        self._recent = []
        self._seen = None
        self._records = []

    # ---------------- each tick ----------------

    def act(self, obs, state):
        if self.name not in (obs.get("bodies") or {}):
            return {}
        now = obs["now"]
        self._collect(now)
        self._watch(obs, state)
        action = self._work(obs, state)
        if self._asked is not None and self.current is None:
            self._asked["idle"] += now - self._last
        self._last = now
        self._ask(obs, state)
        if action:
            self._issued = action
            return {"action": action}
        return {}

    def drain(self) -> list[dict]:
        """Requests answered since the last call, for the game log."""
        out, self._records = self._records, []
        return out

    # ---------------- the model ----------------

    def _ask(self, obs, state):
        now = obs["now"]
        if self._asked is not None or state.get("time_left", 0) <= 0:
            return
        if now - self._asked_at < MIN_GAP:
            return
        if self.current is None and now - self._asked_at >= IDLE_RETRY:
            self._events.add("nothing to do")
        if not self._events:
            return
        text = describe(obs, state, self.name, self.current, self._waiting,
                        self.plan, self._recent)
        self._asked = {"asked": now, "why": sorted(self._events), "text": text,
                       "idle": 0.0}
        self._asked_at = now
        self._events = set()
        self._finished = []
        self.thinker.start(text, now)

    def _collect(self, now):
        """Take in the answer, if there is one. It may be a few seconds old,
        so tasks finished meanwhile are skipped; anything else that no longer
        makes sense fails when its turn comes."""
        got = self.thinker.poll(now) if self._asked is not None else None
        if got is None:
            return
        result, error, seconds = got
        rec, self._asked = self._asked, None
        rec.update(answered=now, seconds=round(seconds, 3), idle=round(rec["idle"], 3))
        tasks = None
        if error is None:
            try:
                answer, usage = result
                rec.update(answer=answer, usage=usage)
                tasks = [_task(t) for t in answer["tasks"]][:MAX_TASKS]
            except (KeyError, TypeError, ValueError) as e:
                error = f"bad answer: {e}"
        self._records.append(rec)
        if error is not None:
            rec["error"] = error
            print(f"[{self.label}] {self.name}: no answer after {seconds:.1f}s: {error}")
            return
        print(f"[{self.label}] {self.name} {seconds:.1f}s: {answer.get('note', '')}"
              f"  [{'; '.join(map(_task_text, tasks)) or 'wait'}]")
        while tasks and tasks[0] in self._finished:
            tasks.pop(0)
        if self.current is not None and tasks:
            if tasks[0] == self.current:
                tasks.pop(0)
            elif self._waiting:
                self.current = None     # only standing by, so free to leave
            elif self.current in tasks:
                # It retold the whole plan: go on from where the body is.
                tasks = tasks[tasks.index(self.current) + 1:]
        self.plan = tasks

    # ---------------- noticing things ----------------

    def _watch(self, obs, state):
        """Turn what changed since the last tick into reasons to ask."""
        bodies = obs["bodies"]
        partner = next((n for n in bodies if n != self.name), None)
        status = (obs.get("macro") or {}).get(partner)
        seen = {
            "orders": [(o["type"], o["time"]) for o in state.get("orders", [])],
            "food": {t: it["state"] for t, it in state.get("items", {}).items()},
            "todo": _pending(status),
            "held": bodies[partner].get("carrying") if partner else None,
        }
        old, self._seen = self._seen, seen
        if old is None:
            return
        for o in seen["orders"]:
            if o not in old["orders"]:
                self._note(obs, "new order", f"new order: {_say(o[0])}")
        for t, st in seen["food"].items():
            if st != old["food"].get(t) and st not in BASE_STATES:
                self._note(obs, "food changed", f"#{t} became {_say(st)}")
        # A plan that only got shorter from the front is being carried out;
        # anything else is the partner deciding something.
        todo, was = seen["todo"], old["todo"]
        if todo and was[len(was) - len(todo):] != todo:
            self._events.add("partner's plan changed")
        if status is None and seen["held"] != old["held"]:
            self._events.add("partner picked up or put down")

    def _note(self, obs, event, text):
        self._events.add(event)
        self._recent = (self._recent + [f"{obs['now']:.0f} s: {text}"])[-RECENT:]

    # ---------------- carrying tasks out ----------------

    def _work(self, obs, state):
        """The next PICK / GOTO / PLACE, or None to let things run."""
        ex = (obs.get("macro") or {}).get(self.name, {})
        if ex.get("status") == "running":
            return None
        did, self._issued = self._issued, None
        if did and self.current and ex.get("status") == "failed":
            self._fail(obs, ex.get("reason", ""))
        # A task can be over before it starts, so look past those, but only
        # as far as the plan goes.
        for _ in range(MAX_TASKS + 1):
            if self.current is None:
                if not self.plan:
                    return None
                self.current = self.plan.pop(0)
                did = None
                if not self.plan:
                    self._events.add("plan running out")
            self._waiting = False
            kind, value = self._step(obs, state, did)
            if kind == "act":
                return value
            if kind == "wait":
                self._waiting = True
                return None
            if kind == "fail":
                self._fail(obs, value)
                return None
            self._finished.append(self.current)
            self._recent = (self._recent + [
                f"{obs['now']:.0f} s: you finished: {_task_text(self.current)}"])[-RECENT:]
            self.current = None
        return None

    def _fail(self, obs, reason):
        text = f"you could not {_task_text(self.current)}: {reason}"
        self.current, self.plan, self._waiting = None, [], False
        self._note(obs, "task failed", text)

    def _step(self, obs, state, did):
        """One step of the current task: ("act", action), ("wait", None),
        ("done", None) or ("fail", why). did is the action just completed."""
        task, dest = self.current, self.current["station"]
        me = obs["bodies"][self.name]
        tags = {t: (x, y) for t, x, y in obs.get("tags") or ()}
        here = macro.station_at(me)
        if task["do"] == "attend":
            if here != dest:
                return "act", f"GOTO:{dest}"
            busy = any(macro.where(*p) == dest and unfinished(state, tags, t)
                       for t, p in tags.items())
            return ("wait" if busy else "done"), None

        tag, carrying = task["item"], me.get("carrying")
        if did == macro.PLACE and carrying is None:
            return "done", None
        if carrying == tag:
            if here != dest or did != f"GOTO:{dest}":
                return "act", f"GOTO:{dest}"
            if not macro.free_spots(dest, obs, tag):
                return "fail", f"{macro.STATION_NAME[dest]} is full"
            return "act", macro.PLACE
        if carrying is not None:
            return "fail", f"your hands are full with #{carrying}"
        if tag not in tags:
            return "fail", "it is not on the table"
        for name, b in obs["bodies"].items():
            if name == self.name:
                continue
            if b.get("carrying") == tag:
                return "fail", "your partner has it"
            theirs = (obs.get("macro") or {}).get(name) or {}
            if theirs.get("status") == "running" and theirs.get("action") == f"PICK:{tag}":
                return "fail", "your partner is picking it up"
        at = macro.where(*tags[tag])
        if at == dest:
            return "done", None
        if unfinished(state, tags, tag):
            return ("wait", None) if here == at else ("act", f"GOTO:{at}")
        return "act", f"PICK:{tag}"


def _task(raw) -> dict:
    """A task from an answer, checked."""
    do, station = raw["do"], raw["station"]
    if do not in ("move", "attend") or station not in macro.STATIONS:
        raise ValueError(f"no such task {raw!r}")
    item = int(raw["item"]) if do == "move" else None
    if do == "move" and item not in FOOD_TAGS:
        raise ValueError(f"no item #{item}")
    return {"do": do, "item": item, "station": station}


# ---------------- the companies' APIs ----------------

class ModelPlayer(TaskPlayer):
    """What the players below share: options, connecting, and explaining a
    refused key. Each asks for the same thing in its own API's terms."""

    company = package = key_name = key_start = default_model = ""
    needs_key = True        # False if the package can sign in another way

    def __init__(self, name, *options):
        options = list(options)
        self.effort = options.pop() if options and options[-1] in EFFORTS \
            else DEFAULT_EFFORT
        self.model = ":".join(options) or self.default_model    # ids can have colons
        self.label = self.model
        self.instructions = instructions()
        try:
            self.api = importlib.import_module(self.package)
        except ImportError:
            raise SystemExit(f"The {self.company} player needs the {self.package} "
                             f"package: pip install {self.package}")
        # The usual variable wins. The game's own name is for a key saved for
        # good: under the usual one, other programs would find and use it too.
        for self.key_from in (self.key_name, self.saved_name()):
            key = os.environ.get(self.key_from) or ""
            if key:
                break
        self.key = key
        if self.needs_key and not key:
            raise SystemExit(self._no_key())
        if not all("!" <= c <= "~" for c in key):       # can't even be sent
            raise SystemExit(f"The key in {self.key_from} can't be right: "
                             f"{self.key_trouble(key)}.")
        self.client = self.connect()
        self._look_up()
        super().__init__(name)

    def connect(self):
        """The package's client. No retries: by the time one came back the
        kitchen would have moved on. The next request is made from the new
        state instead."""
        raise NotImplementedError

    @classmethod
    def saved_name(cls) -> str:
        """OVERCOOKED_ANTHROPIC_KEY, OVERCOOKED_OPENAI_KEY"""
        return "OVERCOOKED_" + cls.key_name.replace("_API", "")

    def _no_key(self) -> str:
        return (f"The {self.company} player needs your API key in the "
                f"{self.key_name} or {self.saved_name()} environment variable. "
                "If you just saved it, close this terminal's window (all of "
                "VS Code, if it's in there) and open it again.")

    def _look_up(self):
        """Look the model up before the game starts: a bad key or model name
        shows now rather than mid-round, and the slow first connection is
        out of the way."""
        api = self.api
        try:
            self.client.models.retrieve(self.model)
        except (api.AuthenticationError, api.PermissionDeniedError,
                api.BadRequestError) as e:
            why = _reason(e)
            if "scope" in why.lower():
                # A restricted key may be allowed to ask but not to look
                # models up. The first request will tell.
                print(f"[{self.label}] couldn't look the model up ({why}); going on")
                return
            hint = self.key_trouble(self.key)
            raise SystemExit(f"{self.company} turned the key in {self.key_from} down.\n"
                             f"  {self.company} says: {why}"
                             + (f"\n  Likely cause: {hint}" if hint else ""))
        except api.NotFoundError:
            raise SystemExit(f"{self.company} has no model {self.model!r} for this key.")
        except api.APIError as e:
            raise SystemExit(f"Can't reach {self.company}: {type(e).__name__}: {_reason(e)}")

    def key_trouble(self, key) -> str | None:
        """What looks wrong with the key, if anything. Never quotes it."""
        if not key:
            return None
        if "your" in key.lower() or "..." in key:
            return "it is still the example text, not a real key"
        if any(c.isspace() for c in key):
            return "it has a space or line break in it"
        if not all("!" <= c <= "~" for c in key):
            return (f"it has a character no key has, and is {len(key)} long. "
                    "Ctrl+V doesn't paste at a hidden prompt; right-click does")
        if key[0] in "\"'<" or key[-1] in "\"'>":
            return "it has quote marks or brackets inside it"
        for other in (ClaudePlayer, OpenAIPlayer):      # the longer start first
            if key.startswith(other.key_start):
                if other.company != self.company:
                    return f"it is a key for {other.company}, not {self.company}"
                break
        else:
            return (f"{self.company} keys start with {self.key_start}, "
                    "and this one doesn't")
        if len(key) < 40:
            return f"it is only {len(key)} characters long, so part of it may be missing"
        return None

    def info(self) -> dict:
        """For the log header."""
        return {"model": self.model, "effort": self.effort,
                "prompt": hashlib.sha256(self.instructions.encode()).hexdigest()[:16]}


def _reason(e) -> str:
    """The API's own words for an error, out of either company's wrapping."""
    body = getattr(e, "body", None)
    if isinstance(body, dict):
        inner = body.get("error")
        why = (inner if isinstance(inner, dict) else body).get("message")
        if why:
            return str(why)
    return str(e)


class ClaudePlayer(ModelPlayer):
    """bridge.llm:ClaudePlayer[:MODEL][:EFFORT]"""

    company, package = "Anthropic", "anthropic"
    key_name, key_start = "ANTHROPIC_API_KEY", "sk-ant-"
    default_model = "claude-haiku-5-5"      # the small, fast one
    needs_key = False                       # `ant auth login` works too
    # How each model that can do without thinking is told to. The others
    # always think; low effort is their fastest setting.
    NO_THINKING = {"claude-haiku-5-5": {"type": "disabled"},
                   "claude-sonnet-5-5": {"type": "between_tools"}}

    def connect(self):
        if self.effort == "minimal" or (self.effort == "none"
                                        and self.model not in self.NO_THINKING):
            raise SystemExit(f"{self.model} doesn't take effort {self.effort!r}; "
                             "low is the fastest it has.")
        return self.api.Anthropic(api_key=self.key or None, timeout=REQUEST_TIMEOUT, max_retries=0)

    def _look_up(self):
        try:
            super()._look_up()
        except TypeError:       # how the package says it found no key or sign-in
            raise SystemExit(self._no_key())

    def call(self, text):
        config = {"format": {"type": "json_schema", "schema": SCHEMA}}
        extra = {}
        if self.effort == "none":
            extra["thinking"] = self.NO_THINKING[self.model]
            config["effort"] = "low"
        elif self.effort != "default":
            config["effort"] = self.effort
        # No fallback model for refusals: its play would be logged as this one's.
        r = self.client.messages.create(
            model=self.model,
            max_tokens=4000,
            # The fixed part is cached, which makes it cheaper and quicker to read.
            system=[{"type": "text", "text": self.instructions,
                     "cache_control": {"type": "ephemeral"}}],
            messages=[{"role": "user", "content": text}],
            output_config=config,
            **extra)
        said = "".join(b.text for b in r.content if b.type == "text")
        if r.stop_reason != "end_turn" or not said:
            raise RuntimeError(f"stopped early: {r.stop_reason}")
        u = r.usage
        cached = u.cache_read_input_tokens or 0
        details = u.output_tokens_details
        # input_tokens leaves cached text out here; OpenAI's count has it in.
        return json.loads(said), {
            "input": u.input_tokens + cached + (u.cache_creation_input_tokens or 0),
            "cached": cached, "output": u.output_tokens,
            "reasoning": details.thinking_tokens if details else 0}


class OpenAIPlayer(ModelPlayer):
    """bridge.llm:OpenAIPlayer[:MODEL][:EFFORT]"""

    company, package = "OpenAI", "openai"
    key_name, key_start = "OPENAI_API_KEY", "sk-"
    default_model = "gpt-6-luna"            # the small, fast one

    def connect(self):
        return self.api.OpenAI(api_key=self.key, timeout=REQUEST_TIMEOUT, max_retries=0)

    def call(self, text):
        extra = {} if self.effort == "default" else {"reasoning": {"effort": self.effort}}
        r = self.client.responses.create(
            model=self.model,
            instructions=self.instructions,
            input=text,
            text={"format": {"type": "json_schema", "name": "plan",
                             "strict": True, "schema": SCHEMA}},
            max_output_tokens=4000,
            store=False,
            **extra)
        if r.status != "completed" or not r.output_text:
            why = getattr(r.incomplete_details, "reason", None) or "no text"
            raise RuntimeError(f"{r.status}, {why}")
        u = r.usage
        usage = {} if u is None else {
            "input": u.input_tokens, "cached": u.input_tokens_details.cached_tokens,
            "output": u.output_tokens,
            "reasoning": u.output_tokens_details.reasoning_tokens}
        return json.loads(r.output_text), usage


# ---------------- command line ----------------

def check(options, tries=5):
    """Ask about the opening of a round a few times and time the answers.
    "claude" or "openai" alone means that company's default model."""
    from bridge.executor_test import World
    first = options[0] if options else "claude"
    if first in EFFORTS:
        sys.exit("name a model before the effort, e.g. check claude none")
    kind = ClaudePlayer if first.startswith("claude") else OpenAIPlayer
    if first in ("claude", "openai"):
        options = options[1:]
    player = kind("p2", *options)
    w = World(("p1", "p2"))
    text = describe(w.tick(), w.state, "p2")
    print(f"{player.model}, effort {player.effort}, {tries} requests")
    times = []
    for _ in range(tries):
        t0 = time.perf_counter()
        try:
            answer, usage = player.call(text)
        except Exception as e:
            print(f"  failed: {type(e).__name__}: {_reason(e)}")
            return 1
        times.append(time.perf_counter() - t0)
        tasks = "; ".join(_task_text(_task(t)) for t in answer["tasks"])
        print(f"  {times[-1]:5.2f}s  {usage.get('output', '?')} tokens out  "
              f"{answer['note']}  [{tasks}]")
    print(f"median {statistics.median(times):.2f}s. The first is often slower: "
          "it sets things up.")
    return 0


def report(path=None):
    """What a log says about each model in it."""
    from bridge import logger
    if path is None:
        found = sorted(glob.glob(os.path.join(logger.DEFAULT_DIR, "*.jsonl.gz")))
        if not found:
            print("no logs found")
            return 1
        path = found[-1]
    header, calls, points = {}, {}, 0
    for line in logger.read(path):
        if line["kind"] == "header":
            header = line
        elif line["kind"] == "tick":
            points = line["state"].get("points", 0)
            for p, recs in (line["obs"].get("thinking") or {}).items():
                calls.setdefault(p, []).extend(recs)
    print(f"{path}\n  {points} points (both cooks together)")
    if not calls:
        print("  no model played in this round")
        return 1
    for p, recs in sorted(calls.items()):
        who = header.get("players", {}).get(p, {})
        good = [r for r in recs if "error" not in r]
        print(f"  {p}: {who.get('model', '?')}, effort {who.get('effort', '?')}")
        print(f"    {len(recs)} answers, {len(recs) - len(good)} failed")
        if good:
            s = sorted(r["seconds"] for r in good)
            print(f"    seconds per answer: median {statistics.median(s):.2f}, "
                  f"slowest {s[-1]:.2f}")
        print(f"    stood idle waiting for an answer: {sum(r['idle'] for r in recs):.1f}s")
        lost = sum("task failed" in r["why"] for r in recs)
        print(f"    asked again because a task failed: {lost} times")
        tok = lambda k: sum((r.get("usage") or {}).get(k, 0) for r in good)
        print(f"    tokens: {tok('input')} in ({tok('cached')} cached), "
              f"{tok('output')} out ({tok('reasoning')} reasoning)")
    return 0


if __name__ == "__main__":
    cmd, rest = (sys.argv[1] if len(sys.argv) > 1 else ""), sys.argv[2:]
    if cmd == "check":
        sys.exit(check(rest))
    if cmd == "report":
        sys.exit(report(*rest[:1]))
    sys.exit("usage: python -m bridge.llm check [MODEL] [EFFORT]\n"
             "       python -m bridge.llm report [LOG]")
