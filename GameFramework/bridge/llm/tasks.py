"""Carries out a model's tasks, and decides when to ask it again. The same for
every model."""

from __future__ import annotations

import queue
import threading
import time

from bridge import macro
from bridge.engine import FOOD_TAGS
from bridge.llm.prompt import (MAX_TASKS, describe, pending, say, task_text,
                               unfinished)
from config import BASE_STATES

MIN_GAP = 1.0           # s between requests, however much is happening
IDLE_RETRY = 2.0        # s before asking again when the model chose to wait
RECENT = 6              # events the model is reminded of


def error_text(e) -> str:
    """The API's own words for an error, out of either company's wrapping."""
    body = getattr(e, "body", None)
    if isinstance(body, dict):
        inner = body.get("error")
        why = (inner if isinstance(inner, dict) else body).get("message")
        if why:
            return str(why)
    return str(e)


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
                error = f"{type(e).__name__}: {error_text(e)}"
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
                tasks = [parse_task(t) for t in answer["tasks"]][:MAX_TASKS]
            except (KeyError, TypeError, ValueError) as e:
                error = f"bad answer: {e}"
        self._records.append(rec)
        if error is not None:
            rec["error"] = error
            print(f"[{self.label}] {self.name}: no answer after {seconds:.1f}s: {error}")
            return
        print(f"[{self.label}] {self.name} {seconds:.1f}s: {answer.get('note', '')}"
              f"  [{'; '.join(map(task_text, tasks)) or 'wait'}]")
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
            "todo": pending(status),
            "held": bodies[partner].get("carrying") if partner else None,
        }
        old, self._seen = self._seen, seen
        if old is None:
            return
        for o in seen["orders"]:
            if o not in old["orders"]:
                self._note(obs, "new order", f"new order: {say(o[0])}")
        for t, st in seen["food"].items():
            if st != old["food"].get(t) and st not in BASE_STATES:
                self._note(obs, "food changed", f"#{t} became {say(st)}")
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
                f"{obs['now']:.0f} s: you finished: {task_text(self.current)}"])[-RECENT:]
            self.current = None
        return None

    def _fail(self, obs, reason):
        text = f"you could not {task_text(self.current)}: {reason}"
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
                return "fail", f"{macro.STATION_NAMES[dest]} is full"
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


def parse_task(raw) -> dict:
    """A task from an answer, checked."""
    do, station = raw["do"], raw["station"]
    if do not in ("move", "attend") or station not in macro.STATIONS:
        raise ValueError(f"no such task {raw!r}")
    item = int(raw["item"]) if do == "move" else None
    if do == "move" and item not in FOOD_TAGS:
        raise ValueError(f"no item #{item}")
    return {"do": do, "item": item, "station": station}
