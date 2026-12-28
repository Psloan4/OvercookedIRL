"""Test the language-model cook with stand-ins: no Godot, no key, no internet.

A scripted "model" whose answers arrive seconds late plays in the executor
test's world, through the real Game loop. Checks:

  * the game never waits for an answer, and slow answers barely cost time
  * food is left to finish before it is lifted
  * a task is given up when the partner takes the item, and the model hears why
  * a partner standing in the way is walked around
  * late, broken and missing answers do no harm
  * the request to OpenAI and its reply, against a local stand-in server
    (skipped if the openai package isn't installed)

Run: python -m bridge.llm_test
"""

from __future__ import annotations

import http.server
import json
import math
import os
import threading
import time

from bridge import executor_test, llm, macro
from bridge.bots import Idle
from bridge.executor_test import World, check
from bridge.game import Game, load_bot

move = lambda item, station: {"do": "move", "item": item, "station": station}
attend = lambda station: {"do": "attend", "item": None, "station": station}


class Late:
    """Stands in for llm.Background: answers `delay` game seconds later, with
    what brain(text) said when it was asked. brain may return an Exception."""

    def __init__(self, brain, delay):
        self.brain, self.delay, self.due = brain, delay, None

    def start(self, text, now):
        self.due, self.said = now + self.delay, self.brain(text)

    def poll(self, now):
        if self.due is None or now < self.due:
            return None
        self.due = None
        if isinstance(self.said, Exception):
            return None, str(self.said), self.delay
        return ({"note": "test", "tasks": self.said}, {}), None, self.delay

    def drop(self):
        self.due = None


class Kitchen:
    """World's bodies, moved by a real Game with a TaskPlayer as p2."""

    def __init__(self, brain, delay=1.0, partner=None):
        self.w = World(("p1", "p2"))
        self.state = self.w.state
        self.player = llm.TaskPlayer("p2")
        if isinstance(brain, list):     # one plan, which it then sticks to
            first = [brain]
            brain = lambda text: first.pop() if first else list(self.player.plan)
        self.player.thinker = Late(brain, delay)
        self.done = 0                   # tasks finished
        step = self.player._step

        def counted(*a):
            result = step(*a)
            self.done += result[0] == "done"
            return result
        self.player._step = counted
        self.game = Game(bots={"p1": partner or Idle("p1"), "p2": self.player}, seed=1)
        self.log = []
        self.game.logger = self         # keep the lines in memory
        self.open = True

    def tick(self, obs=None, state=None):
        """Called by the Game as its logger, and by run() to step the world."""
        if obs is not None:
            self.state = state
            self.log += (obs.get("thinking") or {}).get("p2", [])
            json.dumps(obs)             # must be something a log can hold
            return
        obs = self.w.tick()
        for p, c in self.game.observe(obs)["commands"].items():
            self.w.apply(p, c)

    def run(self, seconds, until=lambda: False):
        end = self.w.now + seconds
        while self.w.now < end and not until():
            self.tick()
        return until()

    def item(self, tag):
        return self.state["items"].get(str(tag), {}).get("state")

    def at(self, tag):
        return macro.where(*self.w.items[tag])


def main():
    ok = True

    print("one plan, carried out")
    k = Kitchen([move(2, "2a"), move(2, "2b"), move(0, "1")])
    k.run(40, lambda: k.at(0) == "1" and k.w.bodies["p2"].carrying is None)
    ok &= check(k.item(2) == "sliced_cheese" and k.at(2) == "2b",
                f"cheese sliced before moving on: {k.item(2)} at {k.at(2)}")
    ok &= check(k.at(0) == "1", "then the patty goes on Cooking")

    # Two ice creams and a burger, the first orders seed 1 asks for. The model
    # knows the whole script and always answers with what comes next, so only
    # the wait for its answers can cost it anything.
    print("a model with a good plan and slow answers")
    script = [move(6, "3"), move(6, "4"), move(7, "3"), move(7, "4"),
              move(0, "1"), move(2, "2a"), move(2, "2b"), move(0, "2b"),
              move(0, "3"), move(0, "4")]
    for delay in (0.5, 4.0):
        k = None

        def brain(text):
            nxt = k.done + (k.player.current is not None and not k.player._waiting)
            return script[nxt:nxt + llm.MAX_TASKS]

        k = Kitchen(brain, delay)
        k.run(90, lambda: k.game.points >= 30)
        idle = sum(r["idle"] for r in k.log)
        ok &= check(k.game.points == 30 and idle < delay + 1.0,
                    f"answers {delay}s late: {k.game.points} points in {k.w.now:.0f}s, "
                    f"{len(k.log)} answers, {idle:.1f}s idle waiting for them")

    print("sharing the kitchen")
    k = Kitchen([move(2, "2a"), move(0, "1")], delay=0.1)
    k.run(1.0, lambda: k.player.current is not None)
    k.w.bodies["p1"].carrying = 2
    k.run(2.0)
    ok &= check(k.player.plan == [] and any("could not move #2" in t for t in k.player._recent),
                f"partner takes the item: {k.player._recent[-1:]}")
    ok &= check(any("task failed" in r["why"] for r in k.log)
                and "could not move #2" in k.log[-1]["text"], "and the model is told")

    class Picks(Idle):
        """A partner who has just clicked PICK:2."""
        level = "macro"

        def act(self, obs, state):
            done = getattr(self, "done", False)
            self.done = True
            return {} if done else {"action": "PICK:2"}

    k = Kitchen([move(2, "2a")], delay=0.0, partner=Picks("p1"))
    k.run(1.0)
    ok &= check(any("partner is picking it up" in t for t in k.player._recent),
                "partner on the way to the item: left to them")

    # World lets bodies pass through each other; Godot doesn't, so add that.
    solid = executor_test._hits
    k = Kitchen([move(6, "3"), move(6, "4")], delay=0.1)
    spot = macro.SPOTS["2a"][0]
    p1 = k.w.bodies["p1"]
    p1.x, p1.y = spot.x, spot.y
    executor_test._hits = lambda x, y: solid(x, y) or (
        (x, y) != (p1.x, p1.y)
        and math.hypot(x - p1.x, y - p1.y) < 2 * macro.BODY_RADIUS)
    k.w.bodies["p2"].x, k.w.bodies["p2"].y = macro.SPOTS["3"][0].x, spot.y
    try:
        k.run(45, lambda: k.game.points > 0)
    finally:
        executor_test._hits = solid
    ok &= check(k.game.points > 0 and not any("could not" in t for t in k.player._recent),
                f"partner parked at Slicing: walks round, delivers at {k.w.now:.0f}s")

    print("late and broken answers")
    k = Kitchen(lambda text: [move(2, "2a"), move(2, "2b"), move(2, "4")], delay=4.0)
    trips = []
    for _ in range(60 * 45):
        k.tick()
        if k.at(2) and k.w.bodies["p2"].carrying is None and (not trips or trips[-1] != k.at(2)):
            trips.append(k.at(2))
    ok &= check(trips[:4] == ["4", "2a", "2b", "4"],
                f"an answer repeating finished tasks doesn't undo them: {trips[:4]}")

    for what, bad in (("no connection", RuntimeError("no connection")),
                      ("an unknown station", [move(2, "9")]),
                      ("an unknown item", [move(99, "1")])):
        answers = [[move(2, "2a")], bad]
        k = Kitchen(lambda text: answers.pop() if answers else [], delay=0.5)
        k.run(20, lambda: k.at(2) == "2a")
        ok &= check("error" in k.log[0] and k.at(2) == "2a",
                    f"{what}: logged ({k.log[0].get('error')}), then carries on")

    k = Kitchen(lambda text: [], delay=0.5)
    k.run(30)
    ok &= check(10 <= len(k.log) <= 20, f"a model that waits is asked {len(k.log)} times in 30s")
    k = Kitchen(lambda text: [], delay=0.5)
    k.w.now = 151.0
    k.run(5)
    ok &= check(not k.log, "not asked once time is up")

    ok &= openai_request()
    print("PASS" if ok else "FAILED")
    return 0 if ok else 1


class FakeOpenAI(http.server.BaseHTTPRequestHandler):
    """Answers POST /v1/responses the way the API does, after a pause."""

    seen = []
    pause = 0.5

    def do_GET(self):
        self.answer({"id": self.path.split("/")[-1], "object": "model",
                     "created": 0, "owned_by": "test"})

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        self.seen.append((self.path, body))
        time.sleep(self.pause)
        text = json.dumps({"note": "slice cheese", "tasks": [move(2, "2a")]})
        self.answer({
            "id": "resp_1", "object": "response", "created_at": 0, "status": "completed",
            "model": body["model"], "error": None, "incomplete_details": None,
            "instructions": None, "metadata": {}, "parallel_tool_calls": True,
            "temperature": 1, "top_p": 1, "tool_choice": "auto", "tools": [],
            "output": [{"type": "message", "id": "msg_1", "role": "assistant",
                        "status": "completed", "content": [
                            {"type": "output_text", "text": text, "annotations": []}]}],
            "usage": {"input_tokens": 900, "input_tokens_details": {"cached_tokens": 0},
                      "output_tokens": 40, "output_tokens_details": {"reasoning_tokens": 10},
                      "total_tokens": 940}})

    def answer(self, obj):
        reply = json.dumps(obj).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(reply)))
        self.end_headers()
        self.wfile.write(reply)

    def log_message(self, *a):
        pass


def openai_request() -> bool:
    print("the OpenAI request")
    try:
        import openai  # noqa: F401
    except ImportError:
        print("  skipped: pip install openai to test this part")
        return True
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), FakeOpenAI)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    before = {k: os.environ.get(k) for k in ("OPENAI_API_KEY", "OPENAI_BASE_URL")}
    os.environ["OPENAI_API_KEY"] = "test"
    os.environ["OPENAI_BASE_URL"] = f"http://127.0.0.1:{srv.server_port}/v1"
    try:
        p = load_bot("bridge.llm:OpenAIPlayer", "p2")
        ok = check((p.model, p.effort) == (llm.DEFAULT_MODEL, llm.DEFAULT_EFFORT),
                   f"default model: {p.model}, effort {p.effort}")
        p = load_bot("bridge.llm:OpenAIPlayer:ft:base:org::x:none", "p2")
        ok &= check((p.model, p.effort) == ("ft:base:org::x", "none"),
                    "model and effort read from the bot option")

        w = World(("p1", "p2"))
        slowest, t0 = 0.0, time.perf_counter()
        while not p.plan and p.current is None and time.perf_counter() - t0 < 10:
            obs = {**w.tick(), "macro": {}}
            t = time.perf_counter()
            p.act(obs, w.state)
            slowest = max(slowest, time.perf_counter() - t)
            time.sleep(0.005)
        rec = (p.drain() or [{}])[0]
        ok &= check(rec.get("seconds", 99) < FakeOpenAI.pause + 1.0,
                    f"the first answer isn't held up by connecting: {rec.get('seconds')}s")
        ok &= check(p.current == move(2, "2a"), f"the reply becomes a task: {p.current}")
        ok &= check(slowest < 0.25, f"asking held the game up {slowest * 1000:.0f} ms at "
                    f"most, for an answer that took {rec.get('seconds')}s")
        path, body = FakeOpenAI.seen[0]
        ok &= check(path == "/v1/responses" and body["reasoning"] == {"effort": "none"}
                    and body["text"]["format"]["strict"] and body["store"] is False
                    and "ITEMS" in body["input"], "the request has the shape we mean")
        return ok
    finally:
        for k, v in before.items():
            os.environ.pop(k, None) if v is None else os.environ.__setitem__(k, v)
        srv.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
