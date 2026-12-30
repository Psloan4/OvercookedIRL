"""Test the language-model cook with stand-ins: no Godot, no key, no internet.

A scripted "model" whose answers arrive seconds late plays in the executor
test's world, through the real Game loop. Checks:

  * the game never waits for an answer, and slow answers barely cost time
  * food is left to finish before it is lifted
  * a task is given up when the partner takes the item, and the model hears why
  * late, broken and missing answers do no harm
  * the requests to Anthropic and OpenAI and their replies, against a local
    stand-in server (each skipped if its package isn't installed)

Run: python -m bridge.tests.llm_test
"""

from __future__ import annotations

import http.server
import importlib.util
import json
import os
import threading
import time

from bridge import llm, macro
from bridge.bots import Idle
from bridge.tests.executor_test import World, check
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

    ok &= requests_to(llm.ClaudePlayer, claude_request)
    ok &= requests_to(llm.OpenAIPlayer, openai_request)
    ok &= check("low is the fastest" in refusal("bridge.llm:ClaudePlayer:claude-opus-5-5:none")
                or importlib.util.find_spec("anthropic") is None,
                "a Claude model that always thinks can't be set to none")
    print("PASS" if ok else "FAILED")
    return 0 if ok else 1


class FakeAPI(http.server.BaseHTTPRequestHandler):
    """Answers both companies' requests the way their APIs do, after a pause."""

    seen = []
    pause = 0.5
    refuse = None       # (status, message) to turn model lookups down with

    def do_GET(self):
        if self.refuse:
            status, why = self.refuse
            return self.answer({"type": "error", "error": {
                "message": why, "type": "x", "code": "x"}}, status)
        self.answer({"id": self.path.split("/")[-1], "object": "model", "created": 0,
                     "owned_by": "test", "type": "model", "display_name": "x",
                     "created_at": "2026-01-01T00:00:00Z"})

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        self.seen.append((self.path, body))
        time.sleep(self.pause)
        text = json.dumps({"note": "slice cheese", "tasks": [move(2, "2a")]})
        if self.path.startswith("/v1/messages"):
            return self.answer({
                "id": "msg_1", "type": "message", "role": "assistant",
                "model": body["model"], "stop_reason": "end_turn", "stop_sequence": None,
                "content": [{"type": "thinking", "thinking": "", "signature": "x"},
                            {"type": "text", "text": text}],
                "usage": {"input_tokens": 300, "cache_read_input_tokens": 600,
                          "cache_creation_input_tokens": 0, "output_tokens": 40,
                          "output_tokens_details": {"thinking_tokens": 10}}})
        self.answer({
            "id": "resp_1", "object": "response", "created_at": 0, "status": "completed",
            "model": body["model"], "error": None, "incomplete_details": None,
            "instructions": None, "metadata": {}, "parallel_tool_calls": True,
            "temperature": 1, "top_p": 1, "tool_choice": "auto", "tools": [],
            "output": [{"type": "message", "id": "msg_1", "role": "assistant",
                        "status": "completed", "content": [
                            {"type": "output_text", "text": text, "annotations": []}]}],
            "usage": {"input_tokens": 900, "input_tokens_details": {"cached_tokens": 600},
                      "output_tokens": 40, "output_tokens_details": {"reasoning_tokens": 10},
                      "total_tokens": 940}})

    def answer(self, obj, status=200):
        reply = json.dumps(obj).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(reply)))
        self.end_headers()
        self.wfile.write(reply)

    def log_message(self, *a):
        pass


def refusal(spec) -> str:
    """What building this bot says when it won't."""
    try:
        load_bot(spec, "p2")
    except SystemExit as e:
        return str(e)
    return ""


def requests_to(kind, sound_request) -> bool:
    """One company's player against FakeAPI. sound_request(path, body) checks
    the request made at effort "none"."""
    print(f"requests to {kind.company}")
    if importlib.util.find_spec(kind.package) is None:
        print(f"  skipped: pip install {kind.package} to test this part")
        return True
    spec = f"bridge.llm:{kind.__name__}"
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), FakeAPI)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{srv.server_port}"
    good_key = kind.key_start + "x" * 50
    env = {"OPENAI_BASE_URL": url + "/v1", "ANTHROPIC_BASE_URL": url,
           kind.key_name: good_key, kind.saved_name(): ""}
    before = {k: os.environ.get(k) for k in env}
    os.environ.update(env)
    FakeAPI.seen.clear()
    try:
        p = load_bot(spec, "p2")
        ok = check((p.model, p.effort) == (kind.default_model, llm.DEFAULT_EFFORT),
                   f"default model: {p.model}, effort {p.effort}")

        FakeAPI.refuse = (401, "Incorrect API key provided")
        other = "Anthropic" if kind.company == "OpenAI" else "OpenAI"
        for key, hint in (("your-key", "example text"),
                          (("sk-ant-" if other == "Anthropic" else "sk-") + "x" * 50,
                           f"a key for {other}"),
                          (kind.key_start + "short", "characters long"),
                          (good_key, None)):
            os.environ[kind.key_name] = key
            said = refusal(spec)
            ok &= check("Incorrect API key" in said and (hint or "") in said
                        and ("Likely" in said) == bool(hint) and key not in said,
                        f"a refused key says why: {said.splitlines()[-1].strip()!r}")
        for key, hint in (("\x16", "right-click"), (good_key + " ", "a space")):
            os.environ[kind.key_name] = key
            ok &= check(hint in refusal(spec), f"a key that didn't paste right: {hint}")
        FakeAPI.refuse = None
        os.environ[kind.key_name] = ""
        os.environ[kind.saved_name()] = good_key[:-1] + "s"
        ok &= check(load_bot(spec, "p2").client.api_key == good_key[:-1] + "s",
                    f"a key saved as {kind.saved_name()} is found")
        os.environ[kind.key_name] = good_key
        ok &= check(load_bot(spec, "p2").client.api_key == good_key,
                    f"{kind.key_name} wins over it")
        FakeAPI.refuse = (403, "Missing scopes: api.model.read")
        ok &= check(refusal(spec) == "", "a key that may only make requests is let through")
        FakeAPI.refuse = (404, "no such model")
        ok &= check("no model 'typo'" in refusal(spec + ":typo:low"), "a mistyped model is caught")
        FakeAPI.refuse = None

        p = load_bot(f"{spec}:{kind.default_model}:none", "p2")
        ok &= check((p.model, p.effort) == (kind.default_model, "none"),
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
        ok &= check(p.current == move(2, "2a"), f"the reply becomes a task: {p.current}")
        ok &= check(rec.get("seconds", 99) < FakeAPI.pause + 1.0 and slowest < 0.25,
                    f"answer in {rec.get('seconds')}s, holding the game up "
                    f"{slowest * 1000:.0f} ms at most")
        ok &= check(rec.get("usage") == {"input": 900, "cached": 600, "output": 40,
                                         "reasoning": 10}, "tokens counted the same way")
        ok &= check(sound_request(*FakeAPI.seen[0]), "the request has the shape we mean")
        return ok
    finally:
        FakeAPI.refuse = None
        for k, v in before.items():
            os.environ.pop(k, None) if v is None else os.environ.__setitem__(k, v)
        srv.shutdown()


def openai_request(path, body):
    return (path == "/v1/responses" and body["reasoning"] == {"effort": "none"}
            and body["text"]["format"]["strict"] and body["store"] is False
            and "ITEMS" in body["input"])


def claude_request(path, body):
    return (path == "/v1/messages" and body["thinking"] == {"type": "disabled"}
            and body["output_config"]["effort"] == "low"
            and body["output_config"]["format"]["schema"] == llm.SCHEMA
            and "cache_control" in body["system"][0]
            and "ITEMS" in body["messages"][0]["content"]
            and not {"temperature", "tools", "fallbacks"} & set(body))


if __name__ == "__main__":
    raise SystemExit(main())
