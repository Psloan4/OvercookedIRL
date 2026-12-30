"""python -m bridge.llm check | report"""

from __future__ import annotations

import glob
import os
import statistics
import sys
import time

from bridge.llm.models import EFFORTS, ClaudePlayer, OpenAIPlayer
from bridge.llm.prompt import describe, task_text
from bridge.llm.tasks import error_text, parse_task


def check(options, tries=5):
    """Ask about the opening of a round a few times and time the answers.
    "claude" or "openai" alone means that company's default model."""
    from bridge.tests.executor_test import World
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
            print(f"  failed: {type(e).__name__}: {error_text(e)}")
            return 1
        times.append(time.perf_counter() - t0)
        tasks = "; ".join(task_text(parse_task(t)) for t in answer["tasks"])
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
