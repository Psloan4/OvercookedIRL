"""Per-round game logs: everything the engine was fed, plus what it answered.

One gzipped JSONL file per round. Lines, by "kind":

  header  schema, git commit, rules hash, seed, players, note, and for a
          networked game which one ("game": {"name", "port"})
  tick    {"obs": observe message, "state": engine snapshot}
  end     final points and tick count

obs carries the engine inputs (now, tags, players) and, from Godot, the
per-player "bodies" and "inputs" the engine ignores but imitation needs.
Schema 2 adds, for click-to-act and macro-bot bodies, "choices" ({player:
[queue op, ...]} applied this tick, each click with the plan it was queued
behind, the actions it became, its map target if any and where it came
from) and "macro" ({player: {action, status, reason, queue, started}},
after this tick); see bridge.executor.Controller. Early schema-2 logs hold a
bare action id in "choices" and no queue; readers accept both.
A bot that keeps notes (bridge.llm) adds "thinking": {player: [...]}.
Seed + obs is enough to rebuild every state; see bridge.replay.
"""

from __future__ import annotations

import datetime
import gzip
import hashlib
import json
import os
import subprocess

SCHEMA = 2
SCHEMAS = (1, 2)      # what readers accept; 2 only adds fields

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_DIR = os.path.join(ROOT, "logs")

# Modules whose edits change the rules a log was recorded under.
RULES_FILES = ("config.py", "rules/station.py", "rules/item.py", "rules/order.py",
               "rules/delivery.py", "rules/final_station.py", "rules/actions.py",
               "bridge/engine.py")


def rules_hash() -> str:
    h = hashlib.sha256()
    for name in RULES_FILES:
        with open(os.path.join(ROOT, name), "rb") as f:
            # Git may check files out with either line ending; count them alike.
            h.update(f.read().replace(b"\r\n", b"\n"))
    return h.hexdigest()[:16]


def git_commit() -> str | None:
    """HEAD, with a -dirty suffix for uncommitted changes."""
    try:
        run = lambda *a: subprocess.run(["git", *a], cwd=ROOT, text=True,
                                        capture_output=True, check=True).stdout.strip()
        sha = run("rev-parse", "HEAD")
        return sha + ("-dirty" if run("status", "--porcelain") else "")
    except (OSError, subprocess.CalledProcessError):
        return None


class GameLogger:
    """Opens a file per round. players: {"p1": {"id":..,"kind":..}, ...}."""

    def __init__(self, log_dir=DEFAULT_DIR, players=None, note="", **header):
        self.log_dir = log_dir
        self.players = players or {}
        self.note = note
        # Extra header fields, e.g. game={"name": "game1", "port": 8777}.
        self.header = header
        self.path = None
        self._f = None
        self._ticks = 0
        self._points = 0
        # Constant for the server's lifetime, so computed once.
        self._git = git_commit()
        self._rules = rules_hash()

    def begin(self, seed, game_seconds):
        self.end()
        os.makedirs(self.log_dir, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        # Games running side by side can start a round in the same second.
        game = (self.header.get("game") or {}).get("name")
        tag = f"_{game}" if game else ""
        self.path = os.path.join(self.log_dir, f"{stamp}{tag}_seed{seed}.jsonl.gz")
        self._f = gzip.open(self.path, "wt", encoding="utf-8")
        self._ticks = 0
        self._points = 0
        self._write({
            "kind": "header",
            "schema": SCHEMA,
            "started": datetime.datetime.now().isoformat(timespec="seconds"),
            "git": self._git,
            "rules_hash": self._rules,
            "seed": seed,
            "game_seconds": game_seconds,
            "players": self.players,
            "note": self.note,
            **self.header,
        })

    def tick(self, obs, state):
        if self._f is None:
            return
        self._ticks += 1
        self._points = state.get("points", 0)
        self._write({"kind": "tick", "obs": obs, "state": state})

    def end(self):
        if self._f is None:
            return
        self._write({"kind": "end", "ticks": self._ticks, "points": self._points})
        self._f.close()
        self._f = None
        print(f"[log] wrote {self._ticks} ticks -> {self.path}")

    @property
    def open(self):
        return self._f is not None

    def _write(self, obj):
        self._f.write(json.dumps(obj, separators=(",", ":")) + "\n")


def read(path):
    """Yields each line of a log as a dict. Tolerates a truncated tail."""
    with gzip.open(path, "rt", encoding="utf-8") as f:
        try:
            for line in f:
                if line.strip():
                    yield json.loads(line)
        except (EOFError, json.JSONDecodeError):
            return
