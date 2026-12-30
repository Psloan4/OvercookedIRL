"""One game: the rules engine plus everything that decides for a body.

There are no sockets here. Two front ends drive a Game:

  bridge.server   one Godot window on this computer, keyboard or click panel
  bridge.net.netgame  a simulation plus a player window on each lab computer

Each hands the Game what the simulation sent (`reset`, `observe`) and sends
back what it returns. The Game runs the rules, the bots and the click-to-act
executors, and writes the log.
"""

from __future__ import annotations

import importlib
import random

from bridge import macro, recipes
from bridge.engine import Engine, client_config
from bridge.executor import Controller, ops
from bridge.logger import DEFAULT_DIR, GameLogger


PLAYERS = ("p1", "p2")


def new_seed(fixed=None):
    return fixed if fixed is not None else random.SystemRandom().randrange(2**31)


def load_bot(spec, name):
    """"pkg.module:Class" -> Class(name); "pkg.module:Class:a:b" passes a and
    b on as well. See bridge.bots for the interface."""
    module, cls, *options = (spec if ":" in spec else spec + ":").split(":")
    if not cls:
        raise SystemExit(f"bot spec {spec!r} must look like module:Class")
    return getattr(importlib.import_module(module), cls)(name, *options)


def command(raw) -> dict:
    """A policy's answer, clamped to what a keyboard could have produced."""
    raw = raw or {}
    clamp = lambda v: max(-1.0, min(1.0, float(v or 0.0)))
    return {"throttle": clamp(raw.get("throttle")),
            "turn": clamp(raw.get("turn")),
            "grab": bool(raw.get("grab"))}


def is_macro(bot) -> bool:
    """A policy that answers with {"action": ...} (bridge.macro) rather than
    throttle/turn/grab. Declared by `level = "macro"` on the class."""
    return getattr(bot, "level", "motor") == "macro"


class Game:
    """players: bodies in the game. bots: {player: policy}. clickers: bodies a
    person drives by clicking actions. Clicked bodies and macro bots move
    through an executor.Controller; every other body is the keyboard's."""

    def __init__(self, players=PLAYERS, bots=None, clickers=(), logger=None,
                 seed=None, debug=False):
        self.players = tuple(players)
        self.bots = bots or {}
        self.clickers = tuple(clickers)
        self.logger = logger
        self.seed = seed
        self.engine = Engine(debug=debug)
        self.round_seed = new_seed(seed)
        self.engine.start(self.round_seed)
        self.game_seconds = client_config()["game_seconds"]
        self.ticks = 0
        # Console prefix; a networked game sets its own name, so games
        # running side by side can be told apart.
        self.tag = "[bridge]"
        self.executors = {p: Controller(p) for p in self.players
                          if p in self.clickers
                          or (p in self.bots and is_macro(self.bots[p]))}

    @property
    def points(self):
        return self.engine.points

    # ---------------- handshake ----------------

    def config(self, **extra) -> dict:
        """The config message: config.py's geometry, which bodies to spawn,
        which of them the server drives (bots and clicked bodies, by the
        commands on each reply) and which get a click panel. body_radius is
        sent so Godot sizes bodies exactly as the executor plans for them.
        instructions is what the Instructions screen shows (bridge.recipes);
        it lives here, not in engine.client_config, to stay out of the
        rules hash."""
        return {"type": "config", **client_config(),
                "body_radius": macro.BODY_RADIUS,
                "players": list(self.players),
                "bots": [p for p in self.players
                         if p in self.bots or p in self.clickers],
                "control": {p: "actions" for p in self.clickers},
                "instructions": recipes.for_client(),
                **extra}

    # ---------------- messages from the simulation ----------------

    def reset(self) -> dict:
        """A fresh round. Returns the first state reply."""
        self.round_seed = new_seed(self.seed)
        self.engine.start(self.round_seed)
        self.ticks = 0
        print(f"{self.tag} round reset (seed {self.round_seed})")
        for bot in self.bots.values():
            if hasattr(bot, "reset"):
                bot.reset(self.round_seed)
        for ex in self.executors.values():
            ex.reset()
        if self.logger:
            self.logger.begin(self.round_seed, self.game_seconds)
        _, reply = self.step({"now": 0.0, "tags": [], "players": {}})
        return reply

    def observe(self, msg) -> dict:
        """One tick from the simulation. Returns the state reply."""
        # A client that never resets still gets logged.
        if self.logger and not self.logger.open:
            self.logger.begin(self.round_seed, self.game_seconds)
        obs = {k: v for k, v in msg.items() if k != "type"}
        obs.setdefault("now", 0.0)
        obs.setdefault("tags", [])
        obs.setdefault("players", {})
        snapshot, reply = self.step(obs)
        self.ticks += 1
        for d in snapshot["delivered"]:
            print(f"{self.tag} +{d['points']} {d['state']}"
                  f"  (total {snapshot['points']})")
        return reply

    def end_round(self):
        """Close the round's log now rather than at the next reset."""
        if self.logger:
            self.logger.end()

    # ---------------- one tick ----------------

    def step(self, obs):
        """Rules, then decisions, then the log line, then the reply.

        obs["choices"] arrives for clicked bodies as a list of queue ops
        (executor.Controller); macro bots' picks join it as "now" ops. The
        logged choices are the ops as applied (with the plan each was clicked
        behind), and obs["macro"] records each body's action, status, queue
        and any action started this tick -- so a log holds every decision at
        both the tick it was clicked and the tick it began. Neither is an
        engine input, so replay is unaffected.
        """
        snapshot = self.engine.tick(obs["now"], obs["tags"], obs["players"])
        commands = {}
        incoming = {p: ops(c) for p, c in (obs.get("choices") or {}).items()
                    if p in self.clickers}
        # Macro bots see what every body is doing as of the last tick.
        obs.pop("macro", None)
        obs.pop("thinking", None)
        status = {p: ex.snapshot() for p, ex in self.executors.items()}
        for name, bot in self.bots.items():
            if name in self.executors:
                pick = (bot.act({**obs, "macro": status}, snapshot) or {}).get("action")
                if pick:
                    incoming[name] = [{"op": "now", "action": pick, "via": "bot"}]
            else:
                commands[name] = command(bot.act(obs, snapshot))
        # What a bot wants on record, e.g. a language model's answers.
        thinking = {n: said for n, b in self.bots.items()
                    if hasattr(b, "drain") and (said := b.drain())}
        if thinking:
            obs["thinking"] = thinking
        applied = {}
        for name, todo in incoming.items():
            done = [self.executors[name].apply(op, obs, snapshot) for op in todo]
            for d in done:
                if d.get("dropped"):
                    print(f"{self.tag} {name}: {d['op']} "
                          f"{d.get('target') or d.get('actions')!r} "
                          f"ignored ({d['dropped']})")
            if done:
                applied[name] = done
        for name, ex in self.executors.items():
            commands[name] = command(ex.step(obs))
        if applied:
            obs["choices"] = applied
        else:
            obs.pop("choices", None)
        if self.executors:
            obs["macro"] = {p: ex.snapshot() for p, ex in self.executors.items()}
            for ex in self.executors.values():
                ex.end_tick()
        if self.logger:
            self.logger.tick(obs, snapshot)
        # Commands ride on the reply rather than in the snapshot, so the
        # logged state stays exactly what replay rebuilds. What a driven body
        # acted on comes back in the next obs's "inputs", logged like a human's.
        reply = {"type": "state", **snapshot}
        if commands:
            reply["commands"] = commands
        if self.clickers:
            reply["panel"] = {p: self.panel(obs, snapshot, p) for p in self.clickers}
        return snapshot, reply

    def panel(self, obs, snapshot, player) -> dict:
        ex = self.executors[player]
        return macro.panel(obs, snapshot, player, ex.current, ex.status,
                           ex.reason, ex.queue, ex.current_notice(obs["now"]))


# ---------------- command line, shared by server and netgame ----------------

def add_common_args(ap):
    """Options every front end takes: who plays, bots, seed and logging."""
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("--seed", type=int, help="same seed every round")
    ap.add_argument("--log-dir", default=DEFAULT_DIR)
    ap.add_argument("--no-log", action="store_true")
    ap.add_argument("--players", type=int, default=2, choices=(1, 2),
                    help="bodies in the game; 1 is p1 alone")
    ap.add_argument("--p1", default="anon", help="participant id for p1")
    ap.add_argument("--p2", default="anon", help="participant id for p2 (ignored solo)")
    ap.add_argument("--p1-bot", metavar="MODULE:CLASS",
                    help="drive p1 with this policy")
    ap.add_argument("--p2-bot", metavar="MODULE:CLASS",
                    help="drive p2 with this policy")
    ap.add_argument("--note", default="", help="free text saved in each log")


def roster(a, ap):
    """(players, who, bots) from add_common_args' options. who is the log
    header's {player: {"id", "kind", ...}}; the caller adds control fields."""
    players = PLAYERS[:a.players]
    ids = {"p1": a.p1, "p2": a.p2}
    who = {p: {"id": ids[p], "kind": getattr(a, f"{p}_kind", "human")}
           for p in players}
    bots = {}
    for p, spec in (("p1", a.p1_bot), ("p2", a.p2_bot)):
        if spec is None:
            continue
        if p not in players:
            ap.error(f"--{p}-bot needs {p} in the game (see --players)")
        bots[p] = load_bot(spec, p)
        who[p] = {"id": ids[p], "kind": "bot", "policy": spec}
        if is_macro(bots[p]):
            who[p]["control"] = "actions"
        if hasattr(bots[p], "info"):
            who[p].update(bots[p].info())
    return players, who, bots


def make_logger(a, who, **header):
    return None if a.no_log else GameLogger(a.log_dir, players=who,
                                            note=a.note, **header)
