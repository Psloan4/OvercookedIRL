"""One game played from several computers. See bridge/NETWORK.md.

Three kinds of program connect to this server:

  sim      Godot with no window (`-- --sim`). Moves the bodies and runs the
           clock, exactly as the single-window game does. One per game.
  player   Godot on a lab computer (`-- --join`). Draws the game, shows that
           player's click panel and sends their clicks. One per seat.
  (bots)   --p2-bot etc. fill a seat in-process; nobody joins it.

Every human seat plays by clicking (click-to-act), so network lag only
delays when an action starts, never how a body steers.

A round starts once the sim is up, every human seat is filled, and each of
those players has pressed Enter. Players can leave and rejoin; a rejoining
player gets their old seat back if it is still free.

Run (normally bridge.host does this for you):
    python -m bridge.net.netgame --port 8777 --game game1
"""

from __future__ import annotations

import argparse
import os
import selectors
import socket
import subprocess
import sys
import threading

from bridge.net import godot
from bridge.game import Game, add_common_args, make_logger, roster
from bridge.net.protocol import LineReader, encode

DEFAULT_PORT = 8777
# A player window that stops reading (frozen, on a bad link) must not stall
# the game. Past this many unsent bytes its view frames are skipped until it
# catches up; it only ever needs the latest one.
MAX_BACKLOG = 512 * 1024
SEAT_COLOR = {"p1": "blue", "p2": "orange"}


class Conn:
    """One connected program, with its own non-blocking send buffer."""

    def __init__(self, sock, addr):
        self.sock = sock
        self.addr = f"{addr[0]}:{addr[1]}"
        self.reader = LineReader()
        self.out = bytearray()
        self.role = None            # "sim" or "player", once it says hello
        self.seat = None            # "p1" / "p2" for a player
        self.dead = False           # a send failed; dropped after this pass

    def send(self, msg, droppable=False):
        if droppable and len(self.out) > MAX_BACKLOG:
            return
        self.out += encode(msg)
        self.flush()

    def flush(self):
        try:
            while self.out:
                sent = self.sock.send(self.out)
                del self.out[:sent]
        except BlockingIOError:
            pass
        except OSError:
            self.dead = True


class NetGame:
    def __init__(self, game: Game, name: str, who: dict):
        self.game = game
        self.name = name
        game.tag = f"[{name}]"
        self.who = who                      # the log header's roster
        self.humans = [p for p in game.players if p in game.clickers]
        self.sim: Conn | None = None
        self.seats: dict[str, Conn] = {}    # seat -> player connection
        self.ready: set[str] = set()
        self.clicks: dict[str, list] = {}   # seat -> ops waiting for the next tick
        self.round = "idle"                 # idle | starting | running | over
        self.score = 0
        self.sel = selectors.DefaultSelector()

    def log(self, text):
        print(f"[{self.name}] {text}", flush=True)

    # ---------------- socket loop ----------------

    def serve(self, host, port):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((host, port))
        srv.listen()
        srv.setblocking(False)
        self.sel.register(srv, selectors.EVENT_READ, None)
        self.log(f"listening on {host}:{port}")
        while True:
            for key, events in self.sel.select(timeout=1.0):
                if key.data is None:
                    self._accept(srv)
                    continue
                conn = key.data
                if events & selectors.EVENT_WRITE:
                    conn.flush()
                if events & selectors.EVENT_READ:
                    self._read(conn)
            for key in list(self.sel.get_map().values()):
                if key.data is not None and key.data.dead:
                    self._drop(key.data)
            # Only ask to hear about writability while something is waiting.
            for key in list(self.sel.get_map().values()):
                if key.data is not None:
                    want = selectors.EVENT_READ | (
                        selectors.EVENT_WRITE if key.data.out else 0)
                    if key.events != want:
                        self.sel.modify(key.fileobj, want, key.data)

    def _accept(self, srv):
        sock, addr = srv.accept()
        sock.setblocking(False)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sel.register(sock, selectors.EVENT_READ, Conn(sock, addr))

    def _read(self, conn):
        try:
            chunk = conn.sock.recv(65536)
        except (BlockingIOError, InterruptedError):
            return
        except OSError:
            chunk = b""
        if not chunk:
            self._drop(conn)
            return
        for msg in conn.reader.feed(chunk):
            if conn.dead:
                return
            self._handle(conn, msg)

    def _drop(self, conn):
        try:
            self.sel.unregister(conn.sock)
        except (KeyError, ValueError):
            return          # already gone
        conn.sock.close()
        if conn is self.sim:
            self.sim = None
            self.log("simulation disconnected")
            if self.round in ("starting", "running"):
                self.game.end_round()
                self.round = "idle"
        elif conn.seat and self.seats.get(conn.seat) is conn:
            del self.seats[conn.seat]
            self.ready.discard(conn.seat)
            self.clicks.pop(conn.seat, None)
            self.log(f"{conn.seat} left ({conn.addr})")
        self._announce()

    def _refuse(self, conn, why):
        self.log(f"refused {conn.addr}: {why}")
        conn.send({"type": "error", "message": why})
        conn.dead = True

    # ---------------- messages ----------------

    def _handle(self, conn, msg):
        kind = msg.get("type")
        if kind == "hello":
            self._hello(conn, msg)
        elif kind == "error":
            self.log(f"{conn.role or conn.addr}: {msg.get('message')}")
        elif conn.role == "sim":
            self._from_sim(msg)
        elif conn.role == "player":
            self._from_player(conn, msg)
        else:
            self._refuse(conn, "say hello first: start Godot with "
                               "-- --sim or -- --join")

    def _hello(self, conn, msg):
        role = msg.get("role")
        if role == "sim":
            if self.sim is not None:
                return self._refuse(conn, "this game already has a simulation")
            conn.role = "sim"
            self.sim = conn
            # The sim drives every body from commands and shows no panel.
            conn.send(self.game.config(control={}, role="sim"))
            self.log(f"simulation connected ({conn.addr})")
        elif role == "player":
            free = [s for s in self.humans if s not in self.seats]
            want = msg.get("seat")
            seat = want if want in free else (free[0] if free else None)
            if seat is None:
                return self._refuse(conn, f"{self.name} is full")
            conn.role = "player"
            conn.seat = seat
            self.seats[seat] = conn
            if msg.get("name"):
                self.who[seat]["id"] = str(msg["name"])
            conn.send(self.game.config(control={seat: "actions"},
                                       role="player", seat=seat, game=self.name))
            self.log(f"{seat} joined as {self.who[seat]['id']!r} ({conn.addr})")
        else:
            return self._refuse(conn, "this is a network game: start Godot "
                                      "with -- --sim or -- --join")
        self._announce()

    def _from_player(self, conn, msg):
        kind = msg.get("type")
        if kind == "ready":
            if self.round not in ("starting", "running"):
                self.ready.add(conn.seat)
                self._maybe_start()
                self._announce()
        elif kind == "choices":
            if self.round == "running":
                self.clicks.setdefault(conn.seat, []).extend(msg.get("ops") or [])

    def _from_sim(self, msg):
        kind = msg.get("type")
        if kind == "reset":
            self.clicks.clear()
            self.sim.send(self.game.reset())
            self.round = "running"
            self.score = 0
            self._announce()
        elif kind == "observe":
            if self.clicks:
                msg["choices"] = self.clicks
                self.clicks = {}
            reply = self.game.observe(msg)
            panels = reply.pop("panel", {})
            self.sim.send(reply)
            self.score = reply.get("points", 0)
            self._send_views(msg, reply, panels)
        elif kind == "round" and msg.get("state") == "over":
            self.score = int(msg.get("score", self.score))
            self.game.end_round()
            self.round = "over"
            self.log(f"round over, score {self.score}")
            self._announce()

    def _send_views(self, obs, reply, panels):
        """Each player gets the state, where everything is, and their panel."""
        view = {"now": obs.get("now", 0.0), "tags": obs.get("tags", []),
                "bodies": obs.get("bodies", {})}
        shared = {k: v for k, v in reply.items() if k != "commands"}
        for seat, conn in self.seats.items():
            conn.send({**shared, "view": view,
                       "panel": {seat: panels[seat]} if seat in panels else {}},
                      droppable=True)

    # ---------------- rounds and the lobby ----------------

    def _maybe_start(self):
        if (self.sim is not None and self.round in ("idle", "over")
                and all(s in self.seats and s in self.ready for s in self.humans)):
            self.ready.clear()
            self.round = "starting"
            self.sim.send({"type": "start"})
            self.log("everyone ready, starting a round")

    def _announce(self):
        """Tell every player what the game is waiting for."""
        lines = []
        if self.round == "over":
            lines.append(f"Time! Final score {self.score}")
        if self.sim is None:
            lines.append("Waiting for the game to start up...")
        elif self.round in ("idle", "over"):
            missing = [s.upper() for s in self.humans if s not in self.seats]
            if missing:
                lines.append("Waiting for " + " and ".join(missing) + " to join")
            else:
                ready = [s.upper() for s in self.humans if s in self.ready]
                lines.append("Press Enter when you're ready"
                             + (f"  ({', '.join(ready)} ready)" if ready else ""))
        msg = {"type": "lobby", "round": self.round, "score": self.score,
               "text": "\n".join(lines),
               "seats": {s: {"joined": s in self.seats, "ready": s in self.ready}
                         for s in self.humans}}
        for conn in self.seats.values():
            conn.send(msg)


# ---------------- the simulation process ----------------

def start_sim(port, window=False, godot_path=None, log_path=None):
    """Godot running the bodies for this game. With no window unless asked;
    its output goes to log_path so several games don't talk over each other."""
    exe = godot.find(godot_path)
    godot.prepare(exe)
    args = [exe, "--path", godot.PROJECT, godot.SCENE]
    if not window:
        args.insert(1, "--headless")
    args += ["--", "--sim", f"--port={port}"]
    out = open(log_path, "w") if log_path else None
    return subprocess.Popen(args, stdout=out, stderr=subprocess.STDOUT)


def exit_with_parent(sim):
    """Under bridge.host, stdin is a pipe from the host. It closes when the
    host stops -- Ctrl+C, its window closed, or killed -- and then this game
    stops too, rather than holding its port with nobody to stop it."""
    def watch():
        try:
            sys.stdin.buffer.read()
        except (OSError, ValueError):
            pass
        if sim is not None:
            sim.terminate()
        os._exit(0)
    threading.Thread(target=watch, daemon=True).start()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--host", default="0.0.0.0",
                    help="address to listen on; 0.0.0.0 lets lab computers in")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--game", default=None, help="name for logs and screens")
    ap.add_argument("--sim", default="headless",
                    choices=("headless", "window", "none"),
                    help="start the Godot simulation for this game: with no "
                         "window (default), in a window to watch, or not at all")
    ap.add_argument("--godot", help="path to the Godot executable")
    ap.add_argument("--with-parent", action="store_true",
                    help="stop when stdin closes (bridge.host passes this)")
    add_common_args(ap)
    a = ap.parse_args()
    name = a.game or f"port{a.port}"
    players, who, bots = roster(a, ap)
    clickers = [p for p in players if p not in bots]
    if not clickers:
        ap.error("every seat is a bot: there is nobody to join")
    for p in clickers:
        who[p].update(kind="human", control="actions", remote=True)
    logger = make_logger(a, who, game={"name": name, "port": a.port})
    game = Game(players, bots, clickers, logger, a.seed, a.debug)

    sim = None
    if a.sim != "none":
        os.makedirs(godot.SIM_LOG_DIR, exist_ok=True)
        sim_log = os.path.join(godot.SIM_LOG_DIR, f"{name}.txt")
        sim = start_sim(a.port, a.sim == "window", a.godot, sim_log)
        print(f"[{name}] simulation starting (output in {sim_log})", flush=True)
    if a.with_parent:
        exit_with_parent(sim)
    try:
        NetGame(game, name, who).serve(a.host, a.port)
    except KeyboardInterrupt:
        pass
    finally:
        game.end_round()
        if sim is not None:
            sim.terminate()
