"""Serve the OvercookedIRL rules to one Godot window on this computer.

Godot connects, streams observations, and gets item states back. The rules
run here, in the same modules the live game uses, so the simulator can never
disagree with the real game about what an item becomes.

For players on different computers, see bridge.net.netgame and bridge.host.

Run: python -m bridge.server [--port 8777] [--debug]
     python -m bridge.server --p1 alice --p2 bob --note "first session"
     python -m bridge.server --players 1 --p1 alice   # solo: Godot spawns p1 only
     python -m bridge.server --players 1 --p1-bot bridge.bots:Seek
     python -m bridge.server --players 1 --p1-control actions   # click-to-act
Each round is logged to GameFramework/logs/ (see bridge.logger).
"""

from __future__ import annotations

import argparse
import socket

from bridge.game import Game, add_common_args, make_logger, roster
from bridge.net.protocol import HOST, PORT, LineReader, encode


def handle(conn, addr, game):
    """Serve one Godot window until it disconnects."""
    print(f"[bridge] client connected from {addr[0]}:{addr[1]}")
    reader = LineReader()
    # Push the handshake immediately; a client that wants it again can ask.
    conn.sendall(encode(game.config()))

    with conn:
        while True:
            chunk = conn.recv(65536)
            if not chunk:
                break
            for msg in reader.feed(chunk):
                kind = msg.get("type")
                if kind == "hello":
                    conn.sendall(encode(game.config()))
                elif kind == "reset":
                    conn.sendall(encode(game.reset()))
                elif kind == "observe":
                    conn.sendall(encode(game.observe(msg)))
                elif kind == "error":
                    print(f"[bridge] {msg.get('message')}")
                elif kind == "round":
                    pass        # a round ended; only bridge.net.netgame cares
                else:
                    conn.sendall(encode({"type": "error",
                                         "message": f"unknown type {kind!r}"}))

    print(f"[bridge] client disconnected after {game.ticks} ticks, "
          f"final score {game.points}")


def serve(host=HOST, port=PORT, new_game=Game, logger=None):
    """new_game() makes a fresh Game for each connection."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((host, port))
        srv.listen(1)
        print(f"[bridge] rules engine listening on {host}:{port}")
        print("[bridge] waiting for Godot...")
        while True:
            conn, addr = srv.accept()
            try:
                handle(conn, addr, new_game())
            except ConnectionError as e:
                print(f"[bridge] connection lost: {e}")
            finally:
                if logger:
                    logger.end()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=HOST)
    ap.add_argument("--port", type=int, default=PORT)
    add_common_args(ap)
    ap.add_argument("--p1-kind", default="human", choices=("human", "bot"))
    ap.add_argument("--p2-kind", default="human", choices=("human", "bot"))
    ap.add_argument("--p1-control", default="keys", choices=("keys", "actions"),
                    help="actions: p1 clicks high-level actions in Godot's panel")
    ap.add_argument("--p2-control", default="keys", choices=("keys", "actions"),
                    help="actions: p2 clicks high-level actions in Godot's panel")
    a = ap.parse_args()
    players, who, bots = roster(a, ap)
    clickers = []
    for p, control in (("p1", a.p1_control), ("p2", a.p2_control)):
        if control != "actions":
            continue
        if p not in players:
            ap.error(f"--{p}-control needs {p} in the game (see --players)")
        if p in bots:
            ap.error(f"{p} can't be both a bot and click-controlled")
        clickers.append(p)
        who[p] = {**who[p], "control": "actions"}
    if len(clickers) > 1:
        ap.error("one click panel per window: for two clicking players on "
                 "two computers, use bridge.host (see bridge/NETWORK.md)")
    logger = make_logger(a, who)
    serve(a.host, a.port,
          lambda: Game(players, bots, clickers, logger, a.seed, a.debug),
          logger)
