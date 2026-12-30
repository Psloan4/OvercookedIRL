"""Networked game over real sockets, with stand-ins for the player windows.

    python -m bridge.tests.netgame_test             # stand-in simulation too, no Godot
    python -m bridge.tests.netgame_test --godot     # the real Godot simulation, headless

Checks: players get seats and a third is turned away; a round starts only
once both are ready; a click reaches the simulation as driving commands; each
player gets view frames and only their own panel; a player who leaves and
rejoins gets their seat back. With --godot, also that the two bodies pass
through each other.
"""

from __future__ import annotations

import argparse
import math
import socket
import subprocess
import sys
import time

from bridge.net.protocol import LineReader, encode

PORT = 8797
DT = 1.0 / 60.0
results = []


def check(ok, what):
    results.append(ok)
    print(f"  {'ok  ' if ok else 'FAIL'} {what}")


class Peer:
    """One connection, speaking newline-delimited JSON."""

    def __init__(self, hello):
        deadline = time.time() + 20
        while True:
            try:
                self.sock = socket.create_connection(("127.0.0.1", PORT), timeout=10)
                break
            except OSError:
                if time.time() > deadline:
                    raise
                time.sleep(0.2)
        self.reader = LineReader()
        self.inbox = []
        self.send(hello)

    def send(self, msg):
        self.sock.sendall(encode(msg))

    def wait(self, kind, until=None, timeout=10.0):
        """The next message of this type (and matching `until`), dropping
        everything before it."""
        end = time.time() + timeout
        while time.time() < end:
            while self.inbox:
                msg = self.inbox.pop(0)
                if msg.get("type") == kind and (until is None or until(msg)):
                    return msg
            self.sock.settimeout(max(0.05, end - time.time()))
            try:
                chunk = self.sock.recv(1 << 20)
            except socket.timeout:
                continue
            if not chunk:
                return None
            self.inbox += list(self.reader.feed(chunk))
        return None

    def close(self):
        self.sock.close()


class FakeSim(Peer):
    """Stands in for Godot --sim: bodies stand still unless driven."""

    def __init__(self):
        super().__init__({"type": "hello", "role": "sim"})
        self.config = self.wait("config")
        t = self.config["table_region"]
        self.bodies = {
            "p1": {"x": t[0] + t[2] * 0.25, "y": t[1] - 90, "rot": 0.0,
                   "carrying": None, "zone": None},
            "p2": {"x": t[0] + t[2] * 0.75, "y": t[1] + t[3] + 90, "rot": 0.0,
                   "carrying": None, "zone": None},
        }
        # Items in a row along the table's top edge, within reach.
        self.tags = [[tag, t[0] + 40 + 50 * i, t[1] + 20]
                     for i, tag in enumerate(self.config["food_tags"][:6])]
        self.now = 0.0

    def tick(self):
        self.now += DT
        self.send({"type": "observe", "now": self.now, "tags": self.tags,
                   "players": {}, "bodies": self.bodies, "inputs": {}})
        return self.wait("state")


def run(with_godot):
    cmd = [sys.executable, "-m", "bridge.net.netgame", "--port", str(PORT),
           "--game", "test", "--no-log",
           "--sim", "headless" if with_godot else "none"]
    server = subprocess.Popen(cmd)
    peers = []
    try:
        print("joining")
        sim = None if with_godot else FakeSim()
        a = Peer({"type": "hello", "role": "player", "name": "alice"})
        peers.append(a)
        ca = a.wait("config")
        check(ca and ca["seat"] == "p1" and ca["control"] == {"p1": "actions"},
              "first player gets p1 and only p1's panel")
        lobby = a.wait("lobby", lambda m: "join" in m["text"] or "Enter" in m["text"],
                       timeout=30)
        check(lobby is not None, f"lobby says: {lobby and lobby['text']!r}")
        b = Peer({"type": "hello", "role": "player", "name": "bob"})
        peers.append(b)
        cb = b.wait("config")
        check(cb and cb["seat"] == "p2", "second player gets p2")
        c = Peer({"type": "hello", "role": "player"})
        err = c.wait("error")
        check(err is not None and "full" in err["message"], "a third player is turned away")
        c.close()

        print("starting a round")
        a.send({"type": "ready"})
        lobby = a.wait("lobby", lambda m: "P1 ready" in m["text"])
        check(lobby is not None, "one ready player doesn't start it")
        b.send({"type": "ready"})
        if sim:
            check(sim.wait("start") is not None, "both ready: the sim is told to start")
            sim.send({"type": "reset"})
            sim.wait("state")
        lobby = a.wait("lobby", lambda m: m["round"] == "running", timeout=20)
        check(lobby is not None, "players hear the round is running")

        print("clicking")
        if sim:
            sim.tick()
        state = a.wait("state", lambda m: "view" in m, timeout=10)
        check(state is not None and set(state["panel"]) == {"p1"},
              "a view frame carries p1's panel only")
        legal = state["panel"]["p1"]["legal"]
        pick = next(x for x in legal if x.startswith("PICK:"))
        start = dict(state["view"]["bodies"]["p1"])
        a.send({"type": "choices", "ops": [{"op": "add", "action": pick, "via": "panel"}]})
        if sim:
            # The click is applied on the sim's next tick: driving commands.
            reply = None
            for _ in range(10):
                reply = sim.tick()
                if any(reply.get("commands", {}).get("p1", {}).values()):
                    break
            check(any(reply["commands"]["p1"].values()),
                  f"{pick} reaches the sim as driving commands {reply['commands']['p1']}")
            check("panel" not in reply, "the sim gets no panels")
        else:
            def travelled(m):
                at = m["view"]["bodies"]["p1"]
                return abs(at["x"] - start["x"]) + abs(at["y"] - start["y"]) > 30
            moved = a.wait("state", travelled, timeout=10)
            check(moved is not None, f"after {pick}, the real sim moves p1 "
                  f"{start['x']:.0f},{start['y']:.0f} -> "
                  f"{moved and round(moved['view']['bodies']['p1']['x'])},"
                  f"{moved and round(moved['view']['bodies']['p1']['y'])}")
            running = a.wait("state", lambda m: m["panel"]["p1"]["current"] == pick)
            check(running is not None, "p1's panel shows the action running")
        sb = b.wait("state", lambda m: "view" in m)
        check(sb is not None and set(sb["panel"]) == {"p2"}, "p2 sees only its own panel")

        if with_godot:
            print("sharing a spot")
            for peer in (a, b):
                peer.send({"type": "choices", "ops": [
                    {"op": "add", "action": "GOTO:2a", "via": "panel"}]})

            def together(m):
                p1, p2 = (m["view"]["bodies"][p] for p in ("p1", "p2"))
                return math.hypot(p1["x"] - p2["x"], p1["y"] - p2["y"]) < 16
            check(a.wait("state", together, timeout=25) is not None,
                  "both bodies stand at Slicing at once: neither blocks the other")

            print("placing where the middle is taken")
            tag = next(t for t in ("1", "2", "3") if f"PICK:{t}" != pick)
            a.send({"type": "choices", "ops": [
                {"op": "add", "action": x, "via": "panel"}
                for x in ("PLACE", f"PICK:{tag}", "GOTO:2a", "PLACE")]})
            path, places = [], 0

            def second_place(m):
                nonlocal places
                if m["panel"]["p1"]["current"] == "PLACE":
                    if not path or path[-1] is None:
                        places += 1
                    body = m["view"]["bodies"]["p1"]
                    path.append((body["x"], body["y"]))
                    return places == 2 and body["carrying"] is None
                if path and path[-1] is not None:
                    path.append(None)
                return False
            ended = a.wait("state", second_place, timeout=30)
            last = path[len(path) - path[::-1].index(None):] if None in path else []
            moved = max((math.hypot(x - last[0][0], y - last[0][1])
                         for x, y in last), default=999)
            check(ended is not None and moved < 8,
                  f"the second item goes down with no sidestep ({moved:.0f} px)")

        print("leaving and rejoining")
        b.close()
        peers.remove(b)
        if sim:
            sim.tick()
        lobby = a.wait("lobby", lambda m: not m["seats"]["p2"]["joined"])
        check(lobby is not None, "p1 hears that p2 left")
        b = Peer({"type": "hello", "role": "player", "seat": "p2"})
        peers.append(b)
        cb = b.wait("config")
        check(cb and cb["seat"] == "p2", "p2 rejoins in its own seat")
        if sim:
            for _ in range(3):
                sim.tick()
        check(b.wait("state", lambda m: "view" in m) is not None,
              "and gets view frames again, mid-round")
        if sim:
            sim.send({"type": "round", "state": "over", "score": 7})
            lobby = a.wait("lobby", lambda m: m["round"] == "over")
            check(lobby is not None and "7" in lobby["text"],
                  f"round over reaches players: {lobby and lobby['text']!r}")
    finally:
        for p in peers:
            p.close()
        server.terminate()
        server.wait()
    print("PASS" if all(results) else f"FAIL ({results.count(False)} checks)")
    return all(results)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--godot", action="store_true",
                    help="use the real Godot simulation instead of a stand-in")
    sys.exit(0 if run(ap.parse_args().godot) else 1)
