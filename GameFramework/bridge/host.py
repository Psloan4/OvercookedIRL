"""Start networked games on this computer, one per port. See bridge/NETWORK.md.

    python -m bridge.host                    # one game, port 8777
    python -m bridge.host --games 3          # three games, ports 8777-8779
    python -m bridge.host --watch            # also show each simulation

Each game is its own process (bridge.net.netgame) with its own Godot simulation,
so one game crashing never stops the others. Anything else on the command
line goes to every game, e.g. --note "pilot day 1" or --p2-bot bridge.bots:Planner.

It prints the command each lab computer runs to join. Ctrl+C stops everything.
"""

from __future__ import annotations

import argparse
import socket
import subprocess
import sys
import time

from bridge.net import godot
from bridge.net.netgame import DEFAULT_PORT


def lan_addresses() -> list[str]:
    """This computer's IPv4 addresses that other computers could reach."""
    try:
        infos = socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)
    except OSError:
        return []
    return sorted({i[4][0] for i in infos if not i[4][0].startswith("127.")})


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--games", type=int, default=1, help="how many games")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT,
                    help="first game's port; the rest count up from it")
    ap.add_argument("--watch", action="store_true",
                    help="show each game's simulation in a window")
    ap.add_argument("--godot", help="path to the Godot executable")
    a, rest = ap.parse_known_args()
    exe = godot.find(a.godot)       # fail now, not once per game
    godot.prepare(exe)              # once here, not once per game

    games = []
    for i in range(a.games):
        name, port = f"game{i + 1}", a.port + i
        cmd = [sys.executable, "-m", "bridge.net.netgame", "--port", str(port),
               "--game", name, "--sim", "window" if a.watch else "headless",
               "--godot", exe, "--with-parent", *rest]
        # The pipe is never written: each game stops when it closes, which is
        # whenever this process stops, however it stops.
        games.append((name, port, subprocess.Popen(cmd, cwd=godot.GAMEFRAMEWORK,
                                                   stdin=subprocess.PIPE)))

    ips = lan_addresses()
    here = ips[0] if ips else "<this computer's IP>"
    print()
    print(f"{len(games)} game(s) running. On each lab computer, from GameFramework:")
    for name, port, _ in games:
        print(f"  {name}:  python -m bridge.join --host {here} --port {port}")
    if len(ips) > 1:
        print(f"  (this computer has several addresses: {', '.join(ips)}; "
              "use the one on the lab network)")
    print("On this computer, --host 127.0.0.1 works too. Ctrl+C stops everything.")
    print()

    try:
        while True:
            time.sleep(1.0)
            for name, port, proc in games:
                if proc.poll() is not None and not getattr(proc, "reported", False):
                    proc.reported = True
                    print(f"[host] {name} (port {port}) stopped "
                          f"with exit code {proc.returncode}")
            if all(p.poll() is not None for _, _, p in games):
                break
    except KeyboardInterrupt:
        pass
    finally:
        for _, _, proc in games:
            if proc.poll() is None:
                proc.terminate()
        print("[host] all games stopped")


if __name__ == "__main__":
    main()
