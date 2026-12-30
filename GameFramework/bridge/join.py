"""Open a player window for a networked game. See bridge/NETWORK.md.

    python -m bridge.join --host 192.168.1.20 --port 8777
    python -m bridge.join --host 192.168.1.20 --port 8777 --name alice

Run from GameFramework on a lab computer. It needs Godot and a copy of this
repo, nothing else. --name is the participant id saved in the game logs.
"""

from __future__ import annotations

import argparse
import subprocess

from bridge.net import godot


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--host", default="127.0.0.1",
                    help="the computer running the game (bridge.host prints it)")
    ap.add_argument("--port", type=int, default=8777, help="which game")
    ap.add_argument("--name", default="", help="participant id for the logs")
    ap.add_argument("--godot", help="path to the Godot executable")
    a = ap.parse_args()
    exe = godot.find(a.godot)
    godot.prepare(exe)
    args = [exe, "--path", godot.PROJECT, godot.SCENE,
            "--", "--join", f"--host={a.host}", f"--port={a.port}"]
    if a.name:
        args.append(f"--name={a.name}")
    print(f"joining {a.host}:{a.port} ...")
    subprocess.run(args)


if __name__ == "__main__":
    main()
