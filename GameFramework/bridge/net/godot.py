"""Where Godot and the game's Godot project are, for the scripts that start it.

Godot is looked for, in order: the --godot option, the GODOT environment
variable, `godot` / `godot4` on PATH, then a Godot_v4*.exe in Downloads,
Desktop or Program Files.
"""

from __future__ import annotations

import glob
import os
import shutil
import subprocess

GAMEFRAMEWORK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
REPO = os.path.dirname(GAMEFRAMEWORK)
PROJECT = os.path.join(REPO, "Simulation", "FetchOvercooked")
SCENE = "res://bridge/bridge_map.tscn"
# Each simulation's console output, one file per game.
SIM_LOG_DIR = os.path.join(GAMEFRAMEWORK, "logs", "godot")


def find(explicit=None) -> str:
    if explicit:
        return explicit
    if os.environ.get("GODOT"):
        return os.environ["GODOT"]
    for name in ("godot", "godot4"):
        hit = shutil.which(name)
        if hit:
            return hit
    home = os.path.expanduser("~")
    places = [os.path.join(home, "Downloads"), os.path.join(home, "Desktop"),
              os.environ.get("ProgramFiles", r"C:\Program Files")]
    for place in places:
        # The exe itself, or one folder down (an unzipped Godot folder).
        found = [f for pattern in ("Godot_v4*.exe", os.path.join("*", "Godot_v4*.exe"))
                 for f in glob.glob(os.path.join(place, pattern))
                 if "console" not in os.path.basename(f).lower()]
        if found:
            return sorted(found)[-1]      # the newest version by name
    raise SystemExit("Can't find Godot. Pass --godot C:\\path\\to\\Godot.exe "
                     "or set the GODOT environment variable.")


def _unregistered() -> list[str]:
    """class_name scripts Godot doesn't know about yet. Godot learns them
    when the project is scanned (the editor does it, or --import), and
    keeps the list in .godot/, which isn't in git -- so a fresh clone, or a
    script added since the last scan, isn't known until then."""
    cache = os.path.join(PROJECT, ".godot", "global_script_class_cache.cfg")
    known = open(cache, encoding="utf-8").read() if os.path.exists(cache) else ""
    missing = []
    for path in glob.glob(os.path.join(PROJECT, "**", "*.gd"), recursive=True):
        if os.sep + ".godot" + os.sep in path:
            continue
        for line in open(path, encoding="utf-8"):
            if line.startswith("class_name "):
                name = line.split()[1]
                if f'&"{name}"' not in known:
                    missing.append(name)
                break
    return missing


def prepare(exe: str):
    """Scan the project once if Godot hasn't seen every script yet."""
    missing = _unregistered()
    if not missing:
        return
    print(f"[godot] first run since {', '.join(missing)} appeared: "
          "importing the project (one time, a few seconds)...", flush=True)
    subprocess.run([exe, "--headless", "--path", PROJECT, "--import"],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    still = _unregistered()
    if still:
        print(f"[godot] warning: Godot still doesn't know {', '.join(still)}; "
              "open the project in the Godot editor once to fix it", flush=True)
