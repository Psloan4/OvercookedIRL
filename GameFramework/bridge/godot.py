"""Where Godot and the game's Godot project are, for the scripts that start it.

Godot is looked for, in order: the --godot option, the GODOT environment
variable, `godot` / `godot4` on PATH, then a Godot_v4*.exe in Downloads,
Desktop or Program Files.
"""

from __future__ import annotations

import glob
import os
import shutil

GAMEFRAMEWORK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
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
