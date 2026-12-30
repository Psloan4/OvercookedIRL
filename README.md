# OvercookedIRL

A real-life version of Overcooked, plus a simulator of it. In the live game,
players move tagged blocks around a table while cameras read the tags and a
screen shows what each block has become. In the simulator, the same kitchen
runs on a computer, played by people, scripted bots or language models.

Both use the same rules code, so a change to a recipe or station changes both.

## Setup

From the repo's top folder, in PowerShell:

```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

The simulator also needs [Godot](https://godotengine.org/download) 4.7. Our
scripts look for it on PATH and in Downloads, Desktop and Program Files. If
it's somewhere else, set the `GODOT` environment variable to the exe's path.

## Run the simulator

No cameras or table needed. Run everything from `GameFramework/`:

```powershell
cd GameFramework
python -m bridge.server
```

Then open `Simulation/FetchOvercooked` in Godot, press F5, and press Enter to
start a round. Player 1 uses WASD, player 2 the arrow keys.

Other ways to play, all explained in the
[bridge README](GameFramework/bridge/README.md):

| | |
|---|---|
| Click actions instead of using keys | `python -m bridge.server --players 1 --p1-control actions` |
| Play with a scripted bot | `python -m bridge.server --p1-control actions --p2-bot bridge.bots:Planner` |
| Play with a Claude or OpenAI model | see "A language model as the other cook" |
| Play from two computers | see [NETWORK.md](GameFramework/bridge/NETWORK.md) |

## Run the live game

This needs the table, the tagged blocks and the cameras.

1. On the computer with the cameras, start the camera stream. It prints its
   address:

   ```powershell
   cd Cameras
   python multiplecamreader.py --stream
   ```

2. On the computer running the game, copy
   [local_settings.example.py](GameFramework/local_settings.example.py) to
   `local_settings.py` in the same folder and set `CAMERA_HOST` to that address.
   Git ignores the copy, so it's only for that computer. Then:

   ```powershell
   cd GameFramework
   python main.py
   ```

Space pauses, R goes back to the start screen, Q quits. `--playerless` makes
stations work without a player standing there, which helps when testing, and
`python main.py --help` lists the other options.

## What's where

| Folder | What it is |
|---|---|
| `GameFramework/` | The live game (`main.py`) and all its settings (`config.py`, `config_cameras.py`, `config_looks.py`) |
| `GameFramework/rules/` | What items, stations and orders do. The simulator uses these too |
| `GameFramework/ui/` | The live game's windows and sounds |
| `GameFramework/vision/` | Camera feeds and tag detection |
| `GameFramework/bridge/` | The simulator's Python side: server, bots, networked play, logs, training data |
| `GameFramework/sim/` | Fast simulation with no graphics, used to tune the action weights |
| `Simulation/FetchOvercooked/` | The simulator's Godot side |
| `Cameras/` | Camera streaming, and a tool to find which camera has which number |
| `Fetch/` | ROS code for the Fetch robot. Runs on Linux, separately from the game |
| `tags/` | Makes 3D-printable tags for the blocks: `python tags/aruco_generator.py --tag 11` |
| `tests/` | The tests |

## Where to start reading

1. [config.py](GameFramework/config.py): stations, recipes, orders and timings.
   Most changes to the game start here. Cameras are in
   [config_cameras.py](GameFramework/config_cameras.py); colours, pictures and
   sounds are in [config_looks.py](GameFramework/config_looks.py).
2. [station.py](GameFramework/rules/station.py) and
   [item.py](GameFramework/rules/item.py): how an item turns into the next thing.
3. [order.py](GameFramework/rules/order.py) and
   [delivery.py](GameFramework/rules/delivery.py): orders and scoring.
4. Then either [main.py](GameFramework/main.py) for the live game, or
   [engine.py](GameFramework/bridge/engine.py) and
   [game.py](GameFramework/bridge/game.py) for the simulator.

[actions.py](GameFramework/rules/actions.py) lists and ranks the moves available at
any moment. The Planner bot uses it.

## Check your changes

From the repo's top folder:

```powershell
python -m pytest
```

It needs no Godot, cameras or API keys. GitHub runs the same tests on every
push. To see one test's full output, run its script from `GameFramework/`, for
example `python -m bridge.tests.recipes_test`.

If you change a recipe or bring a dish back, update
[recipes.py](GameFramework/bridge/recipes.py) too; `recipes_test` fails if the
two disagree.

Rounds are saved in `GameFramework/logs/`, which isn't in git. Each log
records a fingerprint of the rules files, so changing those marks older logs
as recorded under different rules.
