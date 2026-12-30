# Notes for coding agents

Read [README.md](README.md) first for what this is, the folder map and how to
run it. The simulator is documented in
[bridge/README.md](GameFramework/bridge/README.md) and
[bridge/NETWORK.md](GameFramework/bridge/NETWORK.md). This file covers what is
easy to break.

People also write code here by hand. Keep changes small and readable, and
don't move, rename or reformat files beyond what the task needs.

## Running things

- Run Python from `GameFramework/`, using the repo's `.venv`. Imports are flat
  (`from config import ...`), so other folders won't work.
- The simulator is two programs: `python -m bridge.server` and the Godot 4.7
  project in `Simulation/FetchOvercooked`.
- Settings for one computer, such as the camera address, go in
  `GameFramework/local_settings.py`, which git ignores. Not in `config_cameras.py`.
- `main.py` needs the lab's cameras. Without them you can't test it by running
  it, so say so rather than claiming it works.
- `Fetch/` is ROS code for Linux. It can't run on the Windows machines.

## Tests

`python -m pytest` from the repo's top folder runs everything, with no Godot,
cameras or API keys. GitHub runs it on every push. `tests/test_simulator.py`
runs the scripts below, which you can also run one at a time from
`GameFramework/`; list any new script there.

| Command | Run it after changing |
|---|---|
| `python -m bridge.tests.selftest` | any rules file |
| `python -m bridge.tests.recipes_test` | `config.py`, `rules/station.py`, `rules/item.py`, `bridge/recipes.py` |
| `python -m bridge.tests.executor_test` | `rules/actions.py`, `bridge/macro.py`, `bridge/executor.py`, `bridge/bots.py` |
| `python -m bridge.tests.netgame_test` | `bridge/game.py`, `bridge/net/` |
| `python -m bridge.tests.llm_test` | `bridge/llm/` |
| `python -m bridge.replay --latest` | anything meant to leave the rules unchanged (needs a log in `logs/`) |

`python -m bridge.tests.netgame_test --godot` also runs the real Godot simulation.
`tests/test_live_game.py` runs `main.py` on made-up camera frames. It catches
crashes, but says nothing about the real cameras or how the windows look.

## Rules that keep the live game and simulator in step

- **Python owns the rules, Godot owns the bodies and the clock.** Don't put
  recipe, scoring or order logic in GDScript. Godot gets its stations, colours
  and art from `config.py` and `config_looks.py` when it connects.
- **Rules code must not read the wall clock.** `Station` and `OrderHandler`
  take a `clock`. Use `self._now()`, never `time.time()`, or the simulator
  and replays break.
- **Randomness in the rules uses the global `random`,** seeded per round. An
  extra or reordered draw makes old logs replay differently.
- **Stations are built in one place,** `build_stations()` in
  `rules/station.py`. The live game, the simulator and `sim/` all use it.
- **A station is known by its id** (`"1"`, `"2a"`, `"2b"`, `"3"`, `"4"`), set in
  `config.STATION_DEFS`. The logs and Godot messages call it `stype`.
- **Some geometry is copied by hand** between `bridge/macro.py` and
  `bridge_map.gd` / `bridge_player.gd` (`PRESENCE_REACH`, for example). Change
  both sides together.

## Logs and training data

Logs in `GameFramework/logs/` are research data and aren't in git. Never
delete or rewrite them.

- `RULES_FILES` in `bridge/logger.py` lists the files hashed into each log.
  Any edit to one, even a comment, marks older logs as recorded under
  different rules, and `bridge.dataset --strict-rules` drops them. Mention
  this when you change one. If you move one, update the list.
- `macro.VOCAB` and the features in `bridge/dataset.py` are positional. Both
  are built from `config.py`, so adding a food tag, item state or order type
  shifts them, and existing datasets and trained models stop matching.
- Log format changes: only add fields, and raise `SCHEMA` in
  `bridge/logger.py`.

## Common changes

- **Recipe, or bringing a dish back:** edit `config.py`, then
  `bridge/recipes.py`, then run `recipes_test`. Pizza is switched off in two
  places, `IDS` and `COMPLETE_STATES`.
- **Camera addresses and zones** are in `config_cameras.py`, **colours, pictures
  and sounds** in `config_looks.py`. Neither changes the rules, so keep them out
  of `config.py`, which is hashed into every log.
- **New bot:** follow the interface at the top of `bridge/bots.py`.
- **New model provider:** subclass `ModelPlayer` in `bridge/llm/models.py`.
  The code that carries out tasks (`tasks.py`) must stay the same for every model and make no
  cooking decisions, so that scores compare the models.
- **New Godot script with a `class_name`:** Godot has to scan the project
  before it can be found. Commit the `.gd.uid` file with it.

## Don't be surprised by

- `os._exit(0)` in `main.py`'s `shutdown()` is deliberate. A normal exit hangs
  on the camera threads.
- `RECIPIES` is spelled that way throughout the code.

## Git

- Never commit API keys, passwords or logs. Keys go in environment variables;
  see `bridge/README.md`.
- Commit messages: a past-tense summary line ("Added networked play"), then
  what changed, what was tested and what wasn't.
