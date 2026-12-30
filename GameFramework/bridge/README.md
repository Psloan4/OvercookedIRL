# Godot <-> Python bridge

Godot owns the bodies. Python owns the rules. They talk newline-delimited JSON
over TCP (default `127.0.0.1:8777`).

The point: the simulator runs the *same* `rules/` the live game runs, so it
can't disagree with the real game about what an item becomes. Editing `config.py` changes both.

## Run

    cd GameFramework
    python -m bridge.server          # then open bridge/bridge_map.tscn in Godot (F6)

Enter starts a round and restarts after time is up. P1 drives WASD + grab,
P2 the arrow keys + its grab (see project.godot). The table is solid: walk
around it and drop items across the edge onto a station. The two bodies pass
through each other.

`--players 1` plays solo: the handshake tells Godot to spawn p1 only, and the
logs list p1 alone. The rules are unchanged, so a lone body still has to stand
at a gated station for its scan to finish.

    python -m bridge.server --players 1 --p1 alice --note "solo"

## Two computers, several games

Two people at different lab computers, each clicking, and as many games side by
side as you like: see [NETWORK.md](NETWORK.md).

    python -m bridge.host --games 2                          # on the host computer
    python -m bridge.join --host <host IP> --port 8777       # on each lab computer

## Instructions screen

The **INSTRUCTIONS** button at the left of the top bar opens how to make each
order: every step with the items' pictures, the station in its colour, about
how long it takes, and whether someone has to stand there, plus a few tips.
The start screen points to it. Esc, Close or a click outside shuts it, and it
closes by itself when a round starts. It's in the one-window game and in every
player window of a networked game.

The steps live in `recipes.py`, not in Godot. Only orders the game can
currently ask for (a weight above 0 in `config.COMPLETE_STATES`) are shown.
`python -m bridge.tests.recipes_test` follows every recipe through the real rules
and fails if one is wrong, slower than it says, or missing for an open order,
so update `recipes.py` when a dish changes or comes back.

## Click-to-act

`--p1-control actions` (or `--p2-control`) swaps that body's keys for a panel
of high-level actions down the right of the window. The player clicks, and an
executor in Python walks, turns and grabs for them:

    python -m bridge.server --players 1 --p1-control actions --p1 alice
    python -m bridge.server --p1-control actions --p2-bot bridge.bots:Planner

| action | does |
|---|---|
| `GOTO:<1/2a/2b/3/4>` | walk to that station and face it (its middle, or the nearest free spot if you carry something and the middle is taken); standing at a gated one attends it |
| `PICK:<tag>` | walk to that item and pick it up |
| `PLACE` | put what you hold down on a free spot of the station you're at |
| `STOP` | cancel and stand still |

Buttons always appear in the same order and are never ranked, so the choices
recorded are the player's. The status line says what is running and why one
failed (item taken by the partner, out of reach, station full, blocked).

**Queueing.** A click while an action runs goes into a queue (up to 5,
`macro.QUEUE_MAX`), listed under "UP NEXT" with an x to remove each entry.
When one action finishes the next starts at once. **Shift-click** does an
action now, dropping the queue; **STOP** stops and clears everything. The
buttons offered are what will be possible once everything ahead has run
(`macro.legal_after`): with PICK #2 and GO TO Slicing queued, PLACE is
already there. If a queued action fails, the rest of the queue is dropped,
since later steps assumed it worked.

**Clicking the map.** You can also click things in the arena; a click there
queues the same way a button does (Shift for now):

| click | queues |
|---|---|
| an item | PICK UP it, or nothing (it blinks red, the panel says why) if your hands will be full |
| a station or the board, hands empty | GO TO it |
| a station or the board, holding something | GO TO it **and** PLACE, as one click; just GO TO if it will be full |

What a click means is decided by the server against your queue
(`macro.resolve`), so it follows the same rules as the buttons. Hovering on
the map lights the item or station in cyan and tints its button in the panel.
The queue is drawn on the map too (`macro.markers`): a cyan play sign where
the running action happens, then 1, 2, 3 at each queued step (the item, the
spot you'll stand on, where the item will land), the same numbers as UP NEXT.

`macro.py` owns the action list (`VOCAB`), what's legal (`legal()`), and the
geometry: where a body stands at each station and where a placed item lands
(a few slots per station, so items don't stack). `executor.py` drives a body
through one action: it plans a path around the solid table, then steers
with the same turn-then-drive the bots use. Its `Controller` holds the queue
in front of that. One window has one panel, so here one player clicks and
the other plays keys or is a bot. For two clicking players, give each their
own computer ([NETWORK.md](NETWORK.md)).

## Bots

`--p1-bot MODULE:CLASS` (or `--p2-bot`) hands that body to a Python policy.
Each tick the server calls `policy.act(obs, state)` with the same obs/state
pair a log line stores, and sends the answer back on the state reply as
`commands`; Godot drives the body from it instead of the keyboard. The
interface is in `bots.py`, with `Idle` and `Seek` (fetches the nearest item, a
loop test rather than a cook) as examples. A bot's moves land in the log's
`inputs` like a human's, and its header entry is `kind: bot` with the policy.

    python -m bridge.server --players 1 --p1-bot bridge.bots:Seek
    python -m bridge.server --p1 alice --p2-bot mymodels.bc:Policy   # human + bot

A policy with `level = "macro"` picks actions instead of throttle/turn: it
returns `{"action": "PICK:3"}` (or `{}` to let the running one go on), reads
its executor's progress in `obs["macro"]`, and the server's executor does the
driving, exactly as for a clicking player. `Planner` is the baseline: it takes
`rules/actions.py`'s top-ranked move and runs it as PICK -> GOTO -> PLACE.

    python -m bridge.server --players 1 --p1-bot bridge.bots:Planner

### A language model as the other cook

`bridge.llm:ClaudePlayer` gives a body to a Claude model, and
`bridge.llm:OpenAIPlayer` to an OpenAI one. One-time setup, in the Python the
game runs in:

| player | package | key, as an environment variable | default model |
|---|---|---|---|
| `ClaudePlayer` | `pip install anthropic` | `ANTHROPIC_API_KEY` | `claude-haiku-5-5` |
| `OpenAIPlayer` | `pip install openai` | `OPENAI_API_KEY` | `gpt-6-luna` |

To save a key for good, use the name `OVERCOOKED_ANTHROPIC_KEY` or
`OVERCOOKED_OPENAI_KEY`. Only this game reads those; under the usual name,
other programs (Claude Code, for one) could start using your key as well. The
usual name wins if both are set.

Then:

    python -m bridge.llm check                  # does the key work, how fast are answers
    python -m bridge.server --p1-control actions --p1 alice --p2-bot bridge.llm:ClaudePlayer
    python -m bridge.llm report                 # the last round: speed, idle time, tokens

Name another model and effort (`none`, `low`, `medium`, `high`, ...) after the
class. The default effort is `low`. `none` turns thinking off, which not every
model allows; `default` leaves effort out of the request:

    python -m bridge.llm check claude-sonnet-5-5 low
    python -m bridge.server --p1-control actions --p2-bot bridge.llm:ClaudePlayer:claude-sonnet-5-5:low

`check` uses Claude unless you name an OpenAI model, or just `openai`.

The game never waits for the model: its body carries on with the last plan
while the next answer is on its way. The model sees the orders, every item,
what its partner holds and, if the partner clicks (`--p1-control actions`, or
a networked game), what they have queued. With keys it can only see where they
are. It answers with up to four tasks ("move #2 to Slicing"), and is asked
again when the list runs low or something changes. Code turns tasks into PICK
/ GOTO / PLACE with a few fixed rules, the same for every model;
`llm/__init__.py` lists them. If requests fail the body stands still, and the console says why.

The log's header names the model, its effort and a hash of the fixed prompt.
Each answer is on the tick it arrived, in `obs["thinking"]`: why it was asked,
the text sent, the answer, seconds taken, tokens, and `idle`, the seconds the
body had nothing to do meanwhile. `python -m bridge.tests.llm_test` tests all of it
without a key.

To add another provider, subclass `llm.ModelPlayer` and write `connect()` and
`call(text)`.

### Unattended runs

Rounds still start on Enter. For an unattended run, pass Godot
`-- --autostart` to start the first round on connect, and `--port=N` to reach
a server on another port:

    godot --path Simulation/FetchOvercooked res://bridge/bridge_map.tscn -- --autostart

## Game logs

Every round is saved to `GameFramework/logs/<time>_seed<N>.jsonl.gz`, one
JSON line per tick: what Godot sent (`obs`: tags, presence, plus each body's
pose and the inputs it acted on that frame) and what the engine answered
(`state`). A header records git commit, rules hash, seed and players.

    python -m bridge.server --p1 alice --p2 bob --note "pairing: human+human"
    python -m bridge.replay --latest      # re-runs the engine, must match

The seed drives every random draw (orders, item variants), so seed + obs
rebuild each state exactly; `replay` checks that. `--no-log` turns it off,
`--seed N` fixes the seed.

Schema 2 adds two fields to `obs` for click-to-act and macro-bot bodies.
`choices` holds the queue ops applied on that tick (`add` / `now` /
`remove` / `clear`), each click with the plan it was queued behind, the
`actions` it became (two for a map click that meant GO TO + PLACE), the map
`target` if any, and `via` (panel / map / bot). `macro`
says what the body is doing: action, status, reason, queue, and `started`,
the action begun that tick. The header marks those bodies
`control: actions`. Schema 1 logs still read and replay.

## Training data

    python -m bridge.dataset              # logs/*.jsonl.gz -> logs/dataset.npz
    python -m bridge.dataset --every 6 --include-bots -o mix.npz a.jsonl.gz b.jsonl.gz

One example per body per decision, from that body's point of view: `me`, the
`partner` (zeroed with `partner_present` 0 in a solo round), stations, every
food item (position, position relative to me, state, who holds it, scan
progress) and the open orders. So solo and two-player rounds, p1 and p2, go
into one set and one model can drive either body. `X` holds the features
(named in `features`), `A` the throttle/turn/grab taken, and `episode`,
`player`, `tick` point back at the log line.

`--every 6` (the default) keeps 10 decisions a second; a grab anywhere in the
window counts. Bodies whose motor commands came from software (bots, and the
executor behind a click panel) are left out unless `--include-bots`; logs
recorded under different rules are flagged, or dropped with `--strict-rules`.

### Decision-level labels

    python -m bridge.dataset --labels macro      # logs/*.jsonl.gz -> logs/macro.npz

One example per decision, same `X`. `A` is an index into `actions`
(`macro.VOCAB`), and `mask` marks what was legal at that moment. A
click-to-act body gives its recorded clicks. A keyboard body gives decisions
read back out of its grabs, marked `inferred`: a pick-up is `PICK:t`, and a
put-down on a station is `GOTO:<station>` then `PLACE`. So keyboard rounds
already on disk become decision-level data too. Their timing is approximate:
a keyboard log can't say when the player decided.

With queueing, a decision has two times. `--decision-time click` (the
default) dates each action by its click, with the mask judged as it was
offered then, after the queue ahead of it. That's when the person decided,
and it includes clicks later removed or replaced. `--decision-time start`
dates only the actions that actually ran, by when each began: what an agent
choosing one step at a time would face.

Each macro example also has `via` (panel, map, bot or inferred; empty with
`--decision-time start`) and `click`: rows with the same click number, within
an episode and player, came from one click, which is how a map click's
GO TO + PLACE stays recognisable as a single decision.

A learned policy builds its input with `dataset.featurize(obs, state, me)`
inside `act()`, the same function the dataset used.

## Test without Godot

    python -m bridge.tests.selftest             # rules through the observation interface
    python -m bridge.tests.fake_godot --spawn   # same, over a real socket
    python -m bridge.tests.executor_test        # click-to-act: executor + Planner on a stand-in body
    python -m bridge.tests.netgame_test         # networked game: seats, ready-up, clicks, views
    python -m bridge.tests.recipes_test         # every recipe on the Instructions screen, through the rules

## Files

Everything you run to play or to use the logs sits directly in `bridge/`.

| | |
|---|---|
| `server.py` | TCP loop for one Godot window on this computer |
| `host.py`, `join.py` | games played from several computers; see [NETWORK.md](NETWORK.md) |
| `game.py` | one game: rules, bot policies, click-to-act executors, logging (used by `server.py` and `net/netgame.py`) |
| `engine.py` | rules driven by observations instead of cameras; `client_config()` |
| `recipes.py` | the Instructions screen's recipes and tips, sent in the handshake |
| `macro.py` | click-to-act actions: vocabulary, `legal()`, station spots, panel labels |
| `executor.py` | drives a body through one macro action (path around the table, steering, grab) |
| `bots.py` | policy interface and example bots, including the macro `Planner` |
| `logger.py` | per-round gzipped JSONL game logs |
| `replay.py` | re-runs a log through the engine and checks it matches |
| `dataset.py` | logs -> per-player training examples (motor or macro labels); `featurize()` for bots |

`llm/`, a language model as a cook:

| | |
|---|---|
| `prompt.py` | what the model reads, and the form of its answer |
| `tasks.py` | carries out its tasks and decides when to ask again; the same for every model |
| `models.py` | the Claude and OpenAI players: keys, connecting, requests |
| `__main__.py` | `python -m bridge.llm check` and `report` |

`net/`, connections:

| | |
|---|---|
| `protocol.py` | wire format, `LineReader` framing |
| `netgame.py` | one networked game: seats, ready-up, passing clicks and views around |
| `godot.py` | finds Godot and the Godot project, for the scripts that start it; imports the project once if Godot hasn't seen a script yet |

`tests/`, run by `python -m pytest` from the repo's top folder:

| | |
|---|---|
| `selftest.py` | scripted burger, no sockets |
| `recipes_test.py` | follows each Instructions-screen recipe through the real rules |
| `executor_test.py` | executor and `Planner` on a tank-drive stand-in, scored by the real engine |
| `netgame_test.py` | a networked game with stand-ins, or real Godot with `--godot` |
| `llm_test.py` | the language-model cook, against a stand-in API |
| `fake_godot.py` | stand-in client speaking the real protocol |

## The interface

Everything the rules need, per tick:

- `tags`: `[[tag_id, x, y], ...]` in `config.py`'s full-frame pixel coords
- `players`: `{zone_key: bool}` — missing zones fail open, as the live game does
- `now`: game seconds. **Godot owns the clock** (via `rules/station.py`'s `clock=`
  hook), so pausing Godot pauses the rules and faster-than-realtime works.

## What does not transfer from the live game's settings

`config_cameras.PLAYER_ZONES` rects live in each gated station's *own camera frame*, not table
space, so Godot can't use them. `bridge_map.gd` derives presence from proximity
to the station rect instead (`PRESENCE_REACH`), assigning each body to the nearest
gated station only -- the gated rects sit side by side, so any reachable padding
would otherwise overlap them and let one body attend all three.

`config_cameras.DELIVERY_REGION` has the same problem -- it is a crop in the *delivery*
camera's frame, not table space. So the board's real size lives in
`FINAL_STATION_CM` (2.5ft x 1ft, five sections of two blocks) and
`FINAL_STATION_TABLE_RECT` derives its place in table space from that: stood on
its long edge off the table's left edge, alongside the Cooking station, as the
live game's UI lays it out. The bridge engine and Godot use the derived rect;
the live game still uses the crop.

Bodies are sized off the Cooking station (`BODY_FRACTION`, a third of its short
side) and `WALK_MARGIN` (`bridge_arena.gd`) sets the lane around the table. Both grow the arena past
the window, so `bridge_map.gd` zooms the camera to fit and undoes that zoom on
the HUD.

The four station rects exactly tile `TABLE_REGION`, and each one touches a
different outer edge (Cooking left, Slicing top, Assembling bottom, Plating
right), so a solid table with bodies walking around it reaches everything.

Item art is the live game's own PNGs. `config_looks.ASSET_MAP` names files under
`GameFramework/assets/`, outside `res://`, so importing them into the Godot
project would mean a second copy that drifts. Instead `client_config()` sends
`assets_dir` as an absolute path and `bridge_item.gd` loads each file at
runtime, cached per path. A state with no entry in `ASSET_MAP` falls back to the
colour-coded rect.

Under each item is the live game's scan bar -- same colours as
`QProgressBar#ScanBar` in `ui/style.py`, and a burn drains it instead of filling
it.
