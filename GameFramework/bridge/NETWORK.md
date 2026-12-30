# Playing from several computers

Two people, each at their own lab computer, play the same game by clicking
(click-to-act). One computer hosts the games; it can be your own, and it can
host several games at once.

```
                 host computer
        ┌───────────────────────────────┐
        │ game1:  rules server (Python) │◄──── lab PC A  (player window, P1)
        │         simulation (Godot,    │◄──── lab PC B  (player window, P2)
        │         no window)            │
        │ game2:  ...                   │◄──── lab PCs C and D
        └───────────────────────────────┘
```

- The **simulation** moves the bodies and runs the clock. It is the same Godot
  scene as the one-window game, run with no window.
- The **rules server** is the same rules, bots, executors and logging as
  `bridge.server`. It tells the simulation when to start a round, passes each
  player's clicks on, and sends each player what to draw.
- A **player window** draws the game and has that player's click panel. It
  simulates nothing, so both players see the same thing at the same time.

Both players click, so network lag only delays when an action starts, never
how a body steers. Keyboard play isn't offered over the network.

## 1. Host the games

On the host computer, from `GameFramework`:

    python -m bridge.host                 # one game, port 8777
    python -m bridge.host --games 3       # three games, ports 8777, 8778, 8779

It prints the command each lab computer runs, with this computer's address
filled in:

    2 game(s) running. On each lab computer, from GameFramework:
      game1:  python -m bridge.join --host 10.0.0.5 --port 8777
      game2:  python -m bridge.join --host 10.0.0.5 --port 8778

Ctrl+C stops every game. Leave the window open while people play.

The first time, Windows asks whether Python may accept connections. Allow it
on **private networks**, or the lab computers can't connect.

Anything else on the command line goes to every game:

    python -m bridge.host --games 2 --note "pilot day 1"
    python -m bridge.host --watch                         # see each simulation in a window
    python -m bridge.host --p2-bot bridge.bots:Planner    # one person plus a bot per game
    python -m bridge.host --p2-bot bridge.llm:ClaudePlayer   # one person plus a Claude model

## 2. Join from each lab computer

Each lab computer needs Godot 4.7 and a copy of this repo. From
`GameFramework`, run the command the host printed, plus a participant id if
you want one in the logs. The first time on a fresh copy it imports the Godot
project before opening the window, which takes a few seconds:

    python -m bridge.join --host 10.0.0.5 --port 8777 --name alice

The first player in a game is **P1 (blue)**, the second **P2 (orange)**. The
window's title and the banner say which you are. Your panel is on the right,
and you can also click items and stations on the map. It works the same as
the one-window click-to-act game (see README.md, "Click-to-act"). The
**INSTRUCTIONS** button at the top left shows how to make each order.

Without Python, run Godot directly:

    Godot_v4.7.2-stable_win64.exe --path Simulation/FetchOvercooked res://bridge/bridge_map.tscn -- --join --host=10.0.0.5 --port=8777 --name=alice

## 3. Play

A round starts when both players have joined and **both have pressed
Enter**. The banner says what the game is waiting for. When time is up both
windows show the score; press Enter again for the next round.

If someone closes their window or their connection drops, the round goes on
without them. Their body finishes whatever it was doing, then stands still.
Running the join command again puts them back in the same seat.

## Logs

Every round is logged to `GameFramework/logs/` as usual. The file name
includes the game (`20261203_141500_game1_seed123.jsonl.gz`), and the header
records the game's name and port and each participant's `--name`. Both
players are logged as `kind: human` with `control: actions` and
`remote: true`, so `bridge.dataset` treats their rounds like one-window
click-to-act rounds.

Each simulation's console output goes to `logs/godot/<game>.txt`.

## Running one game by hand

`bridge.host` just starts one `bridge.net.netgame` per port. To run a game
yourself:

    python -m bridge.net.netgame --port 8777 --game game1              # starts its own simulation
    python -m bridge.net.netgame --port 8777 --sim window              # with the simulation visible
    python -m bridge.net.netgame --port 8777 --sim none                # start Godot yourself with -- --sim

## Testing

    python -m bridge.tests.netgame_test             # stand-in simulation and players, no Godot
    python -m bridge.tests.netgame_test --godot     # the real simulation, no window

To try it alone on one computer, run `python -m bridge.host` and then
`python -m bridge.join` twice; both windows use `--host 127.0.0.1` by default.

## Troubleshooting

| what you see | likely cause |
|---|---|
| Player window says "Connecting to the game..." and stays there | Wrong address or port, the host isn't running, or Windows Firewall is blocking Python on the host |
| "Waiting for the game to start up..." | The simulation hasn't connected yet. It usually takes a couple of seconds; if not, see `logs/godot/<game>.txt` |
| "game1 is full" | Both seats are taken. Check the port: each game has its own |
| "Can't find Godot" | Pass `--godot C:\path\to\Godot.exe`, or set the `GODOT` environment variable |
| Items show as plain coloured squares | The player computer's repo copy is missing `GameFramework/assets` |

## Files

| | |
|---|---|
| `host.py` | starts several games, prints how to join |
| `net/netgame.py` | one networked game: seats, ready-up, passing clicks and views around |
| `join.py` | opens a player window |
| `game.py` | the rules, bots, executors and log for one game, shared with `server.py` |
| `net/godot.py` | where Godot and the Godot project are |
| `tests/netgame_test.py` | the test above |

In Godot, `bridge_map.gd` runs as the simulation with `-- --sim` and as a
player window with `-- --join`. `bridge_client.gd` sends a hello saying which
one it is and reconnects by itself if the link drops.

The server sends the simulation and the players these messages, on top of
those in `net/protocol.py`:

| from | message | meaning |
|---|---|---|
| sim, player | `{"type":"hello","role":"sim"}` / `{"type":"hello","role":"player","name":..,"seat":..}` | first message on connect; `seat` asks for a seat back after a reconnect |
| player | `{"type":"ready"}` | Enter pressed between rounds |
| player | `{"type":"choices","ops":[...]}` | clicks, as queue ops; the server adds them to the simulation's next tick |
| sim | `{"type":"round","state":"over","score":N}` | time ran out |
| server → sim | `{"type":"start"}` | everyone is ready; start a round |
| server → player | `{"type":"lobby","round":..,"text":..,"seats":..}` | what the game is waiting for |
| server → player | `{"type":"state", ..., "view":{now,tags,bodies}, "panel":{seat:..}}` | each tick: the state, where everything is, your panel |
