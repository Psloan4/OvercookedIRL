class_name BridgeClient
extends Node

## TCP link to the Python rules engine (GameFramework/bridge/server.py, or
## bridge/net/netgame.py for a networked game). Transport only -- it knows nothing
## about the game. If the link is down it keeps retrying, so Godot can start
## before the server does.

signal config_received(config: Dictionary)
signal state_received(state: Dictionary)
# Anything else the server sends: "lobby" and "start" in a networked game.
signal message_received(msg: Dictionary)
signal link_changed(up: bool)

const RETRY_SECONDS := 2.0

@export var host: String = "127.0.0.1"
@export var port: int = 8777
@export var autoconnect: bool = true

var connected := false
var config: Dictionary = {}
var state: Dictionary = {}
# Sent first on every connect, when set: a networked game needs to know
# whether this is the simulation or a player window (see bridge_map.gd).
var hello: Dictionary = {}

var _peer := StreamPeerTCP.new()
var _buf := ""
var _retry_in := 0.0


func _ready() -> void:
	# `godot ... -- --port=8790 --host=192.168.1.20` to reach a server that
	# isn't on this computer's default port.
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--port="):
			port = int(arg.get_slice("=", 1))
		elif arg.begins_with("--host="):
			host = arg.get_slice("=", 1)
	if autoconnect:
		open()


func open() -> void:
	_buf = ""
	# A peer left in STATUS_ERROR refuses to connect again until reset.
	_peer.disconnect_from_host()
	var err := _peer.connect_to_host(host, port)
	if err != OK:
		push_error("bridge: connect_to_host(%s:%d) failed -> %d" % [host, port, err])


func _process(dt: float) -> void:
	if not _pump_link(dt):
		return
	var avail := _peer.get_available_bytes()
	if avail <= 0:
		return
	var res: Array = _peer.get_data(avail)
	if res[0] != OK:
		return
	_buf += (res[1] as PackedByteArray).get_string_from_utf8()
	_drain()


func _pump_link(dt: float) -> bool:
	_peer.poll()
	var status := _peer.get_status()
	if status == StreamPeerTCP.STATUS_CONNECTED:
		if not connected:
			connected = true
			print("bridge: connected to %s:%d" % [host, port])
			if not hello.is_empty():
				send(hello)
			link_changed.emit(true)
		return true
	if status == StreamPeerTCP.STATUS_CONNECTING:
		return false
	# Down: never connected, refused, or the server went away. Try again.
	if connected:
		connected = false
		push_warning("bridge: link lost")
		link_changed.emit(false)
	if autoconnect:
		_retry_in -= dt
		if _retry_in <= 0.0:
			_retry_in = RETRY_SECONDS
			open()
	return false


# Messages are newline-delimited; TCP splits them anywhere, so buffer.
func _drain() -> void:
	while true:
		var nl := _buf.find("\n")
		if nl < 0:
			return
		var line := _buf.substr(0, nl)
		_buf = _buf.substr(nl + 1)
		if line.strip_edges().is_empty():
			continue
		var msg = JSON.parse_string(line)
		if typeof(msg) != TYPE_DICTIONARY:
			push_warning("bridge: unparseable frame")
			continue
		match msg.get("type", ""):
			"config":
				config = msg
				config_received.emit(msg)
			"state":
				state = msg
				state_received.emit(msg)
			"error":
				push_warning("bridge: %s" % msg.get("message", ""))
				message_received.emit(msg)
			_:
				message_received.emit(msg)


func send(msg: Dictionary) -> void:
	if connected:
		_peer.put_data((JSON.stringify(msg) + "\n").to_utf8_buffer())


# bodies/inputs are for the game log only; the rules ignore them. choices are
# panel clicks, {player: [queue op, ...]}, for the server's executor.Controller.
func observe(now: float, tags: Array, players: Dictionary,
		bodies: Dictionary = {}, inputs: Dictionary = {},
		choices: Dictionary = {}) -> void:
	var msg := {"type": "observe", "now": now, "tags": tags, "players": players,
		"bodies": bodies, "inputs": inputs}
	if not choices.is_empty():
		msg["choices"] = choices
	send(msg)


func reset_round() -> void:
	send({"type": "reset"})
