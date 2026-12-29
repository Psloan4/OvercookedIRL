extends Node2D

## Builds the whole scene from the engine's config handshake, then streams
## observations to it every physics frame and applies what comes back.
##
## Nothing here is hand-placed: the table, station rects, colours and the tag
## pool all come from config.py, so editing config.py moves the Godot world.
##
## Godot world units == config.py's full-frame pixel coords (identity), so a
## station rect is used verbatim. Change WORLD_SCALE to rescale.
##
## The same scene runs three ways (GameFramework/bridge/NETWORK.md):
##   local       the whole game in this window, against bridge.server
##   -- --sim    a networked game's simulation: moves the bodies and runs the
##               clock, usually with no window; rounds start when the server
##               says every player is ready
##   -- --join   a player's window in a networked game: draws what the sim
##               reports, shows this player's click panel and sends the clicks.
##               Also --host=IP --port=N, and optionally --name=ID.

const WORLD_SCALE := 1.0
const ORIGIN := Vector2(130, 30)

# Walking room around the table, and the wall thickness that pens it in.
const WALK_MARGIN := 180.0
const WALL := 14.0
const WALL_COLOR := Color(0.16, 0.18, 0.22)

# Body size: a third of the Cooking station's short side, then tripled in area.
const BODY_FRACTION := 1.0 / 3.0
const BODY_AREA_SCALE := 3.0
const FALLBACK_RADIUS := 16.0

# How close a body must be to a gated station's rect to attend it. A body
# attends at most ONE station -- the nearest -- because the gated rects sit
# side by side and any padding large enough to be reachable overlaps them.
# PLAYER_ZONES can't be reused: those rects live in each station's own camera
# frame, not table space.
const PRESENCE_REACH := 70.0

# Board section names sit outside its left edge, this wide.
const SECTION_LABEL_W := 80.0
# Hover highlight: cyan, the same as an item's halo, and no station's colour.
const HIGHLIGHT := Color("#22d3ee")

# Title bar and borders aren't part of the client size, so leave room for
# them when sizing the window to the arena.
const WINDOW_CHROME := 80.0

enum Round { IDLE, RUNNING, ENDED }
enum Mode { LOCAL, SIM, VIEW }

const SEAT_COLOR := {"p1": "blue", "p2": "orange"}

@export var client: BridgeClient

var _items_root: Node2D
var _players: Array[BridgePlayer] = []
var _gated: Dictionary = {}              # zone key -> Rect2 (world coords)
var _stage_colors: Dictionary = {}
var _home: Dictionary = {}               # node -> start position
var _play := Rect2()
var _view_size := Vector2.ZERO
var _now := 0.0
var _game_seconds := 150.0
var _round: int = Round.IDLE
var _built := false
var _sized := false
var _final_score := 0
# `godot ... -- --autostart` starts the first round as soon as the server is
# up, with no Enter -- for headless runs and bot-only data collection.
var _autostart := "--autostart" in OS.get_cmdline_user_args()
var _mode: int = Mode.LOCAL
# Player windows only: which body is ours, and what the game is waiting for.
var _seat := ""
var _lobby_text := "Connecting to the game..."
# The sim belongs to its game server: with no server for this long it quits,
# so a server that was killed outright doesn't leave it running.
const SIM_ORPHAN_SECONDS := 15.0
var _orphaned := 0.0

var _hud: BridgeHud
# The INSTRUCTIONS button's recipe screen; none in a simulation.
var _instructions: BridgeInstructions = null
var _banner: Label
# Click-to-act (server --pN-control actions): the panel, and clicks waiting to
# ride on the next observe.
var _panel: BridgeActionsPanel = null
var _choices: Dictionary = {}
# stype -> outline Panel over that station, lit while its GO TO is hovered.
var _station_hl: Dictionary = {}
# stype -> Rect2 in world space, for clicks on the map.
var _station_rects: Dictionary = {}
# The queued plan as numbers on the map (bridge_markers.gd), and what the
# pointer is over there: "item:2", "station:2a" or "".
var _markers: BridgeMarkers = null
var _map_target := ""
# The last notice shown, so each one flashes its item once.
var _notice_at := -1.0


func _ready() -> void:
	if client == null:
		client = BridgeClient.new()
		add_child(client)
	client.config_received.connect(_on_config)
	client.state_received.connect(_on_state)
	client.message_received.connect(_on_message)
	client.link_changed.connect(_on_link)
	_read_mode()

	_items_root = Node2D.new()
	_items_root.name = "Items"

	_hud = BridgeHud.new()

	_banner = Label.new()
	_banner.add_theme_font_size_override("font_size", 26)
	_banner.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	_banner.visible = false


func _to_world(x: float, y: float) -> Vector2:
	return ORIGIN + Vector2(x, y) * WORLD_SCALE


# --sim / --join on the command line; neither is the local game. The hello is
# how a networked game's server tells the two apart.
func _read_mode() -> void:
	var args := OS.get_cmdline_user_args()
	if "--sim" in args:
		_mode = Mode.SIM
		client.hello = {"type": "hello", "role": "sim"}
		# No window to pace the frames, so cap them rather than spin a core.
		Engine.max_fps = 60
	elif "--join" in args:
		_mode = Mode.VIEW
		client.hello = {"type": "hello", "role": "player"}
		for arg in args:
			if arg.begins_with("--name="):
				client.hello["name"] = arg.get_slice("=", 1)


# ---------------- build ----------------

func _on_config(config: Dictionary) -> void:
	if _built:
		return
	_built = true
	_stage_colors = config.get("stage_colors", {})
	if _mode == Mode.VIEW:
		_seat = str(config.get("seat", ""))
		# Ask for the same seat back if the link drops and reconnects.
		client.hello["seat"] = _seat
		get_window().title = "OvercookedIRL - %s - you are %s (%s)" % [
			str(config.get("game", "")), _seat.to_upper(),
			SEAT_COLOR.get(_seat, "")]
	_game_seconds = float(config.get("game_seconds", 150.0))

	var t: Array = config.get("table_region", [7, 110, 604, 322])
	var table := Rect2(_to_world(float(t[0]), float(t[1])),
		Vector2(float(t[2]), float(t[3])) * WORLD_SCALE)

	_add_table(table)
	var body_radius := FALLBACK_RADIUS
	for s in config.get("stations", []):
		_add_region(s["x"], s["y"], s["w"], s["h"], s["color"],
			"%s %s" % [s["stype"], s["name"]], str(s["stype"]))
		var zone = s.get("player_zone")
		if zone != null:
			_gated[zone] = Rect2(_to_world(s["x"], s["y"]),
				Vector2(s["w"], s["h"]) * WORLD_SCALE)
		if str(s["name"]) == "Cooking":
			var short_side: float = min(float(s["w"]), float(s["h"]))
			var third: float = short_side * WORLD_SCALE * BODY_FRACTION
			body_radius = third * 0.5 * sqrt(BODY_AREA_SCALE)
	# Same formula, computed by the server so its executor plans for exactly
	# this body. An older server doesn't send it.
	if config.has("body_radius"):
		body_radius = float(config["body_radius"]) * WORLD_SCALE

	# The delivery board is a real object, so config.py hands it over already
	# sized and placed in table space -- not the camera crop the live game uses.
	var f: Dictionary = config.get("final_station", {})
	var board := Rect2()
	var sections: Array = []
	if not f.is_empty():
		board = Rect2(_to_world(f["x"], f["y"]),
			Vector2(f["w"], f["h"]) * WORLD_SCALE)
		sections = f.get("sections", [])
		_add_board(board, str(f["color"]), sections)

	var play := table.grow(WALK_MARGIN)
	if board.size.x > 0.0:
		play = play.merge(board.grow(WALK_MARGIN))
	_add_walls(play)

	# Blocks rest in their type's section on the board, two side by side per
	# section, and return there when delivered or binned.
	var tags: Array = config.get("food_tags", [])
	var types: Dictionary = config.get("tag_types", {})
	# The live game's art, by item type, loaded from its own folder.
	var assets: Dictionary = config.get("assets", {})
	var assets_dir := _local_assets(str(config.get("assets_dir", "")))
	_hud.set_icons(config.get("order_icons", {}), assets_dir)
	add_child(_items_root)
	var slots: Dictionary = {}
	var rows: int = max(sections.size(), 1)
	var sec_h: float = board.size.y / float(rows)
	for i in tags.size():
		var tag := int(tags[i])
		var kind := str(types.get(str(tag), "?"))
		var it := BridgeItem.new()
		it.setup(tag, kind, assets.get(kind, {}), assets_dir)
		if sec_h > 0.0:
			var row: int = sections.find(kind)
			if row < 0:
				row = i % rows
			var slot: int = int(slots.get(kind, 0))
			slots[kind] = slot + 1
			it.position = board.position + Vector2(
				board.size.x * (0.30 + 0.40 * float(slot)),
				sec_h * (float(row) + 0.5))
		else:
			it.position = Vector2(
				table.position.x + 30.0 + float(i % 9) * 46.0,
				table.end.y + 28.0 + floor(float(i) / 9.0) * 44.0)
		_items_root.add_child(it)
		_home[it] = it.position

	# Bodies start in the lanes above and below the table -- the board now owns
	# the left lane, so spawning there would drop them on top of it.
	# The server names which bodies play (`--players 1` is p1 alone); a server
	# that doesn't say gets both.
	var who: Array = config.get("players", ["p1", "p2"])
	if "p1" in who:
		_players.append(_spawn_player("p1",
			Vector2(table.position.x + table.size.x * 0.25,
				table.position.y - WALK_MARGIN * 0.5),
			Color(0.2, 0.6, 1.0), body_radius))
	if "p2" in who:
		_players.append(_spawn_player("p2",
			Vector2(table.position.x + table.size.x * 0.75,
				table.end.y + WALK_MARGIN * 0.5),
			Color(1.0, 0.45, 0.2), body_radius))
	var bots: Array = config.get("bots", [])
	for p in _players:
		p.bot = p.player_name in bots
	# Bodies can overlap; a player's own is drawn over the other.
	for p in _players:
		if p.player_name == _seat:
			move_child(p, _players[-1].get_index())

	add_child(_hud)
	add_child(_banner)
	# How to make each order (bridge/recipes.py), behind a button in the top
	# bar. A simulation has nobody to read it.
	var how: Dictionary = config.get("instructions", {})
	if _mode != Mode.SIM and not how.is_empty():
		_instructions = BridgeInstructions.new()
		_instructions.setup(how, assets_dir)
		add_child(_instructions)
		_hud.add_tool(_instructions.make_button())
	var control: Dictionary = config.get("control", {})
	for body_name in control:
		if str(control[body_name]) == "actions" and _panel == null:
			_panel = BridgeActionsPanel.new()
			_panel.player = str(body_name)
			_panel.chosen.connect(_on_chosen)
			_panel.hovered.connect(_on_hovered)
			add_child(_panel)
			# Over items and bodies, so the numbers are never hidden.
			_markers = BridgeMarkers.new()
			_markers.z_index = 10
			add_child(_markers)
	_play = play
	_fit_window()
	_fit_view()

	_enter_idle()
	print("bridge: built table %s, %d stations, %d items" % [
		str(table), config.get("stations", []).size(), tags.size()])


# Scale the arena to whatever the window is now -- in or out -- below the HUD
# bar, and undo that zoom on the banner so text keeps its authored size. Re-run
# on every resize.
# Wrap the window around the arena, once, so the walls meet its edges and the
# HUD bar sits straight on top of them -- no dead space on any side. _fit_view
# then finds the same zoom with nothing left over to letterbox.
func _fit_window() -> void:
	if _sized or _play.size.x <= 0.0:
		return
	_sized = true
	if DisplayServer.get_name() == "headless":
		return
	var frame := _play.grow(WALL)
	# The project stretches by canvas_items, so the base viewport -- not the
	# window -- is what the arena is laid out against. Match it to the arena
	# and there is nothing left over to letterbox.
	var base := Vector2i(int(round(frame.size.x + _panel_width())),
		int(round(frame.size.y + BridgeHud.HEIGHT)))
	get_window().content_scale_size = base

	var usable := Vector2(DisplayServer.screen_get_usable_rect().size)
	var fit := minf(1.0, minf(usable.x / float(base.x),
		(usable.y - WINDOW_CHROME) / float(base.y)))
	DisplayServer.window_set_size(Vector2i(Vector2(base) * fit))
	print("bridge: viewport %v, window %v" % [base, Vector2(base) * fit])


func _fit_view() -> void:
	if _play.size.x <= 0.0:
		return
	var frame := _play.grow(WALL)
	var view := get_viewport_rect().size
	var room := view - Vector2(_panel_width(), BridgeHud.HEIGHT)
	if room.x <= 0.0 or room.y <= 0.0:
		return
	_view_size = view
	var fit: float = min(room.x / frame.size.x, room.y / frame.size.y)
	print("bridge: fit view=%v frame=%v play=%v zoom=%.3f" % [
		view, frame.size, _play.size, fit])

	var cam := get_node_or_null("Camera2D") as Camera2D
	if cam == null:
		push_warning("bridge: no Camera2D -- view not framed")
		return
	# Shift up by half the bar so the arena centres in the room below it, and
	# right by half the actions panel so it centres in the room beside that.
	cam.position = _play.get_center() + Vector2(_panel_width() * 0.5 / fit,
		-BridgeHud.HEIGHT * 0.5 / fit)
	cam.zoom = Vector2.ONE * fit
	# Full width, so the arena flows straight into the bar with no gap.
	_hud.set_span(0.0, view.x)
	if _panel != null:
		_panel.set_frame(view, BridgeHud.HEIGHT)
	print("bridge: camera current=%s zoom=%v pos=%v" % [
		str(cam.is_current()), cam.zoom, cam.position])

	_banner.size = Vector2(_play.size.x * fit, 40)
	_banner.position = Vector2(_play.position.x, _play.get_center().y - 20.0 / fit)
	_banner.scale = Vector2.ONE / fit


func _add_table(rect: Rect2) -> void:
	var body := StaticBody2D.new()
	body.name = "Table"
	body.position = rect.get_center()
	add_child(body)

	var shape := CollisionShape2D.new()
	var box := RectangleShape2D.new()
	box.size = rect.size
	shape.shape = box
	body.add_child(shape)

	var surface := ColorRect.new()
	surface.size = rect.size
	surface.position = -rect.size * 0.5
	surface.color = Color(0.05, 0.07, 0.10)
	surface.mouse_filter = Control.MOUSE_FILTER_IGNORE
	body.add_child(surface)


func _add_walls(play: Rect2) -> void:
	var body := StaticBody2D.new()
	body.name = "Walls"
	add_child(body)
	var spans: Array[Rect2] = [
		Rect2(play.position.x - WALL, play.position.y - WALL,
			play.size.x + WALL * 2.0, WALL),
		Rect2(play.position.x - WALL, play.end.y,
			play.size.x + WALL * 2.0, WALL),
		Rect2(play.position.x - WALL, play.position.y, WALL, play.size.y),
		Rect2(play.end.x, play.position.y, WALL, play.size.y),
	]
	for r in spans:
		var shape := CollisionShape2D.new()
		var box := RectangleShape2D.new()
		box.size = r.size
		shape.shape = box
		shape.position = r.get_center()
		body.add_child(shape)

		var face := ColorRect.new()
		face.position = r.position
		face.size = r.size
		face.color = WALL_COLOR
		face.mouse_filter = Control.MOUSE_FILTER_IGNORE
		body.add_child(face)


func _spawn_player(prefix: String, at: Vector2, tint: Color,
		body_radius: float) -> BridgePlayer:
	var p := BridgePlayer.new()
	add_child(p)
	p.setup(prefix, at, tint, _items_root, body_radius)
	_home[p] = at
	return p


func _add_region(x: float, y: float, w: float, h: float,
		color_hex: String, label_text: String, stype: String = "") -> void:
	var holder := Node2D.new()
	holder.position = _to_world(x, y)
	add_child(holder)

	var rect := ColorRect.new()
	rect.size = Vector2(w, h) * WORLD_SCALE
	var c := Color(color_hex)
	c.a = 0.30
	rect.color = c
	rect.mouse_filter = Control.MOUSE_FILTER_IGNORE
	holder.add_child(rect)

	var label := Label.new()
	label.position = Vector2(6, 4)
	label.text = label_text
	label.add_theme_font_size_override("font_size", 13)
	label.mouse_filter = Control.MOUSE_FILTER_IGNORE
	holder.add_child(label)

	if not stype.is_empty():
		_station_hl[stype] = _add_highlight(holder, rect.size)
		_station_rects[stype] = Rect2(holder.position, rect.size)


func _add_board(rect: Rect2, color_hex: String, sections: Array) -> void:
	var holder := Node2D.new()
	holder.position = rect.position
	add_child(holder)

	var base := ColorRect.new()
	base.size = rect.size
	var c := Color(color_hex)
	c.a = 0.30
	base.color = c
	base.mouse_filter = Control.MOUSE_FILTER_IGNORE
	holder.add_child(base)

	# The board is narrow and tall, so the title sits above it.
	var title := Label.new()
	title.position = Vector2(0, -24)
	title.text = "4 Delivery"
	title.add_theme_font_size_override("font_size", 13)
	title.mouse_filter = Control.MOUSE_FILTER_IGNORE
	holder.add_child(title)
	_station_hl["4"] = _add_highlight(holder, rect.size)
	_station_rects["4"] = rect

	var n := sections.size()
	if n == 0:
		return
	var sec_h := rect.size.y / float(n)
	for i in n:
		if i > 0:
			var divider := ColorRect.new()
			divider.size = Vector2(rect.size.x, 2.0)
			divider.position = Vector2(0.0, sec_h * float(i) - 1.0)
			divider.color = Color(1.0, 1.0, 1.0, 0.35)
			divider.mouse_filter = Control.MOUSE_FILTER_IGNORE
			holder.add_child(divider)
		# Outside the board's left edge, level with its section: inside, the
		# names sat on top of the resting blocks.
		var section_name := Label.new()
		section_name.text = str(sections[i])
		section_name.size = Vector2(SECTION_LABEL_W, 0.0)
		section_name.position = Vector2(-SECTION_LABEL_W - 8.0,
			sec_h * (float(i) + 0.5) - 9.0)
		section_name.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
		section_name.add_theme_font_size_override("font_size", 13)
		section_name.mouse_filter = Control.MOUSE_FILTER_IGNORE
		holder.add_child(section_name)


# An outline over a station, shown while its GO TO button is hovered.
func _add_highlight(holder: Node2D, size: Vector2) -> Panel:
	var hl := Panel.new()
	hl.size = size
	var sb := StyleBoxFlat.new()
	sb.bg_color = Color(HIGHLIGHT, 0.12)
	sb.border_color = HIGHLIGHT
	sb.set_border_width_all(5)
	hl.add_theme_stylebox_override("panel", sb)
	hl.mouse_filter = Control.MOUSE_FILTER_IGNORE
	hl.visible = false
	holder.add_child(hl)
	return hl


# The panel's pointer is over a button: light up what it refers to -- the
# item for PICK UP, the station for GO TO, the held item for PLACE.
func _on_hovered(player: String, action_id: String) -> void:
	for hl in _station_hl.values():
		(hl as Panel).visible = false
	for child in _items_root.get_children():
		var it := child as BridgeItem
		if it != null:
			it.set_highlight(false)
	var verb := action_id.get_slice(":", 0)
	var arg := action_id.get_slice(":", 1)
	var tag := -1
	if verb == "GOTO" and _station_hl.has(arg):
		(_station_hl[arg] as Panel).visible = true
	elif verb == "PICK":
		tag = int(arg)
	elif verb == "PLACE":
		for p in _players:
			if p.player_name == player and p.carrying != null:
				tag = p.carrying.tag
	if tag < 0:
		return
	for child in _items_root.get_children():
		var it := child as BridgeItem
		if it != null and it.tag == tag:
			it.set_highlight(true)

# ---------------- round lifecycle ----------------

func _enter_idle() -> void:
	_round = Round.IDLE
	_now = 0.0
	_set_players_active(false)
	match _mode:
		Mode.LOCAL:
			_banner.text = "Press Enter to start" + _recipes_hint()
		Mode.SIM:
			_banner.text = "Simulation: waiting for the players"
		Mode.VIEW:
			_banner.text = _seat_line() + _lobby_text + _recipes_hint()
	_banner.visible = true
	_hud.set_points(0)
	_hud.set_time_left(_game_seconds)
	_hud.set_orders([])


func _begin_round() -> void:
	for node in _home:
		(node as Node2D).position = _home[node]
	for p in _players:
		p.release()
		p.clear_command()
		p.rotation = 0.0
	_now = 0.0
	_final_score = 0
	_choices.clear()
	client.reset_round()
	if _instructions != null:
		_instructions.close()
	_banner.visible = false
	_set_players_active(true)
	_round = Round.RUNNING
	print("bridge: round started")


func _end_round() -> void:
	_round = Round.ENDED
	_set_players_active(false)
	_hud.set_time_left(0.0)
	_banner.text = "Time! Final score %d\nPress Enter to play again" % _final_score
	_banner.visible = true
	print("bridge: round over, score %d" % _final_score)
	# The players' windows hear about it from the server.
	if _mode == Mode.SIM:
		_banner.text = "Time! Final score %d" % _final_score
		client.send({"type": "round", "state": "over", "score": _final_score})


func _set_players_active(on: bool) -> void:
	for p in _players:
		p.active = on


# ---------------- tick ----------------

# ---------------- clicks on the map ----------------

# What is under a point in world space: a loose item first (items sit on the
# stations), then a station or the board. Items being carried are skipped,
# so a click over your own held item lands on the station beneath it.
func _target_at(world: Vector2) -> String:
	var best: BridgeItem = null
	var best_d := BridgeItem.SIZE.x * 0.6
	for child in _items_root.get_children():
		var it := child as BridgeItem
		if it == null or it.held_by != null:
			continue
		var d := it.global_position.distance_to(world)
		if d < best_d:
			best_d = d
			best = it
	if best != null:
		return "item:%d" % best.tag
	for stype in _station_rects:
		if (_station_rects[stype] as Rect2).has_point(world):
			return "station:%s" % stype
	return ""


# A pointer event's position (viewport pixels) in world space, through the
# camera's zoom and offset.
func _screen_to_world(screen: Vector2) -> Vector2:
	return get_canvas_transform().affine_inverse() * screen


func _over_panel(screen: Vector2) -> bool:
	return screen.x >= get_viewport_rect().size.x - _panel_width() 		or screen.y <= BridgeHud.HEIGHT


# Hover: every pointer move, even over the panel (_input sees it before the
# GUI does), so leaving the arena clears the map's highlight.
func _input(event: InputEvent) -> void:
	if _panel == null or not (event is InputEventMouseMotion):
		return
	var t := ""
	var at: Vector2 = (event as InputEventMouseMotion).position
	if _round == Round.RUNNING and not _over_panel(at):
		t = _target_at(_screen_to_world(at))
	if t == _map_target:
		return
	_map_target = t
	var id := ""
	if t.begins_with("item:"):
		id = "PICK:" + t.get_slice(":", 1)
	elif t.begins_with("station:"):
		id = "GOTO:" + t.get_slice(":", 1)
	_on_hovered(_panel.player, id)
	_panel.mark(id)


# Click: the same queue op a panel button makes, naming what was clicked;
# the server decides what it means (macro.resolve). Shift = do it now.
func _unhandled_input(event: InputEvent) -> void:
	if _panel == null or _round != Round.RUNNING:
		return
	var mb := event as InputEventMouseButton
	if mb == null or not mb.pressed or mb.button_index != MOUSE_BUTTON_LEFT:
		return
	if _over_panel(mb.position):
		return
	var t := _target_at(_screen_to_world(mb.position))
	if t.is_empty():
		return
	_on_chosen(_panel.player, {"op": "now" if mb.shift_pressed else "add",
		"target": t, "via": "map"})
	get_viewport().set_input_as_handled()


# A click that did nothing: the panel says why; an item that was clicked
# blinks red, once per notice.
func _show_notice(notice: Dictionary) -> void:
	if notice.is_empty():
		return
	var at := float(notice.get("at", -1.0))
	if at == _notice_at:
		return
	_notice_at = at
	var target := str(notice.get("target", ""))
	if not target.begins_with("item:"):
		return
	var tag := int(target.get_slice(":", 1))
	for child in _items_root.get_children():
		var it := child as BridgeItem
		if it != null and it.tag == tag:
			it.flash()


func _physics_process(delta: float) -> void:
	if _mode == Mode.SIM:
		_orphaned = 0.0 if client.connected else _orphaned + delta
		if _orphaned > SIM_ORPHAN_SECONDS:
			print("bridge: no game server for %ds, quitting" % SIM_ORPHAN_SECONDS)
			get_tree().quit()
			return
	if not _built:
		return
	# The window is usually still settling when the config lands, so refit off
	# the size actually in force rather than trusting one early reading.
	if get_viewport_rect().size != _view_size:
		_fit_view()
	if not client.connected:
		return

	# A player window simulates nothing: the sim reports where everything
	# is (_apply_view). Enter tells the server this player is ready.
	if _mode == Mode.VIEW:
		if _round != Round.RUNNING and Input.is_action_just_pressed("ui_accept"):
			client.send({"type": "ready"})
		return

	if _round != Round.RUNNING:
		# The sim waits for the server's "start" instead (_on_message).
		if _mode == Mode.LOCAL and (Input.is_action_just_pressed("ui_accept")
				or (_autostart and _round == Round.IDLE)):
			_begin_round()
		return

	_now += delta
	if _now >= _game_seconds:
		_end_round()
		return

	var tags: Array = []
	for child in _items_root.get_children():
		var it := child as BridgeItem
		if it == null:
			continue
		var p := (it.global_position - ORIGIN) / WORLD_SCALE
		tags.append([it.tag, p.x, p.y])

	# Nearest gated station within reach, one per body.
	var players: Dictionary = {}
	var bodies: Dictionary = {}
	var inputs: Dictionary = {}
	for zone in _gated:
		players[zone] = false
	for p in _players:
		var best := ""
		var best_d := PRESENCE_REACH
		for zone in _gated:
			var d := _dist_to_rect(p.global_position, _gated[zone])
			if d < best_d:
				best_d = d
				best = zone
		if best != "":
			players[best] = true

		# For the game log: pose before this frame's move, beside the input
		# the body is about to act on.
		var at := (p.global_position - ORIGIN) / WORLD_SCALE
		bodies[p.player_name] = {
			"x": at.x, "y": at.y, "rot": p.rotation,
			"carrying": p.carrying.tag if p.carrying != null else null,
			"zone": best if best != "" else null,
		}
		inputs[p.player_name] = p.read_input()

	client.observe(_now, tags, players, bodies, inputs, _choices)
	_choices = {}


func _on_state(state: Dictionary) -> void:
	var items: Dictionary = state.get("items", {})
	var scans: Dictionary = state.get("scans", {})
	var burning: Dictionary = state.get("burning", {})
	var combining: Dictionary = state.get("combining", {})
	var delivery: Dictionary = state.get("delivery_scans", {})
	var ready: Array = state.get("combine_ready", [])
	if _mode == Mode.VIEW:
		_apply_view(state.get("view", {}))

	var panels: Dictionary = state.get("panel", {})
	if _panel != null and panels.has(_panel.player):
		var mine: Dictionary = panels[_panel.player]
		_panel.show_panel(mine)
		if _markers != null:
			_markers.set_marks(mine.get("markers", []), _to_world)
		_show_notice(mine.get("notice", {}))

	var commands: Dictionary = state.get("commands", {})
	for p in _players:
		if p.bot and commands.has(p.player_name):
			p.command(commands[p.player_name])

	for child in _items_root.get_children():
		var it := child as BridgeItem
		if it == null:
			continue
		var key := str(it.tag)
		if not items.has(key):
			continue
		var new_state := str(items[key]["state"])
		it.apply(new_state, _tint_for(new_state))
		# Ring = the station this item goes to next, or a green pulse once it
		# is ready to combine.
		it.set_ring(_ring_for(new_state), ready.has(key))
		# A station scan, or the hold over the delivery board -- the bar
		# carries progress now, so the stage colour stays true.
		if scans.has(key):
			it.set_progress(float(scans[key]), true,
				bool(burning.get(key, false)),
				bool(combining.get(key, false)))
		elif delivery.has(key):
			it.set_progress(float(delivery[key]), true)
		else:
			it.set_progress(0.0, false)

	_final_score = int(state.get("points", 0))
	if _round != Round.RUNNING:
		return
	_hud.set_points(_final_score)
	_hud.set_time_left(_game_seconds - _now)
	_hud.set_orders(state.get("orders", []))


func _panel_width() -> float:
	return BridgeActionsPanel.WIDTH if _panel != null else 0.0


# A click in the panel: a queue op (add / now / remove). Held, in click order,
# for the next observe, and only while a round runs -- a click between rounds
# would otherwise start the next one moving.
func _on_chosen(player: String, op: Dictionary) -> void:
	if _round != Round.RUNNING:
		return
	# A player window sends each click straight away; the server holds it
	# for the sim's next tick.
	if _mode == Mode.VIEW:
		client.send({"type": "choices", "ops": [op]})
		return
	if not _choices.has(player):
		_choices[player] = []
	(_choices[player] as Array).append(op)


func _dist_to_rect(p: Vector2, r: Rect2) -> float:
	var cx: float = clamp(p.x, r.position.x, r.end.x)
	var cy: float = clamp(p.y, r.position.y, r.end.y)
	return p.distance_to(Vector2(cx, cy))


# The raw STAGE_COLORS entry, keeping the "green_yellow" sentinel intact --
# the ring draws that as a split, where the flat tint can't.
func _ring_for(state_name: String) -> String:
	return str(_stage_colors.get(state_name, ""))


func _tint_for(state_name: String) -> Color:
	if _stage_colors.has(state_name):
		var v = _stage_colors[state_name]
		# STAGE_COLORS has one non-hex entry ("green_yellow").
		if typeof(v) == TYPE_STRING and str(v).begins_with("#"):
			return Color(str(v))
		return Color.YELLOW_GREEN
	return Color(0.75, 0.75, 0.75)


# ---------------- networked game ----------------

# The server's "start" (to the sim) and "lobby" (to player windows): what
# the game is waiting for, and whether a round is on.
func _on_message(msg: Dictionary) -> void:
	match str(msg.get("type", "")):
		"start":
			if _mode == Mode.SIM and _built and _round != Round.RUNNING:
				_begin_round()
		"lobby":
			if _mode == Mode.VIEW:
				_on_lobby(msg)
		"error":
			if _mode == Mode.VIEW:
				_lobby_text = str(msg.get("message", ""))
				_banner.text = _lobby_text
				_banner.visible = true


func _on_lobby(msg: Dictionary) -> void:
	_lobby_text = str(msg.get("text", ""))
	var r := str(msg.get("round", "idle"))
	if r == "running":
		if _round != Round.RUNNING:
			_round = Round.RUNNING
			_banner.visible = false
			if _instructions != null:
				_instructions.close()
		return
	if r == "over":
		_round = Round.ENDED
		_hud.set_points(int(msg.get("score", 0)))
		_hud.set_time_left(0.0)
	else:
		_round = Round.IDLE
		# --autostart: ready for the first round without Enter, as the local
		# game starts without it -- for tests and bot-only data collection.
		if _autostart:
			client.send({"type": "ready"})
	_banner.text = _seat_line() + _lobby_text + _recipes_hint()
	_banner.visible = true


# Link up or down. A sim that loses the server mid-round stops the round:
# the server has forgotten it, and will send "start" again.
func _on_link(up: bool) -> void:
	if up or not _built:
		return
	if _mode == Mode.SIM:
		_enter_idle()
	elif _mode == Mode.VIEW:
		_round = Round.IDLE
		_lobby_text = "Lost the connection to the game. Reconnecting..."
		_banner.text = _lobby_text
		_banner.visible = true


# Put every body and item where the sim says it is. Positions arrive in
# config.py's coordinates, the same ones the sim sends the rules.
func _apply_view(view: Dictionary) -> void:
	if view.is_empty():
		return
	_now = float(view.get("now", _now))
	var at := {}
	for t in view.get("tags", []):
		at[int(t[0])] = _to_world(float(t[1]), float(t[2]))
	var bodies: Dictionary = view.get("bodies", {})
	var holder := {}
	for p in _players:
		p.carrying = null
		var b: Dictionary = bodies.get(p.player_name, {})
		if b.is_empty():
			continue
		p.position = _to_world(float(b["x"]), float(b["y"]))
		p.rotation = float(b["rot"])
		if b.get("carrying") != null:
			holder[int(b["carrying"])] = p
	for child in _items_root.get_children():
		var it := child as BridgeItem
		if it == null:
			continue
		if at.has(it.tag):
			it.position = at[it.tag]
		it.held_by = holder.get(it.tag)
		if it.held_by != null:
			(it.held_by as BridgePlayer).carrying = it


# Points first-timers at the recipes, on the screen before a round.
func _recipes_hint() -> String:
	if _instructions == null:
		return ""
	return "
Not sure what to make? Click INSTRUCTIONS, top left"


func _seat_line() -> String:
	if _seat.is_empty():
		return ""
	return "You are %s (%s)\n" % [_seat.to_upper(), SEAT_COLOR.get(_seat, "")]


# assets_dir is a path on the server's computer. A lab computer has its own
# copy of the repo, so look beside this project when that path isn't here.
func _local_assets(dir: String) -> String:
	if dir.is_empty() or DirAccess.dir_exists_absolute(dir):
		return dir
	var here := ProjectSettings.globalize_path("res://") \
		.path_join("../../GameFramework/assets").simplify_path()
	return here if DirAccess.dir_exists_absolute(here) else dir
