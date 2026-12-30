extends RefCounted

## What the mouse is over on the map, and lighting up the items and stations a
## button or a click refers to. bridge_map.gd turns clicks into actions.

const Arena := preload("res://bridge/bridge_arena.gd")

var _items_root: Node2D
var _arena: Arena
var _players: Array[BridgePlayer]        # the map's own list, filled in later
# The last notice shown, so each one flashes its item once.
var _notice_at := -1.0


func _init(items_root: Node2D, arena: Arena, players: Array[BridgePlayer]) -> void:
	_items_root = items_root
	_arena = arena
	_players = players


# What is under a point in world space: a loose item first (items sit on the
# stations), then a station or the board. Items being carried are skipped,
# so a click over your own held item lands on the station beneath it.
func target_at(world: Vector2) -> String:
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
	for stype in _arena.station_rects:
		if (_arena.station_rects[stype] as Rect2).has_point(world):
			return "station:%s" % stype
	return ""


# The panel's pointer is over a button: light up what it refers to -- the
# item for PICK UP, the station for GO TO, the held item for PLACE.
func highlight(player: String, action_id: String) -> void:
	for hl in _arena.highlights.values():
		(hl as Panel).visible = false
	for child in _items_root.get_children():
		var it := child as BridgeItem
		if it != null:
			it.set_highlight(false)
	var verb := action_id.get_slice(":", 0)
	var arg := action_id.get_slice(":", 1)
	var tag := -1
	if verb == "GOTO" and _arena.highlights.has(arg):
		(_arena.highlights[arg] as Panel).visible = true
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


# A click that did nothing: the panel says why; an item that was clicked
# blinks red, once per notice.
func show_notice(notice: Dictionary) -> void:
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
