class_name BridgeActionsPanel
extends CanvasLayer

## Click-to-act: the actions a body can start right now, as buttons down the
## right edge of the window. The server decides what is legal and what each
## button says (bridge/macro.py) and sends it on every state reply as
## `panel`; this only draws it and reports clicks. Buttons keep the server's
## fixed order and are hidden, not reordered, when they don't apply, so the
## list never ranks anything for the player.
##
## Screen space, like the HUD; bridge_map.gd reserves WIDTH on the right.

signal chosen(player: String, action_id: String)

const WIDTH := 260.0
const PAD := 10.0

# style.py, as the HUD uses it.
const PAGE := Color("#e9edf5")
const CARD_BG := Color("#ffffff")
const LABEL := Color("#6b7280")
const VALUE := Color("#1f2937")
const ACTIVE := Color("#3b82f5")
const FAILED := Color("#ef4444")
const DONE := Color("#22c55e")

const GROUPS := [["GOTO", "GO TO"], ["PICK", "PICK UP"], ["PLACE", "PLACE"]]

var player := "p1"

var _root: PanelContainer
var _status: Label
var _lists: Dictionary = {}        # verb -> VBoxContainer
var _buttons: Dictionary = {}      # action id -> Button
var _sig := ""
var _current := ""
var _bold: SystemFont


func _ready() -> void:
	_bold = SystemFont.new()
	_bold.font_names = PackedStringArray(["Inter", "Segoe UI", "Arial"])
	_bold.font_weight = 700

	_root = PanelContainer.new()
	var fill := StyleBoxFlat.new()
	fill.bg_color = PAGE
	fill.set_content_margin_all(PAD)
	_root.add_theme_stylebox_override("panel", fill)
	add_child(_root)

	var scroll := ScrollContainer.new()
	scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	_root.add_child(scroll)

	var col := VBoxContainer.new()
	col.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	col.add_theme_constant_override("separation", 6)
	scroll.add_child(col)

	col.add_child(_text("ACTIONS  ·  %s" % player.to_upper(), 14, LABEL))
	_status = _text("Idle", 13, VALUE)
	_status.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	col.add_child(_status)

	var stop := _button("STOP", "Stop")
	col.add_child(stop)

	for g in GROUPS:
		col.add_child(_text(g[1], 12, LABEL))
		var list := VBoxContainer.new()
		list.add_theme_constant_override("separation", 4)
		col.add_child(list)
		_lists[g[0]] = list


## Where the panel sits, in screen pixels: from `top` to the bottom of the
## view, WIDTH wide, against the right edge.
func set_frame(view: Vector2, top: float) -> void:
	_root.position = Vector2(view.x - WIDTH, top)
	_root.size = Vector2(WIDTH, view.y - top)


## One body's entry from the reply's `panel`:
## {legal: [ids], labels: {id: text}, current, status, reason}.
func show_panel(p: Dictionary) -> void:
	var legal: Array = p.get("legal", [])
	var labels: Dictionary = p.get("labels", {})
	var current = p.get("current")
	_current = "" if current == null else str(current)
	var status := str(p.get("status", "idle"))

	# Rebuild only when the set of buttons or their text changes.
	var parts: PackedStringArray = []
	for id in legal:
		parts.append("%s=%s" % [id, labels.get(id, id)])
	var sig := "|".join(parts)
	if sig != _sig:
		_sig = sig
		_rebuild(legal, labels)

	for id in _buttons:
		var b: Button = _buttons[id]
		var on: bool = id == _current and status == "running"
		b.add_theme_color_override("font_color", ACTIVE if on else VALUE)
		b.add_theme_color_override("font_hover_color", ACTIVE)

	var what := str(labels.get(_current, _current))
	match status:
		"running":
			_status.text = "Doing: %s" % what
			_status.add_theme_color_override("font_color", ACTIVE)
		"done":
			_status.text = "Done: %s" % what
			_status.add_theme_color_override("font_color", DONE)
		"failed":
			_status.text = "Couldn't %s -- %s" % [what, str(p.get("reason", ""))]
			_status.add_theme_color_override("font_color", FAILED)
		_:
			_status.text = "Pick an action"
			_status.add_theme_color_override("font_color", VALUE)


func _rebuild(legal: Array, labels: Dictionary) -> void:
	for id in _buttons.keys():
		if id == "STOP":
			continue
		(_buttons[id] as Button).queue_free()
		_buttons.erase(id)
	for id in legal:
		var verb := str(id).get_slice(":", 0)
		if not _lists.has(verb):
			continue
		var b := _button(str(id), str(labels.get(id, id)))
		(_lists[verb] as VBoxContainer).add_child(b)


func _button(id: String, label_text: String) -> Button:
	var b := Button.new()
	b.text = label_text
	b.alignment = HORIZONTAL_ALIGNMENT_LEFT
	b.clip_text = true
	b.add_theme_font_override("font", _bold)
	b.add_theme_font_size_override("font_size", 13)
	b.add_theme_color_override("font_color", VALUE)
	# Enter starts a round; it must not also press whichever button has focus.
	b.focus_mode = Control.FOCUS_NONE
	var sb := StyleBoxFlat.new()
	sb.bg_color = CARD_BG
	sb.set_corner_radius_all(8)
	sb.content_margin_left = 10.0
	sb.content_margin_right = 10.0
	sb.content_margin_top = 6.0
	sb.content_margin_bottom = 6.0
	b.add_theme_stylebox_override("normal", sb)
	var hover := sb.duplicate() as StyleBoxFlat
	hover.bg_color = Color("#dbeafe")
	b.add_theme_stylebox_override("hover", hover)
	b.add_theme_stylebox_override("pressed", hover)
	b.pressed.connect(func() -> void: chosen.emit(player, id))
	_buttons[id] = b
	return b


func _text(t: String, size: int, color: Color) -> Label:
	var l := Label.new()
	l.text = t
	l.add_theme_font_override("font", _bold)
	l.add_theme_font_size_override("font_size", size)
	l.add_theme_color_override("font_color", color)
	l.mouse_filter = Control.MOUSE_FILTER_IGNORE
	return l
