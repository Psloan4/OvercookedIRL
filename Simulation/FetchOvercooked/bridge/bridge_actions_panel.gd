class_name BridgeActionsPanel
extends CanvasLayer

## Click-to-act: the actions a body can start right now, as buttons down the
## right edge of the window. The server decides what is legal and what each
## button says (bridge/macro.py) and sends it on every state reply as
## `panel`; this only draws it and reports clicks. Buttons keep the server's
## fixed order and are hidden, not reordered, when they don't apply, so the
## list never ranks anything for the player.
##
## Clicking while busy queues the action (up to the server's queue_max);
## Shift-click does it now, dropping the queue; STOP always stops and clears.
## Clicks on the map (bridge_map.gd) feed the same queue.
## The buttons offered are what will be possible once the queue has run, and
## the queue is listed under the status, each entry with an x to remove it.
##
## Screen space, like the HUD; bridge_map.gd reserves WIDTH on the right.

## op: {"op": "add" | "now", "action": id} or {"op": "remove", "index": i},
## as executor.Controller applies it.
signal chosen(player: String, op: Dictionary)
## The pointer moved onto a button (action_id) or off every button (""), so
## the map can light up the item or station that button means.
signal hovered(player: String, action_id: String)

const WIDTH := 260.0
const PAD := 10.0
const STRIPE := 7                  # px, the station colour down a button's left edge

# style.py, as the HUD uses it.
const PAGE := Color("#e9edf5")
const CARD_BG := Color("#ffffff")
const LABEL := Color("#6b7280")
const VALUE := Color("#1f2937")
const ACTIVE := Color("#3b82f5")
const FAILED := Color("#ef4444")
const DONE := Color("#22c55e")
const MARKED := Color("#0e7490")   # dark cyan: the map's hover highlight, as text

const GROUPS := [["GOTO", "GO TO"], ["PICK", "PICK UP"], ["PLACE", "PLACE"]]

var player := "p1"

var _root: PanelContainer
var _status: Label
var _lists: Dictionary = {}        # verb -> VBoxContainer
var _buttons: Dictionary = {}      # action id -> Button
var _sig := ""
var _current := ""
var _hover := ""                   # action id under the pointer, or ""
var _bold: SystemFont
var _queue_head: Label
var _queue_box: VBoxContainer
var _queue_sig := ""
var _full := false                 # queue at its cap: clicks other than now/STOP do nothing
var _marked := ""                  # button the map's pointer is over (mark())
var _notice: Label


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
	_notice = _text("", 12, FAILED)
	_notice.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_notice.visible = false
	col.add_child(_notice)

	_queue_head = _text("UP NEXT", 12, LABEL)
	_queue_head.visible = false
	col.add_child(_queue_head)
	_queue_box = VBoxContainer.new()
	_queue_box.add_theme_constant_override("separation", 3)
	col.add_child(_queue_box)

	var hint := _text("Click to queue  ·  Shift-click: do it now", 11, LABEL)
	hint.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	col.add_child(hint)

	var stop := _button("STOP", "Stop  (clears the queue)")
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


## One body's entry from the reply's `panel` (macro.panel): legal, labels,
## colors, current, current_label, status, reason, queue, queue_labels,
## queue_colors, queue_max.
func show_panel(p: Dictionary) -> void:
	var legal: Array = p.get("legal", [])
	var labels: Dictionary = p.get("labels", {})
	var colors: Dictionary = p.get("colors", {})
	var current = p.get("current")
	_current = "" if current == null else str(current)
	var status := str(p.get("status", "idle"))
	var queue: Array = p.get("queue", [])
	_full = queue.size() >= int(p.get("queue_max", 5))
	_show_queue(queue, p.get("queue_labels", []), p.get("queue_colors", []))

	# Rebuild only when the set of buttons, their text or colour changes.
	var parts: PackedStringArray = []
	for id in legal:
		parts.append("%s=%s=%s" % [id, labels.get(id, id), colors.get(id, "")])
	var sig := "|".join(parts)
	if sig != _sig:
		_sig = sig
		_rebuild(legal, labels, colors)

	for id in _buttons:
		var b: Button = _buttons[id]
		var on: bool = id == _current and status == "running"
		var color := ACTIVE if on else VALUE
		if id == _marked:
			color = MARKED
		b.add_theme_color_override("font_color", color)
		b.add_theme_color_override("font_hover_color", ACTIVE)
		# Dimmed while the queue is full; Shift-click and STOP still work.
		b.modulate.a = 0.45 if _full and id != "STOP" else 1.0

	var what := str(p.get("current_label", labels.get(_current, _current)))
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
	if _full:
		_status.text += "  (queue full)"
	var notice: Dictionary = p.get("notice", {})
	_notice.visible = not notice.is_empty()
	if _notice.visible:
		_notice.text = "Not queued: %s" % str(notice.get("text", ""))


# The queue under the status: "1. label" rows, each with an x that removes
# that entry. Rebuilt only when the queue changes.
func _show_queue(queue: Array, q_labels: Array, q_colors: Array) -> void:
	var sig := "|".join(PackedStringArray(q_labels.map(func(x): return str(x))))
	sig += "#" + "|".join(PackedStringArray(queue.map(func(x): return str(x))))
	if sig == _queue_sig:
		return
	_queue_sig = sig
	for c in _queue_box.get_children():
		c.queue_free()
	_queue_head.visible = not queue.is_empty()
	for i in queue.size():
		var text := str(q_labels[i]) if i < q_labels.size() else str(queue[i])
		var color_hex := str(q_colors[i]) if i < q_colors.size() else ""
		_queue_box.add_child(_queue_row(i, text, color_hex))


func _queue_row(i: int, text: String, color_hex: String) -> Control:
	var card := PanelContainer.new()
	var sb := StyleBoxFlat.new()
	sb.bg_color = Color("#f8fafc")
	sb.set_corner_radius_all(6)
	sb.content_margin_left = 8.0
	sb.content_margin_right = 2.0
	if not color_hex.is_empty():
		sb.border_width_left = 4
		sb.border_color = Color(color_hex)
	card.add_theme_stylebox_override("panel", sb)
	var row := HBoxContainer.new()
	card.add_child(row)
	var label := _text("%d.  %s" % [i + 1, text], 12, VALUE)
	label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	label.clip_text = true
	label.vertical_alignment = VERTICAL_ALIGNMENT_CENTER
	row.add_child(label)
	var x := Button.new()
	x.text = "✕"
	x.flat = true
	x.focus_mode = Control.FOCUS_NONE
	x.add_theme_font_size_override("font_size", 12)
	x.add_theme_color_override("font_color", LABEL)
	x.add_theme_color_override("font_hover_color", FAILED)
	x.tooltip_text = "Remove from the queue"
	x.pressed.connect(func() -> void: chosen.emit(player, {"op": "remove", "index": i}))
	row.add_child(x)
	return card


func _rebuild(legal: Array, labels: Dictionary, colors: Dictionary) -> void:
	for id in _buttons.keys():
		if id == "STOP":
			continue
		(_buttons[id] as Button).queue_free()
		_buttons.erase(id)
	for id in legal:
		var verb := str(id).get_slice(":", 0)
		if not _lists.has(verb):
			continue
		var b := _button(str(id), str(labels.get(id, id)), str(colors.get(id, "")))
		(_lists[verb] as VBoxContainer).add_child(b)
	# A rebuild frees the hovered button without a mouse_exited; drop its
	# highlight if that action is gone. If it is still offered, keep it lit.
	if not _hover.is_empty() and not _buttons.has(_hover):
		_set_hover("")


## color_hex: the station this action involves (macro.colors), drawn as a
## stripe down the left edge and a faint tint, matching the station's colour
## in the arena. Empty for STOP and items on the floor.
func _button(id: String, label_text: String, color_hex: String = "") -> Button:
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
	var hover_bg := Color("#dbeafe")
	if not color_hex.is_empty():
		var c := Color(color_hex)
		sb.border_width_left = STRIPE
		sb.border_color = c
		sb.bg_color = CARD_BG.lerp(c, 0.12)
		hover_bg = CARD_BG.lerp(c, 0.30)
	b.add_theme_stylebox_override("normal", sb)
	var hover := sb.duplicate() as StyleBoxFlat
	hover.bg_color = hover_bg
	b.add_theme_stylebox_override("hover", hover)
	b.add_theme_stylebox_override("pressed", hover)
	b.pressed.connect(func() -> void: press(id, Input.is_key_pressed(KEY_SHIFT)))
	b.mouse_entered.connect(func() -> void: _set_hover(id))
	b.mouse_exited.connect(func() -> void:
		if _hover == id:
			_set_hover(""))
	_buttons[id] = b
	return b


## A button click: queue it, or (Shift held, or STOP) do it now.
func press(id: String, now: bool) -> void:
	if id == "STOP":
		now = true
	if _full and not now:
		return
	chosen.emit(player, {"op": "now" if now else "add", "action": id, "via": "panel"})


## The map's pointer is over something this button stands for (PICK:2 over
## item #2, GOTO:2a over Slicing): tint its text, so the two views agree.
## "" clears it. Applied on the next show_panel, a frame away at most.
func mark(id: String) -> void:
	_marked = id


func _set_hover(id: String) -> void:
	if id == _hover:
		return
	_hover = id
	hovered.emit(player, id)


func _text(t: String, size: int, color: Color) -> Label:
	var l := Label.new()
	l.text = t
	l.add_theme_font_override("font", _bold)
	l.add_theme_font_size_override("font_size", size)
	l.add_theme_color_override("font_color", color)
	l.mouse_filter = Control.MOUSE_FILTER_IGNORE
	return l
