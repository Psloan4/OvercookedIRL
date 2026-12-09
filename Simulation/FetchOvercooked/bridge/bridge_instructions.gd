class_name BridgeInstructions
extends CanvasLayer

## The INSTRUCTIONS button in the top bar, and the screen it opens: how to make
## each order, step by step, with the items' pictures and the stations'
## colours. Esc, Close or a click outside the card shuts it.
##
## The recipes come from the server (GameFramework/bridge/recipes.py, sent as
## "instructions" in the config handshake), which tests every one against the
## real rules. Nothing here knows a recipe.

const ICON := 32.0
const CARD_W := 940.0

# The HUD's palette (style.py), so it reads as part of the same game.
const PAGE := Color("#e9edf5")
const CARD_BG := Color("#ffffff")
const LABEL := Color("#6b7280")
const VALUE := Color("#1f2937")
const BUTTON := Color("#1f2937")
const BUTTON_HOVER := Color("#374151")

var _data: Dictionary = {}
var _dir := ""
var _bold: SystemFont
var _plain: SystemFont
var _root: Control
var _scroll: ScrollContainer


func _init() -> void:
	# Above the HUD and the actions panel.
	layer = 10
	_bold = SystemFont.new()
	_bold.font_names = PackedStringArray(["Inter", "Segoe UI", "Arial"])
	_bold.font_weight = 800
	_plain = SystemFont.new()
	_plain.font_names = PackedStringArray(["Inter", "Segoe UI", "Arial"])


## data: config["instructions"] ({recipes, tips}); assets_dir: where the art is.
func setup(data: Dictionary, assets_dir: String) -> void:
	_data = data
	_dir = assets_dir


## The top-bar button that opens the screen.
func make_button() -> Button:
	var b := Button.new()
	b.text = "?   INSTRUCTIONS"
	b.focus_mode = Control.FOCUS_NONE      # Enter starts rounds, not this
	b.custom_minimum_size = Vector2(0, BridgeHud.CARD)
	b.add_theme_font_override("font", _bold)
	b.add_theme_font_size_override("font_size", 15)
	for state in ["normal", "hover", "pressed"]:
		var sb := StyleBoxFlat.new()
		sb.bg_color = BUTTON_HOVER if state != "normal" else BUTTON
		sb.set_corner_radius_all(12)
		sb.content_margin_left = 16.0
		sb.content_margin_right = 16.0
		b.add_theme_stylebox_override(state, sb)
	for c in ["font_color", "font_hover_color", "font_pressed_color"]:
		b.add_theme_color_override(c, Color.WHITE)
	b.pressed.connect(open)
	return b


func is_open() -> bool:
	return _root != null and _root.visible


func open() -> void:
	if _data.is_empty():
		return
	if _root == null:
		_build()
	# Fit the window as it is now; it may have resized since the last time.
	var view := get_viewport().get_visible_rect().size
	_root.position = Vector2.ZERO
	_root.size = view
	_scroll.custom_minimum_size = Vector2(CARD_W, maxf(240.0, view.y - 100.0))
	_root.visible = true


func close() -> void:
	if _root != null:
		_root.visible = false


func _unhandled_input(event: InputEvent) -> void:
	if is_open() and event.is_action_pressed("ui_cancel"):
		close()
		get_viewport().set_input_as_handled()


# ---------------- the screen ----------------

func _build() -> void:
	_root = Control.new()
	_root.set_anchors_and_offsets_preset(Control.PRESET_FULL_RECT)
	add_child(_root)

	# Dim everything behind; a click on it closes the screen.
	var dim := ColorRect.new()
	dim.color = Color(0, 0, 0, 0.55)
	dim.set_anchors_and_offsets_preset(Control.PRESET_FULL_RECT)
	dim.gui_input.connect(func(e: InputEvent) -> void:
		if e is InputEventMouseButton and e.pressed:
			close())
	_root.add_child(dim)

	var center := CenterContainer.new()
	center.set_anchors_and_offsets_preset(Control.PRESET_FULL_RECT)
	center.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_root.add_child(center)

	var card := _card(CARD_BG, 16.0)
	center.add_child(card)
	var col := VBoxContainer.new()
	col.add_theme_constant_override("separation", 10)
	card.add_child(col)

	var top := HBoxContainer.new()
	top.add_child(_text("HOW TO MAKE EACH ORDER", 20, VALUE, _bold))
	top.add_child(_spacer())
	var shut := make_button()
	shut.text = "Close"
	shut.pressed.disconnect(open)
	shut.pressed.connect(close)
	shut.custom_minimum_size = Vector2(0, 36)
	top.add_child(shut)
	col.add_child(top)

	# Scrolls if the window is too short for every recipe.
	var scroll := ScrollContainer.new()
	_scroll = scroll
	scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	col.add_child(scroll)
	var body := VBoxContainer.new()
	body.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	body.add_theme_constant_override("separation", 8)
	scroll.add_child(body)

	for r in _data.get("recipes", []):
		body.add_child(_recipe(r))

	var tips: Array = _data.get("tips", [])
	if not tips.is_empty():
		var box := _card(PAGE, 10.0)
		var tcol := VBoxContainer.new()
		tcol.add_theme_constant_override("separation", 3)
		box.add_child(tcol)
		tcol.add_child(_text("GOOD TO KNOW", 13, LABEL, _bold))
		for t in tips:
			var line := _text("•  " + str(t), 15, VALUE, _plain)
			line.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
			line.custom_minimum_size = Vector2(CARD_W - 40.0, 0)
			tcol.add_child(line)
		body.add_child(box)


# One dish: its picture and name, then a row per step.
func _recipe(r: Dictionary) -> Control:
	var box := _card(PAGE, 10.0)
	var col := VBoxContainer.new()
	col.add_theme_constant_override("separation", 5)
	box.add_child(col)

	var head := HBoxContainer.new()
	head.add_theme_constant_override("separation", 10)
	head.add_child(_icon(str(r.get("art", "")), ICON * 1.2))
	head.add_child(_text(str(r.get("name", "")), 20, VALUE, _bold))
	col.add_child(head)

	var n := 1
	for s in r.get("steps", []):
		col.add_child(_step(n, s))
		n += 1
	return box


# "1  [items] -> [Station . 12s] -> [result]   Cook the patty"
func _step(n: int, s: Dictionary) -> Control:
	var row := HBoxContainer.new()
	row.add_theme_constant_override("separation", 8)
	var num := _text(str(n), 16, LABEL, _bold)
	num.custom_minimum_size = Vector2(18, 0)
	row.add_child(num)

	# Fixed width, so the stations line up down the card.
	var takes := HBoxContainer.new()
	takes.custom_minimum_size = Vector2(ICON * 2 + 30.0, 0)
	takes.add_theme_constant_override("separation", 4)
	var items: Array = s.get("takes", [])
	for i in items.size():
		if i > 0:
			takes.add_child(_text("+", 16, LABEL, _bold))
		takes.add_child(_icon(str(items[i].get("art", "")), ICON, str(items[i].get("label", ""))))
	row.add_child(takes)

	row.add_child(_text("→", 18, LABEL, _bold))
	row.add_child(_station(s))
	var makes = s.get("makes")
	var result := HBoxContainer.new()
	result.custom_minimum_size = Vector2(ICON + 22.0, 0)
	if makes != null:
		result.add_child(_text("→", 18, LABEL, _bold))
		result.add_child(_icon(str(makes.get("art", "")), ICON, str(makes.get("label", ""))))
	row.add_child(result)

	var says := _text(str(s.get("says", "")), 15, VALUE, _plain)
	says.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	says.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	row.add_child(says)
	return row


# The station as a pill in its own colour: "Cooking · 12s", plus "stand
# there" for the stations that only work while someone is at them.
func _station(s: Dictionary) -> Control:
	var st: Dictionary = s.get("station", {})
	var pill := PanelContainer.new()
	pill.custom_minimum_size = Vector2(250, 0)
	var sb := StyleBoxFlat.new()
	sb.bg_color = Color(str(st.get("color", "#999999")))
	sb.set_corner_radius_all(16)
	sb.content_margin_left = 12.0
	sb.content_margin_right = 12.0
	sb.content_margin_top = 3.0
	sb.content_margin_bottom = 3.0
	pill.add_theme_stylebox_override("panel", sb)
	pill.mouse_filter = Control.MOUSE_FILTER_IGNORE
	var text := "%s %s" % [str(st.get("id", "")), str(st.get("name", ""))]
	if s.get("seconds") != null:
		text += "  ·  %ds" % int(round(float(s["seconds"])))
	if bool(s.get("stand", false)):
		text += "  ·  stand there"
	var l := _text(text, 14, Color.WHITE, _bold)
	l.add_theme_color_override("font_outline_color", Color(0, 0, 0, 0.35))
	l.add_theme_constant_override("outline_size", 4)
	pill.add_child(l)
	return pill


func _icon(file: String, size: float, tip: String = "") -> Control:
	var tile := _card(CARD_BG, 3.0)
	tile.custom_minimum_size = Vector2(size, size)
	tile.tooltip_text = tip
	tile.mouse_filter = Control.MOUSE_FILTER_PASS if tip != "" else Control.MOUSE_FILTER_IGNORE
	var tex: Texture2D = null
	if file != "" and _dir != "":
		tex = BridgeItem._texture_for(_dir.path_join(file))
	if tex != null:
		var pic := TextureRect.new()
		pic.texture = tex
		pic.expand_mode = TextureRect.EXPAND_IGNORE_SIZE
		pic.stretch_mode = TextureRect.STRETCH_KEEP_ASPECT_CENTERED
		pic.mouse_filter = Control.MOUSE_FILTER_IGNORE
		tile.add_child(pic)
	else:
		var l := _text(tip, 10, VALUE, _plain)
		l.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
		tile.add_child(l)
	return tile


func _card(fill: Color, margin: float) -> PanelContainer:
	var card := PanelContainer.new()
	var sb := StyleBoxFlat.new()
	sb.bg_color = fill
	sb.set_corner_radius_all(12)
	sb.set_content_margin_all(margin)
	card.add_theme_stylebox_override("panel", sb)
	card.mouse_filter = Control.MOUSE_FILTER_STOP
	return card


func _text(t: String, size: int, color: Color, font: Font) -> Label:
	var l := Label.new()
	l.text = t
	l.add_theme_font_override("font", font)
	l.add_theme_font_size_override("font_size", size)
	l.add_theme_color_override("font_color", color)
	l.vertical_alignment = VERTICAL_ALIGNMENT_CENTER
	l.mouse_filter = Control.MOUSE_FILTER_IGNORE
	return l


func _spacer() -> Control:
	var c := Control.new()
	c.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	c.mouse_filter = Control.MOUSE_FILTER_IGNORE
	return c
