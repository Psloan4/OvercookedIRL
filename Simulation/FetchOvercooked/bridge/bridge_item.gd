class_name BridgeItem
extends Node2D

## A tagged item. Display only -- the engine owns its state, and its position
## is the only thing the engine is told. Deliberately not a physics body: an
## item sits ON the solid table, so it must not collide with it, and pickup is
## a distance check rather than an overlap.
##
## Art is the live game's own PNGs, loaded from GameFramework/assets/ at
## runtime. res:// can't reach outside the Godot project, so importing them
## would mean a second copy that drifts; loading by absolute path keeps one.
## States with no picture fall back to the colour-coded rect.
##
## The scan bar under the item mirrors the live game's: same colours, same
## geometry, and a burn drains full -> empty instead of filling. The
## destination ring over it does too -- see bridge_ring.gd.

const SIZE := Vector2(46, 46)
const BAR_H := 8.0
const BAR_GAP := 3.0

# Same inset the live game uses: half the ring's pen width, plus one.
const RING_INSET := 3.0

# A white card under the art, so items stand out on the dark table and the
# board, as the order tickets do in the HUD. Drawing only: SIZE stays the
# footprint that grabbing and the engine use.
const TILE_PAD := 3.0
const TILE := Color("#ffffff")
const TILE_RADIUS := 10

# The tag number in a corner badge (what PICK UP buttons call it), instead of
# a line of text under the item that ran into its neighbours.
const BADGE_FONT := 13
const BADGE_BG := Color("#1f2937")

# Halo while the panel's matching button is hovered. Cyan is no station's
# colour, so it can't be read as a destination.
const HALO := Color("#22d3ee")
const HALO_PAD := 13.0
const HALO_SECONDS := 0.8
const HALO_SCALE := 1.15           # the item swells a little while lit
const FLASH := Color("#ef4444")    # a click on it that couldn't be queued

# Matched to QProgressBar#ScanBar in style.py.
const BAR_TRACK := Color(0, 0, 0, 0.18)
const BAR_SCAN := Color("#2563eb")
const BAR_BURN := Color("#dc2626")
const BAR_COMBINE := Color("#22c55e")

# path -> Texture2D, or null when the file would not load. Shared by every
# item, so each PNG is read once per run.
static var _tex_cache: Dictionary = {}

var tag: int = -1
var state: String = ""
var kind: String = ""
var held_by: Node2D = null

var _assets: Dictionary = {}
var _dir: String = ""

var _rect: ColorRect
var _sprite: Sprite2D
var _ring: BridgeRing
var _label: Label
var _bar: Panel
var _fill: Panel
var _fill_style: StyleBoxFlat
var _halo: Panel
var _halo_style: StyleBoxFlat
var _halo_clock := 0.0
var _lit := false
var _flash: Tween


static func _texture_for(path: String) -> Texture2D:
	if _tex_cache.has(path):
		return _tex_cache[path]
	var tex: Texture2D = null
	if FileAccess.file_exists(path):
		var img := Image.load_from_file(path)
		if img != null:
			tex = ImageTexture.create_from_image(img)
	else:
		push_warning("bridge: no art at %s" % path)
	_tex_cache[path] = tex
	return tex


func setup(tag_id: int, item_kind: String,
		assets: Dictionary = {}, assets_dir: String = "") -> void:
	tag = tag_id
	kind = item_kind
	name = "Item%d" % tag_id
	_assets = assets
	_dir = assets_dir

	_halo = Panel.new()
	var halo_size := SIZE + Vector2.ONE * HALO_PAD * 2.0
	_halo.size = halo_size
	_halo.position = -halo_size * 0.5
	var hs := StyleBoxFlat.new()
	_halo_style = hs
	hs.bg_color = HALO
	hs.set_corner_radius_all(TILE_RADIUS + int(HALO_PAD))
	_halo.add_theme_stylebox_override("panel", hs)
	_halo.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_halo.visible = false
	add_child(_halo)
	set_process(false)

	var tile := Panel.new()
	var tile_size := SIZE + Vector2.ONE * TILE_PAD * 2.0
	tile.size = tile_size
	tile.position = -tile_size * 0.5
	var ts := StyleBoxFlat.new()
	ts.bg_color = TILE
	ts.set_corner_radius_all(TILE_RADIUS)
	ts.shadow_color = Color(0, 0, 0, 0.45)
	ts.shadow_size = 4
	ts.shadow_offset = Vector2(0, 2)
	tile.add_theme_stylebox_override("panel", ts)
	tile.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(tile)

	_rect = ColorRect.new()
	_rect.size = SIZE
	_rect.position = -SIZE * 0.5
	_rect.color = Color(0.8, 0.8, 0.8)
	_rect.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(_rect)

	_sprite = Sprite2D.new()
	_sprite.visible = false
	add_child(_sprite)

	# Added after the art so it paints on top of it, as the live game does.
	_ring = BridgeRing.new()
	_ring.radius = SIZE.x * 0.5 - RING_INSET
	add_child(_ring)

	_bar = Panel.new()
	_bar.size = Vector2(SIZE.x, BAR_H)
	_bar.position = Vector2(-SIZE.x * 0.5, SIZE.y * 0.5 + BAR_GAP)
	_bar.add_theme_stylebox_override("panel", _bar_style(BAR_TRACK))
	_bar.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_bar.visible = false
	add_child(_bar)

	_fill_style = _bar_style(BAR_SCAN)
	_fill = Panel.new()
	_fill.size = Vector2(0, BAR_H)
	_fill.add_theme_stylebox_override("panel", _fill_style)
	_fill.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_bar.add_child(_fill)

	# State name, only for states with no picture (the art says it otherwise).
	_label = Label.new()
	_label.position = Vector2(-SIZE.x, SIZE.y * 0.5 + BAR_GAP + BAR_H + 2.0)
	_label.size = Vector2(SIZE.x * 2.0, 0.0)
	_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	_label.add_theme_font_size_override("font_size", 11)
	_label.add_theme_constant_override("outline_size", 4)
	_label.add_theme_color_override("font_outline_color", Color.BLACK)
	_label.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_label.visible = false
	add_child(_label)

	var badge := PanelContainer.new()
	var bs := StyleBoxFlat.new()
	bs.bg_color = BADGE_BG
	bs.set_corner_radius_all(6)
	bs.content_margin_left = 4.0
	bs.content_margin_right = 4.0
	bs.content_margin_top = 0.0
	bs.content_margin_bottom = 0.0
	badge.add_theme_stylebox_override("panel", bs)
	badge.mouse_filter = Control.MOUSE_FILTER_IGNORE
	var num := Label.new()
	num.text = "#%d" % tag_id
	num.add_theme_font_size_override("font_size", BADGE_FONT)
	num.add_theme_color_override("font_color", Color.WHITE)
	num.mouse_filter = Control.MOUSE_FILTER_IGNORE
	badge.add_child(num)
	# Straddles the tile's top-left corner, clear of the art's middle.
	badge.position = -SIZE * 0.5 - Vector2(TILE_PAD + 6.0, TILE_PAD + 8.0)
	add_child(badge)


func _bar_style(c: Color) -> StyleBoxFlat:
	var sb := StyleBoxFlat.new()
	sb.bg_color = c
	sb.set_corner_radius_all(int(BAR_H * 0.5))
	return sb


# The picture for a state, or null when ASSET_MAP has none for it.
func _art_for(item_state: String) -> Texture2D:
	if _dir.is_empty() or not _assets.has(item_state):
		return null
	return _texture_for(_dir.path_join(str(_assets[item_state])))


func apply(new_state: String, tint: Color) -> void:
	state = new_state
	_label.text = new_state.replace("_", " ")
	_rect.color = tint

	var tex := _art_for(new_state)
	_sprite.visible = tex != null
	_rect.visible = tex == null
	_label.visible = tex == null
	if tex == null:
		return
	_sprite.texture = tex
	# Fit the art to the block's real footprint, keeping its aspect.
	var px := tex.get_size()
	var longest: float = maxf(px.x, px.y)
	if longest > 0.0:
		_sprite.scale = Vector2.ONE * (SIZE.x / longest)


func set_ring(color_hex: String, is_ready: bool) -> void:
	_ring.set_ring(color_hex, is_ready)


## Pulse the cyan halo -- the panel's button for this item is hovered.
func set_highlight(on: bool) -> void:
	if on == _lit:
		return
	_lit = on
	if _flash != null and _flash.is_running():
		return              # the flash puts the halo back when it ends
	_halo_style.bg_color = HALO
	_halo.visible = on
	_halo_clock = 0.0
	_halo.modulate.a = 1.0
	# Drawing only: position, and so what the engine sees, is untouched.
	scale = Vector2.ONE * (HALO_SCALE if on else 1.0)
	set_process(on)


## Blink red: a click on this item couldn't be queued (hands full, say).
func flash() -> void:
	if _flash != null:
		_flash.kill()
	set_process(false)
	_halo_style.bg_color = FLASH
	_halo.visible = true
	_halo.modulate.a = 1.0
	_flash = create_tween()
	for i in 2:
		_flash.tween_property(_halo, "modulate:a", 0.15, 0.15)
		_flash.tween_property(_halo, "modulate:a", 1.0, 0.15)
	_flash.tween_callback(_end_flash)


func _end_flash() -> void:
	_halo_style.bg_color = HALO
	_halo.visible = _lit
	_halo.modulate.a = 1.0
	scale = Vector2.ONE * (HALO_SCALE if _lit else 1.0)
	set_process(_lit)


# Halo alpha 1.0 -> 0.55 -> 1.0: always clearly lit, still visibly alive.
func _process(delta: float) -> void:
	_halo_clock = fmod(_halo_clock + delta, HALO_SECONDS)
	_halo.modulate.a = 0.775 + 0.225 * cos(TAU * _halo_clock / HALO_SECONDS)


func set_progress(progress: float, scanning: bool,
		burning: bool = false, combining: bool = false) -> void:
	_bar.visible = scanning
	if not scanning:
		return
	var p := clampf(progress, 0.0, 1.0)
	if burning:
		p = 1.0 - p
	_fill.size = Vector2(SIZE.x * p, BAR_H)
	if burning:
		_fill_style.bg_color = BAR_BURN
	elif combining:
		_fill_style.bg_color = BAR_COMBINE
	else:
		_fill_style.bg_color = BAR_SCAN
