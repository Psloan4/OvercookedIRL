extends RefCounted

## The arena that never moves: table, walls, station regions and the delivery
## board, built under the map from the server's config (bridge_map.gd). Also
## converts between config.py's coordinates and Godot's.

const WORLD_SCALE := 1.0
const ORIGIN := Vector2(130, 30)

# Walking room around the table, and the wall thickness that pens it in.
const WALK_MARGIN := 180.0
const WALL := 14.0
const WALL_COLOR := Color(0.16, 0.18, 0.22)

# Board section names sit outside its left edge, this wide.
const SECTION_LABEL_W := 80.0
# Hover highlight: cyan, the same as an item's halo, and no station's colour.
const HIGHLIGHT := Color("#22d3ee")

var highlights: Dictionary = {}          # stype -> outline over that station
var station_rects: Dictionary = {}       # stype -> Rect2 in world space

var _root: Node2D


func _init(root: Node2D) -> void:
	_root = root


## config.py's pixels -> world space.
static func to_world(x: float, y: float) -> Vector2:
	return ORIGIN + Vector2(x, y) * WORLD_SCALE


## World space -> config.py's pixels.
static func to_config(at: Vector2) -> Vector2:
	return (at - ORIGIN) / WORLD_SCALE


func add_table(rect: Rect2) -> void:
	var body := StaticBody2D.new()
	body.name = "Table"
	body.position = rect.get_center()
	_root.add_child(body)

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


func add_walls(play: Rect2) -> void:
	var body := StaticBody2D.new()
	body.name = "Walls"
	_root.add_child(body)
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


func add_region(x: float, y: float, w: float, h: float,
		color_hex: String, label_text: String, stype: String = "") -> void:
	var holder := Node2D.new()
	holder.position = to_world(x, y)
	_root.add_child(holder)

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
		highlights[stype] = _add_highlight(holder, rect.size)
		station_rects[stype] = Rect2(holder.position, rect.size)


func add_board(rect: Rect2, color_hex: String, sections: Array) -> void:
	var holder := Node2D.new()
	holder.position = rect.position
	_root.add_child(holder)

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
	highlights["4"] = _add_highlight(holder, rect.size)
	station_rects["4"] = rect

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
