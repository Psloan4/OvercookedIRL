class_name BridgeMarkers
extends Node2D

## The click-to-act plan drawn on the map: a cyan play sign where the running
## action happens, then 1, 2, 3... on the item, spot or drop point of each
## queued action -- the same numbers as the panel's UP NEXT list. The server
## works out where (macro.markers); this only draws.

const R := 13.0
const FONT_SIZE := 15
const NOW := Color("#22d3ee")
const QUEUED := Color("#1f2937")
const RING := Color.WHITE

var _marks: Array = []          # [[n, world position], ...]
var _sig := ""


## marks: [[n, x, y], ...] in config px; to_world maps those to world space.
func set_marks(marks: Array, to_world: Callable) -> void:
	var sig := str(marks)
	if sig == _sig:
		return
	_sig = sig
	_marks.clear()
	var used: Array[Vector2] = []
	for m in marks:
		var pos: Vector2 = to_world.call(float(m[1]), float(m[2]))
		# Two steps at one place (GO TO then PLACE on a full slot, say):
		# fan the later ones out to the right so every number shows.
		var shift := 0
		for u in used:
			if u.distance_to(pos) < R:
				shift += 1
		used.append(pos)
		_marks.append([int(m[0]), pos + Vector2(R * 1.7 * shift, 0.0)])
	queue_redraw()


func _draw() -> void:
	var font := ThemeDB.fallback_font
	for m in _marks:
		var n: int = m[0]
		var pos: Vector2 = m[1]
		draw_circle(pos, R + 2.0, RING)
		if n == 0:
			# Running now: a cyan disc with a white play triangle.
			draw_circle(pos, R, NOW)
			var s := R * 0.5
			draw_colored_polygon(PackedVector2Array([
				pos + Vector2(-s * 0.7, -s), pos + Vector2(-s * 0.7, s),
				pos + Vector2(s, 0.0)]), Color.WHITE)
			continue
		draw_circle(pos, R, QUEUED)
		var text := str(n)
		var size := font.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, FONT_SIZE)
		draw_string(font, pos + Vector2(-size.x * 0.5, FONT_SIZE * 0.35), text,
			HORIZONTAL_ALIGNMENT_LEFT, -1, FONT_SIZE, Color.WHITE)
