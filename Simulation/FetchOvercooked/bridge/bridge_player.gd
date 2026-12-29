class_name BridgePlayer
extends CharacterBody2D

## Tank-drive body, carried over from player.gd. Under the bridge the only
## interaction is pick up / put down: the engine infers everything else from
## where the item ends up, so there is no station or drop-off special-casing.
##
## The table is solid, so a body walks around it and reaches across the edge --
## drop_distance is what makes an item land on the far side of that edge.
## Bodies are not solid to each other: they walk straight through.

const DEFAULT_RADIUS := 16.0

# Clearance past the body edge, so the drop scales with body size.
const DROP_CLEARANCE := 28.0

# Nose geometry, shared by the drawing and the grab point so the two can't
# drift apart. Fractions of radius.
const NOSE_LEN := 0.9
const NOSE_WIDTH := 0.3
const NOSE_INSET := 0.85

# Catch radius around the arm tip. Fixed rather than scaled by body size,
# because it is sized against BridgeItem.SIZE, which doesn't scale either.
const GRAB_RADIUS := BridgeItem.SIZE.x * 0.5 + 12.0

@export var player_name: String = "p1"
@export var move_speed := 535.5
@export var turn_speed := 3.5
@export var radius := DEFAULT_RADIUS
@export var drop_distance := DEFAULT_RADIUS + DROP_CLEARANCE
@export var arm_length := DEFAULT_RADIUS * (1.0 + NOSE_LEN * NOSE_INSET)
@export var grab_radius := GRAB_RADIUS

var active := false
var carrying: BridgeItem = null
var items_root: Node2D = null
# Driven by the server's bot commands instead of the keyboard.
var bot := false

var _input := {"throttle": 0.0, "turn": 0.0, "grab": false}
var _input_frame := -1
var _command := {"throttle": 0.0, "turn": 0.0}
var _command_grab := false


func setup(input_prefix: String, at: Vector2, tint: Color, items: Node2D,
		body_radius: float = DEFAULT_RADIUS) -> void:
	player_name = input_prefix
	position = at
	items_root = items
	name = "Player_" + input_prefix
	radius = body_radius
	drop_distance = radius + DROP_CLEARANCE
	arm_length = radius * (1.0 + NOSE_LEN * NOSE_INSET)

	var shape := CollisionShape2D.new()
	var circle := CircleShape2D.new()
	circle.radius = radius
	shape.shape = circle
	add_child(shape)
	# On no layer, so the other body doesn't bump into this one. The mask
	# stays on layer 1, where the table and walls are.
	collision_layer = 0

	var body := ColorRect.new()
	body.size = Vector2(radius * 2.0, radius * 2.0)
	body.position = Vector2(-radius, -radius)
	body.color = tint
	body.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(body)

	# Nose, so the facing direction is visible. Its tip is the grab point.
	var nose_len := radius * NOSE_LEN
	var nose_w := radius * NOSE_WIDTH
	var nose := ColorRect.new()
	nose.size = Vector2(nose_w, nose_len)
	nose.position = Vector2(-nose_w * 0.5, -radius - nose_len * NOSE_INSET)
	nose.color = Color.WHITE
	nose.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(nose)


func _physics_process(delta: float) -> void:
	if not active:
		return

	var input := read_input()
	if input["grab"]:
		if carrying == null:
			_pick_up_nearest()
		else:
			release()

	var throttle: float = input["throttle"]
	var turn: float = input["turn"]

	rotation += turn * turn_speed * delta
	velocity = Vector2.UP.rotated(rotation) * throttle * move_speed
	move_and_slide()

	if carrying != null:
		carrying.global_position = global_position \
			+ (drop_distance * Vector2.UP).rotated(rotation)


# This frame's controls, sampled once so the logged input is exactly what
# the body acts on, whichever of map or player runs first.
func read_input() -> Dictionary:
	var frame := Engine.get_physics_frames()
	if frame != _input_frame:
		_input_frame = frame
		if bot:
			# Throttle and turn hold until the next command, like a held key;
			# grab is a press, spent on the frame that reads it.
			_input = {"throttle": _command["throttle"], "turn": _command["turn"],
				"grab": _command_grab}
			_command_grab = false
			return _input
		_input = {
			"throttle": Input.get_action_strength(player_name + "_up")
				- Input.get_action_strength(player_name + "_down"),
			"turn": Input.get_action_strength(player_name + "_right")
				- Input.get_action_strength(player_name + "_left"),
			"grab": Input.is_action_just_pressed(player_name + "_grab"),
		}
	return _input


# Latest bot command. Several can land between physics frames; the last
# throttle/turn wins, but a grab in any of them is kept so a press isn't lost.
func command(c: Dictionary) -> void:
	_command = {"throttle": clampf(float(c.get("throttle", 0.0)), -1.0, 1.0),
		"turn": clampf(float(c.get("turn", 0.0)), -1.0, 1.0)}
	_command_grab = _command_grab or bool(c.get("grab", false))


# Drop anything left over from the last round.
func clear_command() -> void:
	_command = {"throttle": 0.0, "turn": 0.0}
	_command_grab = false


# Tip of the white arm, in world space.
func grab_point() -> Vector2:
	return global_position + (arm_length * Vector2.UP).rotated(rotation)


func _pick_up_nearest() -> void:
	if items_root == null:
		return
	var tip := grab_point()
	var best: BridgeItem = null
	var best_d := grab_radius * grab_radius
	for child in items_root.get_children():
		var it := child as BridgeItem
		if it == null or it.held_by != null:
			continue
		var d := tip.distance_squared_to(it.global_position)
		if d < best_d:
			best_d = d
			best = it
	if best != null:
		carrying = best
		best.held_by = self


func release() -> void:
	if carrying == null:
		return
	carrying.held_by = null
	carrying = null
