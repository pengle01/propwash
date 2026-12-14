class_name CourseGenerator
extends RefCounted

# Builds a gate course from a seed: the same seed always gives the same
# course, so times can be compared. Pure data, no scene nodes.
#
# The course is a closed loop flown in gate order; gate 0 is the start/finish
# line. The start pad is at the origin facing -Z, with gate 0 straight ahead.
# A gate is { "position": Vector3 (centre of the opening), "forward": Vector3
# (horizontal unit vector, the direction to fly through), "width": float,
# "height": float } in metres. A gate with "round": true is a hoop: its
# opening is a circle of diameter "width".

const START_TO_FIRST_GATE := 14.0 # m
const SPACING := 24.0 # m between gates, on average
const MIN_RADIUS := 30.0 # m, loop radius for short courses
const GATE_WIDTH := 3.2
const GATE_HEIGHT := 2.4
const MIN_HEIGHT := 1.8 # opening centre above the ground
const MAX_HEIGHT := 7.0


static func generate(course_seed: int, gate_count: int = 8) -> Array[Dictionary]:
	gate_count = clampi(gate_count, 3, 40)
	var rng := RandomNumberGenerator.new()
	rng.seed = course_seed
	var radius := maxf(MIN_RADIUS, gate_count * SPACING / TAU)
	var side := -1.0 if rng.randf() < 0.5 else 1.0 # loop to the left or to the right
	var step := TAU / gate_count

	# Points around a circle that touches the first gate, each pushed in or out
	# and along the loop a little.
	var points: Array[Vector3] = []
	var height := 2.0
	for i in gate_count:
		var angle := i * step
		var reach := radius
		if i > 0:
			angle += rng.randf_range(-0.22, 0.22) * step
			reach *= rng.randf_range(0.78, 1.22)
			height = clampf(height + rng.randf_range(-1.8, 1.8), MIN_HEIGHT, MAX_HEIGHT)
		points.append(Vector3(
				side * (radius - reach * cos(angle)),
				height,
				-START_TO_FIRST_GATE - reach * sin(angle)))

	var gates: Array[Dictionary] = []
	for i in gate_count:
		# Face along the line from the previous gate to the next one.
		var along := points[(i + 1) % gate_count] - points[(i - 1 + gate_count) % gate_count]
		along.y = 0.0
		var forward := along.normalized() if i > 0 else Vector3(0.0, 0.0, -1.0)
		gates.append({"position": points[i], "forward": forward, "width": GATE_WIDTH, "height": GATE_HEIGHT})
	return gates


# Where on a gate's plane the path p0 -> p1 crosses it in the flying
# direction, or {} if it does not. Returns { "fraction": 0..1 along the path,
# "inside": bool (through the opening), "offset": Vector2 (right, up) from the
# centre of the opening }.
static func crossing(gate: Dictionary, p0: Vector3, p1: Vector3) -> Dictionary:
	var forward: Vector3 = gate["forward"]
	var centre: Vector3 = gate["position"]
	var d0 := (p0 - centre).dot(forward)
	var d1 := (p1 - centre).dot(forward)
	if d0 >= 0.0 or d1 < 0.0:
		return {}
	var fraction := d0 / (d0 - d1)
	var hit := p0.lerp(p1, fraction) - centre
	var right := forward.cross(Vector3.UP)
	var offset := Vector2(hit.dot(right), hit.y)
	var inside: bool
	if gate.get("round", false):
		inside = offset.length() <= 0.5 * gate["width"]
	else:
		inside = absf(offset.x) <= 0.5 * gate["width"] and absf(offset.y) <= 0.5 * gate["height"]
	return {
		"fraction": fraction,
		"inside": inside,
		"offset": offset,
	}
