class_name RoomCourse
extends RefCounted

# An indoor practice course for a small drone: a 3 m by 3 m room with hoops
# of 50 to 60 cm diameter and 30 cm boxes. The hoops stand on stacks of boxes
# around a loop that is flown anticlockwise (seen from above); more boxes
# stand in the middle and in the corners. The same seed always gives the same
# layout. Pure data, no scene nodes.
#
# The start pad is at the origin facing -Z, near one corner, with hoop 0 (the
# start/finish) straight ahead. A hoop is a gate as in CourseGenerator with
# "round": true and "width" = "height" = its inside diameter.

const ROOM_SIZE := 3.0 # m, floor is square
const ROOM_HEIGHT := 2.5 # m
const BOX := 0.3 # m, cube edge
const HOOP_MIN := 0.5 # m, inside diameter
const HOOP_MAX := 0.6
const TUBE := 0.04 # m, thickness of the hoop's ring
const LOOP_RADIUS := 0.9 # m, hoops stand on a circle of this radius
const MIN_HOOPS := 3
const MAX_HOOPS := 6
const MAX_STACK := 2 # boxes under a hoop

# Centre of the room on the floor; chosen so that hoop 0 is straight ahead of
# the pad and the pad is clear of the walls.
const CENTRE := Vector3(-LOOP_RADIUS, 0.0, -1.1)


# The inside of the room.
static func bounds() -> AABB:
	var half := 0.5 * ROOM_SIZE
	return AABB(CENTRE - Vector3(half, 0.0, half), Vector3(ROOM_SIZE, ROOM_HEIGHT, ROOM_SIZE))


# Returns { "gates": Array[Dictionary] (the hoops, in flying order),
# "boxes": Array[Vector3] (centres of the 30 cm boxes) }.
static func generate(course_seed: int, hoop_count: int = 4) -> Dictionary:
	hoop_count = clampi(hoop_count, MIN_HOOPS, MAX_HOOPS)
	var rng := RandomNumberGenerator.new()
	rng.seed = course_seed * 104729 + 7
	var gates: Array[Dictionary] = []
	var boxes: Array[Vector3] = []

	for i in hoop_count:
		var angle := TAU * i / hoop_count
		var diameter := snappedf(rng.randf_range(HOOP_MIN, HOOP_MAX), 0.01)
		var stack := 1 if i == 0 else rng.randi_range(0, MAX_STACK)
		var reach := LOOP_RADIUS if i == 0 else LOOP_RADIUS + rng.randf_range(-0.08, 0.08)
		var foot := CENTRE + Vector3(cos(angle), 0.0, -sin(angle)) * reach
		for level in stack:
			boxes.append(foot + Vector3(0.0, (level + 0.5) * BOX, 0.0))
		gates.append({
			"position": foot + Vector3(0.0, stack * BOX + TUBE + 0.5 * diameter, 0.0),
			"forward": Vector3(-sin(angle), 0.0, -cos(angle)), # along the loop
			"width": diameter,
			"height": diameter,
			"round": true,
		})

	# A pillar in the middle, so the loop cannot be cut across by eye.
	for level in rng.randi_range(2, 4):
		boxes.append(CENTRE + Vector3(0.0, (level + 0.5) * BOX, 0.0))
	# Stacks in two of the three corners away from the pad.
	var inset := 0.5 * ROOM_SIZE - 0.5 * BOX - 0.05
	var corners := [Vector3(-inset, 0.0, -inset), Vector3(inset, 0.0, -inset), Vector3(-inset, 0.0, inset)]
	corners.remove_at(rng.randi() % corners.size())
	for corner: Vector3 in corners:
		for level in rng.randi_range(1, 3):
			boxes.append(CENTRE + corner + Vector3(0.0, (level + 0.5) * BOX, 0.0))
	return {"gates": gates, "boxes": boxes}
