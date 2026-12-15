class_name RoomCourse
extends RefCounted

# An indoor practice course for a small drone: a 3 m by 3 m room with hoops
# of 50 to 60 cm diameter and 30 cm boxes. The course is not a loop: it winds
# up and down the room in three lanes (away from the pad, back, and away
# again) and ends with a landing on a marked box. Stacks of boxes stand
# between the lanes and in the corners. The same seed always gives the same
# layout. Pure data, no scene nodes.
#
# The start pad is at the origin facing -Z, near one corner, with hoop 0
# straight ahead. A hoop is a gate as in CourseGenerator with "round": true
# and "width" = "height" = its inside diameter.

const ROOM_SIZE := 3.0 # m, floor is square
const ROOM_HEIGHT := 2.5 # m
const BOX := 0.3 # m, cube edge
const HOOP_MIN := 0.5 # m, inside diameter
const HOOP_MAX := 0.6
const TUBE := 0.04 # m, thickness of the hoop's ring
const MIN_HOOPS := 3
const MAX_HOOPS := 6
const MAX_STACK := 2 # boxes under a hoop

# Centre of the room on the floor; chosen so that the first lane runs
# straight ahead of the pad and the pad is clear of the walls.
const CENTRE := Vector3(-0.9, 0.0, -1.1)
const LANES: Array[float] = [0.0, -0.9, -1.8] # x of each lane; flown -Z, +Z, -Z

const AWAY := Vector3(0.0, 0.0, -1.0)
const BACK := Vector3(0.0, 0.0, 1.0)
const ACROSS := Vector3(-1.0, 0.0, 0.0)


# The inside of the room.
static func bounds() -> AABB:
	var half := 0.5 * ROOM_SIZE
	return AABB(CENTRE - Vector3(half, 0.0, half), Vector3(ROOM_SIZE, ROOM_HEIGHT, ROOM_SIZE))


# Returns { "gates": Array[Dictionary] (the hoops, in flying order),
# "boxes": Array[Vector3] (centres of the 30 cm boxes),
# "landing": Vector3 (centre of the top of the box to land on) }.
static func generate(course_seed: int, hoop_count: int = 4) -> Dictionary:
	hoop_count = clampi(hoop_count, MIN_HOOPS, MAX_HOOPS)
	var rng := RandomNumberGenerator.new()
	rng.seed = course_seed * 104729 + 7
	var gates: Array[Dictionary] = []
	var boxes: Array[Vector3] = []

	# One hoop in each lane; more hoops go into the two turns between the
	# lanes and then into the last lane. [foot of the hoop, flying direction]
	var plan: Array = [[Vector3(LANES[0], 0.0, -1.0), AWAY]]
	if hoop_count >= 4:
		plan.append([Vector3(0.5 * (LANES[0] + LANES[1]), 0.0, -2.05), ACROSS])
	plan.append([Vector3(LANES[1], 0.0, -1.15), BACK])
	if hoop_count >= 5:
		plan.append([Vector3(0.5 * (LANES[1] + LANES[2]), 0.0, -0.15), ACROSS])
	if hoop_count >= 6:
		plan.append([Vector3(LANES[2], 0.0, -0.6), AWAY])
		plan.append([Vector3(LANES[2], 0.0, -1.45), AWAY])
	else:
		plan.append([Vector3(LANES[2], 0.0, -0.9), AWAY])

	for i in plan.size():
		var forward: Vector3 = plan[i][1]
		var diameter := snappedf(rng.randf_range(HOOP_MIN, HOOP_MAX), 0.01)
		var stack := 1 if i == 0 else rng.randi_range(0, MAX_STACK)
		# Moved a little along its own flying direction, never sideways into the next lane.
		var foot: Vector3 = plan[i][0] + (Vector3.ZERO if i == 0 else forward * rng.randf_range(-0.08, 0.08))
		for level in stack:
			boxes.append(foot + Vector3(0.0, (level + 0.5) * BOX, 0.0))
		gates.append({
			"position": foot + Vector3(0.0, stack * BOX + TUBE + 0.5 * diameter, 0.0),
			"forward": forward,
			"width": diameter,
			"height": diameter,
			"round": true,
		})

	# The box to land on, at the far end of the last lane.
	var landing_foot := Vector3(LANES[2] - 0.1, 0.0, -2.15)
	var landing_stack := rng.randi_range(1, 2)
	for level in landing_stack:
		boxes.append(landing_foot + Vector3(0.0, (level + 0.5) * BOX, 0.0))

	# Stacks between the lanes, at the ends where the course does not turn:
	# they are what makes the path wind.
	for foot: Vector3 in [Vector3(0.5 * (LANES[0] + LANES[1]), 0.0, -0.45), Vector3(0.5 * (LANES[1] + LANES[2]), 0.0, -2.0)]:
		for level in rng.randi_range(2, 4):
			boxes.append(foot + Vector3(0.0, (level + 0.5) * BOX, 0.0))
	# And in the two corners the course leaves free.
	for foot: Vector3 in [Vector3(0.4, 0.0, -2.4), Vector3(-2.2, 0.0, 0.2)]:
		for level in rng.randi_range(0, 3):
			boxes.append(foot + Vector3(0.0, (level + 0.5) * BOX, 0.0))
	return {"gates": gates, "boxes": boxes, "landing": landing_foot + Vector3(0.0, landing_stack * BOX, 0.0)}


# Whether a craft at `position` (its centre) is sitting on the landing box,
# whose top is centred on `landing`. `guard_radius` is the size of the craft's
# rotor guards, which is how high its centre rests above the box.
static func is_on_landing(landing: Vector3, position: Vector3, guard_radius: float) -> bool:
	var height := position.y - landing.y
	return absf(position.x - landing.x) <= 0.5 * BOX and absf(position.z - landing.z) <= 0.5 * BOX \
			and height >= -0.01 and height <= guard_radius + 0.04
