class_name SchoolPlan
extends RefCounted

# An abandoned school to fly through: a long classroom wing with a corridor,
# a gym hall, a courtyard between them and a wall around the grounds. The
# course goes indoors and out: across the courtyard, in at the main entrance,
# along the corridor, through a classroom and out of its window, round the
# back of the building, into the gym through a high window and out of its
# big door. Pure data, no scene nodes.
#
# The buildings are always the same; the seed moves the clutter (desks,
# lockers, crates) and decides which roof panels have fallen in.
#
# The start pad is at the origin, in the courtyard, facing -Z towards the
# entrance. Everything is a box: { "transform": Transform3D (centre and
# turn), "size": Vector3, "kind": String (what it is, for its look) }.

const WALL := 0.3 # wall thickness, m
const WING_HEIGHT := 3.4 # classroom wing, floor to ceiling
const GYM_HEIGHT := 7.5

# Classroom wing: corridor along the courtyard side, six classrooms behind it.
const WING_WEST := -24.0
const WING_EAST := 24.0
const WING_SOUTH := -14.0 # the wall facing the courtyard
const WING_INNER := -17.5 # between corridor and classrooms
const WING_NORTH := -26.0
const CLASSROOMS := 6
const CLASSROOM_WIDTH := 8.0

const GYM_WEST := 28.0
const GYM_EAST := 42.0
const GYM_NORTH := -12.0
const GYM_SOUTH := 8.0

const GROUNDS := Rect2(-34.0, -38.0, 84.0, 56.0) # x, z, width, depth: inside the outer wall


# Returns { "boxes": Array[Dictionary], "gates": Array[Dictionary],
# "floors": Array[Rect2] (indoor floor areas, x/z) }.
# A gate with "opening": true is a doorway or window in a wall; the others
# stand free and need a frame of their own.
static func generate(plan_seed: int) -> Dictionary:
	var rng := RandomNumberGenerator.new()
	rng.seed = plan_seed * 2654435761 + 97
	var boxes: Array[Dictionary] = []
	_classroom_wing(boxes, rng)
	_gym(boxes, rng)
	_grounds(boxes, rng)
	return {
		"boxes": boxes,
		"gates": _course(),
		"floors": [
			Rect2(WING_WEST, WING_NORTH, WING_EAST - WING_WEST, WING_SOUTH - WING_NORTH),
			Rect2(GYM_WEST, GYM_NORTH, GYM_EAST - GYM_WEST, GYM_SOUTH - GYM_NORTH),
		],
	}


static func classroom_centre_x(index: int) -> float:
	return WING_WEST + (index + 0.5) * CLASSROOM_WIDTH


static func _course() -> Array[Dictionary]:
	var corridor_z := 0.5 * (WING_SOUTH + WING_INNER)
	var first_room := classroom_centre_x(0)
	return [
		# Start and finish: a gate standing in the courtyard.
		{"position": Vector3(0.0, 1.8, -7.0), "forward": Vector3(0, 0, -1), "width": 3.2, "height": 2.4},
		# In at the main entrance.
		{"position": Vector3(0.0, 1.35, WING_SOUTH), "forward": Vector3(0, 0, -1), "width": 2.6, "height": 2.7, "opening": true},
		# Left along the corridor, through the fire door.
		{"position": Vector3(-10.0, 1.25, corridor_z), "forward": Vector3(-1, 0, 0), "width": 2.0, "height": 2.5, "opening": true},
		# Into the end classroom.
		{"position": Vector3(first_room, 1.2, WING_INNER), "forward": Vector3(0, 0, -1), "width": 1.6, "height": 2.4, "opening": true},
		# Out of its window.
		{"position": Vector3(first_room + 2.2, 1.7, WING_NORTH), "forward": Vector3(0, 0, -1), "width": 2.0, "height": 1.6, "opening": true},
		# Along the back of the building.
		{"position": Vector3(10.0, 2.6, -32.0), "forward": Vector3(1, 0, 0), "width": 3.2, "height": 2.4},
		# Into the gym through its high window.
		{"position": Vector3(35.0, 4.4, GYM_NORTH), "forward": Vector3(0, 0, 1), "width": 3.5, "height": 2.4, "opening": true},
		# Out of the gym's big door, back to the courtyard.
		{"position": Vector3(GYM_WEST, 1.8, -2.0), "forward": Vector3(-1, 0, 0), "width": 4.5, "height": 3.6, "opening": true},
	]


static func _classroom_wing(boxes: Array[Dictionary], rng: RandomNumberGenerator) -> void:
	var h := WING_HEIGHT
	var corridor_z := 0.5 * (WING_SOUTH + WING_INNER)

	# Courtyard wall: the entrance and a row of windows.
	var south: Array = [[0.0, 2.6, 0.0, 2.7]]
	for x: float in [-18.0, -12.0, -6.0, 6.0, 12.0, 18.0]:
		south.append([x, 2.2, 0.9, 2.6])
	_wall_along_x(boxes, WING_SOUTH, WING_WEST, WING_EAST, h, "wall_out", south)

	# Corridor wall: a door to each classroom.
	var doors: Array = []
	var windows: Array = []
	for room in CLASSROOMS:
		var centre := classroom_centre_x(room)
		doors.append([centre, 1.6, 0.0, 2.4])
		windows.append([centre - 2.2, 2.0, 0.9, 2.5])
		windows.append([centre + 2.2, 2.0, 0.9, 2.5])
	_wall_along_x(boxes, WING_INNER, WING_WEST, WING_EAST, h, "wall_in", doors)
	_wall_along_x(boxes, WING_NORTH, WING_WEST, WING_EAST, h, "wall_out", windows)

	# End walls, each with a door at the end of the corridor.
	for x: float in [WING_WEST, WING_EAST]:
		_wall_along_z(boxes, x, WING_NORTH, WING_SOUTH, h, "wall_out", [[corridor_z, 1.6, 0.0, 2.4]])
	# Walls between the classrooms.
	for room in range(1, CLASSROOMS):
		_wall_along_z(boxes, WING_WEST + room * CLASSROOM_WIDTH, WING_NORTH, WING_INNER, h, "wall_in", [])
	# A fire door across the corridor.
	_wall_along_z(boxes, -10.0, WING_INNER, WING_SOUTH, h, "wall_in", [[corridor_z, 2.0, 0.0, 2.5]])

	# Roof in panels; a few have fallen in.
	_roof(boxes, rng, WING_WEST, WING_EAST, WING_NORTH, WING_SOUTH, h, 4.0, 4.0, 6)

	# Lockers along the corridor wall, between the doors.
	var x := WING_WEST + 0.8
	while x < WING_EAST - 0.8:
		var near_door := false
		for room in CLASSROOMS:
			if absf(x - classroom_centre_x(room)) < 1.5:
				near_door = true
		if not near_door and absf(x + 10.0) > 1.2 and rng.randf() < 0.7:
			_box(boxes, Vector3(x, 0.95, WING_INNER + 0.5 * WALL + 0.24), Vector3(0.9, 1.9, 0.45), "locker")
		x += 0.95

	# Desks left in the classrooms. The first room keeps a clear way from its
	# door to its window, which the course flies.
	for room in CLASSROOMS:
		var centre := classroom_centre_x(room)
		for i in rng.randi_range(4, 7):
			var at := Vector3(centre + rng.randf_range(-3.2, 3.2), 0.0, rng.randf_range(WING_NORTH + 1.0, WING_INNER - 1.0))
			if room == 0 and at.x > centre - 1.4:
				continue
			if absf(at.x - centre) < 1.2 and at.z > WING_INNER - 2.0:
				continue # not in the doorway
			var tipped := rng.randf() < 0.3
			var size := Vector3(0.6, 1.2, 0.75) if tipped else Vector3(1.2, 0.75, 0.6)
			_box(boxes, at + Vector3(0.0, 0.5 * size.y, 0.0), size, "desk", rng.randf_range(0.0, TAU))


static func _gym(boxes: Array[Dictionary], rng: RandomNumberGenerator) -> void:
	var h := GYM_HEIGHT
	_wall_along_z(boxes, GYM_WEST, GYM_NORTH, GYM_SOUTH, h, "wall_out", [[-2.0, 4.5, 0.0, 3.6]])
	_wall_along_z(boxes, GYM_EAST, GYM_NORTH, GYM_SOUTH, h, "wall_out", [[-6.0, 3.0, 3.5, 5.5], [2.0, 3.0, 3.5, 5.5]])
	_wall_along_x(boxes, GYM_NORTH, GYM_WEST, GYM_EAST, h, "wall_out", [[35.0, 3.5, 3.2, 5.6]])
	_wall_along_x(boxes, GYM_SOUTH, GYM_WEST, GYM_EAST, h, "wall_out", [[35.0, 3.0, 0.0, 3.0]])
	_roof(boxes, rng, GYM_WEST, GYM_EAST, GYM_NORTH, GYM_SOUTH, h, 3.5, 4.0, 5)
	# Benches along the east wall, stepped.
	for step in 3:
		_box(boxes, Vector3(GYM_EAST - 0.6 - 0.8 * step, 0.25 + 0.25 * step, 1.0), Vector3(0.8, 0.5 + 0.5 * step, 10.0), "bench")
	# Crates and mats left on the floor, away from the door and the window above.
	for i in rng.randi_range(3, 6):
		var size := Vector3(rng.randf_range(0.8, 1.6), rng.randf_range(0.5, 1.4), rng.randf_range(0.8, 1.6))
		var at := Vector3(rng.randf_range(GYM_WEST + 5.0, GYM_EAST - 4.5), 0.5 * size.y, rng.randf_range(GYM_NORTH + 1.5, GYM_SOUTH - 5.0))
		if at.z > -5.5 and at.z < 1.5:
			continue # the way to the door stays open
		_box(boxes, at, size, "crate", rng.randf_range(0.0, TAU))


static func _grounds(boxes: Array[Dictionary], rng: RandomNumberGenerator) -> void:
	# The outer wall, with the way in on the south side.
	var g := GROUNDS
	_wall_along_x(boxes, g.position.y, g.position.x, g.end.x, 2.2, "fence", [])
	_wall_along_x(boxes, g.end.y, g.position.x, g.end.x, 2.2, "fence", [[0.0, 6.0, 0.0, 2.2]])
	_wall_along_z(boxes, g.position.x, g.position.y, g.end.y, 2.2, "fence", [])
	_wall_along_z(boxes, g.end.x, g.position.y, g.end.y, 2.2, "fence", [])
	# A covered walkway from the entrance towards the gym: a row of pillars to weave through.
	for i in 5:
		_box(boxes, Vector3(7.0 + 4.0 * i, 1.5, -11.0), Vector3(0.4, 3.0, 0.4), "pillar")
	_box(boxes, Vector3(15.0, 3.1, -11.0), Vector3(18.0, 0.2, 3.0), "roof")
	# Two basketball posts on the west side of the courtyard.
	for z: float in [-9.0, 5.0]:
		_box(boxes, Vector3(-14.0, 1.6, z), Vector3(0.15, 3.2, 0.15), "post")
		_box(boxes, Vector3(-14.0, 3.0, z + (0.5 if z < 0.0 else -0.5)), Vector3(1.6, 1.0, 0.08), "board")
	# A flagpole by the entrance and some benches.
	_box(boxes, Vector3(4.5, 4.0, -12.0), Vector3(0.12, 8.0, 0.12), "post")
	for i in rng.randi_range(3, 5):
		var at := Vector3(rng.randf_range(-20.0, 22.0), 0.22, rng.randf_range(2.5, 9.0))
		if absf(at.x) < 3.0:
			continue # not on the pad
		_box(boxes, at, Vector3(1.8, 0.44, 0.5), "bench", rng.randf_range(0.0, TAU))


# A flat roof in panels of about `panel_x` by `panel_z`, `missing` of them gone.
static func _roof(boxes: Array[Dictionary], rng: RandomNumberGenerator, west: float, east: float, north: float, south: float,
		height: float, panel_x: float, panel_z: float, missing: int) -> void:
	var columns := maxi(1, roundi((east - west) / panel_x))
	var rows := maxi(1, roundi((south - north) / panel_z))
	var gone := {}
	while gone.size() < mini(missing, columns * rows - 1):
		gone[rng.randi() % (columns * rows)] = true
	var size := Vector3((east - west) / columns, 0.25, (south - north) / rows)
	for row in rows:
		for column in columns:
			if gone.has(row * columns + column):
				continue
			_box(boxes, Vector3(west + (column + 0.5) * size.x, height + 0.125, north + (row + 0.5) * size.z), size, "roof")


# A wall along X at `z`, from `from_x` to `to_x`. Openings are
# [centre along the wall, width, bottom, top]; a doorway has bottom 0.
static func _wall_along_x(boxes: Array[Dictionary], z: float, from_x: float, to_x: float, height: float, kind: String, openings: Array) -> void:
	for piece in _wall_pieces(from_x, to_x, height, openings):
		_box(boxes, Vector3(piece[0], piece[1], z), Vector3(piece[2], piece[3], WALL), kind)


static func _wall_along_z(boxes: Array[Dictionary], x: float, from_z: float, to_z: float, height: float, kind: String, openings: Array) -> void:
	for piece in _wall_pieces(from_z, to_z, height, openings):
		_box(boxes, Vector3(x, piece[1], piece[0]), Vector3(WALL, piece[3], piece[2]), kind)


# Cuts a wall into solid pieces around its openings: [centre along, centre
# height, length, height] each.
static func _wall_pieces(from: float, to: float, height: float, openings: Array) -> Array:
	var sorted := openings.duplicate()
	sorted.sort_custom(func(a: Array, b: Array) -> bool: return a[0] < b[0])
	var pieces: Array = []
	var cursor := from
	for opening in sorted:
		var left: float = opening[0] - 0.5 * opening[1]
		var right: float = opening[0] + 0.5 * opening[1]
		if left > cursor:
			pieces.append([0.5 * (cursor + left), 0.5 * height, left - cursor, height])
		var bottom: float = opening[2]
		var top: float = opening[3]
		if bottom > 0.0:
			pieces.append([opening[0], 0.5 * bottom, opening[1], bottom]) # below a window
		if top < height:
			pieces.append([opening[0], 0.5 * (top + height), opening[1], height - top]) # above the opening
		cursor = right
	if to > cursor:
		pieces.append([0.5 * (cursor + to), 0.5 * height, to - cursor, height])
	return pieces


static func _box(boxes: Array[Dictionary], centre: Vector3, size: Vector3, kind: String, turn := 0.0) -> void:
	boxes.append({"transform": Transform3D(Basis(Vector3.UP, turn), centre), "size": size, "kind": kind})
