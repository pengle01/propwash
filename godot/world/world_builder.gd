class_name WorldBuilder
extends RefCounted

# Builds the map as scene nodes from a seed: ground, start pad, the gate
# course (if any) and scattered trees and buildings, kept clear of the pad and
# of the line between gates. Everything solid is also added to `obstacles`.
# The flight model's ground is the flat plane y = 0, so the ground here is flat.

const FRAME := 0.16 # gate bar thickness, m
const AREA_RADIUS := 260.0 # scenery is scattered within this distance of the pad
const CLEAR_OF_PATH := 9.0 # m kept free on either side of the racing line
const CLEAR_OF_PAD := 14.0

const GATE_IDLE := Color(0.85, 0.85, 0.9)
const GATE_NEXT := Color(1.0, 0.5, 0.05)
const GATE_DONE := Color(0.25, 0.6, 0.3)


# Returns { "root": Node3D, "gate_materials": Array[StandardMaterial3D] }.
static func build(parent: Node3D, world_seed: int, gates: Array[Dictionary], obstacles: Obstacles) -> Dictionary:
	obstacles.clear()
	var root := Node3D.new()
	root.name = "World"
	parent.add_child(root)
	var rng := RandomNumberGenerator.new()
	rng.seed = world_seed * 7919 + 17

	_add_ground(root, world_seed)
	_add_pad(root)
	var gate_materials: Array[StandardMaterial3D] = []
	for i in gates.size():
		gate_materials.append(_add_gate(root, gates[i], i, obstacles))

	# The racing line, which scenery must stay clear of.
	var line: Array[Vector3] = [Vector3.ZERO]
	for gate in gates:
		line.append(gate["position"])
	if not gates.is_empty():
		line.append(gates[0]["position"])

	var tree_count := 110 if gates.is_empty() else 80
	var building_count := 45 if gates.is_empty() else 30
	_add_trees(root, rng, tree_count, line, obstacles)
	_add_buildings(root, rng, building_count, line, obstacles)
	_add_hills(root, rng)
	return {"root": root, "gate_materials": gate_materials}


# Colours the gates: passed, next and still to come.
static func show_progress(gate_materials: Array[StandardMaterial3D], next_gate: int, passed: int) -> void:
	for i in gate_materials.size():
		var color := GATE_IDLE
		if i == next_gate:
			color = GATE_NEXT
		elif i < passed:
			color = GATE_DONE
		gate_materials[i].albedo_color = color
		gate_materials[i].emission = color
		gate_materials[i].emission_energy_multiplier = 1.2 if i == next_gate else 0.15


static func _add_ground(root: Node3D, world_seed: int) -> void:
	var noise := FastNoiseLite.new()
	noise.seed = world_seed
	noise.frequency = 0.02
	noise.fractal_octaves = 4
	var gradient := Gradient.new()
	gradient.set_color(0, Color(0.20, 0.33, 0.17))
	gradient.set_color(1, Color(0.42, 0.52, 0.30))
	var texture := NoiseTexture2D.new()
	texture.noise = noise
	texture.seamless = true
	texture.width = 512
	texture.height = 512
	texture.color_ramp = gradient
	var material := StandardMaterial3D.new()
	material.albedo_texture = texture
	material.uv1_scale = Vector3(60.0, 60.0, 1.0) # a 50 m pattern, so speed over the ground shows
	material.roughness = 1.0
	var plane := PlaneMesh.new()
	plane.size = Vector2(3000.0, 3000.0)
	var ground := MeshInstance3D.new()
	ground.mesh = plane
	ground.material_override = material
	root.add_child(ground)


static func _add_pad(root: Node3D) -> void:
	var disc := CylinderMesh.new()
	disc.top_radius = 1.0
	disc.bottom_radius = 1.0
	disc.height = 0.01
	var pad := MeshInstance3D.new()
	pad.mesh = disc
	pad.material_override = _material(Color(0.15, 0.15, 0.18))
	pad.position.y = 0.005
	root.add_child(pad)
	var line_mesh := BoxMesh.new() # points the way to the first gate
	line_mesh.size = Vector3(0.12, 0.012, 1.4)
	var line := MeshInstance3D.new()
	line.mesh = line_mesh
	line.material_override = _material(Color(0.95, 0.95, 0.95))
	line.position = Vector3(0.0, 0.006, -0.2)
	root.add_child(line)


# A rectangular frame around the opening, on posts down to the ground.
static func _add_gate(root: Node3D, gate: Dictionary, index: int, obstacles: Obstacles) -> StandardMaterial3D:
	var forward: Vector3 = gate["forward"]
	var centre: Vector3 = gate["position"]
	var width: float = gate["width"]
	var height: float = gate["height"]
	var basis := Basis(Vector3.UP, atan2(-forward.x, -forward.z))
	var right := basis.x
	var material := _material(GATE_IDLE)
	material.emission_enabled = true
	var top := centre.y + 0.5 * height + FRAME
	var bottom := centre.y - 0.5 * height

	for side: float in [-1.0, 1.0]:
		var post: Vector3 = centre + right * (side * (0.5 * width + 0.5 * FRAME))
		post.y = 0.5 * top
		_add_box(root, Transform3D(basis, post), Vector3(FRAME, top, FRAME), material, obstacles)
	var top_bar := centre + Vector3(0.0, 0.5 * height + 0.5 * FRAME, 0.0)
	_add_box(root, Transform3D(basis, top_bar), Vector3(width, FRAME, FRAME), material, obstacles)
	if bottom > 0.6:
		var bottom_bar := centre - Vector3(0.0, 0.5 * height + 0.5 * FRAME, 0.0)
		_add_box(root, Transform3D(basis, bottom_bar), Vector3(width, FRAME, FRAME), material, obstacles)

	var number := Label3D.new()
	number.text = "START" if index == 0 else str(index)
	number.font_size = 64
	number.pixel_size = 0.006
	number.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	number.position = centre + Vector3(0.0, 0.5 * height + 0.6, 0.0)
	root.add_child(number)
	return material


static func _add_trees(root: Node3D, rng: RandomNumberGenerator, count: int, line: Array[Vector3], obstacles: Obstacles) -> void:
	var trunk_material := _material(Color(0.36, 0.25, 0.16))
	var crown_materials := [_material(Color(0.16, 0.38, 0.17)), _material(Color(0.22, 0.45, 0.2)), _material(Color(0.3, 0.42, 0.15))]
	for i in count:
		var trunk_height := rng.randf_range(2.0, 5.0)
		var crown_radius := rng.randf_range(1.3, 2.6)
		var spot := _free_spot(rng, line, crown_radius)
		if spot == Vector3.INF:
			continue
		var trunk_mesh := CylinderMesh.new()
		trunk_mesh.top_radius = 0.18
		trunk_mesh.bottom_radius = 0.26
		trunk_mesh.height = trunk_height
		var trunk := MeshInstance3D.new()
		trunk.mesh = trunk_mesh
		trunk.material_override = trunk_material
		trunk.position = spot + Vector3(0.0, 0.5 * trunk_height, 0.0)
		root.add_child(trunk)
		obstacles.add_box(Transform3D(Basis.IDENTITY, trunk.position), Vector3(0.45, trunk_height, 0.45))

		var crown_mesh := SphereMesh.new()
		crown_mesh.radius = crown_radius
		crown_mesh.height = crown_radius * 2.4
		crown_mesh.radial_segments = 12
		crown_mesh.rings = 6
		var crown := MeshInstance3D.new()
		crown.mesh = crown_mesh
		crown.material_override = crown_materials[rng.randi() % crown_materials.size()]
		crown.position = spot + Vector3(0.0, trunk_height + crown_radius * 0.8, 0.0)
		root.add_child(crown)
		# A box that fits inside the crown: brushing the outer leaves is forgiven.
		obstacles.add_box(Transform3D(Basis.IDENTITY, crown.position), Vector3(1.3, 1.6, 1.3) * crown_radius)


static func _add_buildings(root: Node3D, rng: RandomNumberGenerator, count: int, line: Array[Vector3], obstacles: Obstacles) -> void:
	var materials := [_material(Color(0.72, 0.7, 0.66)), _material(Color(0.6, 0.45, 0.38)), _material(Color(0.5, 0.55, 0.62))]
	for i in count:
		var size := Vector3(rng.randf_range(4.0, 12.0), rng.randf_range(3.0, 14.0), rng.randf_range(4.0, 12.0))
		var spot := _free_spot(rng, line, 0.5 * Vector2(size.x, size.z).length())
		if spot == Vector3.INF:
			continue
		var transform := Transform3D(Basis(Vector3.UP, rng.randf_range(0.0, TAU)), spot + Vector3(0.0, 0.5 * size.y, 0.0))
		_add_box(root, transform, size, materials[rng.randi() % materials.size()], obstacles)


# Scenery only: far-off hills, never reached.
static func _add_hills(root: Node3D, rng: RandomNumberGenerator) -> void:
	var material := _material(Color(0.3, 0.42, 0.3))
	for i in 18:
		var angle := TAU * (i + rng.randf_range(-0.3, 0.3)) / 18.0
		var distance := rng.randf_range(800.0, 1100.0)
		var mesh := SphereMesh.new()
		mesh.radius = rng.randf_range(150.0, 320.0)
		mesh.height = rng.randf_range(120.0, 320.0)
		var hill := MeshInstance3D.new()
		hill.mesh = mesh
		hill.material_override = material
		hill.position = Vector3(cos(angle) * distance, 0.0, sin(angle) * distance)
		root.add_child(hill)


# A random place at least `radius` clear of the pad and the racing line, or
# Vector3.INF if none was found.
static func _free_spot(rng: RandomNumberGenerator, line: Array[Vector3], radius: float) -> Vector3:
	for attempt in 12:
		var distance := AREA_RADIUS * sqrt(rng.randf())
		var angle := rng.randf_range(0.0, TAU)
		var spot := Vector3(cos(angle) * distance, 0.0, sin(angle) * distance)
		if spot.length() < CLEAR_OF_PAD + radius:
			continue
		var clear := true
		for i in line.size() - 1:
			if _distance_to_segment(spot, line[i], line[i + 1]) < CLEAR_OF_PATH + radius:
				clear = false
				break
		if clear:
			return spot
	return Vector3.INF


# Horizontal distance from `point` to the segment a-b.
static func _distance_to_segment(point: Vector3, a: Vector3, b: Vector3) -> float:
	var p := Vector2(point.x, point.z)
	var start := Vector2(a.x, a.z)
	var along := Vector2(b.x, b.z) - start
	var t := clampf((p - start).dot(along) / maxf(along.length_squared(), 0.0001), 0.0, 1.0)
	return p.distance_to(start + along * t)


static func _add_box(root: Node3D, transform: Transform3D, size: Vector3, material: Material, obstacles: Obstacles) -> void:
	var mesh := BoxMesh.new()
	mesh.size = size
	var node := MeshInstance3D.new()
	node.mesh = mesh
	node.material_override = material
	node.transform = transform
	root.add_child(node)
	obstacles.add_box(transform, size)


static func _material(color: Color) -> StandardMaterial3D:
	var material := StandardMaterial3D.new()
	material.albedo_color = color
	return material
