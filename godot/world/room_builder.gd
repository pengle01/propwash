class_name RoomBuilder
extends RefCounted

# Builds the indoor room of RoomCourse as scene nodes: floor, walls, ceiling
# with lights, the hoops and the boxes. Walls, ceiling, hoops and boxes are
# added to `obstacles`; the floor is the flight model's ground (y = 0).

const WALL := 0.12 # wall thickness, m
const FLOOR_SHADER := preload("res://world/shaders/floor.gdshader")
const BOX_COLORS: Array[Color] = [
	Color(0.72, 0.56, 0.36), Color(0.66, 0.50, 0.32), # cardboard
	Color(0.16, 0.42, 0.75), Color(0.85, 0.25, 0.2), Color(0.95, 0.75, 0.15), Color(0.2, 0.6, 0.35),
]


# Returns { "root": Node3D, "gate_materials": Array[ShaderMaterial],
# "bounds": AABB (the inside of the room), "landing": Vector3 (centre of the
# landing box's top), "landing_material": StandardMaterial3D (its marking) }.
static func build(parent: Node3D, world_seed: int, layout: Dictionary, obstacles: Obstacles) -> Dictionary:
	obstacles.clear()
	var root := Node3D.new()
	root.name = "World"
	parent.add_child(root)
	var rng := RandomNumberGenerator.new()
	rng.seed = world_seed * 31 + 5
	var room := RoomCourse.bounds()
	var centre := room.get_center()
	var size := room.size

	# Floor and ceiling.
	var floor_material := ShaderMaterial.new()
	floor_material.shader = FLOOR_SHADER
	var floor_mesh := PlaneMesh.new()
	floor_mesh.size = Vector2(size.x, size.z)
	var floor_node := MeshInstance3D.new()
	floor_node.mesh = floor_mesh
	floor_node.material_override = floor_material
	floor_node.position = Vector3(centre.x, 0.0, centre.z)
	root.add_child(floor_node)
	var white := WorldBuilder._material(Color(0.93, 0.93, 0.91))
	WorldBuilder._add_box(root, Transform3D(Basis.IDENTITY, Vector3(centre.x, size.y + 0.5 * WALL, centre.z)),
			Vector3(size.x + 2.0 * WALL, WALL, size.z + 2.0 * WALL), white, obstacles)

	# Walls: three pale, one coloured, so it is easy to tell which way is which.
	var pale := WorldBuilder._material(Color(0.86, 0.85, 0.80))
	var accent := WorldBuilder._material(Color(0.36, 0.52, 0.62))
	var skirting := WorldBuilder._material(Color(0.25, 0.24, 0.23))
	var half_x := 0.5 * size.x
	var half_z := 0.5 * size.z
	var walls := [ # [offset from the centre, size, material]
		[Vector3(0.0, 0.0, -half_z - 0.5 * WALL), Vector3(size.x + 2.0 * WALL, size.y, WALL), accent], # ahead of the pad
		[Vector3(0.0, 0.0, half_z + 0.5 * WALL), Vector3(size.x + 2.0 * WALL, size.y, WALL), pale],
		[Vector3(-half_x - 0.5 * WALL, 0.0, 0.0), Vector3(WALL, size.y, size.z), pale],
		[Vector3(half_x + 0.5 * WALL, 0.0, 0.0), Vector3(WALL, size.y, size.z), pale],
	]
	for wall in walls:
		var offset: Vector3 = wall[0]
		var wall_size: Vector3 = wall[1]
		var at := Vector3(centre.x, 0.5 * size.y, centre.z) + offset
		WorldBuilder._add_box(root, Transform3D(Basis.IDENTITY, at), wall_size, wall[2], obstacles)
		# Skirting board along the foot of the wall, for looks.
		var inward := -offset.normalized() * (0.5 * WALL + 0.008)
		var board := Vector3(wall_size.x, 0.08, 0.016) if wall_size.z == WALL else Vector3(0.016, 0.08, wall_size.z)
		WorldBuilder._add_plain_box(root, Transform3D(Basis.IDENTITY, Vector3(at.x, 0.04, at.z) + inward), board, skirting)
	# A door on the wall behind the pad.
	var door := WorldBuilder._material(Color(0.45, 0.32, 0.22))
	WorldBuilder._add_plain_box(root, Transform3D(Basis.IDENTITY, Vector3(centre.x - 0.7, 1.0, centre.z + half_z - 0.01)), Vector3(0.85, 2.0, 0.02), door)

	# Two ceiling light panels.
	var panel := StandardMaterial3D.new()
	panel.albedo_color = Color.WHITE
	panel.emission_enabled = true
	panel.emission = Color(1.0, 0.97, 0.9)
	panel.emission_energy_multiplier = 2.5
	for side: float in [-1.0, 1.0]:
		var at := Vector3(centre.x + side * 0.7, size.y - 0.015, centre.z)
		WorldBuilder._add_plain_box(root, Transform3D(Basis.IDENTITY, at), Vector3(0.6, 0.03, 1.2), panel)
		var light := OmniLight3D.new()
		light.position = at - Vector3(0.0, 0.15, 0.0)
		light.omni_range = 6.0
		light.light_energy = 1.3
		light.light_color = Color(1.0, 0.97, 0.9)
		light.shadow_enabled = side < 0.0 # one shadow is enough to ground the boxes
		root.add_child(light)

	# A small launch pad with an arrow.
	WorldBuilder._add_disc(root, 0.16, 0.006, WorldBuilder._material(Color(0.2, 0.2, 0.22)))
	WorldBuilder._add_plain_box(root, Transform3D(Basis.IDENTITY, Vector3(0.0, 0.008, -0.03)), Vector3(0.03, 0.004, 0.2), WorldBuilder._material(Color(0.95, 0.5, 0.1)))

	# Boxes.
	var box_materials: Array[StandardMaterial3D] = []
	for color in BOX_COLORS:
		var material := WorldBuilder._material(color)
		material.roughness = 0.85
		box_materials.append(material)
	var cube := Vector3.ONE * RoomCourse.BOX
	for box: Vector3 in layout["boxes"]:
		var turn := Basis(Vector3.UP, rng.randf_range(-0.12, 0.12)) # not perfectly squared up
		WorldBuilder._add_box(root, Transform3D(turn, box), cube, box_materials[rng.randi() % box_materials.size()], obstacles)

	# Hoops.
	var gate_materials: Array[ShaderMaterial] = []
	var gates: Array = layout["gates"]
	for i in gates.size():
		gate_materials.append(_add_hoop(root, gates[i], i, obstacles))
	# The landing box: a marked plate on its top.
	var landing: Vector3 = layout["landing"]
	var plate := StandardMaterial3D.new()
	plate.emission_enabled = true
	show_landing(plate, false)
	WorldBuilder._add_plain_box(root, Transform3D(Basis.IDENTITY, landing + Vector3(0.0, 0.003, 0.0)), Vector3(0.3, 0.006, 0.3), plate)
	var cross := WorldBuilder._material(Color(0.95, 0.95, 0.9))
	for turn: float in [0.25 * PI, -0.25 * PI]:
		WorldBuilder._add_plain_box(root, Transform3D(Basis(Vector3.UP, turn), landing + Vector3(0.0, 0.007, 0.0)), Vector3(0.3, 0.002, 0.03), cross)
	var sign := Label3D.new()
	sign.text = "LAND"
	sign.font_size = 48
	sign.pixel_size = 0.0016
	sign.outline_size = 12
	sign.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	sign.position = landing + Vector3(0.0, 0.35, 0.0)
	root.add_child(sign)
	return {"root": root, "gate_materials": gate_materials, "bounds": room, "landing": landing, "landing_material": plate}


# The landing plate: green, and glowing once it is what the pilot is aiming for.
static func show_landing(plate: StandardMaterial3D, is_next: bool) -> void:
	plate.albedo_color = Color(1.0, 0.45, 0.02) if is_next else Color(0.15, 0.6, 0.25)
	plate.emission = plate.albedo_color
	plate.emission_energy_multiplier = 1.6 if is_next else 0.15


# A ring standing upright, facing along the gate's flying direction. For the
# crash test the ring is a chain of short boxes.
static func _add_hoop(root: Node3D, gate: Dictionary, index: int, obstacles: Obstacles) -> ShaderMaterial:
	var forward: Vector3 = gate["forward"]
	var centre: Vector3 = gate["position"]
	var inner: float = 0.5 * gate["width"]
	var tube := RoomCourse.TUBE
	var right := forward.cross(Vector3.UP)
	var material := ShaderMaterial.new()
	material.shader = WorldBuilder.GATE_SHADER

	var mesh := TorusMesh.new() # lies flat: its axis is +Y
	mesh.inner_radius = inner
	mesh.outer_radius = inner + tube
	mesh.rings = 40
	mesh.ring_segments = 10
	var ring := MeshInstance3D.new()
	ring.mesh = mesh
	ring.material_override = material
	ring.transform = Transform3D(Basis(right, forward, Vector3.UP), centre) # axis along the flying direction
	root.add_child(ring)

	var middle := inner + 0.5 * tube
	var segments := 16
	var length := 2.0 * (inner + tube) * tan(PI / segments)
	for s in segments:
		var angle := TAU * s / segments
		var radial := right * cos(angle) + Vector3.UP * sin(angle)
		var tangent := -right * sin(angle) + Vector3.UP * cos(angle)
		obstacles.add_box(Transform3D(Basis(tangent, radial, forward), centre + radial * middle), Vector3(length, tube, tube))

	var number := Label3D.new()
	number.text = "START" if index == 0 else str(index)
	number.font_size = 48
	number.pixel_size = 0.0016
	number.outline_size = 12
	number.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	number.position = centre + Vector3(0.0, inner + tube + 0.07, 0.0)
	root.add_child(number)
	return material
