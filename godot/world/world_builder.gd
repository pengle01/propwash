class_name WorldBuilder
extends RefCounted

# Builds the map as scene nodes from a seed: sky and sun, ground, start pad,
# the gate course (if any) and scattered trees and buildings, kept clear of
# the pad and of the line between gates. Everything solid is also added to
# `obstacles`. The flight model's ground is the flat plane y = 0, so the
# ground here is flat. Everything is generated; there are no art assets.

const FRAME := 0.16 # gate bar thickness, m
const AREA_RADIUS := 260.0 # scenery is scattered within this distance of the pad
const CLEAR_OF_PATH := 9.0 # m kept free on either side of the racing line
const CLEAR_OF_PAD := 14.0
const GRASS_CHUNK := 60.0 # m; grass is drawn only in the chunks near the camera
const GRASS_PER_CHUNK := 900
const FLOWERS_PER_CHUNK := 260

const GATE_IDLE := Color(0.82, 0.84, 0.92)
const GATE_NEXT := Color(1.0, 0.45, 0.02)
const GATE_DONE := Color(0.2, 0.62, 0.3)

const QUALITY_NAMES: Array[String] = ["Low", "Medium", "High"]

const SKY_SHADER := preload("res://world/shaders/sky.gdshader")
const GROUND_SHADER := preload("res://world/shaders/ground.gdshader")
const BUILDING_SHADER := preload("res://world/shaders/building.gdshader")
const GATE_SHADER := preload("res://world/shaders/gate.gdshader")
const HILL_SHADER := preload("res://world/shaders/hill.gdshader")


# Sun, sky and post-processing. Returns { "sun": DirectionalLight3D,
# "environment": Environment }; pass it to apply_quality().
static func build_environment(parent: Node3D) -> Dictionary:
	var sun := DirectionalLight3D.new()
	sun.rotation_degrees = Vector3(-42.0, 40.0, 0.0)
	sun.light_color = Color(1.0, 0.95, 0.86)
	sun.light_energy = 1.35
	sun.shadow_enabled = true
	sun.shadow_blur = 1.3
	sun.directional_shadow_blend_splits = true
	parent.add_child(sun)

	var clouds := FastNoiseLite.new()
	clouds.noise_type = FastNoiseLite.TYPE_SIMPLEX_SMOOTH
	clouds.frequency = 0.007
	clouds.fractal_octaves = 5
	var cloud_texture := NoiseTexture2D.new()
	cloud_texture.noise = clouds
	cloud_texture.seamless = true
	cloud_texture.width = 512
	cloud_texture.height = 512
	var sky_material := ShaderMaterial.new()
	sky_material.shader = SKY_SHADER
	sky_material.set_shader_parameter("cloud_noise", cloud_texture)
	var sky := Sky.new()
	sky.sky_material = sky_material
	sky.process_mode = Sky.PROCESS_MODE_QUALITY

	var environment := Environment.new()
	environment.background_mode = Environment.BG_SKY
	environment.sky = sky
	environment.ambient_light_source = Environment.AMBIENT_SOURCE_SKY
	environment.ambient_light_energy = 0.9
	environment.reflected_light_source = Environment.REFLECTION_SOURCE_SKY
	environment.tonemap_mode = Environment.TONE_MAPPER_ACES
	environment.tonemap_white = 6.0
	environment.adjustment_enabled = true
	environment.adjustment_saturation = 1.1
	environment.adjustment_contrast = 1.04
	# Haze: distant things fade towards the horizon colour.
	environment.fog_enabled = true
	environment.fog_light_color = Color(0.70, 0.80, 0.90)
	environment.fog_density = 0.0009
	environment.fog_sky_affect = 0.0
	environment.fog_aerial_perspective = 0.6
	environment.glow_intensity = 0.5
	environment.glow_bloom = 0.04
	environment.glow_hdr_threshold = 1.15
	environment.ssao_radius = 1.6
	environment.ssao_intensity = 1.6
	var world_environment := WorldEnvironment.new()
	world_environment.environment = environment
	parent.add_child(world_environment)
	return {"sun": sun, "environment": environment}


# 0 = low (fastest), 1 = medium, 2 = high.
static func apply_quality(lighting: Dictionary, viewport: Viewport, quality: int) -> void:
	var sun: DirectionalLight3D = lighting["sun"]
	var environment: Environment = lighting["environment"]
	# Measured on integrated graphics at 1080p: bloom and 2x MSAA cost about
	# 2 ms a frame each; grass and the longer shadow range cost almost nothing.
	viewport.msaa_3d = [Viewport.MSAA_DISABLED, Viewport.MSAA_2X, Viewport.MSAA_4X][quality]
	viewport.use_debanding = quality > 0
	environment.glow_enabled = quality > 1
	environment.ssao_enabled = quality > 1
	sun.directional_shadow_mode = DirectionalLight3D.SHADOW_PARALLEL_4_SPLITS
	sun.directional_shadow_max_distance = [140.0, 140.0, 220.0][quality]
	RenderingServer.directional_soft_shadow_filter_set_quality(
			[RenderingServer.SHADOW_QUALITY_SOFT_VERY_LOW, RenderingServer.SHADOW_QUALITY_SOFT_LOW, RenderingServer.SHADOW_QUALITY_SOFT_MEDIUM][quality])


# Returns { "root": Node3D, "gate_materials": Array[ShaderMaterial], "grass": Node3D }.
static func build(parent: Node3D, world_seed: int, gates: Array[Dictionary], obstacles: Obstacles) -> Dictionary:
	obstacles.clear()
	var root := Node3D.new()
	root.name = "World"
	parent.add_child(root)
	var rng := RandomNumberGenerator.new()
	rng.seed = world_seed * 7919 + 17

	_add_ground(root, world_seed)
	_add_pad(root)
	var gate_materials: Array[ShaderMaterial] = []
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
	_add_rocks(root, rng)
	_add_hills(root, rng, world_seed)
	_add_cones(root, line, gates)
	var grass := _add_grass(root, rng)
	return {"root": root, "gate_materials": gate_materials, "grass": grass}


# Colours the gates: passed, next and still to come.
static func show_progress(gate_materials: Array, next_gate: int, passed: int, idle := GATE_IDLE) -> void:
	for i in gate_materials.size():
		var color := idle
		if i == next_gate:
			color = GATE_NEXT
		elif i < passed:
			color = GATE_DONE
		var material: ShaderMaterial = gate_materials[i]
		material.set_shader_parameter("color", color)
		material.set_shader_parameter("glow", 1.6 if i == next_gate else 0.12)


static func _add_ground(root: Node3D, world_seed: int) -> void:
	var noise := FastNoiseLite.new()
	noise.seed = world_seed
	noise.noise_type = FastNoiseLite.TYPE_SIMPLEX_SMOOTH
	noise.frequency = 0.012
	noise.fractal_octaves = 5
	var texture := NoiseTexture2D.new()
	texture.noise = noise
	texture.seamless = true
	texture.width = 512
	texture.height = 512
	texture.generate_mipmaps = true
	var bump_noise := FastNoiseLite.new()
	bump_noise.seed = world_seed + 5
	bump_noise.frequency = 0.03
	bump_noise.fractal_octaves = 4
	var bumps := NoiseTexture2D.new()
	bumps.noise = bump_noise
	bumps.seamless = true
	bumps.as_normal_map = true
	bumps.bump_strength = 6.0
	bumps.width = 512
	bumps.height = 512
	bumps.generate_mipmaps = true
	var material := ShaderMaterial.new()
	material.shader = GROUND_SHADER
	material.set_shader_parameter("noise", texture)
	material.set_shader_parameter("bumps", bumps)
	var plane := PlaneMesh.new()
	plane.size = Vector2(4000.0, 4000.0)
	var ground := MeshInstance3D.new()
	ground.mesh = plane
	ground.material_override = material
	ground.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	root.add_child(ground)


# A round launch pad with a ring and a stripe pointing at the first gate.
static func _add_pad(root: Node3D) -> void:
	var concrete := _material(Color(0.33, 0.34, 0.36))
	concrete.roughness = 0.9
	var paint := _material(Color(0.95, 0.93, 0.85))
	var accent := _material(Color(0.95, 0.45, 0.05))
	_add_disc(root, 1.3, 0.012, concrete)
	_add_disc(root, 1.12, 0.016, accent)
	_add_disc(root, 1.02, 0.02, concrete)
	var stripe_mesh := BoxMesh.new()
	stripe_mesh.size = Vector3(0.12, 0.004, 1.2)
	var stripe := MeshInstance3D.new()
	stripe.mesh = stripe_mesh
	stripe.material_override = paint
	stripe.position = Vector3(0.0, 0.021, -0.25)
	root.add_child(stripe)
	for side: float in [-1.0, 1.0]: # arrow head
		var barb_mesh := BoxMesh.new()
		barb_mesh.size = Vector3(0.1, 0.004, 0.42)
		var barb := MeshInstance3D.new()
		barb.mesh = barb_mesh
		barb.material_override = paint
		barb.position = Vector3(side * 0.13, 0.021, -0.72)
		barb.rotation.y = side * 0.7
		root.add_child(barb)


static func _add_disc(root: Node3D, radius: float, height: float, material: Material) -> void:
	var mesh := CylinderMesh.new()
	mesh.top_radius = radius
	mesh.bottom_radius = radius
	mesh.height = height
	mesh.radial_segments = 48
	var disc := MeshInstance3D.new()
	disc.mesh = mesh
	disc.material_override = material
	disc.position.y = 0.5 * height
	root.add_child(disc)


# A striped rectangular frame around the opening, on posts down to the ground.
static func _add_gate(root: Node3D, gate: Dictionary, index: int, obstacles: Obstacles) -> ShaderMaterial:
	var forward: Vector3 = gate["forward"]
	var centre: Vector3 = gate["position"]
	var width: float = gate["width"]
	var height: float = gate["height"]
	var basis := Basis(Vector3.UP, atan2(-forward.x, -forward.z))
	var right := basis.x
	var material := ShaderMaterial.new()
	material.shader = GATE_SHADER
	var top := centre.y + 0.5 * height + FRAME
	var bottom := centre.y - 0.5 * height
	var foot_material := _material(Color(0.12, 0.12, 0.14))
	_prepare_meshes()

	for side: float in [-1.0, 1.0]:
		var post: Vector3 = centre + right * (side * (0.5 * width + 0.5 * FRAME))
		post.y = 0.5 * top
		_add_box(root, Transform3D(basis, post), Vector3(FRAME, top, FRAME), material, obstacles)
		# Feet are for looks only: too low to count as a crash.
		var foot := MeshInstance3D.new()
		foot.mesh = _unit_box
		foot.material_override = foot_material
		foot.transform = Transform3D(basis, Vector3(post.x, 0.04, post.z)).scaled_local(Vector3(0.5, 0.08, 0.9))
		root.add_child(foot)
	var top_bar := centre + Vector3(0.0, 0.5 * height + 0.5 * FRAME, 0.0)
	_add_box(root, Transform3D(basis, top_bar), Vector3(width, FRAME, FRAME), material, obstacles)
	if bottom > 0.6:
		var bottom_bar := centre - Vector3(0.0, 0.5 * height + 0.5 * FRAME, 0.0)
		_add_box(root, Transform3D(basis, bottom_bar), Vector3(width, FRAME, FRAME), material, obstacles)

	# A mast and pennant on each post; the pennant takes the gate's colour.
	var mast_material := _material(Color(0.2, 0.2, 0.22))
	for side: float in [-1.0, 1.0]:
		var foot_of_mast: Vector3 = centre + right * (side * (0.5 * width + 0.5 * FRAME))
		foot_of_mast.y = top
		_add_plain_box(root, Transform3D(basis, foot_of_mast + Vector3(0.0, 0.35, 0.0)), Vector3(0.03, 0.7, 0.03), mast_material)
		_add_plain_box(root, Transform3D(basis, foot_of_mast + Vector3(0.0, 0.55, 0.0) + right * (side * 0.24)), Vector3(0.45, 0.26, 0.015), material)
	if index == 0:
		# Chequered start line on the ground under the gate.
		var white := _material(Color(0.93, 0.93, 0.9))
		var black := _material(Color(0.06, 0.06, 0.07))
		var columns := int(round(width / 0.4))
		for row in 2:
			for column in columns:
				var place := centre + right * ((column - 0.5 * (columns - 1)) * 0.4) + forward * ((row - 0.5) * 0.4)
				place.y = 0.006
				_add_plain_box(root, Transform3D(basis, place), Vector3(0.4, 0.01, 0.4), white if (row + column) % 2 == 0 else black)

	var number := Label3D.new()
	number.text = "START" if index == 0 else str(index)
	number.font_size = 64
	number.pixel_size = 0.006
	number.outline_size = 16
	number.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	number.position = centre + Vector3(0.0, 0.5 * height + 0.6, 0.0)
	root.add_child(number)
	return material


static var _trunk_mesh: CylinderMesh
static var _blob_mesh: SphereMesh
static var _cone_mesh: CylinderMesh
static var _unit_box: BoxMesh
static var _prism_mesh: PrismMesh


# Unit-sized meshes, shared and scaled per node so the renderer can batch them.
static func _prepare_meshes() -> void:
	if _trunk_mesh != null:
		return
	_trunk_mesh = CylinderMesh.new()
	_trunk_mesh.top_radius = 0.65
	_trunk_mesh.bottom_radius = 1.0
	_trunk_mesh.height = 1.0
	_trunk_mesh.radial_segments = 8
	_trunk_mesh.rings = 1
	_blob_mesh = SphereMesh.new()
	_blob_mesh.radius = 1.0
	_blob_mesh.height = 2.0
	_blob_mesh.radial_segments = 14
	_blob_mesh.rings = 7
	_cone_mesh = CylinderMesh.new()
	_cone_mesh.top_radius = 0.0
	_cone_mesh.bottom_radius = 1.0
	_cone_mesh.height = 1.0
	_cone_mesh.radial_segments = 10
	_cone_mesh.rings = 1
	_unit_box = BoxMesh.new()
	_prism_mesh = PrismMesh.new()


static func _add_mesh(root: Node3D, mesh: Mesh, material: Material, position: Vector3, scale: Vector3) -> void:
	var node := MeshInstance3D.new()
	node.mesh = mesh
	node.material_override = material
	node.position = position
	node.scale = scale
	root.add_child(node)


static func _add_trees(root: Node3D, rng: RandomNumberGenerator, count: int, line: Array[Vector3], obstacles: Obstacles) -> void:
	_prepare_meshes()
	var bark := _material(Color(0.30, 0.21, 0.14))
	bark.roughness = 1.0
	var leaves: Array[StandardMaterial3D] = []
	for color in [Color(0.13, 0.33, 0.12), Color(0.19, 0.42, 0.15), Color(0.29, 0.44, 0.13), Color(0.36, 0.40, 0.11)]:
		var leaf := _material(color)
		leaf.roughness = 0.95
		leaves.append(leaf)
	var needles := [_material(Color(0.08, 0.24, 0.14)), _material(Color(0.11, 0.29, 0.16))]

	for i in count:
		if rng.randf() < 0.35:
			# Conifer: a short trunk and three stacked cones.
			var height := rng.randf_range(5.0, 10.0)
			var radius := height * rng.randf_range(0.2, 0.27)
			var spot := _free_spot(rng, line, radius)
			if spot == Vector3.INF:
				continue
			var material: Material = needles[rng.randi() % needles.size()]
			var trunk_height := height * 0.2
			_add_mesh(root, _trunk_mesh, bark, spot + Vector3(0.0, 0.5 * trunk_height, 0.0), Vector3(0.16, trunk_height, 0.16))
			obstacles.add_box(Transform3D(Basis.IDENTITY, spot + Vector3(0.0, 0.5 * trunk_height, 0.0)), Vector3(0.3, trunk_height, 0.3))
			for tier in 3:
				var tier_radius := radius * (1.0 - 0.27 * tier)
				var tier_height := height * 0.42
				var base := trunk_height + tier * height * 0.22
				_add_mesh(root, _cone_mesh, material, spot + Vector3(0.0, base + 0.5 * tier_height, 0.0), Vector3(tier_radius, tier_height, tier_radius))
				# A box around the thick lower half of each cone.
				obstacles.add_box(Transform3D(Basis.IDENTITY, spot + Vector3(0.0, base + 0.22 * tier_height, 0.0)),
						Vector3(tier_radius, 0.44 * tier_height, tier_radius))
		else:
			# Broadleaf: trunk and a crown of overlapping blobs.
			var trunk_height := rng.randf_range(2.0, 5.0)
			var crown_radius := rng.randf_range(1.3, 2.6)
			var spot := _free_spot(rng, line, crown_radius)
			if spot == Vector3.INF:
				continue
			var material := leaves[rng.randi() % leaves.size()]
			var trunk_centre := spot + Vector3(0.0, 0.5 * trunk_height, 0.0)
			_add_mesh(root, _trunk_mesh, bark, trunk_centre, Vector3(0.24, trunk_height + 0.6, 0.24))
			obstacles.add_box(Transform3D(Basis.IDENTITY, trunk_centre), Vector3(0.45, trunk_height, 0.45))
			var crown_centre := spot + Vector3(0.0, trunk_height + crown_radius * 0.75, 0.0)
			_add_mesh(root, _blob_mesh, material, crown_centre, Vector3(1.0, 0.85, 1.0) * crown_radius)
			for blob in 3:
				var angle := TAU * (blob + rng.randf()) / 3.0
				var offset := Vector3(cos(angle), rng.randf_range(-0.25, 0.35), sin(angle)) * crown_radius * 0.6
				_add_mesh(root, _blob_mesh, leaves[rng.randi() % leaves.size()] if rng.randf() < 0.3 else material,
						crown_centre + offset, Vector3.ONE * crown_radius * rng.randf_range(0.5, 0.7))
			# A box that fits inside the crown: brushing the outer leaves is forgiven.
			obstacles.add_box(Transform3D(Basis.IDENTITY, crown_centre), Vector3(1.3, 1.2, 1.3) * crown_radius)


static func _add_buildings(root: Node3D, rng: RandomNumberGenerator, count: int, line: Array[Vector3], obstacles: Obstacles) -> void:
	_prepare_meshes()
	var material := ShaderMaterial.new()
	material.shader = BUILDING_SHADER
	var roofs := [_material(Color(0.52, 0.22, 0.16)), _material(Color(0.25, 0.26, 0.29)), _material(Color(0.40, 0.30, 0.22))]
	var slab := _material(Color(0.30, 0.30, 0.32))
	var unit_material := _material(Color(0.62, 0.64, 0.66))
	unit_material.metallic = 0.5
	unit_material.roughness = 0.5
	var colors := [Color(0.74, 0.71, 0.66), Color(0.62, 0.42, 0.33), Color(0.50, 0.56, 0.63), Color(0.78, 0.74, 0.60), Color(0.55, 0.55, 0.53)]
	for i in count:
		var size := Vector3(rng.randf_range(5.0, 13.0), rng.randf_range(3.5, 15.0), rng.randf_range(5.0, 13.0))
		var spot := _free_spot(rng, line, 0.5 * Vector2(size.x, size.z).length())
		if spot == Vector3.INF:
			continue
		var transform := Transform3D(Basis(Vector3.UP, rng.randf_range(0.0, TAU)), spot + Vector3(0.0, 0.5 * size.y, 0.0))
		var node := MeshInstance3D.new()
		node.mesh = _unit_box
		node.material_override = material
		node.transform = transform.scaled_local(size)
		node.set_instance_shader_parameter("wall_color", colors[rng.randi() % colors.size()])
		node.set_instance_shader_parameter("variant", rng.randf())
		root.add_child(node)
		obstacles.add_box(transform, size)

		var top := Transform3D(transform.basis, spot + Vector3(0.0, size.y, 0.0))
		if size.y < 7.5:
			# A low building gets a pitched, tiled roof.
			var roof_height := rng.randf_range(1.6, 2.8)
			var roof := MeshInstance3D.new()
			roof.mesh = _prism_mesh
			roof.material_override = roofs[rng.randi() % roofs.size()]
			roof.transform = top.translated_local(Vector3(0.0, 0.5 * roof_height, 0.0)).scaled_local(Vector3(size.x + 0.7, roof_height, size.z + 0.7))
			root.add_child(roof)
			# Two stacked boxes stand in for the triangle in the crash test.
			obstacles.add_box(top.translated_local(Vector3(0.0, 0.25 * roof_height, 0.0)), Vector3(0.75 * size.x, 0.5 * roof_height, size.z))
			obstacles.add_box(top.translated_local(Vector3(0.0, 0.75 * roof_height, 0.0)), Vector3(0.28 * size.x, 0.5 * roof_height, size.z))
		else:
			# A tall one gets a roof slab and a couple of rooftop units.
			_add_box(root, top.translated_local(Vector3(0.0, 0.12, 0.0)), Vector3(size.x + 0.5, 0.24, size.z + 0.5), slab, obstacles)
			for unit in 1 + rng.randi() % 2:
				var unit_size := Vector3(rng.randf_range(1.2, 2.6), rng.randf_range(0.9, 2.2), rng.randf_range(1.2, 2.6))
				var offset := Vector3(rng.randf_range(-0.3, 0.3) * size.x, 0.24 + 0.5 * unit_size.y, rng.randf_range(-0.3, 0.3) * size.z)
				_add_box(root, top.translated_local(offset), unit_size, unit_material, obstacles)


# Small orange cones on the ground along the racing line, to show the way to
# the next gate. Too low to count as a crash.
static func _add_cones(root: Node3D, line: Array[Vector3], gates: Array[Dictionary]) -> void:
	if gates.is_empty():
		return
	_prepare_meshes()
	var places: Array[Vector3] = []
	for i in range(1, line.size() - 1): # from the first gate round to it again
		var from := Vector3(line[i].x, 0.0, line[i].z)
		var to := Vector3(line[i + 1].x, 0.0, line[i + 1].z)
		var length := from.distance_to(to)
		var count := int(length / 7.0)
		for step in range(1, count):
			places.append(from.lerp(to, float(step) / count))
	var multimesh := MultiMesh.new()
	multimesh.transform_format = MultiMesh.TRANSFORM_3D
	multimesh.mesh = _cone_mesh
	multimesh.instance_count = places.size()
	for i in places.size():
		multimesh.set_instance_transform(i, Transform3D(Basis.from_scale(Vector3(0.13, 0.42, 0.13)), places[i] + Vector3(0.0, 0.21, 0.0)))
	var node := MultiMeshInstance3D.new()
	node.multimesh = multimesh
	node.material_override = _material(Color(1.0, 0.36, 0.05))
	root.add_child(node)


# Small stones, too low to hit: detail for the eye when flying low.
static func _add_rocks(root: Node3D, rng: RandomNumberGenerator) -> void:
	var mesh := SphereMesh.new()
	mesh.radius = 1.0
	mesh.height = 1.3
	mesh.radial_segments = 7
	mesh.rings = 4
	var multimesh := MultiMesh.new()
	multimesh.transform_format = MultiMesh.TRANSFORM_3D
	multimesh.mesh = mesh
	multimesh.instance_count = 500
	for i in multimesh.instance_count:
		var distance := AREA_RADIUS * sqrt(rng.randf())
		var angle := rng.randf_range(0.0, TAU)
		var size := rng.randf_range(0.06, 0.28)
		if distance < 2.0:
			distance += 2.0
		var basis := Basis(Vector3.UP, rng.randf_range(0.0, TAU)).scaled(Vector3(size * rng.randf_range(0.8, 1.6), size * 0.7, size))
		multimesh.set_instance_transform(i, Transform3D(basis, Vector3(cos(angle) * distance, size * 0.2, sin(angle) * distance)))
	var node := MultiMeshInstance3D.new()
	node.multimesh = multimesh
	var material := _material(Color(0.47, 0.46, 0.44))
	material.roughness = 1.0
	node.material_override = material
	root.add_child(node)


# Grass tufts in square chunks; a chunk is drawn only when the camera is near.
static func _add_grass(root: Node3D, rng: RandomNumberGenerator) -> Node3D:
	var grass := Node3D.new()
	grass.name = "Grass"
	root.add_child(grass)
	var mesh := _tuft_mesh()
	var flower_mesh := _flower_mesh()
	var material := StandardMaterial3D.new()
	material.vertex_color_use_as_albedo = true
	material.vertex_color_is_srgb = true
	material.cull_mode = BaseMaterial3D.CULL_DISABLED
	material.roughness = 1.0
	var half := int(ceil(AREA_RADIUS / GRASS_CHUNK))
	for cx in range(-half, half):
		for cz in range(-half, half):
			var origin := Vector3((cx + 0.5) * GRASS_CHUNK, 0.0, (cz + 0.5) * GRASS_CHUNK)
			var multimesh := MultiMesh.new()
			multimesh.transform_format = MultiMesh.TRANSFORM_3D
			multimesh.mesh = mesh
			multimesh.instance_count = GRASS_PER_CHUNK
			for i in GRASS_PER_CHUNK:
				var place := Vector3(rng.randf_range(-0.5, 0.5) * GRASS_CHUNK, 0.0, rng.randf_range(-0.5, 0.5) * GRASS_CHUNK)
				var size := rng.randf_range(0.5, 1.2)
				if (origin + place).length() < 1.4:
					size = 0.0 # none on the pad
				multimesh.set_instance_transform(i, Transform3D(Basis(Vector3.UP, rng.randf_range(0.0, TAU)).scaled(Vector3.ONE * size), place))
			var chunk := MultiMeshInstance3D.new()
			chunk.multimesh = multimesh
			chunk.material_override = material
			chunk.position = origin
			chunk.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
			chunk.visibility_range_end = 75.0
			chunk.visibility_range_end_margin = 15.0
			chunk.visibility_range_fade_mode = GeometryInstance3D.VISIBILITY_RANGE_FADE_SELF
			grass.add_child(chunk)

			var flowers := MultiMesh.new()
			flowers.transform_format = MultiMesh.TRANSFORM_3D
			flowers.mesh = flower_mesh
			flowers.instance_count = FLOWERS_PER_CHUNK
			for i in FLOWERS_PER_CHUNK:
				var place := Vector3(rng.randf_range(-0.5, 0.5) * GRASS_CHUNK, 0.0, rng.randf_range(-0.5, 0.5) * GRASS_CHUNK)
				var size := 0.0 if (origin + place).length() < 1.6 else rng.randf_range(0.7, 1.3)
				flowers.set_instance_transform(i, Transform3D(Basis(Vector3.UP, rng.randf_range(0.0, TAU)).scaled(Vector3.ONE * size), place))
			var patch := MultiMeshInstance3D.new()
			patch.multimesh = flowers
			patch.material_override = material
			patch.position = origin
			patch.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
			patch.visibility_range_end = 45.0
			patch.visibility_range_end_margin = 10.0
			patch.visibility_range_fade_mode = GeometryInstance3D.VISIBILITY_RANGE_FADE_SELF
			grass.add_child(patch)
	return grass


# A small clump of wild flowers: thin stems with flat coloured heads.
static func _flower_mesh() -> ArrayMesh:
	var tool := SurfaceTool.new()
	tool.begin(Mesh.PRIMITIVE_TRIANGLES)
	var rng := RandomNumberGenerator.new()
	rng.seed = 23
	var colors := [Color(0.95, 0.93, 0.85), Color(0.95, 0.78, 0.15), Color(0.72, 0.45, 0.85), Color(0.9, 0.35, 0.3)]
	var stem := Color(0.16, 0.32, 0.10)
	for flower in 6:
		var foot := Vector3(rng.randf_range(-0.3, 0.3), 0.0, rng.randf_range(-0.3, 0.3))
		var head := foot + Vector3(rng.randf_range(-0.03, 0.03), rng.randf_range(0.14, 0.3), rng.randf_range(-0.03, 0.03))
		var color: Color = colors[rng.randi() % colors.size()]
		var r := rng.randf_range(0.025, 0.045)
		var triangles := [
			[foot + Vector3(-0.006, 0.0, 0.0), stem], [foot + Vector3(0.006, 0.0, 0.0), stem], [head, stem],
			[head + Vector3(-r, 0.0, -r), color], [head + Vector3(r, 0.0, -r), color], [head + Vector3(r, 0.0, r), color],
			[head + Vector3(-r, 0.0, -r), color], [head + Vector3(r, 0.0, r), color], [head + Vector3(-r, 0.0, r), color],
		]
		for vertex in triangles:
			tool.set_normal(Vector3.UP)
			tool.set_color(vertex[1])
			tool.add_vertex(vertex[0])
	return tool.commit()


# One tuft: a few leaning blades, dark at the base and light at the tip. The
# normals point up so a tuft is lit like the ground it stands on.
static func _tuft_mesh() -> ArrayMesh:
	var tool := SurfaceTool.new()
	tool.begin(Mesh.PRIMITIVE_TRIANGLES)
	var rng := RandomNumberGenerator.new()
	rng.seed = 11
	for blade in 7:
		var angle := TAU * blade / 7.0 + rng.randf_range(-0.3, 0.3)
		var out := Vector3(cos(angle), 0.0, sin(angle))
		var side := out.cross(Vector3.UP) * 0.022
		var root_point := out * rng.randf_range(0.01, 0.07)
		var tip := root_point + out * rng.randf_range(0.04, 0.14) + Vector3(0.0, rng.randf_range(0.14, 0.32), 0.0)
		var base_color := Color(0.12, 0.25, 0.08)
		var tip_color := Color(0.30, 0.48, 0.14).lerp(Color(0.44, 0.47, 0.18), rng.randf() * 0.6)
		for vertex in [[root_point - side, base_color], [root_point + side, base_color], [tip, tip_color]]:
			tool.set_normal(Vector3.UP)
			tool.set_color(vertex[1])
			tool.add_vertex(vertex[0])
	return tool.commit()


# Scenery only: far-off hills, never reached.
static func _add_hills(root: Node3D, rng: RandomNumberGenerator, world_seed: int) -> void:
	var noise := FastNoiseLite.new()
	noise.seed = world_seed + 31
	noise.noise_type = FastNoiseLite.TYPE_SIMPLEX_SMOOTH
	noise.frequency = 0.01
	noise.fractal_octaves = 4
	var texture := NoiseTexture2D.new()
	texture.noise = noise
	texture.seamless = true
	texture.width = 256
	texture.height = 256
	texture.generate_mipmaps = true
	var material := ShaderMaterial.new()
	material.shader = HILL_SHADER
	material.set_shader_parameter("noise", texture)
	for ring in 2:
		for i in 16:
			var angle := TAU * (i + rng.randf_range(-0.3, 0.3)) / 16.0
			var distance := rng.randf_range(750.0, 1000.0) + ring * 450.0
			var mesh := SphereMesh.new()
			mesh.radius = rng.randf_range(160.0, 330.0) * (1.0 + 0.5 * ring)
			mesh.height = rng.randf_range(110.0, 300.0) * (1.0 + 0.9 * ring)
			mesh.radial_segments = 48
			mesh.rings = 24
			var hill := MeshInstance3D.new()
			hill.mesh = mesh
			hill.material_override = material
			hill.position = Vector3(cos(angle) * distance, 0.0, sin(angle) * distance)
			hill.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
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
	_prepare_meshes()
	var node := MeshInstance3D.new()
	node.mesh = _unit_box
	node.material_override = material
	node.transform = transform.scaled_local(size)
	root.add_child(node)
	obstacles.add_box(transform, size)


# A box for looks only: not added to the crash test.
static func _add_plain_box(root: Node3D, transform: Transform3D, size: Vector3, material: Material) -> void:
	_prepare_meshes()
	var node := MeshInstance3D.new()
	node.mesh = _unit_box
	node.material_override = material
	node.transform = transform.scaled_local(size)
	root.add_child(node)


static func _material(color: Color) -> StandardMaterial3D:
	var material := StandardMaterial3D.new()
	material.albedo_color = color
	return material
