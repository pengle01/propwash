class_name SchoolBuilder
extends RefCounted

# Builds the abandoned school of SchoolPlan as scene nodes, in a field with
# trees and hills around it. Every box of the plan is solid (added to
# `obstacles`). Course gates that are doorways or windows get a thin frame in
# the opening; the gates standing free are ordinary gate frames.

const RUIN_SHADER := preload("res://world/shaders/ruin.gdshader")
const FLOOR_SHADER := preload("res://world/shaders/floor.gdshader")


# Returns { "root": Node3D, "gate_materials": Array[ShaderMaterial], "grass": Node3D }.
static func build(parent: Node3D, world_seed: int, plan: Dictionary, gates: Array[Dictionary], obstacles: Obstacles) -> Dictionary:
	obstacles.clear()
	var root := Node3D.new()
	root.name = "World"
	parent.add_child(root)
	var rng := RandomNumberGenerator.new()
	rng.seed = world_seed * 7919 + 23

	WorldBuilder._add_ground(root, world_seed)
	WorldBuilder._add_pad(root)

	var noise := FastNoiseLite.new()
	noise.seed = world_seed + 3
	noise.noise_type = FastNoiseLite.TYPE_SIMPLEX_SMOOTH
	noise.frequency = 0.02
	noise.fractal_octaves = 5
	var noise_texture := NoiseTexture2D.new()
	noise_texture.noise = noise
	noise_texture.seamless = true
	noise_texture.width = 512
	noise_texture.height = 512
	noise_texture.generate_mipmaps = true

	var materials := {
		"wall_out": _ruin(noise_texture, Color(0.72, 0.60, 0.50), Color(0.55, 0.42, 0.36), 0.9, 0.6),
		"wall_in": _ruin(noise_texture, Color(0.80, 0.78, 0.68), Color(0.30, 0.46, 0.44), 1.2, 0.5),
		"roof": _ruin(noise_texture, Color(0.52, 0.52, 0.50), Color.BLACK, 0.0, 0.7),
		"fence": _ruin(noise_texture, Color(0.60, 0.58, 0.54), Color.BLACK, 0.0, 0.8),
		"pillar": _ruin(noise_texture, Color(0.66, 0.64, 0.60), Color.BLACK, 0.0, 0.6),
		"locker": _plain(Color(0.28, 0.40, 0.50), 0.5, 0.6),
		"desk": _plain(Color(0.55, 0.40, 0.24), 0.8, 0.0),
		"bench": _plain(Color(0.42, 0.30, 0.20), 0.85, 0.0),
		"crate": _plain(Color(0.50, 0.44, 0.30), 0.9, 0.0),
		"post": _plain(Color(0.35, 0.36, 0.38), 0.5, 0.7),
		"board": _plain(Color(0.85, 0.85, 0.82), 0.7, 0.0),
	}
	for box: Dictionary in plan["boxes"]:
		WorldBuilder._add_box(root, box["transform"], box["size"], materials.get(box["kind"], materials["pillar"]), obstacles)

	# Indoor floors: worn tiles. The courtyard: cracked paving slabs.
	for area: Rect2 in plan["floors"]:
		_add_floor(root, area, 0.012, 0.6, Color(0.50, 0.48, 0.42), Color(0.22, 0.21, 0.19))
	_add_floor(root, Rect2(-22.0, SchoolPlan.WING_SOUTH, 48.0, 24.0), 0.008, 3.0, Color(0.42, 0.42, 0.41), Color(0.20, 0.24, 0.16))

	var gate_materials: Array[ShaderMaterial] = []
	for i in gates.size():
		if gates[i].get("opening", false):
			gate_materials.append(_add_opening_marker(root, gates[i], i))
		else:
			gate_materials.append(WorldBuilder._add_gate(root, gates[i], i, obstacles))

	# Trees and hills beyond the outer wall: nothing is planted inside it.
	var g := SchoolPlan.GROUNDS
	var keep_clear: Array[Vector3] = []
	var z := g.position.y
	var flip := false
	while z <= g.end.y + 0.1:
		var ends := [Vector3(g.position.x, 0.0, z), Vector3(g.end.x, 0.0, z)]
		if flip:
			ends.reverse()
		keep_clear.append_array(ends)
		flip = not flip
		z += 8.0
	WorldBuilder._add_trees(root, rng, 70, keep_clear, obstacles)
	WorldBuilder._add_rocks(root, rng)
	WorldBuilder._add_hills(root, rng, world_seed)
	var grass := WorldBuilder._add_grass(root, rng) # it grows indoors too by now
	return {"root": root, "gate_materials": gate_materials, "grass": grass}


# A thin striped frame just inside a doorway or window that is a course gate,
# with its number above. For looks: the wall around it is what is solid.
static func _add_opening_marker(root: Node3D, gate: Dictionary, index: int) -> ShaderMaterial:
	var forward: Vector3 = gate["forward"]
	var centre: Vector3 = gate["position"]
	var width: float = gate["width"]
	var height: float = gate["height"]
	var basis := Basis(Vector3.UP, atan2(-forward.x, -forward.z))
	var material := ShaderMaterial.new()
	material.shader = WorldBuilder.GATE_SHADER
	var bar := 0.07
	var depth := SchoolPlan.WALL + 0.06
	for side: float in [-1.0, 1.0]:
		WorldBuilder._add_plain_box(root, Transform3D(basis, centre + basis.x * (side * (0.5 * width - 0.5 * bar))), Vector3(bar, height, depth), material)
	WorldBuilder._add_plain_box(root, Transform3D(basis, centre + Vector3(0.0, 0.5 * height - 0.5 * bar, 0.0)), Vector3(width, bar, depth), material)
	if centre.y - 0.5 * height > 0.2: # a window has a sill; a doorway does not
		WorldBuilder._add_plain_box(root, Transform3D(basis, centre - Vector3(0.0, 0.5 * height - 0.5 * bar, 0.0)), Vector3(width, bar, depth), material)
	var number := Label3D.new()
	number.text = str(index)
	number.font_size = 64
	number.pixel_size = 0.006
	number.outline_size = 16
	number.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	number.position = centre + Vector3(0.0, 0.5 * height + 0.35, 0.0) - forward * 0.4 # on the side it is flown from
	root.add_child(number)
	return material


static func _add_floor(root: Node3D, area: Rect2, height: float, tile: float, base: Color, seam: Color) -> void:
	var material := ShaderMaterial.new()
	material.shader = FLOOR_SHADER
	material.set_shader_parameter("tile", tile)
	material.set_shader_parameter("base", base)
	material.set_shader_parameter("seam", seam)
	var mesh := PlaneMesh.new()
	mesh.size = area.size
	var node := MeshInstance3D.new()
	node.mesh = mesh
	node.material_override = material
	node.position = Vector3(area.get_center().x, height, area.get_center().y)
	node.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	root.add_child(node)


static func _ruin(noise_texture: Texture2D, paint: Color, dado: Color, dado_height: float, wear: float) -> ShaderMaterial:
	var material := ShaderMaterial.new()
	material.shader = RUIN_SHADER
	material.set_shader_parameter("noise", noise_texture)
	material.set_shader_parameter("paint", paint)
	material.set_shader_parameter("dado", dado)
	material.set_shader_parameter("dado_height", dado_height)
	material.set_shader_parameter("wear", wear)
	return material


static func _plain(color: Color, roughness: float, metallic: float) -> StandardMaterial3D:
	var material := StandardMaterial3D.new()
	material.albedo_color = color
	material.roughness = roughness
	material.metallic = metallic
	return material
