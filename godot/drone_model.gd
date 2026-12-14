class_name DroneModel
extends Node3D

# The drone's visual model, generated from the preset's rotor positions:
# frame, motors, props that spin with the simulated rpm, camera, battery.
# A small craft (a whoop) gets prop ducts and a canopy instead of an open
# frame. Looks only: nothing here affects the flight.
#
# Rotor order follows the preset (Betaflight): 1 rear right, 2 front right,
# 3 rear left, 4 front left; `spins` gives each rotor's direction.

const BLUR_FROM_RPM := 2500.0 # above this the blades are a blur disc

var size := 1.0 # 1 = a 5-inch
var _props: Array[Node3D] = []
var _blades: Array[Node3D] = []
var _discs: Array[MeshInstance3D] = []
var _disc_materials: Array[StandardMaterial3D] = []
var _spins: Array[float] = []


# `rotors` are positions in the body frame (metres); `prop_radius` in metres.
func build(rotors: PackedVector3Array, spins: Array[float], prop_radius: float) -> void:
	var arm := rotors[0].length()
	size = arm / 0.11
	if prop_radius <= 0.0:
		prop_radius = arm * 0.58
	var whoop := arm < 0.06
	_spins = spins

	var carbon := _material(Color(0.07, 0.07, 0.08), 0.45, 0.2)
	var metal := _material(Color(0.55, 0.56, 0.6), 0.3, 0.9)
	var accent := _material(Color(0.9, 0.12, 0.1), 0.4, 0.3)
	var dark := _material(Color(0.03, 0.03, 0.035), 0.6, 0.0)

	if whoop:
		_build_whoop_frame(rotors, prop_radius, accent, dark)
	else:
		_build_open_frame(rotors, carbon, metal, accent, dark)

	# Motors and props.
	var prop_colors := [Color(0.15, 0.75, 0.95), Color(0.95, 0.35, 0.1)]
	for i in rotors.size():
		var mount := rotors[i]
		var motor_radius := prop_radius * (0.34 if whoop else 0.22)
		var motor_height := prop_radius * (0.5 if whoop else 0.3)
		_cylinder(mount + Vector3(0.0, 0.5 * motor_height, 0.0), motor_radius, motor_height, dark)
		_cylinder(mount + Vector3(0.0, motor_height * 0.75, 0.0), motor_radius * 1.02, motor_height * 0.45, accent if mount.z < 0.0 else metal)

		var prop := Node3D.new()
		prop.position = mount + Vector3(0.0, motor_height + prop_radius * 0.08, 0.0)
		add_child(prop)
		_props.append(prop)

		var color: Color = prop_colors[0 if mount.z < 0.0 else 1] # front and rear differ, to show which way it points
		var blade_material := _material(color, 0.35, 0.0)
		var blades := Node3D.new()
		prop.add_child(blades)
		_blades.append(blades)
		for blade in 3:
			var mesh := BoxMesh.new()
			mesh.size = Vector3(prop_radius * 0.92, prop_radius * 0.015, prop_radius * 0.24)
			var node := MeshInstance3D.new()
			node.mesh = mesh
			node.material_override = blade_material
			node.rotation = Vector3(0.0, TAU * blade / 3.0, 0.0)
			node.position = Basis(Vector3.UP, TAU * blade / 3.0) * Vector3(prop_radius * 0.5, 0.0, 0.0)
			node.rotate_object_local(Vector3.RIGHT, 0.22 * spins[i]) # blade pitch
			blades.add_child(node)
		_cylinder(Vector3.ZERO, prop_radius * 0.12, prop_radius * 0.1, dark, prop)

		# The blur disc shown at speed.
		var disc_material := StandardMaterial3D.new()
		disc_material.albedo_color = Color(color.r, color.g, color.b, 0.0)
		disc_material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		disc_material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		disc_material.cull_mode = BaseMaterial3D.CULL_DISABLED
		var disc_mesh := CylinderMesh.new()
		disc_mesh.top_radius = prop_radius
		disc_mesh.bottom_radius = prop_radius
		disc_mesh.height = prop_radius * 0.01
		disc_mesh.radial_segments = 32
		var disc := MeshInstance3D.new()
		disc.mesh = disc_mesh
		disc.material_override = disc_material
		disc.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		prop.add_child(disc)
		_discs.append(disc)
		_disc_materials.append(disc_material)


# Call every frame with the rotor speeds from the sim.
func spin(rpm: PackedFloat64Array, delta: float) -> void:
	for i in mini(_props.size(), rpm.size()):
		var speed: float = rpm[i]
		# Seen from above, spin +1 is counter-clockwise: a positive turn about +Y.
		_blades[i].rotate_y(_spins[i] * speed * TAU / 60.0 * delta)
		var blur := clampf((speed - 0.5 * BLUR_FROM_RPM) / BLUR_FROM_RPM, 0.0, 1.0)
		_blades[i].visible = blur < 1.0
		_discs[i].visible = blur > 0.0
		_disc_materials[i].albedo_color.a = 0.22 * blur


func _build_open_frame(rotors: PackedVector3Array, carbon: Material, metal: Material, accent: Material, dark: Material) -> void:
	var s := size
	# Arms from the centre to each motor.
	for mount in rotors:
		var length := mount.length()
		var arm := _box(mount * 0.5 + Vector3(0.0, -0.002 * s, 0.0), Vector3(0.016 * s, 0.005 * s, length), carbon)
		arm.rotation.y = atan2(mount.x, mount.z)
	# Bottom and top plates with standoffs between them.
	_box(Vector3(0.0, 0.0, 0.0), Vector3(0.042, 0.004, 0.15) * s, carbon)
	_box(Vector3(0.0, 0.03 * s, 0.0), Vector3(0.04, 0.003, 0.14) * s, carbon)
	for x: float in [-0.016, 0.016]:
		for z: float in [-0.06, -0.02, 0.02, 0.06]:
			_cylinder(Vector3(x, 0.015, z) * s, 0.0028 * s, 0.03 * s, accent)
	# Electronics stack, battery on top with a strap, FPV camera, antenna.
	_box(Vector3(0.0, 0.012, 0.005) * s, Vector3(0.03, 0.016, 0.034) * s, dark)
	_box(Vector3(0.0, 0.05, 0.008) * s, Vector3(0.036, 0.034, 0.078) * s, _material(Color(0.12, 0.13, 0.16), 0.5, 0.1))
	_box(Vector3(0.0, 0.05, 0.008) * s, Vector3(0.038, 0.0355, 0.016) * s, accent)
	_box(Vector3(0.0, 0.05, -0.03) * s, Vector3(0.0365, 0.0345, 0.002) * s, _material(Color(0.95, 0.8, 0.1), 0.5, 0.0))
	var camera := _box(Vector3(0.0, 0.017, -0.066) * s, Vector3(0.02, 0.02, 0.02) * s, dark)
	camera.rotation_degrees.x = 25.0
	var lens := _cylinder(Vector3(0.0, 0.021, -0.078) * s, 0.007 * s, 0.01 * s, metal)
	lens.rotation_degrees.x = 90.0 + 25.0
	var antenna := _cylinder(Vector3(0.0, 0.045, 0.078) * s, 0.0016 * s, 0.07 * s, dark)
	antenna.rotation_degrees.x = -35.0
	# Rear light.
	var light := _material(Color(1.0, 0.15, 0.1), 0.4, 0.0)
	light.emission_enabled = true
	light.emission = Color(1.0, 0.1, 0.05)
	light.emission_energy_multiplier = 2.5
	_box(Vector3(0.0, 0.016, 0.074) * s, Vector3(0.03, 0.006, 0.003) * s, light)


func _build_whoop_frame(rotors: PackedVector3Array, prop_radius: float, accent: Material, dark: Material) -> void:
	var frame := _material(Color(0.92, 0.92, 0.95), 0.5, 0.0)
	var reach := absf(rotors[0].x)
	# A duct around each prop, joined by a cross.
	for mount in rotors:
		var ring := TorusMesh.new()
		ring.inner_radius = prop_radius * 1.06
		ring.outer_radius = prop_radius * 1.22
		ring.rings = 24
		ring.ring_segments = 8
		var duct := MeshInstance3D.new()
		duct.mesh = ring
		duct.material_override = frame
		duct.position = mount + Vector3(0.0, prop_radius * 0.75, 0.0)
		duct.scale.y = 2.4
		add_child(duct)
		var strut := _box(mount * 0.5, Vector3(prop_radius * 0.22, prop_radius * 0.12, mount.length()), frame)
		strut.rotation.y = atan2(mount.x, mount.z)
	# Canopy, camera and battery underneath.
	var canopy_mesh := SphereMesh.new()
	canopy_mesh.radius = reach * 0.62
	canopy_mesh.height = reach * 0.55
	canopy_mesh.is_hemisphere = true
	var canopy := MeshInstance3D.new()
	canopy.mesh = canopy_mesh
	canopy.material_override = accent
	canopy.position = Vector3(0.0, prop_radius * 0.2, 0.0)
	add_child(canopy)
	var lens := _cylinder(Vector3(0.0, reach * 0.42, -reach * 0.5), reach * 0.17, reach * 0.2, dark)
	lens.rotation_degrees.x = 90.0 + 25.0
	_box(Vector3(0.0, prop_radius * 0.05, 0.0), Vector3(reach * 0.45, prop_radius * 0.4, reach * 1.5), _material(Color(0.12, 0.13, 0.16), 0.5, 0.1))


func _box(at: Vector3, box_size: Vector3, material: Material) -> MeshInstance3D:
	var mesh := BoxMesh.new()
	mesh.size = box_size
	var node := MeshInstance3D.new()
	node.mesh = mesh
	node.material_override = material
	node.position = at
	add_child(node)
	return node


func _cylinder(at: Vector3, radius: float, height: float, material: Material, parent: Node3D = null) -> MeshInstance3D:
	var mesh := CylinderMesh.new()
	mesh.top_radius = radius
	mesh.bottom_radius = radius
	mesh.height = height
	mesh.radial_segments = 20
	var node := MeshInstance3D.new()
	node.mesh = mesh
	node.material_override = material
	node.position = at
	(parent if parent != null else self).add_child(node)
	return node


func _material(color: Color, roughness: float, metallic: float) -> StandardMaterial3D:
	var material := StandardMaterial3D.new()
	material.albedo_color = color
	material.roughness = roughness
	material.metallic = metallic
	return material
