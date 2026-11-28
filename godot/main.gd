extends Node3D

# M1 test scene: glue only. Samples the keyboard, hands the frame time to the
# C++ sim, and moves a placeholder drone to the interpolated pose. All flight
# physics lives in the SimCore extension.

const PRESET := "res://presets/five_inch.json"
const START := Vector3(0.0, 0.03, 0.0)

# Direct motor-mix demands (there is no flight controller until M2).
const THROTTLE_RATE := 0.4 # throttle change per second while a key is held
const AXIS_DEMAND := 0.02 # roll/pitch command, in motor-command units
const YAW_DEMAND := 0.05

const TICK_RATES: Array[float] = [250.0, 500.0, 1000.0, 2000.0]
const FPS_CAPS: Array[int] = [0, 30, 60, 144]

@onready var sim: SimCore = $SimCore

var throttle := 0.0
var fps_cap_index := 0
var drone: Node3D
var camera: Camera3D
var hud: Label
var camera_heading := Vector3(0.0, 0.0, -1.0)


func _ready() -> void:
	_build_world()
	if not sim.load_preset(PRESET):
		push_error("Could not load the drone preset.")
		return
	sim.reset(START)
	_build_drone()


func _process(delta: float) -> void:
	if not sim.is_loaded():
		return

	# 1. Sample input, 2. step the physics, 3. draw the interpolated pose.
	if Input.is_key_pressed(KEY_SHIFT) or Input.is_key_pressed(KEY_UP):
		throttle += THROTTLE_RATE * delta
	if Input.is_key_pressed(KEY_CTRL) or Input.is_key_pressed(KEY_DOWN):
		throttle -= THROTTLE_RATE * delta
	if Input.is_key_pressed(KEY_X):
		throttle = 0.0
	throttle = clampf(throttle, 0.0, 1.0)

	var roll := _axis(KEY_D, KEY_A) * AXIS_DEMAND # D = roll right
	var pitch := _axis(KEY_S, KEY_W) * AXIS_DEMAND # S = nose up, W = nose down
	var yaw := _axis(KEY_E, KEY_Q) * YAW_DEMAND # E = nose right
	sim.set_inputs(throttle, roll, pitch, yaw)

	sim.advance(delta)

	drone.transform = sim.get_interpolated_transform()
	_update_camera(delta)
	_update_hud()


func _unhandled_key_input(event: InputEvent) -> void:
	var key := event as InputEventKey
	if key == null or not key.pressed or key.echo:
		return
	match key.keycode:
		KEY_R:
			throttle = 0.0
			sim.reset(START)
		KEY_T:
			var i := TICK_RATES.find(sim.tick_rate_hz)
			sim.tick_rate_hz = TICK_RATES[(i + 1) % TICK_RATES.size()]
		KEY_F:
			fps_cap_index = (fps_cap_index + 1) % FPS_CAPS.size()
			Engine.max_fps = FPS_CAPS[fps_cap_index]
		KEY_I:
			sim.integrator = 1 - sim.integrator
		KEY_ESCAPE:
			get_tree().quit()


func _axis(positive: Key, negative: Key) -> float:
	return float(Input.is_key_pressed(positive)) - float(Input.is_key_pressed(negative))


func _update_camera(delta: float) -> void:
	# Chase camera: follows the drone's heading, ignores its roll and pitch.
	var forward := -drone.global_transform.basis.z
	forward.y = 0.0
	if forward.length() > 0.2:
		camera_heading = camera_heading.lerp(forward.normalized(), minf(1.0, 4.0 * delta)).normalized()
	var target := drone.global_position - camera_heading * 2.2 + Vector3(0.0, 0.8, 0.0)
	camera.global_position = camera.global_position.lerp(target, minf(1.0, 8.0 * delta))
	camera.look_at(drone.global_position, Vector3.UP)


func _update_hud() -> void:
	var t: Dictionary = sim.get_telemetry()
	var rpm: PackedFloat64Array = t["rpm"]
	var cap := FPS_CAPS[fps_cap_index]
	hud.text = "\n".join([
		"%s   (M1: direct motor input, no flight controller)" % t["name"],
		"throttle %3d%%   thrust %5.1f N  (weight %.1f N)" % [roundi(throttle * 100.0), t["thrust_n"], t["weight_n"]],
		"rpm %6d %6d %6d %6d" % [rpm[0], rpm[1], rpm[2], rpm[3]],
		"battery %5.2f V (%.2f V/cell)   %5.1f A   %3d%%" % [
			t["bus_voltage_v"], t["bus_voltage_v"] / t["cells"], t["current_a"], roundi(t["soc"] * 100.0)],
		"speed %5.1f m/s   altitude %6.1f m%s" % [t["speed_m_s"], t["altitude_m"], "   on ground" if t["on_ground"] else ""],
		"physics %d Hz (%s)   render %d fps (cap %s)   steps this frame %d" % [
			roundi(t["tick_rate_hz"]), "RK4" if sim.integrator == 1 else "Euler",
			roundi(Engine.get_frames_per_second()), "off" if cap == 0 else str(cap), t["steps_last_frame"]],
		"",
		"Shift/Up, Ctrl/Down: throttle   X: cut throttle   W/S: pitch   A/D: roll   Q/E: yaw",
		"R: reset   T: tick rate   F: fps cap   I: integrator   Esc: quit",
	])


func _build_world() -> void:
	var sun := DirectionalLight3D.new()
	sun.rotation_degrees = Vector3(-50.0, 35.0, 0.0)
	sun.shadow_enabled = true
	add_child(sun)

	var sky_material := ProceduralSkyMaterial.new()
	var sky := Sky.new()
	sky.sky_material = sky_material
	var environment := Environment.new()
	environment.background_mode = Environment.BG_SKY
	environment.sky = sky
	environment.ambient_light_source = Environment.AMBIENT_SOURCE_SKY
	var world_environment := WorldEnvironment.new()
	world_environment.environment = environment
	add_child(world_environment)

	var ground := MeshInstance3D.new()
	var plane := PlaneMesh.new()
	plane.size = Vector2(600.0, 600.0)
	ground.mesh = plane
	ground.material_override = _material(Color(0.33, 0.42, 0.3))
	add_child(ground)

	# Pillars on a grid, so speed and drift are visible against something.
	var pillar_mesh := BoxMesh.new()
	pillar_mesh.size = Vector3(0.6, 4.0, 0.6)
	var pillar_material := _material(Color(0.75, 0.72, 0.65))
	for ix in range(-6, 7):
		for iz in range(-6, 7):
			if ix == 0 and iz == 0:
				continue
			var pillar := MeshInstance3D.new()
			pillar.mesh = pillar_mesh
			pillar.material_override = pillar_material
			pillar.position = Vector3(ix * 12.0, 2.0, iz * 12.0)
			add_child(pillar)

	camera = Camera3D.new()
	camera.position = START + Vector3(0.0, 0.8, 2.2)
	camera.fov = 80.0
	camera.near = 0.02
	add_child(camera)
	camera.make_current()

	var layer := CanvasLayer.new()
	add_child(layer)
	hud = Label.new()
	hud.position = Vector2(12.0, 8.0)
	hud.add_theme_color_override("font_outline_color", Color.BLACK)
	hud.add_theme_constant_override("outline_size", 4)
	layer.add_child(hud)


func _build_drone() -> void:
	# Placeholder model, built from the preset's rotor positions.
	drone = Node3D.new()
	add_child(drone)

	var body := MeshInstance3D.new()
	var body_mesh := BoxMesh.new()
	body_mesh.size = Vector3(0.05, 0.03, 0.12)
	body.mesh = body_mesh
	body.material_override = _material(Color(0.15, 0.15, 0.17))
	drone.add_child(body)

	# Red nose marker: the front is -Z.
	var nose := MeshInstance3D.new()
	var nose_mesh := BoxMesh.new()
	nose_mesh.size = Vector3(0.03, 0.02, 0.03)
	nose.mesh = nose_mesh
	nose.material_override = _material(Color(0.9, 0.1, 0.1))
	nose.position = Vector3(0.0, 0.015, -0.07)
	drone.add_child(nose)

	var prop_mesh := CylinderMesh.new()
	prop_mesh.top_radius = 0.0635
	prop_mesh.bottom_radius = 0.0635
	prop_mesh.height = 0.004
	var prop_material := _material(Color(0.2, 0.6, 0.9, 0.6))
	prop_material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	var arm_material := _material(Color(0.1, 0.1, 0.1))

	for rotor_position in sim.get_rotor_positions():
		var arm := MeshInstance3D.new()
		var arm_mesh := BoxMesh.new()
		arm_mesh.size = Vector3(0.012, 0.006, rotor_position.length())
		arm.mesh = arm_mesh
		arm.material_override = arm_material
		arm.position = rotor_position * 0.5
		arm.rotation.y = atan2(rotor_position.x, rotor_position.z)
		drone.add_child(arm)

		var prop := MeshInstance3D.new()
		prop.mesh = prop_mesh
		prop.material_override = prop_material
		prop.position = rotor_position + Vector3(0.0, 0.02, 0.0)
		drone.add_child(prop)


func _material(color: Color) -> StandardMaterial3D:
	var material := StandardMaterial3D.new()
	material.albedo_color = color
	return material
