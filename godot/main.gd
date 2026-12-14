extends Node3D

# Test scene: glue only. Reads the transmitter (or a gamepad, or the keyboard)
# as sticks, hands them and the frame time to the C++ sim, and moves a
# placeholder drone to the interpolated pose. The flight controller and all
# physics live in the SimCore extension.

const MODE_NAMES: Array[String] = ["Acro", "Angle", "Horizon"]
# Mode-switch position (0 = its Acro end, 1 = middle, 2 = far end) -> flight mode.
const SWITCH_MODES: Array[int] = [0, 2, 1]
const START := Vector3(0.0, 0.03, 0.0)

# Keyboard "sticks": keys are on/off, so they push a virtual stick that moves
# at a limited speed towards a partial deflection.
const KEY_DEFLECTION := 0.45 # stick units; Alt held = full deflection
const KEY_STICK_SPEED := 6.0 # stick units per second
const THROTTLE_RATE := 0.5 # throttle change per second while a key is held
const FPV_TILT_DEG := 25.0

const TICK_RATES: Array[float] = [250.0, 500.0, 1000.0, 2000.0]
const FPS_CAPS: Array[int] = [0, 30, 60, 144]

@onready var sim: SimCore = $SimCore

var throttle := 0.0
var key_roll := 0.0
var key_pitch := 0.0
var key_yaw := 0.0
var mapper := StickMapper.new()
var use_controller := true
var arm_switch_was_on := false
var setup_panel: InputSetupPanel
var tuning_panel: TuningPanel
var preset_path := ""
var mode_switch_position := -1
var drone_size := 1.0 # 1 = a 5-inch
var fps_cap_index := 0
var message := ""
var message_time := 0.0
var drone: Node3D
var chase_camera: Camera3D
var fpv_camera: Camera3D
var hud: Label
var camera_heading := Vector3(0.0, 0.0, -1.0)


func _ready() -> void:
	_build_world()
	if not _load_preset(PresetLibrary.last_used()) and not _load_preset(PresetLibrary.DEFAULT_PRESET):
		push_error("Could not load a drone preset.")
		return
	Input.joy_connection_changed.connect(func(_device: int, _connected: bool) -> void: _pick_controller())
	_pick_controller()


func _process(delta: float) -> void:
	if not sim.is_loaded():
		return

	# 1. Sample input, 2. step the controller and physics, 3. draw the interpolated pose.
	var sticks := _read_sticks(delta)
	sim.set_sticks(sticks[0], sticks[1], sticks[2], sticks[3])
	_follow_arm_switch() # after the sticks, so the throttle check sees this frame's value
	_follow_mode_switch()
	sim.advance(delta)

	drone.transform = sim.get_interpolated_transform()
	_update_camera(delta)
	message_time = maxf(0.0, message_time - delta)
	_update_hud(sticks)


# Returns [throttle 0..1, roll, pitch, yaw -1..1]; + = stick right / forward / right.
func _read_sticks(delta: float) -> Array[float]:
	var full := Input.is_key_pressed(KEY_ALT)
	var reach := 1.0 if full else KEY_DEFLECTION
	var step := KEY_STICK_SPEED * delta
	key_roll = move_toward(key_roll, _axis(KEY_RIGHT, KEY_LEFT) * reach, step)
	key_pitch = move_toward(key_pitch, _axis(KEY_UP, KEY_DOWN) * reach, step)
	key_yaw = move_toward(key_yaw, _axis(KEY_D, KEY_A) * reach, step)
	throttle = clampf(throttle + _axis(KEY_W, KEY_S) * THROTTLE_RATE * delta, 0.0, 1.0)
	if Input.is_key_pressed(KEY_X):
		throttle = 0.0

	var roll := key_roll
	var pitch := key_pitch
	var yaw := key_yaw
	var out_throttle := throttle

	# A connected controller owns the throttle; the keyboard still adds to the
	# other sticks. While the setup panel is open the sticks are held neutral.
	if setup_panel.visible:
		return [0.0, 0.0, 0.0, 0.0]
	if _controller_active():
		var pad := mapper.read_sticks()
		out_throttle = pad[0]
		roll = clampf(roll + pad[1], -1.0, 1.0)
		pitch = clampf(pitch + pad[2], -1.0, 1.0)
		yaw = clampf(yaw + pad[3], -1.0, 1.0)

	return [out_throttle, roll, pitch, yaw]


func _controller_active() -> bool:
	return use_controller and mapper.has_device()


# Use the controller that was used last time if it is plugged in, else the first one.
func _pick_controller() -> void:
	var pads := Input.get_connected_joypads()
	if pads.is_empty():
		if mapper.has_device():
			_say("Controller disconnected. Keyboard control.")
			sim.set_armed(false)
		mapper.device = -1
		return
	var chosen: int = pads[0]
	var last := mapper.last_device_name()
	for pad in pads:
		if Input.get_joy_name(pad) == last:
			chosen = pad
	if chosen == mapper.device and Input.get_joy_name(chosen) == mapper.device_name:
		return
	var saved := mapper.select_device(chosen, Input.get_joy_name(chosen))
	arm_switch_was_on = mapper.switch_on("arm") # a switch left on must be cycled before it arms
	if saved:
		_say("Controller: %s (saved setup). Move the throttle once before arming." % mapper.device_name)
	else:
		# A radio's axes are in no fixed order, so it cannot fly before it is set up.
		sim.set_armed(false)
		setup_panel.open()
		setup_panel.start_wizard()


# The radio's mode switch sets the flight mode whenever it is moved.
func _follow_mode_switch() -> void:
	if not _controller_active() or setup_panel.visible:
		return
	var position := mapper.switch_position("mode")
	if position < 0 or position == mode_switch_position:
		return
	mode_switch_position = position
	_set_mode(SWITCH_MODES[position])


func _set_mode(mode: int) -> void:
	if mode != sim.flight_mode:
		sim.flight_mode = mode
		_say("%s mode." % MODE_NAMES[mode])


# Loads a preset as a fresh craft on the start pad and rebuilds its model.
func _load_preset(path: String) -> bool:
	if not sim.load_preset(path):
		_say("Could not load %s." % path)
		return false
	preset_path = path
	PresetLibrary.remember(path)
	throttle = 0.0
	sim.reset(START)
	_build_drone()
	tuning_panel.refresh(path)
	return true


# A latching arm switch arms and disarms directly; a push button toggles.
func _follow_arm_switch() -> void:
	if not _controller_active() or setup_panel.visible:
		return
	var on := mapper.switch_on("arm")
	if on == arm_switch_was_on:
		return
	arm_switch_was_on = on
	if mapper.switches["arm"]["toggle"]:
		if on:
			_toggle_arm()
	elif on:
		if not sim.set_armed(true):
			_say("Lower the throttle, then switch arm off and on again.")
	else:
		sim.set_armed(false)


func _unhandled_input(event: InputEvent) -> void:
	var key := event as InputEventKey
	if key == null or not key.pressed or key.echo:
		return
	if key.keycode == KEY_F1:
		if setup_panel.visible:
			setup_panel.close()
		else:
			sim.set_armed(false)
			setup_panel.open()
		return
	if setup_panel.visible:
		return
	if key.keycode == KEY_F2:
		if tuning_panel.visible:
			tuning_panel.close()
		else:
			tuning_panel.open()
		return
	if get_viewport().gui_get_focus_owner() != null:
		return # typing in the tuning panel
	match key.keycode:
		KEY_M:
			_set_mode((sim.flight_mode + 1) % MODE_NAMES.size())
		KEY_G:
			use_controller = not use_controller
			sim.set_armed(false)
			_say("Controller %s." % ("on" if use_controller else "off: keyboard control"))
		KEY_SPACE:
			_toggle_arm()
		KEY_R:
			_reset()
		KEY_C:
			if chase_camera.current:
				fpv_camera.make_current()
			else:
				chase_camera.make_current()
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


func _toggle_arm() -> void:
	if sim.is_armed():
		sim.set_armed(false)
	elif not sim.set_armed(true):
		_say("Lower the throttle to arm.")
	elif _controller_active() and not mapper.throttle_seen():
		_say("Armed. Move the throttle up and back down once so the radio reports it.")


func _reset() -> void:
	throttle = 0.0
	sim.reset(START)


func _say(text: String) -> void:
	message = text
	message_time = 2.5


func _axis(positive: Key, negative: Key) -> float:
	return float(Input.is_key_pressed(positive)) - float(Input.is_key_pressed(negative))


func _update_camera(delta: float) -> void:
	# Chase camera: follows the drone's heading, ignores its roll and pitch.
	var forward := -drone.global_transform.basis.z
	forward.y = 0.0
	if forward.length() > 0.2:
		camera_heading = camera_heading.lerp(forward.normalized(), minf(1.0, 4.0 * delta)).normalized()
	# A small craft is followed from closer, so it stays visible.
	var reach := clampf(drone_size, 0.3, 1.0)
	var target := drone.global_position - camera_heading * 2.2 * reach + Vector3(0.0, 0.8 * reach, 0.0)
	chase_camera.global_position = chase_camera.global_position.lerp(target, minf(1.0, 8.0 * delta))
	if chase_camera.global_position.distance_to(drone.global_position) > 0.05:
		chase_camera.look_at(drone.global_position, Vector3.UP)


func _update_hud(sticks: Array[float]) -> void:
	var t: Dictionary = sim.get_telemetry()
	var rpm: PackedFloat64Array = t["rpm"]
	var setpoint: PackedFloat64Array = t["setpoint_deg_s"]
	var gyro: PackedFloat64Array = t["gyro_deg_s"]
	var cap := FPS_CAPS[fps_cap_index]
	var lines: Array[String] = [
		"%s   %s   %s" % [t["name"], MODE_NAMES[t["mode"]].to_upper(), "ARMED" if t["armed"] else "disarmed (Space to arm)"],
		"sticks   throttle %3d%%   roll %+.2f   pitch %+.2f   yaw %+.2f%s" % [
			roundi(sticks[0] * 100.0), sticks[1], sticks[2], sticks[3], "   (controller)" if _controller_active() else "   (keyboard)"],
		"rate deg/s   roll %+5d / %+5d   pitch %+5d / %+5d   yaw %+5d / %+5d   (commanded / actual)" % [
			roundi(setpoint[0]), roundi(gyro[0]), roundi(setpoint[1]), roundi(gyro[1]), roundi(setpoint[2]), roundi(gyro[2])],
		"attitude   roll %+4d   pitch %+4d deg" % [roundi(t["roll_deg"]), roundi(t["pitch_deg"])],
		"rpm %6d %6d %6d %6d   thrust %5.1f N  (weight %.1f N)" % [rpm[0], rpm[1], rpm[2], rpm[3], t["thrust_n"], t["weight_n"]],
		"battery %5.2f V (%.2f V/cell)   %5.1f A   %3d%%" % [
			t["bus_voltage_v"], t["bus_voltage_v"] / t["cells"], t["current_a"], roundi(t["soc"] * 100.0)],
		"speed %5.1f m/s   altitude %6.1f m%s" % [t["speed_m_s"], t["altitude_m"], "   on ground" if t["on_ground"] else ""],
		"air   drag %5.1f N   ground effect %+3d%%   prop wash %3d%%" % [
			t["drag_n"], roundi((t["ground_effect_factor"] - 1.0) * 100.0), roundi(t["prop_wash_level"] * 100.0)],
		"physics %d Hz (%s)   render %d fps (cap %s)   steps this frame %d" % [
			roundi(t["tick_rate_hz"]), "RK4" if sim.integrator == 1 else "Euler",
			roundi(Engine.get_frames_per_second()), "off" if cap == 0 else str(cap), t["steps_last_frame"]],
		"",
		"Space: arm/disarm   W/S: throttle   A/D: yaw   Arrows: pitch/roll   Alt: full stick   X: cut throttle",
		"M: flight mode   F2: tuning and presets   F1: controller setup   G: controller on/off",
		"R: reset   C: camera   T: tick rate   F: fps cap   I: integrator   Esc: quit",
	]
	if message_time > 0.0:
		lines.append("")
		lines.append(message)
	hud.text = "\n".join(lines)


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

	chase_camera = Camera3D.new()
	chase_camera.position = START + Vector3(0.0, 0.8, 2.2)
	chase_camera.fov = 80.0
	chase_camera.near = 0.02
	add_child(chase_camera)
	chase_camera.make_current()

	var layer := CanvasLayer.new()
	add_child(layer)
	hud = Label.new()
	hud.position = Vector2(12.0, 8.0)
	hud.add_theme_color_override("font_outline_color", Color.BLACK)
	hud.add_theme_constant_override("outline_size", 4)
	layer.add_child(hud)

	setup_panel = InputSetupPanel.new()
	setup_panel.setup(mapper)
	setup_panel.hide()
	layer.add_child(setup_panel)

	tuning_panel = TuningPanel.new()
	tuning_panel.setup(sim)
	tuning_panel.hide()
	tuning_panel.preset_selected.connect(func(path: String) -> void: _load_preset(path))
	layer.add_child(tuning_panel)


func _build_drone() -> void:
	# Placeholder model, built from the preset's rotor positions and scaled to
	# the craft: `size` is 1 for a 5-inch (78 mm from centre to motor on each axis).
	var fpv_view := fpv_camera != null and fpv_camera.current
	if drone != null:
		drone.queue_free()
	drone = Node3D.new()
	add_child(drone)
	var rotors := sim.get_rotor_positions()
	var size := rotors[0].length() / 0.11
	drone_size = size

	var body := MeshInstance3D.new()
	var body_mesh := BoxMesh.new()
	body_mesh.size = Vector3(0.05, 0.03, 0.12) * size
	body.mesh = body_mesh
	body.material_override = _material(Color(0.15, 0.15, 0.17))
	drone.add_child(body)

	# Red nose marker: the front is -Z.
	var nose := MeshInstance3D.new()
	var nose_mesh := BoxMesh.new()
	nose_mesh.size = Vector3(0.03, 0.02, 0.03) * size
	nose.mesh = nose_mesh
	nose.material_override = _material(Color(0.9, 0.1, 0.1))
	nose.position = Vector3(0.0, 0.015, -0.07) * size
	drone.add_child(nose)

	# FPV camera: fixed to the frame, tilted up as on a real quad.
	fpv_camera = Camera3D.new()
	fpv_camera.position = Vector3(0.0, 0.045, -0.1) * size # just ahead of the nose
	fpv_camera.rotation_degrees.x = FPV_TILT_DEG
	fpv_camera.fov = 110.0
	fpv_camera.near = 0.01
	drone.add_child(fpv_camera)
	if fpv_view:
		fpv_camera.make_current()

	var prop_mesh := CylinderMesh.new()
	prop_mesh.top_radius = 0.0635 * size
	prop_mesh.bottom_radius = 0.0635 * size
	prop_mesh.height = 0.004 * size
	var prop_material := _material(Color(0.2, 0.6, 0.9, 0.6))
	prop_material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	var arm_material := _material(Color(0.1, 0.1, 0.1))

	for rotor_position in rotors:
		var arm := MeshInstance3D.new()
		var arm_mesh := BoxMesh.new()
		arm_mesh.size = Vector3(0.012 * size, 0.006 * size, rotor_position.length())
		arm.mesh = arm_mesh
		arm.material_override = arm_material
		arm.position = rotor_position * 0.5
		arm.rotation.y = atan2(rotor_position.x, rotor_position.z)
		drone.add_child(arm)

		var prop := MeshInstance3D.new()
		prop.mesh = prop_mesh
		prop.material_override = prop_material
		prop.position = rotor_position + Vector3(0.0, 0.02, 0.0) * size
		drone.add_child(prop)


func _material(color: Color) -> StandardMaterial3D:
	var material := StandardMaterial3D.new()
	material.albedo_color = color
	return material
