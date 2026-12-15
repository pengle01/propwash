extends Node3D

# Main scene: glue only. Reads the transmitter (or a gamepad, or the keyboard)
# as sticks, hands them and the frame time to the C++ sim, and moves a
# drone model to the interpolated pose. It also runs the game around the
# flight: the map, the gate course and its timer, crashes, and the displays.
# The flight controller and all physics live in the SimCore extension.

const MODE_NAMES: Array[String] = ["Acro", "Angle", "Horizon"]
# Mode-switch position (0 = its Acro end, 1 = middle, 2 = far end) -> flight mode.
const SWITCH_MODES: Array[int] = [0, 2, 1]
const START := Vector3(0.0, 0.03, 0.0)
# Where to fly.
const PLACE_FIELD := 0 # open field with a loop of gates
const PLACE_ROOM := 1 # 3 m room: hoops, boxes, land on a box
const PLACE_SCHOOL := 2 # abandoned school: indoors and out
const PLACE_NAMES: Array[String] = ["field", "room", "school"]

# Keyboard "sticks": keys are on/off, so they push a virtual stick that moves
# at a limited speed towards a partial deflection.
const KEY_DEFLECTION := 0.45 # stick units; Alt held = full deflection
const KEY_STICK_SPEED := 6.0 # stick units per second
const THROTTLE_RATE := 0.5 # throttle change per second while a key is held
const FPV_TILT_DEG := 25.0

const SETTINGS_PATH := "user://settings.cfg"
const TIMES_PATH := "user://times.cfg"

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
var display := DisplaySettings.new()
var display_panel: DisplayPanel
var latency: LatencyOverlay
var menu: MainMenu
var audio: DroneAudio
var message := ""
var message_time := 0.0
var drone: DroneModel
var lighting := {} # sun and environment, from WorldBuilder.build_environment
var graphics_quality := 1 # 0 low, 1 medium, 2 high
var chase_camera: Camera3D
var fpv_camera: Camera3D
var hud: Label
var osd: Osd
var map_panel: MapPanel

# Map and game mode.
var time_trial := true
var place := PLACE_FIELD
var landing_time := 0.0 # seconds sitting on the landing box
var course_seed := 1
var gate_count := 8
var laps := 3
var world := {} # from WorldBuilder.build
var obstacles := Obstacles.new()
var timer := RaceTimer.new()
var crashed := false
var flipped_time := 0.0 # seconds spent lying still on its side or back
var last_position := START
var camera_heading := Vector3(0.0, 0.0, -1.0)


func _ready() -> void:
	# Latency: this node reads the sticks, so it runs before every other node
	# in the frame, and input events are delivered as they arrive, not merged.
	process_priority = -100
	Input.use_accumulated_input = false
	display.load_from(SETTINGS_PATH)
	_build_world()
	_connect_timer()
	_load_map_settings()
	_build_map()
	if not _load_preset(PresetLibrary.last_used()) and not _load_preset(PresetLibrary.DEFAULT_PRESET):
		push_error("Could not load a drone preset.")
		return
	Input.joy_connection_changed.connect(func(_device: int, _connected: bool) -> void: _pick_controller())
	_pick_controller()
	_apply_display(false)
	if not setup_panel.visible: # an unconfigured radio goes straight to its setup
		_open_menu()


func _process(delta: float) -> void:
	if not sim.is_loaded():
		return

	# 1. Sample input, 2. step the controller and physics, 3. draw the interpolated pose.
	# The sticks are read here, straight after the engine has collected this
	# frame's controller events, and nothing is done between reading and stepping.
	var sampled_usec := Time.get_ticks_usec()
	var sticks := _read_sticks(delta)
	sim.set_sticks(sticks[0], sticks[1], sticks[2], sticks[3])
	_follow_arm_switch() # after the sticks, so the throttle check sees this frame's value
	_follow_mode_switch()
	sim.advance(delta)

	drone.transform = sim.get_interpolated_transform()
	var telemetry: Dictionary = sim.get_telemetry()
	drone.spin(telemetry["rpm"], delta)
	audio.update(telemetry["rpm"], telemetry["speed_m_s"])
	_follow_flight(delta)
	_update_camera(delta)
	message_time = maxf(0.0, message_time - delta)
	osd.show_flight(telemetry, MODE_NAMES[telemetry["mode"]], _hint(telemetry))
	osd.show_race(timer if time_trial else null)
	if hud.visible:
		_update_hud(sticks, telemetry)
	latency.update(delta, (Time.get_ticks_usec() - sampled_usec) / 1000.0, telemetry["steps_last_frame"], telemetry["tick_rate_hz"], display)


# Game rules around the flight: gates passed and obstacles hit since last frame.
func _follow_flight(delta: float) -> void:
	var position := drone.position
	if not crashed:
		if time_trial:
			timer.advance(last_position, position, delta)
		_follow_contacts(delta)
	last_position = position


# The craft bounces off what it touches (that is physics, in the sim core).
# The game's rule on top: a hit harder than the drone's crash speed, or ending
# up on its back, ends the flight.
func _follow_contacts(delta: float) -> void:
	var telemetry: Dictionary = sim.get_telemetry()
	var impact: float = telemetry["impact_speed_m_s"]
	var limit: float = telemetry["crash_speed_m_s"]
	if impact > limit:
		_crash("CRASHED")
		return
	if impact > 0.4:
		audio.bump(impact / limit)
	var resting: bool = (telemetry["on_ground"] or telemetry["touching"]) and telemetry["speed_m_s"] < 0.3
	flipped_time = flipped_time + delta if resting and telemetry["tilt_deg"] > 70.0 else 0.0
	if flipped_time > 0.6:
		_crash("FLIPPED OVER")
		return
	# The room's course ends by sitting down on the marked box.
	if time_trial and timer.awaiting_landing and world.has("landing"):
		var guard: float = telemetry["guard_radius_m"]
		var down: bool = resting and telemetry["tilt_deg"] < 25.0 and RoomCourse.is_on_landing(world["landing"], drone.position, guard)
		landing_time = landing_time + delta if down else 0.0
		if landing_time > 0.4:
			timer.landed(landing_time)
			sim.set_armed(false)


# The motors stop and the craft falls where it is; the sim core carries on
# with the tumble.
func _crash(what: String) -> void:
	crashed = true
	flipped_time = 0.0
	sim.set_armed(false)
	audio.crashed()
	osd.say("%s\nR or arm switch off and on: restart" % what, 3600.0, Osd.BAD)


func _hint(telemetry: Dictionary) -> String:
	if telemetry["armed"] or crashed or menu.visible:
		return ""
	return "Space or arm switch: arm    R: restart    Esc: menu    H: keys"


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
	_reset()
	_build_drone()
	tuning_panel.refresh(path)
	_load_best_times()
	return true


# A latching arm switch arms and disarms directly; a push button toggles.
func _follow_arm_switch() -> void:
	if not _controller_active() or setup_panel.visible:
		return
	var on := mapper.switch_on("arm")
	if on == arm_switch_was_on:
		return
	arm_switch_was_on = on
	if on:
		menu.hide() # arming from the radio goes straight to flying
	if on and (crashed or (time_trial and timer.state == RaceTimer.State.FINISHED)):
		_reset() # after a crash or a finished run, arming again starts over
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
	if key.keycode == KEY_ESCAPE:
		_toggle_menu()
		return
	if menu.visible:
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
	if key.keycode == KEY_F3:
		if map_panel.visible:
			map_panel.close()
		else:
			map_panel.open(place, time_trial, course_seed, gate_count, laps, _best_times_text())
		return
	if key.keycode == KEY_F5:
		if display_panel.visible:
			display_panel.close()
		else:
			display_panel.open(graphics_quality)
		return
	if get_viewport().gui_get_focus_owner() != null:
		return # typing in a panel
	match key.keycode:
		KEY_L:
			display.show_overlay = not display.show_overlay
			_apply_display()
		KEY_F11:
			display.fullscreen = not display.fullscreen
			_apply_display()
		KEY_F4:
			_apply_graphics((graphics_quality + 1) % 3)
			_say("Graphics: %s." % WorldBuilder.QUALITY_NAMES[graphics_quality])
		KEY_H:
			hud.visible = not hud.visible
		KEY_N:
			course_seed = randi() % 100000
			_save_map_settings()
			_build_map()
			_reset()
			_say("New map, seed %d." % course_seed)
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
			var rates := DisplaySettings.TICK_RATES
			display.tick_rate_hz = rates[(rates.find(display.tick_rate_hz) + 1) % rates.size()]
			_apply_display()
			_say("Physics rate: %d Hz." % display.tick_rate_hz)
		KEY_F:
			var caps := DisplaySettings.FPS_CAPS
			display.fps_cap = caps[(caps.find(display.fps_cap) + 1) % caps.size()]
			_apply_display()
			_say("Frame-rate cap: %s." % ("off" if display.fps_cap == 0 else "%d fps" % display.fps_cap))
		KEY_V:
			display.vsync = (display.vsync + 1) % DisplaySettings.VSYNC_NAMES.size()
			_apply_display()
			_say("V-sync: %s." % DisplaySettings.VSYNC_NAMES[display.vsync])
		KEY_I:
			sim.integrator = 1 - sim.integrator


# Esc: closes whatever panel is open, otherwise opens or closes the menu.
func _toggle_menu() -> void:
	if menu.visible:
		menu.hide()
		return
	var open_panels: Array = [setup_panel, tuning_panel, map_panel, display_panel].filter(func(panel: Control) -> bool: return panel.visible)
	if not open_panels.is_empty():
		for panel: Control in open_panels:
			panel.call("close")
		return
	sim.set_armed(false)
	_open_menu()


func _open_menu() -> void:
	osd.say("", 0.0) # nothing showing through from behind
	menu.open()


func _on_menu_chosen(action: String) -> void:
	menu.hide()
	match action:
		"map":
			map_panel.open(place, time_trial, course_seed, gate_count, laps, _best_times_text())
		"tuning":
			tuning_panel.open()
		"controller":
			setup_panel.open()
		"display":
			display_panel.open(graphics_quality)
		"keys":
			hud.show()
		"quit":
			get_tree().quit()


func _toggle_arm() -> void:
	if crashed:
		_say("Crashed. Press R to restart.")
		return
	if sim.is_armed():
		sim.set_armed(false)
	elif not sim.set_armed(true):
		_say("Lower the throttle to arm.")
	elif _controller_active() and not mapper.throttle_seen():
		_say("Armed. Move the throttle up and back down once so the radio reports it.")


# Back on the start pad, timer waiting.
func _reset() -> void:
	throttle = 0.0
	crashed = false
	landing_time = 0.0
	sim.reset(START)
	last_position = START
	timer.restart()
	_show_gate_progress()
	if osd != null:
		osd.say("", 0.0)


func _say(text: String) -> void:
	message = text
	message_time = 2.5
	if osd != null:
		osd.say(text)


# Builds the map for the current mode and seed, replacing the old one.
func _build_map() -> void:
	if world.has("root"):
		world["root"].queue_free()
	var course: Array[Dictionary] = []
	match place:
		PLACE_ROOM:
			var layout := RoomCourse.generate(course_seed, gate_count)
			world = RoomBuilder.build(self, course_seed, layout, obstacles)
			if time_trial:
				course.assign(layout["gates"])
		PLACE_SCHOOL:
			var plan := SchoolPlan.generate(course_seed)
			if time_trial:
				course.assign(plan["gates"])
			world = SchoolBuilder.build(self, course_seed, plan, course, obstacles)
		_:
			if time_trial:
				course = CourseGenerator.generate(course_seed, gate_count)
			world = WorldBuilder.build(self, course_seed, course, obstacles)
	# The map's solid boxes go to the sim core, which bounces the craft off them.
	sim.clear_obstacles()
	for i in obstacles.count():
		sim.add_obstacle_box(obstacles.box_transform(i), obstacles.box_size(i))
	# A closed room has only faint drafts; outdoors the preset's gusts apply in full.
	sim.ambient_air_scale = [1.0, 0.15, 0.7][place]
	# Indoors the room is lit by its own lamps, not by the sun.
	(lighting["sun"] as DirectionalLight3D).visible = place != PLACE_ROOM
	# The room's course ends with a landing instead of a lap.
	timer.setup(course, laps, place == PLACE_ROOM)
	timer.forget_bests()
	_load_best_times()
	_show_gate_progress()
	WorldBuilder.apply_quality(lighting, get_viewport(), graphics_quality)


# Applies the display and timing settings and, unless told not to, saves them.
func _apply_display(save := true) -> void:
	display.apply(sim)
	latency.visible = display.show_overlay
	if save:
		display.save_to(SETTINGS_PATH)


# 0 low, 1 medium, 2 high; remembered between sessions.
func _apply_graphics(quality: int) -> void:
	graphics_quality = clampi(quality, 0, 2)
	WorldBuilder.apply_quality(lighting, get_viewport(), graphics_quality)
	var file := ConfigFile.new()
	file.load(SETTINGS_PATH)
	file.set_value("graphics", "quality", graphics_quality)
	file.save(SETTINGS_PATH)


func _show_gate_progress() -> void:
	if not world.has("gate_materials"):
		return
	var passed := 0
	if timer.state == RaceTimer.State.RUNNING:
		passed = timer.gates.size() if timer.next_gate == 0 else timer.next_gate
	var next := timer.next_gate
	if timer.state == RaceTimer.State.FINISHED or timer.gates.is_empty() or timer.awaiting_landing:
		next = -1 # no gate to aim for: finished, free fly, or only the landing is left
	if timer.awaiting_landing:
		passed = timer.gates.size()
	if world.has("landing_material"):
		RoomBuilder.show_landing(world["landing_material"], timer.awaiting_landing)
	# Indoors the walls are pale, so hoops still to come are blue.
	WorldBuilder.show_progress(world["gate_materials"], next, passed, Color(0.1, 0.3, 0.85) if place == PLACE_ROOM else WorldBuilder.GATE_IDLE)


func _connect_timer() -> void:
	timer.gate_passed.connect(func(_index: int, split_s: float, delta_s: float) -> void:
		if is_nan(delta_s):
			osd.show_split(RaceTimer.format_time(split_s), Osd.PLAIN)
		else:
			osd.show_split("%+.3f" % delta_s, Osd.GOOD if delta_s <= 0.0 else Osd.BAD)
		audio.gate_passed()
		_show_gate_progress())
	timer.lap_finished.connect(func(lap: int, lap_s: float, is_best: bool) -> void:
		osd.show_split("Lap %d   %s%s" % [lap, RaceTimer.format_time(lap_s), "   BEST LAP" if is_best else ""],
				Osd.GOOD if is_best else Osd.PLAIN, 3.0)
		audio.lap_finished()
		_save_best_times()
		_show_gate_progress())
	timer.race_finished.connect(func(total_s: float, is_best: bool) -> void:
		osd.say("FINISHED   %s%s\nR or arm switch off and on: go again" % [
				RaceTimer.format_time(total_s), "   NEW BEST" if is_best else ""], 3600.0, Osd.GOOD)
		_save_best_times()
		_show_gate_progress())


# Best times are kept per course (seed, gates, laps) and per drone.
func _times_section() -> String:
	return "%s_%d_%d_%d" % [["course", "room2", "school"][place], course_seed, _gate_count(), timer.laps]


func _load_best_times() -> void:
	timer.forget_bests()
	if not time_trial or not sim.is_loaded():
		return
	var file := ConfigFile.new()
	file.load(TIMES_PATH)
	var drone_name: String = sim.get_telemetry()["name"]
	timer.best_lap_s = float(file.get_value(_times_section(), drone_name + "/lap", INF))
	timer.best_total_s = float(file.get_value(_times_section(), drone_name + "/run", INF))
	var splits: Array[float] = []
	splits.assign(file.get_value(_times_section(), drone_name + "/splits", []))
	timer.best_splits = splits


func _save_best_times() -> void:
	var file := ConfigFile.new()
	file.load(TIMES_PATH) # keep other courses; a missing file is fine
	var drone_name: String = sim.get_telemetry()["name"]
	file.set_value(_times_section(), drone_name + "/lap", timer.best_lap_s)
	file.set_value(_times_section(), drone_name + "/run", timer.best_total_s)
	file.set_value(_times_section(), drone_name + "/splits", timer.best_splits)
	file.save(TIMES_PATH)


func _best_times_text() -> String:
	if not time_trial:
		return ""
	return "This course, this drone:   best lap %s   best run %s" % [
		RaceTimer.format_time(timer.best_lap_s), RaceTimer.format_time(timer.best_total_s)]


# Gates on the current course: the room holds fewer than the field.
func _gate_count() -> int:
	match place:
		PLACE_ROOM:
			return clampi(gate_count, RoomCourse.MIN_HOOPS, RoomCourse.MAX_HOOPS)
		PLACE_SCHOOL:
			return SchoolPlan.generate(course_seed)["gates"].size() if timer.gates.is_empty() else timer.gates.size()
	return gate_count


func _load_map_settings() -> void:
	var file := ConfigFile.new()
	file.load(SETTINGS_PATH)
	time_trial = bool(file.get_value("map", "time_trial", true))
	# Older settings only knew "indoor".
	place = clampi(int(file.get_value("map", "place", PLACE_ROOM if bool(file.get_value("map", "indoor", false)) else PLACE_FIELD)), 0, 2)
	course_seed = int(file.get_value("map", "seed", 1))
	gate_count = clampi(int(file.get_value("map", "gates", 8)), 3, 40)
	laps = clampi(int(file.get_value("map", "laps", 3)), 1, 20)
	graphics_quality = clampi(int(file.get_value("graphics", "quality", 1)), 0, 2)


func _save_map_settings() -> void:
	var file := ConfigFile.new()
	file.load(SETTINGS_PATH)
	file.set_value("map", "time_trial", time_trial)
	file.set_value("map", "place", place)
	if file.has_section_key("map", "indoor"):
		file.erase_section_key("map", "indoor")
	file.set_value("map", "seed", course_seed)
	file.set_value("map", "gates", gate_count)
	file.set_value("map", "laps", laps)
	file.save(SETTINGS_PATH)


func _on_map_chosen(new_place: int, new_time_trial: bool, new_seed: int, new_gates: int, new_laps: int) -> void:
	place = clampi(new_place, 0, 2)
	time_trial = new_time_trial
	course_seed = new_seed
	gate_count = clampi(new_gates, 3, 40)
	laps = clampi(new_laps, 1, 20)
	_save_map_settings()
	sim.set_armed(false)
	_build_map()
	_reset()
	map_panel.close()
	if place == PLACE_ROOM and drone_size > 0.6:
		_say("This room is sized for the tinywhoop: choose it with F2.")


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
	var target := drone.global_position - camera_heading * 1.5 * reach + Vector3(0.0, 0.5 * reach, 0.0)
	if world.has("bounds"):
		# Indoors the camera stays inside the room.
		var room: AABB = (world["bounds"] as AABB).grow(-0.08)
		target = target.clamp(room.position, room.end)
	chase_camera.global_position = chase_camera.global_position.lerp(target, minf(1.0, 12.0 * delta))
	if chase_camera.global_position.distance_to(drone.global_position) > 0.05:
		chase_camera.look_at(drone.global_position, Vector3.UP)


func _update_hud(sticks: Array[float], t: Dictionary) -> void:
	var rpm: PackedFloat64Array = t["rpm"]
	var setpoint: PackedFloat64Array = t["setpoint_deg_s"]
	var gyro: PackedFloat64Array = t["gyro_deg_s"]
	var cap := display.fps_cap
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
		"air   drag %5.1f N   ground effect %+3d%%   prop wash %3d%%   gust %4.1f m/s" % [
			t["drag_n"], roundi((t["ground_effect_factor"] - 1.0) * 100.0), roundi(t["prop_wash_level"] * 100.0), t["gust_m_s"]],
		"surfaces   ceiling effect %+3d%%   wall pull %5.3f N   %s" % [
			roundi((t["ceiling_effect_factor"] - 1.0) * 100.0), t["wall_pull_n"], "touching" if t["touching"] else ""],
		"physics %d Hz (%s)   render %d fps (cap %s)   steps this frame %d" % [
			roundi(t["tick_rate_hz"]), "RK4" if sim.integrator == 1 else "Euler",
			roundi(Engine.get_frames_per_second()), "off" if cap == 0 else str(cap), t["steps_last_frame"]],
		"",
		"Space: arm/disarm   W/S: throttle   A/D: yaw   Arrows: pitch/roll   Alt: full stick   X: cut throttle",
		"M: flight mode   F3: map and game mode   F2: tuning and presets   F1: controller setup",
		"R: restart   N: new random map   C: camera   G: controller on/off   H: hide this",
		"F5: display and latency   L: timing overlay   T: physics rate   F: fps cap   V: v-sync   F11: fullscreen",
		"F4: graphics quality (%s)   I: integrator   Esc: menu" % WorldBuilder.QUALITY_NAMES[graphics_quality],
		"%s   seed %d%s" % [PLACE_NAMES[place], course_seed, "   %d gates, %d laps" % [_gate_count(), laps] if time_trial else "   free fly"],
	]
	hud.text = "\n".join(lines)


func _build_world() -> void:
	lighting = WorldBuilder.build_environment(self)

	chase_camera = Camera3D.new()
	chase_camera.position = START + Vector3(0.0, 0.8, 2.2)
	chase_camera.fov = 80.0
	chase_camera.near = 0.02
	chase_camera.far = 4000.0
	add_child(chase_camera)
	chase_camera.make_current()

	var layer := CanvasLayer.new()
	add_child(layer)
	osd = Osd.new()
	layer.add_child(osd)

	# Debug and help text, toggled with H.
	hud = Label.new()
	hud.position = Vector2(12.0, 150.0)
	hud.add_theme_color_override("font_outline_color", Color.BLACK)
	hud.add_theme_constant_override("outline_size", 4)
	hud.hide()
	layer.add_child(hud)

	latency = LatencyOverlay.new()
	latency.hide()
	layer.add_child(latency)

	display_panel = DisplayPanel.new()
	display_panel.setup(display)
	display_panel.hide()
	display_panel.changed.connect(_apply_display)
	display_panel.quality_chosen.connect(_apply_graphics)
	layer.add_child(display_panel)

	map_panel = MapPanel.new()
	map_panel.hide()
	map_panel.apply_requested.connect(_on_map_chosen)
	layer.add_child(map_panel)

	setup_panel = InputSetupPanel.new()
	setup_panel.setup(mapper)
	setup_panel.hide()
	layer.add_child(setup_panel)

	menu = MainMenu.new()
	menu.hide()
	menu.chosen.connect(_on_menu_chosen)
	layer.add_child(menu)

	audio = DroneAudio.new()
	add_child(audio)

	tuning_panel = TuningPanel.new()
	tuning_panel.setup(sim)
	tuning_panel.hide()
	tuning_panel.preset_selected.connect(func(path: String) -> void: _load_preset(path))
	tuning_panel.tick_rate_chosen.connect(func(hz: int) -> void:
		display.tick_rate_hz = hz
		_apply_display())
	layer.add_child(tuning_panel)


func _build_drone() -> void:
	var fpv_view := fpv_camera != null and fpv_camera.current
	if drone != null:
		drone.queue_free()
	var preset: Dictionary = JSON.parse_string(sim.get_preset_json())
	var spins: Array[float] = []
	for rotor in preset["rotors"]:
		spins.append(float(rotor["spin"]))
	drone = DroneModel.new()
	add_child(drone)
	drone.build(sim.get_rotor_positions(), spins, float(preset["motor"].get("prop_radius_m", 0.0)))
	drone_size = drone.size
	audio.set_top_rpm(float(preset["motor"]["kv_rpm_per_volt"]) * float(preset["battery"]["cells"]) * 4.2)
	# The drone's own body is not drawn in the FPV view: on a small craft the
	# prop guards would fill the picture.
	for part in drone.find_children("*", "VisualInstance3D", true, false):
		(part as VisualInstance3D).layers = 2

	# FPV camera: fixed to the frame at the nose, tilted up as on a real quad.
	fpv_camera = Camera3D.new()
	fpv_camera.position = Vector3(0.0, 0.03, -0.09) * drone_size
	fpv_camera.rotation_degrees.x = FPV_TILT_DEG
	fpv_camera.fov = 110.0
	fpv_camera.near = 0.01
	fpv_camera.far = 4000.0
	fpv_camera.cull_mask = 0xFFFFF & ~2
	drone.add_child(fpv_camera)
	if fpv_view:
		fpv_camera.make_current()


func _material(color: Color) -> StandardMaterial3D:
	var material := StandardMaterial3D.new()
	material.albedo_color = color
	return material
