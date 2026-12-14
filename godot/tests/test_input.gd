extends SceneTree

# Headless tests for the controller mapping, with a simulated controller.
# Run: godot --headless --path godot -s res://tests/test_input.gd

const TEST_CONFIG := "user://test_input.cfg"

var failures := 0
var axes: Array[float] = []
var buttons: Array[bool] = []


func _init() -> void:
	test_calibration_maths()
	test_default_gamepad_mapping()
	test_wizard_maps_a_radio()
	test_wizard_reports_missing_movement()
	test_wizard_tells_buttons_from_switches()
	test_mapping_survives_a_restart()
	DirAccess.remove_absolute(ProjectSettings.globalize_path(TEST_CONFIG))
	print("\ninput tests: %s" % ("all passed" if failures == 0 else "%d FAILED checks" % failures))
	quit(1 if failures > 0 else 0)


func check(condition: bool, what: String) -> void:
	if not condition:
		failures += 1
		print("  FAIL: ", what)


func near(a: float, b: float, what: String, tolerance := 1e-4) -> void:
	check(absf(a - b) <= tolerance, "%s: got %f, expected %f" % [what, a, b])


func fake_mapper() -> StickMapper:
	axes.resize(StickMapper.AXIS_COUNT)
	axes.fill(0.0)
	buttons.resize(StickMapper.BUTTON_COUNT)
	buttons.fill(false)
	var mapper := StickMapper.new()
	mapper.config_path = TEST_CONFIG
	mapper.axis_source = func(_device: int, axis: int) -> float: return axes[axis]
	mapper.button_source = func(_device: int, button: int) -> bool: return buttons[button]
	mapper.device = 0
	mapper.device_name = "Test Radio"
	return mapper


# Move an axis through values, letting the wizard watch each one.
func sweep(wizard: MappingWizard, axis: int, values: Array[float]) -> void:
	for value in values:
		axes[axis] = value
		wizard.update()


func test_calibration_maths() -> void:
	print("calibration maths")
	# Off-centre stick with unequal ends still reaches exactly -1, 0 and +1.
	near(StickMapper.calibrate_centred(0.9, -0.8, 0.1, 0.9, false, 0.0), 1.0, "high end")
	near(StickMapper.calibrate_centred(-0.8, -0.8, 0.1, 0.9, false, 0.0), -1.0, "low end")
	near(StickMapper.calibrate_centred(0.1, -0.8, 0.1, 0.9, false, 0.0), 0.0, "centre")
	near(StickMapper.calibrate_centred(0.5, -0.8, 0.1, 0.9, false, 0.0), 0.5, "half way up")
	near(StickMapper.calibrate_centred(-0.35, -0.8, 0.1, 0.9, false, 0.0), -0.5, "half way down")
	near(StickMapper.calibrate_centred(5.0, -0.8, 0.1, 0.9, false, 0.0), 1.0, "clamped")
	near(StickMapper.calibrate_centred(0.9, -0.8, 0.1, 0.9, true, 0.0), -1.0, "inverted")
	# Deadband: nothing inside it, still full scale at the end.
	near(StickMapper.calibrate_centred(0.04, -1.0, 0.0, 1.0, false, 0.05), 0.0, "inside deadband")
	near(StickMapper.calibrate_centred(1.0, -1.0, 0.0, 1.0, false, 0.05), 1.0, "full stick with deadband")
	near(StickMapper.calibrate_centred(0.525, -1.0, 0.0, 1.0, false, 0.05), 0.5, "half stick with deadband")
	near(StickMapper.calibrate_throttle(-0.9, -0.9, 0.95, false), 0.0, "throttle bottom")
	near(StickMapper.calibrate_throttle(0.95, -0.9, 0.95, false), 1.0, "throttle top")
	near(StickMapper.calibrate_throttle(0.025, -0.9, 0.95, false), 0.5, "throttle middle")
	near(StickMapper.calibrate_throttle(0.95, -0.9, 0.95, true), 0.0, "throttle inverted")


func test_default_gamepad_mapping() -> void:
	print("default gamepad mapping")
	var mapper := fake_mapper()
	axes[JOY_AXIS_LEFT_Y] = -1.0 # stick up
	axes[JOY_AXIS_RIGHT_Y] = -1.0 # stick up = forward
	axes[JOY_AXIS_RIGHT_X] = 1.0
	axes[JOY_AXIS_LEFT_X] = -1.0
	var sticks := mapper.read_sticks()
	near(sticks[0], 1.0, "throttle up")
	near(sticks[1], 1.0, "roll right")
	near(sticks[2], 1.0, "pitch forward")
	near(sticks[3], -1.0, "yaw left")
	axes.fill(0.0)
	near(mapper.read_sticks()[0], 0.5, "spring-centred throttle rests at half")
	check(not mapper.switch_on("arm"), "arm button released")
	buttons[JOY_BUTTON_A] = true
	check(mapper.switch_on("arm"), "arm button pressed")
	check(mapper.switches["arm"]["toggle"], "gamepad arm is a toggle")
	# A controller reports nothing for an axis until it moves: read that as throttle down.
	var fresh := fake_mapper()
	near(fresh.read_sticks()[0], 0.0, "unreported throttle reads as zero")
	check(not fresh.throttle_seen(), "throttle not seen yet")
	axes[JOY_AXIS_LEFT_Y] = 0.01
	check(fresh.read_sticks()[0] > 0.4 and fresh.throttle_seen(), "throttle read once it reports")
	var none := StickMapper.new()
	near(none.read_sticks()[1], 0.0, "no device reads as centred")


# A radio in AETR order with imperfect ends and centres, arm and mode on
# switches that show up as axes, and pitch reading negative when pushed forward.
func test_wizard_maps_a_radio() -> void:
	print("wizard maps a radio")
	var mapper := fake_mapper()
	var wizard := MappingWizard.new(mapper)
	axes[0] = 0.02
	axes[1] = -0.03
	axes[2] = -0.97 # throttle down
	axes[3] = 0.01
	axes[4] = -1.0 # arm off
	axes[5] = -1.0 # mode, first position
	wizard.start()
	check(wizard.next().is_empty(), "rest step")

	sweep(wizard, 2, [-0.97, 0.0, 0.98])
	check(wizard.next().is_empty(), "throttle step")
	axes[2] = -0.97

	sweep(wizard, 0, [-0.96, 0.02, 0.99])
	check(wizard.next().is_empty(), "roll step")
	axes[0] = 0.02

	sweep(wizard, 1, [0.98, -0.03, -0.95]) # forward reads negative
	check(wizard.next().is_empty(), "pitch step")
	axes[1] = -0.03

	sweep(wizard, 3, [-0.99, 0.01, 0.97])
	check(wizard.next().is_empty(), "yaw step")

	check(not wizard.next().is_empty(), "centre step refuses a stick held over")
	axes[3] = 0.01
	check(wizard.next().is_empty(), "centre step")

	axes[4] = 1.0
	check(wizard.next().is_empty(), "arm step")
	sweep(wizard, 5, [1.0, 0.0])
	check(not wizard.next().is_empty(), "mode step refuses a switch left in the middle")
	sweep(wizard, 5, [1.0, -1.0]) # every position, back to the Acro end
	check(wizard.next().is_empty(), "mode step")
	check(not wizard.is_running(), "wizard finished")

	check(mapper.sticks["throttle"]["axis"] == 2, "throttle axis found")
	check(mapper.sticks["roll"]["axis"] == 0, "roll axis found")
	check(mapper.sticks["pitch"]["axis"] == 1, "pitch axis found")
	check(mapper.sticks["yaw"]["axis"] == 3, "yaw axis found")
	check(mapper.sticks["pitch"]["invert"], "pitch direction detected")
	check(mapper.switches["arm"]["kind"] == "axis" and mapper.switches["arm"]["index"] == 4, "arm switch found")
	check(mapper.switches["mode"]["index"] == 5, "mode switch found")
	check(mapper.switch_position("mode") == 0, "mode switch at its Acro end")
	axes[5] = 0.0
	check(mapper.switch_position("mode") == 1, "mode switch in the middle")
	axes[5] = 1.0
	check(mapper.switch_position("mode") == 2, "mode switch at the far end")
	check(mapper.switch_position("arm") == 2, "a two-position switch that is on reads 2")
	# An old saved setup has no ends for the mode switch: it reads as two positions.
	var old := fake_mapper()
	old.switches["mode"] = {"kind": "axis", "index": 5, "threshold": 0.5, "invert": false, "toggle": false}
	check(old.switch_position("mode") == -1, "unreported switch is unknown")
	axes[5] = 0.2
	check(old.switch_position("mode") == 0, "old setup, below threshold")
	axes[5] = 1.0
	check(old.switch_position("mode") == 2, "old setup, above threshold")
	axes[5] = 1.0

	# Fly it: every stick reaches exactly its ends and rests at zero.
	mapper.deadband = 0.0
	axes[0] = 0.02; axes[1] = -0.03; axes[2] = -0.97; axes[3] = 0.01; axes[4] = -1.0
	var rest := mapper.read_sticks()
	near(rest[0], 0.0, "throttle down")
	near(rest[1], 0.0, "roll centred")
	near(rest[2], 0.0, "pitch centred")
	near(rest[3], 0.0, "yaw centred")
	check(not mapper.switch_on("arm"), "arm off")
	axes[0] = 0.99; axes[1] = -0.95; axes[2] = 0.98; axes[3] = -0.99; axes[4] = 1.0
	var full := mapper.read_sticks()
	near(full[0], 1.0, "throttle up")
	near(full[1], 1.0, "roll right")
	near(full[2], 1.0, "pitch forward")
	near(full[3], -1.0, "yaw left")
	check(mapper.switch_on("arm"), "arm on")
	axes[1] = 0.98
	near(mapper.stick("pitch"), -1.0, "pitch back")


func test_wizard_reports_missing_movement() -> void:
	print("wizard reports missing movement")
	var mapper := fake_mapper()
	var wizard := MappingWizard.new(mapper)
	wizard.start()
	wizard.next()
	check(not wizard.next().is_empty(), "throttle step needs movement")
	check(wizard.step == MappingWizard.Step.THROTTLE, "step stays active after an error")
	sweep(wizard, 2, [-1.0, 1.0, 0.0])
	check(not wizard.next().is_empty(), "stick must be held at its end")
	axes[2] = 1.0
	check(wizard.next().is_empty(), "throttle accepted")
	# The throttle axis is taken: moving it again is not accepted as roll.
	sweep(wizard, 2, [-1.0, 1.0])
	check(not wizard.next().is_empty(), "an axis is only used once")
	check(not wizard.can_skip(), "sticks cannot be skipped")
	var before := mapper.sticks.duplicate(true)
	wizard.cancel()
	check(mapper.sticks == before, "cancelling keeps the old mapping")


func test_wizard_tells_buttons_from_switches() -> void:
	print("wizard tells buttons from switches")
	for latching in [false, true]:
		var mapper := fake_mapper()
		var wizard := MappingWizard.new(mapper)
		wizard.start()
		wizard.next()
		for axis in 4:
			sweep(wizard, axis, [-1.0, 1.0])
			wizard.next()
			axes[axis] = 0.0
		axes[0] = -1.0 # throttle down (axis 0 was mapped first)
		check(wizard.next().is_empty(), "centre step")
		check(not wizard.next().is_empty(), "arm step needs a switch")
		buttons[7] = true
		wizard.update()
		buttons[7] = latching # a push button is released again
		check(wizard.next().is_empty(), "arm step")
		check(wizard.can_skip(), "mode can be skipped")
		wizard.skip()
		check(not wizard.is_running(), "wizard finished")
		check(mapper.switches["arm"]["kind"] == "button" and mapper.switches["arm"]["index"] == 7, "arm button found")
		check(mapper.switches["arm"]["toggle"] == (not latching), "push button toggles, switch latches")
		check(mapper.switches["mode"]["kind"] == "none", "skipped mode stays unmapped")


func test_mapping_survives_a_restart() -> void:
	print("mapping survives a restart")
	var mapper := fake_mapper()
	mapper.sticks["roll"] = {"axis": 6, "min": -0.9, "center": 0.05, "max": 0.8, "invert": true}
	mapper.switches["arm"] = {"kind": "axis", "index": 4, "threshold": 0.1, "invert": false, "toggle": false}
	mapper.deadband = 0.07
	check(mapper.save_mapping(), "saved")

	var again := StickMapper.new()
	again.config_path = TEST_CONFIG
	check(again.select_device(3, "Test Radio"), "saved mapping found for the same controller")
	check(again.sticks["roll"] == mapper.sticks["roll"], "stick mapping restored")
	check(again.switches["arm"] == mapper.switches["arm"], "switch mapping restored")
	near(again.deadband, 0.07, "deadband restored")
	check(again.last_device_name() == "Test Radio", "last controller remembered")

	var other := StickMapper.new()
	other.config_path = TEST_CONFIG
	check(not other.select_device(0, "Some Gamepad"), "another controller has no saved mapping")
	check(other.sticks["roll"]["axis"] == JOY_AXIS_RIGHT_X, "and starts from the defaults")
	other.save_mapping()
	check(again.load_mapping(), "saving one controller keeps the other's mapping")
