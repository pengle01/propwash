class_name StickMapper
extends RefCounted

# Turns one USB controller's raw axes and buttons into transmitter channels:
# throttle, roll, pitch, yaw, plus arm and mode switches. Works for a radio in
# USB Joystick (HID) mode and for an ordinary gamepad. The mapping and
# calibration are saved per device name, so each controller keeps its own.

const STICKS: Array[String] = ["throttle", "roll", "pitch", "yaw"]
const SWITCHES: Array[String] = ["arm", "mode"]
const CONFIG_PATH := "user://input.cfg"
const AXIS_COUNT := 10 # Godot reports up to JOY_AXIS_MAX axes per device
const BUTTON_COUNT := 32

var device := -1 # Godot joypad id; -1 = none
var device_name := ""
var deadband := 0.02 # roll, pitch and yaw; stick units 0..1
var config_path := CONFIG_PATH

# stick name -> { axis: int, min: float, center: float, max: float, invert: bool }
# After calibration + = stick right / forward / right, throttle up = 1.
var sticks := {}
# switch name -> { kind: "none" | "button" | "axis", index: int, threshold: float,
#                  invert: bool, toggle: bool }
# toggle = a momentary button that flips the state on each press.
# An axis switch set up by the wizard also has "off" and "on": the raw values
# at its two ends, which is what lets a three-position switch be read.
var switches := {}

# Axes that have reported a value. A controller reports nothing for an axis
# until it first moves, so an untouched axis reads 0 whatever its position.
var _axis_seen := {}

# Raw input, replaceable so the mapper can be tested without hardware.
var axis_source: Callable = func(dev: int, axis: int) -> float:
	return Input.get_joy_axis(dev, axis as JoyAxis)
var button_source: Callable = func(dev: int, button: int) -> bool:
	return Input.is_joy_button_pressed(dev, button as JoyButton)


func _init() -> void:
	reset_to_defaults()


# A Mode 2 gamepad: left stick throttle/yaw, right stick pitch/roll, A arms.
func reset_to_defaults() -> void:
	deadband = 0.02
	sticks = {
		"throttle": {"axis": JOY_AXIS_LEFT_Y, "min": -1.0, "center": 0.0, "max": 1.0, "invert": true},
		"roll": {"axis": JOY_AXIS_RIGHT_X, "min": -1.0, "center": 0.0, "max": 1.0, "invert": false},
		"pitch": {"axis": JOY_AXIS_RIGHT_Y, "min": -1.0, "center": 0.0, "max": 1.0, "invert": true},
		"yaw": {"axis": JOY_AXIS_LEFT_X, "min": -1.0, "center": 0.0, "max": 1.0, "invert": false},
	}
	switches = {
		"arm": {"kind": "button", "index": JOY_BUTTON_A, "threshold": 0.0, "invert": false, "toggle": true},
		"mode": {"kind": "none", "index": 0, "threshold": 0.0, "invert": false, "toggle": false},
	}


# Use this controller: load its saved mapping, or start from the defaults.
# Returns true if a saved mapping was found.
func select_device(new_device: int, name: String) -> bool:
	device = new_device
	device_name = name
	_axis_seen = {}
	if load_mapping():
		return true
	reset_to_defaults()
	return false


func has_device() -> bool:
	return device >= 0


func raw_axis(axis: int) -> float:
	if not has_device():
		return 0.0
	var value: float = axis_source.call(device, axis)
	if value != 0.0:
		_axis_seen[axis] = true
	return value


# False until the throttle axis has reported a position (see _axis_seen).
func throttle_seen() -> bool:
	return _axis_seen.has(int(sticks["throttle"]["axis"]))


func has_saved_mapping() -> bool:
	var file := ConfigFile.new()
	return file.load(config_path) == OK and file.has_section(_section())


func raw_button(button: int) -> bool:
	return button_source.call(device, button) if has_device() else false


# Calibrated stick: throttle 0..1; roll, pitch and yaw -1..1.
func stick(name: String) -> float:
	var c: Dictionary = sticks[name]
	var raw := raw_axis(c["axis"])
	if name == "throttle":
		if not _axis_seen.has(int(c["axis"])):
			return 0.0 # position unknown: read as throttle down, never as half
		return calibrate_throttle(raw, c["min"], c["max"], c["invert"])
	return calibrate_centred(raw, c["min"], c["center"], c["max"], c["invert"], deadband)


# [throttle, roll, pitch, yaw]
func read_sticks() -> Array[float]:
	return [stick("throttle"), stick("roll"), stick("pitch"), stick("yaw")]


# Whether a switch (or button) is currently on / held.
func switch_on(name: String) -> bool:
	var s: Dictionary = switches[name]
	match s["kind"]:
		"button":
			return raw_button(s["index"])
		"axis":
			return (raw_axis(s["index"]) > s["threshold"]) != s["invert"]
	return false


# Position of a two- or three-position switch: 0 = the "off" end, 1 = middle,
# 2 = the "on" end. -1 = not mapped, or the controller has not reported it yet.
func switch_position(name: String) -> int:
	var s: Dictionary = switches[name]
	match s["kind"]:
		"button":
			return 2 if raw_button(s["index"]) else 0
		"axis":
			var raw := raw_axis(s["index"])
			if not _axis_seen.has(int(s["index"])):
				return -1
			if s.has("off") and s.has("on") and absf(s["on"] - s["off"]) > 0.01:
				var t: float = (raw - s["off"]) / (s["on"] - s["off"])
				return 0 if t < 0.25 else (1 if t < 0.75 else 2)
			return 2 if switch_on(name) else 0
	return -1


# Endpoint + centre calibration for a self-centring axis. The two halves are
# scaled separately, so an off-centre stick still reaches exactly -1 and +1.
static func calibrate_centred(raw: float, low: float, center: float, high: float, invert: bool, band: float) -> float:
	var value := 0.0
	if raw >= center:
		value = (raw - center) / maxf(high - center, 0.0001)
	else:
		value = (raw - center) / maxf(center - low, 0.0001)
	value = clampf(value, -1.0, 1.0)
	if band > 0.0:
		value = signf(value) * maxf(0.0, absf(value) - band) / (1.0 - band)
	return -value if invert else value


static func calibrate_throttle(raw: float, low: float, high: float, invert: bool) -> float:
	var value := clampf((raw - low) / maxf(high - low, 0.0001), 0.0, 1.0)
	return 1.0 - value if invert else value


func save_mapping() -> bool:
	if device_name.is_empty():
		return false
	var file := ConfigFile.new()
	file.load(config_path) # keep other devices' sections; a missing file is fine
	var section := _section()
	file.set_value(section, "deadband", deadband)
	for name in STICKS:
		file.set_value(section, "stick_" + name, sticks[name])
	for name in SWITCHES:
		file.set_value(section, "switch_" + name, switches[name])
	file.set_value("general", "last_device", device_name)
	return file.save(config_path) == OK


func load_mapping() -> bool:
	var file := ConfigFile.new()
	if file.load(config_path) != OK or not file.has_section(_section()):
		return false
	var section := _section()
	var loaded_sticks := {}
	var loaded_switches := {}
	for name in STICKS:
		var value: Variant = file.get_value(section, "stick_" + name, null)
		if not _valid(value, ["axis", "min", "center", "max", "invert"]):
			return false
		loaded_sticks[name] = value
	for name in SWITCHES:
		var value: Variant = file.get_value(section, "switch_" + name, null)
		if not _valid(value, ["kind", "index", "threshold", "invert", "toggle"]):
			return false
		loaded_switches[name] = value
	sticks = loaded_sticks
	switches = loaded_switches
	deadband = clampf(float(file.get_value(section, "deadband", 0.02)), 0.0, 0.5)
	return true


# Name of the controller used last time, or "" if none was saved.
func last_device_name() -> String:
	var file := ConfigFile.new()
	if file.load(config_path) != OK:
		return ""
	return str(file.get_value("general", "last_device", ""))


func _section() -> String:
	return "device:" + device_name


static func _valid(value: Variant, keys: Array) -> bool:
	if typeof(value) != TYPE_DICTIONARY:
		return false
	for key in keys:
		if not (value as Dictionary).has(key):
			return false
	return true
