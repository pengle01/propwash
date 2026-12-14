class_name MappingWizard
extends RefCounted

# Step-by-step channel mapping and calibration. It never assumes an axis
# order: each step asks for one control to be moved and picks whichever raw
# axis (or button) responded. Call update() every frame, show prompt(), and
# call next() or skip() when the pilot confirms.

enum Step { REST, THROTTLE, ROLL, PITCH, YAW, CENTRE, ARM, MODE, DONE }

const MIN_STICK_TRAVEL := 0.5 # raw units an axis must move to count as "the stick"
const MIN_SWITCH_TRAVEL := 0.5

var mapper: StickMapper
var step: Step = Step.DONE

var _low: Array[float] = []
var _high: Array[float] = []
var _baseline: Array[float] = []
var _buttons_seen: Array[bool] = []
var _buttons_at_start: Array[bool] = []
var _used_axes: Array[int] = []
var _sticks := {}
var _switches := {}


func _init(stick_mapper: StickMapper) -> void:
	mapper = stick_mapper


func start() -> void:
	step = Step.REST
	_used_axes.clear()
	_sticks = {}
	_switches = {
		"arm": {"kind": "none", "index": 0, "threshold": 0.0, "invert": false, "toggle": false},
		"mode": {"kind": "none", "index": 0, "threshold": 0.0, "invert": false, "toggle": false},
	}
	_begin_step()


func cancel() -> void:
	step = Step.DONE


func is_running() -> bool:
	return step != Step.DONE


func can_skip() -> bool:
	return step == Step.ARM or step == Step.MODE


func prompt() -> String:
	match step:
		Step.REST:
			return "Centre both sticks, pull the throttle fully down and switch arm off. Then press Next."
		Step.THROTTLE:
			return "THROTTLE: move it fully down, then fully up, and hold it UP. Then press Next."
		Step.ROLL:
			return "ROLL: move the stick fully left, then fully right, and hold it RIGHT. Then press Next."
		Step.PITCH:
			return "PITCH: move the stick fully back, then fully forward, and hold it FORWARD. Then press Next."
		Step.YAW:
			return "YAW: move the stick fully left, then fully right, and hold it RIGHT. Then press Next."
		Step.CENTRE:
			return "Let the sticks centre and pull the throttle fully down. Then press Next."
		Step.ARM:
			return "ARM: flip your arm switch ON (or press and release the arm button). Then press Next, or Skip."
		Step.MODE:
			return "MODE: move your flight-mode switch to every position and back, then leave it at the end you want for ACRO. Then press Next, or Skip. (Other end = Angle, middle = Horizon.)"
	return ""


# Track what has moved since the current step began.
func update() -> void:
	if not is_running():
		return
	for axis in StickMapper.AXIS_COUNT:
		var value := mapper.raw_axis(axis)
		_low[axis] = minf(_low[axis], value)
		_high[axis] = maxf(_high[axis], value)
	for button in StickMapper.BUTTON_COUNT:
		if mapper.raw_button(button) and not _buttons_at_start[button]:
			_buttons_seen[button] = true


# Confirms the current step. Returns "" on success, or a message saying what
# was missing (the step then stays active).
func next() -> String:
	update()
	match step:
		Step.REST:
			pass
		Step.THROTTLE, Step.ROLL, Step.PITCH, Step.YAW:
			var error := _take_stick(_stick_name())
			if not error.is_empty():
				return error
		Step.CENTRE:
			var error := _take_centres()
			if not error.is_empty():
				return error
		Step.ARM:
			var error := _take_switch("arm")
			if not error.is_empty():
				return error
		Step.MODE:
			var error := _take_mode_switch()
			if not error.is_empty():
				return error
	_advance()
	return ""


func skip() -> void:
	if can_skip():
		_advance()


func _stick_name() -> String:
	match step:
		Step.THROTTLE:
			return "throttle"
		Step.ROLL:
			return "roll"
		Step.PITCH:
			return "pitch"
	return "yaw"


func _advance() -> void:
	step = (step + 1) as Step
	if step == Step.DONE:
		mapper.sticks = _sticks
		mapper.switches = _switches
		mapper.save_mapping()
	else:
		_begin_step()


func _begin_step() -> void:
	_low.resize(StickMapper.AXIS_COUNT)
	_high.resize(StickMapper.AXIS_COUNT)
	_baseline.resize(StickMapper.AXIS_COUNT)
	_buttons_seen.resize(StickMapper.BUTTON_COUNT)
	_buttons_at_start.resize(StickMapper.BUTTON_COUNT)
	for axis in StickMapper.AXIS_COUNT:
		var value := mapper.raw_axis(axis)
		_low[axis] = value
		_high[axis] = value
		_baseline[axis] = value
	for button in StickMapper.BUTTON_COUNT:
		_buttons_seen[button] = false
		_buttons_at_start[button] = mapper.raw_button(button)


# The axis that travelled furthest during this step is the stick.
func _take_stick(name: String) -> String:
	var best := -1
	var best_travel := 0.0
	for axis in StickMapper.AXIS_COUNT:
		if axis in _used_axes:
			continue
		var travel := _high[axis] - _low[axis]
		if travel > best_travel:
			best_travel = travel
			best = axis
	if best < 0 or best_travel < MIN_STICK_TRAVEL:
		return "No movement seen. Move the %s stick through its full range." % name
	var now := mapper.raw_axis(best)
	var middle := 0.5 * (_low[best] + _high[best])
	if absf(now - middle) < 0.25 * best_travel:
		return "Hold the stick at the end named above while you press Next."
	_sticks[name] = {
		"axis": best,
		"min": _low[best],
		"center": middle,
		"max": _high[best],
		"invert": now < middle, # the held end is the positive one
	}
	_used_axes.append(best)
	return ""


func _take_centres() -> String:
	for name in ["roll", "pitch", "yaw"]:
		var c: Dictionary = _sticks[name]
		var now := mapper.raw_axis(c["axis"])
		var span: float = c["max"] - c["min"]
		if now < c["min"] + 0.3 * span or now > c["max"] - 0.3 * span:
			return "The %s stick is not centred." % name
		c["center"] = now
	var t: Dictionary = _sticks["throttle"]
	var throttle := StickMapper.calibrate_throttle(mapper.raw_axis(t["axis"]), t["min"], t["max"], t["invert"])
	if throttle > 0.1:
		return "Pull the throttle fully down."
	return ""


func _take_switch(name: String) -> String:
	for button in StickMapper.BUTTON_COUNT:
		if _buttons_seen[button]:
			# Still held: a latching switch. Released again: a push button.
			_switches[name] = {
				"kind": "button", "index": button, "threshold": 0.0, "invert": false,
				"toggle": not mapper.raw_button(button),
			}
			return ""
	var best := -1
	var best_travel := 0.0
	for axis in StickMapper.AXIS_COUNT:
		if axis in _used_axes:
			continue
		var travel := absf(mapper.raw_axis(axis) - _baseline[axis])
		if travel > best_travel:
			best_travel = travel
			best = axis
	if best < 0 or best_travel < MIN_SWITCH_TRAVEL:
		return "Nothing detected. Move the switch and leave it there, or press Skip."
	var on_value := mapper.raw_axis(best)
	_switches[name] = {
		"kind": "axis", "index": best, "threshold": 0.5 * (on_value + _baseline[best]),
		"invert": on_value < _baseline[best], "toggle": false,
	}
	_used_axes.append(best)
	return ""


# The mode switch is moved through its whole range and left at the Acro end,
# so both ends are known: "off" = where it rests now, "on" = the far end.
func _take_mode_switch() -> String:
	for button in StickMapper.BUTTON_COUNT:
		if _buttons_seen[button]:
			_switches["mode"] = {"kind": "button", "index": button, "threshold": 0.0, "invert": false, "toggle": false}
			return ""
	var best := -1
	var best_travel := 0.0
	for axis in StickMapper.AXIS_COUNT:
		if axis in _used_axes:
			continue
		var travel := _high[axis] - _low[axis]
		if travel > best_travel:
			best_travel = travel
			best = axis
	if best < 0 or best_travel < MIN_SWITCH_TRAVEL:
		return "Nothing detected. Move the switch to both ends, or press Skip."
	var now := mapper.raw_axis(best)
	var at_low := now < _low[best] + 0.25 * best_travel
	var at_high := now > _high[best] - 0.25 * best_travel
	if not at_low and not at_high:
		return "Leave the switch at one end (the one you want for Acro), not in the middle."
	var off := _low[best] if at_low else _high[best]
	var on := _high[best] if at_low else _low[best]
	_switches["mode"] = {
		"kind": "axis", "index": best, "threshold": 0.5 * (off + on), "invert": on < off, "toggle": false,
		"off": off, "on": on,
	}
	_used_axes.append(best)
	return ""
