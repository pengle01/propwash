class_name InputSetupPanel
extends PanelContainer

# Controller setup: live view of the raw axes and the calibrated channels, the
# mapping wizard, per-channel reverse and the deadband. Every change is saved
# straight away, per controller.

signal closed

var mapper: StickMapper
var wizard: MappingWizard

var _device_label: Label
var _raw_bars: Array[ProgressBar] = []
var _raw_labels: Array[Label] = []
var _channel_bars := {}
var _channel_values := {}
var _invert_boxes := {}
var _switch_labels := {}
var _deadband: SpinBox
var _prompt: Label
var _error: Label
var _start: Button
var _next: Button
var _skip: Button
var _cancel: Button


func setup(stick_mapper: StickMapper) -> void:
	mapper = stick_mapper
	wizard = MappingWizard.new(mapper)


func _ready() -> void:
	custom_minimum_size = Vector2(820.0, 0.0)
	set_anchors_and_offsets_preset(Control.PRESET_CENTER)
	grow_horizontal = Control.GROW_DIRECTION_BOTH
	grow_vertical = Control.GROW_DIRECTION_BOTH
	var style := StyleBoxFlat.new()
	style.bg_color = Color(0.11, 0.12, 0.14, 0.98) # opaque: the HUD must not show through
	style.set_corner_radius_all(6)
	add_theme_stylebox_override("panel", style)

	var margin := MarginContainer.new()
	for side in ["left", "right", "top", "bottom"]:
		margin.add_theme_constant_override("margin_" + side, 16)
	add_child(margin)
	var root := VBoxContainer.new()
	root.add_theme_constant_override("separation", 10)
	margin.add_child(root)

	var title := Label.new()
	title.text = "Controller setup"
	title.add_theme_font_size_override("font_size", 22)
	root.add_child(title)
	_device_label = Label.new()
	root.add_child(_device_label)

	var columns := HBoxContainer.new()
	columns.add_theme_constant_override("separation", 28)
	root.add_child(columns)

	# Left: what the controller sends.
	var raw := GridContainer.new()
	raw.columns = 2
	raw.add_theme_constant_override("h_separation", 10)
	columns.add_child(raw)
	raw.add_child(_heading("Raw axis"))
	raw.add_child(_heading("Position"))
	for axis in StickMapper.AXIS_COUNT:
		var label := Label.new()
		label.custom_minimum_size.x = 130.0
		raw.add_child(label)
		_raw_labels.append(label)
		var bar := _bar(-1.0, 1.0)
		raw.add_child(bar)
		_raw_bars.append(bar)

	# Right: what the flight controller receives.
	var right := VBoxContainer.new()
	right.add_theme_constant_override("separation", 8)
	columns.add_child(right)
	var channels := GridContainer.new()
	channels.columns = 4
	channels.add_theme_constant_override("h_separation", 10)
	right.add_child(channels)
	channels.add_child(_heading("Channel"))
	channels.add_child(_heading("Output"))
	channels.add_child(_heading(""))
	channels.add_child(_heading("Reverse"))
	for name in StickMapper.STICKS:
		var label := Label.new()
		label.text = name.capitalize()
		channels.add_child(label)
		var bar := _bar(0.0 if name == "throttle" else -1.0, 1.0)
		channels.add_child(bar)
		_channel_bars[name] = bar
		var value := Label.new()
		value.custom_minimum_size.x = 52.0
		channels.add_child(value)
		_channel_values[name] = value
		var box := CheckBox.new()
		box.toggled.connect(_on_invert.bind(name))
		channels.add_child(box)
		_invert_boxes[name] = box
	for name in StickMapper.SWITCHES:
		var label := Label.new()
		right.add_child(label)
		_switch_labels[name] = label

	var deadband_row := HBoxContainer.new()
	right.add_child(deadband_row)
	var deadband_label := Label.new()
	deadband_label.text = "Deadband (roll, pitch, yaw) %"
	deadband_row.add_child(deadband_label)
	_deadband = SpinBox.new()
	_deadband.min_value = 0.0
	_deadband.max_value = 20.0
	_deadband.step = 0.5
	_deadband.value_changed.connect(_on_deadband)
	deadband_row.add_child(_deadband)

	root.add_child(HSeparator.new())
	_prompt = Label.new()
	_prompt.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_prompt.custom_minimum_size.y = 48.0
	root.add_child(_prompt)
	_error = Label.new()
	_error.add_theme_color_override("font_color", Color(1.0, 0.45, 0.35))
	root.add_child(_error)

	var buttons := HBoxContainer.new()
	buttons.add_theme_constant_override("separation", 8)
	root.add_child(buttons)
	_start = _button(buttons, "Run setup", _on_start)
	_next = _button(buttons, "Next (Enter)", _on_next)
	_skip = _button(buttons, "Skip", _on_skip)
	_cancel = _button(buttons, "Cancel setup", _on_cancel)
	_button(buttons, "Reset to gamepad defaults", _on_reset)
	_button(buttons, "Close (F1)", close)


func open() -> void:
	_error.text = ""
	show()


func start_wizard() -> void:
	_on_start()
	_error.text = "This controller has not been set up yet. Follow the steps below."


func close() -> void:
	wizard.cancel()
	hide()
	closed.emit()


func _process(_delta: float) -> void:
	if not visible or mapper == null:
		return
	wizard.update()

	if mapper.has_device():
		_device_label.text = "Controller: %s" % mapper.device_name
	else:
		_device_label.text = "No controller found. Plug in the radio (EdgeTX: USB Joystick mode) or a gamepad."

	var used := {}
	for name in StickMapper.STICKS:
		used[int(mapper.sticks[name]["axis"])] = name
	for name in StickMapper.SWITCHES:
		if mapper.switches[name]["kind"] == "axis":
			used[int(mapper.switches[name]["index"])] = name
	for axis in StickMapper.AXIS_COUNT:
		_raw_bars[axis].value = mapper.raw_axis(axis)
		_raw_labels[axis].text = "%d  %s" % [axis, used.get(axis, "")]

	for name in StickMapper.STICKS:
		var value := mapper.stick(name)
		_channel_bars[name].value = value
		_channel_values[name].text = "%+.2f" % value
		_invert_boxes[name].set_pressed_no_signal(mapper.sticks[name]["invert"])
	for name in StickMapper.SWITCHES:
		var s: Dictionary = mapper.switches[name]
		var source := "not mapped"
		if s["kind"] == "button":
			source = "button %d%s" % [s["index"], " (press to toggle)" if s["toggle"] else ""]
		elif s["kind"] == "axis":
			source = "axis %d" % s["index"]
		var state := "" if s["kind"] == "none" else ("   ON" if mapper.switch_on(name) else "   off")
		_switch_labels[name].text = "%s: %s%s" % [name.capitalize(), source, state]
	_deadband.set_value_no_signal(mapper.deadband * 100.0)

	var running := wizard.is_running()
	_prompt.text = wizard.prompt() if running else \
			"Run setup to map the sticks and switches and calibrate their ends. Check the result with the bars above."
	_start.disabled = running or not mapper.has_device()
	_next.disabled = not running
	_skip.disabled = not (running and wizard.can_skip())
	_cancel.disabled = not running


func _unhandled_key_input(event: InputEvent) -> void:
	var key := event as InputEventKey
	if not visible or key == null or not key.pressed or key.echo:
		return
	if key.keycode == KEY_ENTER or key.keycode == KEY_KP_ENTER:
		if wizard.is_running():
			_on_next()
		get_viewport().set_input_as_handled()


func _on_start() -> void:
	_error.text = ""
	wizard.start()


func _on_next() -> void:
	_error.text = wizard.next()
	if not wizard.is_running():
		_error.text = ""
		_prompt.text = "Setup saved."


func _on_skip() -> void:
	_error.text = ""
	wizard.skip()


func _on_cancel() -> void:
	_error.text = ""
	wizard.cancel()


func _on_reset() -> void:
	wizard.cancel()
	mapper.reset_to_defaults()
	mapper.save_mapping()


func _on_invert(pressed: bool, name: String) -> void:
	mapper.sticks[name]["invert"] = pressed
	mapper.save_mapping()


func _on_deadband(value: float) -> void:
	mapper.deadband = value / 100.0
	mapper.save_mapping()


func _heading(text: String) -> Label:
	var label := Label.new()
	label.text = text
	label.add_theme_color_override("font_color", Color(0.7, 0.7, 0.7))
	return label


func _bar(low: float, high: float) -> ProgressBar:
	var bar := ProgressBar.new()
	bar.min_value = low
	bar.max_value = high
	bar.step = 0.001
	bar.show_percentage = false
	bar.custom_minimum_size = Vector2(190.0, 16.0)
	bar.size_flags_vertical = Control.SIZE_SHRINK_CENTER
	return bar


func _button(parent: Control, text: String, action: Callable) -> Button:
	var button := Button.new()
	button.text = text
	button.focus_mode = Control.FOCUS_NONE # Space and Enter must not press it by accident
	button.pressed.connect(action)
	parent.add_child(button)
	return button
