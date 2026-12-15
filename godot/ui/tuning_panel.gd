class_name TuningPanel
extends PanelContainer

# Live tuning: edits the drone preset (rates, PID, filters, modes, drone
# parameters) while flying. Every change goes to the sim at once, as preset
# JSON, and the sim checks it; nothing about the flight model lives here.
# Profiles are saved to user://presets and can be picked from the list.

signal preset_selected(path: String) # the pilot chose another preset
signal tick_rate_chosen(hz: int) # the pilot chose another physics rate
signal closed

const AXES: Array[String] = ["Roll", "Pitch", "Yaw"]
const RATE_TYPES: Array[String] = ["betaflight", "actual", "kiss", "raceflight", "quick"]
const TICK_RATES: Array[int] = [250, 500, 1000, 2000]
const FC := "flight_controller/"

# Tab -> rows. A row is [label, path, min, max, step] for a number,
# ["axis", label, key, min, max, step] for a roll/pitch/yaw triple,
# ["slider", label, path, min, max, step] for a slider with its value shown,
# ["sci", label, path] for very small numbers typed as text,
# ["bool", label, path], or ["head", text].
const LAYOUT := {
	"Rates": [
		["axis", "RC rate / centre", "rc_rate", 0.0, 255.0, 0.01],
		["axis", "Rate / max rate", "rate", 0.0, 255.0, 0.01],
		["axis", "Expo", "expo", 0.0, 1.0, 0.01],
		["Rate limit (deg/s)", FC + "rate_limit_deg_s", 100.0, 2000.0, 1.0],
		["Stick deadband (0-1)", FC + "deadband", 0.0, 0.3, 0.005],
		["Radio link rate (Hz, 0 = every step)", FC + "rx_rate_hz", 0.0, 1000.0, 1.0],
		["Stick smoothing factor", FC + "rc_smoothing_auto_factor", 0.0, 250.0, 1.0],
	],
	"PID": [
		["axis", "P", "p", 0.0, 250.0, 1.0],
		["axis", "I", "i", 0.0, 250.0, 1.0],
		["axis", "D max", "d", 0.0, 250.0, 1.0],
		["axis", "D min", "d_min", 0.0, 250.0, 1.0],
		["axis", "Feedforward", "f", 0.0, 1000.0, 1.0],
		["head", "D boost"],
		["D min gain", FC + "d_min_gain", 0.0, 100.0, 1.0],
		["D min advance", FC + "d_min_advance", 0.0, 200.0, 1.0],
		["head", "I-term"],
		["I-term relax cutoff (Hz, 0 = off)", FC + "iterm_relax_cutoff_hz", 0.0, 50.0, 1.0],
		["I-term windup (% of motor range)", FC + "iterm_windup", 30.0, 100.0, 1.0],
		["I-term limit", FC + "iterm_limit", 0.0, 500.0, 5.0],
		["head", "Feedforward"],
		["Smoothing", FC + "feedforward_smooth_factor", 0.0, 95.0, 1.0],
		["Boost", FC + "feedforward_boost", 0.0, 50.0, 1.0],
		["Max rate limit", FC + "feedforward_max_rate_limit", 0.0, 200.0, 1.0],
		["head", "Throttle effects"],
		["Anti-gravity gain (0 = off)", FC + "anti_gravity_gain", 0.0, 250.0, 5.0],
		["TPA: D reduction at full throttle (%)", FC + "tpa_rate", 0.0, 100.0, 1.0],
		["TPA breakpoint (throttle 0-1)", FC + "tpa_breakpoint", 0.0, 0.99, 0.01],
		["PID sum limit", FC + "pidsum_limit", 100.0, 1000.0, 10.0],
		["PID sum limit, yaw", FC + "pidsum_limit_yaw", 100.0, 1000.0, 10.0],
	],
	"Filters": [
		["head", "Gyro lowpass (Hz, 0 = off)"],
		["Lowpass 1 at zero throttle", FC + "gyro_lpf1_min_hz", 0.0, 1000.0, 5.0],
		["Lowpass 1 at full throttle", FC + "gyro_lpf1_max_hz", 0.0, 1000.0, 5.0],
		["Lowpass 1 curve", FC + "gyro_lpf1_expo", 0.0, 10.0, 1.0],
		["Lowpass 2", FC + "gyro_lpf2_hz", 0.0, 1000.0, 5.0],
		["head", "D-term lowpass (Hz, 0 = off)"],
		["Lowpass 1 at zero throttle", FC + "dterm_lpf1_min_hz", 0.0, 500.0, 5.0],
		["Lowpass 1 at full throttle", FC + "dterm_lpf1_max_hz", 0.0, 500.0, 5.0],
		["Lowpass 1 curve", FC + "dterm_lpf1_expo", 0.0, 10.0, 1.0],
		["Lowpass 2", FC + "dterm_lpf2_hz", 0.0, 500.0, 5.0],
		["head", "Other"],
		["Yaw P lowpass", FC + "yaw_lowpass_hz", 0.0, 500.0, 5.0],
	],
	"Modes": [
		["head", "Angle"],
		["Max tilt at full stick (deg)", FC + "angle_limit_deg", 10.0, 85.0, 1.0],
		["Levelling strength", FC + "angle_strength", 0.0, 200.0, 1.0],
		["head", "Horizon"],
		["Levelling strength", FC + "horizon_strength", 0.0, 200.0, 1.0],
		["Levelling gone at stick (%)", FC + "horizon_limit_sticks", 10.0, 200.0, 1.0],
		["Levelling gone at tilt (deg)", FC + "horizon_limit_deg", 10.0, 250.0, 5.0],
		["head", "Motors"],
		["bool", "Airmode", FC + "airmode"],
		["Motor idle (0-1)", FC + "motor_idle", 0.0, 0.3, 0.005],
		["Motor output limit (0-1)", FC + "motor_output_limit", 0.3, 1.0, 0.01],
		["Thrust linearisation (%)", FC + "thrust_linear", 0.0, 150.0, 1.0],
		["Throttle boost", FC + "throttle_boost", 0.0, 100.0, 1.0],
	],
	"Aero": [
		["head", "Prop wash (wobble in your own wake)"],
		["slider", "Strength (0 = off)", "aerodynamics/prop_wash_strength", 0.0, 3.0, 0.05],
		["Thrust fluctuation (0-1)", "aerodynamics/prop_wash_amplitude", 0.0, 1.0, 0.01],
		["Mean thrust loss (0-1)", "aerodynamics/prop_wash_mean_loss", 0.0, 1.0, 0.01],
		["Fluctuation from (Hz)", "aerodynamics/prop_wash_min_hz", 0.5, 200.0, 0.5],
		["Fluctuation to (Hz)", "aerodynamics/prop_wash_max_hz", 0.5, 200.0, 0.5],
		["head", "Ground effect"],
		["slider", "Strength (0 = off)", "aerodynamics/ground_effect_strength", 0.0, 3.0, 0.05],
		["Largest thrust gain (x)", "aerodynamics/ground_effect_max", 1.0, 3.0, 0.01],
		["head", "Ceiling and walls (suction)"],
		["slider", "Ceiling pull (0 = off)", "aerodynamics/ceiling_effect_strength", 0.0, 3.0, 0.05],
		["Largest ceiling thrust gain (x)", "aerodynamics/ceiling_effect_max", 1.0, 3.0, 0.01],
		["slider", "Wall pull (0 = off)", "aerodynamics/wall_effect_strength", 0.0, 3.0, 0.05],
		["head", "Bumps"],
		["Bounce (0 dead - 1 lively)", "collision/restitution", 0.0, 1.0, 0.01],
		["Friction on surfaces", "collision/friction", 0.0, 2.0, 0.01],
		["Crash above this hit speed (m/s)", "collision/crash_speed_m_s", 0.5, 50.0, 0.1],
		["Guard radius (m, 0 = from prop)", "collision/guard_radius_m", 0.0, 0.3, 0.001],
		["head", "Drag"],
		["sci", "Rotor drag (N s/m per rad/s)", "aerodynamics/rotor_drag_coeff"],
		["sci", "Body drag area, sideways (m2)", "aerodynamics/body_drag_area_m2/0"],
		["sci", "Body drag area, vertical (m2)", "aerodynamics/body_drag_area_m2/1"],
		["sci", "Body drag area, forward (m2)", "aerodynamics/body_drag_area_m2/2"],
		["head", "Propeller"],
		["Prop radius (m, 0 = off)", "motor/prop_radius_m", 0.0, 0.3, 0.0005],
		["Effective pitch (m, 0 = off)", "motor/prop_effective_pitch_m", 0.0, 0.5, 0.001],
		["Air density (kg/m3)", "aerodynamics/air_density_kg_m3", 0.5, 1.5, 0.005],
	],
	"Flaws": [
		["head", "What makes a real drone drift (0 = a perfect drone in still air)"],
		["slider", "All of them (0 = off)", "imperfections/strength", 0.0, 3.0, 0.05],
		["head", "Sensors"],
		["Level error, Angle/Horizon (deg)", "imperfections/level_error_deg", 0.0, 10.0, 0.1],
		["Gyro offset (deg/s)", "imperfections/gyro_bias_deg_s", 0.0, 10.0, 0.05],
		["Gyro noise (deg/s)", "imperfections/gyro_noise_deg_s", 0.0, 20.0, 0.1],
		["head", "Airframe"],
		["Motor thrust difference (0-0.3)", "imperfections/thrust_mismatch", 0.0, 0.3, 0.005],
		["Weight off-centre (m)", "imperfections/cg_offset_m", 0.0, 0.05, 0.0005],
		["head", "Air"],
		["Gusts outdoors (m/s)", "imperfections/turbulence_m_s", 0.0, 10.0, 0.1],
		["Fastest gust (Hz)", "imperfections/turbulence_max_hz", 0.1, 10.0, 0.1],
		["Own downwash off the floor (0-1)", "imperfections/recirculation", 0.0, 1.0, 0.01],
		["head", "Which way it drifts"],
		["Seed (0 = new every flight)", "imperfections/seed", 0.0, 999999.0, 1.0],
	],
	"Drone": [
		["head", "Body"],
		["Mass (kg)", "body/mass_kg", 0.005, 5.0, 0.001],
		["sci", "Inertia, pitch axis (kg m2)", "body/inertia_diag_kg_m2/0"],
		["sci", "Inertia, yaw axis (kg m2)", "body/inertia_diag_kg_m2/1"],
		["sci", "Inertia, roll axis (kg m2)", "body/inertia_diag_kg_m2/2"],
		["head", "Motor and prop"],
		["KV (rpm/V)", "motor/kv_rpm_per_volt", 100.0, 60000.0, 1.0],
		["sci", "Resistance (ohm)", "motor/resistance_ohm"],
		["sci", "Rotor inertia (kg m2)", "motor/rotor_inertia_kg_m2"],
		["sci", "Thrust constant (N s2/rad2)", "motor/k_thrust"],
		["sci", "Torque constant (N m s2/rad2)", "motor/k_torque"],
		["Current limit per motor (A)", "motor/max_current_a", 0.5, 300.0, 0.5],
		["bool", "Active braking", "motor/active_braking"],
		["head", "Battery"],
		["Cells", "battery/cells", 1.0, 8.0, 1.0],
		["Capacity (Ah)", "battery/capacity_ah", 0.05, 10.0, 0.05],
		["sci", "Pack resistance (ohm)", "battery/pack_resistance_ohm"],
	],
}

var sim: SimCore
var data := {} # the preset being edited, as parsed JSON
var preset_path := ""
var dirty := false

var _presets: Array[Dictionary] = []
var _preset_list: OptionButton
var _name_edit: LineEdit
var _status: Label
var _max_rates: Label
var _rates_type: OptionButton
var _tick_rate: OptionButton
var _integrator: OptionButton
var _fc_steps: SpinBox
var _fields: Array[Dictionary] = [] # { "path": String, "control": Control, "kind": String }


func setup(sim_core: SimCore) -> void:
	sim = sim_core


func _ready() -> void:
	set_anchors_and_offsets_preset(Control.PRESET_RIGHT_WIDE)
	offset_left = -600.0
	offset_right = -8.0
	offset_top = 8.0
	offset_bottom = -8.0
	var style := StyleBoxFlat.new()
	style.bg_color = Color(0.11, 0.12, 0.14, 0.94)
	style.set_corner_radius_all(6)
	add_theme_stylebox_override("panel", style)

	var margin := MarginContainer.new()
	for side in ["left", "right", "top", "bottom"]:
		margin.add_theme_constant_override("margin_" + side, 12)
	add_child(margin)
	var root := VBoxContainer.new()
	root.add_theme_constant_override("separation", 8)
	margin.add_child(root)

	var title := Label.new()
	title.text = "Tuning (changes apply as you fly)"
	title.add_theme_font_size_override("font_size", 18)
	root.add_child(title)

	var preset_row := HBoxContainer.new()
	root.add_child(preset_row)
	preset_row.add_child(_label("Preset"))
	_preset_list = OptionButton.new()
	_preset_list.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_preset_list.focus_mode = Control.FOCUS_NONE
	_preset_list.item_selected.connect(_on_preset_chosen)
	preset_row.add_child(_preset_list)
	_button(preset_row, "Revert", _on_revert)

	var save_row := HBoxContainer.new()
	root.add_child(save_row)
	save_row.add_child(_label("Save as"))
	_name_edit = LineEdit.new()
	_name_edit.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_name_edit.text_submitted.connect(func(_text: String) -> void: _on_save())
	save_row.add_child(_name_edit)
	_button(save_row, "Save", _on_save)

	_status = Label.new()
	_status.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	root.add_child(_status)

	var tabs := TabContainer.new()
	tabs.size_flags_vertical = Control.SIZE_EXPAND_FILL
	root.add_child(tabs)
	for tab_name in LAYOUT:
		var grid := _add_tab(tabs, tab_name)
		if tab_name == "Rates":
			_build_rates_header(grid)
		elif tab_name == "PID":
			_axis_headings(grid)
		for row in LAYOUT[tab_name]:
			_build_row(grid, row)
	_build_sim_tab(_add_tab(tabs, "Sim"))

	_button(root, "Close (F2)", close)


# Reads the preset back from the sim; call after a preset was loaded.
func refresh(path: String) -> void:
	preset_path = path
	data = JSON.parse_string(sim.get_preset_json())
	dirty = false
	_presets = PresetLibrary.list()
	_preset_list.clear()
	for i in _presets.size():
		var entry := _presets[i]
		_preset_list.add_item(entry["name"] + ("" if entry["builtin"] else "  (saved)"))
		if entry["path"] == path:
			_preset_list.select(i)
	var builtin := path.begins_with(PresetLibrary.BUILTIN_DIR)
	_name_edit.text = str(data.get("name", "")) + (" (my tune)" if builtin else "")
	_show_values()
	_say("")


func open() -> void:
	show()


func close() -> void:
	hide()
	closed.emit()


func _process(_delta: float) -> void:
	if not visible or sim == null or not sim.is_loaded():
		return
	var rates: PackedFloat64Array = sim.get_telemetry()["max_rate_deg_s"]
	_max_rates.text = "Full-stick rate: roll %d, pitch %d, yaw %d deg/s" % [roundi(rates[0]), roundi(rates[1]), roundi(rates[2])]


func _add_tab(tabs: TabContainer, tab_name: String) -> GridContainer:
	var scroll := ScrollContainer.new()
	scroll.name = tab_name
	scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	tabs.add_child(scroll)
	var column := VBoxContainer.new()
	column.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	scroll.add_child(column)
	var grid := GridContainer.new()
	grid.columns = 4
	grid.add_theme_constant_override("h_separation", 6)
	grid.add_theme_constant_override("v_separation", 4)
	column.add_child(grid)
	return grid


func _build_rates_header(grid: GridContainer) -> void:
	grid.add_child(_label("Rate type"))
	_rates_type = OptionButton.new()
	_rates_type.focus_mode = Control.FOCUS_NONE
	for type in RATE_TYPES:
		_rates_type.add_item(type.capitalize())
	_rates_type.item_selected.connect(func(index: int) -> void: _change(FC + "rates_type", RATE_TYPES[index]))
	grid.add_child(_rates_type)
	_fill(grid, 2)
	# Above the grid, so its length does not stretch the first column.
	_max_rates = _label("")
	grid.get_parent().add_child(_max_rates)
	grid.get_parent().move_child(_max_rates, 0)
	_axis_headings(grid)


func _axis_headings(grid: GridContainer) -> void:
	grid.add_child(_label(""))
	for axis in AXES:
		grid.add_child(_heading(axis))


func _build_row(grid: GridContainer, row: Array) -> void:
	match row[0]:
		"head":
			grid.add_child(_heading(row[1]))
			_fill(grid, 3)
		"axis":
			grid.add_child(_label(row[1]))
			for axis in 3:
				grid.add_child(_spin(FC + row[2] + "/" + str(axis), row[3], row[4], row[5], 84.0))
		"slider":
			grid.add_child(_label(row[1]))
			var slider := HSlider.new()
			slider.min_value = row[3]
			slider.max_value = row[4]
			slider.step = row[5]
			slider.custom_minimum_size = Vector2(110.0, 20.0)
			slider.focus_mode = Control.FOCUS_NONE
			var readout := _label("")
			var slider_path: String = row[2]
			slider.value_changed.connect(func(value: float) -> void:
				readout.text = "%.2f" % value
				_change(slider_path, value))
			grid.add_child(slider)
			grid.add_child(readout)
			_fields.append({"path": slider_path, "control": slider, "kind": "slider", "readout": readout})
			_fill(grid, 1)
		"sci":
			grid.add_child(_label(row[1]))
			var edit := LineEdit.new()
			edit.custom_minimum_size.x = 110.0
			var path: String = row[2]
			var commit := func(_ignored: Variant = null) -> void:
				if edit.text.is_valid_float():
					_change(path, edit.text.to_float())
				else:
					_say("'%s' is not a number." % edit.text, true)
			edit.text_submitted.connect(commit)
			edit.focus_exited.connect(commit)
			grid.add_child(edit)
			_fields.append({"path": path, "control": edit, "kind": "sci"})
			_fill(grid, 2)
		"bool":
			grid.add_child(_label(row[1]))
			var box := CheckBox.new()
			box.focus_mode = Control.FOCUS_NONE
			var path: String = row[2]
			box.toggled.connect(func(pressed: bool) -> void: _change(path, pressed))
			grid.add_child(box)
			_fields.append({"path": path, "control": box, "kind": "bool"})
			_fill(grid, 2)
		_:
			grid.add_child(_label(row[0]))
			grid.add_child(_spin(row[1], row[2], row[3], row[4], 110.0))
			_fill(grid, 2)


# Settings of the simulation itself, not of the drone: not part of a preset,
# except the controller-steps setting.
func _build_sim_tab(grid: GridContainer) -> void:
	grid.add_child(_label("Physics tick rate"))
	_tick_rate = OptionButton.new()
	_tick_rate.focus_mode = Control.FOCUS_NONE
	for hz in TICK_RATES:
		_tick_rate.add_item("%d Hz" % hz)
	_tick_rate.item_selected.connect(func(index: int) -> void: tick_rate_chosen.emit(TICK_RATES[index]))
	grid.add_child(_tick_rate)
	_fill(grid, 2)
	grid.add_child(_label("Integrator"))
	_integrator = OptionButton.new()
	_integrator.focus_mode = Control.FOCUS_NONE
	_integrator.add_item("Semi-implicit Euler")
	_integrator.add_item("RK4")
	_integrator.item_selected.connect(func(index: int) -> void: sim.integrator = index)
	grid.add_child(_integrator)
	_fill(grid, 2)
	grid.add_child(_label("Controller steps per physics step"))
	_fc_steps = _spin(FC + "steps_per_physics_step", 1.0, 8.0, 1.0, 110.0)
	grid.add_child(_fc_steps)
	_fill(grid, 2)


func _spin(path: String, low: float, high: float, step: float, width: float) -> SpinBox:
	var spin := SpinBox.new()
	spin.min_value = low
	spin.max_value = high
	spin.step = step
	spin.allow_greater = true # typed values beyond the usual range are the sim's to judge
	spin.custom_minimum_size.x = width
	spin.value_changed.connect(func(value: float) -> void: _change(path, value))
	_fields.append({"path": path, "control": spin, "kind": "number"})
	return spin


# Copies the preset's values into the controls without triggering a change.
func _show_values() -> void:
	for field in _fields:
		var value: Variant = _value(field["path"])
		var control: Control = field["control"]
		var editable := value != null
		match field["kind"]:
			"number":
				(control as SpinBox).editable = editable
				if editable:
					(control as SpinBox).set_value_no_signal(float(value))
			"slider":
				(control as HSlider).editable = editable
				if editable:
					(control as HSlider).set_value_no_signal(float(value))
					(field["readout"] as Label).text = "%.2f" % float(value)
			"sci":
				(control as LineEdit).editable = editable
				(control as LineEdit).text = String.num_scientific(float(value)) if editable else "n/a"
			"bool":
				(control as CheckBox).disabled = not editable
				(control as CheckBox).set_pressed_no_signal(editable and bool(value))
	_rates_type.select(maxi(0, RATE_TYPES.find(str(_value(FC + "rates_type")))))
	_tick_rate.select(maxi(0, TICK_RATES.find(roundi(sim.tick_rate_hz))))
	_integrator.select(sim.integrator)


func _value(path: String) -> Variant:
	var node: Variant = data
	for key in path.split("/"):
		if typeof(node) == TYPE_DICTIONARY and (node as Dictionary).has(key):
			node = node[key]
		elif typeof(node) == TYPE_ARRAY and key.is_valid_int() and int(key) < (node as Array).size():
			node = node[int(key)]
		else:
			return null
	return node


# Changes one value and sends the whole preset to the sim. If the sim refuses
# it, the old value is put back.
func _change(path: String, value: Variant) -> void:
	var keys := path.split("/")
	var node: Variant = data
	for i in keys.size() - 1:
		node = node[int(keys[i])] if typeof(node) == TYPE_ARRAY else node[keys[i]]
	var last: Variant = int(keys[keys.size() - 1]) if typeof(node) == TYPE_ARRAY else keys[keys.size() - 1]
	var previous: Variant = node[last]
	if typeof(previous) == typeof(value) and previous == value:
		return
	node[last] = value
	var error := sim.apply_preset_json(JSON.stringify(data), true)
	if error.is_empty():
		dirty = true
		_say("Unsaved changes.")
	else:
		node[last] = previous
		_show_values()
		_say("Not applied: %s" % error, true)


func _on_preset_chosen(index: int) -> void:
	preset_selected.emit(_presets[index]["path"])


func _on_revert() -> void:
	preset_selected.emit(preset_path)


func _on_save() -> void:
	var profile_name := _name_edit.text.strip_edges()
	if profile_name.is_empty():
		_say("Type a name to save under.", true)
		return
	data["name"] = profile_name
	var path := PresetLibrary.save(profile_name, JSON.stringify(data, "  "))
	if path.is_empty():
		_say("Could not save '%s'." % profile_name, true)
		return
	sim.apply_preset_json(JSON.stringify(data), true) # the HUD shows the new name
	PresetLibrary.remember(path)
	refresh(path)
	_say("Saved as '%s'." % profile_name)


func _say(text: String, is_error := false) -> void:
	_status.text = text
	_status.add_theme_color_override("font_color", Color(1.0, 0.45, 0.35) if is_error else Color(0.7, 0.85, 0.7))


func _fill(grid: GridContainer, count: int) -> void:
	for i in count:
		grid.add_child(Control.new())


func _label(text: String) -> Label:
	var label := Label.new()
	label.text = text
	return label


func _heading(text: String) -> Label:
	var label := _label(text)
	label.add_theme_color_override("font_color", Color(0.65, 0.75, 0.9))
	return label


func _button(parent: Control, text: String, action: Callable) -> Button:
	var button := Button.new()
	button.text = text
	button.focus_mode = Control.FOCUS_NONE
	button.pressed.connect(action)
	parent.add_child(button)
	return button
