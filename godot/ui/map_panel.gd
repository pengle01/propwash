class_name MapPanel
extends PanelContainer

# Map and game mode: free fly or a time trial on a gate course built from a
# seed. The same seed and gate count always give the same course.

signal apply_requested(place: int, time_trial: bool, course_seed: int, gate_count: int, laps: int) # place: see main.gd
signal closed

var _mode: OptionButton
var _place: OptionButton
var _seed: SpinBox
var _gates: SpinBox
var _laps: SpinBox
var _bests: Label


func _ready() -> void:
	set_anchors_and_offsets_preset(Control.PRESET_CENTER)
	grow_horizontal = Control.GROW_DIRECTION_BOTH
	grow_vertical = Control.GROW_DIRECTION_BOTH
	var style := StyleBoxFlat.new()
	style.bg_color = Color(0.11, 0.12, 0.14, 0.97)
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
	title.text = "Map and game mode"
	title.add_theme_font_size_override("font_size", 20)
	root.add_child(title)

	var grid := GridContainer.new()
	grid.columns = 2
	grid.add_theme_constant_override("h_separation", 12)
	grid.add_theme_constant_override("v_separation", 6)
	root.add_child(grid)
	grid.add_child(_text("Place"))
	_place = OptionButton.new()
	_place.focus_mode = Control.FOCUS_NONE
	_place.add_item("Field (outdoors)")
	_place.add_item("Room 3 m x 3 m (hoops, boxes, land on a box)")
	_place.add_item("Abandoned school (indoors and out)")
	grid.add_child(_place)
	grid.add_child(_text("Game mode"))
	_mode = OptionButton.new()
	_mode.focus_mode = Control.FOCUS_NONE
	_mode.add_item("Free fly")
	_mode.add_item("Time trial")
	grid.add_child(_mode)
	_seed = _number(grid, "Map seed", 0.0, 999999.0)
	_gates = _number(grid, "Gates (field), hoops (room: 3 to 6)", 3.0, 40.0)
	_laps = _number(grid, "Laps (field and school)", 1.0, 20.0)

	_bests = _text("")
	root.add_child(_bests)

	var buttons := HBoxContainer.new()
	buttons.add_theme_constant_override("separation", 8)
	root.add_child(buttons)
	_button(buttons, "Random seed", func() -> void: _seed.value = randi() % 100000)
	_button(buttons, "Build map", func() -> void:
		apply_requested.emit(_place.selected, _mode.selected == 1, int(_seed.value), int(_gates.value), int(_laps.value)))
	_button(buttons, "Close (F3)", close)


func open(place: int, time_trial: bool, course_seed: int, gate_count: int, laps: int, bests: String) -> void:
	_place.select(place)
	_mode.select(1 if time_trial else 0)
	_seed.set_value_no_signal(course_seed)
	_gates.set_value_no_signal(gate_count)
	_laps.set_value_no_signal(laps)
	_bests.text = bests
	show()


func close() -> void:
	hide()
	closed.emit()


func _number(grid: GridContainer, text: String, low: float, high: float) -> SpinBox:
	grid.add_child(_text(text))
	var spin := SpinBox.new()
	spin.min_value = low
	spin.max_value = high
	spin.step = 1.0
	spin.custom_minimum_size.x = 130.0
	grid.add_child(spin)
	return spin


func _text(text: String) -> Label:
	var label := Label.new()
	label.text = text
	return label


func _button(parent: Control, text: String, action: Callable) -> void:
	var button := Button.new()
	button.text = text
	button.focus_mode = Control.FOCUS_NONE
	button.pressed.connect(action)
	parent.add_child(button)
