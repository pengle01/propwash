class_name DisplayPanel
extends PanelContainer

# Display and latency settings (F5). Every change applies at once.

signal changed
signal quality_chosen(quality: int)
signal closed

var settings: DisplaySettings
var _window: OptionButton
var _vsync: OptionButton
var _cap: OptionButton
var _tick: OptionButton
var _quality: OptionButton
var _overlay: CheckBox
var _volume: HSlider


func setup(display_settings: DisplaySettings) -> void:
	settings = display_settings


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
	title.text = "Display, sound and latency"
	title.add_theme_font_size_override("font_size", 20)
	root.add_child(title)

	var grid := GridContainer.new()
	grid.columns = 2
	grid.add_theme_constant_override("h_separation", 12)
	grid.add_theme_constant_override("v_separation", 6)
	root.add_child(grid)

	_window = _option(grid, "Window", ["Windowed", "Fullscreen"], func(index: int) -> void:
		settings.fullscreen = index == 1
		changed.emit())
	_vsync = _option(grid, "V-sync", DisplaySettings.VSYNC_NAMES, func(index: int) -> void:
		settings.vsync = index
		changed.emit())
	var caps: Array[String] = []
	for cap in DisplaySettings.FPS_CAPS:
		caps.append("No cap" if cap == 0 else "%d fps" % cap)
	_cap = _option(grid, "Frame-rate cap", caps, func(index: int) -> void:
		settings.fps_cap = DisplaySettings.FPS_CAPS[index]
		changed.emit())
	var rates: Array[String] = []
	for hz in DisplaySettings.TICK_RATES:
		rates.append("%d Hz" % hz)
	_tick = _option(grid, "Physics rate", rates, func(index: int) -> void:
		settings.tick_rate_hz = DisplaySettings.TICK_RATES[index]
		changed.emit())
	_quality = _option(grid, "Graphics quality", WorldBuilder.QUALITY_NAMES, func(index: int) -> void:
		quality_chosen.emit(index))

	var volume_label := Label.new()
	volume_label.text = "Sound volume"
	grid.add_child(volume_label)
	_volume = HSlider.new()
	_volume.focus_mode = Control.FOCUS_NONE
	_volume.min_value = 0.0
	_volume.max_value = 1.0
	_volume.step = 0.05
	_volume.custom_minimum_size.x = 170.0
	_volume.value_changed.connect(func(value: float) -> void:
		settings.volume = value
		changed.emit())
	grid.add_child(_volume)

	_overlay = CheckBox.new()
	_overlay.text = "Show the timing overlay (L)"
	_overlay.focus_mode = Control.FOCUS_NONE
	_overlay.toggled.connect(func(on: bool) -> void:
		settings.show_overlay = on
		changed.emit())
	root.add_child(_overlay)

	var note := Label.new()
	note.text = "For the least delay: v-sync off, no cap or a high one, fullscreen,\nand the lowest graphics quality that still looks fine."
	note.add_theme_font_size_override("font_size", 13)
	note.modulate = Color(1.0, 1.0, 1.0, 0.7)
	root.add_child(note)

	var close_button := Button.new()
	close_button.text = "Close (F5)"
	close_button.focus_mode = Control.FOCUS_NONE
	close_button.pressed.connect(close)
	root.add_child(close_button)


func open(quality: int) -> void:
	_window.select(1 if settings.fullscreen else 0)
	_vsync.select(settings.vsync)
	_cap.select(maxi(0, DisplaySettings.FPS_CAPS.find(settings.fps_cap)))
	_tick.select(maxi(0, DisplaySettings.TICK_RATES.find(settings.tick_rate_hz)))
	_quality.select(quality)
	_overlay.set_pressed_no_signal(settings.show_overlay)
	_volume.set_value_no_signal(settings.volume)
	show()


func close() -> void:
	hide()
	closed.emit()


func _option(grid: GridContainer, text: String, items: Array[String], on_selected: Callable) -> OptionButton:
	var label := Label.new()
	label.text = text
	grid.add_child(label)
	var option := OptionButton.new()
	option.focus_mode = Control.FOCUS_NONE
	option.custom_minimum_size.x = 170.0
	for item in items:
		option.add_item(item)
	option.item_selected.connect(on_selected)
	grid.add_child(option)
	return option
