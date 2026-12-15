class_name Osd
extends Control

# On-screen display for flying: armed state and flight mode, race timer,
# battery, speed and height, and short messages. Display only.

const GOOD := Color(0.45, 1.0, 0.5)
const BAD := Color(1.0, 0.4, 0.3)
const PLAIN := Color(1.0, 1.0, 1.0)

var _status: Label
var _timer: Label
var _race: Label
var _split: Label
var _battery: Label
var _speed: Label
var _message: Label
var _hint: Label
var _message_time := 0.0
var _split_time := 0.0


func _ready() -> void:
	set_anchors_and_offsets_preset(Control.PRESET_FULL_RECT)
	mouse_filter = Control.MOUSE_FILTER_IGNORE
	_status = _label(Control.PRESET_TOP_LEFT, 22, HORIZONTAL_ALIGNMENT_LEFT, Vector2(14.0, 10.0))
	_timer = _label(Control.PRESET_CENTER_TOP, 40, HORIZONTAL_ALIGNMENT_CENTER, Vector2(0.0, 8.0))
	_race = _label(Control.PRESET_CENTER_TOP, 20, HORIZONTAL_ALIGNMENT_CENTER, Vector2(0.0, 58.0))
	_split = _label(Control.PRESET_CENTER_TOP, 30, HORIZONTAL_ALIGNMENT_CENTER, Vector2(0.0, 88.0))
	_battery = _label(Control.PRESET_BOTTOM_LEFT, 24, HORIZONTAL_ALIGNMENT_LEFT, Vector2(14.0, -12.0))
	_speed = _label(Control.PRESET_BOTTOM_RIGHT, 24, HORIZONTAL_ALIGNMENT_RIGHT, Vector2(-14.0, -12.0))
	_message = _label(Control.PRESET_CENTER, 28, HORIZONTAL_ALIGNMENT_CENTER, Vector2.ZERO)
	# A band across the middle, so long messages wrap instead of running off screen.
	_message.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_message.anchor_left = 0.12
	_message.anchor_right = 0.88
	_message.anchor_top = 0.3
	_message.anchor_bottom = 0.3
	_message.offset_left = 0.0
	_message.offset_right = 0.0
	_message.offset_top = 0.0
	_message.grow_vertical = Control.GROW_DIRECTION_END
	_hint = _label(Control.PRESET_CENTER_BOTTOM, 18, HORIZONTAL_ALIGNMENT_CENTER, Vector2(0.0, -52.0))


func _process(delta: float) -> void:
	_message_time -= delta
	_split_time -= delta
	if _message_time <= 0.0:
		_message.text = ""
	if _split_time <= 0.0:
		_split.text = ""


# `t` is SimCore.get_telemetry().
func show_flight(t: Dictionary, mode_name: String, hint: String) -> void:
	_status.text = "%s   %s\n%s" % [mode_name.to_upper(), "ARMED" if t["armed"] else "DISARMED", t["name"]]
	_status.add_theme_color_override("font_color", PLAIN if t["armed"] else Color(0.8, 0.8, 0.8))
	var per_cell: float = t["bus_voltage_v"] / maxf(1.0, t["cells"])
	_battery.text = "%.1f V   %.2f V/cell   %d%%" % [t["bus_voltage_v"], per_cell, roundi(t["soc"] * 100.0)]
	_battery.add_theme_color_override("font_color", BAD if per_cell < 3.5 else PLAIN)
	_speed.text = "%d km/h   %.1f m" % [roundi(t["speed_m_s"] * 3.6), t["altitude_m"]]
	_hint.text = hint


# Pass null for free fly.
func show_race(timer: RaceTimer) -> void:
	if timer == null:
		_timer.text = ""
		_race.text = "FREE FLY"
		return
	var gate_count := timer.gates.size()
	match timer.state:
		RaceTimer.State.WAITING:
			_timer.text = RaceTimer.format_time(0.0)
			_race.text = "Fly through the start gate   best lap %s   best run %s" % [
				RaceTimer.format_time(timer.best_lap_s), RaceTimer.format_time(timer.best_total_s)]
		RaceTimer.State.RUNNING:
			_timer.text = RaceTimer.format_time(timer.elapsed_s())
			var gate_number := gate_count if timer.next_gate == 0 else timer.next_gate
			if timer.awaiting_landing:
				_race.text = "LAND ON THE MARKED BOX   best %s" % RaceTimer.format_time(timer.best_total_s)
			elif timer.finish_by_landing:
				_race.text = "Hoop %d/%d, then land on the box   best %s" % [
					gate_number, gate_count, RaceTimer.format_time(timer.best_total_s)]
			else:
				_race.text = "Lap %d/%d   gate %d/%d   lap %s   best %s" % [
					timer.lap + 1, timer.laps, gate_number, gate_count,
					RaceTimer.format_time(timer.current_lap_s()), RaceTimer.format_time(timer.best_lap_s)]
		RaceTimer.State.FINISHED:
			_timer.text = RaceTimer.format_time(timer.elapsed_s())
			_race.text = "FINISHED   best lap %s   best run %s" % [
				RaceTimer.format_time(timer.best_lap_s), RaceTimer.format_time(timer.best_total_s)]


func say(text: String, seconds := 2.5, color := PLAIN) -> void:
	_message.text = text
	_message.add_theme_color_override("font_color", color)
	_message_time = seconds


# Time difference to the best lap at a gate; green when ahead.
func show_split(text: String, color: Color, seconds := 2.0) -> void:
	_split.text = text
	_split.add_theme_color_override("font_color", color)
	_split_time = seconds


func _label(preset: Control.LayoutPreset, size: int, alignment: HorizontalAlignment, offset: Vector2) -> Label:
	var label := Label.new()
	label.add_theme_font_size_override("font_size", size)
	label.add_theme_color_override("font_outline_color", Color.BLACK)
	label.add_theme_constant_override("outline_size", 6)
	label.horizontal_alignment = alignment
	label.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(label)
	label.set_anchors_and_offsets_preset(preset)
	label.grow_horizontal = Control.GROW_DIRECTION_BOTH if alignment == HORIZONTAL_ALIGNMENT_CENTER else (
			Control.GROW_DIRECTION_BEGIN if alignment == HORIZONTAL_ALIGNMENT_RIGHT else Control.GROW_DIRECTION_END)
	label.grow_vertical = Control.GROW_DIRECTION_BEGIN if offset.y < 0.0 and preset != Control.PRESET_CENTER else Control.GROW_DIRECTION_END
	label.position += offset
	return label
