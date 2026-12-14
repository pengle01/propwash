class_name LatencyOverlay
extends Label

# Timing overlay (L): physics rate, frame rate and the estimated delay from
# stick to screen, with its parts. See LatencyMeter for what is measured and
# what is modelled.

var meter := LatencyMeter.new()
var last_estimate := {}
var _viewport_rid: RID
var _since_text := 0.0


func _ready() -> void:
	set_anchors_and_offsets_preset(Control.PRESET_TOP_RIGHT)
	grow_horizontal = Control.GROW_DIRECTION_BEGIN
	position += Vector2(-14.0, 10.0)
	horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
	add_theme_font_size_override("font_size", 15)
	add_theme_color_override("font_outline_color", Color.BLACK)
	add_theme_constant_override("outline_size", 4)
	mouse_filter = Control.MOUSE_FILTER_IGNORE
	_viewport_rid = get_viewport().get_viewport_rid()
	visibility_changed.connect(_measure_rendering)
	_measure_rendering()


# Render timing costs a little, so it is only measured while the overlay shows.
func _measure_rendering() -> void:
	RenderingServer.viewport_set_measure_render_time(_viewport_rid, visible)


# Call every frame, shown or not, so the figures are ready when it is opened.
func update(frame_s: float, work_ms: float, steps: int, tick_rate_hz: float, settings: DisplaySettings) -> void:
	meter.add_frame(frame_s, work_ms, steps)
	if not visible:
		return
	_since_text += frame_s
	if _since_text < 0.25: # steady enough to read
		return
	_since_text = 0.0

	var render_ms := RenderingServer.viewport_get_measured_render_time_cpu(_viewport_rid) \
			+ RenderingServer.viewport_get_measured_render_time_gpu(_viewport_rid) \
			+ RenderingServer.get_frame_setup_time_cpu()
	var refresh_hz := DisplayServer.screen_get_refresh_rate()
	if refresh_hz <= 0.0:
		refresh_hz = 60.0 # unknown: assume a common display
	var vsync := DisplaySettings.actual_vsync()
	var images := int(ProjectSettings.get_setting("rendering/rendering_device/vsync/swapchain_image_count", 3))
	var frame_ms := meter.frame_ms()
	last_estimate = LatencyMeter.estimate(frame_ms, meter.work_ms(), render_ms, tick_rate_hz, vsync, refresh_hz, images)

	var vsync_text := DisplaySettings.VSYNC_NAMES[vsync]
	if vsync != settings.vsync:
		vsync_text += " (%s not available)" % DisplaySettings.VSYNC_NAMES[settings.vsync]
	var lines: Array[String] = [
		"physics %d Hz   %.1f steps a frame" % [roundi(tick_rate_hz), meter.steps_per_frame()],
		"picture %d fps   %.1f ms a frame   slowest %.1f ms" % [roundi(1000.0 / maxf(frame_ms, 0.001)), frame_ms, meter.worst_frame_ms()],
		"v-sync %s   cap %s   display %d Hz" % [vsync_text, "off" if settings.fps_cap == 0 else str(settings.fps_cap), roundi(refresh_hz)],
		"",
		"stick to screen about %.0f ms   (up to about %.0f ms)" % [last_estimate["total_ms"], last_estimate["worst_ms"]],
	]
	for part in last_estimate["parts"]:
		lines.append("%s %5.1f ms" % [part[0], part[1]])
	lines.append("estimate: radio, USB and monitor response not included")
	text = "\n".join(lines)
