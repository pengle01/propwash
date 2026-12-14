extends SceneTree

# Headless tests for the latency estimate and the display settings file.
# Run: godot --headless --path godot -s res://tests/test_latency.gd

var failures := 0


func _init() -> void:
	test_parts_add_up()
	test_frame_rate_matters()
	test_tick_rate_matters()
	test_vsync_matters()
	test_meter_averages()
	test_settings_round_trip()
	print("\nlatency tests: %s" % ("all passed" if failures == 0 else "%d FAILED checks" % failures))
	quit(1 if failures > 0 else 0)


func check(condition: bool, what: String) -> void:
	if not condition:
		failures += 1
		print("  FAIL: ", what)


func near(a: float, b: float, what: String, tolerance := 1e-3) -> void:
	check(absf(a - b) <= tolerance, "%s: got %f, expected %f" % [what, a, b])


func total(frame_ms: float, tick_hz: float, vsync: int, images := 2, work := 0.5, render := 3.0) -> float:
	return LatencyMeter.estimate(frame_ms, work, render, tick_hz, vsync, 60.0, images)["total_ms"]


func test_parts_add_up() -> void:
	print("parts add up")
	# 250 fps, v-sync off, 1 kHz, 60 Hz display.
	var result := LatencyMeter.estimate(4.0, 0.5, 3.0, 1000.0, 0, 60.0, 2)
	# stick 2 + sim 0.5 + interpolation 1 + render 3 + v-sync 0 + display 8.333
	near(result["total_ms"], 14.833, "total")
	var sum := 0.0
	for part in result["parts"]:
		sum += part[1]
	near(sum, result["total_ms"], "sum of parts")
	# Worst case: a whole frame of stick wait and a whole refresh of scan-out.
	near(result["worst_ms"], 14.833 + 2.0 + 8.333, "worst")


func test_frame_rate_matters() -> void:
	print("frame rate matters")
	near(total(1000.0 / 30.0, 1000.0, 0) - total(1000.0 / 240.0, 1000.0, 0), 0.5 * (1000.0 / 30.0 - 1000.0 / 240.0), "30 fps against 240 fps")


func test_tick_rate_matters() -> void:
	print("tick rate matters")
	near(total(4.0, 250.0, 0) - total(4.0, 2000.0, 0), 4.0 - 0.5, "250 Hz against 2 kHz")


func test_vsync_matters() -> void:
	print("v-sync matters")
	var frame := 1000.0 / 60.0
	var off := total(frame, 1000.0, 0)
	var on := total(frame, 1000.0, 1)
	var on_three := total(frame, 1000.0, 1, 3)
	var mailbox := total(4.0, 1000.0, 3)
	# Locked to 60 Hz with two images: the frame is shown one refresh after it started.
	near(on - off, frame - 3.5, "v-sync on, two images")
	near(on_three - on, frame, "a third image adds a refresh")
	near(mailbox - total(4.0, 1000.0, 0), 0.5 * frame, "mailbox waits half a refresh")
	# Capped below the refresh rate, v-sync only waits for the next refresh.
	near(total(1000.0 / 30.0, 1000.0, 1) - total(1000.0 / 30.0, 1000.0, 0), 0.5 * frame, "v-sync on at 30 fps")
	# Adaptive below the refresh rate behaves like v-sync off.
	near(total(1000.0 / 30.0, 1000.0, 2), total(1000.0 / 30.0, 1000.0, 0), "adaptive at 30 fps")


func test_meter_averages() -> void:
	print("meter averages")
	var meter := LatencyMeter.new()
	check(meter.frame_ms() == 0.0, "empty meter")
	for i in 300:
		meter.add_frame(0.010 if i % 2 == 0 else 0.020, 1.0, 10 if i % 2 == 0 else 20)
	near(meter.frame_ms(), 15.0, "mean frame time")
	near(meter.worst_frame_ms(), 20.0, "slowest frame")
	near(meter.steps_per_frame(), 15.0, "steps a frame")
	near(meter.work_ms(), 1.0, "work")


func test_settings_round_trip() -> void:
	print("settings round trip")
	var path := "user://test_display_settings.cfg"
	var other := ConfigFile.new()
	other.set_value("map", "seed", 42)
	other.save(path)
	var a := DisplaySettings.new()
	check(a.vsync == 0 and a.fps_cap == 240 and a.tick_rate_hz == 1000, "defaults favour low latency")
	a.vsync = 3
	a.fps_cap = 144
	a.fullscreen = true
	a.tick_rate_hz = 2000
	a.show_overlay = true
	a.save_to(path)
	var b := DisplaySettings.new()
	b.load_from(path)
	check(b.vsync == 3 and b.fps_cap == 144 and b.fullscreen and b.tick_rate_hz == 2000 and b.show_overlay, "values come back")
	var file := ConfigFile.new()
	file.load(path)
	check(int(file.get_value("map", "seed", 0)) == 42, "other sections are kept")
	file.set_value("display", "vsync", 99)
	file.set_value("display", "tick_rate_hz", 5)
	file.save(path)
	b.load_from(path)
	check(b.vsync == 3 and b.tick_rate_hz == 250, "out-of-range values are clamped")
	DirAccess.remove_absolute(ProjectSettings.globalize_path(path))
