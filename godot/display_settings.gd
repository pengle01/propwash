class_name DisplaySettings
extends RefCounted

# Display and timing settings that decide how quickly a stick movement reaches
# the screen: v-sync, the frame-rate cap, fullscreen and the physics tick
# rate, plus the sound volume. Saved in the [display] section of user://settings.cfg.

const SECTION := "display"
const VSYNC_NAMES: Array[String] = ["Off", "On", "Adaptive", "Mailbox"]
const VSYNC_MODES: Array[int] = [
	DisplayServer.VSYNC_DISABLED, DisplayServer.VSYNC_ENABLED,
	DisplayServer.VSYNC_ADAPTIVE, DisplayServer.VSYNC_MAILBOX]
const FPS_CAPS: Array[int] = [0, 30, 60, 90, 120, 144, 165, 240, 360] # 0 = no cap
const TICK_RATES: Array[int] = [250, 500, 1000, 2000]

# Defaults favour low latency: no v-sync, and a cap high enough not to add
# delay but low enough to stop a fast computer rendering frames nobody sees.
var vsync := 0 # index into VSYNC_NAMES
var fps_cap := 240 # frames per second, 0 = no cap
var fullscreen := false
var tick_rate_hz := 1000
var show_overlay := false
var volume := 0.7 # 0 = silent, 1 = full


func load_from(path: String) -> void:
	var file := ConfigFile.new()
	file.load(path)
	vsync = clampi(int(file.get_value(SECTION, "vsync", vsync)), 0, VSYNC_NAMES.size() - 1)
	fps_cap = maxi(0, int(file.get_value(SECTION, "fps_cap", fps_cap)))
	fullscreen = bool(file.get_value(SECTION, "fullscreen", fullscreen))
	tick_rate_hz = clampi(int(file.get_value(SECTION, "tick_rate_hz", tick_rate_hz)), 250, 2000)
	show_overlay = bool(file.get_value(SECTION, "show_overlay", show_overlay))
	volume = clampf(float(file.get_value(SECTION, "volume", volume)), 0.0, 1.0)


func save_to(path: String) -> void:
	var file := ConfigFile.new()
	file.load(path) # keep the other sections
	file.set_value(SECTION, "vsync", vsync)
	file.set_value(SECTION, "fps_cap", fps_cap)
	file.set_value(SECTION, "fullscreen", fullscreen)
	file.set_value(SECTION, "tick_rate_hz", tick_rate_hz)
	file.set_value(SECTION, "show_overlay", show_overlay)
	file.set_value(SECTION, "volume", volume)
	file.save(path)


# Applies everything to the running game. `sim` is the SimCore node.
func apply(sim: Node) -> void:
	DisplayServer.window_set_vsync_mode(VSYNC_MODES[vsync])
	Engine.max_fps = fps_cap
	var wanted := DisplayServer.WINDOW_MODE_EXCLUSIVE_FULLSCREEN if fullscreen else DisplayServer.WINDOW_MODE_WINDOWED
	var current := DisplayServer.window_get_mode()
	var is_full := current == DisplayServer.WINDOW_MODE_EXCLUSIVE_FULLSCREEN or current == DisplayServer.WINDOW_MODE_FULLSCREEN
	if is_full != fullscreen:
		DisplayServer.window_set_mode(wanted)
	sim.tick_rate_hz = tick_rate_hz
	AudioServer.set_bus_mute(0, volume <= 0.001)
	AudioServer.set_bus_volume_db(0, linear_to_db(maxf(volume, 0.001)))


# The mode the window really got: a driver may refuse the one asked for.
static func actual_vsync() -> int:
	return maxi(0, VSYNC_MODES.find(DisplayServer.window_get_vsync_mode()))
