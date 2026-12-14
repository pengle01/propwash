class_name LatencyMeter
extends RefCounted

# Estimates the delay from a stick movement to the picture changing, from
# measured frame timings plus a simple model of the parts that cannot be
# measured from inside the program (waiting for v-sync, the display drawing
# the picture). It is an estimate to compare settings by, not a measurement
# of the whole chain: the radio's own delay, USB polling and the monitor's
# response time are not included.

const WINDOW := 120 # frames averaged

var _frame_ms: Array[float] = []
var _work_ms: Array[float] = []
var _steps: Array[int] = []


# Call once a frame. `frame_s` is the time since the previous frame, `work_ms`
# the time from reading the sticks to the frame being ready to draw, `steps`
# the physics steps taken.
func add_frame(frame_s: float, work_ms: float, steps: int) -> void:
	_frame_ms.append(frame_s * 1000.0)
	_work_ms.append(work_ms)
	_steps.append(steps)
	if _frame_ms.size() > WINDOW:
		_frame_ms.pop_front()
		_work_ms.pop_front()
		_steps.pop_front()


func frame_ms() -> float:
	return _mean(_frame_ms)


func worst_frame_ms() -> float:
	return 0.0 if _frame_ms.is_empty() else float(_frame_ms.max())


func work_ms() -> float:
	return _mean(_work_ms)


func steps_per_frame() -> float:
	var total := 0
	for count in _steps:
		total += count
	return 0.0 if _steps.is_empty() else float(total) / _steps.size()


# All times in milliseconds. `vsync` is an index into DisplaySettings.VSYNC_NAMES.
# Returns { "parts": Array of [name, ms], "total_ms", "worst_ms" }.
#
# The parts, in the order they happen:
#  - stick wait: the sticks are read once a frame, so a movement waits half a
#    frame on average (a whole frame at worst) before it is seen.
#  - sim and game: reading the sticks, stepping the physics, game logic (measured).
#  - interpolation: the picture shows the state one physics step in the past.
#  - render: the processor and graphics card drawing the frame (measured).
#  - v-sync wait: the finished frame waiting for the display's next refresh.
#  - display: the display drawing the picture top to bottom; half a refresh to
#    reach the middle of the screen.
static func estimate(frame_ms: float, work_ms: float, render_ms: float, tick_rate_hz: float,
		vsync: int, refresh_hz: float, swapchain_images: int) -> Dictionary:
	var refresh_ms := 1000.0 / maxf(refresh_hz, 1.0)
	var busy := work_ms + render_ms
	var sync_wait := 0.0
	var sync_worst := 0.0
	# With v-sync the frame rate cannot pass the refresh rate; "locked" means
	# the game is being held back by it rather than by its own speed or a cap.
	var locked := frame_ms <= refresh_ms * 1.03
	match vsync:
		1, 2: # on, adaptive
			if locked:
				# The frame started just after a refresh and is shown a whole
				# refresh later, plus one more for each extra queued image.
				sync_wait = maxf(0.0, (swapchain_images - 1) * refresh_ms - busy)
				sync_worst = sync_wait
			elif vsync == 1:
				sync_wait = 0.5 * refresh_ms
				sync_worst = refresh_ms
		3: # mailbox: the newest finished frame is shown at the next refresh
			sync_wait = 0.5 * refresh_ms
			sync_worst = refresh_ms
	var parts := [
		["stick wait", 0.5 * frame_ms],
		["sim and game", work_ms],
		["interpolation", 1000.0 / maxf(tick_rate_hz, 1.0)],
		["render", render_ms],
		["v-sync wait", sync_wait],
		["display", 0.5 * refresh_ms],
	]
	var total := 0.0
	for part in parts:
		total += part[1]
	var worst := total + 0.5 * frame_ms + (sync_worst - sync_wait) + 0.5 * refresh_ms
	return {"parts": parts, "total_ms": total, "worst_ms": worst}


static func _mean(values: Array[float]) -> float:
	if values.is_empty():
		return 0.0
	var total := 0.0
	for value in values:
		total += value
	return total / values.size()
