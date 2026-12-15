class_name RaceTimer
extends RefCounted

# Time trial: gates in order, laps, splits and best times. Pure logic; feed it
# the drone's position every frame with advance().
#
# The clock starts when gate 0 (the start/finish line) is first crossed. A lap
# ends when gate 0 is crossed again after every other gate. Gates flown out of
# order, backwards or outside the opening do not count.
#
# A course can instead end with a landing (`finish_by_landing`): it is flown
# once, and after the last gate the clock runs until landed() is called.

signal gate_passed(index: int, split_s: float, delta_s: float) # delta against the best lap; NAN if none
signal lap_finished(lap: int, lap_s: float, is_best: bool)
signal race_finished(total_s: float, is_best: bool)

enum State { WAITING, RUNNING, FINISHED }

var gates: Array[Dictionary] = []
var laps := 3
var state: State = State.WAITING
var next_gate := 0
var lap := 0 # laps completed
var clock_s := 0.0 # advances with every call, running or not
var start_s := 0.0
var lap_start_s := 0.0
var finish_s := 0.0
var lap_times: Array[float] = []
var splits: Array[float] = [] # this lap, time at each gate after the start line
var best_lap_s := INF
var best_splits: Array[float] = []
var best_total_s := INF
var finish_by_landing := false
var awaiting_landing := false # every gate is passed; only the landing is left


func setup(course: Array[Dictionary], lap_count: int, land_to_finish := false) -> void:
	gates = course
	finish_by_landing = land_to_finish
	laps = 1 if land_to_finish else maxi(1, lap_count)
	restart()


# Back to waiting at the start. Best times are kept.
func restart() -> void:
	state = State.WAITING
	next_gate = 0
	lap = 0
	awaiting_landing = false
	lap_times.clear()
	splits.clear()


func forget_bests() -> void:
	best_lap_s = INF
	best_total_s = INF
	best_splits.clear()


# The drone moved from p0 to p1 during `delta` seconds.
func advance(p0: Vector3, p1: Vector3, delta: float) -> void:
	var frame_start := clock_s
	clock_s += delta
	if state == State.FINISHED or gates.is_empty() or awaiting_landing:
		return
	var cross := CourseGenerator.crossing(gates[next_gate], p0, p1)
	if cross.is_empty() or not cross["inside"]:
		return
	var now: float = frame_start + delta * cross["fraction"] # when it crossed, within the frame
	if state == State.WAITING:
		state = State.RUNNING
		start_s = now
		lap_start_s = now
		next_gate = 1 % gates.size()
		return
	if next_gate != 0:
		var split := now - lap_start_s
		var index := splits.size()
		splits.append(split)
		gate_passed.emit(next_gate, split, split - best_splits[index] if index < best_splits.size() else NAN)
		next_gate = (next_gate + 1) % gates.size()
		if finish_by_landing and next_gate == 0:
			awaiting_landing = true
		return
	# Back over the start/finish line: a lap.
	_finish_lap(now)


# The craft has come to rest on the landing spot; it touched down
# `seconds_ago`. Only counts once every gate is passed.
func landed(seconds_ago := 0.0) -> void:
	if state == State.RUNNING and awaiting_landing:
		awaiting_landing = false
		_finish_lap(clock_s - seconds_ago)


func _finish_lap(now: float) -> void:
	var lap_s := now - lap_start_s
	var is_best := lap_s < best_lap_s
	if is_best:
		best_lap_s = lap_s
		best_splits = splits.duplicate()
	lap_times.append(lap_s)
	lap += 1
	splits = []
	lap_start_s = now
	next_gate = 1 % gates.size()
	lap_finished.emit(lap, lap_s, is_best)
	if lap >= laps:
		state = State.FINISHED
		finish_s = now
		var total := now - start_s
		var best_total := total < best_total_s
		if best_total:
			best_total_s = total
		race_finished.emit(total, best_total)


# Time since the start line; the final time once finished.
func elapsed_s() -> float:
	match state:
		State.RUNNING:
			return clock_s - start_s
		State.FINISHED:
			return finish_s - start_s
	return 0.0


func current_lap_s() -> float:
	return clock_s - lap_start_s if state == State.RUNNING else 0.0


static func format_time(seconds: float) -> String:
	if not is_finite(seconds):
		return "-:--.---"
	var whole := int(seconds)
	return "%d:%02d.%03d" % [whole / 60, whole % 60, int(round((seconds - whole) * 1000.0)) % 1000]
