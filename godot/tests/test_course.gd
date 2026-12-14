extends SceneTree

# Headless tests for the gate course, the lap timer and crash detection.
# Run: godot --headless --path godot -s res://tests/test_course.gd

var failures := 0
var events: Array[String] = []


func _init() -> void:
	test_course_is_reproducible()
	test_course_is_flyable()
	test_gate_crossing()
	test_timer_runs_a_race()
	test_timer_ignores_wrong_gates()
	test_timer_interpolates_within_a_frame()
	test_time_format()
	test_obstacles()
	print("\ncourse tests: %s" % ("all passed" if failures == 0 else "%d FAILED checks" % failures))
	quit(1 if failures > 0 else 0)


func check(condition: bool, what: String) -> void:
	if not condition:
		failures += 1
		print("  FAIL: ", what)


func near(a: float, b: float, what: String, tolerance := 1e-4) -> void:
	check(absf(a - b) <= tolerance, "%s: got %f, expected %f" % [what, a, b])


func test_course_is_reproducible() -> void:
	print("course is reproducible")
	var a := CourseGenerator.generate(1234, 8)
	var b := CourseGenerator.generate(1234, 8)
	var c := CourseGenerator.generate(1235, 8)
	check(a.size() == 8, "gate count")
	var same := true
	var different := false
	for i in a.size():
		same = same and a[i]["position"] == b[i]["position"] and a[i]["forward"] == b[i]["forward"]
		different = different or a[i]["position"] != c[i]["position"]
	check(same, "same seed, same course")
	check(different, "another seed, another course")
	check(CourseGenerator.generate(1, 1).size() == 3, "at least three gates")


func test_course_is_flyable() -> void:
	print("course is flyable")
	for course_seed in range(1, 201):
		for count in [4, 8, 14]:
			var gates := CourseGenerator.generate(course_seed, count)
			var label := "seed %d, %d gates" % [course_seed, count]
			check(gates[0]["position"].is_equal_approx(Vector3(0.0, 2.0, -CourseGenerator.START_TO_FIRST_GATE)), label + ": first gate ahead of the pad")
			check(gates[0]["forward"].is_equal_approx(Vector3(0.0, 0.0, -1.0)), label + ": first gate faces the pad")
			for i in count:
				var gate := gates[i]
				var following := gates[(i + 1) % count]
				var gap: float = gate["position"].distance_to(following["position"])
				check(gap > 10.0 and gap < 70.0, "%s: gate %d to next is %.1f m" % [label, i, gap])
				check(gate["position"].y >= CourseGenerator.MIN_HEIGHT - 0.001 and gate["position"].y <= CourseGenerator.MAX_HEIGHT + 0.001, label + ": gate height")
				check(gate["position"].y - 0.5 * gate["height"] > 0.4, label + ": opening clear of the ground")
				near(gate["forward"].length(), 1.0, label + ": unit forward")
				near(gate["forward"].y, 0.0, label + ": level gate")
				# The next gate is in front of this one, and is entered from its front.
				var to_next: Vector3 = (following["position"] - gate["position"]).normalized()
				check(to_next.dot(gate["forward"]) > 0.2, "%s: gate %d points towards the next" % [label, i])
				check(to_next.dot(following["forward"]) > 0.2, "%s: gate %d is approached from its front" % [label, (i + 1) % count])


func test_gate_crossing() -> void:
	print("gate crossing")
	var gate := {"position": Vector3(10.0, 3.0, -20.0), "forward": Vector3(0.0, 0.0, -1.0), "width": 3.0, "height": 2.0}
	var through := CourseGenerator.crossing(gate, Vector3(10.5, 3.2, -19.0), Vector3(10.5, 3.2, -22.0))
	check(not through.is_empty() and through["inside"], "through the opening")
	near(through["fraction"], 1.0 / 3.0, "crossing point along the path")
	near(through["offset"].x, 0.5, "offset to the right")
	near(through["offset"].y, 0.2, "offset upwards")
	check(CourseGenerator.crossing(gate, Vector3(10.0, 3.0, -22.0), Vector3(10.0, 3.0, -19.0)).is_empty(), "backwards does not count")
	check(CourseGenerator.crossing(gate, Vector3(10.0, 3.0, -15.0), Vector3(10.0, 3.0, -19.0)).is_empty(), "not reached yet")
	var beside := CourseGenerator.crossing(gate, Vector3(12.0, 3.0, -19.0), Vector3(12.0, 3.0, -21.0))
	check(not beside.is_empty() and not beside["inside"], "past the side of the gate")
	var above := CourseGenerator.crossing(gate, Vector3(10.0, 4.5, -19.0), Vector3(10.0, 4.5, -21.0))
	check(not above.is_empty() and not above["inside"], "over the top of the gate")
	# A gate turned to face +X.
	var turned := {"position": Vector3.ZERO + Vector3(0, 2, 0), "forward": Vector3(1.0, 0.0, 0.0), "width": 3.0, "height": 2.0}
	var side := CourseGenerator.crossing(turned, Vector3(-1.0, 2.0, 1.0), Vector3(1.0, 2.0, 1.0))
	check(side["inside"], "turned gate")
	near(side["offset"].x, 1.0, "right of a gate facing +X is +Z")


# Fly straight through gate `index` in one step of `delta` seconds.
func fly_through(timer: RaceTimer, index: int, delta: float) -> void:
	var gate := timer.gates[index]
	timer.advance(gate["position"] - gate["forward"], gate["position"] + gate["forward"], delta)


func new_timer(laps: int) -> RaceTimer:
	var timer := RaceTimer.new()
	timer.setup(CourseGenerator.generate(7, 4), laps)
	events.clear()
	timer.gate_passed.connect(func(index: int, split: float, delta: float) -> void:
		events.append("gate %d %.1f %s" % [index, split, "-" if is_nan(delta) else "%+.1f" % delta]))
	timer.lap_finished.connect(func(lap: int, lap_s: float, best: bool) -> void:
		events.append("lap %d %.1f %s" % [lap, lap_s, "best" if best else "-"]))
	timer.race_finished.connect(func(total: float, best: bool) -> void:
		events.append("finish %.1f %s" % [total, "best" if best else "-"]))
	return timer


func test_timer_runs_a_race() -> void:
	print("timer runs a race")
	var timer := new_timer(2)
	timer.advance(Vector3.ZERO, Vector3(0.0, 1.0, -1.0), 5.0) # taking off: the clock is not running
	check(timer.state == RaceTimer.State.WAITING, "waiting before the start line")
	near(timer.elapsed_s(), 0.0, "no time before the start line")
	fly_through(timer, 0, 2.0) # crosses the line half way through the step
	check(timer.state == RaceTimer.State.RUNNING and timer.next_gate == 1, "started")
	near(timer.elapsed_s(), 1.0, "clock runs from the crossing")
	# Lap 1: each gate crossed in the middle of a 2 s step, so gates are 2 s apart.
	for index in [1, 2, 3, 0]:
		fly_through(timer, index, 2.0)
	check(timer.lap == 1, "one lap done")
	near(timer.lap_times[0], 8.0, "lap time")
	near(timer.best_lap_s, 8.0, "best lap")
	# Lap 2, faster: 1 s steps.
	for index in [1, 2, 3, 0]:
		fly_through(timer, index, 1.0)
	check(timer.state == RaceTimer.State.FINISHED, "finished after two laps")
	near(timer.lap_times[1], 4.5, "second lap time")
	near(timer.elapsed_s(), 12.5, "total time")
	near(timer.best_lap_s, 4.5, "best lap improved")
	near(timer.best_total_s, 12.5, "best total")
	check(events == [
		"gate 1 2.0 -", "gate 2 4.0 -", "gate 3 6.0 -", "lap 1 8.0 best",
		"gate 1 1.5 -0.5", "gate 2 2.5 -1.5", "gate 3 3.5 -2.5", "lap 2 4.5 best", "finish 12.5 best",
	], "events: %s" % [events])
	fly_through(timer, 1, 1.0)
	near(timer.elapsed_s(), 12.5, "the clock stops at the finish")
	# Restart keeps the bests; a slower race does not replace them.
	timer.restart()
	check(timer.state == RaceTimer.State.WAITING and timer.lap == 0, "restarted")
	for index in [0, 1, 2, 3, 0, 1, 2, 3, 0]:
		fly_through(timer, index, 3.0)
	near(timer.best_total_s, 12.5, "best total kept")
	check(events[-1] == "finish 24.0 -", "slower race is not a best: %s" % events[-1])


func test_timer_ignores_wrong_gates() -> void:
	print("timer ignores wrong gates")
	var timer := new_timer(1)
	fly_through(timer, 2, 1.0)
	check(timer.state == RaceTimer.State.WAITING, "only the start line starts the clock")
	fly_through(timer, 0, 1.0)
	fly_through(timer, 2, 1.0) # skipping gate 1
	check(timer.next_gate == 1, "a skipped gate is still next")
	var gate := timer.gates[1]
	timer.advance(gate["position"] + gate["forward"], gate["position"] - gate["forward"], 1.0)
	check(timer.next_gate == 1, "backwards does not count")
	var beside: Vector3 = gate["forward"].cross(Vector3.UP) * 4.0
	timer.advance(gate["position"] - gate["forward"] + beside, gate["position"] + gate["forward"] + beside, 1.0)
	check(timer.next_gate == 1, "outside the opening does not count")
	fly_through(timer, 1, 1.0)
	check(timer.next_gate == 2, "then the gate counts")


func test_timer_interpolates_within_a_frame() -> void:
	print("timer interpolates within a frame")
	var timer := new_timer(1)
	var gate := timer.gates[0]
	# One long frame: the line is crossed a quarter of the way through it.
	timer.advance(gate["position"] - gate["forward"], gate["position"] + gate["forward"] * 3.0, 0.4)
	near(timer.elapsed_s(), 0.3, "time since the crossing, not since the frame")


func test_time_format() -> void:
	print("time format")
	check(RaceTimer.format_time(0.0) == "0:00.000", "zero")
	check(RaceTimer.format_time(75.25) == "1:15.250", RaceTimer.format_time(75.25))
	check(RaceTimer.format_time(9.9996) == "0:09.000" or RaceTimer.format_time(9.9996) == "0:10.000", RaceTimer.format_time(9.9996))
	check(RaceTimer.format_time(INF) == "-:--.---", "no time yet")


func test_obstacles() -> void:
	print("obstacles")
	var world := Obstacles.new()
	# A post 0.2 x 3 x 0.2 at x = 5, turned 45 degrees.
	world.add_box(Transform3D(Basis(Vector3.UP, PI / 4.0), Vector3(5.0, 1.5, 0.0)), Vector3(0.2, 3.0, 0.2))
	check(world.touches(Vector3(5.0, 1.0, 0.0), 0.1), "inside the post")
	check(world.touches(Vector3(5.2, 1.0, 0.0), 0.1), "touching its corner")
	check(not world.touches(Vector3(5.4, 1.0, 0.0), 0.1), "clear of it")
	check(not world.touches(Vector3(5.0, 3.3, 0.0), 0.1), "above it")
	near(world.clearance(Vector3(5.0, 4.0, 0.0)), 1.0, "clearance above")
	# A fast pass straight through the thin post is still caught.
	check(world.hit_along(Vector3(0.0, 1.0, 0.0), Vector3(10.0, 1.0, 0.0), 0.1), "fast pass through the post")
	check(not world.hit_along(Vector3(0.0, 1.0, 1.0), Vector3(10.0, 1.0, 1.0), 0.1), "fast pass beside it")
	check(not world.hit_along(Vector3(0.0, 1.0, 0.0), Vector3(4.0, 1.0, 0.0), 0.1), "stopping short of it")
	world.clear()
	check(world.count() == 0 and not world.touches(Vector3(5.0, 1.0, 0.0), 0.1), "cleared")
