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
	test_room_layout()
	test_room_is_flyable()
	test_landing_only_counts_after_the_last_gate()
	test_school()
	test_hoop_crossing()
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


func test_room_layout() -> void:
	print("room layout")
	var a := RoomCourse.generate(7, 4)
	var b := RoomCourse.generate(7, 4)
	check(str(a) == str(b), "same seed, same room")
	check(str(a) != str(RoomCourse.generate(8, 4)), "another seed, another room")
	check(RoomCourse.generate(1, 1)["gates"].size() == 3 and RoomCourse.generate(1, 40)["gates"].size() == 6, "hoop count is kept to 3..6")
	var room := RoomCourse.bounds()
	near(room.size.x, 3.0, "room width")
	near(room.size.z, 3.0, "room depth")
	check(room.grow(-0.2).has_point(Vector3(0.0, 0.3, 0.0)), "the pad is inside, clear of the walls")
	for course_seed in 100:
		for hoops in [3, 4, 5, 6]:
			var layout := RoomCourse.generate(course_seed, hoops)
			var gates: Array = layout["gates"]
			check(gates.size() == hoops, "hoop count")
			near((gates[0]["forward"] as Vector3).dot(Vector3(0.0, 0.0, -1.0)), 1.0, "hoop 0 faces away from the pad")
			near((gates[0]["position"] as Vector3).x, 0.0, "hoop 0 is straight ahead")
			# Not a loop: it goes away from the pad, comes back, and goes away again.
			var away := 0
			var back := 0
			for gate: Dictionary in gates:
				var forward: Vector3 = gate["forward"]
				away += 1 if forward.z < -0.5 else 0
				back += 1 if forward.z > 0.5 else 0
				var diameter: float = gate["width"]
				check(diameter >= 0.5 - 1e-6 and diameter <= 0.6 + 1e-6, "hoop diameter %f is 50 to 60 cm" % diameter)
				var reach := 0.5 * diameter + RoomCourse.TUBE
				var centre: Vector3 = gate["position"]
				var side_room := minf(minf(centre.x - room.position.x, room.end.x - centre.x), minf(centre.z - room.position.z, room.end.z - centre.z))
				check(side_room >= reach + 0.1, "hoop has space between it and the walls")
				check(centre.y - reach >= -1e-6 and centre.y + reach <= room.end.y - 0.5, "hoop stands on the floor or on boxes, below the ceiling")
			check(away >= 2 and back == 1, "the course winds: away, back, away")
			var last: Vector3 = gates[hoops - 1]["position"]
			check((gates[0]["position"] as Vector3).distance_to(last) > 1.5, "it ends across the room from where it began")
			var on_landing := false
			var landing: Vector3 = layout["landing"]
			for box: Vector3 in layout["boxes"]:
				check(room.grow(-0.15 + 1e-4).has_point(box), "box is inside the room")
				near(fmod(box.y, 0.3), 0.15, "boxes are stacked in 30 cm steps")
				if box.distance_to(landing - Vector3(0.0, 0.15, 0.0)) < 1e-4:
					on_landing = true
			check(on_landing, "the landing spot is the top of a box")
			check(landing.y >= 0.3 - 1e-6 and landing.y <= 0.6 + 1e-6, "one or two boxes high")
			check(RoomCourse.is_on_landing(landing, landing + Vector3(0.1, 0.02, -0.1), 0.02), "sitting on the box counts")
			check(not RoomCourse.is_on_landing(landing, landing + Vector3(0.1, 0.4, -0.1), 0.02), "hovering over it does not")
			check(not RoomCourse.is_on_landing(landing, landing + Vector3(0.3, 0.02, 0.0), 0.02), "beside it does not")


func test_room_is_flyable() -> void:
	print("room is flyable")
	var radius := 0.05 # a tinywhoop
	for course_seed in 100:
		for hoops in [3, 4, 5, 6]:
			var layout := RoomCourse.generate(course_seed, hoops)
			var holder := Node3D.new()
			var obstacles := Obstacles.new()
			var built := RoomBuilder.build(holder, course_seed, layout, obstacles)
			var gates: Array[Dictionary] = []
			gates.assign(layout["gates"])
			check(not obstacles.touches(Vector3(0.0, 0.03, 0.0), 0.16), "pad is clear, even for a 5-inch")
			# Pad to a point in front of each hoop, through it, on to the next,
			# then over the landing box and down onto it. One second a leg.
			var timer := RaceTimer.new()
			timer.setup(gates, 3, true)
			check(timer.laps == 1, "a course that ends in a landing is flown once")
			var finished := [false]
			timer.race_finished.connect(func(_total: float, _best: bool) -> void: finished[0] = true)
			var from := Vector3(0.0, 0.3, 0.0)
			var clear := true
			for gate in gates:
				var before: Vector3 = gate["position"] - gate["forward"] * 0.4
				var after: Vector3 = gate["position"] + gate["forward"] * 0.15
				if obstacles.hit_along(from, before, radius) or obstacles.hit_along(before, after, radius):
					clear = false
				timer.advance(from, before, 1.0)
				timer.advance(before, after, 1.0)
				from = after
			check(timer.awaiting_landing and timer.state == RaceTimer.State.RUNNING, "after the last hoop only the landing is left")
			var landing: Vector3 = built["landing"]
			var over := landing + Vector3(0.0, 0.5, 0.0)
			var resting := landing + Vector3(0.0, radius + 0.005, 0.0)
			if obstacles.hit_along(from, over, radius) or obstacles.hit_along(over, resting, radius):
				clear = false
			check(clear, "seed %d, %d hoops: the way through the hoops and onto the box is clear" % [course_seed, hoops])
			check(obstacles.touches(landing - Vector3(0.0, 0.01, 0.0), 0.005), "the landing box is solid")
			timer.advance(from, over, 1.0)
			timer.advance(over, resting, 1.0)
			timer.landed(0.4)
			check(finished[0] and timer.state == RaceTimer.State.FINISHED, "seed %d, %d hoops: landing ends the run" % [course_seed, hoops])
			# The clock started 0.4 m into the 0.55 m leg through the first hoop
			# and stopped 0.4 s before the end of the last leg.
			near(timer.elapsed_s(), 2.0 * hoops + 2.0 - 0.4 - (1.0 + 0.4 / 0.55), "the clock runs from the first hoop to touchdown", 1e-6)
			# Walls, ceiling and the hoop's ring are solid.
			var room := RoomCourse.bounds()
			check(obstacles.touches(Vector3(room.end.x + 0.02, 1.0, -1.0), radius), "wall")
			check(obstacles.touches(Vector3(-0.9, room.end.y, -1.1), radius), "ceiling")
			var first := gates[0]
			check(obstacles.touches(first["position"] + Vector3(0.5 * first["width"] + 0.02, 0.0, 0.0), radius), "hoop ring")
			check(obstacles.touches(first["position"] + Vector3(0.0, 0.5 * first["width"] + 0.02, 0.0), radius), "top of the hoop ring")
			holder.free()


func test_landing_only_counts_after_the_last_gate() -> void:
	print("landing only counts after the last gate")
	var course := CourseGenerator.generate(3, 4)
	var timer := RaceTimer.new()
	timer.setup(course, 1, true)
	timer.landed()
	check(timer.state == RaceTimer.State.WAITING, "landing before the start does nothing")
	for i in 2:
		var gate := course[i]
		timer.advance(gate["position"] - gate["forward"], gate["position"] + gate["forward"], 1.0)
	timer.landed()
	check(timer.state == RaceTimer.State.RUNNING and not timer.awaiting_landing, "landing half way does nothing")
	for i in range(2, 4):
		var gate := course[i]
		timer.advance(gate["position"] - gate["forward"], gate["position"] + gate["forward"], 1.0)
	check(timer.awaiting_landing, "all gates passed")
	# Flying back through the first gate does not finish it; landing does.
	timer.advance(course[0]["position"] - course[0]["forward"], course[0]["position"] + course[0]["forward"], 1.0)
	check(timer.state == RaceTimer.State.RUNNING, "the start gate is not the finish")
	timer.landed()
	check(timer.state == RaceTimer.State.FINISHED, "landed")
	timer.restart()
	check(not timer.awaiting_landing and timer.state == RaceTimer.State.WAITING, "restart clears it")


func test_school() -> void:
	print("school")
	check(str(SchoolPlan.generate(5)["boxes"]) == str(SchoolPlan.generate(5)["boxes"]), "same seed, same school")
	check(str(SchoolPlan.generate(5)["boxes"]) != str(SchoolPlan.generate(6)["boxes"]), "another seed moves the clutter")
	check(str(SchoolPlan.generate(5)["gates"]) == str(SchoolPlan.generate(6)["gates"]), "the course is the same for every seed")
	var corridor_z := 0.5 * (SchoolPlan.WING_SOUTH + SchoolPlan.WING_INNER)
	var room_x := SchoolPlan.classroom_centre_x(0)
	for plan_seed in 40:
		var plan := SchoolPlan.generate(plan_seed)
		var obstacles := Obstacles.new()
		for box: Dictionary in plan["boxes"]:
			obstacles.add_box(box["transform"], box["size"])
		var gates: Array[Dictionary] = []
		gates.assign(plan["gates"])
		check(not obstacles.touches(Vector3(0.0, 0.3, 0.0), 0.5), "the pad is clear")
		var indoors := 0
		for gate in gates:
			var centre: Vector3 = gate["position"]
			var forward: Vector3 = gate["forward"]
			check(not obstacles.hit_along(centre - forward * 1.2, centre + forward * 1.2, 0.3), "seed %d: the way through the gate at %s is open" % [plan_seed, centre])
			if gate.get("opening", false):
				indoors += 1
				# It really is a hole in a wall: just beside it is solid.
				var right := forward.cross(Vector3.UP)
				check(obstacles.touches(centre + right * (0.5 * gate["width"] + 0.25), 0.05), "seed %d: wall beside the opening at %s" % [plan_seed, centre])
		check(indoors >= 5 and gates.size() - indoors >= 2, "the course has both doorways and gates in the open")
		# A way round the whole course, with room for a 5-inch: start, entrance,
		# corridor, classroom, window, round the back, gym window, gym door, home.
		var route: Array[Vector3] = [
			Vector3(0.0, 1.0, 0.0), gates[0]["position"] + Vector3(0, 0, -0.5), gates[1]["position"],
			Vector3(0.0, 1.3, corridor_z), gates[2]["position"], Vector3(room_x, 1.2, corridor_z),
			gates[3]["position"], Vector3(room_x + 1.0, 1.5, -22.0), gates[4]["position"],
			Vector3(room_x + 2.2, 2.2, -30.0), Vector3(-5.0, 2.6, -32.0), gates[5]["position"] + Vector3(1.0, 0, 0),
			Vector3(35.0, 4.4, -30.0), gates[6]["position"], Vector3(35.0, 4.0, -4.0), Vector3(32.0, 1.8, -2.0),
			gates[7]["position"], Vector3(4.0, 1.8, -1.5), Vector3(0.0, 1.8, -3.0), gates[0]["position"] + Vector3(0, 0, -0.5),
		]
		var timer := RaceTimer.new()
		timer.setup(gates, 1)
		var clear := true
		for i in route.size() - 1:
			if obstacles.hit_along(route[i], route[i + 1], 0.2):
				clear = false
				print("    blocked between ", route[i], " and ", route[i + 1])
			timer.advance(route[i], route[i + 1], 1.0)
		check(clear, "seed %d: the route round the course is clear" % plan_seed)
		check(timer.state == RaceTimer.State.FINISHED, "seed %d: flying the route counts as a lap" % plan_seed)
	# The plan builds into a scene without trouble.
	var holder := Node3D.new()
	var built_obstacles := Obstacles.new()
	var plan := SchoolPlan.generate(1)
	var course: Array[Dictionary] = []
	course.assign(plan["gates"])
	var built := SchoolBuilder.build(holder, 1, plan, course, built_obstacles)
	check(built["gate_materials"].size() == course.size(), "a marker for every gate")
	check(built_obstacles.count() > (plan["boxes"] as Array).size(), "every box is solid, plus the free gates and trees")
	holder.free()


func test_hoop_crossing() -> void:
	print("hoop crossing")
	var hoop := {"position": Vector3(0.0, 1.0, -1.0), "forward": Vector3(0.0, 0.0, -1.0), "width": 0.5, "height": 0.5, "round": true}
	var through := CourseGenerator.crossing(hoop, Vector3(0.1, 1.1, -0.9), Vector3(0.1, 1.1, -1.1))
	check(through["inside"], "through the middle")
	# The corner of the square around the hoop is outside the circle.
	var corner := CourseGenerator.crossing(hoop, Vector3(0.22, 1.22, -0.9), Vector3(0.22, 1.22, -1.1))
	check(not corner["inside"], "corner is outside a round hoop")
	check(CourseGenerator.crossing(hoop, Vector3(0.0, 1.0, -1.1), Vector3(0.0, 1.0, -0.9)).is_empty(), "backwards does not count")
