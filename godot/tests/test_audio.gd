extends SceneTree

# Headless tests for the generated sounds.
# Run: godot --headless --path godot -s res://tests/test_audio.gd

var failures := 0


func _init() -> void:
	print("motor pitch")
	check(absf(DroneAudio.motor_pitch(12000.0) - 1.0) < 1e-6, "12 000 rpm plays the loop at normal speed (400 Hz)")
	check(DroneAudio.motor_pitch(24000.0) > DroneAudio.motor_pitch(12000.0), "faster rotor, higher pitch")
	check(DroneAudio.motor_pitch(0.0) > 0.0 and DroneAudio.motor_pitch(1.0e6) <= 8.0, "pitch stays in range")

	print("loops")
	var motor := DroneAudio.motor_stream()
	var samples := motor.data.size() / 2
	check(motor.loop_mode == AudioStreamWAV.LOOP_FORWARD and motor.loop_end == samples, "motor sound loops over its whole length")
	# A whole number of cycles, so the end runs into the start without a click.
	var cycles := DroneAudio.MOTOR_LOOP_HZ * samples / DroneAudio.SAMPLE_RATE
	check(absf(cycles - roundf(cycles)) < 1e-6, "motor loop holds a whole number of cycles (%f)" % cycles)
	check(absi(motor.data.decode_s16(0)) < 400, "motor loop starts at zero")
	check(peak(motor) > 8000 and peak(motor) < 32767, "motor loop is loud enough and does not clip")
	var wind := DroneAudio.wind_stream()
	check(wind.loop_mode == AudioStreamWAV.LOOP_FORWARD and peak(wind) > 2000 and peak(wind) < 32767, "wind loop")
	var last := wind.data.decode_s16(wind.data.size() - 2)
	check(absi(last - wind.data.decode_s16(0)) < 6000, "wind loop joins smoothly")

	print("cues")
	var beep := DroneAudio.tone_stream([[880.0, 0.1]])
	check(beep.loop_mode == AudioStreamWAV.LOOP_DISABLED and absf(beep.get_length() - 0.1) < 0.005, "beep length")
	check(peak(DroneAudio.crash_stream()) > 4000, "crash sound")

	print("\naudio tests: %s" % ("all passed" if failures == 0 else "%d FAILED checks" % failures))
	quit(1 if failures > 0 else 0)


func check(condition: bool, what: String) -> void:
	if not condition:
		failures += 1
		print("  FAIL: ", what)


func peak(stream: AudioStreamWAV) -> int:
	var highest := 0
	for n in stream.data.size() / 2:
		highest = maxi(highest, absi(stream.data.decode_s16(n * 2)))
	return highest
