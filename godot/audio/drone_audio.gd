class_name DroneAudio
extends Node

# Sound, all generated here (no sound files): one motor voice per rotor whose
# pitch follows that rotor's speed, wind noise that grows with airspeed, and
# short cues for a gate, a lap and a crash.

const SAMPLE_RATE := 44100
const MOTOR_LOOP_HZ := 400.0 # pitch of the motor loop when played at normal speed

var _motors: Array[AudioStreamPlayer] = []
var _wind: AudioStreamPlayer
var _cues: AudioStreamPlayer
var _bumps: AudioStreamPlayer
var _gate: AudioStreamWAV
var _lap: AudioStreamWAV
var _crash: AudioStreamWAV
var _top_rpm := 30000.0


func _ready() -> void:
	var motor_loop := motor_stream()
	for i in 4:
		var player := AudioStreamPlayer.new()
		player.stream = motor_loop
		player.volume_db = -80.0
		add_child(player)
		_motors.append(player)
	_wind = AudioStreamPlayer.new()
	_wind.stream = wind_stream()
	_wind.volume_db = -80.0
	add_child(_wind)
	_cues = AudioStreamPlayer.new()
	_cues.volume_db = -8.0
	add_child(_cues)
	_bumps = AudioStreamPlayer.new()
	add_child(_bumps)
	_gate = tone_stream([[880.0, 0.09]])
	_lap = tone_stream([[880.0, 0.09], [1320.0, 0.16]])
	_crash = crash_stream()


# The fastest the rotors can turn, used to scale loudness. From the preset:
# motor speed constant (rpm per volt) times the full battery voltage.
func set_top_rpm(rpm: float) -> void:
	_top_rpm = maxf(rpm, 1000.0)


# Call every frame with the rotor speeds (rpm) and the airspeed (m/s).
func update(rpm: PackedFloat64Array, speed_m_s: float) -> void:
	for i in mini(_motors.size(), rpm.size()):
		var player := _motors[i]
		var level := clampf(rpm[i] / _top_rpm, 0.0, 1.0)
		if level < 0.01:
			if player.playing:
				player.stop()
			continue
		if not player.playing:
			player.play(randf() * 0.2) # voices out of step with each other
		player.pitch_scale = motor_pitch(rpm[i])
		player.volume_db = linear_to_db(0.22 * pow(level, 1.4))
	var wind := clampf(speed_m_s / 35.0, 0.0, 1.0)
	if wind < 0.02:
		if _wind.playing:
			_wind.stop()
	else:
		if not _wind.playing:
			_wind.play()
		_wind.pitch_scale = 0.7 + 0.8 * wind
		_wind.volume_db = linear_to_db(0.5 * wind * wind)


func gate_passed() -> void:
	_play(_gate)


func lap_finished() -> void:
	_play(_lap)


func crashed() -> void:
	_play(_crash)


# A knock against something, short of a crash. `strength` 0..1.
func bump(strength: float) -> void:
	if _bumps.playing and _bumps.get_playback_position() < 0.08:
		return # one knock, not a buzz, while it scrapes along a wall
	_bumps.stream = _crash
	_bumps.pitch_scale = 1.6
	_bumps.volume_db = linear_to_db(clampf(0.15 + 0.6 * strength, 0.05, 0.75))
	_bumps.play()


func _play(stream: AudioStream) -> void:
	_cues.stream = stream
	_cues.play()


# Playback speed for a rotor at `rpm`: the tone sits at twice the rotation
# frequency (12 000 rpm -> 400 Hz), kept within what resamples cleanly.
static func motor_pitch(rpm: float) -> float:
	return clampf(rpm / 60.0 * 2.0 / MOTOR_LOOP_HZ, 0.1, 8.0)


# A quarter of a second of a buzzy tone: a whole number of cycles, so it loops
# without a click.
static func motor_stream() -> AudioStreamWAV:
	var count := int(SAMPLE_RATE * 0.25)
	var harmonics: Array[float] = [1.0, 0.55, 0.4, 0.22, 0.15, 0.08]
	var samples := PackedFloat32Array()
	samples.resize(count)
	for n in count:
		var phase := TAU * MOTOR_LOOP_HZ * n / SAMPLE_RATE
		var value := 0.0
		for h in harmonics.size():
			value += harmonics[h] * sin(phase * (h + 1))
		samples[n] = value / 2.4
	return _wav(samples, true)


# One second of hiss with the highs taken off, faded across the join.
static func wind_stream() -> AudioStreamWAV:
	var count := SAMPLE_RATE
	var rng := RandomNumberGenerator.new()
	rng.seed = 5
	var raw := PackedFloat32Array()
	raw.resize(count + 2000)
	var low := 0.0
	for n in raw.size():
		low += 0.12 * (rng.randf_range(-1.0, 1.0) - low)
		raw[n] = low * 1.2
	var samples := PackedFloat32Array()
	samples.resize(count)
	for n in count:
		# The first 2000 samples blend with what follows the end, so the loop is seamless.
		var blend := clampf(n / 2000.0, 0.0, 1.0)
		samples[n] = raw[n] * blend + (raw[n + count] if n < 2000 else 0.0) * (1.0 - blend)
	return _wav(samples, true)


# A run of short beeps: [[frequency Hz, length s], ...].
static func tone_stream(notes: Array) -> AudioStreamWAV:
	var samples := PackedFloat32Array()
	for note in notes:
		var count := int(SAMPLE_RATE * float(note[1]))
		for n in count:
			var envelope := minf(1.0, minf(n, count - n) / 200.0)
			samples.append(0.6 * envelope * sin(TAU * float(note[0]) * n / SAMPLE_RATE))
	return _wav(samples, false)


# A dull thud with a rattle that dies away.
static func crash_stream() -> AudioStreamWAV:
	var count := int(SAMPLE_RATE * 0.45)
	var rng := RandomNumberGenerator.new()
	rng.seed = 9
	var samples := PackedFloat32Array()
	samples.resize(count)
	var low := 0.0
	for n in count:
		var t := float(n) / SAMPLE_RATE
		low += 0.25 * (rng.randf_range(-1.0, 1.0) - low)
		samples[n] = (1.6 * low + 0.7 * sin(TAU * 70.0 * t)) * exp(-9.0 * t)
	return _wav(samples, false)


static func _wav(samples: PackedFloat32Array, loop: bool) -> AudioStreamWAV:
	var bytes := PackedByteArray()
	bytes.resize(samples.size() * 2)
	for n in samples.size():
		bytes.encode_s16(n * 2, int(clampf(samples[n], -1.0, 1.0) * 32767.0))
	var stream := AudioStreamWAV.new()
	stream.format = AudioStreamWAV.FORMAT_16_BITS
	stream.mix_rate = SAMPLE_RATE
	stream.stereo = false
	stream.data = bytes
	if loop:
		stream.loop_mode = AudioStreamWAV.LOOP_FORWARD
		stream.loop_begin = 0
		stream.loop_end = samples.size()
	return stream
