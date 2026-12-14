#pragma once

// Flight-controller tune: plain data, loaded from the preset's
// "flight_controller" object. Field names and number scales follow the
// Betaflight configurator, so a real quad's tune can be typed in unchanged.
// Defaults are the Betaflight 4.5 defaults (a 5-inch tune).
//
// Axis order in every array: roll, pitch, yaw.

#include <array>

namespace propwash {

enum class RatesType {
	Betaflight,
	Actual,
	Kiss,
	RaceFlight,
	Quick,
};

using Axis3 = std::array<double, 3>;

struct FcConfig {
	// --- Rates: stick deflection -> commanded rotation rate (deg/s) ---
	RatesType rates_type = RatesType::Actual;
	Axis3 rc_rate = { 7, 7, 7 }; // Actual: centre sensitivity / 10
	Axis3 rate = { 67, 67, 67 }; // Actual: max rate / 10
	Axis3 expo = { 0, 0, 0 };
	double rate_limit_deg_s = 1998.0;

	// --- Receiver emulation ---
	// Sticks are resampled at this rate, as a radio link delivers them; the
	// setpoint is then smoothed. 0 = sample every flight-controller step.
	double rx_rate_hz = 250.0;
	double rc_smoothing_auto_factor = 30.0;
	double deadband = 0.0; // stick units, 0..1

	// --- PID gains (configurator numbers) ---
	Axis3 p = { 45, 47, 45 };
	Axis3 i = { 80, 84, 80 };
	Axis3 d = { 40, 46, 0 }; // D at full boost
	Axis3 d_min = { 30, 34, 0 }; // D in smooth flight; 0 or >= d turns the boost off
	Axis3 f = { 120, 125, 120 }; // feedforward
	double d_min_gain = 37.0;
	double d_min_advance = 20.0;

	double pidsum_limit = 500.0;
	double pidsum_limit_yaw = 400.0;

	// --- I-term ---
	double iterm_relax_cutoff_hz = 15.0; // 0 = off
	double iterm_windup = 85.0; // percent of mixer range above which I stops growing
	double iterm_limit = 400.0;

	// --- Feedforward ---
	double feedforward_smooth_factor = 25.0;
	double feedforward_boost = 15.0;
	double feedforward_max_rate_limit = 90.0;

	// --- Anti-gravity: extra I and P on fast throttle changes ---
	double anti_gravity_gain = 80.0; // 0 = off
	double anti_gravity_cutoff_hz = 5.0;
	double anti_gravity_p_gain = 100.0;

	// --- TPA: D attenuation at high throttle ---
	double tpa_rate = 65.0; // percent reduction at full throttle; 0 = off
	double tpa_breakpoint = 0.35; // throttle 0..1 where attenuation starts

	// --- Filters (Hz). Cutoffs above half the loop rate are clamped to it. ---
	double gyro_lpf1_min_hz = 250.0; // dynamic with throttle: min at idle, max at full
	double gyro_lpf1_max_hz = 500.0;
	double gyro_lpf1_expo = 5.0;
	double gyro_lpf2_hz = 500.0; // 0 = off
	double dterm_lpf1_min_hz = 75.0;
	double dterm_lpf1_max_hz = 150.0;
	double dterm_lpf1_expo = 5.0;
	double dterm_lpf2_hz = 150.0; // 0 = off
	double yaw_lowpass_hz = 100.0; // on yaw P; 0 = off

	// --- Self-levelling (Angle and Horizon modes; roll and pitch only) ---
	double angle_limit_deg = 60.0; // Angle: tilt at full stick
	double angle_strength = 50.0; // /10 = deg/s of correction per degree of tilt error
	double horizon_strength = 75.0; // same scale; levelling pull with sticks centred
	double horizon_limit_sticks = 75.0; // percent stick at which levelling has faded to nothing
	double horizon_limit_deg = 135.0; // tilt at which levelling has faded to nothing

	// --- Mixer and motor output ---
	bool airmode = true;
	double motor_idle = 0.055; // lowest command while armed, 0..1
	double motor_output_limit = 1.0; // highest command, 0..1
	double thrust_linear = 0.0; // percent; boosts low commands to straighten the thrust curve
	double throttle_boost = 5.0;
	double throttle_boost_cutoff_hz = 15.0;

	// Run the controller this many times per physics step (>= 1), each on the
	// same gyro sample. 1 = controller rate equals physics rate.
	int steps_per_physics_step = 1;
};

} // namespace propwash
