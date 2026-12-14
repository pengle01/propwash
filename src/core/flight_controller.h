#pragma once

// Flight controller: sticks -> rate setpoints -> per-axis PID on the gyro ->
// mixer -> motor commands. It models the structure and number scales of
// Betaflight 4.5 so real tunes transfer. Angle and Horizon modes add an outer
// loop that turns tilt error into the rate setpoint for roll and pitch.
//
// Licence note: Betaflight is GPL-3.0 and this project is MIT. This code is
// written from the documented behaviour and formulas only. Never copy,
// translate or port Betaflight source into this repository.
//
// Axis order: roll, pitch, yaw. Internal sign convention (same as the mixer):
// roll + = right side down, pitch + = nose up, yaw + = nose right. Rates are in
// deg/s inside the controller, to keep the configurator's gain scale.

#include <array>

#include "core/fc_config.h"
#include "core/filters.h"
#include "core/math.h"
#include "core/mixer.h"

namespace propwash {

// Stick positions as a transmitter sends them.
struct RcInput {
	double throttle = 0.0; // 0..1
	double roll = 0.0; // -1..1, + = stick right
	double pitch = 0.0; // -1..1, + = stick forward (nose down)
	double yaw = 0.0; // -1..1, + = stick right (nose right)
};

enum class FlightMode {
	Acro, // sticks command rotation rate
	Angle, // sticks command tilt angle; levels when centred
	Horizon, // levels when the sticks are centred, rate (flips) at large stick
};

// Per-axis values from the last update, for the HUD, tests and logging.
struct FcTelemetry {
	Axis3 setpoint_deg_s{};
	Axis3 gyro_deg_s{}; // after the gyro filters
	Axis3 p{}, i{}, d{}, f{};
	Axis3 pid_sum{}; // after the limit; 1000 = full motor range
	double throttle = 0.0; // after smoothing and boost
	double mix_range = 0.0;
	double roll_deg = 0.0; // + = right side down, -180..180
	double pitch_deg = 0.0; // + = nose up, -90..90
	double tilt_deg = 0.0; // angle between the craft's up axis and vertical, 0..180
};

class FlightController {
public:
	FlightController() = default;
	FlightController(const FcConfig &config, const MixerTable &mixer);

	// Live tuning: new values apply from the next update, state is kept.
	void set_config(const FcConfig &config, const MixerTable &mixer);
	const FcConfig &config() const { return config_; }

	// Arming is refused while the throttle stick is above 5%. Disarming always
	// works and stops the motors. Returns the armed state afterwards.
	bool set_armed(bool armed, const RcInput &rc);
	bool armed() const { return armed_; }

	// Takes effect on the next update; can be changed in flight.
	void set_mode(FlightMode mode) { mode_ = mode; }
	FlightMode mode() const { return mode_; }

	// One controller step of fixed length `dt`. `body_rates_rad_s` is the
	// gyro: body angular velocity in the core's axes. `orientation` (body to
	// world) is the attitude; the sim passes the true one, standing in for a
	// real controller's gyro + accelerometer estimate. Returns motor commands 0..1.
	std::array<double, kRotorCount> update(const RcInput &rc, const Vec3 &body_rates_rad_s, double dt, const Quat &orientation = Quat{});

	const FcTelemetry &telemetry() const { return telemetry_; }

	// Highest commanded rate of an axis (full stick), deg/s.
	double max_rate_deg_s(int axis) const;

	// Clears integrators and filters; keeps the configuration and arm state.
	void reset();

private:
	void configure(double dt);
	void process_rx_frame(const RcInput &rc);
	double lpf_cutoff(double cutoff_hz) const;

	FcConfig config_;
	MixerTable mixer_;
	bool armed_ = false;
	FlightMode mode_ = FlightMode::Acro;

	double dt_ = 0.0; // step the filters are configured for; 0 = not yet
	double rate_hz_ = 0.0;
	bool first_update_ = true;

	// Receiver emulation.
	double rx_interval_s_ = 0.0;
	double rx_timer_s_ = 0.0;
	double rx_rate_hz_ = 0.0;
	Axis3 raw_setpoint_{};
	Axis3 prev_raw_setpoint_{};
	Axis3 ff_speed_{};
	Axis3 ff_accel_{};
	Axis3 raw_feedforward_{};
	double raw_throttle_ = 0.0;
	std::array<double, 2> raw_stick_{}; // roll, pitch after the deadband, -1..1
	std::array<Pt3, 2> stick_smooth_;
	std::array<Pt3, 3> setpoint_smooth_;
	std::array<Pt3, 3> feedforward_smooth_;
	Pt3 throttle_smooth_;

	// Gyro and D-term filters.
	std::array<Pt1, 3> gyro_lpf1_, gyro_lpf2_;
	std::array<Pt1, 3> dterm_lpf1_, dterm_lpf2_;
	Pt1 yaw_p_lpf_;
	Axis3 prev_gyro_d_{};

	// PID state.
	Axis3 iterm_{};
	std::array<Pt1, 3> relax_lpf_;
	std::array<Pt2, 3> d_min_range_, d_min_smooth_;

	// Throttle-driven terms, computed after the mixer for the next step.
	Pt2 anti_gravity_lpf_;
	Pt1 throttle_boost_lpf_;
	double prev_throttle_ = 0.0;
	double anti_gravity_ = 0.0;
	double tpa_factor_ = 1.0;
	double prev_mix_range_ = 0.0;

	FcTelemetry telemetry_;
};

} // namespace propwash
