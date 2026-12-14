#include "core/flight_controller.h"

#include <algorithm>
#include <cmath>

#include "core/rates.h"

// Written from the documented behaviour of Betaflight 4.5 (formulas, default
// values and gain scales); no Betaflight source code is used. See the licence
// note in flight_controller.h.

namespace propwash {

namespace {

constexpr double kRadToDeg = 57.29577951308232;

// Configurator number -> gain. Error is in deg/s; a PID sum of 1000 is the
// full motor range.
constexpr double kPScale = 0.032029;
constexpr double kIScale = 0.244381;
constexpr double kDScale = 0.000529;
constexpr double kFScale = 0.013754 * 0.01;

constexpr double kAntiGravityIScale = 0.34;
constexpr double kAntiGravityPScale = 0.0034;
constexpr double kItermRelaxThresholdDegS = 40.0;
constexpr double kDMinGainFactor = 0.00008;
constexpr double kDMinRangeHz = 85.0;
constexpr double kDMinSmoothHz = 35.0;
constexpr double kArmThrottleLimit = 0.05;
constexpr double kMinRcSmoothingHz = 15.0;

double apply_deadband(double x, double deadband) {
	if (deadband <= 0.0) {
		return x;
	}
	const double a = std::max(0.0, std::fabs(x) - deadband) / (1.0 - deadband);
	return x < 0.0 ? -a : a;
}

// Throttle-dependent cutoff: `min_hz` at zero throttle, `max_hz` at full,
// with `expo` bowing the curve upwards in between.
double dynamic_cutoff(double min_hz, double max_hz, double expo, double throttle) {
	const double curve = throttle * (1.0 - throttle) * expo / 10.0 + throttle;
	return (max_hz - min_hz) * curve + min_hz;
}

} // namespace

FlightController::FlightController(const FcConfig &config, const MixerTable &mixer) {
	set_config(config, mixer);
}

void FlightController::set_config(const FcConfig &config, const MixerTable &mixer) {
	config_ = config;
	mixer_ = mixer;
	dt_ = 0.0; // recompute filter gains on the next update
}

bool FlightController::set_armed(bool armed, const RcInput &rc) {
	if (armed && !armed_) {
		if (rc.throttle > kArmThrottleLimit) {
			return false;
		}
		reset();
	}
	armed_ = armed;
	return armed_;
}

void FlightController::reset() {
	const FcConfig config = config_;
	const MixerTable mixer = mixer_;
	const bool armed = armed_;
	const FlightMode mode = mode_;
	*this = FlightController(config, mixer);
	armed_ = armed;
	mode_ = mode;
}

double FlightController::max_rate_deg_s(int axis) const {
	const double full = apply_rates(config_.rates_type, 1.0, config_.rc_rate[axis], config_.rate[axis], config_.expo[axis]);
	return std::min(std::fabs(full), config_.rate_limit_deg_s);
}

double FlightController::lpf_cutoff(double cutoff_hz) const {
	// A lowpass cannot sit above half the loop rate.
	return std::min(cutoff_hz, 0.5 * rate_hz_);
}

void FlightController::configure(double dt) {
	dt_ = dt;
	rate_hz_ = 1.0 / dt;

	// The receiver cannot deliver frames faster than the loop reads them.
	rx_interval_s_ = config_.rx_rate_hz > 0.0 ? std::max(1.0 / config_.rx_rate_hz, dt) : dt;
	rx_rate_hz_ = 1.0 / rx_interval_s_;

	const auto set = [this, dt](auto &filter, double cutoff_hz) {
		if (cutoff_hz > 0.0) {
			filter.set_cutoff(lpf_cutoff(cutoff_hz), dt);
		} else {
			filter.k = 1.0; // pass-through
		}
	};

	const double smoothing_hz = std::max(kMinRcSmoothingHz, rx_rate_hz_ * 1.5 / (1.0 + config_.rc_smoothing_auto_factor / 10.0));
	set(throttle_smooth_, smoothing_hz);
	for (int a = 0; a < 3; ++a) {
		set(setpoint_smooth_[a], smoothing_hz);
		set(feedforward_smooth_[a], smoothing_hz);
		if (a < 2) {
			set(stick_smooth_[a], smoothing_hz);
		}
		set(gyro_lpf2_[a], config_.gyro_lpf2_hz);
		set(dterm_lpf2_[a], config_.dterm_lpf2_hz);
		set(relax_lpf_[a], config_.iterm_relax_cutoff_hz);
		set(d_min_range_[a], kDMinRangeHz);
		set(d_min_smooth_[a], kDMinSmoothHz);
	}
	set(yaw_p_lpf_, config_.yaw_lowpass_hz);
	set(anti_gravity_lpf_, config_.anti_gravity_cutoff_hz);
	set(throttle_boost_lpf_, config_.throttle_boost_cutoff_hz);
}

void FlightController::process_rx_frame(const RcInput &rc) {
	const double sticks[3] = { rc.roll, -rc.pitch, rc.yaw }; // stick forward = nose down
	const double smooth = 1.0 - config_.feedforward_smooth_factor / 100.0;

	for (int a = 0; a < 3; ++a) {
		const double x = apply_deadband(std::clamp(sticks[a], -1.0, 1.0), config_.deadband);
		const double setpoint = std::clamp(
				apply_rates(config_.rates_type, x, config_.rc_rate[a], config_.rate[a], config_.expo[a]),
				-config_.rate_limit_deg_s, config_.rate_limit_deg_s);
		if (first_update_) {
			prev_raw_setpoint_[a] = setpoint;
		}
		if (a < 2) {
			raw_stick_[a] = x;
		}

		// Feedforward: how fast the stick is moving (deg/s^2), lightly smoothed,
		// plus a boost from its acceleration.
		const double raw_speed = (setpoint - prev_raw_setpoint_[a]) * rx_rate_hz_;
		const double speed = ff_speed_[a] + smooth * (raw_speed - ff_speed_[a]);
		const double raw_accel = (speed - ff_speed_[a]) * rx_rate_hz_ * 0.01;
		const double accel = ff_accel_[a] + smooth * (raw_accel - ff_accel_[a]);
		double ff = speed + accel * 0.1 * config_.feedforward_boost;

		// Near full stick the craft is already close to its max rate: do not
		// let feedforward push it past.
		if (a < 2 && ff * setpoint > 0.0) {
			const double limit = std::max(0.0, max_rate_deg_s(a) - std::fabs(setpoint)) * config_.feedforward_max_rate_limit;
			ff = std::clamp(ff, -limit, limit);
		}

		ff_speed_[a] = speed;
		ff_accel_[a] = accel;
		raw_feedforward_[a] = ff;
		prev_raw_setpoint_[a] = setpoint;
		raw_setpoint_[a] = setpoint;
	}
	raw_throttle_ = std::clamp(rc.throttle, 0.0, 1.0);
}

std::array<double, kRotorCount> FlightController::update(const RcInput &rc, const Vec3 &body_rates_rad_s, double dt, const Quat &orientation) {
	if (dt != dt_) {
		configure(dt);
	}

	// --- Receiver: a new stick frame arrives every rx interval. ---
	rx_timer_s_ += dt;
	if (first_update_ || rx_timer_s_ >= rx_interval_s_ - 1e-9) {
		rx_timer_s_ = first_update_ ? 0.0 : std::fmod(rx_timer_s_, rx_interval_s_);
		process_rx_frame(rc);
	}

	const double gyro_raw[3] = {
		-body_rates_rad_s.z * kRadToDeg, // roll right
		body_rates_rad_s.x * kRadToDeg, // nose up
		-body_rates_rad_s.y * kRadToDeg, // nose right
	};

	// Attitude from the direction of "down" seen from the craft.
	const Vec3 down = inverse_rotate(orientation, { 0.0, -1.0, 0.0 });
	const double attitude_deg[2] = {
		std::atan2(down.x, -down.y) * kRadToDeg, // roll, + = right side down
		std::asin(std::clamp(down.z, -1.0, 1.0)) * kRadToDeg, // pitch, + = nose up
	};
	const double tilt_deg = std::acos(std::clamp(-down.y, -1.0, 1.0)) * kRadToDeg;

	if (first_update_) {
		stick_smooth_[0].reset(raw_stick_[0]);
		stick_smooth_[1].reset(raw_stick_[1]);
		throttle_smooth_.reset(raw_throttle_);
		throttle_boost_lpf_.reset(raw_throttle_);
		prev_throttle_ = raw_throttle_;
		for (int a = 0; a < 3; ++a) {
			setpoint_smooth_[a].reset(raw_setpoint_[a]);
			relax_lpf_[a].reset(raw_setpoint_[a]);
			gyro_lpf1_[a].reset(gyro_raw[a]);
			gyro_lpf2_[a].reset(gyro_raw[a]);
			dterm_lpf1_[a].reset(gyro_raw[a]);
			dterm_lpf2_[a].reset(gyro_raw[a]);
			prev_gyro_d_[a] = gyro_raw[a];
			const bool boost = config_.d_min[a] > 0.0 && config_.d_min[a] < config_.d[a];
			d_min_smooth_[a].reset(boost ? config_.d_min[a] / config_.d[a] : 1.0);
		}
	}

	const double throttle_in = throttle_smooth_.apply(raw_throttle_);

	// Filter cutoffs that follow the throttle (from the previous step).
	const double gyro_hz = lpf_cutoff(dynamic_cutoff(config_.gyro_lpf1_min_hz, config_.gyro_lpf1_max_hz, config_.gyro_lpf1_expo, prev_throttle_));
	const double dterm_hz = lpf_cutoff(dynamic_cutoff(config_.dterm_lpf1_min_hz, config_.dterm_lpf1_max_hz, config_.dterm_lpf1_expo, prev_throttle_));
	const double gyro_k = gyro_hz > 0.0 ? pt1_gain(gyro_hz, dt) : 1.0;
	const double dterm_k = dterm_hz > 0.0 ? pt1_gain(dterm_hz, dt) : 1.0;

	const double windup_span = 1.0 - config_.iterm_windup / 100.0;
	const double iterm_growth = windup_span > 0.0 ? std::clamp((1.0 - prev_mix_range_) / windup_span, 0.0, 1.0) : 1.0;
	const bool stabilise = config_.airmode || throttle_in > 0.01;

	// Horizon: the levelling pull fades with stick deflection and with tilt,
	// so a centred stick levels the craft and a full stick flips it.
	const double sticks[2] = { stick_smooth_[0].apply(raw_stick_[0]), stick_smooth_[1].apply(raw_stick_[1]) };
	double horizon_gain = 0.0;
	if (mode_ == FlightMode::Horizon) {
		const double deflection = std::max(std::fabs(sticks[0]), std::fabs(sticks[1]));
		const double stick_fade = config_.horizon_limit_sticks > 0.0 ? std::max(0.0, 1.0 - deflection * 100.0 / config_.horizon_limit_sticks) : 0.0;
		const double tilt_fade = config_.horizon_limit_deg > 0.0 ? std::max(0.0, 1.0 - tilt_deg / config_.horizon_limit_deg) : 0.0;
		horizon_gain = config_.horizon_strength / 10.0 * stick_fade * tilt_fade;
	}

	Axis3 sum{};
	for (int a = 0; a < 3; ++a) {
		double setpoint = setpoint_smooth_[a].apply(raw_setpoint_[a]);
		double feedforward = feedforward_smooth_[a].apply(raw_feedforward_[a]);
		if (a < 2 && mode_ == FlightMode::Angle) {
			// Outer loop: tilt error -> rate setpoint. The stick sets the angle.
			const double target_deg = sticks[a] * config_.angle_limit_deg;
			setpoint = std::clamp(config_.angle_strength / 10.0 * (target_deg - attitude_deg[a]), -config_.rate_limit_deg_s, config_.rate_limit_deg_s);
			feedforward = 0.0;
		} else if (a < 2 && mode_ == FlightMode::Horizon) {
			setpoint = std::clamp(setpoint - horizon_gain * attitude_deg[a], -config_.rate_limit_deg_s, config_.rate_limit_deg_s);
		}

		// Gyro: static lowpass, then the throttle-following one.
		gyro_lpf1_[a].k = gyro_k;
		const double gyro = gyro_lpf1_[a].apply(gyro_lpf2_[a].apply(gyro_raw[a]));
		const double error = setpoint - gyro;

		// D acts on the measurement only, so stick steps do not kick it.
		dterm_lpf1_[a].k = dterm_k;
		const double gyro_d = dterm_lpf2_[a].apply(dterm_lpf1_[a].apply(gyro));
		const double gyro_rate = -(gyro_d - prev_gyro_d_[a]) * rate_hz_; // deg/s^2
		prev_gyro_d_[a] = gyro_d;

		// D boost: D rests at d_min and rises towards d on fast gyro or stick movement.
		double d_gain = config_.d[a];
		if (config_.d_min[a] > 0.0 && config_.d_min[a] < config_.d[a]) {
			const double base = config_.d_min[a] / config_.d[a];
			const double gyro_factor = std::fabs(d_min_range_[a].apply(gyro_rate)) * kDMinGainFactor * config_.d_min_gain / kDMinSmoothHz;
			const double stick_factor = std::fabs(feedforward) * kDMinGainFactor * config_.d_min_gain * config_.d_min_advance / 100.0 / kDMinSmoothHz;
			const double factor = base + (1.0 - base) * std::max(gyro_factor, stick_factor);
			d_gain *= std::min(1.0, d_min_smooth_[a].apply(factor));
		}

		double p = kPScale * config_.p[a] * error;
		double ki = kIScale * config_.i[a];
		double iterm_error = error;
		if (a < 2) {
			// Anti-gravity: on a throttle punch, more P and I on roll and pitch.
			p *= 1.0 + anti_gravity_ / std::max(std::fabs(setpoint) / 50.0, 1.0) * config_.anti_gravity_p_gain / 100.0 * kAntiGravityPScale;
			ki += anti_gravity_ * kAntiGravityIScale;
			// I-term relax: while the setpoint is moving fast, stop integrating.
			if (config_.iterm_relax_cutoff_hz > 0.0) {
				const double moving = std::fabs(setpoint - relax_lpf_[a].apply(setpoint));
				iterm_error *= std::max(0.0, 1.0 - moving / kItermRelaxThresholdDegS);
			}
		} else {
			p = yaw_p_lpf_.apply(p);
		}

		iterm_[a] = std::clamp(iterm_[a] + ki * iterm_growth * dt * iterm_error, -config_.iterm_limit, config_.iterm_limit);
		const double d = kDScale * d_gain * gyro_rate * tpa_factor_;
		const double f = kFScale * config_.f[a] * feedforward;

		if (!stabilise || !armed_) {
			iterm_[a] = 0.0;
		}
		const double limit = a == 2 ? config_.pidsum_limit_yaw : config_.pidsum_limit;
		sum[a] = stabilise ? std::clamp(p + iterm_[a] + d + f, -limit, limit) : 0.0;

		telemetry_.setpoint_deg_s[a] = setpoint;
		telemetry_.gyro_deg_s[a] = gyro;
		telemetry_.p[a] = p;
		telemetry_.i[a] = iterm_[a];
		telemetry_.d[a] = d;
		telemetry_.f[a] = f;
		telemetry_.pid_sum[a] = sum[a];
	}

	// --- Throttle shaping; its side effects apply from the next step. ---
	double throttle = throttle_in;
	if (config_.throttle_boost > 0.0) {
		throttle = std::clamp(throttle + config_.throttle_boost * 0.1 * (throttle - throttle_boost_lpf_.apply(throttle)), 0.0, 1.0);
	}

	double throttle_change = std::fabs(throttle - prev_throttle_) * rate_hz_ * (1.0 - throttle) * (1.0 - throttle);
	if (throttle > prev_throttle_) {
		throttle_change *= (1.0 - throttle) * 0.5;
	}
	anti_gravity_ = anti_gravity_lpf_.apply(throttle_change) * config_.anti_gravity_gain;
	prev_throttle_ = throttle;

	tpa_factor_ = 1.0;
	if (config_.tpa_rate > 0.0 && config_.tpa_breakpoint < 1.0) {
		const double over = std::max(0.0, throttle - config_.tpa_breakpoint) / (1.0 - config_.tpa_breakpoint);
		tpa_factor_ = std::max(0.0, 1.0 - config_.tpa_rate / 100.0 * over);
	}

	// --- Mixer and motor output ---
	const double linear = config_.thrust_linear / 100.0;
	double mixer_throttle = throttle;
	if (linear > 0.0) {
		mixer_throttle /= 1.0 + (linear - 0.5 * linear * linear) * (1.0 - throttle) * (1.0 - throttle);
	}

	double mix_range = 0.0;
	std::array<double, kRotorCount> motors = mix(mixer_, mixer_throttle, sum[0] / 1000.0, sum[1] / 1000.0, sum[2] / 1000.0, config_.airmode, &mix_range);
	prev_mix_range_ = mix_range;

	for (double &m : motors) {
		if (!armed_) {
			m = 0.0;
			continue;
		}
		if (linear > 0.0) {
			m = std::min(1.0, m * (1.0 + linear * (1.0 - m) * (1.0 - m)));
		}
		m = config_.motor_idle + (config_.motor_output_limit - config_.motor_idle) * m;
	}

	telemetry_.throttle = throttle;
	telemetry_.mix_range = mix_range;
	telemetry_.roll_deg = attitude_deg[0];
	telemetry_.pitch_deg = attitude_deg[1];
	telemetry_.tilt_deg = tilt_deg;
	first_update_ = false;
	return motors;
}

} // namespace propwash
