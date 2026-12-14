#include <algorithm>
#include <memory>

#include "core/filters.h"
#include "core/flight_controller.h"
#include "core/flight_sim.h"
#include "core/params_io.h"
#include "core/rates.h"
#include "test.h"

using namespace propwash;

namespace {

const double kTwoPi = 6.283185307179586;
const double kRadToDeg = 57.29577951308232;
const double kRates[] = { 500.0, 1000.0, 2000.0, 4000.0 };

using Commands = std::array<double, kRotorCount>;

FlightController make_fc(const FcConfig &config) {
	return FlightController(config, build_mixer(test::preset().rotors));
}

// A config with every extra switched off, so one term can be tested alone.
FcConfig bare_config() {
	FcConfig c = test::preset().fc;
	c.rx_rate_hz = 0.0; // sticks sampled every step
	c.p = c.i = c.d = c.d_min = c.f = { 0, 0, 0 };
	c.anti_gravity_gain = 0.0;
	c.tpa_rate = 0.0;
	c.throttle_boost = 0.0;
	c.iterm_relax_cutoff_hz = 0.0;
	return c;
}

// Amplitude of a filter's output for a unit sine at `hz`, sampled at 20 kHz.
template <typename Filter>
double gain_at(Filter filter, double hz, double cutoff_hz) {
	const double dt = 1.0 / 20000.0;
	filter.set_cutoff(cutoff_hz, dt);
	double peak = 0.0;
	for (int i = 0; i < 40000; ++i) {
		const double y = filter.apply(std::sin(kTwoPi * hz * i * dt));
		if (i > 20000) {
			peak = std::max(peak, std::fabs(y));
		}
	}
	return peak;
}

double roll_rate_deg_s(const FlightSim &craft) {
	return -craft.sim.state().body.angular_velocity.z * kRadToDeg;
}

// Hover throttle for the preset with the flight controller in the loop.
double hover_throttle() {
	static double cached = -1.0;
	if (cached >= 0.0) {
		return cached;
	}
	double lo = 0.0;
	double hi = 1.0;
	for (int i = 0; i < 30; ++i) {
		const double mid = 0.5 * (lo + hi);
		FlightSim craft(test::preset());
		craft.fc.set_armed(true, {});
		RcInput rc;
		rc.throttle = mid;
		for (int s = 0; s < 500; ++s) {
			craft.step(rc, 0.002);
		}
		double thrust = 0.0;
		for (double t : craft.sim.state().rotor_thrust_n) {
			thrust += t;
		}
		(thrust > test::preset().body.mass_kg * craft.sim.gravity_m_s2 ? hi : lo) = mid;
	}
	cached = 0.5 * (lo + hi);
	return cached;
}

class ConstantTorque : public ForceContributor {
public:
	Vec3 torque;
	void apply(const ContributorContext &, Wrench &wrench, AeroTelemetry &) override { wrench.torque_body += torque; }
};

} // namespace

TEST(filters_have_unit_dc_gain_and_minus_3db_at_cutoff) {
	const double minus_3db = 0.7071;
	CHECK_NEAR(gain_at(Pt1{}, 100.0, 100.0), minus_3db, 0.02);
	CHECK_NEAR(gain_at(Pt2{}, 100.0, 100.0), minus_3db, 0.02);
	CHECK_NEAR(gain_at(Pt3{}, 100.0, 100.0), minus_3db, 0.02);
	// Higher orders roll off faster above the cutoff.
	CHECK(gain_at(Pt3{}, 400.0, 100.0) < gain_at(Pt2{}, 400.0, 100.0));
	CHECK(gain_at(Pt2{}, 400.0, 100.0) < gain_at(Pt1{}, 400.0, 100.0));

	Pt3 f;
	f.set_cutoff(50.0, 0.001);
	double y = 0.0;
	for (int i = 0; i < 2000; ++i) {
		y = f.apply(3.0);
	}
	CHECK_NEAR(y, 3.0, 1e-9);
}

TEST(rates_actual) {
	// Betaflight 4.5 default: 70 deg/s centre sensitivity, 670 deg/s max.
	CHECK_NEAR(apply_rates(RatesType::Actual, 1.0, 7, 67, 0), 670.0, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::Actual, 0.5, 7, 67, 0), 185.0, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::Actual, -0.5, 7, 67, 0), -185.0, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::Actual, 0.01, 7, 67, 0), 0.76, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::Actual, 0.5, 7, 67, 50), 114.6875, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::Actual, 1.0, 7, 67, 50), 670.0, 1e-9); // expo never moves the ends
	CHECK_NEAR(apply_rates(RatesType::Actual, 5.0, 7, 67, 0), 670.0, 1e-9); // input is clamped
}

TEST(rates_betaflight) {
	CHECK_NEAR(apply_rates(RatesType::Betaflight, 1.0, 100, 70, 0), 200.0 / 0.3, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::Betaflight, 0.5, 100, 70, 0), 100.0 / 0.65, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::Betaflight, 0.5, 100, 70, 20), 82.5 / 0.65, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::Betaflight, -1.0, 100, 70, 20), -200.0 / 0.3, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::Betaflight, 0.5, 100, 0, 0), 100.0, 1e-9); // no super rate: linear
	CHECK_NEAR(apply_rates(RatesType::Betaflight, 0.1, 250, 0, 0), 195.4, 1e-9); // rc rate above 2.0 steepens
	CHECK_NEAR(apply_rates(RatesType::Betaflight, 1.0, 100, 100, 0), 20000.0, 1e-6); // super rate is kept finite
}

TEST(rates_kiss_raceflight_quick) {
	CHECK_NEAR(apply_rates(RatesType::Kiss, 1.0, 100, 70, 0), 200.0 / 0.3, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::Kiss, 0.5, 100, 70, 0), 100.0 / 0.65, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::Kiss, 1.0, 200, 90, 0), 1998.0, 1e-9); // limited

	CHECK_NEAR(apply_rates(RatesType::RaceFlight, 1.0, 37, 80, 0), 666.0, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::RaceFlight, 0.5, 37, 80, 0), 259.0, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::RaceFlight, 0.5, 37, 80, 50), 161.875, 1e-9);

	CHECK_NEAR(apply_rates(RatesType::Quick, 1.0, 100, 67, 0), 670.0, 1e-9);
	CHECK_NEAR(apply_rates(RatesType::Quick, 0.5, 100, 67, 0), 100.0 / (1.0 - 0.5 * 2.35 / 3.35), 1e-9);
	CHECK_NEAR(apply_rates(RatesType::Quick, 0.01, 100, 67, 0), 2.0, 0.02); // 200 deg/s per unit at centre
}

TEST(rates_are_odd_functions) {
	const RatesType types[] = { RatesType::Betaflight, RatesType::Actual, RatesType::Kiss, RatesType::RaceFlight, RatesType::Quick };
	const double params[][3] = { { 100, 70, 20 }, { 7, 67, 30 }, { 100, 70, 20 }, { 37, 80, 30 }, { 100, 67, 30 } };
	for (int t = 0; t < 5; ++t) {
		double previous = 0.0;
		for (double x = 0.1; x <= 1.0001; x += 0.1) {
			const double up = apply_rates(types[t], x, params[t][0], params[t][1], params[t][2]);
			const double down = apply_rates(types[t], -x, params[t][0], params[t][1], params[t][2]);
			CHECK_NEAR(up, -down, 1e-9);
			CHECK(up > previous); // more stick, more rate
			previous = up;
		}
		CHECK(apply_rates(types[t], 0.0, params[t][0], params[t][1], params[t][2]) == 0.0);
	}
}

TEST(fc_disarmed_gives_no_motor_output) {
	FlightController fc = make_fc(test::preset().fc);
	RcInput rc;
	rc.throttle = 0.6;
	rc.roll = 1.0;
	for (int i = 0; i < 100; ++i) {
		for (double m : fc.update(rc, {}, 0.002)) {
			CHECK(m == 0.0);
		}
	}
}

TEST(fc_arming_needs_low_throttle) {
	FlightController fc = make_fc(test::preset().fc);
	RcInput rc;
	rc.throttle = 0.5;
	CHECK(!fc.set_armed(true, rc));
	CHECK(!fc.armed());
	rc.throttle = 0.0;
	CHECK(fc.set_armed(true, rc));
	CHECK(fc.armed());
	rc.throttle = 0.9;
	CHECK(!fc.set_armed(false, rc)); // disarming always works
	CHECK(!fc.armed());
}

TEST(fc_armed_motors_idle_at_zero_throttle) {
	FlightController fc = make_fc(test::preset().fc);
	fc.set_armed(true, {});
	Commands m{};
	for (int i = 0; i < 50; ++i) {
		m = fc.update({}, {}, 0.002);
	}
	for (double v : m) {
		CHECK_NEAR(v, test::preset().fc.motor_idle, 1e-9);
	}
}

TEST(fc_setpoint_follows_the_rate_curve) {
	FlightController fc = make_fc(test::preset().fc);
	fc.set_armed(true, {});
	RcInput rc;
	rc.roll = 0.5;
	rc.pitch = 0.5; // stick forward
	rc.yaw = -1.0;
	for (int i = 0; i < 500; ++i) {
		fc.update(rc, {}, 0.002);
	}
	CHECK_NEAR(fc.telemetry().setpoint_deg_s[0], 185.0, 1e-6);
	CHECK_NEAR(fc.telemetry().setpoint_deg_s[1], -185.0, 1e-6); // nose down
	CHECK_NEAR(fc.telemetry().setpoint_deg_s[2], -670.0, 1e-6);
	CHECK_NEAR(fc.max_rate_deg_s(0), 670.0, 1e-9);
}

TEST(fc_deadband_ignores_small_stick_offsets) {
	FcConfig c = test::preset().fc;
	c.deadband = 0.1;
	FlightController fc = make_fc(c);
	RcInput rc;
	rc.roll = 0.08;
	for (int i = 0; i < 200; ++i) {
		fc.update(rc, {}, 0.002);
	}
	CHECK(fc.telemetry().setpoint_deg_s[0] == 0.0);
	rc.roll = 1.0;
	for (int i = 0; i < 500; ++i) {
		fc.update(rc, {}, 0.002);
	}
	CHECK_NEAR(fc.telemetry().setpoint_deg_s[0], 670.0, 1e-6); // full stick still reaches full rate
}

TEST(fc_receiver_rate_delays_stick_changes) {
	FcConfig c = test::preset().fc;
	c.rx_rate_hz = 50.0; // a frame every 20 ms
	FlightController fc = make_fc(c);
	RcInput rc;
	const double dt = 0.001;
	fc.update(rc, {}, dt); // frame at step 0
	rc.roll = 1.0;
	for (int i = 1; i < 19; ++i) {
		fc.update(rc, {}, dt);
		CHECK(fc.telemetry().setpoint_deg_s[0] == 0.0); // not delivered yet
	}
	for (int i = 0; i < 10; ++i) {
		fc.update(rc, {}, dt);
	}
	CHECK(fc.telemetry().setpoint_deg_s[0] > 0.0);
}

TEST(fc_p_term_pushes_towards_the_setpoint) {
	FcConfig c = bare_config();
	c.p = { 45, 47, 45 };
	FlightController fc = make_fc(c);
	fc.set_armed(true, {});
	RcInput rc;
	rc.throttle = 0.3;
	rc.roll = 0.2; // roll right
	Commands m{};
	for (int i = 0; i < 200; ++i) {
		m = fc.update(rc, {}, 0.002);
	}
	// Preset order: 1 rear right, 2 front right, 3 rear left, 4 front left.
	CHECK(m[2] > m[0] && m[3] > m[1]); // left side up
	CHECK_NEAR(m[2] - m[0], m[3] - m[1], 1e-12);
	// P = 0.032029 * 45 * error, error = setpoint (gyro is zero).
	CHECK_NEAR(fc.telemetry().p[0], 0.032029 * 45 * fc.telemetry().setpoint_deg_s[0], 1e-9);
	CHECK_NEAR(fc.telemetry().pid_sum[1], 0.0, 1e-12);
}

TEST(fc_d_term_acts_on_the_gyro_not_the_stick) {
	FcConfig c = bare_config();
	c.d = { 40, 46, 0 };
	FlightController fc = make_fc(c);
	fc.set_armed(true, {});
	RcInput rc;
	rc.throttle = 0.3;
	rc.roll = 1.0;
	for (int i = 0; i < 200; ++i) {
		fc.update(rc, {}, 0.002); // stick step, gyro still
		CHECK(fc.telemetry().d[0] == 0.0);
	}
	// Gyro accelerating into a right roll: D opposes it.
	double roll_rad_s = 0.0;
	for (int i = 0; i < 200; ++i) {
		roll_rad_s += 0.01;
		fc.update(rc, { 0.0, 0.0, -roll_rad_s }, 0.002);
	}
	CHECK(fc.telemetry().d[0] < -1.0);
}

TEST(fc_i_term_accumulates_and_is_limited) {
	FcConfig c = bare_config();
	c.i = { 80, 84, 80 };
	FlightController fc = make_fc(c);
	fc.set_armed(true, {});
	RcInput rc;
	rc.throttle = 0.3;
	rc.roll = 0.05;
	for (int i = 0; i < 500; ++i) { // 1 s
		fc.update(rc, {}, 0.002);
	}
	const double setpoint = fc.telemetry().setpoint_deg_s[0];
	// I = 0.244381 * 80 * error * time (the first few ms have a smaller error).
	CHECK_NEAR(fc.telemetry().i[0], 0.244381 * 80 * setpoint * 1.0, 0.02 * 0.244381 * 80 * setpoint);
	for (int i = 0; i < 20000; ++i) {
		fc.update(rc, {}, 0.002);
		CHECK(fc.telemetry().i[0] <= c.iterm_limit + 1e-9);
	}
	CHECK_NEAR(fc.telemetry().i[0], c.iterm_limit, 1e-6);
}

TEST(fc_i_term_stops_growing_when_the_mixer_is_saturated) {
	FcConfig c = bare_config();
	c.p = { 200, 200, 200 };
	c.i = { 80, 84, 80 };
	c.pidsum_limit = 1000.0;
	FlightController fc = make_fc(c);
	fc.set_armed(true, {});
	RcInput rc;
	rc.throttle = 0.5;
	rc.roll = 1.0; // 670 deg/s error: P alone asks for more than the motors have
	for (int i = 0; i < 500; ++i) {
		fc.update(rc, {}, 0.002);
	}
	CHECK(fc.telemetry().mix_range > 1.0);
	// Without the windup guard this would be at the 400 limit after a second.
	CHECK(fc.telemetry().i[0] < 50.0);
}

TEST(fc_i_term_relax_holds_i_while_the_stick_moves) {
	double iterm[2] = {};
	for (int relaxed = 0; relaxed < 2; ++relaxed) {
		FcConfig c = bare_config();
		c.i = { 80, 84, 80 };
		c.iterm_relax_cutoff_hz = relaxed ? 15.0 : 0.0;
		FlightController fc = make_fc(c);
		fc.set_armed(true, {});
		RcInput rc;
		rc.throttle = 0.3;
		for (int i = 0; i < 50; ++i) { // a fast flick: full roll in 50 ms, held for 50 ms
			rc.roll = std::min(1.0, (i + 1) / 25.0);
			fc.update(rc, {}, 0.002);
			if (i == 24) {
				iterm[relaxed] = fc.telemetry().i[0]; // at the end of the stick movement
			}
		}
	}
	CHECK(iterm[0] > 100.0);
	CHECK(iterm[1] < iterm[0] * 0.25);
}

TEST(fc_feedforward_leads_stick_movement) {
	FcConfig c = bare_config();
	c.f = { 120, 125, 120 };
	c.rx_rate_hz = 250.0;
	FlightController fc = make_fc(c);
	fc.set_armed(true, {});
	RcInput rc;
	rc.throttle = 0.3;
	double peak = 0.0;
	for (int i = 0; i < 100; ++i) { // stick sweeps right over 0.1 s
		rc.roll = 0.5 * (i + 1) / 100.0;
		fc.update(rc, {}, 0.001);
		peak = std::max(peak, fc.telemetry().f[0]);
	}
	CHECK(peak > 5.0);
	for (int i = 0; i < 300; ++i) { // stick held: feedforward dies away
		fc.update(rc, {}, 0.001);
	}
	CHECK_NEAR(fc.telemetry().f[0], 0.0, 0.01);
}

TEST(fc_tpa_reduces_d_at_high_throttle) {
	double d_term[2] = {};
	for (int high = 0; high < 2; ++high) {
		FcConfig c = bare_config();
		c.d = { 40, 46, 0 };
		c.tpa_rate = 65.0;
		c.tpa_breakpoint = 0.35;
		// Fixed filters, so only TPA differs between the two throttles.
		c.dterm_lpf1_min_hz = c.dterm_lpf1_max_hz = 150.0;
		c.gyro_lpf1_min_hz = c.gyro_lpf1_max_hz = 500.0;
		FlightController fc = make_fc(c);
		fc.set_armed(true, {});
		RcInput rc;
		fc.update(rc, {}, 0.0005);
		rc.throttle = high ? 1.0 : 0.2;
		double roll_rad_s = 0.0;
		for (int i = 0; i < 2000; ++i) {
			roll_rad_s += 0.005;
			fc.update(rc, { 0.0, 0.0, -roll_rad_s }, 0.0005);
		}
		d_term[high] = fc.telemetry().d[0];
	}
	CHECK(d_term[0] < 0.0);
	CHECK_NEAR(d_term[1] / d_term[0], 0.35, 0.01); // 65% off at full throttle
}

TEST(fc_gains_do_not_depend_on_the_loop_rate) {
	double iterm[2] = {};
	double p_term[2] = {};
	const double rates[2] = { 500.0, 4000.0 };
	for (int n = 0; n < 2; ++n) {
		FcConfig c = bare_config();
		c.p = { 45, 47, 45 };
		c.i = { 80, 84, 80 };
		FlightController fc = make_fc(c);
		fc.set_armed(true, {});
		RcInput rc;
		rc.throttle = 0.3;
		rc.roll = 0.05;
		for (int i = 0; i < static_cast<int>(rates[n]); ++i) { // 1 s
			fc.update(rc, {}, 1.0 / rates[n]);
		}
		iterm[n] = fc.telemetry().i[0];
		p_term[n] = fc.telemetry().p[0];
	}
	CHECK_NEAR(iterm[0], iterm[1], iterm[1] * 0.01);
	CHECK_NEAR(p_term[0], p_term[1], 1e-6);
}

TEST(flight_holds_a_hover_hands_off) {
	const double throttle = hover_throttle();
	CHECK(throttle > 0.1 && throttle < 0.4);
	for (double hz : kRates) {
		FlightSim craft(test::preset());
		craft.reset({ 0.0, 10.0, 0.0 });
		craft.fc.set_armed(true, {});
		RcInput rc;
		rc.throttle = throttle;
		for (int i = 0; i < static_cast<int>(3.0 * hz); ++i) {
			craft.step(rc, 1.0 / hz);
		}
		const RigidBodyState &body = craft.sim.state().body;
		CHECK_NEAR(length(body.angular_velocity), 0.0, 1e-6);
		CHECK_NEAR(body.orientation.w, 1.0, 1e-9);
		CHECK(std::fabs(body.velocity.y) < 2.0);
	}
}

TEST(flight_tracks_a_roll_rate_command_on_stock_gains) {
	const double throttle = hover_throttle();
	for (double hz : kRates) {
		FlightSim craft(test::preset());
		craft.reset({ 0.0, 50.0, 0.0 });
		craft.fc.set_armed(true, {});
		RcInput rc;
		rc.throttle = throttle;
		double peak = 0.0;
		double reached_at = -1.0;
		double late_min = 1e9;
		double late_max = -1e9;
		const int steps = static_cast<int>(1.5 * hz);
		for (int i = 0; i < steps; ++i) {
			const double t = i / hz;
			// Stick moves to half deflection over 50 ms, as a thumb would.
			rc.roll = 0.5 * std::clamp((t - 0.5) / 0.05, 0.0, 1.0);
			craft.step(rc, 1.0 / hz);
			const double rate = roll_rate_deg_s(craft);
			peak = std::max(peak, rate);
			if (reached_at < 0.0 && rate >= 0.9 * 185.0) {
				reached_at = t - 0.5;
			}
			if (t > 1.2) {
				late_min = std::min(late_min, rate);
				late_max = std::max(late_max, rate);
			}
		}
		CHECK(reached_at > 0.0 && reached_at < 0.12); // 90% of the commanded rate within 120 ms
		CHECK(peak < 185.0 * 1.2); // under 20% overshoot
		CHECK_NEAR(late_min, 185.0, 2.0); // settled, not oscillating
		CHECK_NEAR(late_max, 185.0, 2.0);
		// A pure roll: nothing leaks into the other axes.
		CHECK_NEAR(craft.sim.state().body.angular_velocity.x, 0.0, 1e-6);
		CHECK_NEAR(craft.sim.state().body.angular_velocity.y, 0.0, 1e-6);
	}
}

TEST(flight_stick_directions) {
	const double throttle = hover_throttle();
	for (int axis = 0; axis < 3; ++axis) {
		FlightSim craft(test::preset());
		craft.reset({ 0.0, 50.0, 0.0 });
		craft.fc.set_armed(true, {});
		RcInput rc;
		rc.throttle = throttle;
		for (int i = 0; i < 250; ++i) {
			craft.step(rc, 0.002);
		}
		(axis == 0 ? rc.roll : axis == 1 ? rc.pitch : rc.yaw) = 0.3;
		for (int i = 0; i < 250; ++i) {
			craft.step(rc, 0.002);
		}
		const Vec3 w = craft.sim.state().body.angular_velocity * kRadToDeg;
		const double expected = apply_rates(RatesType::Actual, 0.3, 7, 67, 0);
		if (axis == 0) {
			CHECK_NEAR(-w.z, expected, 3.0); // stick right: roll right
		} else if (axis == 1) {
			CHECK_NEAR(-w.x, expected, 3.0); // stick forward: nose down
		} else {
			CHECK_NEAR(-w.y, expected, 3.0); // stick right: nose right
		}
	}
}

TEST(flight_rejects_a_steady_disturbance) {
	FlightSim craft(test::preset());
	auto push = std::make_unique<ConstantTorque>();
	push->torque = { 0.0, 0.0, -0.05 }; // steady roll-right torque, N*m
	craft.sim.add_contributor(std::move(push));
	craft.reset({ 0.0, 50.0, 0.0 });
	craft.fc.set_armed(true, {});
	RcInput rc;
	rc.throttle = hover_throttle();
	for (int i = 0; i < 1000; ++i) { // 2 s
		craft.step(rc, 0.002);
	}
	CHECK_NEAR(roll_rate_deg_s(craft), 0.0, 0.5); // the I-term has taken up the load
	CHECK(craft.fc.telemetry().i[0] < -5.0);
}

TEST(flight_airmode_keeps_control_at_zero_throttle) {
	for (int airmode = 0; airmode < 2; ++airmode) {
		DroneParams params = test::vacuum_preset(); // falling: no wake to rock it
		params.fc.airmode = airmode == 1;
		FlightSim craft(params);
		craft.reset({ 0.0, 100.0, 0.0 });
		craft.fc.set_armed(true, {});
		RcInput rc;
		rc.roll = 0.5;
		for (int i = 0; i < 250; ++i) {
			craft.step(rc, 0.002);
		}
		if (airmode) {
			CHECK_NEAR(roll_rate_deg_s(craft), 185.0, 10.0);
		} else {
			CHECK_NEAR(roll_rate_deg_s(craft), 0.0, 1e-6);
		}
	}
}

TEST(flight_disarm_stops_the_motors) {
	FlightSim craft(test::preset());
	craft.reset({ 0.0, 50.0, 0.0 });
	craft.fc.set_armed(true, {});
	RcInput rc;
	rc.throttle = hover_throttle();
	for (int i = 0; i < 500; ++i) {
		craft.step(rc, 0.002);
	}
	CHECK(craft.sim.state().rotor_omega_rad_s[0] > 500.0);
	craft.fc.set_armed(false, rc);
	for (int i = 0; i < 1000; ++i) {
		craft.step(rc, 0.002);
	}
	CHECK(craft.sim.state().rotor_omega_rad_s[0] < 5.0);
	CHECK(craft.sim.state().body.velocity.y < -10.0);
}

TEST(flight_controller_substeps_run_on_one_gyro_sample) {
	DroneParams params = test::preset();
	params.fc.steps_per_physics_step = 4; // controller at 4 kHz, physics at 1 kHz
	FlightSim craft(params);
	craft.reset({ 0.0, 50.0, 0.0 });
	craft.fc.set_armed(true, {});
	RcInput rc;
	rc.throttle = hover_throttle();
	for (int i = 0; i < 1500; ++i) {
		rc.roll = i > 500 ? 0.5 : 0.0;
		craft.step(rc, 0.001);
	}
	CHECK_NEAR(roll_rate_deg_s(craft), 185.0, 2.0);
}

TEST(params_loader_reads_and_checks_the_tune) {
	const FcConfig &c = test::preset().fc;
	CHECK(c.rates_type == RatesType::Actual);
	CHECK_NEAR(c.p[1], 47.0, 1e-12);
	CHECK_NEAR(c.d_min[0], 30.0, 1e-12);
	CHECK_NEAR(c.motor_idle, 0.055, 1e-12);

	// A minimal valid preset, then the same with a bad tune value.
	const std::string head = "{\"body\":{\"mass_kg\":0.5,\"inertia_diag_kg_m2\":[0.01,0.01,0.01]},"
							 "\"rotors\":[{\"position_m\":[1,0,1],\"spin\":-1},{\"position_m\":[1,0,-1],\"spin\":1},"
							 "{\"position_m\":[-1,0,1],\"spin\":1},{\"position_m\":[-1,0,-1],\"spin\":-1}],"
							 "\"motor\":{\"kv_rpm_per_volt\":1000,\"resistance_ohm\":0.1,\"rotor_inertia_kg_m2\":1e-5,"
							 "\"k_thrust\":1e-6,\"k_torque\":1e-8},"
							 "\"battery\":{\"cells\":4,\"capacity_ah\":1.0,\"pack_resistance_ohm\":0.01,"
							 "\"ocv_soc\":[0,1],\"ocv_volts_per_cell\":[3.3,4.2]}";
	DroneParams out;
	std::string error;
	CHECK(load_drone_params(head + "}", out, error));
	CHECK(out.fc.p[0] == 45.0); // defaults when the tune is left out
	CHECK(load_drone_params(head + ",\"flight_controller\":{\"p\":[60,62,50],\"rates_type\":\"betaflight\"}}", out, error));
	CHECK(out.fc.p[1] == 62.0);
	CHECK(out.fc.rates_type == RatesType::Betaflight);
	CHECK(!load_drone_params(head + ",\"flight_controller\":{\"rates_type\":\"warp\"}}", out, error));
	CHECK(!load_drone_params(head + ",\"flight_controller\":{\"p\":[60,62]}}", out, error));
	CHECK(!load_drone_params(head + ",\"flight_controller\":{\"motor_idle\":1.5}}", out, error));
}
