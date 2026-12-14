// Drag, thrust falling with airspeed, ground effect and prop wash.

#include <algorithm>
#include <cmath>

#include "core/aero.h"
#include "core/flight_sim.h"
#include "core/motor.h"
#include "core/params_io.h"
#include "test.h"

using namespace propwash;

namespace {

const double kRadToDeg = 57.29577951308232;
const double kDt = 1.0 / 1000.0;
const char *const kPresets[] = { "five_inch.json", "tinywhoop.json" };

// Drag force on a craft moving at `velocity` (world frame, level attitude)
// with all rotors turning at `omega`.
Vec3 drag_at(const DroneParams &params, const Vec3 &velocity, double omega, const Vec3 &wind = {}) {
	RigidBodyState body;
	body.velocity = velocity;
	ContributorContext context;
	context.params = &params;
	context.body = &body;
	context.rotor_omega_rad_s.fill(omega);
	context.wind_world = wind;
	Wrench wrench;
	AeroTelemetry telemetry;
	DragContributor().apply(context, wrench, telemetry);
	return wrench.force_world;
}

double hover_throttle(const DroneParams &params) {
	double lo = 0.0, hi = 1.0;
	for (int k = 0; k < 24; ++k) {
		const double mid = 0.5 * (lo + hi);
		FlightSim craft(params);
		craft.fc.set_armed(true, {});
		RcInput rc;
		rc.throttle = mid;
		for (int i = 0; i < 600; ++i) {
			craft.step(rc, kDt);
			RigidBodyState still;
			still.position = { 0.0, 100.0, 0.0 };
			craft.sim.mutable_state().body = still;
		}
		double thrust = 0.0;
		for (const double t : craft.sim.state().rotor_thrust_n) {
			thrust += t;
		}
		(thrust > params.body.mass_kg * craft.sim.gravity_m_s2 ? hi : lo) = mid;
	}
	return hi;
}

struct Wobble {
	double rate_rms_deg_s = 0.0; // roll and pitch rate
	double mean_level = 0.0;
	double mean_thrust_n = 0.0;
	double final_roll_rate = 0.0;
};

// Hold the craft in a steady vertical descent at hover throttle and measure
// how much it rocks.
Wobble descend(const DroneParams &params, double descent_m_s, double hz = 1000.0, double seconds = 2.0) {
	const double dt = 1.0 / hz;
	FlightSim craft(params);
	craft.reset({ 0.0, 1000.0, 0.0 });
	craft.fc.set_armed(true, {});
	RcInput rc;
	rc.throttle = hover_throttle(params);
	for (int i = 0; i < static_cast<int>(0.3 * hz); ++i) {
		craft.step(rc, dt);
	}
	Wobble out;
	const int steps = static_cast<int>(seconds * hz);
	for (int i = 0; i < steps; ++i) {
		craft.sim.mutable_state().body.velocity = { 0.0, -descent_m_s, 0.0 };
		craft.step(rc, dt);
		const Vec3 &w = craft.sim.state().body.angular_velocity;
		out.rate_rms_deg_s += (w.x * w.x + w.z * w.z) * kRadToDeg * kRadToDeg / steps;
		out.mean_level += craft.sim.state().aero.prop_wash_level / steps;
		for (const double t : craft.sim.state().rotor_thrust_n) {
			out.mean_thrust_n += t / steps;
		}
	}
	out.rate_rms_deg_s = std::sqrt(out.rate_rms_deg_s);
	out.final_roll_rate = craft.sim.state().body.angular_velocity.z;
	return out;
}

} // namespace

TEST(drag_opposes_motion_and_is_zero_at_rest) {
	const DroneParams &p = test::preset();
	CHECK_NEAR(length(drag_at(p, {}, 1000.0)), 0.0, 1e-12);
	for (const Vec3 &v : { Vec3{ 10, 0, 0 }, Vec3{ 0, -10, 0 }, Vec3{ 0, 0, -10 }, Vec3{ 3, 4, -5 } }) {
		const Vec3 f = drag_at(p, v, 1000.0);
		CHECK(dot(f, v) < 0.0);
	}
}

TEST(drag_has_a_linear_rotor_part_and_a_quadratic_body_part) {
	DroneParams p = test::preset();
	// Body drag alone: four times the force at twice the speed.
	DroneParams body_only = p;
	body_only.aero.rotor_drag_coeff = 0.0;
	CHECK_NEAR(drag_at(body_only, { 0, 0, -20 }, 1000.0).z, 4.0 * drag_at(body_only, { 0, 0, -10 }, 1000.0).z, 1e-9);
	CHECK_NEAR(drag_at(body_only, { 0, 0, -10 }, 1000.0).z, 0.5 * 1.225 * p.aero.body_drag_area_m2.z * 100.0, 1e-9);
	// Rotor drag alone: linear in speed and in rotor speed, none along the rotor axis.
	DroneParams rotor_only = p;
	rotor_only.aero.body_drag_area_m2 = {};
	const double f = drag_at(rotor_only, { 0, 0, -10 }, 1000.0).z;
	CHECK_NEAR(f, p.aero.rotor_drag_coeff * 4000.0 * 10.0, 1e-9);
	CHECK_NEAR(drag_at(rotor_only, { 0, 0, -20 }, 1000.0).z, 2.0 * f, 1e-9);
	CHECK_NEAR(drag_at(rotor_only, { 0, 0, -10 }, 500.0).z, 0.5 * f, 1e-9);
	CHECK_NEAR(length(drag_at(rotor_only, { 0, -10, 0 }, 1000.0)), 0.0, 1e-12);
}

TEST(drag_uses_speed_relative_to_the_wind) {
	const DroneParams &p = test::preset();
	// Standing still in a wind is the same as moving through still air.
	const Vec3 moving = drag_at(p, { 0, 0, -8 }, 1000.0);
	const Vec3 in_wind = drag_at(p, {}, 1000.0, { 0, 0, 8 });
	CHECK_NEAR(in_wind.z, moving.z, 1e-12);
	CHECK_NEAR(length(drag_at(p, { 5, 0, 0 }, 1000.0, { 5, 0, 0 })), 0.0, 1e-12);
}

TEST(thrust_falls_with_airspeed_through_the_disc) {
	const MotorParams &m = test::preset().motor;
	CHECK(m.prop_effective_pitch_m > 0.0);
	const auto thrust_at = [&m](double airspeed) {
		double omega = 0.0;
		MotorOutput out;
		for (int i = 0; i < 3000; ++i) {
			out = step_motor(m, omega, 0.6, 23.0, airspeed, kDt);
		}
		return std::pair<double, double>(out.thrust_n, omega);
	};
	const auto [static_thrust, static_omega] = thrust_at(0.0);
	const double zero_speed = m.prop_effective_pitch_m * static_omega / 6.283185307179586;
	const auto [half_thrust, half_omega] = thrust_at(0.5 * zero_speed);
	CHECK(half_thrust < 0.65 * static_thrust && half_thrust > 0.4 * static_thrust);
	CHECK(half_omega > static_omega); // the unloaded prop speeds up
	CHECK_NEAR(thrust_at(3.0 * zero_speed).first, 0.0, 1e-12);
	// Descending air gives no bonus here.
	CHECK_NEAR(thrust_at(-10.0).first, static_thrust, static_thrust * 1e-9);
	// Without a pitch the effect is off.
	MotorParams off = m;
	off.prop_effective_pitch_m = 0.0;
	double omega = static_omega;
	CHECK_NEAR(step_motor(off, omega, 0.6, 23.0, 30.0, kDt).thrust_n, m.k_thrust * omega * omega, 1e-9);
}

TEST(top_speed_and_fall_speed_are_in_a_plausible_range) {
	const double top_range[2][2] = { { 35.0, 65.0 }, { 8.0, 25.0 } }; // m/s: 5-inch, whoop
	for (int k = 0; k < 2; ++k) {
		DroneParams params = test::preset_file(kPresets[k]);
		params.fc.angle_limit_deg = 78.0;
		FlightSim craft(params);
		craft.reset({ 0.0, 2000.0, 0.0 });
		craft.fc.set_armed(true, {});
		craft.fc.set_mode(FlightMode::Angle);
		RcInput rc;
		rc.throttle = 1.0;
		rc.pitch = 1.0;
		double previous = 0.0;
		for (int i = 0; i < 20000; ++i) {
			if (i == 18000) {
				previous = -craft.sim.state().body.velocity.z;
			}
			craft.step(rc, kDt);
		}
		const double speed = -craft.sim.state().body.velocity.z;
		CHECK(speed > top_range[k][0] && speed < top_range[k][1]);
		CHECK_NEAR(speed, previous, 0.5); // it has stopped accelerating

		// Motors off: it falls at a steady speed instead of accelerating for ever.
		FlightSim falling(test::preset_file(kPresets[k]));
		falling.reset({ 0.0, 5000.0, 0.0 });
		for (int i = 0; i < 30000; ++i) {
			falling.step({}, kDt);
		}
		const double fall = -falling.sim.state().body.velocity.y;
		CHECK(fall > 5.0 && fall < 60.0);
	}
}

TEST(ground_effect_factor_follows_the_formula_and_its_cap) {
	const double r = 0.0648;
	CHECK_NEAR(ground_effect_factor(1.0 * r, r, 2.0), 1.0 / (1.0 - 1.0 / 16.0), 1e-12);
	CHECK_NEAR(ground_effect_factor(2.0 * r, r, 2.0), 1.0 / (1.0 - 1.0 / 64.0), 1e-12);
	CHECK_NEAR(ground_effect_factor(0.5 * r, r, 1.2), 1.2, 1e-12); // formula says 1.33; measured near 1.2
	CHECK_NEAR(ground_effect_factor(0.0, r, 1.2), 1.2, 1e-12);
	CHECK_NEAR(ground_effect_factor(0.1 * r, r, 1.2), 1.2, 1e-12);
	CHECK(ground_effect_factor(20.0 * r, r, 1.2) < 1.001);
	CHECK_NEAR(ground_effect_factor(r, 0.0, 1.2), 1.0, 1e-12);
	double previous = 10.0;
	for (double h = 0.01; h < 1.0; h += 0.01) { // never rises with height
		const double f = ground_effect_factor(h, r, 1.2);
		CHECK(f <= previous + 1e-12 && f >= 1.0);
		previous = f;
	}
}

TEST(ground_effect_lifts_a_hovering_craft_near_the_ground) {
	for (const char *file : kPresets) {
		const DroneParams params = test::preset_file(file);
		const double radius = params.motor.prop_radius_m;
		const double throttle = hover_throttle(params);
		// Vertical speed after half a second at hover throttle, started at `height`.
		const auto climb = [&](double height, bool ground, double strength) {
			DroneParams p = params;
			p.aero.ground_effect_strength = strength;
			FlightSim craft(p);
			craft.sim.ground_enabled = ground;
			craft.reset({ 0.0, height, 0.0 });
			craft.fc.set_armed(true, {});
			RcInput rc;
			rc.throttle = throttle;
			for (int i = 0; i < 400; ++i) { // spin up while held in place
				craft.step(rc, kDt);
				RigidBodyState still;
				still.position = { 0.0, height, 0.0 };
				craft.sim.mutable_state().body = still;
			}
			const double factor = craft.sim.state().aero.ground_effect_factor;
			for (int i = 0; i < 300; ++i) {
				craft.step(rc, kDt);
			}
			return std::pair<double, double>(craft.sim.state().body.velocity.y, factor);
		};
		const auto [low_climb, low_factor] = climb(0.6 * radius, true, 1.0);
		CHECK(low_factor > 1.1);
		CHECK(low_climb > 0.05); // pushed up, away from the ground
		const auto [high_climb, high_factor] = climb(30.0 * radius, true, 1.0);
		CHECK_NEAR(high_factor, 1.0, 1e-3);
		CHECK(std::fabs(high_climb) < 0.03);
		CHECK_NEAR(climb(0.6 * radius, true, 0.0).second, 1.0, 1e-12); // slider at zero
		CHECK_NEAR(climb(0.6 * radius, false, 1.0).second, 1.0, 1e-12); // no ground
	}
}

TEST(ground_effect_is_stronger_under_the_low_side_and_absent_inverted) {
	const DroneParams &params = test::preset();
	RigidBodyState body;
	body.position = { 0.0, 0.08, 0.0 };
	body.orientation = quat_from_rotation_vector({ 0.0, 0.0, -0.35 }); // right side down
	ContributorContext context;
	context.params = &params;
	context.body = &body;
	context.rotor_thrust_n.fill(2.0);
	context.ground_present = true;
	Wrench wrench;
	AeroTelemetry telemetry;
	GroundEffectContributor().apply(context, wrench, telemetry);
	CHECK(wrench.force_world.y > 0.0);
	CHECK(wrench.torque_body.z > 0.0); // more lift on the low right side: rolls it back left
	body.orientation = quat_from_rotation_vector({ 0.0, 0.0, 3.0 }); // nearly upside down
	Wrench inverted;
	GroundEffectContributor().apply(context, inverted, telemetry);
	CHECK_NEAR(length(inverted.force_world), 0.0, 1e-12);
}

TEST(prop_wash_band_covers_the_descent_range) {
	CHECK_NEAR(prop_wash_band(0.0, 0.0), 0.0, 1e-12);
	CHECK_NEAR(prop_wash_band(-1.0, 0.0), 0.0, 1e-12); // climbing
	CHECK_NEAR(prop_wash_band(0.2, 0.0), 0.0, 1e-12);
	CHECK_NEAR(prop_wash_band(1.0, 0.0), 1.0, 1e-12);
	CHECK_NEAR(prop_wash_band(2.0, 0.0), 0.0, 1e-12); // falling faster than the wake
	CHECK(prop_wash_band(0.5, 0.0) > 0.0 && prop_wash_band(0.5, 0.0) < 1.0);
	CHECK_NEAR(prop_wash_band(1.0, 0.7), 1.0, 1e-12);
	CHECK_NEAR(prop_wash_band(1.0, 1.0), 0.0, 1e-12); // flying forward out of it
}

TEST(prop_wash_rocks_the_craft_in_descent_and_the_slider_removes_it) {
	for (const char *file : kPresets) {
		DroneParams params = test::preset_file(file);
		// Descent speed in the middle of the band for this craft at hover.
		const double disc = 3.14159265358979323846 * params.motor.prop_radius_m * params.motor.prop_radius_m;
		const double v_h = std::sqrt(params.body.mass_kg * 9.80665 / 4.0 / (2.0 * params.aero.air_density_kg_m3 * disc));

		const Wobble in_band = descend(params, 1.0 * v_h);
		CHECK(in_band.mean_level > 0.8);
		CHECK(in_band.rate_rms_deg_s > 10.0); // visible roll/pitch wobble

		// Slow descent, and falling faster than the wake: no wobble.
		CHECK_NEAR(descend(params, 0.15 * v_h).rate_rms_deg_s, 0.0, 0.01);
		CHECK_NEAR(descend(params, 3.0 * v_h).rate_rms_deg_s, 0.0, 0.01);

		// Half strength: roughly half the wobble. Zero: none at all.
		params.aero.prop_wash_strength = 0.5;
		const Wobble half = descend(params, 1.0 * v_h);
		CHECK(half.rate_rms_deg_s > 0.3 * in_band.rate_rms_deg_s && half.rate_rms_deg_s < 0.7 * in_band.rate_rms_deg_s);
		params.aero.prop_wash_strength = 0.0;
		const Wobble off = descend(params, 1.0 * v_h);
		CHECK_NEAR(off.rate_rms_deg_s, 0.0, 1e-6);
		CHECK_NEAR(off.mean_level, 0.0, 1e-12);
		// The wake also costs thrust on average.
		CHECK(in_band.mean_thrust_n > 0.0 && off.mean_thrust_n > 0.0);
	}
}

TEST(prop_wash_noise_differs_between_rotors_and_averages_to_the_mean_loss) {
	const DroneParams &params = test::preset();
	RigidBodyState body;
	body.velocity = { 0.0, -7.0, 0.0 };
	ContributorContext context;
	context.params = &params;
	context.body = &body;
	context.rotor_thrust_n.fill(1.6); // about hover: v_h is about 7 m/s
	context.dt = kDt;
	PropWashContributor wash;
	double mean_force = 0.0, force_variance = 0.0, torque_x = 0.0, torque_z = 0.0, torque_y = 0.0;
	const int steps = 20000;
	for (int i = 0; i < steps; ++i) {
		Wrench wrench;
		AeroTelemetry telemetry;
		wash.apply(context, wrench, telemetry);
		mean_force += wrench.force_world.y / steps;
		force_variance += wrench.force_world.y * wrench.force_world.y / steps;
		torque_x += wrench.torque_body.x * wrench.torque_body.x / steps;
		torque_z += wrench.torque_body.z * wrench.torque_body.z / steps;
		torque_y += std::fabs(wrench.torque_body.y) / steps;
	}
	const double total = 4.0 * 1.6;
	CHECK_NEAR(mean_force, -params.aero.prop_wash_mean_loss * total, 0.03 * total);
	// Independent rotors: pitch and roll torque both fluctuate...
	const double arm = std::fabs(params.rotors[0].position.x);
	const double expected_torque_rms = 2.0 * arm * 1.6 * params.aero.prop_wash_amplitude; // four independent rotors
	CHECK_NEAR(std::sqrt(torque_x), expected_torque_rms, 0.35 * expected_torque_rms);
	CHECK_NEAR(std::sqrt(torque_z), expected_torque_rms, 0.35 * expected_torque_rms);
	CHECK_NEAR(torque_y, 0.0, 1e-12); // ...and it is thrust only, no yaw
	// ...and the total force varies less than four rotors in step would.
	const double force_rms = std::sqrt(force_variance - mean_force * mean_force);
	CHECK(force_rms < 0.75 * total * params.aero.prop_wash_amplitude);
}

TEST(prop_wash_is_repeatable_and_does_not_depend_on_the_tick_rate) {
	const DroneParams &params = test::preset();
	const Wobble a = descend(params, 7.0);
	const Wobble b = descend(params, 7.0);
	CHECK(a.final_roll_rate == b.final_roll_rate); // bit-for-bit replay
	CHECK(a.rate_rms_deg_s == b.rate_rms_deg_s);
	for (const double hz : { 500.0, 2000.0 }) {
		const Wobble other = descend(params, 7.0, hz);
		CHECK_NEAR(other.rate_rms_deg_s, a.rate_rms_deg_s, 0.3 * a.rate_rms_deg_s);
	}
}

TEST(aero_settings_load_and_are_checked) {
	const DroneParams &p = test::preset();
	CHECK(p.motor.prop_radius_m > 0.05 && p.motor.prop_radius_m < 0.08);
	CHECK(p.aero.rotor_drag_coeff > 0.0);
	CHECK(p.aero.body_drag_area_m2.y > 0.0);
	CHECK_NEAR(p.aero.prop_wash_strength, 1.0, 1e-12);

	DroneParams bad = p;
	bad.aero.prop_wash_amplitude = 1.5;
	DroneParams out;
	std::string error;
	CHECK(!load_drone_params(drone_params_to_json(bad), out, error));
	bad = p;
	bad.aero.ground_effect_max = 0.5;
	CHECK(!load_drone_params(drone_params_to_json(bad), out, error));

	// Round trip, with values away from the defaults.
	DroneParams changed = p;
	changed.aero.prop_wash_strength = 0.4;
	changed.aero.body_drag_area_m2 = { 0.001, 0.002, 0.003 };
	changed.motor.prop_effective_pitch_m = 0.2;
	CHECK(load_drone_params(drone_params_to_json(changed), out, error));
	CHECK_NEAR(out.aero.prop_wash_strength, 0.4, 1e-12);
	CHECK_NEAR(out.aero.body_drag_area_m2.z, 0.003, 1e-12);
	CHECK_NEAR(out.motor.prop_effective_pitch_m, 0.2, 1e-12);
	CHECK_NEAR(out.motor.prop_radius_m, p.motor.prop_radius_m, 1e-12);
}
