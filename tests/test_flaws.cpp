// Imperfections: level error, gyro offset and noise, motor and balance
// mismatch, gusts. See core/flaws.h.

#include <algorithm>
#include <cmath>
#include <string>

#include "core/flaws.h"
#include "core/flight_sim.h"
#include "core/params_io.h"
#include "test.h"

using namespace propwash;

namespace {

const double kRadToDeg = 57.29577951308232;
const double kDt = 1.0 / 1000.0;

// Stick throttle at which the craft hovers, found with the controller in the loop.
double hover_throttle(DroneParams params) {
	params.flaws.strength = 0.0;
	double lo = 0.0, hi = 1.0;
	for (int k = 0; k < 24; ++k) {
		const double mid = 0.5 * (lo + hi);
		FlightSim craft(params);
		craft.fc.set_armed(true, {});
		RcInput rc;
		rc.throttle = mid;
		for (int i = 0; i < 600; ++i) {
			craft.step(rc, kDt);
			craft.sim.mutable_state().body = RigidBodyState{};
		}
		double thrust = 0.0;
		for (const double t : craft.sim.state().rotor_thrust_n) {
			thrust += t;
		}
		(thrust > params.body.mass_kg * craft.sim.gravity_m_s2 ? hi : lo) = mid;
	}
	return hi;
}

// The 5-inch in a vacuum with every imperfection's size at zero and the
// strength at 1: a test switches on the one it is about.
DroneParams clean() {
	DroneParams params = test::vacuum_preset();
	params.flaws = FlawParams{};
	params.flaws.strength = 1.0;
	return params;
}

// Armed, high in the air, hands off at hover throttle.
struct Flight {
	Flight(const DroneParams &params, FlightMode mode, std::uint64_t seed) :
			craft(params) {
		craft.reset({ 0.0, 200.0, 0.0 }, seed);
		craft.fc.set_armed(true, {});
		craft.fc.set_mode(mode);
		rc.throttle = hover_throttle(params);
	}

	void run(double seconds) {
		for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) {
			craft.step(rc, kDt);
			max_tilt_deg = std::max(max_tilt_deg, tilt_deg());
		}
	}

	// The real tilt, whatever the controller believes.
	double tilt_deg() const {
		const Vec3 up = rotate(craft.sim.state().body.orientation, { 0.0, 1.0, 0.0 });
		return std::acos(std::clamp(up.y, -1.0, 1.0)) * kRadToDeg;
	}

	double drift_m() const {
		const Vec3 &p = craft.sim.state().body.position;
		return std::hypot(p.x, p.z);
	}

	FlightSim craft;
	RcInput rc;
	double max_tilt_deg = 0.0;
};

} // namespace

TEST(flaw_draws_are_unit_sized_and_repeatable) {
	for (std::uint64_t seed = 1; seed <= 200; ++seed) {
		const FlightFlaws a = draw_flaws(seed);
		const FlightFlaws b = draw_flaws(seed);
		CHECK(a.level_axis.x == b.level_axis.x && a.thrust[2] == b.thrust[2] && a.cg_offset.z == b.cg_offset.z);
		CHECK(a.level_axis.y == 0.0 && a.cg_offset.y == 0.0);
		CHECK(length(a.level_axis) >= 0.4 - 1e-12 && length(a.level_axis) <= 1.0 + 1e-12);
		CHECK(length(a.cg_offset) >= 0.4 - 1e-12 && length(a.cg_offset) <= 1.0 + 1e-12);
		double mean = 0.0;
		for (const double t : a.thrust) {
			mean += t / kRotorCount;
			CHECK(std::fabs(t) <= 2.0);
		}
		CHECK_NEAR(mean, 0.0, 1e-12); // the craft as a whole is not stronger or weaker
		CHECK(std::fabs(a.gyro_bias.x) <= 1.0 && std::fabs(a.gyro_bias.y) <= 1.0 && std::fabs(a.gyro_bias.z) <= 1.0);
	}
	CHECK(draw_flaws(1).level_axis.x != draw_flaws(2).level_axis.x);
}

TEST(zero_strength_is_exactly_the_perfect_craft) {
	// Sizes set but strength 0, against no imperfections at all: bit for bit the same flight.
	DroneParams with_sizes = test::preset();
	with_sizes.flaws.strength = 0.0;
	CHECK(with_sizes.flaws.level_error_deg > 0.0); // the preset does carry sizes
	DroneParams without = test::preset();
	without.flaws = FlawParams{};

	FlightSim a(with_sizes), b(without);
	for (FlightSim *craft : { &a, &b }) {
		craft->sim.ground_enabled = true;
		craft->reset({ 0.0, 0.0, 0.0 }, craft == &a ? 77 : 3);
		craft->fc.set_armed(true, {});
		craft->fc.set_mode(FlightMode::Angle);
	}
	RcInput rc;
	rc.throttle = 0.5;
	rc.roll = 0.2;
	for (int i = 0; i < 3000; ++i) {
		a.step(rc, kDt);
		b.step(rc, kDt);
	}
	const Vec3 &pa = a.sim.state().body.position;
	const Vec3 &pb = b.sim.state().body.position;
	CHECK(pa.x == pb.x && pa.y == pb.y && pa.z == pb.z);
	CHECK(std::fabs(pa.x) > 0.5); // and it did fly somewhere
}

TEST(a_seed_replays_its_flight_and_another_seed_flies_differently) {
	DroneParams params = test::preset();
	params.flaws.strength = 1.0;
	Flight a(params, FlightMode::Angle, 11), b(params, FlightMode::Angle, 11), c(params, FlightMode::Angle, 12);
	a.run(3.0);
	b.run(3.0);
	c.run(3.0);
	const Vec3 &pa = a.craft.sim.state().body.position;
	const Vec3 &pb = b.craft.sim.state().body.position;
	const Vec3 &pc = c.craft.sim.state().body.position;
	CHECK(pa.x == pb.x && pa.y == pb.y && pa.z == pb.z);
	CHECK(std::hypot(pa.x - pc.x, pa.z - pc.z) > 0.01);
}

TEST(level_error_makes_angle_mode_drift_steadily) {
	DroneParams params = clean();
	params.flaws.level_error_deg = 1.0;
	for (std::uint64_t seed : { 1ULL, 2ULL, 3ULL }) {
		Flight flight(params, FlightMode::Angle, seed);
		flight.run(4.0);
		const double error_deg = length(flight.craft.sim.flaws.level_axis); // 0.4 to 1 degree
		// The controller believes it is level while the craft really leans by the error.
		CHECK(flight.craft.fc.telemetry().tilt_deg < 0.1);
		CHECK_NEAR(flight.tilt_deg(), error_deg, 0.1);
		// Leaning by e accelerates it sideways at g * tan(e): 0.5 * a * t^2 after t seconds.
		const double expected = 0.5 * 9.80665 * std::tan(error_deg / kRadToDeg) * 16.0;
		CHECK(flight.drift_m() > 0.7 * expected && flight.drift_m() < 1.15 * expected);
		CHECK(flight.drift_m() > 0.4);
	}
	// Without the error the same flight stays put.
	params.flaws.level_error_deg = 0.0;
	Flight level(params, FlightMode::Angle, 1);
	level.run(4.0);
	CHECK(level.drift_m() < 1e-3);
}

TEST(gyro_offset_makes_acro_wander_and_angle_mode_holds_it) {
	DroneParams params = clean();
	params.flaws.gyro_bias_deg_s = 1.0;
	// Acro: the controller zeroes the rate it measures, so the craft really
	// turns at minus the offset and the attitude creeps away.
	Flight acro(params, FlightMode::Acro, 4);
	acro.run(5.0);
	const Vec3 &bias = acro.craft.sim.flaws.gyro_bias;
	const double tilt_rate = std::hypot(bias.x, bias.z); // deg/s about the horizontal axes
	CHECK(tilt_rate > 0.2);
	CHECK(acro.tilt_deg() > 0.6 * tilt_rate * 5.0 && acro.tilt_deg() < 1.2 * tilt_rate * 5.0);
	// Angle: the levelling loop holds it to a small fixed lean.
	Flight angle(params, FlightMode::Angle, 4);
	angle.run(5.0);
	CHECK(angle.tilt_deg() < 0.5);
}

TEST(gyro_noise_shakes_the_loop_but_it_stays_in_control) {
	DroneParams params = clean();
	params.flaws.gyro_noise_deg_s = 3.0;
	Flight noisy(params, FlightMode::Angle, 5);
	double roughest = 0.0;
	for (int i = 0; i < 3000; ++i) {
		noisy.craft.step(noisy.rc, kDt);
		const auto &m = noisy.craft.motor_commands;
		roughest = std::max(roughest, *std::max_element(m.begin(), m.end()) - *std::min_element(m.begin(), m.end()));
		noisy.max_tilt_deg = std::max(noisy.max_tilt_deg, noisy.tilt_deg());
	}
	CHECK(roughest > 0.0005); // the motors are being worked by the noise
	CHECK(roughest < 0.5); // but nowhere near saturating
	CHECK(noisy.max_tilt_deg < 2.0);
	// Working the motors costs a little lift (about 3% here, at twice the
	// presets' noise), so it sinks slowly; the pilot adds a touch of throttle.
	CHECK(noisy.craft.sim.state().body.position.y < 200.0);
	CHECK_NEAR(noisy.craft.sim.state().body.position.y, 200.0, 3.0);
}

TEST(motor_mismatch_and_off_centre_weight_kick_at_spool_up_then_are_held) {
	DroneParams params = clean();
	params.flaws.thrust_mismatch = 0.05;
	params.flaws.cg_offset_m = 0.004;
	Flight flight(params, FlightMode::Angle, 6);
	flight.run(0.5);
	CHECK(flight.max_tilt_deg > 0.02); // a visible kick as the motors come up
	flight.run(3.0);
	CHECK(flight.tilt_deg() < 0.3); // then the controller has trimmed it out
	CHECK(flight.max_tilt_deg < 8.0);
	// The thrust really is uneven while the controller holds it level.
	const auto &thrust = flight.craft.sim.state().rotor_thrust_n;
	CHECK(*std::max_element(thrust.begin(), thrust.end()) - *std::min_element(thrust.begin(), thrust.end()) > 0.0);
	const auto &commands = flight.craft.motor_commands;
	CHECK(*std::max_element(commands.begin(), commands.end()) - *std::min_element(commands.begin(), commands.end()) > 0.002);
}

namespace {

struct GustStats {
	double horizontal_rms = 0.0;
	double vertical_rms = 0.0;
};

GustStats gust_stats(const FlawParams &flaws, double dt, double seconds, double ambient, bool ground, double height, double induced, double radius) {
	GustField field;
	field.reset(9);
	double h = 0.0, v = 0.0;
	const int steps = static_cast<int>(seconds / dt);
	for (int i = 0; i < steps; ++i) {
		const Vec3 air = field.advance(flaws, dt, ambient, ground, height, induced, radius);
		h += 0.5 * (air.x * air.x + air.z * air.z);
		v += air.y * air.y;
	}
	return { std::sqrt(h / steps), std::sqrt(v / steps) };
}

} // namespace

TEST(gusts_have_the_set_strength_at_any_tick_rate) {
	FlawParams flaws;
	flaws.strength = 1.0;
	flaws.turbulence_m_s = 1.0;
	const GustStats coarse = gust_stats(flaws, 0.004, 600.0, 1.0, false, 0.0, 0.0, 0.0);
	const GustStats fine = gust_stats(flaws, 0.0005, 600.0, 1.0, false, 0.0, 0.0, 0.0);
	CHECK(coarse.horizontal_rms > 0.8 && coarse.horizontal_rms < 1.2);
	CHECK_NEAR(coarse.vertical_rms / coarse.horizontal_rms, 0.5, 0.15); // mostly horizontal
	CHECK_NEAR(fine.horizontal_rms, coarse.horizontal_rms, 0.05);
	// Scales with the strength and with the place (a closed room has little of it).
	flaws.strength = 0.5;
	CHECK_NEAR(gust_stats(flaws, 0.004, 600.0, 1.0, false, 0.0, 0.0, 0.0).horizontal_rms, 0.5 * coarse.horizontal_rms, 0.01);
	CHECK_NEAR(gust_stats(flaws, 0.004, 600.0, 0.2, false, 0.0, 0.0, 0.0).horizontal_rms, 0.1 * coarse.horizontal_rms, 0.01);
	CHECK(gust_stats(flaws, 0.004, 60.0, 0.0, false, 0.0, 0.0, 0.0).horizontal_rms == 0.0);
}

TEST(own_downwash_returns_only_near_the_ground) {
	FlawParams flaws;
	flaws.strength = 1.0;
	flaws.recirculation = 0.1;
	const double radius = 0.0155, induced = 6.0; // a whoop at hover
	const GustStats on_floor = gust_stats(flaws, 0.002, 300.0, 1.0, true, 0.0, induced, radius);
	CHECK(on_floor.horizontal_rms > 0.45 && on_floor.horizontal_rms < 0.75); // about 10% of 6 m/s
	CHECK(on_floor.vertical_rms == 0.0);
	const GustStats knee_high = gust_stats(flaws, 0.002, 300.0, 1.0, true, 0.5, induced, radius);
	CHECK(knee_high.horizontal_rms < 0.01 * on_floor.horizontal_rms);
	const GustStats a_hand_up = gust_stats(flaws, 0.002, 300.0, 1.0, true, 6.0 * radius, induced, radius);
	CHECK_NEAR(a_hand_up.horizontal_rms / on_floor.horizontal_rms, std::exp(-1.0), 0.02);
	CHECK(gust_stats(flaws, 0.002, 60.0, 1.0, false, 0.0, induced, radius).horizontal_rms == 0.0); // no ground
	CHECK(gust_stats(flaws, 0.002, 60.0, 1.0, true, 0.0, 0.0, radius).horizontal_rms == 0.0); // rotors stopped
}

TEST(gusts_carry_the_craft_through_its_drag) {
	DroneParams params = test::preset(); // with drag
	params.flaws = FlawParams{};
	params.flaws.strength = 1.0;
	params.flaws.turbulence_m_s = 1.0;
	Flight windy(params, FlightMode::Angle, 8);
	windy.run(10.0);
	CHECK(windy.drift_m() > 0.3);
	CHECK(length(windy.craft.sim.state().gust_world) > 0.0);
	// In a vacuum the air has nothing to push on.
	DroneParams vacuum = clean();
	vacuum.flaws.turbulence_m_s = 1.0;
	Flight airless(vacuum, FlightMode::Angle, 8);
	airless.run(10.0);
	CHECK(airless.drift_m() < 1e-3);
}

TEST(a_whoop_drifts_as_it_lifts_off_and_a_perfect_one_does_not) {
	for (const char *file : { "tinywhoop.json", "five_inch.json" }) {
		DroneParams params = test::preset_file(file);
		const double hover = hover_throttle(params);
		for (const double strength : { 1.0, 0.0 }) {
			params.flaws.strength = strength;
			double least = 1e9, most = 0.0;
			for (std::uint64_t seed = 1; seed <= 5; ++seed) {
				FlightSim craft(params);
				craft.sim.ground_enabled = true;
				craft.sim.ambient_air_scale = 0.15; // indoors
				craft.reset({ 0.0, 0.0, 0.0 }, seed);
				craft.fc.set_mode(FlightMode::Angle);
				craft.fc.set_armed(true, {});
				RcInput rc;
				rc.throttle = std::min(1.0, hover * 1.12); // a gentle lift-off, hands off the sticks
				for (int i = 0; i < 3000; ++i) {
					craft.step(rc, kDt);
				}
				const Vec3 &p = craft.sim.state().body.position;
				CHECK(p.y > 0.3); // it did lift off
				least = std::min(least, std::hypot(p.x, p.z));
				most = std::max(most, std::hypot(p.x, p.z));
			}
			if (strength > 0.0) {
				CHECK(least > 0.1); // every flight drifts
				CHECK(most < 4.0); // but none is thrown across the room
			} else {
				CHECK(most < 1e-3);
			}
		}
	}
}

TEST(presets_carry_imperfections_and_the_writer_keeps_them) {
	for (const char *file : { "five_inch.json", "tinywhoop.json" }) {
		const DroneParams &params = test::preset_file(file);
		const FlawParams &f = params.flaws;
		CHECK(f.level_error_deg > 0.0 && f.gyro_bias_deg_s > 0.0 && f.gyro_noise_deg_s > 0.0);
		CHECK(f.thrust_mismatch > 0.0 && f.cg_offset_m > 0.0 && f.turbulence_m_s > 0.0 && f.recirculation > 0.0);
		CHECK(f.seed == 0.0); // a new draw every flight

		DroneParams changed = params;
		changed.flaws.strength = 0.6;
		changed.flaws.level_error_deg = 2.5;
		changed.flaws.seed = 42.0;
		DroneParams back;
		std::string error;
		CHECK(load_drone_params(drone_params_to_json(changed), back, error));
		CHECK(error.empty());
		CHECK_NEAR(back.flaws.strength, 0.6, 1e-12);
		CHECK_NEAR(back.flaws.level_error_deg, 2.5, 1e-12);
		CHECK_NEAR(back.flaws.seed, 42.0, 1e-12);
		CHECK_NEAR(back.flaws.recirculation, params.flaws.recirculation, 1e-12);
	}
	DroneParams bad = test::preset();
	bad.flaws.thrust_mismatch = 0.9;
	DroneParams out;
	std::string error;
	CHECK(!load_drone_params(drone_params_to_json(bad), out, error));
	CHECK(!error.empty());
}
