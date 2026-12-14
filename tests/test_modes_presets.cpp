// Angle and Horizon modes, the preset writer, and the tinywhoop preset.

#include <algorithm>
#include <string>

#include "core/flight_sim.h"
#include "core/params_io.h"
#include "test.h"

using namespace propwash;

namespace {

const double kRadToDeg = 57.29577951308232;
const double kDt = 1.0 / 1000.0;
const char *const kPresets[] = { "five_inch.json", "tinywhoop.json" };

// Stick throttle at which the craft hovers, found with the controller in the loop.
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
			craft.sim.mutable_state().body = RigidBodyState{}; // hold it still
		}
		double thrust = 0.0;
		for (const double t : craft.sim.state().rotor_thrust_n) {
			thrust += t;
		}
		(thrust > params.body.mass_kg * craft.sim.gravity_m_s2 ? hi : lo) = mid;
	}
	return hi;
}

// Armed, high above the ground, hovering throttle.
struct Flight {
	explicit Flight(const DroneParams &params, FlightMode mode) :
			craft(params) {
		craft.reset({ 0.0, 200.0, 0.0 });
		craft.fc.set_armed(true, {});
		craft.fc.set_mode(mode);
		rc.throttle = hover_throttle(params);
	}

	void run(double seconds) {
		for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) {
			craft.step(rc, kDt);
			max_tilt_deg = std::max(max_tilt_deg, tilt());
		}
	}

	// Rotate the craft about a body axis, as a gust or a crash would.
	void tip(const Vec3 &axis, double degrees) {
		RigidBodyState &body = craft.sim.mutable_state().body;
		body.orientation = normalized(body.orientation * quat_from_rotation_vector(axis * (degrees / kRadToDeg)));
	}

	double roll() const { return craft.fc.telemetry().roll_deg; }
	double pitch() const { return craft.fc.telemetry().pitch_deg; }
	double tilt() const { return craft.fc.telemetry().tilt_deg; }

	FlightSim craft;
	RcInput rc;
	double max_tilt_deg = 0.0;
};

} // namespace

TEST(attitude_angles_follow_the_conventions) {
	Flight f(test::preset(), FlightMode::Acro);
	f.tip({ 0, 0, -1 }, 30.0); // right side down
	f.run(kDt);
	CHECK_NEAR(f.roll(), 30.0, 0.5);
	CHECK_NEAR(f.pitch(), 0.0, 0.5);

	Flight g(test::preset(), FlightMode::Acro);
	g.tip({ 1, 0, 0 }, 20.0); // nose up
	g.run(kDt);
	CHECK_NEAR(g.pitch(), 20.0, 0.5);
	CHECK_NEAR(g.roll(), 0.0, 0.5);
	CHECK_NEAR(g.tilt(), 20.0, 0.5);
}

TEST(angle_mode_holds_the_stick_angle_and_levels_on_release) {
	for (const char *file : kPresets) {
		const DroneParams params = test::preset_file(file);
		Flight f(params, FlightMode::Angle);
		f.rc.roll = 0.5;
		f.rc.pitch = 0.25; // forward = nose down
		f.run(1.5);
		CHECK_NEAR(f.roll(), 0.5 * params.fc.angle_limit_deg, 1.5);
		CHECK_NEAR(f.pitch(), -0.25 * params.fc.angle_limit_deg, 1.5);
		// Full stick never tips past the limit.
		f.rc.roll = 1.0;
		f.rc.pitch = 0.0;
		f.run(1.5);
		CHECK_NEAR(f.roll(), params.fc.angle_limit_deg, 2.0);
		CHECK(f.max_tilt_deg < params.fc.angle_limit_deg + 8.0);
		f.rc.roll = 0.0;
		f.run(1.5);
		CHECK_NEAR(f.roll(), 0.0, 1.0);
		CHECK_NEAR(f.pitch(), 0.0, 1.0);
	}
}

TEST(angle_mode_recovers_from_any_attitude) {
	for (const char *file : kPresets) {
		for (const double degrees : { 45.0, 120.0, 180.0 }) {
			Flight f(test::preset_file(file), FlightMode::Angle);
			f.tip({ 0, 0, -1 }, degrees);
			f.tip({ 1, 0, 0 }, 25.0);
			f.rc.throttle = 0.0; // airmode keeps control while it rights itself
			f.run(2.0);
			CHECK_NEAR(f.tilt(), 0.0, 1.5);
		}
	}
}

TEST(angle_mode_leaves_yaw_as_a_rate) {
	Flight f(test::preset(), FlightMode::Angle);
	f.rc.yaw = 0.5;
	f.run(1.0);
	const double expected = f.craft.fc.telemetry().setpoint_deg_s[2];
	CHECK(expected > 50.0);
	CHECK_NEAR(-f.craft.sim.state().body.angular_velocity.y * kRadToDeg, expected, expected * 0.05);
	CHECK_NEAR(f.tilt(), 0.0, 1.0);
}

TEST(horizon_mode_levels_hands_off_and_flips_on_full_stick) {
	for (const char *file : kPresets) {
		Flight f(test::preset_file(file), FlightMode::Horizon);
		f.tip({ 0, 0, -1 }, 50.0);
		f.run(2.0);
		CHECK_NEAR(f.tilt(), 0.0, 1.5);

		// Full roll stick: it goes all the way round, as in Acro.
		f.rc.roll = 1.0;
		f.max_tilt_deg = 0.0;
		f.run(1.0);
		CHECK(f.max_tilt_deg > 170.0);
		f.rc.roll = 0.0;
		f.run(0.3); // let the roll stop wherever it is

		// Upright-ish or not, a moderate tilt with centred sticks comes back level.
		RigidBodyState &body = f.craft.sim.mutable_state().body;
		body.orientation = Quat{};
		body.angular_velocity = {};
		f.tip({ 1, 0, 0 }, -40.0);
		f.run(2.0);
		CHECK_NEAR(f.tilt(), 0.0, 1.5);
	}
}

TEST(acro_mode_does_not_level) {
	Flight f(test::preset(), FlightMode::Acro);
	f.tip({ 0, 0, -1 }, 30.0);
	f.run(1.0);
	CHECK_NEAR(f.roll(), 30.0, 1.0);
}

TEST(mode_can_change_in_flight) {
	Flight f(test::preset(), FlightMode::Acro);
	f.rc.roll = 0.3;
	f.run(0.5); // rolling
	f.rc.roll = 0.0;
	f.run(0.3);
	CHECK(std::fabs(f.roll()) > 20.0); // Acro holds the bank
	f.craft.fc.set_mode(FlightMode::Angle);
	f.run(1.5);
	CHECK_NEAR(f.tilt(), 0.0, 1.0);
	CHECK(f.craft.fc.armed());
	f.craft.fc.set_mode(FlightMode::Acro);
	f.rc.roll = 0.3;
	f.run(0.5);
	CHECK(std::fabs(f.roll()) > 20.0);
}

TEST(preset_writer_round_trips_every_setting) {
	for (const char *file : kPresets) {
		DroneParams original = test::preset_file(file);
		// Values away from the defaults, so a field the writer forgot shows up.
		original.fc.angle_limit_deg = 47.0;
		original.fc.horizon_strength = 61.0;
		original.fc.rates_type = RatesType::Betaflight;
		original.fc.airmode = false;
		original.fc.expo = { 0.1, 0.2, 0.3 };
		original.fc.yaw_lowpass_hz = 77.0;
		original.motor.active_braking = false;
		original.body.inertia_kg_m2.m[0][1] = original.body.inertia_kg_m2.m[1][0] = 1e-7;

		const std::string text = drone_params_to_json(original);
		DroneParams loaded;
		std::string error;
		CHECK(load_drone_params(text, loaded, error));
		CHECK(error.empty());
		CHECK(drone_params_to_json(loaded) == text);
		CHECK(loaded.name == original.name);
		CHECK_NEAR(loaded.fc.angle_limit_deg, 47.0, 1e-12);
		CHECK_NEAR(loaded.fc.horizon_strength, 61.0, 1e-12);
		CHECK(loaded.fc.rates_type == RatesType::Betaflight);
		CHECK(!loaded.fc.airmode);
		CHECK_NEAR(loaded.fc.expo[2], 0.3, 1e-12);
		CHECK(!loaded.motor.active_braking);
		CHECK_NEAR(loaded.body.inertia_kg_m2.m[0][1], 1e-7, 1e-15);
		CHECK_NEAR(loaded.motor.k_thrust, original.motor.k_thrust, original.motor.k_thrust * 1e-9);
		CHECK_NEAR(loaded.body.mass_kg, original.body.mass_kg, 1e-12);
		CHECK(loaded.stand_point.present && loaded.stand_point.source == original.stand_point.source);
		CHECK(loaded.battery.ocv_soc == original.battery.ocv_soc);
		CHECK(loaded.rotors[3].spin == original.rotors[3].spin);
	}
}

TEST(preset_loader_rejects_bad_angle_settings) {
	DroneParams params = test::preset();
	params.fc.angle_limit_deg = 120.0;
	DroneParams out;
	std::string error;
	CHECK(!load_drone_params(drone_params_to_json(params), out, error));
	CHECK(!error.empty());
}

TEST(tinywhoop_preset_is_a_much_smaller_craft_that_still_flies) {
	const DroneParams whoop = test::preset_file("tinywhoop.json");
	const DroneParams &five = test::preset();
	CHECK(whoop.body.mass_kg > 0.02 && whoop.body.mass_kg < 0.04);
	CHECK(whoop.body.inertia_kg_m2.m[0][0] < five.body.inertia_kg_m2.m[0][0] / 50.0);
	CHECK(whoop.battery.cells == 1);

	// Full throttle: thrust-to-weight is far below the 5-inch's.
	const auto thrust_to_weight = [](const DroneParams &params) {
		FlightSim craft(params);
		craft.fc.set_armed(true, {});
		RcInput rc;
		rc.throttle = 1.0;
		for (int i = 0; i < 1000; ++i) {
			craft.step(rc, kDt);
			craft.sim.mutable_state().body = RigidBodyState{};
		}
		double thrust = 0.0;
		for (const double t : craft.sim.state().rotor_thrust_n) {
			thrust += t;
		}
		return thrust / (params.body.mass_kg * craft.sim.gravity_m_s2);
	};
	const double whoop_ratio = thrust_to_weight(whoop);
	CHECK(whoop_ratio > 2.0 && whoop_ratio < 5.0);
	CHECK(thrust_to_weight(five) > 2.0 * whoop_ratio);

	// Acro: hovers hands-off and follows a roll-rate command without ringing.
	Flight f(whoop, FlightMode::Acro);
	CHECK(f.rc.throttle > 0.2 && f.rc.throttle < 0.6);
	f.run(2.0);
	CHECK_NEAR(f.tilt(), 0.0, 0.01);
	CHECK(std::fabs(f.craft.sim.state().body.velocity.y) < 1.0);
	double peak = 0.0;
	for (int i = 0; i < 600; ++i) {
		f.rc.roll = 0.3 * std::min(1.0, i / 50.0); // a 50 ms stick movement
		f.craft.step(f.rc, kDt);
		peak = std::max(peak, -f.craft.sim.state().body.angular_velocity.z * kRadToDeg);
	}
	const double setpoint = f.craft.fc.telemetry().setpoint_deg_s[0];
	CHECK_NEAR(-f.craft.sim.state().body.angular_velocity.z * kRadToDeg, setpoint, setpoint * 0.02);
	CHECK(peak < setpoint * 1.2);
}

TEST(tinywhoop_motor_matches_its_assumed_operating_point) {
	const DroneParams d = test::preset_file("tinywhoop.json");
	CHECK(d.stand_point.present);
	double omega = 0.0;
	MotorOutput out;
	for (int i = 0; i < 4000; ++i) {
		out = step_motor(d.motor, omega, 1.0, d.stand_point.voltage_v, 0.0, kDt);
	}
	CHECK_NEAR(omega * 60.0 / 6.283185307179586, d.stand_point.rpm, d.stand_point.rpm * 0.005);
	CHECK_NEAR(out.thrust_n, d.stand_point.thrust_n, d.stand_point.thrust_n * 0.005);
	CHECK_NEAR(out.current_a, d.stand_point.current_a, d.stand_point.current_a * 0.005);
}

TEST(live_parameter_change_keeps_the_flight_state) {
	Flight f(test::preset(), FlightMode::Angle);
	f.rc.roll = 0.5;
	f.run(1.0);
	const SimState before = f.craft.sim.state();
	DroneParams params = test::preset();
	params.fc.angle_limit_deg = 30.0;
	params.fc.p = { 60, 60, 60 };
	f.craft.set_params(params);
	CHECK(f.craft.fc.armed());
	CHECK(f.craft.fc.mode() == FlightMode::Angle);
	CHECK_NEAR(f.craft.sim.state().body.position.y, before.body.position.y, 1e-12);
	CHECK_NEAR(f.craft.sim.state().rotor_omega_rad_s[0], before.rotor_omega_rad_s[0], 1e-9);
	f.run(1.5);
	CHECK_NEAR(f.roll(), 15.0, 1.5); // the new limit applies
}
