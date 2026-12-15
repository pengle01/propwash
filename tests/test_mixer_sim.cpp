#include <memory>

#include "core/mixer.h"
#include "core/params_io.h"
#include "core/quad_sim.h"
#include "test.h"

using namespace propwash;

namespace {

using Commands = std::array<double, kRotorCount>;

void run(QuadSim &sim, const Commands &commands, double seconds, double hz = 500.0) {
	const int steps = static_cast<int>(seconds * hz + 0.5);
	for (int i = 0; i < steps; ++i) {
		sim.step(commands, 1.0 / hz);
	}
}

// Duty that holds the preset in a hover on a full battery, found by bisection.
double find_hover_duty(const DroneParams &params) {
	double lo = 0.0;
	double hi = 1.0;
	for (int i = 0; i < 40; ++i) {
		const double mid = 0.5 * (lo + hi);
		QuadSim sim(params);
		run(sim, { mid, mid, mid, mid }, 1.0);
		double thrust = 0.0;
		for (double t : sim.state().rotor_thrust_n) {
			thrust += t;
		}
		(thrust > params.body.mass_kg * sim.gravity_m_s2 ? hi : lo) = mid;
	}
	return 0.5 * (lo + hi);
}

class ConstantForce : public ForceContributor {
public:
	Vec3 force;
	void apply(const ContributorContext &, Wrench &wrench, AeroTelemetry &) override { wrench.force_world += force; }
};

} // namespace

TEST(mixer_table_follows_rotor_geometry) {
	// Preset order: 1 rear right (CW), 2 front right (CCW), 3 rear left (CCW), 4 front left (CW).
	const MixerTable t = build_mixer(test::preset().rotors);
	const double roll[] = { -1.0, -1.0, 1.0, 1.0 }; // roll right: left side up
	const double pitch[] = { -1.0, 1.0, -1.0, 1.0 }; // nose up: front up
	const double yaw[] = { -1.0, 1.0, 1.0, -1.0 }; // nose right: CCW rotors up
	for (int i = 0; i < kRotorCount; ++i) {
		CHECK_NEAR(t.roll[i], roll[i], 1e-12);
		CHECK_NEAR(t.pitch[i], pitch[i], 1e-12);
		CHECK_NEAR(t.yaw[i], yaw[i], 1e-12);
	}
}

TEST(mixer_passes_plain_throttle_through) {
	const MixerTable t = build_mixer(test::preset().rotors);
	for (double throttle : { 0.0, 0.3, 1.0 }) {
		for (double m : mix(t, throttle, 0.0, 0.0, 0.0)) {
			CHECK_NEAR(m, throttle, 1e-12);
		}
	}
}

TEST(mixer_adds_axis_demands) {
	const MixerTable t = build_mixer(test::preset().rotors);
	const Commands m = mix(t, 0.5, 0.1, 0.0, 0.0);
	CHECK_NEAR(m[0], 0.4, 1e-12);
	CHECK_NEAR(m[1], 0.4, 1e-12);
	CHECK_NEAR(m[2], 0.6, 1e-12);
	CHECK_NEAR(m[3], 0.6, 1e-12);
}

TEST(mixer_airmode_keeps_authority_at_throttle_limits) {
	const MixerTable t = build_mixer(test::preset().rotors);
	// Zero throttle: the mix is shifted up so the full differential survives.
	const Commands low = mix(t, 0.0, 0.2, 0.0, 0.0, true);
	CHECK_NEAR(low[2] - low[0], 0.4, 1e-12);
	CHECK_NEAR(low[0], 0.0, 1e-12);
	// Full throttle: shifted down.
	const Commands high = mix(t, 1.0, 0.2, 0.0, 0.0, true);
	CHECK_NEAR(high[2] - high[0], 0.4, 1e-12);
	CHECK_NEAR(high[2], 1.0, 1e-12);
	// Without airmode the low side just clips and half the differential is lost.
	const Commands clipped = mix(t, 0.0, 0.2, 0.0, 0.0, false);
	CHECK_NEAR(clipped[2] - clipped[0], 0.2, 1e-12);
}

TEST(mixer_scales_oversized_demands_and_keeps_their_ratio) {
	const MixerTable t = build_mixer(test::preset().rotors);
	const Commands m = mix(t, 0.5, 1.0, 0.5, 0.0);
	for (double v : m) {
		CHECK(v >= 0.0 && v <= 1.0);
	}
	// roll difference (left - right) and pitch difference (front - rear), averaged per pair
	const double roll_diff = 0.5 * ((m[2] + m[3]) - (m[0] + m[1]));
	const double pitch_diff = 0.5 * ((m[1] + m[3]) - (m[0] + m[2]));
	CHECK(roll_diff > 0.0);
	CHECK_NEAR(pitch_diff / roll_diff, 0.5, 1e-9);
}

TEST(sim_falls_freely_with_motors_off) {
	QuadSim sim(test::vacuum_preset());
	run(sim, { 0.0, 0.0, 0.0, 0.0 }, 1.0);
	CHECK_NEAR(sim.state().body.velocity.y, -sim.gravity_m_s2, 1e-9);
	CHECK_NEAR(length(sim.state().body.angular_velocity), 0.0, 1e-12);
}

TEST(sim_hovers_at_a_plausible_command) {
	const DroneParams &params = test::preset();
	const double duty = find_hover_duty(params);
	// A ~10:1 thrust-to-weight 5-inch hovers at a low command.
	CHECK(duty > 0.1 && duty < 0.4);

	QuadSim sim(params);
	run(sim, { duty, duty, duty, duty }, 1.0); // spin up
	const double v0 = sim.state().body.velocity.y;
	run(sim, { duty, duty, duty, duty }, 1.0);
	// Thrust balances weight: no further vertical acceleration, no rotation.
	CHECK_NEAR(sim.state().body.velocity.y, v0, 0.02);
	CHECK_NEAR(length(sim.state().body.angular_velocity), 0.0, 1e-9);
	CHECK_NEAR(sim.state().body.velocity.x, 0.0, 1e-9);
}

TEST(sim_axis_demands_turn_the_expected_way) {
	const DroneParams &params = test::preset();
	const MixerTable table = build_mixer(params.rotors);
	const double hover = find_hover_duty(params);

	struct Axis {
		double roll, pitch, yaw;
	};
	const Axis demands[] = { { 0.05, 0.0, 0.0 }, { 0.0, 0.05, 0.0 }, { 0.0, 0.0, 0.05 } };
	for (int axis = 0; axis < 3; ++axis) {
		QuadSim sim(params);
		run(sim, { hover, hover, hover, hover }, 0.5);
		run(sim, mix(table, hover, demands[axis].roll, demands[axis].pitch, demands[axis].yaw), 0.1);
		const Vec3 w = sim.state().body.angular_velocity;
		if (axis == 0) { // roll right = negative about +Z
			CHECK(w.z < -0.5);
			CHECK_NEAR(w.x, 0.0, 1e-6);
			CHECK_NEAR(w.y, 0.0, 1e-6);
		} else if (axis == 1) { // nose up = positive about +X
			CHECK(w.x > 0.5);
			CHECK_NEAR(w.y, 0.0, 1e-6);
			CHECK_NEAR(w.z, 0.0, 1e-6);
		} else { // nose right = negative about +Y
			CHECK(w.y < -0.05);
			CHECK_NEAR(w.x, 0.0, 1e-6);
			CHECK_NEAR(w.z, 0.0, 1e-6);
		}
	}
}

TEST(sim_rotor_acceleration_adds_yaw_torque) {
	DroneParams with = test::preset();
	with.reaction_includes_rotor_accel = true;
	DroneParams without = with;
	without.reaction_includes_rotor_accel = false;
	const MixerTable table = build_mixer(with.rotors);
	const double hover = find_hover_duty(with);

	double yaw_rate[2] = {};
	int index = 0;
	for (const DroneParams *params : { &with, &without }) {
		QuadSim sim(*params);
		run(sim, { hover, hover, hover, hover }, 0.5);
		run(sim, mix(table, hover, 0.0, 0.0, 0.05), 0.02); // right after the step
		yaw_rate[index++] = sim.state().body.angular_velocity.y;
	}
	CHECK(yaw_rate[0] < 0.0 && yaw_rate[1] < 0.0);
	CHECK(std::fabs(yaw_rate[0]) > std::fabs(yaw_rate[1]) * 1.5);
}

TEST(sim_battery_sag_lowers_max_rotor_speed) {
	DroneParams sagging = test::preset();
	DroneParams stiff = sagging;
	stiff.battery.pack_resistance_ohm = 0.0;

	QuadSim a(sagging);
	QuadSim b(stiff);
	run(a, { 1.0, 1.0, 1.0, 1.0 }, 0.5);
	run(b, { 1.0, 1.0, 1.0, 1.0 }, 0.5);

	const double open_circuit = sagging.battery.cells * cell_ocv(sagging.battery, a.state().battery.soc);
	const double sag = open_circuit - a.state().battery.bus_voltage_v;
	CHECK(sag > 1.0); // volts, at well over 100 A
	CHECK_NEAR(sag, a.state().total_current_a * sagging.battery.pack_resistance_ohm, 0.05);
	CHECK(a.state().total_current_a > 100.0);
	CHECK(a.state().rotor_omega_rad_s[0] < b.state().rotor_omega_rad_s[0] * 0.98);
	CHECK(a.state().battery.soc < 1.0);
}

TEST(sim_is_deterministic) {
	const DroneParams &params = test::preset();
	const MixerTable table = build_mixer(params.rotors);
	QuadSim a(params);
	QuadSim b(params);
	for (int i = 0; i < 1000; ++i) {
		const Commands c = mix(table, 0.3, 0.02 * std::sin(i * 0.01), 0.01, -0.01);
		a.step(c, 0.002);
		b.step(c, 0.002);
	}
	CHECK(a.state().body.position.x == b.state().body.position.x);
	CHECK(a.state().body.position.y == b.state().body.position.y);
	CHECK(a.state().body.orientation.w == b.state().body.orientation.w);
	CHECK(a.state().rotor_omega_rad_s[3] == b.state().rotor_omega_rad_s[3]);
}

TEST(sim_contributors_add_force_and_respect_gain) {
	const DroneParams params = test::vacuum_preset();
	for (double gain : { 1.0, 0.5, 0.0 }) {
		QuadSim sim(params);
		auto push = std::make_unique<ConstantForce>();
		push->force = { params.body.mass_kg * 2.0, 0.0, 0.0 }; // 2 m/s^2 sideways
		push->gain = gain;
		sim.add_contributor(std::move(push));
		run(sim, { 0.0, 0.0, 0.0, 0.0 }, 1.0);
		CHECK_NEAR(sim.state().body.velocity.x, 2.0 * gain, 1e-9);
	}
}

TEST(sim_ground_plane_holds_the_craft) {
	QuadSim sim(test::preset());
	sim.ground_enabled = true;
	sim.reset({ 0.0, 1.0, 0.0 });
	run(sim, { 0.0, 0.0, 0.0, 0.0 }, 2.0);
	CHECK(sim.state().on_ground);
	// It rests there by contact (it may still be settling by a hair after its bounces).
	CHECK_NEAR(sim.state().body.position.y, test::preset().body.ground_clearance_m, 1e-5);
	CHECK_NEAR(sim.state().body.velocity.y, 0.0, 1e-2);
	// Full throttle lifts it off again.
	run(sim, { 1.0, 1.0, 1.0, 1.0 }, 0.5);
	CHECK(!sim.state().on_ground);
	CHECK(sim.state().body.position.y > 1.0);
}

TEST(params_loader_rejects_bad_presets) {
	DroneParams out;
	std::string error;
	CHECK(!load_drone_params("{ not json", out, error));
	CHECK(!error.empty());

	error.clear();
	CHECK(!load_drone_params("{\"body\": {\"mass_kg\": 0.5}}", out, error));
	CHECK(!error.empty());

	error.clear();
	CHECK(!load_drone_params("[1, 2, 3]", out, error));
	CHECK(!error.empty());
}

TEST(params_loader_reads_the_preset) {
	const DroneParams &p = test::preset();
	CHECK(p.name == "5-inch freestyle");
	CHECK_NEAR(p.body.mass_kg, 0.65, 1e-12);
	CHECK_NEAR(p.body.inertia_kg_m2.m[1][1], 0.0045, 1e-12);
	CHECK(p.rotors[0].spin == -1);
	CHECK_NEAR(p.rotors[1].position.z, -0.078, 1e-12);
	CHECK(p.motor.model == MotorModel::DC);
	CHECK(p.battery.cells == 6);
	CHECK(p.battery.ocv_soc.size() == p.battery.ocv_volts_per_cell.size());
}
