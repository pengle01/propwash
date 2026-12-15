#pragma once

// A flyable craft: flight controller + physics, stepped together.

#include <array>
#include <cstdint>

#include "core/flight_controller.h"
#include "core/quad_sim.h"

namespace propwash {

class FlightSim {
public:
	explicit FlightSim(const DroneParams &params) :
			sim(params), fc(params.fc, build_mixer(params.rotors)) {}

	// Live tuning: new parameters, same state.
	void set_params(const DroneParams &params) {
		sim.set_params(params);
		fc.set_config(params.fc, build_mixer(params.rotors));
	}

	// At rest at `position`, disarmed. `flight_seed` picks this flight's
	// imperfections (see flaws.h): the same seed replays the same flight.
	void reset(const Vec3 &position = {}, std::uint64_t flight_seed = 1) {
		sim.flaws = draw_flaws(flight_seed);
		sim.flight_seed = flight_seed;
		gyro_noise_ = Random(flight_seed ^ 0x6a09e667f3bcc908ULL);
		sim.reset(position);
		fc.set_armed(false, {});
		fc.reset();
		motor_commands.fill(0.0);
	}

	// One physics step of `dt`. The controller reads the gyro at the start of
	// the step and runs `steps_per_physics_step` times on that sample.
	//
	// The controller does not see the true motion: its gyro has an offset and
	// noise, and its idea of level is slightly tilted (a stand-in for an
	// accelerometer that is never calibrated exactly).
	void step(const RcInput &rc, double dt) {
		const int n = sim.params().fc.steps_per_physics_step > 1 ? sim.params().fc.steps_per_physics_step : 1;
		const FlawParams &flaw = sim.params().flaws;
		const double deg = 3.14159265358979323846 / 180.0;
		const double size = flaw.strength;
		Quat attitude = sim.state().body.orientation;
		if (size * flaw.level_error_deg != 0.0) {
			attitude = normalized(attitude * quat_from_rotation_vector(sim.flaws.level_axis * (size * flaw.level_error_deg * deg)));
		}
		const Vec3 bias = sim.flaws.gyro_bias * (size * flaw.gyro_bias_deg_s * deg);
		const double noise = size * flaw.gyro_noise_deg_s * deg;
		for (int i = 0; i < n; ++i) {
			Vec3 gyro = sim.state().body.angular_velocity + bias;
			if (noise != 0.0) {
				gyro += Vec3{ gyro_noise_.gaussian(), gyro_noise_.gaussian(), gyro_noise_.gaussian() } * noise;
			}
			motor_commands = fc.update(rc, gyro, dt / n, attitude);
		}
		sim.step(motor_commands, dt);
	}

	QuadSim sim;
	FlightController fc;
	std::array<double, kRotorCount> motor_commands{};

private:
	Random gyro_noise_;
};

} // namespace propwash
