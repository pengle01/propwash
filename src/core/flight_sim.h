#pragma once

// A flyable craft: flight controller + physics, stepped together.

#include <array>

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

	// At rest at `position`, disarmed.
	void reset(const Vec3 &position = {}) {
		sim.reset(position);
		fc.set_armed(false, {});
		fc.reset();
		motor_commands.fill(0.0);
	}

	// One physics step of `dt`. The controller reads the gyro at the start of
	// the step and runs `steps_per_physics_step` times on that sample.
	void step(const RcInput &rc, double dt) {
		const int n = sim.params().fc.steps_per_physics_step > 1 ? sim.params().fc.steps_per_physics_step : 1;
		for (int i = 0; i < n; ++i) {
			motor_commands = fc.update(rc, sim.state().body.angular_velocity, dt / n, sim.state().body.orientation);
		}
		sim.step(motor_commands, dt);
	}

	QuadSim sim;
	FlightController fc;
	std::array<double, kRotorCount> motor_commands{};
};

} // namespace propwash
