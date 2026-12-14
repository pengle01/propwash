#pragma once

// The whole craft: battery -> motors -> forces -> rigid body. Deterministic:
// the same commands and dt always give the same state.

#include <array>
#include <memory>
#include <vector>

#include "core/battery.h"
#include "core/contributor.h"
#include "core/motor.h"
#include "core/params.h"
#include "core/rigid_body.h"

namespace propwash {

struct SimState {
	RigidBodyState body;
	std::array<double, kRotorCount> rotor_omega_rad_s{};
	std::array<double, kRotorCount> rotor_thrust_n{};
	BatteryState battery;
	double total_current_a = 0.0; // battery current during the last step
	double time_s = 0.0;
	bool on_ground = false;
	AeroTelemetry aero;
};

class QuadSim {
public:
	explicit QuadSim(const DroneParams &params);

	// Replace the parameters, keeping the current state (live tuning).
	void set_params(const DroneParams &params);
	const DroneParams &params() const { return params_; }

	// Rotors stopped, battery full, at rest at `position`.
	void reset(const Vec3 &position = {});

	// Advance one fixed step. `motor_commands` are ESC duty values 0..1.
	void step(const std::array<double, kRotorCount> &motor_commands, double dt);

	const SimState &state() const { return state_; }
	SimState &mutable_state() { return state_; }

	void add_contributor(std::unique_ptr<ForceContributor> contributor);

	Integrator integrator = Integrator::SemiImplicitEuler;
	double gravity_m_s2 = 9.80665;

	// Placeholder flat ground until real collisions (M5-M6): stops the craft at
	// `ground_height_m` and damps it while it rests there.
	bool ground_enabled = false;
	double ground_height_m = 0.0;

	Vec3 wind_world; // steady wind, m/s (world frame)

private:
	DroneParams params_;
	MassProperties mass_;
	SimState state_;
	std::vector<std::unique_ptr<ForceContributor>> contributors_;
};

} // namespace propwash
