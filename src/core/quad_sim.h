#pragma once

// The whole craft: battery -> motors -> forces -> rigid body. Deterministic:
// the same commands and dt always give the same state.

#include <array>
#include <memory>
#include <vector>

#include "core/battery.h"
#include "core/contributor.h"
#include "core/flaws.h"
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
	double impact_speed_m_s = 0.0; // fastest approach into a surface or the ground this step
	int contacts = 0; // spheres touching a solid box this step
	Vec3 gust_world; // moving air this step (turbulence), m/s, on top of the steady wind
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

	// The flat ground at `ground_height_m`: a surface like any other (bounce,
	// friction, tipping), on which the craft's centre rests `ground_clearance_m` up.
	bool ground_enabled = false;
	double ground_height_m = 0.0;

	Vec3 wind_world; // steady wind, m/s (world frame)

	// Solid boxes the craft can touch (see collision.h). Empty = open air.
	CollisionWorld world;

	// This flight's imperfections (unit draws; sizes come from the parameters)
	// and the seed of its gusts. reset() restarts the gusts from `flight_seed`.
	FlightFlaws flaws;
	std::uint64_t flight_seed = 1;
	double ambient_air_scale = 1.0; // scales ambient gusts: outdoors 1, a closed room near 0

private:
	DroneParams params_;
	MassProperties mass_;
	SimState state_;
	std::vector<std::unique_ptr<ForceContributor>> contributors_;
	GustField gusts_;
};

} // namespace propwash
