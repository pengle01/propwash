#pragma once

// Pluggable force/torque contributors (drag, ground effect, prop wash, wind...).
// A new effect is a new subclass; the integrator never changes.

#include <array>

#include "core/collision.h"
#include "core/params.h"
#include "core/rigid_body.h"

namespace propwash {

struct ContributorContext {
	const DroneParams *params = nullptr;
	const RigidBodyState *body = nullptr;
	std::array<double, kRotorCount> rotor_omega_rad_s{};
	std::array<double, kRotorCount> rotor_thrust_n{};
	double time_s = 0.0;
	double dt = 0.0;
	double ground_height_m = 0.0;
	bool ground_present = false;
	Vec3 wind_world; // air velocity, m/s; every effect uses velocity relative to it
	const CollisionWorld *world = nullptr; // solid boxes near the craft (already focused), or null
};

// What the effects did this step, for the HUD and tests.
struct AeroTelemetry {
	double ground_effect_factor = 1.0; // mean thrust multiplier over the rotors
	double ceiling_effect_factor = 1.0; // mean thrust multiplier from a surface overhead
	double wall_pull_n = 0.0; // size of the pull towards nearby walls
	double prop_wash_level = 0.0; // 0..1, mean over the rotors: how deep in the wake band
	Vec3 drag_force_world;
};

class ForceContributor {
public:
	virtual ~ForceContributor() = default;

	// Add this effect's load to `wrench` (force in world frame, torque in body frame).
	// It may record what it did in `telemetry`.
	virtual void apply(const ContributorContext &context, Wrench &wrench, AeroTelemetry &telemetry) = 0;

	// Back to the start state, so a reset flight replays identically.
	virtual void reset() {}

	// 0 disables the effect, 1 is full strength; the sim scales the contribution.
	double gain = 1.0;
};

} // namespace propwash
