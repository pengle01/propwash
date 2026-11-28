#pragma once

// Pluggable force/torque contributors (drag, ground effect, prop wash, wind...).
// A new effect is a new subclass; the integrator never changes.

#include <array>

#include "core/params.h"
#include "core/rigid_body.h"

namespace propwash {

struct ContributorContext {
	const DroneParams *params = nullptr;
	const RigidBodyState *body = nullptr;
	std::array<double, kRotorCount> rotor_omega_rad_s{};
	std::array<double, kRotorCount> rotor_thrust_n{};
	double air_density_kg_m3 = 1.225;
	double time_s = 0.0;
	double dt = 0.0;
};

class ForceContributor {
public:
	virtual ~ForceContributor() = default;

	// Add this effect's load to `wrench` (force in world frame, torque in body frame).
	virtual void apply(const ContributorContext &context, Wrench &wrench) = 0;

	// 0 disables the effect, 1 is full strength; the sim scales the contribution.
	double gain = 1.0;
};

} // namespace propwash
