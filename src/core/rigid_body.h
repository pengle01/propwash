#pragma once

// 6-DOF rigid body state and integrators. Engine-free.

#include "core/math.h"

namespace propwash {

struct RigidBodyState {
	Vec3 position; // m, world
	Quat orientation; // body -> world
	Vec3 velocity; // m/s, world
	Vec3 angular_velocity; // rad/s, body
};

struct MassProperties {
	double mass_kg = 1.0;
	Mat3 inertia; // kg*m^2, body frame
	Mat3 inertia_inv;
};

// Net load on the body for one step, held constant across the step.
struct Wrench {
	Vec3 force_world; // N
	Vec3 torque_body; // N*m
};

// Semi-implicit (symplectic) Euler is the default: at 250-2000 Hz the step is
// far below the body's dynamics, it needs one force evaluation per step, and
// the open quadrotor sims use the same class of cheap integrator. Its angular
// step evaluates the gyroscopic term at the midpoint, which keeps a free
// tumble's energy within 0.001% over 5 s at 500 Hz. RK4 (forces held constant
// across the stages) is available for comparison; it only improves the
// rotational kinematics and the gyroscopic term.
enum class Integrator {
	SemiImplicitEuler,
	RK4,
};

void integrate(RigidBodyState &state, const MassProperties &mass, const Wrench &wrench, double dt, Integrator integrator);

// Render-side blend between two physics states; alpha in [0, 1].
RigidBodyState interpolate(const RigidBodyState &a, const RigidBodyState &b, double alpha);

} // namespace propwash
