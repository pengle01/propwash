#include "core/rigid_body.h"

namespace propwash {

namespace {

// Euler's rotation equation in the body frame, including the gyroscopic term.
Vec3 angular_accel(const MassProperties &mass, const Vec3 &omega, const Vec3 &torque) {
	return mass.inertia_inv * (torque - cross(omega, mass.inertia * omega));
}

// q_dot = 0.5 * q * (0, omega) for body-frame omega.
Quat quat_rate(const Quat &q, const Vec3 &omega) {
	const Quat r = q * Quat{ 0.0, omega.x, omega.y, omega.z };
	return { 0.5 * r.w, 0.5 * r.x, 0.5 * r.y, 0.5 * r.z };
}

Quat add_scaled(const Quat &q, const Quat &d, double s) {
	return { q.w + d.w * s, q.x + d.x * s, q.y + d.y * s, q.z + d.z * s };
}

void step_semi_implicit_euler(RigidBodyState &s, const MassProperties &mass, const Wrench &w, double dt) {
	// Velocities first, then positions from the new velocities.
	s.velocity += (w.force_world / mass.mass_kg) * dt;
	s.position += s.velocity * dt;

	// Midpoint evaluation of Euler's equation. A plain explicit step on the
	// gyroscopic term pumps energy into a tumble (measured: +2.7% in 5 s at
	// 500 Hz); the midpoint costs one more 3x3 product and removes almost all of it.
	const Vec3 omega_mid = s.angular_velocity + angular_accel(mass, s.angular_velocity, w.torque_body) * (0.5 * dt);
	s.angular_velocity += angular_accel(mass, omega_mid, w.torque_body) * dt;
	s.orientation = normalized(s.orientation * quat_from_rotation_vector(s.angular_velocity * dt));
}

void step_rk4(RigidBodyState &s, const MassProperties &mass, const Wrench &w, double dt) {
	// Constant force: the translational update is exact.
	const Vec3 accel = w.force_world / mass.mass_kg;
	s.position += s.velocity * dt + accel * (0.5 * dt * dt);
	s.velocity += accel * dt;

	const Vec3 w0 = s.angular_velocity;
	const Quat q0 = s.orientation;

	const Vec3 k1w = angular_accel(mass, w0, w.torque_body);
	const Quat k1q = quat_rate(q0, w0);

	const Vec3 w1 = w0 + k1w * (0.5 * dt);
	const Vec3 k2w = angular_accel(mass, w1, w.torque_body);
	const Quat k2q = quat_rate(add_scaled(q0, k1q, 0.5 * dt), w1);

	const Vec3 w2 = w0 + k2w * (0.5 * dt);
	const Vec3 k3w = angular_accel(mass, w2, w.torque_body);
	const Quat k3q = quat_rate(add_scaled(q0, k2q, 0.5 * dt), w2);

	const Vec3 w3 = w0 + k3w * dt;
	const Vec3 k4w = angular_accel(mass, w3, w.torque_body);
	const Quat k4q = quat_rate(add_scaled(q0, k3q, dt), w3);

	s.angular_velocity = w0 + (k1w + 2.0 * k2w + 2.0 * k3w + k4w) * (dt / 6.0);
	Quat q = q0;
	q = add_scaled(q, k1q, dt / 6.0);
	q = add_scaled(q, k2q, dt / 3.0);
	q = add_scaled(q, k3q, dt / 3.0);
	q = add_scaled(q, k4q, dt / 6.0);
	s.orientation = normalized(q);
}

} // namespace

void integrate(RigidBodyState &state, const MassProperties &mass, const Wrench &wrench, double dt, Integrator integrator) {
	switch (integrator) {
		case Integrator::RK4:
			step_rk4(state, mass, wrench, dt);
			break;
		case Integrator::SemiImplicitEuler:
		default:
			step_semi_implicit_euler(state, mass, wrench, dt);
			break;
	}
}

RigidBodyState interpolate(const RigidBodyState &a, const RigidBodyState &b, double alpha) {
	RigidBodyState r;
	r.position = a.position + (b.position - a.position) * alpha;
	r.orientation = slerp(a.orientation, b.orientation, alpha);
	r.velocity = a.velocity + (b.velocity - a.velocity) * alpha;
	r.angular_velocity = a.angular_velocity + (b.angular_velocity - a.angular_velocity) * alpha;
	return r;
}

} // namespace propwash
