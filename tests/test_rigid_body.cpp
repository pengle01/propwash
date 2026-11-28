#include "core/fixed_step.h"
#include "core/rigid_body.h"
#include "test.h"

using namespace propwash;

namespace {

const Integrator kIntegrators[] = { Integrator::SemiImplicitEuler, Integrator::RK4 };
const double kRates[] = { 250.0, 500.0, 1000.0, 2000.0 };

MassProperties make_mass(double mass, double ixx, double iyy, double izz) {
	MassProperties m;
	m.mass_kg = mass;
	m.inertia = Mat3::diagonal(ixx, iyy, izz);
	invert(m.inertia, m.inertia_inv);
	return m;
}

double quat_norm(const Quat &q) {
	return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

} // namespace

TEST(math_quaternion_rotation) {
	// 90 degrees about +Y turns -Z (forward) into -X (left): a left yaw.
	const double half_pi = 1.5707963267948966;
	const Quat q = quat_from_rotation_vector({ 0.0, half_pi, 0.0 });
	const Vec3 v = rotate(q, { 0.0, 0.0, -1.0 });
	CHECK_NEAR(v.x, -1.0, 1e-12);
	CHECK_NEAR(v.y, 0.0, 1e-12);
	CHECK_NEAR(v.z, 0.0, 1e-12);
	const Vec3 back = inverse_rotate(q, v);
	CHECK_NEAR(back.z, -1.0, 1e-12);

	// Slerp hits both ends and the half-way rotation.
	const Quat mid = slerp(Quat{}, q, 0.5);
	const Quat expect = quat_from_rotation_vector({ 0.0, half_pi / 2.0, 0.0 });
	CHECK_NEAR(mid.w, expect.w, 1e-12);
	CHECK_NEAR(mid.y, expect.y, 1e-12);
	CHECK_NEAR(slerp(Quat{}, q, 1.0).y, q.y, 1e-12);
}

TEST(math_matrix_inverse) {
	Mat3 a;
	a.m[0][0] = 2.0;
	a.m[0][1] = 0.5;
	a.m[1][0] = 0.5;
	a.m[1][1] = 3.0;
	a.m[2][2] = 4.0;
	Mat3 inv;
	CHECK(invert(a, inv));
	const Vec3 v{ 1.0, -2.0, 3.0 };
	const Vec3 r = inv * (a * v);
	CHECK_NEAR(r.x, v.x, 1e-12);
	CHECK_NEAR(r.y, v.y, 1e-12);
	CHECK_NEAR(r.z, v.z, 1e-12);

	Mat3 singular = Mat3::diagonal(1.0, 0.0, 1.0);
	CHECK(!invert(singular, inv));
}

TEST(rigid_body_free_fall) {
	const double g = 9.80665;
	const MassProperties mass = make_mass(0.65, 0.003, 0.005, 0.003);
	for (Integrator integrator : kIntegrators) {
		for (double hz : kRates) {
			const double dt = 1.0 / hz;
			RigidBodyState s;
			const int steps = static_cast<int>(hz); // 1 second
			for (int i = 0; i < steps; ++i) {
				integrate(s, mass, { { 0.0, -g * mass.mass_kg, 0.0 }, {} }, dt, integrator);
			}
			CHECK_NEAR(s.velocity.y, -g, 1e-9);
			if (integrator == Integrator::RK4) {
				CHECK_NEAR(s.position.y, -0.5 * g, 1e-9);
			} else {
				// Semi-implicit Euler overshoots the drop by g*dt*t/2.
				CHECK_NEAR(s.position.y, -0.5 * g - 0.5 * g * dt, 1e-9);
			}
			CHECK_NEAR(s.position.x, 0.0, 1e-12);
		}
	}
}

TEST(rigid_body_constant_torque_about_principal_axis) {
	const MassProperties mass = make_mass(0.65, 0.003, 0.005, 0.002);
	for (Integrator integrator : kIntegrators) {
		RigidBodyState s;
		const double dt = 1.0 / 500.0;
		for (int i = 0; i < 250; ++i) { // 0.5 s
			integrate(s, mass, { {}, { 0.0, 0.01, 0.0 } }, dt, integrator);
		}
		// omega = torque * t / I
		CHECK_NEAR(s.angular_velocity.y, 0.01 * 0.5 / 0.005, 1e-9);
		CHECK_NEAR(s.angular_velocity.x, 0.0, 1e-12);
		CHECK_NEAR(quat_norm(s.orientation), 1.0, 1e-12);
	}
}

TEST(rigid_body_torque_free_tumble_conserves_momentum_and_energy) {
	// Asymmetric body spinning mostly about its unstable middle axis.
	const MassProperties mass = make_mass(0.65, 0.0029, 0.0045, 0.0025);
	for (Integrator integrator : kIntegrators) {
		for (double hz : kRates) {
			const double dt = 1.0 / hz;
			RigidBodyState s;
			s.angular_velocity = { 12.0, 0.5, 3.0 };
			const Vec3 l0 = rotate(s.orientation, mass.inertia * s.angular_velocity);
			const double e0 = 0.5 * dot(s.angular_velocity, mass.inertia * s.angular_velocity);

			const int steps = static_cast<int>(5.0 * hz); // 5 seconds
			for (int i = 0; i < steps; ++i) {
				integrate(s, mass, {}, dt, integrator);
			}

			const Vec3 l1 = rotate(s.orientation, mass.inertia * s.angular_velocity);
			const double e1 = 0.5 * dot(s.angular_velocity, mass.inertia * s.angular_velocity);
			const double l_error = length(l1 - l0) / length(l0);
			const double e_error = std::fabs(e1 - e0) / e0;

			// Drift shrinks with the step. Measured for semi-implicit Euler at
			// 500 Hz: momentum 0.24%, energy 0.0008%. RK4 is far inside.
			const double scale = 500.0 / hz;
			const bool rk4 = integrator == Integrator::RK4;
			CHECK(l_error < (rk4 ? 1e-6 : 0.005 * scale));
			CHECK(e_error < (rk4 ? 1e-6 : 1e-4 * scale));
			CHECK_NEAR(quat_norm(s.orientation), 1.0, 1e-12);
		}
	}
}

TEST(rigid_body_interpolation) {
	RigidBodyState a;
	RigidBodyState b;
	b.position = { 2.0, 4.0, -6.0 };
	b.orientation = quat_from_rotation_vector({ 0.0, 1.0, 0.0 });
	const RigidBodyState mid = interpolate(a, b, 0.25);
	CHECK_NEAR(mid.position.x, 0.5, 1e-12);
	CHECK_NEAR(mid.position.y, 1.0, 1e-12);
	CHECK_NEAR(mid.position.z, -1.5, 1e-12);
	const Quat expect = quat_from_rotation_vector({ 0.0, 0.25, 0.0 });
	CHECK_NEAR(mid.orientation.w, expect.w, 1e-12);
	CHECK_NEAR(mid.orientation.y, expect.y, 1e-12);
}

TEST(fixed_step_runs_whole_steps_and_keeps_remainder) {
	FixedStepLoop loop;
	loop.set_rate_hz(500.0);
	int count = 0;
	const auto step = [&count](double dt) {
		CHECK_NEAR(dt, 0.002, 1e-15);
		++count;
	};
	CHECK(loop.advance(0.005, step) == 2);
	CHECK_NEAR(loop.alpha(), 0.5, 1e-9);
	CHECK(loop.advance(0.001, step) == 1);
	CHECK_NEAR(loop.alpha(), 0.0, 1e-9);
	CHECK(count == 3);
}

TEST(fixed_step_clamps_long_frames) {
	FixedStepLoop loop;
	loop.set_rate_hz(500.0);
	int count = 0;
	loop.advance(10.0, [&count](double) { ++count; });
	CHECK(count <= 126); // 0.25 s at 500 Hz, give or take rounding
	CHECK(count >= 124);
}

TEST(fixed_step_is_independent_of_frame_rate) {
	// One second of wall time at 30, 60 and 144 fps gives the same step count.
	for (double hz : kRates) {
		for (double fps : { 30.0, 60.0, 144.0 }) {
			FixedStepLoop loop;
			loop.set_rate_hz(hz);
			int count = 0;
			for (int frame = 0; frame < static_cast<int>(fps); ++frame) {
				loop.advance(1.0 / fps, [&count](double) { ++count; });
				CHECK(loop.alpha() >= 0.0 && loop.alpha() < 1.0);
			}
			CHECK(std::abs(count - static_cast<int>(hz)) <= 1);
		}
	}
}
