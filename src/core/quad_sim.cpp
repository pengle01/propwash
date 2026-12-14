#include "core/quad_sim.h"

#include "core/aero.h"

#include <cmath>
#include <utility>

namespace propwash {

QuadSim::QuadSim(const DroneParams &params) {
	set_params(params);
	// The standard effects; each reads its settings from the parameters, so
	// live tuning reaches them without rebuilding.
	add_contributor(std::make_unique<DragContributor>());
	add_contributor(std::make_unique<GroundEffectContributor>());
	add_contributor(std::make_unique<PropWashContributor>());
	reset();
}

void QuadSim::set_params(const DroneParams &params) {
	params_ = params;
	mass_.mass_kg = params.body.mass_kg;
	mass_.inertia = params.body.inertia_kg_m2;
	if (!invert(mass_.inertia, mass_.inertia_inv)) {
		mass_.inertia_inv = Mat3{}; // degenerate data: fall back to identity, not NaN
	}
}

void QuadSim::reset(const Vec3 &position) {
	state_ = SimState{};
	state_.body.position = position;
	step_battery(params_.battery, state_.battery, 0.0, 0.0);
	for (const auto &contributor : contributors_) {
		contributor->reset();
	}
}

void QuadSim::add_contributor(std::unique_ptr<ForceContributor> contributor) {
	contributors_.push_back(std::move(contributor));
}

void QuadSim::step(const std::array<double, kRotorCount> &motor_commands, double dt) {
	RigidBodyState &body = state_.body;

	// Battery first, from the previous tick's current.
	step_battery(params_.battery, state_.battery, state_.total_current_a, dt);

	const Vec3 velocity_body = inverse_rotate(body.orientation, body.velocity - wind_world);
	const Vec3 up{ 0.0, 1.0, 0.0 };

	double thrust_total = 0.0;
	double current_total = 0.0;
	Vec3 torque_body;
	for (int i = 0; i < kRotorCount; ++i) {
		const RotorMount &rotor = params_.rotors[i];
		const Vec3 rotor_velocity = velocity_body + cross(body.angular_velocity, rotor.position);
		const MotorOutput out = step_motor(params_.motor, state_.rotor_omega_rad_s[i], motor_commands[i],
				state_.battery.bus_voltage_v, rotor_velocity.y, dt);

		state_.rotor_thrust_n[i] = out.thrust_n;
		thrust_total += out.thrust_n;
		current_total += out.bus_current_a;

		torque_body += cross(rotor.position, up * out.thrust_n);
		// The stator pushes the rotor one way; the frame is pushed the other.
		const double reaction = params_.reaction_includes_rotor_accel ? out.shaft_torque_nm : out.aero_torque_nm;
		torque_body += up * (-static_cast<double>(rotor.spin) * reaction);
	}
	state_.total_current_a = current_total;

	Wrench wrench;
	wrench.force_world = rotate(body.orientation, up * thrust_total) + Vec3{ 0.0, -gravity_m_s2 * mass_.mass_kg, 0.0 };
	wrench.torque_body = torque_body;

	if (!contributors_.empty()) {
		ContributorContext context;
		context.params = &params_;
		context.body = &body;
		context.rotor_omega_rad_s = state_.rotor_omega_rad_s;
		context.rotor_thrust_n = state_.rotor_thrust_n;
		context.time_s = state_.time_s;
		context.dt = dt;
		context.ground_present = ground_enabled;
		context.ground_height_m = ground_height_m;
		context.wind_world = wind_world;
		state_.aero = AeroTelemetry{};
		for (const auto &contributor : contributors_) {
			if (contributor->gain == 0.0) {
				continue;
			}
			Wrench extra;
			contributor->apply(context, extra, state_.aero);
			wrench.force_world += extra.force_world * contributor->gain;
			wrench.torque_body += extra.torque_body * contributor->gain;
		}
	}

	integrate(body, mass_, wrench, dt, integrator);
	state_.time_s += dt;

	state_.on_ground = false;
	if (ground_enabled) {
		const double rest_height = ground_height_m + params_.body.ground_clearance_m;
		if (body.position.y <= rest_height) {
			body.position.y = rest_height;
			if (body.velocity.y < 0.0) {
				body.velocity.y = 0.0;
			}
			// Crude contact friction so the craft settles instead of sliding forever.
			const double keep = std::exp(-dt / 0.05);
			body.velocity.x *= keep;
			body.velocity.z *= keep;
			body.angular_velocity = body.angular_velocity * keep;
			state_.on_ground = true;
		}
	}
}

} // namespace propwash
