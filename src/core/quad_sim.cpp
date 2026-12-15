#include "core/quad_sim.h"

#include "core/aero.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace propwash {

QuadSim::QuadSim(const DroneParams &params) {
	set_params(params);
	// The standard effects; each reads its settings from the parameters, so
	// live tuning reaches them without rebuilding.
	add_contributor(std::make_unique<DragContributor>());
	add_contributor(std::make_unique<GroundEffectContributor>());
	add_contributor(std::make_unique<SurfaceEffectContributor>());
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
	gusts_.reset(flight_seed);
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

	// Moving air: the steady wind plus this step's gusts. The downwash speed
	// for the ground recirculation comes from the last step's thrust.
	const FlawParams &flaw = params_.flaws;
	double induced_m_s = 0.0;
	if (params_.motor.prop_radius_m > 0.0) {
		const double disc_area = 3.14159265358979323846 * params_.motor.prop_radius_m * params_.motor.prop_radius_m;
		for (const double thrust : state_.rotor_thrust_n) {
			induced_m_s += std::sqrt(std::max(0.0, thrust) / (2.0 * params_.aero.air_density_kg_m3 * disc_area)) / kRotorCount;
		}
	}
	state_.gust_world = gusts_.advance(flaw, dt, ambient_air_scale, ground_enabled,
			body.position.y - ground_height_m, induced_m_s, params_.motor.prop_radius_m);
	const Vec3 air_world = wind_world + state_.gust_world;

	const Vec3 velocity_body = inverse_rotate(body.orientation, body.velocity - air_world);
	const Vec3 up{ 0.0, 1.0, 0.0 };
	// Weight off-centre: every rotor's lever arm is measured from the real centre of mass.
	const Vec3 cg_offset = flaws.cg_offset * (flaw.strength * flaw.cg_offset_m);

	double thrust_total = 0.0;
	double current_total = 0.0;
	Vec3 torque_body;
	for (int i = 0; i < kRotorCount; ++i) {
		RotorMount rotor = params_.rotors[i];
		rotor.position = rotor.position - cg_offset;
		const Vec3 rotor_velocity = velocity_body + cross(body.angular_velocity, rotor.position);
		MotorOutput out = step_motor(params_.motor, state_.rotor_omega_rad_s[i], motor_commands[i],
				state_.battery.bus_voltage_v, rotor_velocity.y, dt);

		// No two motors and props are the same: this one is a little strong or weak.
		out.thrust_n *= std::max(0.5, 1.0 + flaw.strength * flaw.thrust_mismatch * flaws.thrust[static_cast<size_t>(i)]);

		state_.rotor_thrust_n[i] = out.thrust_n;
		thrust_total += out.thrust_n;
		current_total += out.bus_current_a;

		torque_body += cross(rotor.position, up * out.thrust_n);
		// The stator pushes the rotor one way; the frame is pushed the other.
		const double reaction = params_.reaction_includes_rotor_accel ? out.shaft_torque_nm : out.aero_torque_nm;
		torque_body += up * (-static_cast<double>(rotor.spin) * reaction);
	}
	state_.total_current_a = current_total;

	// The boxes that matter this step: within reach of the craft's spheres
	// and of the surface effects' rays.
	const CollisionParams &collision = params_.collision;
	const double guard_radius = collision.guard_radius_m > 0.0 ? collision.guard_radius_m : 1.2 * params_.motor.prop_radius_m;
	double arm = 0.0;
	for (const RotorMount &rotor : params_.rotors) {
		arm = std::max(arm, length(rotor.position));
	}
	const bool solid_world = world.size() > 0;
	if (solid_world) {
		world.focus(body.position, arm + std::max(guard_radius, 4.0 * params_.motor.prop_radius_m) + length(body.velocity) * dt + 0.01);
	}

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
		context.wind_world = air_world;
		context.world = solid_world ? &world : nullptr;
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

	// Touching something solid: bounce, and spin from where it was touched.
	state_.impact_speed_m_s = 0.0;
	state_.contacts = 0;
	if (solid_world && guard_radius > 0.0) {
		Vec3 spheres[kRotorCount + 1];
		for (int i = 0; i < kRotorCount; ++i) {
			spheres[i] = params_.rotors[i].position;
		}
		spheres[kRotorCount] = {};
		const ContactReport report = resolve_contacts(body, mass_, world, spheres, kRotorCount + 1, guard_radius,
				std::clamp(collision.restitution, 0.0, 1.0), std::max(0.0, collision.friction));
		state_.impact_speed_m_s = report.impact_speed_m_s;
		state_.contacts = report.contacts;
	}

	state_.on_ground = false;
	if (ground_enabled) {
		const double rest_height = ground_height_m + params_.body.ground_clearance_m;
		if (body.position.y <= rest_height) {
			body.position.y = rest_height;
			if (body.velocity.y < 0.0) {
				state_.impact_speed_m_s = std::max(state_.impact_speed_m_s, -body.velocity.y);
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
