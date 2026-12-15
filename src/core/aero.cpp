#include "core/aero.h"

#include <algorithm>
#include <cmath>

namespace propwash {

namespace {

constexpr double kPi = 3.14159265358979323846;
const Vec3 kUp{ 0.0, 1.0, 0.0 };

// Rotor velocity through the air, in the body frame.
Vec3 rotor_air_velocity(const ContributorContext &context, int rotor) {
	const RigidBodyState &body = *context.body;
	const Vec3 velocity_body = inverse_rotate(body.orientation, body.velocity - context.wind_world);
	return velocity_body + cross(body.angular_velocity, context.params->rotors[static_cast<size_t>(rotor)].position);
}

// A change of one rotor's thrust, as a load on the body.
void add_rotor_thrust(const ContributorContext &context, int rotor, double thrust_n, Wrench &wrench) {
	wrench.force_world += rotate(context.body->orientation, kUp * thrust_n);
	wrench.torque_body += cross(context.params->rotors[static_cast<size_t>(rotor)].position, kUp * thrust_n);
}

double smooth_step(double edge0, double edge1, double x) {
	const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}

// Small deterministic generator for the fixed noise frequencies and phases.
struct Lcg {
	unsigned long long state;
	double next() { // 0..1
		state = state * 6364136223846793005ULL + 1442695040888963407ULL;
		return static_cast<double>((state >> 11) & ((1ULL << 53) - 1)) / static_cast<double>(1ULL << 53);
	}
};

} // namespace

void DragContributor::apply(const ContributorContext &context, Wrench &wrench, AeroTelemetry &telemetry) {
	const AeroParams &aero = context.params->aero;
	const RigidBodyState &body = *context.body;
	const Vec3 v = inverse_rotate(body.orientation, body.velocity - context.wind_world);

	Vec3 force_body;
	if (aero.rotor_drag_coeff > 0.0) {
		double rotor_speed = 0.0;
		for (const double omega : context.rotor_omega_rad_s) {
			rotor_speed += std::fabs(omega);
		}
		const double k = aero.rotor_drag_coeff * rotor_speed;
		force_body += Vec3{ -k * v.x, 0.0, -k * v.z }; // in the rotor plane only
	}
	const double q = 0.5 * aero.air_density_kg_m3;
	force_body += Vec3{
		-q * aero.body_drag_area_m2.x * std::fabs(v.x) * v.x,
		-q * aero.body_drag_area_m2.y * std::fabs(v.y) * v.y,
		-q * aero.body_drag_area_m2.z * std::fabs(v.z) * v.z,
	};

	const Vec3 force_world = rotate(body.orientation, force_body);
	wrench.force_world += force_world;
	telemetry.drag_force_world = force_world * gain;
}

double ground_effect_factor(double height_m, double radius_m, double max_factor) {
	if (radius_m <= 0.0 || max_factor <= 1.0) {
		return 1.0;
	}
	const double ratio = radius_m / (4.0 * std::max(height_m, 1e-6));
	if (ratio >= 1.0) {
		return max_factor;
	}
	return std::min(max_factor, 1.0 / (1.0 - ratio * ratio));
}

void GroundEffectContributor::apply(const ContributorContext &context, Wrench &wrench, AeroTelemetry &telemetry) {
	const AeroParams &aero = context.params->aero;
	const double radius = context.params->motor.prop_radius_m;
	if (aero.ground_effect_strength <= 0.0 || radius <= 0.0 || (!context.ground_present && context.world == nullptr)) {
		return;
	}
	const RigidBodyState &body = *context.body;
	// How squarely the rotors face the ground: none when on edge or inverted.
	const Vec3 axis = rotate(body.orientation, kUp);
	const double facing = axis.y;
	if (facing <= 0.0) {
		return;
	}
	double mean = 0.0;
	for (int i = 0; i < kRotorCount; ++i) {
		const Vec3 rotor_world = body.position + rotate(body.orientation, context.params->rotors[static_cast<size_t>(i)].position);
		// Distance along the rotor axis to the ground, or to the top of a
		// solid thing under the rotor (a box, a roof), whichever is nearer.
		double height = CollisionWorld::kNoHit;
		if (context.ground_present) {
			height = std::max(0.0, rotor_world.y - context.ground_height_m) / facing;
		}
		if (context.world != nullptr) {
			height = std::min(height, context.world->ray(rotor_world, axis * -1.0, 4.0 * radius, 1.5 * radius));
		}
		const double factor = 1.0 + (ground_effect_factor(height, radius, aero.ground_effect_max) - 1.0) * facing * aero.ground_effect_strength;
		add_rotor_thrust(context, i, context.rotor_thrust_n[static_cast<size_t>(i)] * (factor - 1.0), wrench);
		mean += factor / kRotorCount;
	}
	telemetry.ground_effect_factor = 1.0 + (mean - 1.0) * gain;
}

double ceiling_effect_factor(double distance_m, double radius_m, double max_factor) {
	if (radius_m <= 0.0 || max_factor <= 1.0) {
		return 1.0;
	}
	const double ratio = radius_m / (2.0 * std::max(distance_m, 1e-6));
	if (ratio >= 1.0) {
		return max_factor;
	}
	return std::min(max_factor, 1.0 / (1.0 - ratio * ratio));
}

double wall_effect_fraction(double distance_m, double radius_m) {
	if (radius_m <= 0.0) {
		return 0.0;
	}
	const double ratio = radius_m / std::max(distance_m, 0.5 * radius_m);
	return std::min(0.1, 0.125 * ratio * ratio);
}

void SurfaceEffectContributor::apply(const ContributorContext &context, Wrench &wrench, AeroTelemetry &telemetry) {
	const AeroParams &aero = context.params->aero;
	const double radius = context.params->motor.prop_radius_m;
	if (context.world == nullptr || radius <= 0.0 || (aero.ceiling_effect_strength <= 0.0 && aero.wall_effect_strength <= 0.0)) {
		return;
	}
	const RigidBodyState &body = *context.body;
	const Vec3 axis = rotate(body.orientation, kUp);
	// The four directions in the rotor plane, for the walls.
	const Vec3 sideways_body[4] = { { 1.0, 0.0, 0.0 }, { -1.0, 0.0, 0.0 }, { 0.0, 0.0, 1.0 }, { 0.0, 0.0, -1.0 } };
	const double range = 4.0 * radius;
	const double min_face = 1.5 * radius;
	double mean = 0.0;
	Vec3 pull_world;
	for (int i = 0; i < kRotorCount; ++i) {
		const Vec3 mount = context.params->rotors[static_cast<size_t>(i)].position;
		const Vec3 rotor_world = body.position + rotate(body.orientation, mount);
		const double thrust = context.rotor_thrust_n[static_cast<size_t>(i)];
		double factor = 1.0;
		if (aero.ceiling_effect_strength > 0.0) {
			const double distance = context.world->ray(rotor_world, axis, range, min_face);
			factor = 1.0 + (ceiling_effect_factor(distance, radius, aero.ceiling_effect_max) - 1.0) * aero.ceiling_effect_strength;
			add_rotor_thrust(context, i, thrust * (factor - 1.0), wrench);
		}
		mean += factor / kRotorCount;
		if (aero.wall_effect_strength > 0.0 && thrust > 0.0) {
			for (const Vec3 &direction_body : sideways_body) {
				const Vec3 direction = rotate(body.orientation, direction_body);
				const double distance = context.world->ray(rotor_world, direction, range, min_face);
				if (distance == CollisionWorld::kNoHit) {
					continue;
				}
				const double force = thrust * wall_effect_fraction(distance, radius) * aero.wall_effect_strength;
				wrench.force_world += direction * force;
				wrench.torque_body += cross(mount, direction_body * force);
				pull_world += direction * force;
			}
		}
	}
	telemetry.ceiling_effect_factor = 1.0 + (mean - 1.0) * gain;
	telemetry.wall_pull_n = length(pull_world) * gain;
}

double prop_wash_band(double descent_over_vh, double in_plane_over_vh) {
	const double descent = smooth_step(0.3, 0.7, descent_over_vh) * (1.0 - smooth_step(1.3, 1.8, descent_over_vh));
	return descent * (1.0 - smooth_step(0.75, 0.95, in_plane_over_vh));
}

PropWashContributor::PropWashContributor() {
	Lcg random{ 0x5eed5eedULL };
	for (auto &rotor : sines_) {
		for (int k = 0; k < kSines; ++k) {
			// One sine per slice of the band, so every rotor covers the whole
			// band, at its own frequencies and phases.
			rotor[static_cast<size_t>(k)].band_position = (k + random.next()) / kSines;
			rotor[static_cast<size_t>(k)].start_phase = 2.0 * kPi * random.next();
		}
	}
	reset();
}

void PropWashContributor::reset() {
	for (auto &rotor : sines_) {
		for (Sine &sine : rotor) {
			sine.phase = sine.start_phase;
		}
	}
}

void PropWashContributor::apply(const ContributorContext &context, Wrench &wrench, AeroTelemetry &telemetry) {
	const AeroParams &aero = context.params->aero;
	const double radius = context.params->motor.prop_radius_m;
	if (aero.prop_wash_strength <= 0.0 || radius <= 0.0) {
		return;
	}
	const double disc_area = kPi * radius * radius;
	const double f_min = std::max(0.1, aero.prop_wash_min_hz);
	const double f_max = std::max(f_min, aero.prop_wash_max_hz);
	double mean_level = 0.0;

	for (int i = 0; i < kRotorCount; ++i) {
		// Unit-variance noise; the phases advance whether or not the rotor is
		// in the band, so the pattern does not restart on every entry.
		double noise = 0.0;
		for (Sine &sine : sines_[static_cast<size_t>(i)]) {
			const double hz = f_min * std::pow(f_max / f_min, sine.band_position); // log-spaced
			sine.phase = std::fmod(sine.phase + 2.0 * kPi * hz * context.dt, 2.0 * kPi);
			noise += std::sin(sine.phase);
		}
		noise *= std::sqrt(2.0 / kSines);

		const double thrust = context.rotor_thrust_n[static_cast<size_t>(i)];
		if (thrust <= 0.0) {
			continue;
		}
		// Induced velocity of this rotor at its present thrust.
		const double v_h = std::sqrt(thrust / (2.0 * aero.air_density_kg_m3 * disc_area));
		const Vec3 v = rotor_air_velocity(context, i);
		const double level = prop_wash_band(-v.y / v_h, std::hypot(v.x, v.z) / v_h);
		if (level <= 0.0) {
			continue;
		}
		const double change = -level * aero.prop_wash_strength * (aero.prop_wash_mean_loss + aero.prop_wash_amplitude * noise);
		// Never more than the rotor's whole thrust, never a large gain.
		add_rotor_thrust(context, i, thrust * std::clamp(change, -1.0, 0.5), wrench);
		mean_level += level / kRotorCount;
	}
	telemetry.prop_wash_level = mean_level;
}

} // namespace propwash
