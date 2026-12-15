#include "core/collision.h"

#include <algorithm>
#include <cmath>

namespace propwash {

namespace {

double component(const Vec3 &v, int axis) {
	return axis == 0 ? v.x : (axis == 1 ? v.y : v.z);
}

Vec3 unit_axis(int axis, double sign) {
	return { axis == 0 ? sign : 0.0, axis == 1 ? sign : 0.0, axis == 2 ? sign : 0.0 };
}

// 1 / effective mass of the body for an impulse along `direction_body` at
// `arm_body` (both body frame).
double inverse_effective_mass(const MassProperties &mass, const Vec3 &arm_body, const Vec3 &direction_body) {
	const Vec3 spin = mass.inertia_inv * cross(arm_body, direction_body);
	return 1.0 / mass.mass_kg + dot(direction_body, cross(spin, arm_body));
}

// Below this approach speed a contact does not bounce: it settles.
const double kRestSpeed = 0.4; // m/s

} // namespace

void CollisionWorld::clear() {
	boxes_.clear();
	near_.clear();
}

void CollisionWorld::add_box(const Vec3 &centre, const Quat &orientation, const Vec3 &size) {
	CollisionBox box;
	box.centre = centre;
	box.orientation = normalized(orientation);
	box.half = size * 0.5;
	box.reach = length(box.half);
	boxes_.push_back(box);
}

void CollisionWorld::focus(const Vec3 &point, double radius) {
	near_.clear();
	for (size_t i = 0; i < boxes_.size(); ++i) {
		const double limit = boxes_[i].reach + radius;
		const Vec3 d = boxes_[i].centre - point;
		if (dot(d, d) <= limit * limit) {
			near_.push_back(static_cast<int>(i));
		}
	}
}

bool CollisionWorld::sphere_contact(const Vec3 &centre, double radius, Contact &out) const {
	bool found = false;
	for (const int index : near_) {
		const CollisionBox &box = boxes_[static_cast<size_t>(index)];
		const Vec3 p = inverse_rotate(box.orientation, centre - box.centre);
		const Vec3 closest{ std::clamp(p.x, -box.half.x, box.half.x), std::clamp(p.y, -box.half.y, box.half.y), std::clamp(p.z, -box.half.z, box.half.z) };
		const Vec3 d = p - closest;
		const double distance = length(d);
		Vec3 normal_box;
		double depth;
		if (distance > 1e-9) {
			if (distance >= radius) {
				continue;
			}
			normal_box = d * (1.0 / distance);
			depth = radius - distance;
		} else {
			// The centre is inside the box: leave through the nearest face.
			int axis = 0;
			double least = 1e300;
			for (int a = 0; a < 3; ++a) {
				const double room = component(box.half, a) - std::fabs(component(p, a));
				if (room < least) {
					least = room;
					axis = a;
				}
			}
			normal_box = unit_axis(axis, component(p, axis) >= 0.0 ? 1.0 : -1.0);
			depth = least + radius;
		}
		if (!found || depth > out.depth) {
			out.normal = rotate(box.orientation, normal_box);
			out.depth = depth;
			found = true;
		}
	}
	return found;
}

double CollisionWorld::ray(const Vec3 &origin, const Vec3 &direction, double range, double min_face_half) const {
	double nearest = kNoHit;
	for (const int index : near_) {
		const CollisionBox &box = boxes_[static_cast<size_t>(index)];
		const Vec3 o = inverse_rotate(box.orientation, origin - box.centre);
		const Vec3 d = inverse_rotate(box.orientation, direction);
		// Slab test; remembers which face the ray enters through.
		double t_enter = 0.0, t_exit = range;
		int face = -1;
		bool miss = false;
		for (int a = 0; a < 3 && !miss; ++a) {
			const double oa = component(o, a), da = component(d, a), ha = component(box.half, a);
			if (std::fabs(da) < 1e-12) {
				miss = std::fabs(oa) > ha;
				continue;
			}
			double t0 = (-ha - oa) / da, t1 = (ha - oa) / da;
			if (t0 > t1) {
				std::swap(t0, t1);
			}
			if (t0 > t_enter) {
				t_enter = t0;
				face = a;
			}
			t_exit = std::min(t_exit, t1);
			miss = t_enter > t_exit;
		}
		if (miss || face < 0 || t_enter >= nearest) {
			continue; // missed, or the origin is inside the box
		}
		const int u = (face + 1) % 3, v = (face + 2) % 3;
		if (component(box.half, u) < min_face_half || component(box.half, v) < min_face_half) {
			continue;
		}
		nearest = t_enter;
	}
	return nearest;
}

ContactReport resolve_contacts(RigidBodyState &body, const MassProperties &mass, const CollisionWorld &world,
		const Vec3 *spheres_body, int sphere_count, double radius, double restitution, double friction,
		const GroundPlane &ground) {
	ContactReport report;
	const bool boxes = radius > 0.0 && world.size() > 0;
	if (!boxes && !ground.present) {
		return report;
	}
	struct Touch {
		Vec3 normal; // world
		Vec3 normal_body;
		Vec3 arm; // contact point relative to the centre of mass, body frame
		double depth = 0.0;
		double inverse_mass = 0.0; // along the normal
		double leave_speed = 0.0; // speed away from the surface to end with
		double impulse = 0.0; // accumulated, never negative
	};
	const auto point_velocity = [&body](const Vec3 &arm) {
		return body.velocity + rotate(body.orientation, cross(body.angular_velocity, arm));
	};
	const auto push = [&body, &mass](const Vec3 &direction, const Vec3 &direction_body, const Vec3 &arm, double impulse) {
		body.velocity += direction * (impulse / mass.mass_kg);
		body.angular_velocity += (mass.inertia_inv * cross(arm, direction_body)) * impulse;
	};

	// A sphere wedged in a corner touches a second box once it has been
	// pushed out of the first: two rounds.
	for (int round = 0; round < 2; ++round) {
		std::vector<Touch> touches;
		int ground_touches = 0;
		const auto add_touch = [&](const Vec3 &sphere_body, const Vec3 &normal, double sphere_radius, double depth) {
			Touch touch;
			touch.normal = normal;
			touch.normal_body = inverse_rotate(body.orientation, normal);
			touch.arm = sphere_body - touch.normal_body * sphere_radius;
			touch.depth = depth;
			touch.inverse_mass = inverse_effective_mass(mass, touch.arm, touch.normal_body);
			const double approach = -dot(point_velocity(touch.arm), touch.normal);
			if (approach > 0.0) {
				report.impact_speed_m_s = std::max(report.impact_speed_m_s, approach);
				touch.leave_speed = approach > kRestSpeed ? restitution * approach : 0.0;
			}
			touches.push_back(touch);
		};
		for (int s = 0; s < sphere_count; ++s) {
			const Vec3 centre = body.position + rotate(body.orientation, spheres_body[s]);
			Contact contact;
			if (boxes && world.sphere_contact(centre, radius, contact)) {
				add_touch(spheres_body[s], contact.normal, radius, contact.depth);
			}
			if (ground.present) {
				const double depth = ground.height_m + ground.radius - centre.y;
				if (depth > 0.0) {
					add_touch(spheres_body[s], { 0.0, 1.0, 0.0 }, ground.radius, depth);
					++ground_touches;
				}
			}
		}
		if (touches.empty()) {
			break;
		}
		report.contacts += static_cast<int>(touches.size()) - ground_touches;
		report.ground_contacts += ground_touches;

		// All the contacts are solved together, a little at a time, so two
		// guards meeting a wall at once share the hit instead of the first
		// taking all of it.
		for (int iteration = 0; iteration < 12; ++iteration) {
			for (Touch &touch : touches) {
				const double speed = dot(point_velocity(touch.arm), touch.normal);
				const double wanted = std::max(0.0, touch.impulse + (touch.leave_speed - speed) / touch.inverse_mass);
				push(touch.normal, touch.normal_body, touch.arm, wanted - touch.impulse);
				touch.impulse = wanted;
			}
		}
		// Friction against the slide along each surface.
		if (friction > 0.0) {
			for (const Touch &touch : touches) {
				const Vec3 velocity = point_velocity(touch.arm);
				const Vec3 slide = velocity - touch.normal * dot(velocity, touch.normal);
				const double slide_speed = length(slide);
				if (slide_speed < 1e-6 || touch.impulse <= 0.0) {
					continue;
				}
				const Vec3 t = slide * (1.0 / slide_speed);
				const Vec3 t_body = inverse_rotate(body.orientation, t);
				const double impulse = std::min(friction * touch.impulse, slide_speed / inverse_effective_mass(mass, touch.arm, t_body));
				push(t, t_body, touch.arm, -impulse);
			}
		}
		// Back out of the surfaces, allowing for what the earlier ones already moved.
		Vec3 moved;
		for (const Touch &touch : touches) {
			const double left = touch.depth - dot(moved, touch.normal);
			if (left > 0.0) {
				moved += touch.normal * left;
			}
		}
		body.position += moved;
	}
	return report;
}

} // namespace propwash
