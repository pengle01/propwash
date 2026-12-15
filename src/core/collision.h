#pragma once

// Solid boxes around the craft and what happens when it touches one.
//
// The world is a set of oriented boxes (walls, a ceiling, gate bars, tree
// trunks, the short boxes that make up a hoop's ring). The craft is a few
// spheres: one around each rotor (the prop guard, or the prop itself) and one
// at the centre. A sphere that sinks into a box is pushed back out and the
// craft receives an impulse at the point of contact, so a clipped guard both
// bounces the craft and sets it spinning. The flat ground is one more
// surface, met by the same spheres.
//
// The boxes also serve the aerodynamic surface effects (ground, ceiling and
// wall effect), which ask how far a surface is along a ray.

#include <limits>
#include <vector>

#include "core/math.h"
#include "core/rigid_body.h"

namespace propwash {

struct CollisionBox {
	Vec3 centre; // m, world
	Quat orientation; // box -> world
	Vec3 half; // half extents along the box's own axes, m
	double reach = 0.0; // bounding radius
};

struct Contact {
	Vec3 normal; // world, unit, from the box towards the sphere
	double depth = 0.0; // how far the sphere is inside, m
};

class CollisionWorld {
public:
	void clear();
	void add_box(const Vec3 &centre, const Quat &orientation, const Vec3 &size);
	size_t size() const { return boxes_.size(); }

	// Picks the boxes within `radius` of `point`; the queries below look only
	// at those. Call once per step with a radius that covers every query.
	void focus(const Vec3 &point, double radius);

	// The deepest contact of a sphere with the focused boxes, if any.
	bool sphere_contact(const Vec3 &centre, double radius, Contact &out) const;

	// Distance along a ray (unit `direction`) to the nearest focused box face
	// within `range`, or infinity. Faces smaller than `min_face_half` in
	// either direction are ignored: a thin bar is not a wall.
	double ray(const Vec3 &origin, const Vec3 &direction, double range, double min_face_half) const;

	static constexpr double kNoHit = std::numeric_limits<double>::infinity();

private:
	std::vector<CollisionBox> boxes_;
	std::vector<int> near_;
};

struct ContactReport {
	double impact_speed_m_s = 0.0; // fastest approach speed into a surface this step
	int contacts = 0; // with boxes
	int ground_contacts = 0;
};

// The flat ground, for resolve_contacts. The craft's spheres meet it with
// their own `radius`, which is how high the craft's centre rests on it.
struct GroundPlane {
	bool present = false;
	double height_m = 0.0;
	double radius = 0.0;
};

// Pushes the craft's spheres (centres in the body frame, common `radius`) out
// of the focused boxes and applies the contact impulses. `restitution` is the
// share of the approach speed returned (0 = dead stop, 1 = perfect bounce);
// `friction` is the Coulomb coefficient. The ground, if present, is solved
// together with the boxes, so a craft can bounce, slide, tip over and lie on
// its side or back on it.
ContactReport resolve_contacts(RigidBodyState &body, const MassProperties &mass, const CollisionWorld &world,
		const Vec3 *spheres_body, int sphere_count, double radius, double restitution, double friction,
		const GroundPlane &ground = GroundPlane{});

} // namespace propwash
