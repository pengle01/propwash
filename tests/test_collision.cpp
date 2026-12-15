// Solid boxes: contact, bounce, and the ceiling, wall and box-top effects.

#include <algorithm>
#include <cmath>
#include <string>

#include "core/aero.h"
#include "core/collision.h"
#include "core/flight_sim.h"
#include "core/params_io.h"
#include "test.h"

using namespace propwash;

namespace {

const double kRadToDeg = 57.29577951308232;
const double kDt = 1.0 / 1000.0;

double hover_throttle(const DroneParams &params) {
	double lo = 0.0, hi = 1.0;
	for (int k = 0; k < 24; ++k) {
		const double mid = 0.5 * (lo + hi);
		FlightSim craft(params);
		craft.fc.set_armed(true, {});
		RcInput rc;
		rc.throttle = mid;
		for (int i = 0; i < 600; ++i) {
			craft.step(rc, kDt);
			craft.sim.mutable_state().body = RigidBodyState{};
		}
		double thrust = 0.0;
		for (const double t : craft.sim.state().rotor_thrust_n) {
			thrust += t;
		}
		(thrust > params.body.mass_kg * craft.sim.gravity_m_s2 ? hi : lo) = mid;
	}
	return hi;
}

double kinetic_energy(const QuadSim &sim) {
	const RigidBodyState &b = sim.state().body;
	const Vec3 l = sim.params().body.inertia_kg_m2 * b.angular_velocity;
	return 0.5 * sim.params().body.mass_kg * dot(b.velocity, b.velocity) + 0.5 * dot(b.angular_velocity, l);
}

double tilt_deg(const QuadSim &sim) {
	return std::acos(std::clamp(rotate(sim.state().body.orientation, { 0.0, 1.0, 0.0 }).y, -1.0, 1.0)) * kRadToDeg;
}

// The whoop with no drag, wake or imperfections, and no surface effects
// unless a test turns them on. Collisions as in the preset.
DroneParams whoop() {
	DroneParams params = test::preset_file("tinywhoop.json");
	params.aero.rotor_drag_coeff = 0.0;
	params.aero.body_drag_area_m2 = {};
	params.aero.ground_effect_strength = 0.0;
	params.aero.ceiling_effect_strength = 0.0;
	params.aero.wall_effect_strength = 0.0;
	params.aero.prop_wash_strength = 0.0;
	params.motor.prop_effective_pitch_m = 0.0;
	params.flaws.strength = 0.0;
	return params;
}

// A dead craft drifting in zero gravity: only contacts change its motion.
QuadSim drifting(const DroneParams &params, const Vec3 &position, const Vec3 &velocity) {
	QuadSim sim(params);
	sim.gravity_m_s2 = 0.0;
	sim.reset(position);
	sim.mutable_state().body.velocity = velocity;
	return sim;
}

const std::array<double, kRotorCount> kMotorsOff{};

} // namespace

TEST(sphere_against_box_finds_faces_edges_and_the_inside) {
	CollisionWorld world;
	world.add_box({ 0.0, 0.0, 0.0 }, Quat{}, { 2.0, 2.0, 2.0 }); // from -1 to 1
	world.focus({}, 10.0);
	Contact c;
	CHECK(!world.sphere_contact({ 1.6, 0.0, 0.0 }, 0.5, c)); // clear of the face
	CHECK(world.sphere_contact({ 1.4, 0.0, 0.0 }, 0.5, c));
	CHECK_NEAR(c.normal.x, 1.0, 1e-12);
	CHECK_NEAR(c.depth, 0.1, 1e-12);
	// Off an edge: pushed out diagonally.
	CHECK(world.sphere_contact({ 1.3, 1.3, 0.0 }, 0.5, c));
	CHECK_NEAR(c.normal.x, std::sqrt(0.5), 1e-9);
	CHECK_NEAR(c.normal.y, std::sqrt(0.5), 1e-9);
	CHECK_NEAR(c.depth, 0.5 - 0.3 * std::sqrt(2.0), 1e-9);
	// Centre inside: out through the nearest face.
	CHECK(world.sphere_contact({ 0.0, 0.9, 0.2 }, 0.1, c));
	CHECK_NEAR(c.normal.y, 1.0, 1e-12);
	CHECK_NEAR(c.depth, 0.2, 1e-12);

	// A box turned 45 degrees about Y: its corner now points along X.
	CollisionWorld turned;
	turned.add_box({}, quat_from_rotation_vector({ 0.0, 0.7853981633974483, 0.0 }), { 2.0, 2.0, 2.0 });
	turned.focus({}, 10.0);
	CHECK(!turned.sphere_contact({ 1.45 + 0.1, 0.0, 0.0 }, 0.1, c));
	CHECK(turned.sphere_contact({ 1.45, 0.0, 0.0 }, 0.1, c));
	CHECK_NEAR(c.normal.x, 1.0, 1e-9);
	// Only focused boxes are seen.
	turned.focus({ 50.0, 0.0, 0.0 }, 1.0);
	CHECK(!turned.sphere_contact({ 1.45, 0.0, 0.0 }, 0.1, c));
}

TEST(rays_find_big_faces_within_range_only) {
	CollisionWorld world;
	world.add_box({ 0.0, 2.05, 0.0 }, Quat{}, { 3.0, 0.1, 3.0 }); // a ceiling, underside at 2.0
	world.add_box({ 1.0, 1.0, 0.0 }, Quat{}, { 0.04, 0.04, 2.0 }); // a thin bar
	world.focus({ 0.0, 1.0, 0.0 }, 10.0);
	CHECK_NEAR(world.ray({ 0.0, 1.5, 0.0 }, { 0.0, 1.0, 0.0 }, 1.0, 0.05), 0.5, 1e-12);
	CHECK(world.ray({ 0.0, 1.5, 0.0 }, { 0.0, 1.0, 0.0 }, 0.4, 0.05) == CollisionWorld::kNoHit); // out of range
	CHECK(world.ray({ 0.0, 1.5, 0.0 }, { 0.0, -1.0, 0.0 }, 5.0, 0.05) == CollisionWorld::kNoHit); // nothing below
	CHECK(world.ray({ 5.0, 1.5, 0.0 }, { 0.0, 1.0, 0.0 }, 1.0, 0.05) == CollisionWorld::kNoHit); // beside it
	// The bar is in the way of a sideways ray but too thin to count as a wall.
	CHECK_NEAR(world.ray({ 0.5, 1.0, 0.0 }, { 1.0, 0.0, 0.0 }, 1.0, 0.0), 0.48, 1e-12);
	CHECK(world.ray({ 0.5, 1.0, 0.0 }, { 1.0, 0.0, 0.0 }, 1.0, 0.05) == CollisionWorld::kNoHit);
	// From inside a box nothing is reported.
	CHECK(world.ray({ 0.0, 2.05, 0.0 }, { 0.0, 1.0, 0.0 }, 1.0, 0.05) == CollisionWorld::kNoHit);
}

TEST(a_square_hit_on_a_wall_bounces_back_with_the_set_share_of_its_speed) {
	const DroneParams params = whoop();
	const double radius = params.collision.guard_radius_m;
	QuadSim sim = drifting(params, { 0.0, 1.0, 0.0 }, { 2.0, 0.0, 0.0 });
	sim.world.add_box({ 0.55, 1.0, 0.0 }, Quat{}, { 0.1, 2.0, 2.0 }); // face at x = 0.5
	double hit = 0.0, furthest = -1.0;
	for (int i = 0; i < 600; ++i) {
		sim.step(kMotorsOff, kDt);
		hit = std::max(hit, sim.state().impact_speed_m_s);
		furthest = std::max(furthest, sim.state().body.position.x);
	}
	CHECK_NEAR(hit, 2.0, 1e-6);
	// The two leading guards (0.023 m ahead of the centre) stop at the face.
	CHECK(furthest <= 0.5 - radius - 0.023 + 1e-9);
	CHECK_NEAR(sim.state().body.velocity.x, -2.0 * params.collision.restitution, 0.05);
	CHECK(length(sim.state().body.angular_velocity) < 0.5); // square on: no spin to speak of
	CHECK(sim.state().body.position.x < 0.3); // and it is on its way back
}

TEST(clipping_one_guard_bounces_and_spins_the_craft) {
	const DroneParams params = whoop();
	QuadSim sim = drifting(params, { 0.0, 1.0, 0.0 }, { 2.0, 0.0, 0.0 });
	// A post that only one leading guard (the one at z = -0.023, reaching to
	// z = -0.043) meets: the post spans z = -0.07 to -0.03.
	sim.world.add_box({ 0.3, 1.0, -0.05 }, Quat{}, { 0.04, 2.0, 0.04 });
	const double before = kinetic_energy(sim);
	for (int i = 0; i < 300; ++i) {
		sim.step(kMotorsOff, kDt);
	}
	const RigidBodyState &body = sim.state().body;
	CHECK(std::fabs(body.angular_velocity.y) > 5.0); // set spinning about the vertical
	CHECK(body.velocity.x > 0.0 && body.velocity.x < 2.0); // slowed, not stopped: it glanced off
	CHECK(kinetic_energy(sim) < before);
}

TEST(no_contact_ever_adds_energy) {
	const DroneParams params = whoop();
	Random random(17);
	for (int trial = 0; trial < 60; ++trial) {
		const Vec3 velocity{ random.range(-4.0, 4.0), random.range(-4.0, 4.0), random.range(-4.0, 4.0) };
		QuadSim sim = drifting(params, { random.range(-0.2, 0.2), 1.0 + random.range(-0.2, 0.2), random.range(-0.2, 0.2) }, velocity);
		RigidBodyState &body = sim.mutable_state().body;
		body.orientation = quat_from_rotation_vector({ random.range(-3.0, 3.0), random.range(-3.0, 3.0), random.range(-3.0, 3.0) });
		body.angular_velocity = { random.range(-20.0, 20.0), random.range(-20.0, 20.0), random.range(-20.0, 20.0) };
		// A closed box of walls around it, 0.6 m to each side.
		for (int axis = 0; axis < 3; ++axis) {
			for (const double side : { -1.0, 1.0 }) {
				Vec3 centre{ 0.0, 1.0, 0.0 };
				Vec3 size{ 2.0, 2.0, 2.0 };
				(axis == 0 ? centre.x : (axis == 1 ? centre.y : centre.z)) += side * 0.65;
				(axis == 0 ? size.x : (axis == 1 ? size.y : size.z)) = 0.1;
				sim.world.add_box(centre, quat_from_rotation_vector({ 0.0, 0.0, 0.0 }), size);
			}
		}
		double energy = kinetic_energy(sim);
		int hits = 0;
		for (int i = 0; i < 2000; ++i) {
			sim.step(kMotorsOff, kDt);
			const double now = kinetic_energy(sim);
			CHECK(now <= energy * (1.0 + 1e-6) + 1e-12); // the margin is the free tumble's own rounding
			energy = now;
			hits += sim.state().contacts;
			const Vec3 &p = sim.state().body.position;
			CHECK(std::fabs(p.x) < 0.62 && std::fabs(p.y - 1.0) < 0.62 && std::fabs(p.z) < 0.62); // never through a wall
		}
		CHECK(hits > 0);
	}
}

TEST(a_craft_dropped_on_a_box_comes_to_rest_on_it) {
	const DroneParams params = whoop();
	QuadSim sim(params);
	sim.ground_enabled = true;
	sim.world.add_box({ 0.0, 0.15, 0.0 }, Quat{}, { 0.3, 0.3, 0.3 }); // top at 0.3
	sim.reset({ 0.0, 0.6, 0.0 });
	double hit = 0.0;
	for (int i = 0; i < 3000; ++i) {
		sim.step(kMotorsOff, kDt);
		hit = std::max(hit, sim.state().impact_speed_m_s);
	}
	CHECK_NEAR(hit, std::sqrt(2.0 * 9.80665 * (0.3 - params.collision.guard_radius_m)), 0.05); // the speed of the fall
	CHECK_NEAR(sim.state().body.position.y, 0.3 + params.collision.guard_radius_m, 1e-3);
	CHECK(length(sim.state().body.velocity) < 0.02);
	CHECK(tilt_deg(sim) < 1.0);
}

TEST(hitting_the_ground_reports_the_speed_of_the_fall) {
	QuadSim sim(whoop());
	sim.ground_enabled = true;
	sim.reset({ 0.0, 1.0, 0.0 });
	double hit = 0.0;
	for (int i = 0; i < 1500; ++i) {
		sim.step(kMotorsOff, kDt);
		hit = std::max(hit, sim.state().impact_speed_m_s);
	}
	CHECK_NEAR(hit, std::sqrt(2.0 * 9.80665 * (1.0 - sim.params().body.ground_clearance_m)), 0.05);
	CHECK(sim.state().on_ground);
}

TEST(flying_into_a_wall_bounces_wobbles_and_recovers) {
	const DroneParams params = whoop();
	FlightSim craft(params);
	craft.sim.world.add_box({ 0.0, 3.0, -1.05 }, Quat{}, { 4.0, 8.0, 0.1 }); // a wall ahead, face at z = -1
	craft.reset({ 0.0, 3.0, 0.0 });
	craft.fc.set_mode(FlightMode::Angle);
	craft.fc.set_armed(true, {});
	RcInput rc;
	rc.throttle = hover_throttle(params);
	for (int i = 0; i < 400; ++i) { // held there while the motors come up to speed
		craft.step(rc, kDt);
		craft.sim.mutable_state().body = RigidBodyState{ { 0.0, 3.0, 0.0 }, Quat{}, {}, {} };
	}
	rc.pitch = 0.25; // forward
	double hit = 0.0, worst_tilt = 0.0;
	int step = 0;
	for (; step < 3000 && hit == 0.0; ++step) {
		craft.step(rc, kDt);
		hit = craft.sim.state().impact_speed_m_s;
	}
	CHECK(hit > 0.8 && hit < params.collision.crash_speed_m_s); // a firm bump, not a crash
	rc.pitch = 0.0; // the pilot lets go
	for (int i = 0; i < 2500; ++i) {
		craft.step(rc, kDt);
		worst_tilt = std::max(worst_tilt, tilt_deg(craft.sim));
		CHECK(craft.sim.state().body.position.z > -1.0); // never through the wall
	}
	CHECK(worst_tilt > 3.0); // it was knocked about
	CHECK(tilt_deg(craft.sim) < 3.0); // and flew out of it
	CHECK_NEAR(craft.sim.state().body.position.y, 3.0, 1.5); // lost some height leaning forward and in the wobble, no more
	CHECK(length(craft.sim.state().body.angular_velocity) < 1.0);
}

TEST(ceiling_and_wall_effect_follow_their_formulas) {
	CHECK_NEAR(ceiling_effect_factor(0.02, 0.02, 1.5), 1.0 / 0.75, 1e-12); // one radius away
	CHECK_NEAR(ceiling_effect_factor(0.04, 0.02, 1.5), 1.0 / (1.0 - 1.0 / 16.0), 1e-12);
	CHECK_NEAR(ceiling_effect_factor(0.012, 0.02, 1.5), 1.5, 1e-12); // capped
	CHECK_NEAR(ceiling_effect_factor(CollisionWorld::kNoHit, 0.02, 1.5), 1.0, 1e-12);
	CHECK(ceiling_effect_factor(0.2, 0.02, 1.5) < 1.003);
	CHECK_NEAR(wall_effect_fraction(0.04, 0.02), 0.03125, 1e-12);
	CHECK_NEAR(wall_effect_fraction(0.02, 0.02), 0.1, 1e-12); // capped
	CHECK_NEAR(wall_effect_fraction(CollisionWorld::kNoHit, 0.02), 0.0, 1e-12);
}

TEST(a_whoop_is_sucked_onto_the_ceiling_and_needs_a_throttle_cut_to_drop) {
	DroneParams params = whoop();
	const double hover = hover_throttle(params);
	const double guard = params.collision.guard_radius_m;
	const auto fly = [&](double strength, double start_gap, double throttle_factor) {
		params.aero.ceiling_effect_strength = strength;
		FlightSim craft(params);
		craft.sim.world.add_box({ 0.0, 2.05, 0.0 }, Quat{}, { 3.0, 0.1, 3.0 }); // underside at 2.0
		const Vec3 start{ 0.0, 2.0 - start_gap, 0.0 };
		craft.reset(start);
		craft.fc.set_mode(FlightMode::Angle);
		craft.fc.set_armed(true, {});
		RcInput rc;
		rc.throttle = hover;
		for (int i = 0; i < 400; ++i) { // held there while the motors come up to speed
			craft.step(rc, kDt);
			craft.sim.mutable_state().body = RigidBodyState{ start, Quat{}, {}, {} };
		}
		for (int i = 0; i < 1500; ++i) {
			craft.step(rc, kDt);
		}
		rc.throttle = hover * throttle_factor;
		for (int i = 0; i < 1500; ++i) {
			craft.step(rc, kDt);
		}
		return craft.sim.state();
	};
	// Just under the ceiling at hover throttle: pulled up and held against it.
	const SimState stuck = fly(1.0, guard + 0.01, 1.0);
	CHECK_NEAR(stuck.body.position.y, 2.0 - guard, 2e-3);
	CHECK(stuck.aero.ceiling_effect_factor > 1.1);
	// Easing off a little is not enough; chopping the throttle is.
	CHECK_NEAR(fly(1.0, guard + 0.01, 0.95).body.position.y, 2.0 - guard, 2e-3);
	CHECK(fly(1.0, guard + 0.01, 0.6).body.position.y < 1.9);
	// Without the effect the same craft just hovers where it was put.
	const SimState plain = fly(0.0, guard + 0.01, 1.0);
	CHECK(plain.body.position.y < 2.0 - guard - 0.005);
	CHECK_NEAR(plain.aero.ceiling_effect_factor, 1.0, 1e-12);
	// A hand's width below the ceiling there is nothing to feel.
	CHECK(fly(1.0, 0.15, 1.0).aero.ceiling_effect_factor < 1.01);
}

TEST(a_wall_beside_the_rotors_draws_the_craft_towards_it) {
	DroneParams params = whoop();
	const double hover = hover_throttle(params);
	const auto drift = [&](double strength, const Vec3 &wall_size) {
		params.aero.wall_effect_strength = strength;
		FlightSim craft(params);
		// A wall to the right; the right-hand rotors (x = 0.023) are 0.03 m from it.
		craft.sim.world.add_box({ 0.023 + 0.03 + 0.5 * wall_size.x, 100.0, 0.0 }, Quat{}, wall_size);
		const Vec3 start{ 0.0, 100.0, 0.0 };
		craft.reset(start);
		craft.fc.set_mode(FlightMode::Angle);
		craft.fc.set_armed(true, {});
		RcInput rc;
		rc.throttle = hover;
		for (int i = 0; i < 400; ++i) { // held there while the motors come up to speed
			craft.step(rc, kDt);
			craft.sim.mutable_state().body = RigidBodyState{ start, Quat{}, {}, {} };
		}
		double pull = 0.0;
		for (int i = 0; i < 400; ++i) {
			craft.step(rc, kDt);
			pull = std::max(pull, craft.sim.state().aero.wall_pull_n);
		}
		return std::pair<double, double>(craft.sim.state().body.position.x, pull);
	};
	const auto pulled = drift(1.0, { 0.1, 2.0, 2.0 });
	CHECK(pulled.first > 0.001); // moved towards the wall
	CHECK(pulled.second > 0.002); // about one percent of its 0.26 N weight
	const auto none = drift(0.0, { 0.1, 2.0, 2.0 });
	CHECK(std::fabs(none.first) < 1e-6 && none.second == 0.0);
	const auto bar = drift(1.0, { 0.1, 2.0, 0.02 }); // a thin post is not a wall
	CHECK(std::fabs(bar.first) < 1e-6 && bar.second == 0.0);
}

TEST(ground_effect_is_felt_over_a_box_top_too) {
	DroneParams params = whoop();
	params.aero.ground_effect_strength = 1.0;
	const double radius = params.motor.prop_radius_m;
	FlightSim craft(params);
	craft.sim.ground_enabled = true;
	craft.sim.world.add_box({ 0.0, 0.9, 0.0 }, Quat{}, { 0.3, 0.2, 0.3 }); // top at 1.0, the floor far below
	RcInput rc;
	rc.throttle = hover_throttle(params);
	const auto factor_at = [&](const Vec3 &position) {
		craft.reset(position);
		craft.fc.set_armed(true, {});
		for (int i = 0; i < 300; ++i) {
			craft.step(rc, kDt);
			craft.sim.mutable_state().body = RigidBodyState{ position, Quat{}, {}, {} };
		}
		craft.step(rc, kDt);
		return craft.sim.state().aero.ground_effect_factor;
	};
	CHECK_NEAR(factor_at({ 0.0, 1.0 + 0.5 * radius, 0.0 }), ground_effect_factor(0.5 * radius, radius, params.aero.ground_effect_max), 0.01);
	CHECK(factor_at({ 0.0, 1.0 + 0.5 * radius, 0.0 }) > 1.15);
	CHECK_NEAR(factor_at({ 1.0, 1.0 + 0.5 * radius, 0.0 }), 1.0, 1e-3); // beside the box: only the far floor
}

TEST(a_level_drop_onto_the_floor_bounces_and_settles) {
	const DroneParams params = whoop();
	const double rest = params.body.ground_clearance_m;
	QuadSim sim(params);
	sim.ground_enabled = true;
	sim.reset({ 0.0, 1.0, 0.0 });
	double hit = 0.0, rebound_top = 0.0;
	bool landed = false;
	for (int i = 0; i < 4000; ++i) {
		sim.step(kMotorsOff, kDt);
		hit = std::max(hit, sim.state().impact_speed_m_s);
		landed = landed || sim.state().on_ground;
		if (landed) {
			rebound_top = std::max(rebound_top, sim.state().body.position.y - rest);
		}
		CHECK(sim.state().body.position.y > rest - 1e-6); // never into the floor
	}
	const double fall = 1.0 - rest;
	CHECK_NEAR(hit, std::sqrt(2.0 * 9.80665 * fall), 0.05);
	// It comes back up by restitution squared of the height it fell.
	CHECK_NEAR(rebound_top, params.collision.restitution * params.collision.restitution * fall, 0.03);
	CHECK_NEAR(sim.state().body.position.y, rest, 1e-4);
	CHECK(length(sim.state().body.velocity) < 0.02);
	CHECK(sim.state().on_ground);
	CHECK(tilt_deg(sim) < 0.5);
}

TEST(touching_down_with_sideways_speed_slides_to_a_stop) {
	const DroneParams params = whoop();
	QuadSim sim(params);
	sim.ground_enabled = true;
	sim.reset({ 0.0, params.body.ground_clearance_m + 0.02, 0.0 });
	sim.mutable_state().body.velocity = { 1.0, -0.2, 0.0 };
	for (int i = 0; i < 3000; ++i) {
		sim.step(kMotorsOff, kDt);
	}
	const RigidBodyState &body = sim.state().body;
	CHECK(length(body.velocity) < 0.02);
	CHECK(body.position.x > 0.03); // it did slide
	// No further than friction allows: v^2 / (2 mu g), with some room for the hop.
	CHECK(body.position.x < 1.5 * 1.0 / (2.0 * params.collision.friction * 9.80665) + 0.1);
	CHECK(body.position.y < 0.1);
}

TEST(a_craft_dropped_on_its_edge_or_back_ends_up_lying_still) {
	const DroneParams params = whoop();
	for (const double start_tilt : { 85.0, 130.0, 180.0 }) {
		QuadSim sim(params);
		sim.ground_enabled = true;
		sim.reset({ 0.0, 0.5, 0.0 });
		sim.mutable_state().body.orientation = quat_from_rotation_vector({ 0.0, 0.0, start_tilt / kRadToDeg });
		for (int i = 0; i < 6000; ++i) {
			sim.step(kMotorsOff, kDt);
			CHECK(sim.state().body.position.y > -1e-6);
		}
		const RigidBodyState &body = sim.state().body;
		CHECK(length(body.velocity) < 0.05);
		CHECK(length(body.angular_velocity) < 0.5);
		CHECK(body.position.y < 0.06); // lying on the floor, not balanced on an edge
		CHECK(sim.state().on_ground);
		if (start_tilt == 180.0) {
			CHECK(tilt_deg(sim) > 170.0); // dropped on its back, it stays on its back
		}
	}
}

TEST(the_floor_never_adds_energy) {
	const DroneParams params = whoop();
	const double weight = params.body.mass_kg * 9.80665;
	Random random(23);
	for (int trial = 0; trial < 40; ++trial) {
		QuadSim sim(params);
		sim.ground_enabled = true;
		sim.reset({ 0.0, random.range(0.2, 1.0), 0.0 });
		RigidBodyState &body = sim.mutable_state().body;
		body.orientation = quat_from_rotation_vector({ random.range(-3.0, 3.0), random.range(-3.0, 3.0), random.range(-3.0, 3.0) });
		body.velocity = { random.range(-3.0, 3.0), random.range(-3.0, 1.0), random.range(-3.0, 3.0) };
		body.angular_velocity = { random.range(-20.0, 20.0), random.range(-20.0, 20.0), random.range(-20.0, 20.0) };
		double energy = kinetic_energy(sim) + weight * sim.state().body.position.y;
		for (int i = 0; i < 3000; ++i) {
			sim.step(kMotorsOff, kDt);
			const double now = kinetic_energy(sim) + weight * sim.state().body.position.y;
			// The margin covers the integrator's own rounding and the push back out of the floor.
			CHECK(now <= energy + 2e-5 * (1.0 + energy));
			energy = now;
		}
		CHECK(length(sim.state().body.velocity) < 0.1); // and it has come to rest
	}
}

TEST(armed_on_the_floor_the_craft_sits_still_and_then_takes_off_cleanly) {
	for (const char *file : { "tinywhoop.json", "five_inch.json" }) {
		DroneParams params = test::preset_file(file);
		FlightSim craft(params);
		craft.sim.ground_enabled = true;
		craft.reset({ 0.0, params.body.ground_clearance_m, 0.0 });
		craft.fc.set_mode(FlightMode::Acro);
		craft.fc.set_armed(true, {});
		RcInput rc; // sticks centred, throttle at zero: motors at idle
		for (int i = 0; i < 3000; ++i) {
			craft.step(rc, kDt);
		}
		const RigidBodyState &idle = craft.sim.state().body;
		CHECK(std::hypot(idle.position.x, idle.position.z) < 0.01); // no creeping about
		CHECK(tilt_deg(craft.sim) < 1.0);
		CHECK(craft.sim.state().on_ground);
		rc.throttle = 0.6;
		for (int i = 0; i < 1000; ++i) {
			craft.step(rc, kDt);
		}
		CHECK(craft.sim.state().body.position.y > 0.5);
		CHECK(!craft.sim.state().on_ground);
		CHECK(tilt_deg(craft.sim) < 3.0);
	}
}

TEST(presets_carry_collision_settings_and_the_writer_keeps_them) {
	for (const char *file : { "five_inch.json", "tinywhoop.json" }) {
		const DroneParams &params = test::preset_file(file);
		CHECK(params.collision.guard_radius_m >= params.motor.prop_radius_m);
		CHECK(params.collision.restitution > 0.0 && params.collision.restitution < 1.0);
		CHECK(params.collision.crash_speed_m_s > 1.0);
		CHECK(params.aero.ceiling_effect_strength > 0.0 && params.aero.wall_effect_strength > 0.0);
		DroneParams changed = params;
		changed.collision.restitution = 0.77;
		changed.collision.crash_speed_m_s = 9.5;
		changed.aero.ceiling_effect_max = 1.3;
		DroneParams back;
		std::string error;
		CHECK(load_drone_params(drone_params_to_json(changed), back, error));
		CHECK_NEAR(back.collision.restitution, 0.77, 1e-12);
		CHECK_NEAR(back.collision.crash_speed_m_s, 9.5, 1e-12);
		CHECK_NEAR(back.collision.guard_radius_m, params.collision.guard_radius_m, 1e-12);
		CHECK_NEAR(back.aero.ceiling_effect_max, 1.3, 1e-12);
	}
	DroneParams bad = test::preset();
	bad.collision.restitution = 1.5;
	DroneParams out;
	std::string error;
	CHECK(!load_drone_params(drone_params_to_json(bad), out, error));
}
