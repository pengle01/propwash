#pragma once

#include <array>
#include <memory>
#include <vector>

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include "core/fixed_step.h"
#include "core/flight_sim.h"

namespace godot {

// Bridge between Godot and the engine-free sim core (src/core/). It owns the
// fixed-step loop: GDScript hands it the frame time and the stick positions,
// the flight controller and physics run in C++, and GDScript reads back a
// transform interpolated between the last two physics states.
// The core uses Godot's axes (+Y up, -Z forward), so no conversion is needed.
class SimCore : public Node {
	GDCLASS(SimCore, Node)

protected:
	static void _bind_methods();

public:
	void _ready() override;

	// Loads a drone preset (JSON, e.g. "res://presets/five_inch.json") and
	// resets the craft. Returns false and logs an error if the file is bad.
	bool load_preset(const String &path);
	bool is_loaded() const { return craft_ != nullptr; }

	// The current drone parameters and tune as preset JSON, every setting
	// written out. The tuning UI edits this and hands it back.
	String get_preset_json() const;

	// Applies preset JSON. keep_state = true changes the parameters of the
	// craft in flight (live tuning); false builds a fresh craft at rest.
	// Returns "" on success, or what is wrong; nothing changes on an error.
	String apply_preset_json(const String &json_text, bool keep_state);

	// 0 = Acro, 1 = Angle, 2 = Horizon. Can change in flight.
	void set_flight_mode(int mode);
	int get_flight_mode() const { return static_cast<int>(mode_); }

	// Put the craft at rest at `position`, disarmed, with a full battery.
	void reset(const Vector3 &position);

	// Stops the craft where it is (after a crash): no linear or angular velocity.
	void halt();

	// Stick positions, as a transmitter sends them: throttle 0..1; roll, pitch
	// and yaw -1..1 (+ = stick right / forward / right).
	void set_sticks(double throttle, double roll, double pitch, double yaw);

	// Arming is refused while the throttle stick is above 5%. Returns the
	// armed state afterwards.
	bool set_armed(bool armed);
	bool is_armed() const;

	// Runs every whole physics step that fits in `frame_time_s`. Returns the step count.
	int advance(double frame_time_s);

	// Craft pose blended between the two most recent physics states.
	Transform3D get_interpolated_transform() const;

	// Rotor positions in the body frame, for building the visual.
	PackedVector3Array get_rotor_positions() const;

	// Snapshot for the HUD: rotor rpm, thrust, bus voltage, current, speed...
	Dictionary get_telemetry() const;

	void set_tick_rate_hz(double hz);
	double get_tick_rate_hz() const { return loop_.rate_hz(); }

	// 0 = semi-implicit Euler (default), 1 = RK4.
	void set_integrator(int integrator);
	int get_integrator() const;

	void set_ground_enabled(bool enabled);
	bool is_ground_enabled() const { return ground_enabled_; }
	// Scales the ambient gusts of the preset: 1 outdoors, near 0 in a closed room.
	void set_ambient_air_scale(double scale);
	double get_ambient_air_scale() const { return ambient_air_scale_; }

	// The solid boxes of the map (walls, bars, trunks...), which the craft
	// bounces off. `box` places the box's centre and axes; `size` is its full
	// extent along those axes. They stay until cleared, across resets and presets.
	void clear_obstacles();
	void add_obstacle_box(const Transform3D &box, const Vector3 &size);
	int get_obstacle_count() const { return static_cast<int>(boxes_.size()); }

private:
	std::unique_ptr<propwash::FlightSim> craft_;
	propwash::FixedStepLoop loop_;
	propwash::RigidBodyState previous_;
	propwash::RigidBodyState current_;
	propwash::Integrator integrator_ = propwash::Integrator::SemiImplicitEuler;
	bool ground_enabled_ = true;
	double ambient_air_scale_ = 1.0;
	propwash::FlightMode mode_ = propwash::FlightMode::Acro;
	propwash::RcInput sticks_;
	int steps_last_frame_ = 0;

	struct Box {
		propwash::Vec3 centre;
		propwash::Quat orientation;
		propwash::Vec3 size;
	};
	std::vector<Box> boxes_;
	double impact_last_frame_ = 0.0; // fastest hit during the last advance(), m/s
	bool touching_last_frame_ = false;
};

} // namespace godot
