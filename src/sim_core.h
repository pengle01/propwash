#pragma once

#include <array>
#include <memory>

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include "core/fixed_step.h"
#include "core/mixer.h"
#include "core/quad_sim.h"

namespace godot {

// Bridge between Godot and the engine-free sim core (src/core/). It owns the
// fixed-step loop: GDScript hands it the frame time and the stick demands, and
// reads back a transform interpolated between the last two physics states.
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
	bool is_loaded() const { return sim_ != nullptr; }

	// Put the craft at rest at `position` with stopped rotors and a full battery.
	void reset(const Vector3 &position);

	// Direct mixer demands (no flight controller yet, M1): throttle 0..1;
	// roll (+ right), pitch (+ nose up), yaw (+ nose right) in motor-command units.
	void set_inputs(double throttle, double roll, double pitch, double yaw);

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

private:
	std::unique_ptr<propwash::QuadSim> sim_;
	propwash::MixerTable mixer_;
	propwash::FixedStepLoop loop_;
	propwash::RigidBodyState previous_;
	propwash::RigidBodyState current_;
	propwash::Integrator integrator_ = propwash::Integrator::SemiImplicitEuler;
	bool ground_enabled_ = true;
	double throttle_ = 0.0;
	double roll_ = 0.0;
	double pitch_ = 0.0;
	double yaw_ = 0.0;
	std::array<double, propwash::kRotorCount> commands_{};
	int steps_last_frame_ = 0;
};

} // namespace godot
