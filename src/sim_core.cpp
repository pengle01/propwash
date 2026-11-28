#include "sim_core.h"

#include <algorithm>
#include <string>

#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "core/params_io.h"

using namespace godot;

namespace {

constexpr double kTwoPi = 6.283185307179586;

Vector3 to_godot(const propwash::Vec3 &v) {
	return Vector3(static_cast<real_t>(v.x), static_cast<real_t>(v.y), static_cast<real_t>(v.z));
}

} // namespace

void SimCore::_bind_methods() {
	ClassDB::bind_method(D_METHOD("load_preset", "path"), &SimCore::load_preset);
	ClassDB::bind_method(D_METHOD("is_loaded"), &SimCore::is_loaded);
	ClassDB::bind_method(D_METHOD("reset", "position"), &SimCore::reset);
	ClassDB::bind_method(D_METHOD("set_inputs", "throttle", "roll", "pitch", "yaw"), &SimCore::set_inputs);
	ClassDB::bind_method(D_METHOD("advance", "frame_time_s"), &SimCore::advance);
	ClassDB::bind_method(D_METHOD("get_interpolated_transform"), &SimCore::get_interpolated_transform);
	ClassDB::bind_method(D_METHOD("get_rotor_positions"), &SimCore::get_rotor_positions);
	ClassDB::bind_method(D_METHOD("get_telemetry"), &SimCore::get_telemetry);

	ClassDB::bind_method(D_METHOD("set_tick_rate_hz", "hz"), &SimCore::set_tick_rate_hz);
	ClassDB::bind_method(D_METHOD("get_tick_rate_hz"), &SimCore::get_tick_rate_hz);
	ClassDB::bind_method(D_METHOD("set_integrator", "integrator"), &SimCore::set_integrator);
	ClassDB::bind_method(D_METHOD("get_integrator"), &SimCore::get_integrator);
	ClassDB::bind_method(D_METHOD("set_ground_enabled", "enabled"), &SimCore::set_ground_enabled);
	ClassDB::bind_method(D_METHOD("is_ground_enabled"), &SimCore::is_ground_enabled);

	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "tick_rate_hz", PROPERTY_HINT_RANGE, "250,2000,1,or_greater"), "set_tick_rate_hz", "get_tick_rate_hz");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "integrator", PROPERTY_HINT_ENUM, "Semi-implicit Euler,RK4"), "set_integrator", "get_integrator");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "ground_enabled"), "set_ground_enabled", "is_ground_enabled");
}

void SimCore::_ready() {
	UtilityFunctions::print("[Propwash] SimCore C++ extension loaded.");
}

bool SimCore::load_preset(const String &path) {
	if (!FileAccess::file_exists(path)) {
		UtilityFunctions::push_error("[Propwash] preset not found: ", path);
		return false;
	}
	const String text = FileAccess::get_file_as_string(path);
	propwash::DroneParams params;
	std::string error;
	if (!propwash::load_drone_params(std::string(text.utf8().get_data()), params, error)) {
		UtilityFunctions::push_error("[Propwash] preset ", path, " is invalid: ", String::utf8(error.c_str()));
		return false;
	}

	const propwash::Vec3 position = sim_ ? current_.position : propwash::Vec3{};
	sim_ = std::make_unique<propwash::QuadSim>(params);
	sim_->integrator = integrator_;
	sim_->ground_enabled = ground_enabled_;
	mixer_ = propwash::build_mixer(params.rotors);
	reset(to_godot(position));
	return true;
}

void SimCore::reset(const Vector3 &position) {
	if (!sim_) {
		return;
	}
	sim_->reset({ position.x, position.y, position.z });
	previous_ = sim_->state().body;
	current_ = previous_;
	loop_.reset();
	commands_.fill(0.0);
	steps_last_frame_ = 0;
}

void SimCore::set_inputs(double throttle, double roll, double pitch, double yaw) {
	throttle_ = throttle;
	roll_ = roll;
	pitch_ = pitch;
	yaw_ = yaw;
}

int SimCore::advance(double frame_time_s) {
	if (!sim_) {
		return 0;
	}
	steps_last_frame_ = loop_.advance(frame_time_s, [this](double dt) {
		commands_ = propwash::mix(mixer_, throttle_, roll_, pitch_, yaw_);
		previous_ = current_;
		sim_->step(commands_, dt);
		current_ = sim_->state().body;
	});
	return steps_last_frame_;
}

Transform3D SimCore::get_interpolated_transform() const {
	const propwash::RigidBodyState s = propwash::interpolate(previous_, current_, loop_.alpha());
	const Quaternion q(static_cast<real_t>(s.orientation.x), static_cast<real_t>(s.orientation.y),
			static_cast<real_t>(s.orientation.z), static_cast<real_t>(s.orientation.w));
	return Transform3D(Basis(q), to_godot(s.position));
}

PackedVector3Array SimCore::get_rotor_positions() const {
	PackedVector3Array out;
	if (sim_) {
		for (const propwash::RotorMount &rotor : sim_->params().rotors) {
			out.push_back(to_godot(rotor.position));
		}
	}
	return out;
}

Dictionary SimCore::get_telemetry() const {
	Dictionary d;
	d["tick_rate_hz"] = loop_.rate_hz();
	d["steps_last_frame"] = steps_last_frame_;
	d["alpha"] = loop_.alpha();
	if (!sim_) {
		return d;
	}
	const propwash::SimState &s = sim_->state();
	PackedFloat64Array rpm;
	PackedFloat64Array commands;
	double thrust = 0.0;
	for (int i = 0; i < propwash::kRotorCount; ++i) {
		rpm.push_back(s.rotor_omega_rad_s[i] * 60.0 / kTwoPi);
		commands.push_back(commands_[i]);
		thrust += s.rotor_thrust_n[i];
	}
	d["name"] = String::utf8(sim_->params().name.c_str());
	d["time_s"] = s.time_s;
	d["rpm"] = rpm;
	d["motor_commands"] = commands;
	d["thrust_n"] = thrust;
	d["weight_n"] = sim_->params().body.mass_kg * sim_->gravity_m_s2;
	d["bus_voltage_v"] = s.battery.bus_voltage_v;
	d["cells"] = sim_->params().battery.cells;
	d["current_a"] = s.total_current_a;
	d["soc"] = s.battery.soc;
	d["speed_m_s"] = propwash::length(s.body.velocity);
	d["altitude_m"] = s.body.position.y;
	d["on_ground"] = s.on_ground;
	return d;
}

void SimCore::set_tick_rate_hz(double hz) {
	// The settings UI offers 250-2000 Hz; the wider clamp leaves room for the
	// tick-rate experiment (SPEC.md, M2).
	loop_.set_rate_hz(std::clamp(hz, 100.0, 8000.0));
}

void SimCore::set_integrator(int integrator) {
	integrator_ = integrator == 1 ? propwash::Integrator::RK4 : propwash::Integrator::SemiImplicitEuler;
	if (sim_) {
		sim_->integrator = integrator_;
	}
}

int SimCore::get_integrator() const {
	return integrator_ == propwash::Integrator::RK4 ? 1 : 0;
}

void SimCore::set_ground_enabled(bool enabled) {
	ground_enabled_ = enabled;
	if (sim_) {
		sim_->ground_enabled = enabled;
	}
}
