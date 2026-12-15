#include "sim_core.h"

#include <algorithm>
#include <cmath>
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
	ClassDB::bind_method(D_METHOD("get_preset_json"), &SimCore::get_preset_json);
	ClassDB::bind_method(D_METHOD("apply_preset_json", "json_text", "keep_state"), &SimCore::apply_preset_json);
	ClassDB::bind_method(D_METHOD("set_flight_mode", "mode"), &SimCore::set_flight_mode);
	ClassDB::bind_method(D_METHOD("get_flight_mode"), &SimCore::get_flight_mode);
	ClassDB::bind_method(D_METHOD("reset", "position"), &SimCore::reset);
	ClassDB::bind_method(D_METHOD("halt"), &SimCore::halt);
	ClassDB::bind_method(D_METHOD("set_sticks", "throttle", "roll", "pitch", "yaw"), &SimCore::set_sticks);
	ClassDB::bind_method(D_METHOD("set_armed", "armed"), &SimCore::set_armed);
	ClassDB::bind_method(D_METHOD("is_armed"), &SimCore::is_armed);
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
	ClassDB::bind_method(D_METHOD("clear_obstacles"), &SimCore::clear_obstacles);
	ClassDB::bind_method(D_METHOD("add_obstacle_box", "box", "size"), &SimCore::add_obstacle_box);
	ClassDB::bind_method(D_METHOD("get_obstacle_count"), &SimCore::get_obstacle_count);
	ClassDB::bind_method(D_METHOD("set_ambient_air_scale", "scale"), &SimCore::set_ambient_air_scale);
	ClassDB::bind_method(D_METHOD("get_ambient_air_scale"), &SimCore::get_ambient_air_scale);

	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "tick_rate_hz", PROPERTY_HINT_RANGE, "250,2000,1,or_greater"), "set_tick_rate_hz", "get_tick_rate_hz");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "integrator", PROPERTY_HINT_ENUM, "Semi-implicit Euler,RK4"), "set_integrator", "get_integrator");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "flight_mode", PROPERTY_HINT_ENUM, "Acro,Angle,Horizon"), "set_flight_mode", "get_flight_mode");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "ground_enabled"), "set_ground_enabled", "is_ground_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "ambient_air_scale", PROPERTY_HINT_RANGE, "0,3,0.01"), "set_ambient_air_scale", "get_ambient_air_scale");
}

void SimCore::_ready() {
	UtilityFunctions::print("[Propwash] SimCore C++ extension loaded.");
}

bool SimCore::load_preset(const String &path) {
	if (!FileAccess::file_exists(path)) {
		UtilityFunctions::push_error("[Propwash] preset not found: ", path);
		return false;
	}
	const String error = apply_preset_json(FileAccess::get_file_as_string(path), false);
	if (!error.is_empty()) {
		UtilityFunctions::push_error("[Propwash] preset ", path, " is invalid: ", error);
		return false;
	}
	return true;
}

String SimCore::get_preset_json() const {
	return craft_ ? String::utf8(propwash::drone_params_to_json(craft_->sim.params()).c_str()) : String();
}

String SimCore::apply_preset_json(const String &json_text, bool keep_state) {
	propwash::DroneParams params;
	std::string error;
	if (!propwash::load_drone_params(std::string(json_text.utf8().get_data()), params, error)) {
		return String::utf8(error.c_str());
	}
	if (keep_state && craft_) {
		craft_->set_params(params);
		return String();
	}
	const propwash::Vec3 position = craft_ ? current_.position : propwash::Vec3{};
	craft_ = std::make_unique<propwash::FlightSim>(params);
	craft_->sim.integrator = integrator_;
	craft_->sim.ground_enabled = ground_enabled_;
	craft_->fc.set_mode(mode_);
	for (const Box &box : boxes_) {
		craft_->sim.world.add_box(box.centre, box.orientation, box.size);
	}
	reset(to_godot(position));
	return String();
}

void SimCore::set_flight_mode(int mode) {
	mode_ = mode == 1 ? propwash::FlightMode::Angle : (mode == 2 ? propwash::FlightMode::Horizon : propwash::FlightMode::Acro);
	if (craft_) {
		craft_->fc.set_mode(mode_);
	}
}

void SimCore::reset(const Vector3 &position) {
	if (!craft_) {
		return;
	}
	// Every flight draws its own imperfections, unless the preset fixes the seed.
	const double fixed_seed = craft_->sim.params().flaws.seed;
	const std::uint64_t seed = fixed_seed >= 1.0 ? static_cast<std::uint64_t>(fixed_seed) : static_cast<std::uint64_t>(UtilityFunctions::randi()) + 1;
	craft_->sim.ambient_air_scale = ambient_air_scale_;
	craft_->reset({ position.x, position.y, position.z }, seed);
	previous_ = craft_->sim.state().body;
	current_ = previous_;
	loop_.reset();
	steps_last_frame_ = 0;
}

void SimCore::halt() {
	if (!craft_) {
		return;
	}
	propwash::RigidBodyState &body = craft_->sim.mutable_state().body;
	body.velocity = {};
	body.angular_velocity = {};
	current_ = body;
	previous_ = body;
}

void SimCore::set_sticks(double throttle, double roll, double pitch, double yaw) {
	sticks_.throttle = throttle;
	sticks_.roll = roll;
	sticks_.pitch = pitch;
	sticks_.yaw = yaw;
}

bool SimCore::set_armed(bool armed) {
	return craft_ ? craft_->fc.set_armed(armed, sticks_) : false;
}

bool SimCore::is_armed() const {
	return craft_ && craft_->fc.armed();
}

int SimCore::advance(double frame_time_s) {
	if (!craft_) {
		return 0;
	}
	impact_last_frame_ = 0.0;
	touching_last_frame_ = false;
	steps_last_frame_ = loop_.advance(frame_time_s, [this](double dt) {
		previous_ = current_;
		craft_->step(sticks_, dt);
		current_ = craft_->sim.state().body;
		impact_last_frame_ = std::max(impact_last_frame_, craft_->sim.state().impact_speed_m_s);
		touching_last_frame_ = touching_last_frame_ || craft_->sim.state().contacts > 0;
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
	if (craft_) {
		for (const propwash::RotorMount &rotor : craft_->sim.params().rotors) {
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
	if (!craft_) {
		return d;
	}
	const propwash::SimState &s = craft_->sim.state();
	const propwash::DroneParams &params = craft_->sim.params();
	const propwash::FcTelemetry &fc = craft_->fc.telemetry();
	PackedFloat64Array rpm;
	PackedFloat64Array commands;
	PackedFloat64Array setpoint;
	PackedFloat64Array gyro;
	PackedFloat64Array max_rate;
	double thrust = 0.0;
	for (int i = 0; i < propwash::kRotorCount; ++i) {
		rpm.push_back(s.rotor_omega_rad_s[i] * 60.0 / kTwoPi);
		commands.push_back(craft_->motor_commands[i]);
		thrust += s.rotor_thrust_n[i];
	}
	for (int axis = 0; axis < 3; ++axis) {
		setpoint.push_back(fc.setpoint_deg_s[axis]);
		gyro.push_back(fc.gyro_deg_s[axis]);
		max_rate.push_back(craft_->fc.max_rate_deg_s(axis));
	}
	d["name"] = String::utf8(params.name.c_str());
	d["time_s"] = s.time_s;
	d["armed"] = craft_->fc.armed();
	d["rpm"] = rpm;
	d["motor_commands"] = commands;
	// Roll, pitch, yaw in deg/s: + = roll right, nose up, nose right.
	d["setpoint_deg_s"] = setpoint;
	d["gyro_deg_s"] = gyro;
	d["max_rate_deg_s"] = max_rate; // at full stick
	d["mode"] = static_cast<int>(mode_);
	d["roll_deg"] = fc.roll_deg; // + = right side down
	d["pitch_deg"] = fc.pitch_deg; // + = nose up
	d["thrust_n"] = thrust;
	d["weight_n"] = params.body.mass_kg * craft_->sim.gravity_m_s2;
	d["bus_voltage_v"] = s.battery.bus_voltage_v;
	d["cells"] = params.battery.cells;
	d["current_a"] = s.total_current_a;
	d["soc"] = s.battery.soc;
	d["speed_m_s"] = propwash::length(s.body.velocity);
	d["altitude_m"] = s.body.position.y;
	d["on_ground"] = s.on_ground;
	d["ground_effect_factor"] = s.aero.ground_effect_factor; // thrust multiplier, 1 = none
	d["prop_wash_level"] = s.aero.prop_wash_level; // 0..1: how deep in its own wake
	d["drag_n"] = propwash::length(s.aero.drag_force_world);
	d["gust_m_s"] = propwash::length(s.gust_world); // moving air from turbulence
	d["ceiling_effect_factor"] = s.aero.ceiling_effect_factor; // thrust multiplier under a surface
	d["wall_pull_n"] = s.aero.wall_pull_n;
	// Contact with solid things or the ground during the last advance().
	d["impact_speed_m_s"] = impact_last_frame_; // fastest hit, speed into the surface
	d["touching"] = touching_last_frame_;
	d["crash_speed_m_s"] = params.collision.crash_speed_m_s;
	d["guard_radius_m"] = params.collision.guard_radius_m > 0.0 ? params.collision.guard_radius_m : 1.2 * params.motor.prop_radius_m;
	const propwash::Vec3 up = propwash::rotate(s.body.orientation, { 0.0, 1.0, 0.0 });
	d["tilt_deg"] = Math::rad_to_deg(std::acos(std::clamp(up.y, -1.0, 1.0))); // the real tilt, 0..180
	return d;
}

void SimCore::set_tick_rate_hz(double hz) {
	// The settings UI offers 250-2000 Hz; the wider clamp leaves room for
	// comparing rates (see docs/tick-rate-experiment.md).
	loop_.set_rate_hz(std::clamp(hz, 100.0, 8000.0));
}

void SimCore::set_integrator(int integrator) {
	integrator_ = integrator == 1 ? propwash::Integrator::RK4 : propwash::Integrator::SemiImplicitEuler;
	if (craft_) {
		craft_->sim.integrator = integrator_;
	}
}

int SimCore::get_integrator() const {
	return integrator_ == propwash::Integrator::RK4 ? 1 : 0;
}

void SimCore::clear_obstacles() {
	boxes_.clear();
	if (craft_) {
		craft_->sim.world.clear();
	}
}

void SimCore::add_obstacle_box(const Transform3D &box, const Vector3 &size) {
	const Quaternion q = box.basis.orthonormalized().get_rotation_quaternion();
	Box entry;
	entry.centre = { box.origin.x, box.origin.y, box.origin.z };
	entry.orientation = { q.w, q.x, q.y, q.z };
	entry.size = { size.x, size.y, size.z };
	boxes_.push_back(entry);
	if (craft_) {
		craft_->sim.world.add_box(entry.centre, entry.orientation, entry.size);
	}
}

void SimCore::set_ambient_air_scale(double scale) {
	ambient_air_scale_ = scale < 0.0 ? 0.0 : scale;
	if (craft_) {
		craft_->sim.ambient_air_scale = ambient_air_scale_;
	}
}

void SimCore::set_ground_enabled(bool enabled) {
	ground_enabled_ = enabled;
	if (craft_) {
		craft_->sim.ground_enabled = enabled;
	}
}
