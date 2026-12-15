#pragma once

// Drone parameters: plain data, loaded from a preset JSON (see params_io.h).
// Nothing here is hardcoded per craft. SI units; see math.h for the axes.

#include <array>
#include <string>
#include <vector>

#include "core/fc_config.h"
#include "core/math.h"

namespace propwash {

constexpr int kRotorCount = 4;

struct RotorMount {
	Vec3 position; // m, body frame, relative to the centre of mass
	int spin = 1; // +1 = CCW seen from above (rotor angular velocity along body +Y), -1 = CW
};

enum class MotorModel {
	DC, // voltage-driven DC motor, inductance neglected (default)
	Lag, // first-order lag on rotor speed; test baseline
};

struct MotorParams {
	MotorModel model = MotorModel::DC;
	double kv_rpm_per_volt = 0.0; // unloaded speed constant
	double resistance_ohm = 0.0; // lumped: winding + ESC + wiring
	double rotor_inertia_kg_m2 = 0.0; // prop + motor bell about the spin axis
	double k_thrust = 0.0; // N per (rad/s)^2: thrust = k_thrust * omega^2
	double k_torque = 0.0; // N*m per (rad/s)^2: aerodynamic prop torque = k_torque * omega^2
	// Propeller geometry, for the aerodynamic effects. 0 = effect off.
	double prop_radius_m = 0.0; // disc radius: ground effect and prop wash
	// Thrust falls linearly with the air speed through the disc and reaches
	// zero when the craft advances this far per prop revolution (about 1.3x
	// the geometric pitch).
	double prop_effective_pitch_m = 0.0;
	double max_current_a = 1e9; // ESC current limit (phase current)
	bool active_braking = true; // true: current may go negative ("damped light"); false: coast down

	// Lag model only.
	double lag_max_omega_rad_s = 0.0; // rotor speed at duty 1
	double lag_tau_up_s = 0.03;
	double lag_tau_down_s = 0.03;

	// Torque and back-EMF constant, N*m/A == V*s/rad.
	double k_e() const { return 60.0 / (2.0 * 3.14159265358979323846 * kv_rpm_per_volt); }
};

struct BatteryParams {
	int cells = 0;
	double capacity_ah = 0.0;
	double pack_resistance_ohm = 0.0;
	// Open-circuit voltage per cell against state of charge (0..1), ascending in soc.
	std::vector<double> ocv_soc;
	std::vector<double> ocv_volts_per_cell;
};

struct BodyParams {
	double mass_kg = 0.0;
	Mat3 inertia_kg_m2; // body frame, about the centre of mass
	double ground_clearance_m = 0.0; // centre of mass height when resting on the ground
};

// Aerodynamic effects beyond static thrust. Each is a force contributor (see
// aero.h); a zero strength or coefficient switches that effect off.
struct AeroParams {
	double air_density_kg_m3 = 1.225;

	// Rotor drag: in-plane force opposing motion, proportional to speed and to
	// the summed rotor speed. N per (m/s) per (rad/s).
	double rotor_drag_coeff = 0.0;
	// Body drag: 0.5 * rho * area * |v| * v per body axis. Drag coefficient
	// times area, m^2, for motion along body X (sideways), Y (vertical), Z (forward).
	Vec3 body_drag_area_m2;

	// Ground effect: thrust multiplier 1 / (1 - (R / 4z)^2) per rotor, z = height
	// of the rotor above the ground along its axis, capped at `ground_effect_max`.
	double ground_effect_strength = 1.0; // 0 = off, 1 = as computed
	double ground_effect_max = 1.2; // measured near 1.2 at half a radius

	// Ceiling effect: close under a surface a rotor is starved of air from
	// above and pulls harder, which sucks the craft up against a ceiling.
	// Thrust multiplier 1 / (1 - (R / 2z)^2), z = distance from the rotor to the
	// surface along its axis, capped at `ceiling_effect_max`. An estimate,
	// shaped so that a craft touching a ceiling has to cut throttle to drop.
	double ceiling_effect_strength = 0.0; // 0 = off, 1 = as computed
	double ceiling_effect_max = 1.5;
	// Wall effect: a rotor beside a wall is drawn towards it, with a force of
	// 0.125 * (R / d)^2 of its thrust (d = distance to the wall), at most 0.1.
	// An estimate.
	double wall_effect_strength = 0.0; // 0 = off, 1 = as computed

	// Prop wash: descending through its own wake, each rotor loses some thrust
	// and that thrust fluctuates, independently per rotor.
	double prop_wash_strength = 1.0; // overall slider, 0 = off
	double prop_wash_mean_loss = 0.2; // mean thrust loss at the centre of the band, 0..1
	double prop_wash_amplitude = 0.3; // RMS thrust fluctuation at the centre of the band, 0..1
	double prop_wash_min_hz = 5.0; // fluctuation frequency band
	double prop_wash_max_hz = 40.0;
};

// How the craft meets solid things (see collision.h).
struct CollisionParams {
	// Radius of the sphere around each rotor (prop guard, or the prop) and at
	// the centre. 0 = 1.2 times the prop radius.
	double guard_radius_m = 0.0;
	double restitution = 0.3; // share of the approach speed returned by a bounce, 0..1
	double friction = 0.4; // sliding friction against a surface
	// A hit faster than this (speed into the surface) ends the flight: the
	// game's rule for "crashed", not physics.
	double crash_speed_m_s = 5.0;
};

// Imperfections of a real craft and of the air (see flaws.h). `strength`
// scales them all; 0 gives a perfect craft in still air.
struct FlawParams {
	double strength = 0.0; // overall slider, 0 = off, 1 = as given below
	double level_error_deg = 0.0; // how wrong the controller is about level (Angle, Horizon)
	double gyro_bias_deg_s = 0.0; // constant gyro offset, per axis up to this
	double gyro_noise_deg_s = 0.0; // gyro noise, RMS per sample
	double thrust_mismatch = 0.0; // motor-to-motor thrust difference, fraction (0.03 = 3%)
	double cg_offset_m = 0.0; // centre of mass off the middle of the frame, m
	double turbulence_m_s = 0.0; // ambient gust speed, RMS, m/s
	double turbulence_max_hz = 1.0; // fastest gust component
	double recirculation = 0.0; // own downwash returning near the ground, fraction of its speed
	double seed = 0.0; // 0 = a different draw every flight; else always this one
};

// One measured thrust-stand point, used to check the motor fit.
struct StandPoint {
	bool present = false;
	std::string source; // where the numbers came from
	double voltage_v = 0.0;
	double current_a = 0.0;
	double rpm = 0.0;
	double thrust_n = 0.0;
};

struct DroneParams {
	std::string name;
	BodyParams body;
	std::array<RotorMount, kRotorCount> rotors;
	MotorParams motor;
	BatteryParams battery;
	// true: the full motor torque k_e*i reacts on the frame, so yaw includes the
	// rotor acceleration term. false: only the aerodynamic torque k_torque*omega^2.
	bool reaction_includes_rotor_accel = true;
	AeroParams aero;
	FlawParams flaws;
	CollisionParams collision;
	FcConfig fc; // flight-controller tune
	StandPoint stand_point;
};

} // namespace propwash
