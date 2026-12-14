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
	FcConfig fc; // flight-controller tune
	StandPoint stand_point;
};

} // namespace propwash
