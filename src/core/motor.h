#pragma once

// Motor + prop model. One call advances one rotor by one step.

#include "core/params.h"

namespace propwash {

struct MotorOutput {
	double thrust_n = 0.0; // along the rotor axis
	double shaft_torque_nm = 0.0; // electromagnetic torque on the rotor (>= aero torque while spinning up)
	double aero_torque_nm = 0.0; // prop drag torque, k_torque * omega^2
	double current_a = 0.0; // motor (phase) current
	double bus_current_a = 0.0; // current drawn from the battery, duty * phase current, >= 0
};

// Advances `omega_rad_s` by `dt` and returns the loads at the new speed.
//   duty: ESC command 0..1 (motor voltage = duty * bus voltage)
//   axial_airspeed_m_s: speed of the rotor along its thrust axis through the
//     air (+ = climbing). With `prop_effective_pitch_m` set, thrust falls
//     linearly with it and the prop unloads; descent gives no bonus here
//     (see the prop-wash contributor).
//
// DC model:  i = (duty*V - k_e*omega) / R,   J*omega_dot = k_e*i - k_torque*omega^2.
// It is stepped with implicit Euler (a closed-form quadratic), so it is stable
// at every tick rate.
MotorOutput step_motor(const MotorParams &params, double &omega_rad_s, double duty, double bus_voltage_v, double axial_airspeed_m_s, double dt);

} // namespace propwash
