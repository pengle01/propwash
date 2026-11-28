#include "core/motor.h"

#include <algorithm>
#include <cmath>

namespace propwash {

namespace {

// Non-negative root of a*w^2 + b*w = rhs (a >= 0, b > 0); 0 if rhs <= 0.
double solve_speed(double a, double b, double rhs) {
	if (rhs <= 0.0) {
		return 0.0;
	}
	return 2.0 * rhs / (b + std::sqrt(b * b + 4.0 * a * rhs));
}

MotorOutput step_dc(const MotorParams &p, double &omega, double duty, double v_bus, double dt) {
	const double ke = p.k_e();
	const double j_dt = p.rotor_inertia_kg_m2 / dt;
	const double v_motor = duty * v_bus;
	const double i_min = p.active_braking ? -p.max_current_a : 0.0;
	const double i_max = p.max_current_a;

	// Pick the regime from the current speed, then take an implicit step in it.
	const double i_now = (v_motor - ke * omega) / p.resistance_ohm;
	double current;
	if (i_now > i_max || i_now < i_min) {
		// Current-limited: constant torque.
		current = i_now > i_max ? i_max : i_min;
		omega = solve_speed(p.k_torque, j_dt, j_dt * omega + ke * current);
	} else {
		const double b = j_dt + ke * ke / p.resistance_ohm;
		omega = solve_speed(p.k_torque, b, j_dt * omega + ke * v_motor / p.resistance_ohm);
		current = std::clamp((v_motor - ke * omega) / p.resistance_ohm, i_min, i_max);
	}
	if (omega <= 0.0 && current < 0.0) {
		current = 0.0; // stopped: nothing left to brake
	}

	MotorOutput out;
	out.current_a = current;
	out.bus_current_a = std::max(0.0, duty * current);
	out.shaft_torque_nm = ke * current;
	out.aero_torque_nm = p.k_torque * omega * omega;
	out.thrust_n = p.k_thrust * omega * omega;
	return out;
}

MotorOutput step_lag(const MotorParams &p, double &omega, double duty, double dt) {
	const double target = duty * p.lag_max_omega_rad_s;
	const double tau = target > omega ? p.lag_tau_up_s : p.lag_tau_down_s;
	// Exact discretisation of a first-order lag: stable for any dt.
	omega += (target - omega) * (1.0 - std::exp(-dt / tau));

	MotorOutput out;
	out.aero_torque_nm = p.k_torque * omega * omega;
	out.shaft_torque_nm = out.aero_torque_nm;
	out.thrust_n = p.k_thrust * omega * omega;
	out.current_a = p.kv_rpm_per_volt > 0.0 ? out.aero_torque_nm / p.k_e() : 0.0;
	out.bus_current_a = duty * out.current_a;
	return out;
}

} // namespace

MotorOutput step_motor(const MotorParams &params, double &omega_rad_s, double duty, double bus_voltage_v, double axial_airspeed_m_s, double dt) {
	(void)axial_airspeed_m_s; // reserved for M5
	duty = std::clamp(duty, 0.0, 1.0);
	if (params.model == MotorModel::Lag) {
		return step_lag(params, omega_rad_s, duty, dt);
	}
	return step_dc(params, omega_rad_s, duty, bus_voltage_v, dt);
}

} // namespace propwash
