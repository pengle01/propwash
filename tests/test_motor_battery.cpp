#include "core/battery.h"
#include "core/motor.h"
#include "test.h"

using namespace propwash;

namespace {

const double kRates[] = { 250.0, 500.0, 1000.0, 2000.0 };
const double kTwoPi = 6.283185307179586;

// Run one motor at a fixed duty and bus voltage for `seconds`.
MotorOutput run_motor(const MotorParams &p, double &omega, double duty, double volts, double seconds, double hz) {
	MotorOutput out;
	const int steps = static_cast<int>(seconds * hz + 0.5);
	for (int i = 0; i < steps; ++i) {
		out = step_motor(p, omega, duty, volts, 0.0, 1.0 / hz);
	}
	return out;
}

} // namespace

TEST(motor_lag_step_response_matches_exponential) {
	MotorParams p = test::preset().motor;
	p.model = MotorModel::Lag;
	p.lag_tau_up_s = 0.03;
	p.lag_max_omega_rad_s = 3000.0;
	for (double hz : kRates) {
		double omega = 0.0;
		run_motor(p, omega, 1.0, 24.0, 0.06, hz);
		// Exact discretisation: the same answer at every tick rate.
		CHECK_NEAR(omega, 3000.0 * (1.0 - std::exp(-0.06 / 0.03)), 1e-6);
	}
}

TEST(motor_lag_uses_separate_spin_down_time_constant) {
	MotorParams p = test::preset().motor;
	p.model = MotorModel::Lag;
	p.lag_tau_up_s = 0.03;
	p.lag_tau_down_s = 0.06;
	p.lag_max_omega_rad_s = 3000.0;
	double omega = 3000.0;
	run_motor(p, omega, 0.0, 24.0, 0.06, 500.0);
	CHECK_NEAR(omega, 3000.0 * std::exp(-0.06 / 0.06), 1e-6);
}

TEST(motor_dc_full_throttle_matches_thrust_stand_point) {
	const DroneParams &d = test::preset();
	CHECK(d.stand_point.present);
	for (double hz : kRates) {
		double omega = 0.0;
		const MotorOutput out = run_motor(d.motor, omega, 1.0, d.stand_point.voltage_v, 2.0, hz);
		const double rpm = omega * 60.0 / kTwoPi;
		CHECK_NEAR(rpm, d.stand_point.rpm, d.stand_point.rpm * 0.005);
		CHECK_NEAR(out.thrust_n, d.stand_point.thrust_n, d.stand_point.thrust_n * 0.005);
		CHECK_NEAR(out.current_a, d.stand_point.current_a, d.stand_point.current_a * 0.005);
		// Steady state: motor torque balances prop drag.
		CHECK_NEAR(out.shaft_torque_nm, out.aero_torque_nm, out.aero_torque_nm * 1e-6);
	}
}

TEST(motor_dc_step_response_is_consistent_across_tick_rates) {
	const MotorParams &p = test::preset().motor;
	double reference = 0.0;
	run_motor(p, reference, 0.6, 24.0, 0.04, 8000.0);
	CHECK(reference > 500.0);
	for (double hz : kRates) {
		double omega = 0.0;
		run_motor(p, omega, 0.6, 24.0, 0.04, hz);
		// Implicit Euler lags slightly at coarse steps; within 5% even at 250 Hz.
		CHECK_NEAR(omega, reference, reference * 0.05);
	}
}

TEST(motor_dc_is_stable_with_huge_steps) {
	const MotorParams &p = test::preset().motor;
	double omega = 0.0;
	double steady = 0.0;
	run_motor(p, steady, 1.0, 24.0, 2.0, 2000.0);
	for (int i = 0; i < 50; ++i) {
		step_motor(p, omega, 1.0, 24.0, 0.0, 0.1); // 10 Hz: far outside the range
		CHECK(omega >= 0.0 && omega <= steady * 1.0001);
	}
	CHECK_NEAR(omega, steady, steady * 1e-3);
}

TEST(motor_dc_max_speed_falls_with_bus_voltage) {
	const MotorParams &p = test::preset().motor;
	double fresh = 0.0;
	double sagged = 0.0;
	run_motor(p, fresh, 1.0, 25.2, 2.0, 500.0);
	run_motor(p, sagged, 1.0, 21.0, 2.0, 500.0);
	CHECK(sagged < fresh * 0.9);
}

TEST(motor_dc_thrust_is_not_linear_in_command) {
	const MotorParams &p = test::preset().motor;
	double half = 0.0;
	double full = 0.0;
	const double t_half = run_motor(p, half, 0.5, 24.0, 2.0, 500.0).thrust_n;
	const double t_full = run_motor(p, full, 1.0, 24.0, 2.0, 500.0).thrust_n;
	CHECK(t_half < 0.5 * t_full); // below a straight line
	CHECK(t_half > 0.25 * t_full); // above a pure square law
}

TEST(motor_dc_reaction_torque_includes_rotor_acceleration) {
	const MotorParams &p = test::preset().motor;
	double omega = 500.0;
	const MotorOutput out = step_motor(p, omega, 1.0, 24.0, 0.0, 1.0 / 500.0);
	// Spinning up: the motor pushes harder than prop drag alone.
	CHECK(out.shaft_torque_nm > out.aero_torque_nm * 2.0);
}

TEST(motor_dc_active_braking_spins_down_faster) {
	MotorParams braking = test::preset().motor;
	braking.active_braking = true;
	MotorParams coasting = braking;
	coasting.active_braking = false;

	double w_brake = 2500.0;
	double w_coast = 2500.0;
	bool negative_current_when_coasting = false;
	bool negative_current_when_braking = false;
	for (int i = 0; i < 25; ++i) { // 50 ms at idle command
		negative_current_when_braking |= step_motor(braking, w_brake, 0.05, 24.0, 0.0, 0.002).current_a < 0.0;
		negative_current_when_coasting |= step_motor(coasting, w_coast, 0.05, 24.0, 0.0, 0.002).current_a < 0.0;
	}
	CHECK(negative_current_when_braking);
	CHECK(!negative_current_when_coasting);
	CHECK(w_brake < w_coast * 0.8);
}

TEST(motor_dc_respects_current_limit) {
	MotorParams p = test::preset().motor;
	p.max_current_a = 30.0;
	double omega = 0.0;
	for (int i = 0; i < 100; ++i) {
		const MotorOutput out = step_motor(p, omega, 1.0, 24.0, 0.0, 0.002);
		CHECK(out.current_a <= 30.0 + 1e-9);
		CHECK(out.current_a >= -1e-9);
	}
}

TEST(motor_command_is_clamped) {
	const MotorParams &p = test::preset().motor;
	double over = 0.0;
	double full = 0.0;
	double under = 100.0;
	run_motor(p, over, 3.0, 24.0, 1.0, 500.0);
	run_motor(p, full, 1.0, 24.0, 1.0, 500.0);
	CHECK_NEAR(over, full, 1e-9);
	const MotorOutput out = step_motor(p, under, -1.0, 24.0, 0.0, 0.002);
	CHECK(out.bus_current_a == 0.0);
}

TEST(battery_open_circuit_voltage_lookup) {
	BatteryParams b;
	b.cells = 6;
	b.ocv_soc = { 0.0, 0.5, 1.0 };
	b.ocv_volts_per_cell = { 3.3, 3.8, 4.2 };
	CHECK_NEAR(cell_ocv(b, 1.0), 4.2, 1e-12);
	CHECK_NEAR(cell_ocv(b, 0.75), 4.0, 1e-12);
	CHECK_NEAR(cell_ocv(b, 0.25), 3.55, 1e-12);
	CHECK_NEAR(cell_ocv(b, -1.0), 3.3, 1e-12);
	CHECK_NEAR(cell_ocv(b, 2.0), 4.2, 1e-12);
}

TEST(battery_sags_by_current_times_resistance) {
	const BatteryParams &b = test::preset().battery;
	BatteryState idle;
	BatteryState loaded;
	step_battery(b, idle, 0.0, 0.002);
	step_battery(b, loaded, 100.0, 0.002);
	CHECK_NEAR(idle.bus_voltage_v, b.cells * 4.2, 1e-9);
	// The tiny charge drawn in one step moves OCV by far less than a millivolt.
	CHECK_NEAR(idle.bus_voltage_v - loaded.bus_voltage_v, 100.0 * b.pack_resistance_ohm, 1e-3);
}

TEST(battery_state_of_charge_drains) {
	const BatteryParams &b = test::preset().battery;
	BatteryState s;
	// Drawing 1C for half an hour uses half the capacity.
	const double current = b.capacity_ah;
	for (int i = 0; i < 1800; ++i) {
		step_battery(b, s, current, 1.0);
	}
	CHECK_NEAR(s.soc, 0.5, 1e-9);
	for (int i = 0; i < 4000; ++i) {
		step_battery(b, s, current, 1.0);
	}
	CHECK_NEAR(s.soc, 0.0, 1e-12); // never negative
}
