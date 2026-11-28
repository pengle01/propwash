#pragma once

// Battery sag model: V_bus = cells * OCV(soc) - I * R_pack.

#include "core/params.h"

namespace propwash {

struct BatteryState {
	double soc = 1.0; // state of charge, 0..1
	double bus_voltage_v = 0.0;
};

// Open-circuit voltage of one cell at the given state of charge (linear lookup).
double cell_ocv(const BatteryParams &params, double soc);

// Drains charge for `current_a` over `dt` and updates the bus voltage. Pass the
// previous tick's total current: that breaks the algebraic loop between motor
// current and bus voltage.
void step_battery(const BatteryParams &params, BatteryState &state, double current_a, double dt);

} // namespace propwash
