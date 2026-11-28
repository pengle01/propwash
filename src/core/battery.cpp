#include "core/battery.h"

#include <algorithm>

namespace propwash {

double cell_ocv(const BatteryParams &params, double soc) {
	const auto &xs = params.ocv_soc;
	const auto &ys = params.ocv_volts_per_cell;
	if (xs.empty() || xs.size() != ys.size()) {
		return 0.0;
	}
	if (soc <= xs.front()) {
		return ys.front();
	}
	if (soc >= xs.back()) {
		return ys.back();
	}
	const auto hi = std::upper_bound(xs.begin(), xs.end(), soc);
	const size_t i = static_cast<size_t>(hi - xs.begin());
	const double t = (soc - xs[i - 1]) / (xs[i] - xs[i - 1]);
	return ys[i - 1] + (ys[i] - ys[i - 1]) * t;
}

void step_battery(const BatteryParams &params, BatteryState &state, double current_a, double dt) {
	if (params.capacity_ah > 0.0) {
		state.soc = std::clamp(state.soc - current_a * dt / (params.capacity_ah * 3600.0), 0.0, 1.0);
	}
	const double v = params.cells * cell_ocv(params, state.soc) - current_a * params.pack_resistance_ohm;
	state.bus_voltage_v = std::max(0.0, v);
}

} // namespace propwash
