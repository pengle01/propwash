#pragma once

// Rate curves: stick deflection -> commanded rotation rate.

#include "core/fc_config.h"

namespace propwash {

// Commanded rate in deg/s for stick deflection `x` in [-1, 1]. `rc_rate`,
// `rate` and `expo` are the configurator numbers for the chosen rates type.
// The result is not limited; see FcConfig::rate_limit_deg_s.
double apply_rates(RatesType type, double x, double rc_rate, double rate, double expo);

} // namespace propwash
