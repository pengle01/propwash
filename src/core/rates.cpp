#include "core/rates.h"

#include <algorithm>
#include <cmath>

// Written from the published rate formulas (see the Betaflight rate
// documentation); no Betaflight source code is used.

namespace propwash {

namespace {

// "Super rate" style gain that grows towards full stick: 1 / (1 - a*s), kept finite.
double super_gain(double a, double s) {
	return 1.0 / std::clamp(1.0 - a * s, 0.01, 1.0);
}

// Blend between a linear and a cubic stick response.
double cubic_expo(double x, double e) {
	return x * x * x * e + x * (1.0 - e);
}

double betaflight(double x, double rc_rate, double rate, double expo) {
	const double a = std::fabs(x);
	const double e = expo / 100.0;
	double stick = x;
	if (e != 0.0) {
		stick = x * a * a * a * e + x * (1.0 - e);
	}
	double rc = rc_rate / 100.0;
	if (rc > 2.0) {
		rc += 14.54 * (rc - 2.0);
	}
	double out = 200.0 * rc * stick;
	if (rate != 0.0) {
		out *= super_gain(a, rate / 100.0); // uses the stick before expo
	}
	return out;
}

double actual(double x, double rc_rate, double rate, double expo) {
	const double a = std::fabs(x);
	const double e = expo / 100.0;
	const double centre = rc_rate * 10.0; // deg/s per unit stick at centre
	const double max_rate = rate * 10.0; // deg/s at full stick
	const double shaped = a * (std::pow(x, 5) * e + x * (1.0 - e));
	return x * centre + std::max(0.0, max_rate - centre) * shaped;
}

double kiss(double x, double rc_rate, double rate, double expo) {
	const double a = std::fabs(x);
	const double k = cubic_expo(x, expo / 100.0) * (rc_rate / 1000.0);
	return std::clamp(2000.0 * super_gain(a, rate / 100.0) * k, -1998.0, 1998.0);
}

double raceflight(double x, double rc_rate, double rate, double expo) {
	const double a = std::fabs(x);
	const double stick = (1.0 + 0.01 * expo * (x * x - 1.0)) * x;
	return 10.0 * rc_rate * stick * (1.0 + a * rate * 0.01);
}

double quick(double x, double rc_rate, double rate, double expo) {
	const double a = std::fabs(x);
	const double centre = rc_rate * 2.0;
	const double max_rate = std::max(rate * 10.0, centre);
	const double ratio = max_rate / centre;
	const double super = (ratio - 1.0) / ratio;
	// Expo shapes the super-rate ramp, not the centre response.
	const double curve = cubic_expo(a, expo / 100.0);
	return std::clamp(x * centre * super_gain(curve, super), -1998.0, 1998.0);
}

} // namespace

double apply_rates(RatesType type, double x, double rc_rate, double rate, double expo) {
	x = std::clamp(x, -1.0, 1.0);
	switch (type) {
		case RatesType::Betaflight:
			return betaflight(x, rc_rate, rate, expo);
		case RatesType::Kiss:
			return kiss(x, rc_rate, rate, expo);
		case RatesType::RaceFlight:
			return raceflight(x, rc_rate, rate, expo);
		case RatesType::Quick:
			return quick(x, rc_rate, rate, expo);
		case RatesType::Actual:
		default:
			return actual(x, rc_rate, rate, expo);
	}
}

} // namespace propwash
