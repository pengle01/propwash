#pragma once

// First-order lowpass filters and their cascades, as used by flight
// controllers: PT1 is one pole, PT2 and PT3 are two and three equal poles.

#include <cmath>

namespace propwash {

// Gain of a discrete one-pole lowpass (backward Euler): y += k * (x - y).
inline double pt1_gain(double cutoff_hz, double dt) {
	const double omega = 2.0 * 3.14159265358979323846 * cutoff_hz * dt;
	return omega / (omega + 1.0);
}

// A cascade of n equal poles has its -3 dB point below each pole's cutoff.
// Scaling each pole by 1/sqrt(2^(1/n) - 1) puts the cascade's -3 dB at `cutoff_hz`.
inline double cascade_cutoff(double cutoff_hz, int order) {
	return cutoff_hz / std::sqrt(std::pow(2.0, 1.0 / order) - 1.0);
}

struct Pt1 {
	double k = 1.0;
	double y = 0.0;

	void set_cutoff(double cutoff_hz, double dt) { k = pt1_gain(cutoff_hz, dt); }
	void reset(double value = 0.0) { y = value; }
	double apply(double x) {
		y += k * (x - y);
		return y;
	}
};

struct Pt2 {
	double k = 1.0;
	double y1 = 0.0, y = 0.0;

	void set_cutoff(double cutoff_hz, double dt) { k = pt1_gain(cascade_cutoff(cutoff_hz, 2), dt); }
	void reset(double value = 0.0) { y1 = y = value; }
	double apply(double x) {
		y1 += k * (x - y1);
		y += k * (y1 - y);
		return y;
	}
};

struct Pt3 {
	double k = 1.0;
	double y1 = 0.0, y2 = 0.0, y = 0.0;

	void set_cutoff(double cutoff_hz, double dt) { k = pt1_gain(cascade_cutoff(cutoff_hz, 3), dt); }
	void reset(double value = 0.0) { y1 = y2 = y = value; }
	double apply(double x) {
		y1 += k * (x - y1);
		y2 += k * (y1 - y2);
		y += k * (y2 - y);
		return y;
	}
};

} // namespace propwash
