#include "core/mixer.h"

#include <algorithm>
#include <cmath>

namespace propwash {

MixerTable build_mixer(const std::array<RotorMount, kRotorCount> &rotors) {
	double max_x = 0.0;
	double max_z = 0.0;
	for (const RotorMount &r : rotors) {
		max_x = std::max(max_x, std::fabs(r.position.x));
		max_z = std::max(max_z, std::fabs(r.position.z));
	}

	MixerTable t;
	for (int i = 0; i < kRotorCount; ++i) {
		const RotorMount &r = rotors[i];
		// Thrust along +Y at position r gives torque (-r.z*T, 0, r.x*T).
		// Roll right is a negative rotation about +Z: more thrust on the left (x < 0).
		t.roll[i] = max_x > 0.0 ? -r.position.x / max_x : 0.0;
		// Nose up is a positive rotation about +X: more thrust in front (z < 0).
		t.pitch[i] = max_z > 0.0 ? -r.position.z / max_z : 0.0;
		// The frame reacts against rotor torque: speeding up CCW rotors yaws the nose right.
		t.yaw[i] = r.spin >= 0 ? 1.0 : -1.0;
	}
	return t;
}

std::array<double, kRotorCount> mix(const MixerTable &table, double throttle, double roll, double pitch, double yaw, bool airmode, double *mix_range) {
	std::array<double, kRotorCount> m{};
	double lo = 0.0;
	double hi = 0.0;
	for (int i = 0; i < kRotorCount; ++i) {
		m[i] = roll * table.roll[i] + pitch * table.pitch[i] + yaw * table.yaw[i];
		lo = std::min(lo, m[i]);
		hi = std::max(hi, m[i]);
	}

	const double range = hi - lo;
	if (mix_range) {
		*mix_range = range;
	}

	throttle = std::clamp(throttle, 0.0, 1.0);
	double scale = 1.0;
	if (!airmode && throttle < 0.5) {
		scale = 0.5 + throttle;
	}
	if (range > 1.0) {
		scale /= range;
	}
	for (double &v : m) {
		v *= scale;
	}
	throttle = std::clamp(throttle, -lo * scale, 1.0 - hi * scale);
	for (double &v : m) {
		v = std::clamp(v + throttle, 0.0, 1.0);
	}
	return m;
}

} // namespace propwash
