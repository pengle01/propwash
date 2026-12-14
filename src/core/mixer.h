#pragma once

// Quad-X mixer. The table is derived from rotor positions and spin directions
// (data), so props-in / props-out and odd geometries need no code change.

#include <array>

#include "core/params.h"

namespace propwash {

struct MixerTable {
	// Per-rotor weight, each in [-1, 1], for a positive demand on that axis.
	std::array<double, kRotorCount> roll{}; // + = roll right (right side down)
	std::array<double, kRotorCount> pitch{}; // + = nose up
	std::array<double, kRotorCount> yaw{}; // + = nose right (CW seen from above)
};

MixerTable build_mixer(const std::array<RotorMount, kRotorCount> &rotors);

// throttle 0..1 and axis demands (in motor-command units) -> per-motor commands 0..1.
//
// Saturation handling: if the axis mix spans more than the full motor range it
// is scaled down to fit, keeping the roll/pitch/yaw ratio. The throttle is
// then shifted just enough that no motor clips, so attitude authority survives
// at zero and full throttle. Without `airmode` the axis mix is also faded to
// half strength as throttle falls from 50% to zero.
//
// `mix_range`, if given, receives the span of the axis mix before any scaling
// (above 1 means the motors cannot deliver the demand); the flight controller
// uses it to stop I-term windup.
std::array<double, kRotorCount> mix(const MixerTable &table, double throttle, double roll, double pitch, double yaw, bool airmode = true, double *mix_range = nullptr);

} // namespace propwash
