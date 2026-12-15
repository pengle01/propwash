#pragma once

// What makes a real craft drift: a flight controller that is slightly wrong
// about which way is level, a gyro with an offset and noise, motors and props
// that are not identical, weight that is not centred, and air that moves.
//
// The sizes come from the preset (FlawParams). What a particular flight gets
// - which way the level error points, which motor is the weak one - is drawn
// from a seed, so a flight replays identically from the same seed and differs
// from the next one. The draws are unit values; the sizes are applied when
// used, so the sliders act at once.

#include <array>
#include <cstdint>

#include "core/math.h"
#include "core/params.h"

namespace propwash {

// Small deterministic random source.
struct Random {
	explicit Random(std::uint64_t seed = 1) :
			state(seed * 0x9e3779b97f4a7c15ULL + 0x5eed5eedULL) {}
	double next(); // 0..1
	double range(double low, double high) { return low + (high - low) * next(); }
	double gaussian(); // mean 0, variance 1 (approximately normal)
	std::uint64_t state;
};

// One flight's draws, all unit-sized. The default is a perfect craft.
struct FlightFlaws {
	Vec3 level_axis; // horizontal body axis the level error tilts about; length 0.4..1
	Vec3 gyro_bias; // per body axis, -1..1
	std::array<double, kRotorCount> thrust{}; // per motor, -1..1, mean zero
	Vec3 cg_offset; // horizontal, body frame; length 0.4..1
};

FlightFlaws draw_flaws(std::uint64_t seed);

// Moving air: ambient gusts, plus the craft's own downwash coming back at it
// off the ground. Band-limited (sums of sines with random phases), so it does
// not depend on the tick rate.
class GustField {
public:
	GustField() { reset(1); }
	void reset(std::uint64_t seed);

	// Air velocity (world frame, m/s) for the next step of `dt`.
	// `ambient_scale` scales the ambient gusts (still indoor air: near 0);
	// `height_m` is the height above the ground, `induced_m_s` the mean
	// downwash speed through the rotors, `prop_radius_m` their radius.
	Vec3 advance(const FlawParams &flaws, double dt, double ambient_scale, bool ground_present,
			double height_m, double induced_m_s, double prop_radius_m);

	static constexpr int kSines = 6;

private:
	struct Sine {
		double band_position = 0.0; // 0..1 within the frequency band
		double phase = 0.0;
	};
	using Band = std::array<Sine, kSines>;
	static double sum(Band &band, double low_hz, double high_hz, double dt);

	std::array<Band, 3> ambient_; // x, y, z
	std::array<Band, 2> recirculation_; // x, z
};

} // namespace propwash
