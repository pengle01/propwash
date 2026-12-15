#include "core/flaws.h"

#include <algorithm>
#include <cmath>

namespace propwash {

namespace {

const double kPi = 3.14159265358979323846;

Vec3 horizontal_draw(Random &random) {
	const double angle = random.range(0.0, 2.0 * kPi);
	const double size = random.range(0.4, 1.0);
	return { size * std::cos(angle), 0.0, size * std::sin(angle) };
}

} // namespace

double Random::next() {
	state = state * 6364136223846793005ULL + 1442695040888963407ULL;
	return static_cast<double>((state >> 11) & ((1ULL << 53) - 1)) / static_cast<double>(1ULL << 53);
}

double Random::gaussian() {
	// Sum of four uniforms: variance 4/12, so scale by sqrt(3).
	return (next() + next() + next() + next() - 2.0) * 1.7320508075688772;
}

FlightFlaws draw_flaws(std::uint64_t seed) {
	Random random(seed);
	FlightFlaws flaws;
	flaws.level_axis = horizontal_draw(random);
	flaws.gyro_bias = { random.range(-1.0, 1.0), random.range(-1.0, 1.0), random.range(-1.0, 1.0) };
	double mean = 0.0;
	for (double &t : flaws.thrust) {
		t = random.range(-1.0, 1.0);
		mean += t / kRotorCount;
	}
	for (double &t : flaws.thrust) {
		t -= mean; // the craft as a whole is neither stronger nor weaker
	}
	flaws.cg_offset = horizontal_draw(random);
	return flaws;
}

void GustField::reset(std::uint64_t seed) {
	Random random(seed ^ 0xa5a5a5a5a5a5a5a5ULL);
	const auto fill = [&random](Band &band) {
		for (int k = 0; k < kSines; ++k) {
			band[static_cast<size_t>(k)].band_position = (k + random.next()) / kSines;
			band[static_cast<size_t>(k)].phase = 2.0 * kPi * random.next();
		}
	};
	for (Band &band : ambient_) {
		fill(band);
	}
	for (Band &band : recirculation_) {
		fill(band);
	}
}

// Unit-variance noise from one band; advances its phases by `dt`.
double GustField::sum(Band &band, double low_hz, double high_hz, double dt) {
	double value = 0.0;
	for (Sine &sine : band) {
		const double hz = low_hz * std::pow(high_hz / low_hz, sine.band_position); // log-spaced
		sine.phase = std::fmod(sine.phase + 2.0 * kPi * hz * dt, 2.0 * kPi);
		value += std::sin(sine.phase);
	}
	return value * std::sqrt(2.0 / kSines);
}

Vec3 GustField::advance(const FlawParams &flaws, double dt, double ambient_scale, bool ground_present,
		double height_m, double induced_m_s, double prop_radius_m) {
	// The phases always advance, so a slider moved in flight does not restart the pattern.
	const double high = std::max(0.06, flaws.turbulence_max_hz);
	const Vec3 ambient{ sum(ambient_[0], 0.05, high, dt), sum(ambient_[1], 0.05, high, dt), sum(ambient_[2], 0.05, high, dt) };
	const Vec3 returning{ sum(recirculation_[0], 0.3, 4.0, dt), 0.0, sum(recirculation_[1], 0.3, 4.0, dt) };

	// Gusts are mostly horizontal; the vertical part is half as strong.
	const double gust = flaws.strength * flaws.turbulence_m_s * std::max(0.0, ambient_scale);
	Vec3 air{ gust * ambient.x, 0.5 * gust * ambient.y, gust * ambient.z };

	if (ground_present && prop_radius_m > 0.0 && flaws.recirculation > 0.0) {
		// Downwash spreads along the ground and curls back up; it matters
		// within a few rotor diameters of the ground and fades above that.
		const double near_ground = std::exp(-std::max(0.0, height_m) / (6.0 * prop_radius_m));
		air += returning * (flaws.strength * flaws.recirculation * induced_m_s * near_ground);
	}
	return air;
}

} // namespace propwash
