#pragma once

// The standard aerodynamic effects, each a force contributor that reads its
// settings from DroneParams::aero. QuadSim adds all three; an effect with a
// zero coefficient or strength does nothing.

#include <array>

#include "core/contributor.h"

namespace propwash {

// Rotor drag (linear, scales with rotor speed, in the rotor plane) plus body
// drag (quadratic, per body axis). Rotor drag is what slows a levelled-out
// quad; body drag sets the top speed.
class DragContributor : public ForceContributor {
public:
	void apply(const ContributorContext &context, Wrench &wrench, AeroTelemetry &telemetry) override;
};

// Extra thrust close to the ground, per rotor, so a tilted craft gets it only
// on the low side.
class GroundEffectContributor : public ForceContributor {
public:
	void apply(const ContributorContext &context, Wrench &wrench, AeroTelemetry &telemetry) override;
};

// Extra thrust close under a ceiling, and a pull towards a wall beside a
// rotor. Both read the solid boxes of the collision world.
class SurfaceEffectContributor : public ForceContributor {
public:
	void apply(const ContributorContext &context, Wrench &wrench, AeroTelemetry &telemetry) override;
};

// Thrust multiplier at `distance_m` below a ceiling: 1 / (1 - (R / 2z)^2),
// capped at `max_factor`.
double ceiling_effect_factor(double distance_m, double radius_m, double max_factor);

// Share of a rotor's thrust that pulls it towards a wall `distance_m` away.
double wall_effect_fraction(double distance_m, double radius_m);

// Thrust multiplier at height `height_m` above the ground for a rotor of
// radius `radius_m`: 1 / (1 - (R / 4z)^2), capped at `max_factor`.
double ground_effect_factor(double height_m, double radius_m, double max_factor);

// Prop wash: a rotor sinking into its own wake loses thrust and the thrust
// fluctuates. The fluctuation is independent per rotor - that difference is
// what rocks the craft in roll and pitch - and band-limited (a sum of sines
// with fixed random frequencies and phases, so it does not depend on the
// tick rate and replays identically).
class PropWashContributor : public ForceContributor {
public:
	PropWashContributor();
	void apply(const ContributorContext &context, Wrench &wrench, AeroTelemetry &telemetry) override;
	void reset() override;

	static constexpr int kSines = 6;

private:
	struct Sine {
		double band_position = 0.0; // 0..1 within the frequency band
		double phase = 0.0; // radians, advanced every step
		double start_phase = 0.0;
	};
	std::array<std::array<Sine, kSines>, kRotorCount> sines_;
};

// How strongly a rotor is in the wake band, 0..1, from its descent speed and
// in-plane speed, both divided by the induced velocity v_h. Full between 0.7
// and 1.3 v_h of descent, zero below 0.3 and above 1.8; fades out as the
// in-plane speed goes from 0.75 to 0.95 v_h.
double prop_wash_band(double descent_over_vh, double in_plane_over_vh);

} // namespace propwash
