#pragma once

// Tiny self-registering test harness: no dependencies, no exceptions.

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "core/params.h"

namespace test {

struct Case {
	const char *name;
	void (*fn)();
};

inline std::vector<Case> &cases() {
	static std::vector<Case> list;
	return list;
}

inline int &failures() {
	static int count = 0;
	return count;
}

struct Registrar {
	Registrar(const char *name, void (*fn)()) { cases().push_back({ name, fn }); }
};

// The 5-inch preset, loaded once by main() from the same file the game uses.
propwash::DroneParams &preset();

// The 5-inch preset with every aerodynamic effect off, for tests of the
// mechanics alone.
inline propwash::DroneParams vacuum_preset() {
	propwash::DroneParams params = preset();
	params.aero.rotor_drag_coeff = 0.0;
	params.aero.body_drag_area_m2 = {};
	params.aero.ground_effect_strength = 0.0;
	params.aero.prop_wash_strength = 0.0;
	params.motor.prop_effective_pitch_m = 0.0;
	return params;
}

// Another preset from the same folder, e.g. "tinywhoop.json". Loaded on first use.
const propwash::DroneParams &preset_file(const std::string &file_name);

} // namespace test

#define TEST(name) \
	static void name(); \
	static test::Registrar registrar_##name(#name, name); \
	static void name()

#define CHECK(cond) \
	do { \
		if (!(cond)) { \
			++test::failures(); \
			std::printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
		} \
	} while (0)

#define CHECK_NEAR(a, b, tol) \
	do { \
		const double va_ = (a); \
		const double vb_ = (b); \
		if (!(std::fabs(va_ - vb_) <= (tol))) { \
			++test::failures(); \
			std::printf("    FAIL %s:%d: %s = %.9g, expected %.9g (tolerance %.3g)\n", __FILE__, __LINE__, #a, va_, vb_, static_cast<double>(tol)); \
		} \
	} while (0)
