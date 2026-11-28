// Sim-core unit tests. Engine-free: build and run with `scons tests`.
// Usage: propwash_tests [path/to/five_inch.json]

#include <fstream>
#include <sstream>

#include "core/params_io.h"
#include "test.h"

namespace test {

propwash::DroneParams &preset() {
	static propwash::DroneParams params;
	return params;
}

} // namespace test

int main(int argc, char **argv) {
	const std::string path = argc > 1 ? argv[1] : "godot/presets/five_inch.json";
	std::ifstream file(path);
	if (!file) {
		std::printf("cannot open preset '%s' (run from the repo root or pass the path)\n", path.c_str());
		return 2;
	}
	std::stringstream text;
	text << file.rdbuf();
	std::string error;
	if (!propwash::load_drone_params(text.str(), test::preset(), error)) {
		std::printf("preset '%s' failed to load: %s\n", path.c_str(), error.c_str());
		return 2;
	}

	for (const test::Case &c : test::cases()) {
		const int before = test::failures();
		c.fn();
		std::printf("%s %s\n", test::failures() == before ? "ok  " : "FAIL", c.name);
	}
	std::printf("\n%zu tests, %d failed checks\n", test::cases().size(), test::failures());
	return test::failures() == 0 ? 0 : 1;
}
