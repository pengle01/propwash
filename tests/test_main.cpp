// Sim-core unit tests. Engine-free: build and run with `scons tests`.
// Usage: propwash_tests [path/to/five_inch.json]

#include <fstream>
#include <map>
#include <sstream>

#include "core/params_io.h"
#include "test.h"

namespace test {

propwash::DroneParams &preset() {
	static propwash::DroneParams params;
	return params;
}

namespace {
std::string preset_dir;

bool read_preset(const std::string &path, propwash::DroneParams &out) {
	std::ifstream file(path);
	if (!file) {
		std::printf("cannot open preset '%s' (run from the repo root or pass the path)\n", path.c_str());
		return false;
	}
	std::stringstream text;
	text << file.rdbuf();
	std::string error;
	if (!propwash::load_drone_params(text.str(), out, error)) {
		std::printf("preset '%s' failed to load: %s\n", path.c_str(), error.c_str());
		return false;
	}
	// A perfect craft in still air unless a test asks otherwise; the sizes
	// from the file are kept, so a test only has to set the strength.
	out.flaws.strength = 0.0;
	return true;
}
} // namespace

const propwash::DroneParams &preset_file(const std::string &file_name) {
	static std::map<std::string, propwash::DroneParams> loaded;
	auto found = loaded.find(file_name);
	if (found == loaded.end()) {
		propwash::DroneParams params;
		if (!read_preset(preset_dir + file_name, params)) {
			++failures();
		}
		found = loaded.emplace(file_name, params).first;
	}
	return found->second;
}

} // namespace test

int main(int argc, char **argv) {
	const std::string path = argc > 1 ? argv[1] : "godot/presets/five_inch.json";
	const size_t slash = path.find_last_of("/\\");
	test::preset_dir = slash == std::string::npos ? "" : path.substr(0, slash + 1);
	if (!test::read_preset(path, test::preset())) {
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
