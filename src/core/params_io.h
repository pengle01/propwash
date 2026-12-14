#pragma once

// Loads a drone preset (JSON text) into DroneParams. See godot/presets/.

#include <string>

#include "core/params.h"

namespace propwash {

// Returns false and fills `error` if the text is not valid JSON or a required
// field is missing or out of range. `out` is only written on success.
bool load_drone_params(const std::string &json_text, DroneParams &out, std::string &error);

// The inverse: every setting written out, so a saved profile is complete.
// Loading the result gives back the same parameters.
std::string drone_params_to_json(const DroneParams &params);

} // namespace propwash
