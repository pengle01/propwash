#pragma once

// Small JSON reader for preset files, so the core (and its tests) can load
// drone data without the engine. No exceptions; errors come back as text.

#include <string>
#include <vector>

namespace propwash {

struct JsonValue {
	enum class Type { Null,
		Bool,
		Number,
		String,
		Array,
		Object };

	Type type = Type::Null;
	bool boolean = false;
	double number = 0.0;
	std::string string;
	std::vector<JsonValue> array;
	// Object members, in file order.
	std::vector<std::string> keys;
	std::vector<JsonValue> values;

	// Member of an object by key, or nullptr.
	const JsonValue *find(const std::string &key) const;
};

bool parse_json(const std::string &text, JsonValue &out, std::string &error);

} // namespace propwash
