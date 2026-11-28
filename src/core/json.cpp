#include "core/json.h"

#include <cstdlib>
#include <cstring>

namespace propwash {

const JsonValue *JsonValue::find(const std::string &key) const {
	for (size_t i = 0; i < keys.size(); ++i) {
		if (keys[i] == key) {
			return &values[i];
		}
	}
	return nullptr;
}

namespace {

struct Parser {
	explicit Parser(const std::string &source) :
			text(source) {}

	const std::string &text;
	size_t pos = 0;
	std::string error;
	int depth = 0;

	bool fail(const char *message) {
		if (error.empty()) {
			error = std::string(message) + " at offset " + std::to_string(pos);
		}
		return false;
	}

	void skip_space() {
		while (pos < text.size() && (text[pos] == ' ' || text[pos] == '\t' || text[pos] == '\n' || text[pos] == '\r')) {
			++pos;
		}
	}

	bool literal(const char *word) {
		const size_t n = std::strlen(word);
		if (text.compare(pos, n, word) != 0) {
			return fail("unexpected token");
		}
		pos += n;
		return true;
	}

	bool parse_string(std::string &out) {
		++pos; // opening quote
		while (pos < text.size()) {
			const char c = text[pos++];
			if (c == '"') {
				return true;
			}
			if (c != '\\') {
				out += c;
				continue;
			}
			if (pos >= text.size()) {
				break;
			}
			const char e = text[pos++];
			switch (e) {
				case 'n':
					out += '\n';
					break;
				case 't':
					out += '\t';
					break;
				case 'r':
					out += '\r';
					break;
				case 'b':
					out += '\b';
					break;
				case 'f':
					out += '\f';
					break;
				case 'u': {
					if (pos + 4 > text.size()) {
						return fail("bad \\u escape");
					}
					const unsigned long code = std::strtoul(text.substr(pos, 4).c_str(), nullptr, 16);
					pos += 4;
					// Basic Multilingual Plane only; enough for preset text.
					if (code < 0x80) {
						out += static_cast<char>(code);
					} else if (code < 0x800) {
						out += static_cast<char>(0xC0 | (code >> 6));
						out += static_cast<char>(0x80 | (code & 0x3F));
					} else {
						out += static_cast<char>(0xE0 | (code >> 12));
						out += static_cast<char>(0x80 | ((code >> 6) & 0x3F));
						out += static_cast<char>(0x80 | (code & 0x3F));
					}
					break;
				}
				default:
					out += e; // \" \\ \/
					break;
			}
		}
		return fail("unterminated string");
	}

	bool parse_value(JsonValue &out) {
		if (++depth > 64) {
			return fail("nesting too deep");
		}
		skip_space();
		if (pos >= text.size()) {
			return fail("unexpected end of input");
		}
		bool ok = true;
		const char c = text[pos];
		if (c == '{') {
			out.type = JsonValue::Type::Object;
			++pos;
			skip_space();
			if (pos < text.size() && text[pos] == '}') {
				++pos;
			} else {
				while (ok) {
					skip_space();
					if (pos >= text.size() || text[pos] != '"') {
						ok = fail("expected a member name");
						break;
					}
					std::string key;
					if (!parse_string(key)) {
						ok = false;
						break;
					}
					skip_space();
					if (pos >= text.size() || text[pos] != ':') {
						ok = fail("expected ':'");
						break;
					}
					++pos;
					JsonValue member;
					if (!parse_value(member)) {
						ok = false;
						break;
					}
					out.keys.push_back(std::move(key));
					out.values.push_back(std::move(member));
					skip_space();
					if (pos < text.size() && text[pos] == ',') {
						++pos;
						continue;
					}
					if (pos < text.size() && text[pos] == '}') {
						++pos;
						break;
					}
					ok = fail("expected ',' or '}'");
				}
			}
		} else if (c == '[') {
			out.type = JsonValue::Type::Array;
			++pos;
			skip_space();
			if (pos < text.size() && text[pos] == ']') {
				++pos;
			} else {
				while (ok) {
					JsonValue item;
					if (!parse_value(item)) {
						ok = false;
						break;
					}
					out.array.push_back(std::move(item));
					skip_space();
					if (pos < text.size() && text[pos] == ',') {
						++pos;
						continue;
					}
					if (pos < text.size() && text[pos] == ']') {
						++pos;
						break;
					}
					ok = fail("expected ',' or ']'");
				}
			}
		} else if (c == '"') {
			out.type = JsonValue::Type::String;
			ok = parse_string(out.string);
		} else if (c == 't') {
			out.type = JsonValue::Type::Bool;
			out.boolean = true;
			ok = literal("true");
		} else if (c == 'f') {
			out.type = JsonValue::Type::Bool;
			out.boolean = false;
			ok = literal("false");
		} else if (c == 'n') {
			out.type = JsonValue::Type::Null;
			ok = literal("null");
		} else {
			const char *start = text.c_str() + pos;
			char *end = nullptr;
			const double value = std::strtod(start, &end);
			if (end == start) {
				ok = fail("unexpected character");
			} else {
				out.type = JsonValue::Type::Number;
				out.number = value;
				pos += static_cast<size_t>(end - start);
			}
		}
		--depth;
		return ok;
	}
};

} // namespace

bool parse_json(const std::string &text, JsonValue &out, std::string &error) {
	Parser parser(text);
	JsonValue value;
	if (!parser.parse_value(value)) {
		error = parser.error;
		return false;
	}
	parser.skip_space();
	if (parser.pos != text.size()) {
		parser.fail("trailing characters");
		error = parser.error;
		return false;
	}
	out = std::move(value);
	return true;
}

} // namespace propwash
