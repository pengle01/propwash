class_name PresetLibrary
extends RefCounted

# Where drone presets live: the built-in ones shipped with the game and the
# profiles saved from the tuning panel. Also remembers the last one used.

const BUILTIN_DIR := "res://presets"
const USER_DIR := "user://presets"
const SETTINGS_PATH := "user://settings.cfg"
const DEFAULT_PRESET := "res://presets/five_inch.json"


# [{ "name": String, "path": String, "builtin": bool }], built-ins first.
static func list() -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	for dir in [BUILTIN_DIR, USER_DIR]:
		if not DirAccess.dir_exists_absolute(dir):
			continue
		var files := DirAccess.get_files_at(dir)
		files.sort()
		for file in files:
			if not file.ends_with(".json"):
				continue
			var path: String = dir + "/" + file
			var data: Variant = JSON.parse_string(FileAccess.get_file_as_string(path))
			if typeof(data) != TYPE_DICTIONARY:
				continue
			out.append({
				"name": str((data as Dictionary).get("name", file.get_basename())),
				"path": path,
				"builtin": dir == BUILTIN_DIR,
			})
	return out


# Saves preset JSON as a user profile. Returns its path, or "" on failure.
static func save(profile_name: String, json_text: String) -> String:
	var slug := profile_name.strip_edges().to_lower().validate_filename().replace(" ", "_")
	if slug.is_empty():
		return ""
	DirAccess.make_dir_recursive_absolute(USER_DIR)
	var path := USER_DIR + "/" + slug + ".json"
	var file := FileAccess.open(path, FileAccess.WRITE)
	if file == null:
		return ""
	file.store_string(json_text)
	return path


static func last_used() -> String:
	var settings := ConfigFile.new()
	settings.load(SETTINGS_PATH)
	var path := str(settings.get_value("drone", "preset", DEFAULT_PRESET))
	return path if FileAccess.file_exists(path) else DEFAULT_PRESET


static func remember(path: String) -> void:
	var settings := ConfigFile.new()
	settings.load(SETTINGS_PATH) # keep other sections; a missing file is fine
	settings.set_value("drone", "preset", path)
	settings.save(SETTINGS_PATH)
