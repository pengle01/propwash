#include "core/params_io.h"

#include <cstdio>

#include "core/json.h"

namespace propwash {

namespace {

struct Reader {
	std::string error;

	void fail(const std::string &message) {
		if (error.empty()) {
			error = message;
		}
	}

	const JsonValue *object(const JsonValue &parent, const char *key) {
		const JsonValue *v = parent.find(key);
		if (!v || v->type != JsonValue::Type::Object) {
			fail(std::string("missing object '") + key + "'");
			return nullptr;
		}
		return v;
	}

	double number(const JsonValue &parent, const char *key) {
		const JsonValue *v = parent.find(key);
		if (!v || v->type != JsonValue::Type::Number) {
			fail(std::string("missing number '") + key + "'");
			return 0.0;
		}
		return v->number;
	}

	double positive(const JsonValue &parent, const char *key) {
		const double value = number(parent, key);
		if (error.empty() && !(value > 0.0)) {
			fail(std::string("'") + key + "' must be greater than 0");
		}
		return value;
	}

	double number_or(const JsonValue &parent, const char *key, double fallback) {
		const JsonValue *v = parent.find(key);
		return v && v->type == JsonValue::Type::Number ? v->number : fallback;
	}

	bool bool_or(const JsonValue &parent, const char *key, bool fallback) {
		const JsonValue *v = parent.find(key);
		return v && v->type == JsonValue::Type::Bool ? v->boolean : fallback;
	}

	// Array of exactly `count` numbers.
	bool numbers(const JsonValue &parent, const char *key, size_t count, double *out) {
		const JsonValue *v = parent.find(key);
		if (!v || v->type != JsonValue::Type::Array || v->array.size() != count) {
			fail(std::string("'") + key + "' must be an array of " + std::to_string(count) + " numbers");
			return false;
		}
		for (size_t i = 0; i < count; ++i) {
			if (v->array[i].type != JsonValue::Type::Number) {
				fail(std::string("'") + key + "' must contain only numbers");
				return false;
			}
			out[i] = v->array[i].number;
		}
		return true;
	}

	bool number_list(const JsonValue &parent, const char *key, std::vector<double> &out) {
		const JsonValue *v = parent.find(key);
		if (!v || v->type != JsonValue::Type::Array || v->array.empty()) {
			fail(std::string("'") + key + "' must be a non-empty array of numbers");
			return false;
		}
		for (const JsonValue &item : v->array) {
			if (item.type != JsonValue::Type::Number) {
				fail(std::string("'") + key + "' must contain only numbers");
				return false;
			}
			out.push_back(item.number);
		}
		return true;
	}
};

// The tune's settings by preset key, shared by the loader and the writer.
struct AxisField {
	const char *key;
	Axis3 *value;
};

std::vector<AxisField> axis_fields(FcConfig &c) {
	return {
		{ "rc_rate", &c.rc_rate }, { "rate", &c.rate }, { "expo", &c.expo },
		{ "p", &c.p }, { "i", &c.i }, { "d", &c.d }, { "d_min", &c.d_min }, { "f", &c.f },
	};
}

struct NumberField {
	const char *key;
	double *value;
};

std::vector<NumberField> number_fields(FcConfig &c) {
	return {
		{ "rate_limit_deg_s", &c.rate_limit_deg_s },
		{ "rx_rate_hz", &c.rx_rate_hz },
		{ "rc_smoothing_auto_factor", &c.rc_smoothing_auto_factor },
		{ "deadband", &c.deadband },
		{ "d_min_gain", &c.d_min_gain },
		{ "d_min_advance", &c.d_min_advance },
		{ "pidsum_limit", &c.pidsum_limit },
		{ "pidsum_limit_yaw", &c.pidsum_limit_yaw },
		{ "iterm_relax_cutoff_hz", &c.iterm_relax_cutoff_hz },
		{ "iterm_windup", &c.iterm_windup },
		{ "iterm_limit", &c.iterm_limit },
		{ "feedforward_smooth_factor", &c.feedforward_smooth_factor },
		{ "feedforward_boost", &c.feedforward_boost },
		{ "feedforward_max_rate_limit", &c.feedforward_max_rate_limit },
		{ "anti_gravity_gain", &c.anti_gravity_gain },
		{ "anti_gravity_cutoff_hz", &c.anti_gravity_cutoff_hz },
		{ "anti_gravity_p_gain", &c.anti_gravity_p_gain },
		{ "tpa_rate", &c.tpa_rate },
		{ "tpa_breakpoint", &c.tpa_breakpoint },
		{ "gyro_lpf1_min_hz", &c.gyro_lpf1_min_hz },
		{ "gyro_lpf1_max_hz", &c.gyro_lpf1_max_hz },
		{ "gyro_lpf1_expo", &c.gyro_lpf1_expo },
		{ "gyro_lpf2_hz", &c.gyro_lpf2_hz },
		{ "dterm_lpf1_min_hz", &c.dterm_lpf1_min_hz },
		{ "dterm_lpf1_max_hz", &c.dterm_lpf1_max_hz },
		{ "dterm_lpf1_expo", &c.dterm_lpf1_expo },
		{ "dterm_lpf2_hz", &c.dterm_lpf2_hz },
		{ "yaw_lowpass_hz", &c.yaw_lowpass_hz },
		{ "angle_limit_deg", &c.angle_limit_deg },
		{ "angle_strength", &c.angle_strength },
		{ "horizon_strength", &c.horizon_strength },
		{ "horizon_limit_sticks", &c.horizon_limit_sticks },
		{ "horizon_limit_deg", &c.horizon_limit_deg },
		{ "motor_idle", &c.motor_idle },
		{ "motor_output_limit", &c.motor_output_limit },
		{ "thrust_linear", &c.thrust_linear },
		{ "throttle_boost", &c.throttle_boost },
		{ "throttle_boost_cutoff_hz", &c.throttle_boost_cutoff_hz },
	};
}

std::vector<NumberField> aero_fields(AeroParams &a) {
	return {
		{ "air_density_kg_m3", &a.air_density_kg_m3 },
		{ "rotor_drag_coeff", &a.rotor_drag_coeff },
		{ "ground_effect_strength", &a.ground_effect_strength },
		{ "ground_effect_max", &a.ground_effect_max },
		{ "ceiling_effect_strength", &a.ceiling_effect_strength },
		{ "ceiling_effect_max", &a.ceiling_effect_max },
		{ "wall_effect_strength", &a.wall_effect_strength },
		{ "prop_wash_strength", &a.prop_wash_strength },
		{ "prop_wash_mean_loss", &a.prop_wash_mean_loss },
		{ "prop_wash_amplitude", &a.prop_wash_amplitude },
		{ "prop_wash_min_hz", &a.prop_wash_min_hz },
		{ "prop_wash_max_hz", &a.prop_wash_max_hz },
	};
}

std::vector<NumberField> collision_fields(CollisionParams &c) {
	return {
		{ "guard_radius_m", &c.guard_radius_m },
		{ "restitution", &c.restitution },
		{ "friction", &c.friction },
		{ "crash_speed_m_s", &c.crash_speed_m_s },
	};
}

std::vector<NumberField> flaw_fields(FlawParams &f) {
	return {
		{ "strength", &f.strength },
		{ "level_error_deg", &f.level_error_deg },
		{ "gyro_bias_deg_s", &f.gyro_bias_deg_s },
		{ "gyro_noise_deg_s", &f.gyro_noise_deg_s },
		{ "thrust_mismatch", &f.thrust_mismatch },
		{ "cg_offset_m", &f.cg_offset_m },
		{ "turbulence_m_s", &f.turbulence_m_s },
		{ "turbulence_max_hz", &f.turbulence_max_hz },
		{ "recirculation", &f.recirculation },
		{ "seed", &f.seed },
	};
}

const char *const kRatesTypeNames[] = { "betaflight", "actual", "kiss", "raceflight", "quick" };

std::string num(double value) {
	char buffer[40];
	std::snprintf(buffer, sizeof(buffer), "%.10g", value);
	return buffer;
}

std::string quoted(const std::string &text) {
	std::string out = "\"";
	for (const char ch : text) {
		if (ch == '"' || ch == '\\') {
			out += '\\';
			out += ch;
		} else if (ch == '\n') {
			out += "\\n";
		} else if (static_cast<unsigned char>(ch) >= 0x20) {
			out += ch;
		}
	}
	return out + "\"";
}

template <typename List>
std::string num_list(const List &values) {
	std::string out = "[";
	for (size_t i = 0; i < values.size(); ++i) {
		out += (i ? ", " : "") + num(values[i]);
	}
	return out + "]";
}

} // namespace

bool load_drone_params(const std::string &json_text, DroneParams &out, std::string &error) {
	JsonValue root;
	if (!parse_json(json_text, root, error)) {
		return false;
	}
	if (root.type != JsonValue::Type::Object) {
		error = "preset root must be an object";
		return false;
	}

	Reader r;
	DroneParams p;

	if (const JsonValue *name = root.find("name"); name && name->type == JsonValue::Type::String) {
		p.name = name->string;
	}

	if (const JsonValue *body = r.object(root, "body")) {
		p.body.mass_kg = r.positive(*body, "mass_kg");
		p.body.ground_clearance_m = r.number_or(*body, "ground_clearance_m", 0.0);
		if (const JsonValue *full = body->find("inertia_kg_m2")) {
			// Full tensor: three rows of three.
			if (full->type != JsonValue::Type::Array || full->array.size() != 3) {
				r.fail("'inertia_kg_m2' must be a 3x3 array");
			} else {
				for (size_t row = 0; row < 3 && r.error.empty(); ++row) {
					const JsonValue &line = full->array[row];
					if (line.type != JsonValue::Type::Array || line.array.size() != 3) {
						r.fail("'inertia_kg_m2' must be a 3x3 array");
						break;
					}
					for (size_t col = 0; col < 3; ++col) {
						p.body.inertia_kg_m2.m[row][col] = line.array[col].number;
					}
				}
			}
		} else {
			double d[3] = {};
			if (r.numbers(*body, "inertia_diag_kg_m2", 3, d)) {
				if (d[0] > 0.0 && d[1] > 0.0 && d[2] > 0.0) {
					p.body.inertia_kg_m2 = Mat3::diagonal(d[0], d[1], d[2]);
				} else {
					r.fail("'inertia_diag_kg_m2' values must be greater than 0");
				}
			}
		}
		Mat3 unused;
		if (r.error.empty() && !invert(p.body.inertia_kg_m2, unused)) {
			r.fail("inertia tensor is singular");
		}
	}

	const JsonValue *rotors = root.find("rotors");
	if (!rotors || rotors->type != JsonValue::Type::Array || rotors->array.size() != static_cast<size_t>(kRotorCount)) {
		r.fail("'rotors' must be an array of 4 rotors");
	} else {
		for (int i = 0; i < kRotorCount; ++i) {
			const JsonValue &rotor = rotors->array[static_cast<size_t>(i)];
			double pos[3] = {};
			if (rotor.type != JsonValue::Type::Object || !r.numbers(rotor, "position_m", 3, pos)) {
				r.fail("each rotor needs 'position_m' and 'spin'");
				break;
			}
			const double spin = r.number(rotor, "spin");
			if (spin != 1.0 && spin != -1.0) {
				r.fail("rotor 'spin' must be 1 (CCW from above) or -1 (CW)");
				break;
			}
			p.rotors[static_cast<size_t>(i)].position = { pos[0], pos[1], pos[2] };
			p.rotors[static_cast<size_t>(i)].spin = static_cast<int>(spin);
		}
	}

	if (const JsonValue *motor = r.object(root, "motor")) {
		const JsonValue *model = motor->find("model");
		const std::string model_name = model && model->type == JsonValue::Type::String ? model->string : "dc";
		if (model_name == "dc") {
			p.motor.model = MotorModel::DC;
		} else if (model_name == "lag") {
			p.motor.model = MotorModel::Lag;
		} else {
			r.fail("motor 'model' must be \"dc\" or \"lag\"");
		}
		p.motor.kv_rpm_per_volt = r.positive(*motor, "kv_rpm_per_volt");
		p.motor.resistance_ohm = r.positive(*motor, "resistance_ohm");
		p.motor.rotor_inertia_kg_m2 = r.positive(*motor, "rotor_inertia_kg_m2");
		p.motor.k_thrust = r.positive(*motor, "k_thrust");
		p.motor.k_torque = r.positive(*motor, "k_torque");
		p.motor.prop_radius_m = r.number_or(*motor, "prop_radius_m", 0.0);
		p.motor.prop_effective_pitch_m = r.number_or(*motor, "prop_effective_pitch_m", 0.0);
		if (r.error.empty() && (p.motor.prop_radius_m < 0.0 || p.motor.prop_effective_pitch_m < 0.0)) {
			r.fail("prop radius and pitch must not be negative");
		}
		p.motor.max_current_a = r.number_or(*motor, "max_current_a", p.motor.max_current_a);
		p.motor.active_braking = r.bool_or(*motor, "active_braking", p.motor.active_braking);
		p.motor.lag_max_omega_rad_s = r.number_or(*motor, "lag_max_omega_rad_s", 0.0);
		p.motor.lag_tau_up_s = r.number_or(*motor, "lag_tau_up_s", p.motor.lag_tau_up_s);
		p.motor.lag_tau_down_s = r.number_or(*motor, "lag_tau_down_s", p.motor.lag_tau_down_s);
		p.reaction_includes_rotor_accel = r.bool_or(*motor, "reaction_includes_rotor_accel", true);
		if (r.error.empty() && !(p.motor.max_current_a > 0.0)) {
			r.fail("'max_current_a' must be greater than 0");
		}
		if (r.error.empty() && !(p.motor.lag_tau_up_s > 0.0 && p.motor.lag_tau_down_s > 0.0)) {
			r.fail("lag time constants must be greater than 0");
		}
		if (r.error.empty() && p.motor.model == MotorModel::Lag && !(p.motor.lag_max_omega_rad_s > 0.0)) {
			r.fail("the lag motor model needs 'lag_max_omega_rad_s'");
		}
	}

	if (const JsonValue *battery = r.object(root, "battery")) {
		const double cells = r.positive(*battery, "cells");
		p.battery.cells = static_cast<int>(cells);
		p.battery.capacity_ah = r.positive(*battery, "capacity_ah");
		p.battery.pack_resistance_ohm = r.number(*battery, "pack_resistance_ohm");
		r.number_list(*battery, "ocv_soc", p.battery.ocv_soc);
		r.number_list(*battery, "ocv_volts_per_cell", p.battery.ocv_volts_per_cell);
		if (r.error.empty()) {
			if (p.battery.ocv_soc.size() != p.battery.ocv_volts_per_cell.size()) {
				r.fail("'ocv_soc' and 'ocv_volts_per_cell' must have the same length");
			}
			for (size_t i = 1; i < p.battery.ocv_soc.size(); ++i) {
				if (!(p.battery.ocv_soc[i] > p.battery.ocv_soc[i - 1])) {
					r.fail("'ocv_soc' must be strictly ascending");
					break;
				}
			}
			if (p.battery.pack_resistance_ohm < 0.0) {
				r.fail("'pack_resistance_ohm' must not be negative");
			}
		}
	}

	// Optional aerodynamics; anything left out keeps its default.
	if (const JsonValue *aero = root.find("aerodynamics"); aero && aero->type == JsonValue::Type::Object) {
		for (const NumberField &field : aero_fields(p.aero)) {
			*field.value = r.number_or(*aero, field.key, *field.value);
		}
		if (aero->find("body_drag_area_m2")) {
			double area[3] = {};
			if (r.numbers(*aero, "body_drag_area_m2", 3, area)) {
				p.aero.body_drag_area_m2 = { area[0], area[1], area[2] };
			}
		}
		if (r.error.empty()) {
			const AeroParams &a = p.aero;
			if (!(a.air_density_kg_m3 > 0.0)) {
				r.fail("'air_density_kg_m3' must be greater than 0");
			} else if (a.rotor_drag_coeff < 0.0 || a.body_drag_area_m2.x < 0.0 || a.body_drag_area_m2.y < 0.0 || a.body_drag_area_m2.z < 0.0) {
				r.fail("drag coefficients must not be negative");
			} else if (a.ground_effect_strength < 0.0 || a.ground_effect_max < 1.0 || a.ground_effect_max > 3.0) {
				r.fail("need ground_effect_strength >= 0 and 1 <= ground_effect_max <= 3");
			} else if (a.ceiling_effect_strength < 0.0 || a.ceiling_effect_max < 1.0 || a.ceiling_effect_max > 3.0 || a.wall_effect_strength < 0.0) {
				r.fail("need ceiling_effect_strength >= 0, 1 <= ceiling_effect_max <= 3 and wall_effect_strength >= 0");
			} else if (a.prop_wash_strength < 0.0 || a.prop_wash_mean_loss < 0.0 || a.prop_wash_mean_loss > 1.0 || a.prop_wash_amplitude < 0.0 || a.prop_wash_amplitude > 1.0) {
				r.fail("need prop_wash_strength >= 0 and mean loss and amplitude in [0, 1]");
			} else if (!(a.prop_wash_min_hz > 0.0) || a.prop_wash_max_hz < a.prop_wash_min_hz) {
				r.fail("need 0 < prop_wash_min_hz <= prop_wash_max_hz");
			}
		}
	}

	// Optional collision behaviour; anything left out keeps its default.
	if (const JsonValue *collision = root.find("collision"); collision && collision->type == JsonValue::Type::Object) {
		for (const NumberField &field : collision_fields(p.collision)) {
			*field.value = r.number_or(*collision, field.key, *field.value);
		}
		if (r.error.empty()) {
			const CollisionParams &c = p.collision;
			if (c.guard_radius_m < 0.0 || c.restitution < 0.0 || c.restitution > 1.0 || c.friction < 0.0 || !(c.crash_speed_m_s > 0.0)) {
				r.fail("need guard_radius_m >= 0, restitution in [0, 1], friction >= 0 and crash_speed_m_s > 0");
			}
		}
	}

	// Optional imperfections; anything left out stays off.
	if (const JsonValue *flaws = root.find("imperfections"); flaws && flaws->type == JsonValue::Type::Object) {
		for (const NumberField &field : flaw_fields(p.flaws)) {
			*field.value = r.number_or(*flaws, field.key, *field.value);
		}
		if (r.error.empty()) {
			const FlawParams &f = p.flaws;
			if (f.strength < 0.0 || f.level_error_deg < 0.0 || f.gyro_bias_deg_s < 0.0 || f.gyro_noise_deg_s < 0.0 || f.cg_offset_m < 0.0 || f.turbulence_m_s < 0.0 || f.recirculation < 0.0 || f.seed < 0.0) {
				r.fail("'imperfections' values must not be negative");
			} else if (f.level_error_deg > 20.0 || f.thrust_mismatch < 0.0 || f.thrust_mismatch > 0.3) {
				r.fail("need level_error_deg <= 20 and thrust_mismatch in [0, 0.3]");
			} else if (!(f.turbulence_max_hz > 0.0)) {
				r.fail("'turbulence_max_hz' must be greater than 0");
			}
		}
	}

	// Optional tune; anything left out keeps its default.
	if (const JsonValue *fc = root.find("flight_controller"); fc && fc->type == JsonValue::Type::Object) {
		FcConfig &c = p.fc;
		if (const JsonValue *type = fc->find("rates_type"); type && type->type == JsonValue::Type::String) {
			if (type->string == "betaflight") {
				c.rates_type = RatesType::Betaflight;
			} else if (type->string == "actual") {
				c.rates_type = RatesType::Actual;
			} else if (type->string == "kiss") {
				c.rates_type = RatesType::Kiss;
			} else if (type->string == "raceflight") {
				c.rates_type = RatesType::RaceFlight;
			} else if (type->string == "quick") {
				c.rates_type = RatesType::Quick;
			} else {
				r.fail("'rates_type' must be betaflight, actual, kiss, raceflight or quick");
			}
		}
		for (const AxisField &field : axis_fields(c)) {
			if (fc->find(field.key)) {
				r.numbers(*fc, field.key, 3, field.value->data());
			}
		}
		for (const NumberField &field : number_fields(c)) {
			*field.value = r.number_or(*fc, field.key, *field.value);
		}
		c.airmode = r.bool_or(*fc, "airmode", c.airmode);
		c.steps_per_physics_step = static_cast<int>(r.number_or(*fc, "steps_per_physics_step", c.steps_per_physics_step));

		if (r.error.empty()) {
			if (c.steps_per_physics_step < 1) {
				r.fail("'steps_per_physics_step' must be at least 1");
			} else if (c.deadband < 0.0 || c.deadband >= 1.0) {
				r.fail("'deadband' must be in [0, 1)");
			} else if (c.motor_idle < 0.0 || c.motor_output_limit > 1.0 || c.motor_idle >= c.motor_output_limit) {
				r.fail("need 0 <= motor_idle < motor_output_limit <= 1");
			} else if (c.tpa_breakpoint < 0.0 || c.tpa_breakpoint >= 1.0) {
				r.fail("'tpa_breakpoint' must be in [0, 1)");
			} else if (c.angle_limit_deg <= 0.0 || c.angle_limit_deg > 85.0) {
				r.fail("'angle_limit_deg' must be in (0, 85]");
			} else if (c.angle_strength < 0.0 || c.horizon_strength < 0.0 || c.horizon_limit_sticks < 0.0 || c.horizon_limit_deg < 0.0) {
				r.fail("angle and horizon settings must not be negative");
			} else if (c.rx_rate_hz < 0.0 || c.iterm_limit < 0.0 || c.pidsum_limit <= 0.0 || c.pidsum_limit_yaw <= 0.0) {
				r.fail("flight_controller limits and rates must not be negative");
			}
		}
	}

	// Optional reference data.
	if (const JsonValue *reference = root.find("reference"); reference && reference->type == JsonValue::Type::Object) {
		if (const JsonValue *stand = reference->find("stand_point"); stand && stand->type == JsonValue::Type::Object) {
			p.stand_point.present = true;
			if (const JsonValue *source = stand->find("source"); source && source->type == JsonValue::Type::String) {
				p.stand_point.source = source->string;
			}
			p.stand_point.voltage_v = r.number(*stand, "voltage_v");
			p.stand_point.current_a = r.number(*stand, "current_a");
			p.stand_point.rpm = r.number(*stand, "rpm");
			p.stand_point.thrust_n = r.number(*stand, "thrust_n");
		}
	}

	if (!r.error.empty()) {
		error = r.error;
		return false;
	}
	out = p;
	return true;
}

std::string drone_params_to_json(const DroneParams &params) {
	DroneParams p = params; // the field tables take non-const pointers
	std::string o = "{\n";
	o += "  \"name\": " + quoted(p.name) + ",\n";

	o += "  \"body\": {\n";
	o += "    \"mass_kg\": " + num(p.body.mass_kg) + ",\n";
	const Mat3 &inertia = p.body.inertia_kg_m2;
	bool diagonal = true;
	for (int row = 0; row < 3; ++row) {
		for (int col = 0; col < 3; ++col) {
			diagonal = diagonal && (row == col || inertia.m[row][col] == 0.0);
		}
	}
	if (diagonal) {
		o += "    \"inertia_diag_kg_m2\": [" + num(inertia.m[0][0]) + ", " + num(inertia.m[1][1]) + ", " + num(inertia.m[2][2]) + "],\n";
	} else {
		o += "    \"inertia_kg_m2\": [";
		for (int row = 0; row < 3; ++row) {
			o += std::string(row ? ", " : "") + "[" + num(inertia.m[row][0]) + ", " + num(inertia.m[row][1]) + ", " + num(inertia.m[row][2]) + "]";
		}
		o += "],\n";
	}
	o += "    \"ground_clearance_m\": " + num(p.body.ground_clearance_m) + "\n  },\n";

	o += "  \"rotors\": [\n";
	for (int i = 0; i < kRotorCount; ++i) {
		const RotorMount &rotor = p.rotors[static_cast<size_t>(i)];
		o += "    { \"position_m\": [" + num(rotor.position.x) + ", " + num(rotor.position.y) + ", " + num(rotor.position.z) + "], \"spin\": " + num(rotor.spin) + " }";
		o += i + 1 < kRotorCount ? ",\n" : "\n";
	}
	o += "  ],\n";

	const MotorParams &m = p.motor;
	o += "  \"motor\": {\n";
	o += std::string("    \"model\": ") + (m.model == MotorModel::Lag ? "\"lag\"" : "\"dc\"") + ",\n";
	o += "    \"kv_rpm_per_volt\": " + num(m.kv_rpm_per_volt) + ",\n";
	o += "    \"resistance_ohm\": " + num(m.resistance_ohm) + ",\n";
	o += "    \"rotor_inertia_kg_m2\": " + num(m.rotor_inertia_kg_m2) + ",\n";
	o += "    \"k_thrust\": " + num(m.k_thrust) + ",\n";
	o += "    \"k_torque\": " + num(m.k_torque) + ",\n";
	o += "    \"prop_radius_m\": " + num(m.prop_radius_m) + ",\n";
	o += "    \"prop_effective_pitch_m\": " + num(m.prop_effective_pitch_m) + ",\n";
	o += "    \"max_current_a\": " + num(m.max_current_a) + ",\n";
	o += std::string("    \"active_braking\": ") + (m.active_braking ? "true" : "false") + ",\n";
	o += std::string("    \"reaction_includes_rotor_accel\": ") + (p.reaction_includes_rotor_accel ? "true" : "false") + ",\n";
	o += "    \"lag_max_omega_rad_s\": " + num(m.lag_max_omega_rad_s) + ",\n";
	o += "    \"lag_tau_up_s\": " + num(m.lag_tau_up_s) + ",\n";
	o += "    \"lag_tau_down_s\": " + num(m.lag_tau_down_s) + "\n  },\n";

	o += "  \"battery\": {\n";
	o += "    \"cells\": " + num(p.battery.cells) + ",\n";
	o += "    \"capacity_ah\": " + num(p.battery.capacity_ah) + ",\n";
	o += "    \"pack_resistance_ohm\": " + num(p.battery.pack_resistance_ohm) + ",\n";
	o += "    \"ocv_soc\": " + num_list(p.battery.ocv_soc) + ",\n";
	o += "    \"ocv_volts_per_cell\": " + num_list(p.battery.ocv_volts_per_cell) + "\n  },\n";

	o += "  \"aerodynamics\": {\n";
	for (const NumberField &field : aero_fields(p.aero)) {
		o += std::string("    \"") + field.key + "\": " + num(*field.value) + ",\n";
	}
	o += "    \"body_drag_area_m2\": [" + num(p.aero.body_drag_area_m2.x) + ", " + num(p.aero.body_drag_area_m2.y) + ", " + num(p.aero.body_drag_area_m2.z) + "]\n  },\n";

	o += "  \"collision\": {\n";
	{
		const std::vector<NumberField> fields = collision_fields(p.collision);
		for (size_t i = 0; i < fields.size(); ++i) {
			o += std::string("    \"") + fields[i].key + "\": " + num(*fields[i].value) + (i + 1 < fields.size() ? ",\n" : "\n  },\n");
		}
	}

	o += "  \"imperfections\": {\n";
	{
		const std::vector<NumberField> fields = flaw_fields(p.flaws);
		for (size_t i = 0; i < fields.size(); ++i) {
			o += std::string("    \"") + fields[i].key + "\": " + num(*fields[i].value) + (i + 1 < fields.size() ? ",\n" : "\n  },\n");
		}
	}

	o += "  \"flight_controller\": {\n";
	o += std::string("    \"rates_type\": \"") + kRatesTypeNames[static_cast<int>(p.fc.rates_type)] + "\",\n";
	for (const AxisField &field : axis_fields(p.fc)) {
		o += std::string("    \"") + field.key + "\": " + num_list(*field.value) + ",\n";
	}
	for (const NumberField &field : number_fields(p.fc)) {
		o += std::string("    \"") + field.key + "\": " + num(*field.value) + ",\n";
	}
	o += std::string("    \"airmode\": ") + (p.fc.airmode ? "true" : "false") + ",\n";
	o += "    \"steps_per_physics_step\": " + num(p.fc.steps_per_physics_step) + "\n  }";

	if (p.stand_point.present) {
		o += ",\n  \"reference\": {\n    \"stand_point\": {\n";
		o += "      \"source\": " + quoted(p.stand_point.source) + ",\n";
		o += "      \"voltage_v\": " + num(p.stand_point.voltage_v) + ",\n";
		o += "      \"current_a\": " + num(p.stand_point.current_a) + ",\n";
		o += "      \"rpm\": " + num(p.stand_point.rpm) + ",\n";
		o += "      \"thrust_n\": " + num(p.stand_point.thrust_n) + "\n    }\n  }";
	}
	o += "\n}\n";
	return o;
}

} // namespace propwash
