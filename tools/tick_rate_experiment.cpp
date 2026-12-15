// Tick-rate experiment (SPEC.md, M2): does the flight feel change with the
// physics / flight-controller rate, and what should the default be?
//
// Runs the same manoeuvres on the stock tune at several rates and compares
// each against an 8 kHz reference (the rate real flight controllers run at).
// Engine-free. Build and run with `scons experiment`; it prints Markdown
// tables and writes SVG plots.
//
// Usage: tick_rate_experiment [preset.json] [output_dir]

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "core/flight_sim.h"
#include "core/params_io.h"
#include "core/rates.h"

using namespace propwash;

namespace {

constexpr double kRadToDeg = 57.29577951308232;
constexpr double kReferenceHz = 8000.0;
constexpr double kStickStart = 0.2; // s; a multiple of every receiver interval used
constexpr double kStickTravel = 0.05; // s, a quick thumb movement
constexpr double kStickTarget = 0.5; // -> 185 deg/s on the stock rates
constexpr double kDuration = 0.7; // s
constexpr double kSampleDt = 0.0005; // traces are resampled to 2 kHz for comparison

struct Config {
	std::string label;
	double physics_hz;
	int fc_steps; // controller steps per physics step
};

// Brief roll torque, like a gust or a prop strike.
class TorquePulse : public ForceContributor {
public:
	double start_s = 0.2, length_s = 0.02, torque_nm = 0.15;
	void apply(const ContributorContext &context, Wrench &wrench, AeroTelemetry &) override {
		if (context.time_s >= start_s && context.time_s < start_s + length_s) {
			wrench.torque_body += Vec3{ 0.0, 0.0, -torque_nm }; // rolls right
		}
	}
};

double hover_throttle(const DroneParams &params) {
	double lo = 0.0, hi = 1.0;
	for (int i = 0; i < 30; ++i) {
		const double mid = 0.5 * (lo + hi);
		FlightSim craft(params);
		craft.fc.set_armed(true, {});
		RcInput rc;
		rc.throttle = mid;
		for (int s = 0; s < 4000; ++s) {
			craft.step(rc, 1.0 / 4000.0);
		}
		double thrust = 0.0;
		for (double t : craft.sim.state().rotor_thrust_n) {
			thrust += t;
		}
		(thrust > params.body.mass_kg * craft.sim.gravity_m_s2 ? hi : lo) = mid;
	}
	return 0.5 * (lo + hi);
}

double stick_at(double t) {
	const double x = std::clamp((t - kStickStart) / kStickTravel, 0.0, 1.0);
	return kStickTarget * x * x * (3.0 - 2.0 * x); // smooth start and stop
}

enum class Scenario { StickStep,
	Disturbance };

// Roll rate (deg/s) resampled every kSampleDt. Empty if the run blew up.
std::vector<double> run(DroneParams params, const Config &config, Scenario scenario, double throttle, double gain_scale = 1.0, double duration = kDuration) {
	params.fc.steps_per_physics_step = config.fc_steps;
	for (int a = 0; a < 3; ++a) {
		params.fc.p[a] *= gain_scale;
		params.fc.d[a] *= gain_scale;
		params.fc.d_min[a] *= gain_scale;
	}
	FlightSim craft(params);
	if (scenario == Scenario::Disturbance) {
		craft.sim.add_contributor(std::make_unique<TorquePulse>());
	}
	craft.reset({ 0.0, 100.0, 0.0 });
	craft.fc.set_armed(true, {});

	const double dt = 1.0 / config.physics_hz;
	const int steps = static_cast<int>(duration * config.physics_hz + 0.5);
	std::vector<double> trace;
	trace.reserve(static_cast<size_t>(duration / kSampleDt) + 2);
	double previous_rate = 0.0;
	double next_sample = 0.0;
	RcInput rc;
	rc.throttle = throttle;
	for (int i = 0; i < steps; ++i) {
		const double t0 = i * dt;
		if (scenario == Scenario::StickStep) {
			rc.roll = stick_at(t0);
		}
		craft.step(rc, dt);
		const double rate = -craft.sim.state().body.angular_velocity.z * kRadToDeg;
		if (!std::isfinite(rate) || std::fabs(rate) > 5000.0) {
			return {};
		}
		const double t1 = t0 + dt;
		while (next_sample <= t1 + 1e-12) {
			const double f = std::clamp((next_sample - t0) / dt, 0.0, 1.0);
			trace.push_back(previous_rate + (rate - previous_rate) * f);
			next_sample += kSampleDt;
		}
		previous_rate = rate;
	}
	return trace;
}

double rms_difference(const std::vector<double> &a, const std::vector<double> &b) {
	const size_t n = std::min(a.size(), b.size());
	double sum = 0.0;
	for (size_t i = 0; i < n; ++i) {
		sum += (a[i] - b[i]) * (a[i] - b[i]);
	}
	return n ? std::sqrt(sum / n) : 0.0;
}

double max_difference(const std::vector<double> &a, const std::vector<double> &b) {
	const size_t n = std::min(a.size(), b.size());
	double worst = 0.0;
	for (size_t i = 0; i < n; ++i) {
		worst = std::max(worst, std::fabs(a[i] - b[i]));
	}
	return worst;
}

// First time (s after the stick starts moving) the trace crosses `level`.
double time_to(const std::vector<double> &trace, double level) {
	for (size_t i = 1; i < trace.size(); ++i) {
		if (trace[i] >= level) {
			const double f = (level - trace[i - 1]) / (trace[i] - trace[i - 1]);
			return (static_cast<double>(i) - 1.0 + f) * kSampleDt - kStickStart;
		}
	}
	return -1.0;
}

// Stable if, long after the stick stopped, the rate has stopped moving.
bool is_stable(const DroneParams &params, const Config &config, double throttle, double gain_scale) {
	const std::vector<double> trace = run(params, config, Scenario::StickStep, throttle, gain_scale, 1.5);
	if (trace.empty()) {
		return false;
	}
	double lo = 1e9, hi = -1e9;
	for (size_t i = static_cast<size_t>(1.2 / kSampleDt); i < trace.size(); ++i) {
		lo = std::min(lo, trace[i]);
		hi = std::max(hi, trace[i]);
	}
	return hi - lo < 4.0;
}

// Largest multiplier on P and D (all axes) that still flies without oscillating.
double gain_margin(const DroneParams &params, const Config &config, double throttle) {
	double lo = 1.0, hi = 1.0;
	while (hi < 64.0 && is_stable(params, config, throttle, hi)) {
		lo = hi;
		hi *= 2.0;
	}
	if (hi == 1.0) {
		return 0.0; // not even stable on stock gains
	}
	for (int i = 0; i < 12; ++i) {
		const double mid = 0.5 * (lo + hi);
		(is_stable(params, config, throttle, mid) ? lo : hi) = mid;
	}
	return lo;
}

// Wall-clock cost of one second of flight, as a share of real time.
double cpu_share(const DroneParams &params, const Config &config, double throttle) {
	DroneParams p = params;
	p.fc.steps_per_physics_step = config.fc_steps;
	FlightSim craft(p);
	craft.reset({ 0.0, 100.0, 0.0 });
	craft.fc.set_armed(true, {});
	RcInput rc;
	rc.throttle = throttle;
	const double seconds = 5.0;
	const int steps = static_cast<int>(seconds * config.physics_hz);
	const auto start = std::chrono::steady_clock::now();
	for (int i = 0; i < steps; ++i) {
		rc.roll = 0.2 * std::sin(i * 0.001);
		craft.step(rc, 1.0 / config.physics_hz);
	}
	const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;
	return elapsed.count() / seconds;
}

struct Series {
	std::string label;
	std::vector<double> values;
	const char *colour;
	bool dashed;
};

void write_svg(const std::string &path, const std::string &title, const std::string &y_label, const std::vector<Series> &series, double t_min, double t_max, double y_min, double y_max, double y_tick) {
	const double w = 860, h = 460, left = 70, right = 170, top = 46, bottom = 52;
	const double pw = w - left - right, ph = h - top - bottom;
	const auto px = [&](double t) { return left + (t - t_min) / (t_max - t_min) * pw; };
	const auto py = [&](double y) { return top + (1.0 - (y - y_min) / (y_max - y_min)) * ph; };

	std::ofstream out(path);
	out << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 " << w << " " << h << "\" font-family=\"sans-serif\" font-size=\"13\">\n";
	out << "<rect width=\"100%\" height=\"100%\" fill=\"#ffffff\"/>\n";
	out << "<text x=\"" << left << "\" y=\"26\" font-size=\"16\" font-weight=\"bold\" fill=\"#111\">" << title << "</text>\n";
	for (double y = y_min; y <= y_max + 1e-9; y += y_tick) {
		out << "<line x1=\"" << left << "\" x2=\"" << left + pw << "\" y1=\"" << py(y) << "\" y2=\"" << py(y) << "\" stroke=\"#dddddd\"/>\n";
		out << "<text x=\"" << left - 8 << "\" y=\"" << py(y) + 4 << "\" text-anchor=\"end\" fill=\"#333\">" << y << "</text>\n";
	}
	for (double t = t_min; t <= t_max + 1e-9; t += 0.02) {
		out << "<line x1=\"" << px(t) << "\" x2=\"" << px(t) << "\" y1=\"" << top << "\" y2=\"" << top + ph << "\" stroke=\"#eeeeee\"/>\n";
		out << "<text x=\"" << px(t) << "\" y=\"" << top + ph + 18 << "\" text-anchor=\"middle\" fill=\"#333\">" << std::lround((t - kStickStart) * 1000.0) << "</text>\n";
	}
	out << "<rect x=\"" << left << "\" y=\"" << top << "\" width=\"" << pw << "\" height=\"" << ph << "\" fill=\"none\" stroke=\"#888\"/>\n";
	out << "<text x=\"" << left + pw / 2 << "\" y=\"" << h - 10 << "\" text-anchor=\"middle\" fill=\"#333\">time after the start of the manoeuvre (ms)</text>\n";
	out << "<text transform=\"translate(18 " << top + ph / 2 << ") rotate(-90)\" text-anchor=\"middle\" fill=\"#333\">" << y_label << "</text>\n";

	double legend_y = top + 14;
	for (const Series &s : series) {
		out << "<polyline fill=\"none\" stroke=\"" << s.colour << "\" stroke-width=\"1.8\"" << (s.dashed ? " stroke-dasharray=\"6 4\"" : "") << " points=\"";
		for (size_t i = 0; i < s.values.size(); ++i) {
			const double t = i * kSampleDt;
			if (t < t_min || t > t_max) {
				continue;
			}
			out << px(t) << "," << py(std::clamp(s.values[i], y_min, y_max)) << " ";
		}
		out << "\"/>\n";
		out << "<line x1=\"" << left + pw + 14 << "\" x2=\"" << left + pw + 44 << "\" y1=\"" << legend_y - 4 << "\" y2=\"" << legend_y - 4 << "\" stroke=\"" << s.colour << "\" stroke-width=\"2.5\"" << (s.dashed ? " stroke-dasharray=\"6 4\"" : "") << "/>\n";
		out << "<text x=\"" << left + pw + 50 << "\" y=\"" << legend_y << "\" fill=\"#111\">" << s.label << "</text>\n";
		legend_y += 22;
	}
	out << "</svg>\n";
}

} // namespace

int main(int argc, char **argv) {
	const std::string preset_path = argc > 1 ? argv[1] : "godot/presets/five_inch.json";
	const std::string out_dir = argc > 2 ? argv[2] : "docs/img";

	std::ifstream file(preset_path);
	if (!file) {
		std::printf("cannot open preset '%s'\n", preset_path.c_str());
		return 2;
	}
	std::stringstream text;
	text << file.rdbuf();
	DroneParams params;
	std::string error;
	if (!load_drone_params(text.str(), params, error)) {
		std::printf("preset failed to load: %s\n", error.c_str());
		return 2;
	}

	// The experiment compares the control loop across tick rates; the
	// aerodynamic effects (added later, M5) are switched off so it stays the
	// comparison written up in docs/tick-rate-experiment.md.
	params.aero.rotor_drag_coeff = 0.0;
	params.aero.body_drag_area_m2 = {};
	params.aero.ground_effect_strength = 0.0;
	params.aero.prop_wash_strength = 0.0;
	params.flaws.strength = 0.0;
	params.motor.prop_effective_pitch_m = 0.0;

	const double throttle = hover_throttle(params);
	const Config reference{ "8 kHz (reference)", kReferenceHz, 1 };
	const std::vector<Config> configs = {
		{ "250 Hz", 250.0, 1 },
		{ "500 Hz", 500.0, 1 },
		{ "1 kHz", 1000.0, 1 },
		{ "2 kHz", 2000.0, 1 },
		{ "4 kHz", 4000.0, 1 },
		{ "500 Hz physics, 4 kHz controller", 500.0, 8 },
		{ "1 kHz physics, 4 kHz controller", 1000.0, 4 },
		{ "2 kHz physics, 4 kHz controller", 2000.0, 2 },
	};

	const std::vector<double> ref_step = run(params, reference, Scenario::StickStep, throttle);
	const std::vector<double> ref_push = run(params, reference, Scenario::Disturbance, throttle);
	const double ref_margin = gain_margin(params, reference, throttle);
	const double target = apply_rates(params.fc.rates_type, kStickTarget, params.fc.rc_rate[0], params.fc.rate[0], params.fc.expo[0]);

	std::printf("Preset: %s. Hover throttle %.1f%%. Commanded roll rate %.0f deg/s.\n\n", params.name.c_str(), throttle * 100.0, target);
	std::printf("| Rate | Stick step: RMS / max difference from 8 kHz (deg/s) | Time to 50%% (ms) | Overshoot | Disturbance: peak (deg/s) | Disturbance: RMS difference (deg/s) | Gain margin (x stock P and D) | CPU (%% of one core) |\n");
	std::printf("|---|---|---|---|---|---|---|---|\n");

	const auto row = [&](const Config &config, const std::vector<double> &step, const std::vector<double> &push, double margin) {
		const double peak = step.empty() ? 0.0 : *std::max_element(step.begin(), step.end());
		const double push_peak = push.empty() ? 0.0 : *std::max_element(push.begin(), push.end());
		std::printf("| %s | %.2f / %.2f | %.1f | %.1f%% | %.1f | %.2f | %.2f | %.2f |\n",
				config.label.c_str(), rms_difference(step, ref_step), max_difference(step, ref_step),
				time_to(step, 0.5 * target) * 1000.0, (peak / target - 1.0) * 100.0,
				push_peak, rms_difference(push, ref_push), margin, cpu_share(params, config, throttle) * 100.0);
	};

	const char *colours[] = { "#d62728", "#ff7f0e", "#2ca02c", "#1f77b4", "#9467bd" };
	std::vector<Series> step_series, push_series;
	for (size_t i = 0; i < configs.size(); ++i) {
		const std::vector<double> step = run(params, configs[i], Scenario::StickStep, throttle);
		const std::vector<double> push = run(params, configs[i], Scenario::Disturbance, throttle);
		row(configs[i], step, push, gain_margin(params, configs[i], throttle));
		if (configs[i].fc_steps == 1) {
			step_series.push_back({ configs[i].label, step, colours[i % 5], false });
			push_series.push_back({ configs[i].label, push, colours[i % 5], false });
		}
	}
	row(reference, ref_step, ref_push, ref_margin);
	step_series.push_back({ "8 kHz (reference)", ref_step, "#000000", true });
	push_series.push_back({ "8 kHz (reference)", ref_push, "#000000", true });

	std::vector<double> stick;
	for (double t = 0.0; t <= kDuration; t += kSampleDt) {
		stick.push_back(stick_at(t) / kStickTarget * target);
	}
	step_series.push_back({ "stick (as a rate)", stick, "#999999", true });

	write_svg(out_dir + "/tick-rate-stick-step.svg", "Roll rate after a quick stick movement, stock tune",
			"roll rate (deg/s)", step_series, 0.19, 0.36, 0.0, 240.0, 40.0);
	write_svg(out_dir + "/tick-rate-disturbance.svg", "Roll rate after a 20 ms torque pulse, stock tune",
			"roll rate (deg/s)", push_series, 0.19, 0.36, -20.0, 60.0, 10.0);
	std::printf("\nPlots written to %s/\n", out_dir.c_str());
	return 0;
}
