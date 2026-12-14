#pragma once

// Fixed-step accumulator ("fix your timestep"). The render frame time is fed
// in; whole physics steps come out, and `alpha()` says how far the render time
// sits between the last two physics states.

namespace propwash {

class FixedStepLoop {
public:
	void set_rate_hz(double hz) {
		if (hz > 0.0) {
			dt_ = 1.0 / hz;
		}
	}
	double rate_hz() const { return 1.0 / dt_; }
	double dt() const { return dt_; }

	// A long frame (breakpoint, window drag) is cut to this, so the sim slows
	// down instead of spiralling into ever more catch-up steps.
	double max_frame_time_s = 0.25;

	// Calls `step(dt)` once per whole step that fits. Returns the step count.
	template <typename StepFn>
	int advance(double frame_time_s, StepFn &&step) {
		if (frame_time_s < 0.0) {
			frame_time_s = 0.0;
		}
		if (frame_time_s > max_frame_time_s) {
			frame_time_s = max_frame_time_s;
		}
		accumulator_ += frame_time_s;
		int steps = 0;
		while (accumulator_ >= dt_) {
			step(dt_);
			accumulator_ -= dt_;
			++steps;
		}
		return steps;
	}

	// Blend factor in [0, 1) between the previous and the current physics state.
	double alpha() const { return accumulator_ / dt_; }

	void reset() { accumulator_ = 0.0; }

private:
	double dt_ = 1.0 / 1000.0; // default rate: see docs/tick-rate-experiment.md
	double accumulator_ = 0.0;
};

} // namespace propwash
