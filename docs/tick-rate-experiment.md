# Tick-rate experiment (M2)

**Decision: the default physics and flight-controller rate is 1 kHz.** The setting stays
adjustable from 250 Hz to 2 kHz.

## Why this was needed

Betaflight's default gyro lowpass filters sit at 250–500 Hz. A 500 Hz loop can only
represent signals up to 250 Hz, so those filters cannot run as designed at the original
500 Hz default. The question was whether that changes how the quad flies.

## Method

`tools/tick_rate_experiment.cpp` (run with `scons experiment`) flies the 5-inch preset on
the stock Betaflight 4.5 tune at each rate and compares the roll rate against the same
flight at 8 kHz, the rate real flight controllers commonly run at.

- **Stick step:** from a hover, the roll stick moves to half deflection (185 deg/s) over
  50 ms.
- **Disturbance:** from a hover, a 0.15 N·m roll torque is applied for 20 ms.
- **Gain margin:** P and D on all axes are multiplied until the stick step no longer
  settles.
- **CPU:** wall-clock time for 5 s of flight, as a share of one core.

The lower rows run physics slower than the controller: the controller steps several times
on one gyro sample.

## Results

Measured on the development machine (Linux, GCC 13, `-O2`). CPU figures will differ
elsewhere; the rest is deterministic.

| Rate | Stick step: RMS / max difference from 8 kHz (deg/s) | Time to 50% (ms) | Overshoot | Disturbance: peak (deg/s) | Disturbance: RMS difference (deg/s) | Gain margin (× stock P and D) | CPU (% of one core) |
|---|---|---|---|---|---|---|---|
| 250 Hz | 4.25 / 21.78 | 38.5 | 4.2% | 46.7 | 1.91 | 7.40 | 0.02 |
| 500 Hz | 1.56 / 8.32 | 40.1 | 2.7% | 42.5 | 0.61 | 12.01 | 0.03 |
| 1 kHz | 0.53 / 2.97 | 40.9 | 2.7% | 40.9 | 0.19 | 14.41 | 0.06 |
| 2 kHz | 0.23 / 1.27 | 41.1 | 2.7% | 40.5 | 0.11 | 13.53 | 0.11 |
| 4 kHz | 0.08 / 0.42 | 41.3 | 2.7% | 40.4 | 0.08 | 13.04 | 0.21 |
| 500 Hz physics, 4 kHz controller | 1.43 / 8.10 | 40.1 | 2.4% | 39.8 | 0.24 | 32.66 | 0.09 |
| 1 kHz physics, 4 kHz controller | 0.61 / 3.46 | 40.8 | 2.6% | 39.9 | 0.12 | 18.42 | 0.11 |
| 2 kHz physics, 4 kHz controller | 0.24 / 1.41 | 41.1 | 2.6% | 40.2 | 0.06 | 14.52 | 0.14 |
| 8 kHz (reference) | 0.00 / 0.00 | 41.3 | 2.7% | 40.2 | 0.00 | 12.78 | 0.42 |

![Roll rate after a quick stick movement](img/tick-rate-stick-step.svg)

![Roll rate after a torque pulse](img/tick-rate-disturbance.svg)

## What the results show

- **The response converges as the rate rises.** Against 8 kHz, the largest difference
  during the stick step is 8.3 deg/s at 500 Hz (4.5% of the commanded rate), 3.0 deg/s at
  1 kHz (1.6%) and 1.3 deg/s at 2 kHz (0.7%).
- **250 Hz is visibly different:** more overshoot (4.2% against 2.7%), a 16% larger
  disturbance peak, and about half the gain margin. Keep it as a fallback for slow
  machines only.
- **Lower rates respond slightly early.** 500 Hz reaches half the commanded rate 1.2 ms
  before 8 kHz does, because filters clamped to half the loop rate delay the signal less.
- **CPU cost is not a constraint.** Even 8 kHz uses under half a percent of one core for
  the flight model as it stands. Aerodynamics and collisions (M5–M6) will add per-step
  cost.
- **Running the controller faster than the physics does not help.** With 500 Hz physics, a
  4 kHz controller is no closer to the reference than a 500 Hz one (max difference 8.1
  against 8.3 deg/s). The preset therefore keeps one controller step per physics step.

## Why 1 kHz

1 kHz is within 1.6% of the reference on the stick step, costs nothing measurable, and
halves the render interpolation lag (at most one physics step: 1 ms instead of 2 ms). 2 kHz
is closer still (0.7%) and remains available as a setting; 1 kHz leaves more headroom for
the per-step collision and aerodynamic work still to come. Revisit after M6 if that
headroom turns out not to be needed.

## Limits of this experiment

- **The reference is this simulator at 8 kHz, not a real quad.** The results show that the
  numbers converge, not that they match reality. Matching a real quad needs blackbox logs
  from the team's own craft.
- **The loop is too forgiving of high gains.** Stock P and D can be multiplied about 12
  times before the sim oscillates; a real quad tolerates far less. The sim has no gyro or
  ESC latency, no sensor noise and no frame flex, so hot tunes that would oscillate on a
  real quad will fly cleanly here. This matters for teaching tuning and should be
  addressed before the tuning UI (M4) is relied on.
- **One preset, one axis, one tune.** Only roll on the 5-inch preset was measured. A
  tinywhoop has much lower inertia and may be more sensitive to the rate.
- **Feedforward on an instant stick step** (a key press or a scripted jump, not a moving
  thumb) produces a large one-frame motor kick. The experiment uses a 50 ms stick movement
  for that reason.
