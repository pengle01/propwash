# CLAUDE.md

Context for Claude Code working in this repo. The full design lives in `SPEC.md` — read it
before making changes. Keep this file current and under ~200 lines.

## What this is

Open-source FPV quadcopter simulator for **Windows + Linux desktop**, built to train a
school drone team. The fidelity benchmark is VelociDrone-level physics and low
input-to-photon latency, reached iteratively. V1's job is to get the architecture right so
fidelity becomes a tuning problem, not a rewrite.

Project name: **Propwash**.

## Tech stack

- **Engine:** Godot 4.x (MIT). Handles rendering, windowing, joystick/HID input, UI, scenes.
- **Simulation core:** C++ via a `godot-cpp` **GDExtension**. Contains the 6-DOF rigid-body
  integrator, motor model, quad-X mixer, flight-controller PID loop, and aerodynamic forces.
  **Do NOT use Godot's built-in rigid body / Jolt physics for the drone** — we integrate our
  own state.
- **UI / glue / level assembly:** GDScript.
- **Build:** SCons (the `godot-cpp` standard); CMake is acceptable. Finalize in M0.

## Build & run

Toolchain: **Godot 4.6.3-stable** editor; **godot-cpp pinned to `godot-4.5-stable`** tag
(`compatibility_minimum = 4.5` — forward-compatible with the 4.6 editor; bump the submodule
when godot-cpp 10.x goes stable). SCons 4.x, C++ via MSVC (Windows) / GCC or Clang (Linux).

```bash
# One-time: fetch godot-cpp (as a submodule)
git submodule update --init --recursive

# Linux (debug) — verified
scons platform=linux target=template_debug

# Windows (from a Developer Command Prompt, debug) — not yet machine-verified
scons platform=windows target=template_debug

# Sim-core unit tests (engine-free; builds and runs build/tests/propwash_tests)
scons tests

# Tick-rate experiment (prints tables, rewrites docs/img/tick-rate-*.svg)
scons experiment

# Controller-mapping tests (GDScript, headless; run --import once after cloning)
godot --headless --path godot --import
godot --headless --path godot -s res://tests/test_input.gd

# Course/lap-timer/crash tests and latency-estimate tests (GDScript, headless)
godot --headless --path godot -s res://tests/test_course.gd
godot --headless --path godot -s res://tests/test_latency.gd

# Run: open the Godot project in the editor, or
godot --path godot/
```

The extension builds into `godot/bin/` (see `godot/bin/propwash.gdextension` for the
per-platform library names).

## Layout

- `src/core/` — engine-free sim: maths, rigid body + integrators, motor, battery, mixer,
  force contributors (`aero.*`: drag, ground effect, prop wash), `QuadSim`, flight controller (rates, filters, PID), `FlightSim`
  (controller + physics), fixed-step loop, preset loader. **No Godot includes here.**
- `src/` — the Godot bridge (`SimCore` node): owns the fixed-step loop and interpolation.
- `tests/` — unit tests for `src/core/` with a tiny built-in harness (no test dependency).
- `tools/` — engine-free experiments (tick-rate comparison). `docs/` — their write-ups.
- `godot/presets/*.json` — drone parameters and flight-controller tune (configurator
  number scales): 5-inch and tinywhoop. The game and the tests load the same files.
  `preset_library.gd` lists them plus saved profiles in `user://presets`.
- `godot/input/` — `StickMapper` (raw controller axes/buttons → calibrated channels, saved
  per device in `user://input.cfg`) and `MappingWizard` (move-the-stick detection).
- `godot/world/` — game logic around the flight, no physics: `CourseGenerator` (seeded
  gates), `RaceTimer`, `Obstacles` (crash test), `WorldBuilder` (sky, lighting, map nodes, quality levels;
  shaders in `world/shaders/`). All visuals are generated in code — no art assets.
- `godot/ui/` — controller setup (F1), live tuning (F2), map and game mode (F3), display
  and latency (F5), OSD, timing overlay (L, `LatencyMeter`). `godot/tests/` — GDScript tests.
- `godot/display_settings.gd` — v-sync, fps cap, fullscreen, tick rate (`user://settings.cfg`).
- `godot/drone_model.gd` — generated drone model (from the preset's rotors; looks only).
- `godot/main.gd` — main scene glue: sticks, drone model, map, timer, crashes, HUD.

Axes everywhere (core and Godot): +X right, +Y up, −Z forward. Mixer demands and
controller axes: roll + = right, pitch + = nose up, yaw + = nose right. Stick input
(`RcInput`): + = stick right / forward / right, so pitch stick forward = nose down. Rotor
order follows Betaflight (1 rear right, 2 front right, 3 rear left, 4 front left).

## Architecture rules (do not violate without asking)

- **Decouple physics from rendering.** Fixed-step physics/FC loop with an accumulator;
  render frames interpolate between the two most recent physics states.
- **Parameterizable tick rate.** Physics/FC step is a setting (default 1 kHz, from
  `docs/tick-rate-experiment.md`; range ~250–2000 Hz). FC loop rate may be an integer
  multiple of the physics rate (`steps_per_physics_step`, default 1) — keep explicit.
- **Betaflight is GPL-3.0; this repo is MIT.** Implement flight-controller behaviour from
  documented formulas and defaults only. Never copy, translate or port Betaflight source.
- **Drone parameters are DATA** (resource/JSON the tuning UI edits), never hardcoded.
- **Aerodynamics = pluggable force/torque contributors** (drag, ground effect, prop wash...),
  so new effects drop in without touching the integrator.
- **Sim core must be unit-testable without the renderer.** Integrator, mixer, and PID have
  tests.
- **Latency:** sample controller input as late as possible before each step; keep the
  present path lean; v-sync / fps cap / tick rate are user-configurable settings.

## Flight model summary (see SPEC.md §5 for detail)

- 6-DOF rigid body (configurable mass + inertia tensor).
- Motors: voltage-driven DC model (duty·V_bus, KV, R, rotor inertia) → RPM; thrust ∝ RPM²;
  full motor torque reacts on the frame. Battery sag (OCV − I·R_pack) is modelled from M1.
- Quad-X mixer with saturation handling.
- Flight controller: gyro → per-axis rate PID (P, I with anti-windup hook, D with lowpass);
  gyro + D-term filters; Betaflight/Actual rate curves (RC rate, super rate, expo).
- Modes: Acro (rate), Angle (tilt error × strength → rate setpoint), Horizon (rate plus a
  levelling pull that fades with stick deflection and tilt). No GPS modes.
- Aerodynamics v1: linear + quadratic drag, thrust falling with airspeed, ground effect,
  per-rotor prop wash (uncorrelated thrust noise gated by descent rate; strength slider).

## Code style

- **C++:** modern C++17/20; small focused translation units; no exceptions across the
  GDExtension boundary; prefer plain data structs for sim state; keep engine types out of
  the core math where reasonable so the sim stays portable.
- **GDScript:** for UI/HUD/level glue only; no flight-model logic in GDScript.
- Use clear units and document them (SI throughout: metres, kg, seconds, radians).

## Constraints / non-goals (v1)

No GPS / position-hold / RTH. No multiplayer or networking. No web/browser build. No mobile.
No radio-link simulation — the transmitter is read as a USB joystick (EdgeTX USB Joystick /
HID mode).

## Input

RadioMaster Pocket over USB in EdgeTX **USB Joystick (HID)** mode, read as a generic
controller. Provide channel mapping + endpoint calibration + deadband, persisted. Support a
generic gamepad fallback and keyboard for testing before hardware is connected.

## Workflow for Claude Code

- Work **one milestone at a time** (M0–M8 in `SPEC.md`). For each: short plan + acceptance
  criteria → implement → tell me how to build/verify on **both** Windows and Linux → commit
  with a clear message.
- **Ask before** adding any heavy third-party dependency.
- Write/extend tests for the sim core as you go.
- Update this file when commands, architecture, or status change.

## Status

- **M0–M2 — scaffold, rigid body/motors/battery/mixer, Acro flight controller:** done and
  verified on Linux. The 5-inch motor constants are fitted to a vendor thrust-stand point;
  inertia, rotor inertia, current limit and battery values are estimates. Tick-rate
  experiment done (default 1 kHz). Not modelled: feedforward jitter reduction, dynamic
  notch / RPM filters, dynamic idle, throttle curve. Known gap: the loop tolerates ~12×
  stock P/D before oscillating, because sensor/ESC delays and noise are not modelled.
- **M3 — input:** controller mapping, wizard, calibration, deadband and per-device
  persistence. Verified on Linux, including a flight by the owner with a real RadioMaster
  Pocket. Windows untested. Godot quirks on Linux: the Pocket is treated as a gamepad, so
  axes arrive reordered (throttle as a 0..1 trigger axis, channels 7–8 dropped), and an
  axis reads 0 until it first moves — an unreported throttle is read as zero. A controller
  with no saved setup opens the wizard automatically.
- **M4 — Angle & Horizon + tuning UI + presets:** implemented and verified on Linux by
  tests (77 core tests) and a scripted flight; **not yet flown by hand**, Windows untested.
  Angle/Horizon use the sim's true attitude (no gyro/accelerometer estimator) and yaw stays
  a body rate. Mode switch positions: Acro end / middle = Horizon / far end = Angle (rerun
  the wizard once so a three-position switch is read). Tuning panel (F2) edits the preset
  live through `SimCore.apply_preset_json`; profiles save to `user://presets`. The tinywhoop
  preset is **all estimates** (no measured data) on the stock Betaflight tune.
- **M5 — aerodynamics:** implemented and verified on Linux by tests (90 core tests) and a
  scripted dive; **not yet flown by hand**, Windows untested. Contributors in
  `src/core/aero.*`: rotor drag (linear, scales with rotor speed) + body drag (quadratic,
  per axis), ground effect (per rotor, capped at ×1.2), prop wash (per-rotor mean loss +
  independent sum-of-sines noise, gated by descent / induced velocity). Thrust falls with
  airspeed through the disc (in the motor model). All coefficients are **estimates** in the
  presets' `aerodynamics` block; top speed comes out near 180 km/h (5-inch) and 55 km/h
  (whoop). Tuning panel has an Aero tab with the prop-wash and ground-effect sliders. The
  ground is still a flat plane; steady wind exists in the core but has no UI.
- **M6 — maps and modes:** implemented and verified on Linux by GDScript tests and a
  scripted autopilot that flew a full two-lap timed run in the real scene; **not yet flown
  by hand**, Windows untested. Seeded gate course (`CourseGenerator`), lap/split/best
  timing (`RaceTimer`, bests in `user://times.cfg` per course and drone), procedural map
  (`WorldBuilder`), free fly or time trial (map panel, F3), OSD. Touching a gate frame,
  tree or building is a **game-rule crash** (disarm + stop, restart with R or by cycling
  the arm switch) checked in GDScript (`Obstacles`); the flight model still only knows the
  flat ground, so there is no bounce or collision response.
- **Graphics pass (between M6 and M7):** generated sky with clouds, haze, textured ground,
  grass, trees, windowed buildings, striped gates, drone models with spinning props.
  Three quality levels (F4, saved); measured on this laptop's integrated graphics at 1080p:
  about 170 / 125 / 65 fps (was about 215 before). Windows untested.
- **M7 — latency hygiene:** implemented and verified on Linux by tests and a scripted
  run; Windows untested. Defaults: v-sync off, 240 fps cap, two swapchain images
  (`project.godot`). `main.gd` runs first in the frame and reads the sticks immediately
  before stepping the sim. The overlay's stick-to-screen figure is an **estimate**: frame,
  sim and render times are measured; v-sync wait and display scan-out are modelled; radio,
  USB polling and monitor response are not included. No hardware latency measurement yet.
- **Windows has never been built or tested** (applies to every milestone above).
- Next: **M8 — polish (audio, menus, CC0 assets, credits, packaged builds)**.
- License: MIT.
