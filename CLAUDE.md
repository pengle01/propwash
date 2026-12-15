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
- **UI / glue / level assembly:** GDScript. **Build:** SCons.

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

# Other GDScript tests: course/room/timer/crash, latency estimate, generated sounds
godot --headless --path godot -s res://tests/test_course.gd   # also test_latency.gd, test_audio.gd

# Packaged Linux build into dist/ (needs Godot export templates; see README "Packaging")
tools/package.sh

# Run: open the Godot project in the editor, or
godot --path godot/
```

The extension builds into `godot/bin/` (see `godot/bin/propwash.gdextension` for the
per-platform library names).

## Layout

- `src/core/` — engine-free sim: maths, rigid body + integrators, motor, battery, mixer,
  force contributors (`aero.*`: drag, ground/ceiling/wall effect, prop wash), solid boxes
  and bouncing (`collision.*`), imperfections (`flaws.*`),
  `QuadSim`, flight controller (rates, filters, PID), `FlightSim` (controller + physics +
  sensor errors), fixed-step loop, preset loader. **No Godot includes here.**
- `src/` — the Godot bridge (`SimCore` node): owns the fixed-step loop and interpolation.
- `tests/` — unit tests for `src/core/` with a tiny built-in harness (no test dependency).
- `tools/` — engine-free experiments (tick-rate comparison). `docs/` — their write-ups.
- `godot/presets/*.json` — drone parameters and flight-controller tune (configurator
  number scales): 5-inch and tinywhoop. The game and the tests load the same files.
  `preset_library.gd` lists them plus saved profiles in `user://presets`.
- `godot/input/` — `StickMapper` (raw controller axes/buttons → calibrated channels, saved
  per device in `user://input.cfg`) and `MappingWizard` (move-the-stick detection).
- `godot/world/` — game logic around the flight, no physics: `CourseGenerator` (seeded
  gates), `RoomCourse` + `RoomBuilder` (3 m room: hoops, boxes, landing box), `SchoolPlan`
  + `SchoolBuilder` (abandoned school, indoors and out), `RaceTimer`,
  `Obstacles` (the map's solid boxes), `WorldBuilder` (sky, lighting, map nodes, quality levels;
  shaders in `world/shaders/`). All visuals and sounds are generated in code — no assets.
- `godot/audio/drone_audio.gd` — generated motor, wind and cue sounds.
- `godot/ui/` — controller setup (F1), live tuning (F2), map and game mode (F3), display
  and latency (F5), main menu (Esc), OSD, timing overlay (L, `LatencyMeter`).
  `godot/tests/` — GDScript tests.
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
- Imperfections: sensor errors enter in `FlightSim::step`, airframe and gusts in `QuadSim`.
- Contacts are resolved in `QuadSim::step` after the integrator (all touching spheres solved
  together); surface effects are force contributors that ray-cast the same boxes.

## Code style

- **C++:** modern C++17/20; small focused translation units; no exceptions across the
  GDExtension boundary; prefer plain data structs for sim state; keep engine types out of
  the core math where reasonable so the sim stays portable.
- **GDScript:** for UI/HUD/level glue only; no flight-model logic in GDScript.
- Use clear units and document them (SI throughout: metres, kg, seconds, radians).

## Constraints / non-goals (v1)

No GPS / position-hold / RTH. No multiplayer or networking. No web/browser build. No mobile.
No radio-link simulation — the transmitter is read as a USB joystick.

## Input

RadioMaster Pocket over USB in EdgeTX **USB Joystick (HID)** mode, read as a generic
controller, with mapping, calibration and deadband persisted; gamepad and keyboard fallback.

## Workflow for Claude Code

- Work **one milestone at a time** (M0–M8 in `SPEC.md`). For each: short plan + acceptance
  criteria → implement → tell me how to build/verify on **both** Windows and Linux → commit
  with a clear message.
- **Ask before** adding any heavy third-party dependency.
- Write/extend tests for the sim core as you go.
- Update this file when commands, architecture, or status change.

## Status

Everything below is verified **on Linux only. Windows has never been built or tested.**
M4–M8 are verified by tests and scripted flights; the owner has flown M1–M3 by hand, and
briefly tried bouncing and ceiling/wall suction and heard the sound (not extensively).

- **M0–M2 — scaffold, rigid body/motors/battery/mixer, Acro flight controller:** done. The
  5-inch motor constants are fitted to a vendor thrust-stand point; the rest are estimates.
  Not modelled: feedforward jitter reduction, dynamic notch / RPM filters, dynamic idle,
  throttle curve. Known gap: the loop tolerates ~12× stock P/D (no sensor/ESC delay).
- **M3 — input:** mapping, wizard, calibration, deadband, per-device persistence; flown
  with a real RadioMaster Pocket. Godot on Linux treats the Pocket as a gamepad (axes
  reordered, throttle a 0..1 trigger axis, channels 7–8 dropped) and an axis reads 0 until
  it first moves. An unconfigured controller opens the wizard automatically.
- **M4 — Angle & Horizon, tuning UI, presets:** Angle/Horizon use the sim's attitude (no
  estimator); yaw stays a body rate. Mode switch: Acro end / middle = Horizon / far end =
  Angle. Tuning panel (F2) edits the preset live via `SimCore.apply_preset_json`; profiles
  save to `user://presets`. The tinywhoop preset is **all estimates**.
- **M5 — aerodynamics:** rotor + body drag, ground effect (capped ×1.2), per-rotor prop
  wash, thrust falling with airspeed. All coefficients are **estimates**; top speed ≈ 180
  km/h (5-inch), 55 km/h (whoop). Steady wind exists in the core but has no UI.
- **M6 — maps and modes:** seeded gate course, lap/split/best timing (`user://times.cfg`),
  free fly or time trial, OSD. Graphics: all generated; three quality levels (F4).
- **Collisions and surface effects:** the map's boxes (`Obstacles`) are sent to the core
  (`SimCore.add_obstacle_box`); the craft is five spheres (rotor guards + centre) and
  bounces with impulses at the contact point (`collision.*`, presets' `collision` block).
  Game rule in `main.gd`: a hit above `crash_speed_m_s`, or lying flipped, ends the flight.
  Ceiling effect, wall pull and ground effect over box tops read the same boxes. **The
  ceiling and wall formulas and all sizes are estimates.** The flat ground is a surface in
  the same solver (bounce, sliding friction, tipping, lying on its side or back).
- **M7 — latency:** defaults v-sync off, 240 fps cap, two swapchain images. `main.gd` runs
  first in the frame and reads the sticks right before stepping the sim. The overlay's
  stick-to-screen figure is an **estimate** (v-sync wait and scan-out are modelled; radio,
  USB and monitor response are excluded). No hardware measurement yet.
- **Imperfections (drift):** presets' `imperfections` block, Flaws tab in F2: level error,
  gyro offset + noise, motor mismatch, off-centre weight, gusts (×0.15 in the room), own
  downwash near the ground. Each flight draws its direction from a random seed (`seed` ≠ 0
  fixes it); strength 0 is bit-identical to the perfect craft. **Sizes are estimates.**
- **Places** (`place` in `main.gd`, F3): field (loop of gates); room (3 m × 3 m × 2.5 m,
  3–6 hoops of 50–60 cm on 30 cm boxes: a winding course that ends by landing on a marked
  box, `RaceTimer.finish_by_landing`); abandoned school (fixed buildings, 8-gate course
  through doorways and windows; the seed moves clutter and fallen roof panels). A scripted
  autopilot flew the room on six layouts and one lap of the school.
- **M8 — polish (in progress):** done: generated audio, main menu, `CREDITS.md`, **packaged Linux build** (`tools/package.sh`; started, not
  flown). **Not done:** the Windows library and package (need a Windows machine), and no
  CC0 assets were sourced — everything is still generated.
- License: MIT.
