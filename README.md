# Propwash

An open-source **FPV drone simulator** for Windows and Linux, built to train a school drone
team. The aim is faithful acro flight feel — a full flight-controller PID loop and
Betaflight-style rates — with low, configurable input latency. It's a free, hackable
alternative to commercial sims for clubs and classrooms.

**Status:** 🚧 Early development. The architecture and physics core come first; polish and
fidelity tuning follow.

## Why

Commercial FPV sims cost money per seat, which adds up for a school drone team. This project
gives students a free, open tool to build stick time and learn tuning — and gives anyone the
ability to read, modify, and extend the flight model.

## Planned features (v1)

- 6-DOF quad physics with a real flight-controller PID loop (P/I/D + gyro & D-term filters).
- **Acro, Angle, and Horizon** flight modes (no GPS).
- Betaflight / Actual **rate curves** (RC rate, super rate, expo).
- Two drone classes to start: **5-inch** and **tinywhoop**, defined as editable data.
- Extensible aerodynamics: drag, ground effect, prop wash (more as pluggable effects).
- **RadioMaster Pocket** support via EdgeTX USB Joystick mode (plus gamepad/keyboard fallback).
- **Free-fly** and **time-trial** modes on **procedurally generated** maps and gate courses.
- Full **live tuning UI** (rates, PIDs, filters, drone params) with save/load profiles.
- Configurable physics tick rate, v-sync, and fps cap for a lean, low-latency path.

## Tech stack

- **[Godot 4.x](https://godotengine.org/)** — rendering, input, UI, scenes (MIT-licensed).
- **C++** simulation core via a `godot-cpp` GDExtension (custom integrator, motor model,
  mixer, flight controller, aerodynamics).
- **GDScript** for UI and level glue.

## Requirements

- Godot 4.x
- A C++ toolchain (MSVC on Windows; GCC/Clang on Linux) and SCons (or CMake)
- A RadioMaster Pocket (or any USB gamepad) — keyboard works for testing
- Windows 10+ or a modern Linux distro

## Building

> Commands are finalized in milestone M0; see `CLAUDE.md`.

```bash
git clone <repo-url>
cd propwash
git submodule update --init --recursive

# Linux (debug)
scons platform=linux target=template_debug

# Windows (Developer Command Prompt, debug)
scons platform=windows target=template_debug

# Unit tests for the simulation core (no Godot needed)
scons tests
```

Then open the Godot project in the editor to run.

## Controls (RadioMaster Pocket)

1. On the Pocket (EdgeTX), enable **USB Joystick / Game Controller** mode and plug in via USB.
2. In the sim, press **F1** and choose **Run setup**. It asks you to move each stick and
   switch in turn, which **maps the channels** (throttle, roll, pitch, yaw, arm, mode) and
   **calibrates** the stick ends and centres.
3. Arm and fly. The mapping is saved per controller and reloaded next time.

No radio? A gamepad works with a default Mode 2 layout (A arms), and the keyboard works
for testing: Space arms, W/S throttle, A/D yaw, arrow keys pitch and roll.

**Flight modes:** Acro, Angle (self-levelling) and Horizon. Press **M** to cycle, or use the
radio's mode switch (Acro at one end, Horizon in the middle, Angle at the other end).

**Tuning and presets:** press **F2** to change rates, PID gains, filters, mode settings and
the drone's physical parameters while flying, switch between the 5-inch and tinywhoop
presets, and save your own profiles.

**Maps and time trials:** press **F3** to choose free fly or a time trial and to set the
map seed, the number of gates and the number of laps. The same seed always builds the same
course, so times can be compared. Fly through the orange gate next; the clock starts at the
start gate and shows splits against your best lap. Touching a gate frame, tree or building
is a crash: press **R**, or switch arm off and on, to restart. **N** builds a new random map
and **H** shows the key list and debug figures.

**Graphics quality:** **F4** steps through low, medium and high. Low is the fastest and is
the one to use on a slow computer; high adds bloom, soft contact shading and smoother
edges. The choice is remembered.

**Display and latency:** **F5** opens the display settings: windowed or fullscreen, v-sync,
frame-rate cap, physics rate and graphics quality. They apply at once and are remembered.
**L** shows a timing overlay with the physics rate, the frame rate and an estimate of the
delay from stick to screen, split into its parts, so you can see what a setting costs. The
figure is an estimate for comparing settings: the radio, USB and the monitor's own response
are not in it. For the least delay use v-sync off, no cap or a high one, fullscreen, and the
lowest graphics quality that still looks fine. Shortcuts: **V** v-sync, **F** frame-rate
cap, **T** physics rate, **F11** fullscreen.

**Aerodynamics:** drag, ground effect and prop wash are modelled. Prop wash is the wobble
you get when throttling up while sinking through your own wake; its strength is a slider on
the **Aero** tab of the tuning panel (0 switches it off).

## Roadmap

Built in verifiable milestones (full detail in `SPEC.md`):

- **M0** — Repo + Godot/C++ scaffold building on Windows + Linux
- **M1** — Rigid body, motors, mixer (direct throttle)
- **M2** — Flight controller + Acro mode
- **M3** — RadioMaster Pocket input + mapping/calibration
- **M4** — Angle/Horizon modes + tuning UI + drone presets
- **M5** — Aerodynamics (drag, ground effect, prop wash) + configurable tick rate
- **M6** — Procedural maps, gate courses, time-trial timing + HUD
- **M7** — Latency hygiene + timing overlay
- **M8** — Audio, menus, real assets, packaged builds

## Contributing

Contributions are welcome — especially from drone-team students. Open an issue to discuss a
change before a large PR. See `SPEC.md` for the design and `CLAUDE.md` for build and
architecture rules.

## Assets & credits

3D models and textures are sourced from permissively licensed (CC0 preferred) libraries;
sources and licenses are listed in `ASSETS.md`.

## License

[MIT](LICENSE) © 2026 pengle01
