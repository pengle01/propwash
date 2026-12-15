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

- Godot 4.6.3-stable (the standard version, not .NET)
- A C++ toolchain (MSVC on Windows; GCC or Clang on Linux), Python 3 and SCons
- Git
- A RadioMaster Pocket (or any USB gamepad) — keyboard works for testing
- Windows 10+ or a modern Linux distro

## Building

The first build compiles the Godot bindings and takes several minutes.

### Linux

```bash
git clone --recursive https://github.com/pengle01/propwash.git
cd propwash
scons platform=linux target=template_debug
godot --headless --path godot --import
godot --path godot
```

### Windows

**Not tried yet.** The code has only been built with GCC on Linux, and Microsoft's compiler
is stricter about some things, so the first build may stop on an error or two.

Install:

1. **Visual Studio 2022** (the free Community edition) with the "Desktop development with
   C++" workload.
2. **Python 3**, then SCons: `pip install scons`
3. **Git for Windows.**
4. **Godot 4.6.3-stable.** Put `godot.exe` on your PATH, or use its full path below.

Open "x64 Native Tools Command Prompt for VS 2022" from the Start menu, then:

```bat
git clone --recursive https://github.com/pengle01/propwash.git
cd propwash
scons platform=windows target=template_debug
godot --headless --path godot --import
godot --path godot
```

The build should produce `godot\bin\propwash.windows.template_debug.x86_64.dll`.

Windows may report the radio's axes in a different order than Linux does, so run the
controller setup (**F1**) again there.

### Both systems

If you cloned without `--recursive`, fetch the bindings before building:

```bash
git submodule update --init --recursive
```

Tests (the first needs no Godot; the others run headless):

```bash
scons tests
godot --headless --path godot -s res://tests/test_input.gd
godot --headless --path godot -s res://tests/test_course.gd
godot --headless --path godot -s res://tests/test_latency.gd
godot --headless --path godot -s res://tests/test_audio.gd
```

To make a build to hand out, see [Packaging](#packaging).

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
start gate and shows splits against your best lap. **N** builds a new random map and **H**
shows the key list and debug figures.

**Bumps and crashes:** the drone bounces off what it touches: gate frames, hoops, trees,
buildings, walls, the ceiling, boxes. A light touch knocks it and it can fly on; where it was
touched decides which way it tips and spins. A hit harder than the drone's crash speed (6 m/s
into the surface for the whoop, 4 m/s for the 5-inch with its open props), or ending up on
its side or back, ends the flight: press **R**, or switch arm off and on, to restart. The
floor behaves the same way: a firm landing bounces, a landing with sideways speed slides
and can tip the drone over, and dropping it from too high is a crash.

**Ceilings and walls:** close under a ceiling the rotors pull harder, so the drone is sucked
up against it and stays there until you cut the throttle; beside a wall it is drawn gently
towards the wall. Hovering just over a box or a roof gives the same cushion as the ground.
The strengths are estimates; they are in the Aero tab of the tuning panel.

**Graphics quality:** **F4** steps through low, medium and high. Low is the fastest and is
the one to use on a slow computer; high adds bloom, soft contact shading and smoother
edges. The choice is remembered.

**Drift (imperfections):** a real drone does not lift off straight up, and neither does
this one. Each flight gets a small level error (Angle and Horizon lean a degree or so one
way), a gyro offset and noise, motors that are not quite equal, weight slightly off-centre,
gusts outdoors, and near the ground its own downwash coming back at it. The direction is
different every flight, so you have to hold a little stick against it, as on the real thing.
The **Flaws** tab of the tuning panel (**F2**) has one slider for all of it (0 = a perfect
drone in still air) and a number for each part; a seed other than 0 gives the same drift
every flight. The sizes are estimates, not measurements of a particular drone.

**Indoor room:** in the map panel (**F3**) choose "Room 3 m x 3 m". It is a practice course
for a small drone: a 3 m by 3 m room, 2.5 m high, with 3 to 6 hoops of 50 to 60 cm diameter
standing on stacks of 30 cm boxes. The course is not a loop: it winds away from the pad,
back, and away again, with stacks of boxes between the lanes, and it ends with a landing.
Fly the hoops in order (the orange one is next); when the last is done the marked box turns
orange: set the drone down on it and the clock stops when it is sitting there. Walls, ceiling,
hoops and boxes are solid: the whoop bounces off them. Choose the tinywhoop first (**F2**):
the room is far too small for the 5-inch. The seed changes hoop sizes, heights and box stacks.

**Abandoned school:** choose "Abandoned school" in the map panel. A long classroom wing, a
gym hall and a courtyard inside an outer wall, with roof panels fallen in, lockers in the
corridor and desks left in the classrooms. The course goes indoors and out: from the
courtyard in at the main entrance, left along the corridor through a fire door, into the end
classroom and out of its window, round the back of the building, into the gym through a high
window and out of its big door, back to the start gate. Doorways and windows on the course
have a striped frame; the orange one is next. It suits both drones: openings are at least
1.6 m wide. The seed moves the clutter and the fallen roof panels; the buildings and the
course stay the same, so times compare. In free fly it is simply a place to explore.

**Menu and sound:** **Esc** opens the menu (it also closes any open panel). Motor, wind and
gate sounds are generated by the program; the volume is in the display panel (**F5**).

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

## Packaging

Packaged builds need Godot's export templates for the same version as the editor (in the
editor: Editor > Manage Export Templates) and a release build of the simulation library for
each system, built on that system.

**Linux** (tried, works): one script builds the library, exports the game and makes
`dist/propwash-linux-x86_64.tar.gz`, with the licence, the credits and a short how-to-run
note inside:

```bash
tools/package.sh
```

**Windows** (not tried yet), from the "x64 Native Tools Command Prompt for VS 2022":

```bat
scons platform=windows target=template_release
godot --headless --path godot --import
mkdir dist\windows
godot --headless --path godot --export-release "Windows" ../dist/windows/propwash.exe
```

Then ship the whole `dist\windows` folder together with `LICENSE` and `CREDITS.md`.
