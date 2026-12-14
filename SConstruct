#!/usr/bin/env python
"""Builds the Propwash GDExtension (libpropwash) into godot/bin/.

Usage:
  scons platform=linux target=template_debug
  scons platform=windows target=template_debug
  scons tests          # build and run the engine-free sim-core unit tests
  scons experiment     # run the tick-rate experiment (docs/tick-rate-experiment.md)

Delegates compiler/platform setup to godot-cpp's SConstruct, then adds our
sources. See https://docs.godotengine.org/en/stable/tutorials/scripting/gdextension/
"""
import os

env = SConscript("godot-cpp/SConstruct")

env.Append(CPPPATH=["src/"])
# src/core/ is the engine-free simulation; src/ is the Godot bridge.
sources = Glob("src/*.cpp") + Glob("src/core/*.cpp")

libname = "propwash{}{}".format(env["suffix"], env["SHLIBSUFFIX"])
library = env.SharedLibrary(target="godot/bin/{}".format(libname), source=sources)

Default(library)

# --- Sim-core unit tests: plain C++, no Godot, own object files. ---
test_env = Environment(ENV=os.environ)
if test_env["CC"] == "cl":
    test_env.Append(CXXFLAGS=["/std:c++17", "/EHsc", "/O2", "/W3"])
else:
    test_env.Append(CXXFLAGS=["-std=c++17", "-O2", "-Wall", "-Wextra"])
test_env.Append(CPPPATH=["src/", "tests/"])

test_objects = [
    test_env.Object(
        target="build/tests/" + os.path.splitext(os.path.basename(str(source)))[0],
        source=source,
    )
    for source in Glob("src/core/*.cpp") + Glob("tests/*.cpp")
]
test_program = test_env.Program(target="build/tests/propwash_tests", source=test_objects)
test_run = test_env.Command(
    "build/tests/ran",
    test_program,
    '"{}" godot/presets/five_inch.json'.format(test_program[0].abspath),
)
AlwaysBuild(test_run)
Alias("tests", test_run)

# --- Tick-rate experiment: prints tables, rewrites the plots in docs/img/. ---
tool_objects = [
    test_env.Object(
        target="build/tools/" + os.path.splitext(os.path.basename(str(source)))[0],
        source=source,
    )
    for source in Glob("src/core/*.cpp") + ["tools/tick_rate_experiment.cpp"]
]
experiment_program = test_env.Program(target="build/tools/tick_rate_experiment", source=tool_objects)
experiment_run = test_env.Command(
    "build/tools/ran",
    experiment_program,
    '"{}" godot/presets/five_inch.json docs/img'.format(experiment_program[0].abspath),
)
AlwaysBuild(experiment_run)
Alias("experiment", experiment_run)
