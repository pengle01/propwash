#!/usr/bin/env bash
# Builds the packaged Linux version into dist/ and makes a .tar.gz of it.
# Needs: scons, a C++ compiler, the Godot editor on PATH as `godot`, and
# Godot's export templates for the same version (Editor > Manage Export
# Templates). Run from anywhere: tools/package.sh
set -euo pipefail
cd "$(dirname "$0")/.."

name="propwash-linux-x86_64"
out="dist/$name"

scons platform=linux target=template_release
rm -rf "$out"
mkdir -p "$out"
godot --headless --path godot --import
godot --headless --path godot --export-release "Linux" "../$out/propwash.x86_64"
test -x "$out/propwash.x86_64" || { echo "export failed: no program was written" >&2; exit 1; }

install -m 644 LICENSE CREDITS.md "$out/"
cat > "$out/HOW_TO_RUN.txt" <<'TEXT'
Propwash - FPV drone simulator

1. Set the radio to USB Joystick (HID) mode and plug it in.
2. Run propwash.x86_64.
3. The first time, follow the controller setup that opens by itself.
4. Lower the throttle and flip the arm switch to fly.

Esc opens the menu. H shows all the keys. No radio? The keyboard works:
W/S throttle, A/D yaw, arrow keys pitch and roll, Space to arm.

Keep every file in this folder together.
TEXT
tar -C dist -czf "dist/$name.tar.gz" "$name"
echo "Packaged: dist/$name.tar.gz"
ls -la "$out"
