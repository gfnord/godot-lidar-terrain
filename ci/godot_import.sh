#!/usr/bin/env bash
# End-to-end test of the Godot half: the synthetic LiDAR tile (python/tests/synthetic.py) -> `lidar-terrain build`
# -> a throwaway Godot project with this addon and Terrain3D -> godot/import_terrain.gd (default profile) ->
# ci/check_import.gd on the result. Any ERROR or WARNING line in Godot's output fails it.
#
#   GODOT=<godot 4.7 binary> TERRAIN3D=<an addons/terrain_3d folder> ci/godot_import.sh [<work dir>]
#
# Run from anywhere; the work dir (default: a new temporary one) is left in place for inspection.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
addon="$(dirname "$here")"
godot="${GODOT:-godot}"
terrain3d="${TERRAIN3D:?set TERRAIN3D to an addons/terrain_3d folder (Terrain3D 1.1)}"
work="${1:-$(mktemp -d)}"
proj="$work/project"
area="sample"

echo "work dir: $work"
mkdir -p "$proj/addons"

# The project: this addon (without its Python venv and CI files) and Terrain3D.
rsync -a --exclude python/.venv --exclude ci --exclude .github --exclude .git "$addon/" "$proj/addons/lidar_terrain/"
rsync -a "$terrain3d/" "$proj/addons/terrain_3d/"
cat > "$proj/project.godot" <<'EOF'
config_version=5

[application]

config/name="lidar-terrain CI"

[rendering]

renderer/rendering_method="gl_compatibility"
EOF
cp "$here/check_import.gd" "$proj/check_import.gd"
# Registered up front, as in any project that has opened once: a first --import that discovers the extension
# itself aborts on exit (Godot 4.7.2).
mkdir -p "$proj/.godot"
echo "res://addons/terrain_3d/terrain.gdextension" > "$proj/.godot/extension_list.cfg"

# The bundle, from the synthetic tile.
uv run --project "$addon/python" --locked python "$addon/python/tests/synthetic.py" "$work/tile.las"
uv run --project "$addon/python" --locked lidar-terrain build "$work/tile.las" --name "$area" \
	--out "$proj/terrain/source/$area"

# Fails on a non-zero exit or on any ERROR / WARNING line in the output.
run_godot() {
	local log="$work/$1.log"
	shift
	local status=0
	"$godot" --headless --path "$proj" "$@" > "$log" 2>&1 || status=$?
	cat "$log"
	if [ "$status" -ne 0 ]; then
		echo "FAIL: godot exited with $status ($log)"
		exit 1
	fi
	if grep -E "ERROR|WARNING" "$log" > /dev/null; then
		echo "FAIL: errors or warnings in $log"
		exit 1
	fi
}

run_godot import --import
run_godot import_terrain --script res://addons/lidar_terrain/godot/import_terrain.gd -- \
	"res://terrain/source/$area" "res://terrain/$area"
run_godot check --script res://check_import.gd -- "$area"
echo "PASS: godot import of the synthetic tile"
