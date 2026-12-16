extends Node
## Real-world <-> Godot world coordinates for the active terrain area; register it as an autoload (GeoRef).
## World origin = area centre (meta.json center_easting/center_northing),
## +X = east, -Z = north, Y = elevation in metres (1 unit = 1 m).
## The active area is the imported area in res://terrain/<area>/ (import_terrain.gd's <out>, which holds a copy
## of the bundle's meta.json). Game code picks it with load_area(name), e.g. a game with several areas loads
## the one its current level needs before building the world; a project with one area can instead set the
## project setting "terrain/active_area", loaded at startup.

const SETTING_ACTIVE_AREA: String = "terrain/active_area"

var area: String = ""
var meta: Dictionary = {}
var center_easting: float = 0.0
var center_northing: float = 0.0


func _ready() -> void:
	var active: String = str(ProjectSettings.get_setting(SETTING_ACTIVE_AREA, ""))
	if not active.is_empty():
		load_area(active)


## Makes `area_name` the active area: loads res://terrain/<area_name>/meta.json. Returns false (and logs, the
## previous area staying active) on failure.
func load_area(area_name: String) -> bool:
	var path: String = "res://terrain/%s/meta.json" % area_name
	var text: String = FileAccess.get_file_as_string(path)
	if text.is_empty():
		push_error("GeoRef: cannot read %s" % path)
		return false
	var parsed: Variant = JSON.parse_string(text)
	if not parsed is Dictionary:
		push_error("GeoRef: %s is not a JSON object" % path)
		return false
	meta = parsed as Dictionary
	area = area_name
	center_easting = float(meta["center_easting"])
	center_northing = float(meta["center_northing"])
	return true


func is_loaded() -> bool:
	return not area.is_empty()


## UTM (or whatever projected CRS meta.json uses) -> Godot world position.
func utm_to_world(easting: float, northing: float, elevation: float) -> Vector3:
	return Vector3(easting - center_easting, elevation, -(northing - center_northing))


## Godot world position -> {"easting", "northing", "elevation"} in the area's CRS.
func world_to_utm(world: Vector3) -> Dictionary:
	return {
		"easting": center_easting + world.x,
		"northing": center_northing - world.z,
		"elevation": world.y,
	}


## World-space XZ rectangle covered by the area's rasters (outer pixel edges).
func world_bounds() -> Rect2:
	var res: float = float(meta["resolution_m"])
	var size: Vector2 = Vector2(float(meta["width_px"]) * res, float(meta["height_px"]) * res)
	return Rect2(-size * 0.5, size)
