# Area bundle, format 1

The folder `lidar-terrain build` writes (`--out`, by default `terrain/source/<area>/`) and
`godot/import_terrain.gd` and `lidar-terrain horizon` read. `meta.json` holds `"format": 1`; both readers refuse a
bundle of another format. A change that breaks a reader bumps the number.

## Grid and world

- One grid for every raster: row 0 is the north edge, column 0 the west edge; a pixel covers one cell
  (`resolution_m` on a side). `width_px` and `height_px` are odd, so the centre pixel's centre is the area's
  centre.
- World (Godot): the area's centre at the origin, +X east, −Z north, Y the real elevation in metres;
  1 unit = 1 m. `world_x = easting − center_easting`, `world_z = −(northing − center_northing)`.
- The CRS is the LiDAR tiles' own (projected, metres).

## Files

| File | Contents |
|---|---|
| `meta.json` | The grid, CRS and summary (below) |
| `height.exr` | DTM: ground height (m), one float32 channel `R`, gaps filled |
| `dsm.exr` | Surface height: highest return per cell (noise classes 7 and 18 left out), gaps from the DTM |
| `chm.exr` | Canopy height: DSM − DTM, clamped to 0..80 m, cells over 70 m zeroed as noise |
| `trees.json` | Detected trees (below) |
| `trees.csv` | The same trees as CSV |
| `hillshade.png` | Hillshade of the DTM (for review) |
| `qa/*.png` | Review images: canopy with tree tops, crown outlines, three 200 m close-ups |
| `summary.md` | Counts and statistics |
| `_cache/` | Point accumulation, so re-runs with other tree settings skip reading the tiles |
| `horizon.bin`, `horizon_water.bin`, `horizon.json` | Written by `lidar-terrain horizon` (below) |
| `.gdignore` | Keeps Godot from importing the folder |

## meta.json

| Key | Meaning |
|---|---|
| `format` | `1` |
| `area` | Area name (`--name`) |
| `crs_wkt`, `crs_name`, `epsg`, `horizontal_epsg`, `vertical_crs` | The tiles' CRS |
| `resolution_m` | Cell size (m) |
| `width_px`, `height_px` | Grid size (odd) |
| `origin_easting`, `origin_northing` | North-west corner of the grid (outer edge of pixel 0,0) |
| `center_easting`, `center_northing` | The area's centre: the world origin |
| `min_elevation`, `max_elevation`, `mean_elevation` | Of the DTM (m) |
| `ground_classes` | LAS classes averaged into the DTM |
| `source_files` | The tiles read |
| `percent_filled` | Share of DTM cells gap-filled |
| `created` | UTC time of the run |
| `world` | The world axes, spelled out |

## trees.json

`{"area", "params" (the detection settings used), "count", "trees": [...]}`; each tree:

| Key | Meaning |
|---|---|
| `id` | 1..count, stable for the same input and settings |
| `type` | `conifer`, `broadleaf` or `structure` (a flat roof-like segment, not a tree) |
| `easting`, `northing` | Tree top (cell centre) |
| `world_x`, `world_z` | The same in world coordinates |
| `ground_z` | DTM height at the top (m) |
| `height_m` | Highest canopy height in its crown (m) |
| `crown_radius_m`, `crown_area_m2` | Its crown segment, as a circle of the same area |
| `multi_return_ratio`, `height_std_m` | Crown statistics used to tell structures from trees |

The import adds a `species` to each tree it places and writes the result into its own output folder; the
bundle's `trees.json` is never changed.

## Horizon files

`horizon.json`: `{area, azimuths, rings, radii (m), drops (m, earth curvature with refraction), grid_res,
sources, min_elevation, max_elevation}`. `horizon.bin` and `horizon_water.bin`: float32, rings × azimuths
(ring-major, azimuth 0 = north, clockwise): the elevation of each sample and its open-water fraction (0..1).
