# Porting a circuit from an F1 25 mod

Qiddiya Speed Park in LibreCorsa comes from an F1 25 track mod (circuit by Maxim555, scenery by Zhenix, hosted with permission). F1 25 track mods ship as `.erp` archives. `scripts/tracks/extract_erp_track.py` unpacks an `.erp` archive into a raw `.glb` and settings `.json`, which `scripts/tracks/build_blender_track.py` builds into a playable circuit using the standard pipeline ([Porting circuits](PORTING-TRACKS.md)).

The extractor includes built-in defaults for Qiddiya (`--track qiddiya`) and neutral defaults for other tracks; porting another F1 25 mod can be configured via a `--profile` JSON file without editing the script.

## Personal use only

> Any circuit extracted with this tool is strictly for personal, local use on your own machine. Do not commit it to a repository or fork, upload it to a file host, or serve it publicly.

- Permission from Maxim555 and Zhenix covers only the official Qiddiya files hosted by LibreCorsa; it does not extend to third-party copies.
- Only extract mods that are their authors' original work, and only with their permission. Because `.erp` archives can also bundle base-game assets, the extractor reads only the mod's own `tracks/<id>/` directory and prefixed materials; preserve that boundary.
- All [circuit licensing rules](PORTING-TRACKS.md#licences) apply here.

## Prerequisites

- Everything listed in [Porting circuits](PORTING-TRACKS.md): **Node.js** with `npm install` completed (for mesh simplification and GLB compression) and **[uv](https://docs.astral.sh/uv/)**.
- **Python 3.14** (fetched automatically by `uv`), whose standard library handles the archive's `zstd` compression.
- The mod's `.erp` archive.

## What the extractor reads

- **Track and pit splines:** Reads `ai/<id>_ai_track.trackspacespline`, converting the main path into `Track_Centreline` and `Track_Start` and the pit path into `Track_PitLane`.
- **Geometry:** Extracts meshes bound to materials matching `--mat-prefix`, preserving world-space (`Y`-up) positions, normals, and UVs.
- **Textures:** Decodes diffuse maps only (`BC1`, `BC3`, `BC5`, or `BC7`), restricted to the mod's own folder.
- **Surface classification:** Maps textures to road, run-off, kerb, grass, gravel, and wall surfaces using the lookup tables at the top of the script. Dual-purpose wall/run-off meshes are split by face normal so tunnel ceilings are never treated as drivable ground.

The mod's own cameras and physics definitions are ignored; `build_blender_track.py` generates colliders, kerbs, track widths, and racing lines.

## Extracting the archive

```bash
uv run --python 3.14 --no-project --with-requirements scripts/tracks/requirements.txt --with texture2ddecoder \
  python -P scripts/tracks/extract_erp_track.py --erp path/to/<id>.erp \
  --track <id> --mat-prefix <prefix> \
  --out-glb /tmp/<id>_raw.glb --out-settings /tmp/<id>_raw.json
```

`--track` and `--mat-prefix` default to Qiddiya's values (`qiddiya` and `qdy_mat_`). Available options:

| Option | Default | Description |
| :-- | :-- | :-- |
| `--profile` | None | Optional JSON profile overriding surface tables, pit stems, spline keys, material prefix, and venue metadata |
| `--max-road-tex` | `1024` | Max texture dimension (px) for road, kerbs, and key driving surfaces |
| `--max-scenery-tex` | `512` | Max texture dimension (px) for scenery textures |
| `--foliage-dist` | `18` | Excludes palm/foliage meshes farther than this distance (m) from the track |
| `--scenery-max-dist` | `200` | Excludes small scenery props farther than this distance (m) from the track |
| `--tiny-scenery-min-tris` | `120` | Merges small, flat-coloured props under this triangle count into vertex colours |
| `--skip-fence02` | On | Drops one unusually dense Qiddiya fence mesh |
| `--simplify` | On | Simplifies scenery with UV and normal preservation while keeping road, kerbs, pit lane, and painted lines untouched |

The extractor outputs an uncompressed `.glb` and matching settings `.json`. If the circuit ID already exists in `public/tracks/index.json`, the script copies its `credit` block; update `index.json` first if needed.

## Building the circuit

Pass the extracted files to the Blender circuit builder:

```bash
uv run --python 3.14 --no-project --with-requirements scripts/tracks/requirements.txt \
  python -P scripts/tracks/build_blender_track.py <id> --glb /tmp/<id>_raw.glb --settings /tmp/<id>_raw.json
```

Register and verify the circuit as described in [Porting circuits](PORTING-TRACKS.md). To render menu preview images for the venue, run `npm run venue-heroes -- <id>`.

Every geometry and lighting issue in [Common issues and fixes](PORTING-TRACKS.md#common-issues-and-fixes) surfaced during the Qiddiya port; see the commented settings block near the bottom of `main()` in `extract_erp_track.py` for reference values.

## Adapting the extractor to another mod

Built-in Qiddiya-specific tables and venue metadata at the top of `scripts/tracks/extract_erp_track.py` are applied only when `--track qiddiya`. For any other `--track`, the extractor uses neutral defaults and accepts a `--profile path/to/profile.json` file to configure track-specific rules:

- **`mat_prefix`**: Default material prefix for track-owned meshes (overridden by `--mat-prefix` on the CLI; must be non-empty to preserve the mod-only archive filter).
- **`splines`** (`main`, `pit`): Spline names inside `ai/<id>_ai_track.trackspacespline` (defaults to `"maintrack"` and `"pit_1"`; set `"pit": null` or omit it if the mod has no pit spline).
- **`surfaces`** (`road`, `runoff`, `kerb`, `grass`, `gravel`, `wall_or_runoff`, `pit_lane`): Substrings matched against texture names. Ensure road textures span the entire lap and exclude run-off textures from `road` so track widths remain accurate. `pit_lane` identifies run-off textures split into `PitLane` near the pit spline.
- **`line_keys`**: Painted lines preserved as dedicated, unsimplified meshes with `depthOffset`.
- **`emissive_rules`**: List of `[substring, dayGain, nightGain]` entries for lit textures.
- **`tower_skin_keys`**: Translucent architectural facades baked solid with illuminated nighttime windows.
- **`grid_box_keys`**: Painted grid-box geometry used to align spawn positions.
- **`brand_replace_colors`**: List of `[substring, [r, g, b]]` entries replacing sponsor/third-party textures with flat colours. Inspect every extracted texture manually, as logos often use generic filenames.
- **`heavy_foliage_keys`, `heavy_fence_keys`, `micro_detail_scenery_keys`**: Marks dense scenery meshes to drop or thin out for mobile GPUs.
- **`settings`**: Venue metadata (`name`, `layout`, `country`, `city`, `baseAltitudeM`, `pitboxes`, `description`, `credit`) and `build_blender_track.py` builder flags.
