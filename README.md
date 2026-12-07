# kicad-pns

Standalone headless Push-and-Shove (PNS) PCB router, length/skew tuner, zone filler, track cleaner/optimizer, and in-process DRC engine built directly on KiCad 10.0.4.

## Overview

`kicad-pns` compiles only KiCad 10.0.4's core PCB data model, connectivity engine, 25 native DRC test providers, `ZONE_FILLER`, `TRACKS_CLEANER`, and `PNS::ROUTER` into a standalone headless executable (`kicad-pns`, 10 MB binary; 43 MB self-contained macOS arm64 `.tar.gz` including all bundled dylibs).

It requires no GUI, no X11/Xvfb, no OpenCASCADE, no ngspice, no SWIG, and no KiCad IPC socket. Any caller (TypeScript, Python, shell, etc.) can spawn `kicad-pns serve` and send JSON-lines over stdin/stdout while keeping the board and PNS spatial index hot in memory.

## Build (macOS arm64)

1. Shallow-clone KiCad 10.0.4:

```bash
git clone --depth 1 --branch 10.0.4 --single-branch \
  https://github.com/KiCad/kicad-source-mirror.git third_party/kicad
```

2. Create the isolated conda-forge toolchain environment (`.env`):

```bash
micromamba create -y -p .env -c conda-forge --override-channels \
  cxx-compiler cmake ninja pkg-config libboost-devel 'wxwidgets<3.3' \
  zlib zstd libcurl cairo pixman harfbuzz fontconfig freetype \
  glm libgit2 'libprotobuf<6' unixodbc python=3.12
```

3. Patch, configure, and compile `kicad-pns`:

```bash
./scripts/build.sh
```

## Relocatable Packaging (macOS arm64)

```bash
./scripts/package-mac.sh
```

Optional Developer ID signing:

```bash
CODESIGN_IDENTITY="Developer ID Application: Your Name (TEAMID)" ./scripts/package-mac.sh
```

`package-mac.sh` performs:
1. Recursive bundling of all non-system `.dylib` dependencies into `dist/kicad-pns-macos-arm64/lib/`
2. `install_name_tool` rewriting so every Mach-O uses only `@executable_path/../lib/...`, `@loader_path/...`, or macOS `/usr/lib` / `/System/Library`
3. Strict `otool -L` / `LC_RPATH` linkage audit (fails on any stray `/Users`, `/opt/homebrew`, `.env`, or `build/` path)
4. `codesign` + `codesign --verify --strict` on every `.dylib` and `bin/kicad-pns`
5. GPL-3.0 legal bundle (`legal/LICENSE.GPL-3.0.txt`, `legal/NOTICE.txt`, `legal/kicad-10.0.4-headless.patch`)
6. `dist/kicad-pns-macos-arm64.tar.gz` + `.sha256`
7. Isolated relocation test: extracts the archive into `/tmp`, runs `--version` and the entire 22-check test suite under `env -i PATH=/usr/bin:/bin`, and cross-checks output against official `kicad-cli pcb drc`.

## Usage

```bash
./build/kicad_pns/kicad-pns --version
./build/kicad_pns/kicad-pns serve
./build/kicad_pns/kicad-pns run commands.jsonl
```

### JSON-lines Protocol (`serve` / `run`)

Each line on stdin is one JSON object with `"cmd"` (and optional `"id"` echoed in the reply); each line on stdout is one JSON response with `"ok": true|false`.

#### Board lifecycle & inspection
- `ping` — liveness & KiCad version
- `load` — `board`, optional `project` (`.kicad_pro`), optional `rules` (`.kicad_dru`)
- `save` — optional `output` path
- `board_info` — `include_pads`, `include_tracks`, `include_ratsnest`, `include_footprints`, `include_zones`, `include_outline`, `include_rules`
- `measure_net` — `net` or `nets` (or all nets), optional `diff_pair: ["P", "N"]` for skew calculation
- `get_design_rules` / `set_design_rules` — inspect and live-update board and Default netclass clearance, track width, via size/drill, copper-edge clearance, hole clearance, diff pair width/gap

#### One-shot PNS routing, dragging & tuning
- `route_track` — `start: [x, y]`, `layer`, `points: [[x, y], [x2, y2, "B.Cu"]]`, `mode: "walkaround"|"shove"|"highlight"`, `diff_pair`, `width_mm`, `diff_pair_gap_mm`, `via_diameter_mm`, `via_drill_mm`, `corner_mode`, `free_angle`, `shove_vias`, `remove_loops`, `force_finish`, `atomic`
- `drag_track` — `start: [x, y]`, `target: [x, y]`, `layer`, `mode: "shove"|"walkaround"`, `drag_mode: "any"|"segment"|"corner"|"via"|"free_angle"`
- `tune_length` — `mode: "single"|"diff_pair"|"diff_pair_skew"`, `start: [x, y]`, `end: [x, y]`, `layer`, `target_length_mm` or `target_skew_mm`, `min_amplitude_mm`, `max_amplitude_mm`, `spacing_mm`, `step_mm`, `corner_radius_pct`, `single_sided`

#### Interactive step-by-step PNS session
- `start_route` — open an active PNS session
- `route_move` — move active cursor and inspect live `wip_segments` and `head_mm`
- `route_fix` — fix current leg (`force_finish` optional)
- `route_via` — place via and switch to `target_layer`
- `route_flip_posture` — flip 45-degree elbow posture
- `route_undo_segment` — unwind the last placed segment
- `route_finish` — auto-finish and commit the active route
- `route_cancel` — abort the active route

#### Cleanup, optimization, zones, locking & direct edits
- `cleanup_tracks` — native `TRACKS_CLEANER` (`clean_vias`, `remove_misconnected`, `merge_segments`, `delete_unconnected`, `delete_tracks_in_pads`, `delete_dangling_vias`, optional `nets`)
- `optimize_tracks` — native `PNS::OPTIMIZER` (`passes`, `smart_pads`, optional `nets`)
- `fill_zones` / `unfill_zones` — native `ZONE_FILLER` copper pour (optional `nets`)
- `lock_items` — lock/unlock tracks & vias by `nets`, `uuids`, or `all: true`
- `delete_net_tracks` — remove tracks & vias by `nets` or `all: true` (`include_locked` optional)
- `delete_items` — remove specific tracks/vias by `uuids` or near `point: [x, y]` + `radius_mm`
- `add_track` / `add_via` — direct geometric segment/via insertion

#### In-process DRC & snapshots
- `run_drc` — runs 25 native KiCad 10 DRC test providers in-process (`rules`, `report_all_track_errors`, `include_warnings`, `fill_zones`), returning structured `violations` and `unconnected_items`
- `checkpoint` / `rollback` / `release_checkpoint` — in-memory track/via snapshot & backtracking
- `quit` — exit cleanly

## Verification

```bash
python3 examples/full_test.py
```

## License

GNU General Public License v3.0 (GPL-3.0), matching KiCad.
