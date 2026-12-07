# kicad-pns

Standalone headless Push-and-Shove (PNS) PCB router executable built on KiCad 10.0.4's native `PNS::ROUTER` engine.

## Overview

`kicad-pns` compiles only KiCad 10.0.4's core PCB data model, connectivity engine, DRC rule engine, and `PNS::ROUTER` into a standalone headless CLI binary (`kicad-pns`, ~8.8 MB on macOS arm64). It requires no GUI, no X11/Xvfb, no OpenCASCADE, no ngspice, no SWIG, and no KiCad IPC socket.

Any caller (TypeScript, Python, shell, etc.) can launch `kicad-pns serve` and drive routing over stdin/stdout JSON-lines while keeping the board and PNS spatial index hot in memory.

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

The built binary is written to `build/kicad_pns/kicad-pns`.

## Usage

```bash
./build/kicad_pns/kicad-pns --version
./build/kicad_pns/kicad-pns serve
./build/kicad_pns/kicad-pns run commands.jsonl
```

### JSON-lines protocol (`serve` / `run`)

Send one JSON object per line on stdin; receive one JSON object per line on stdout:

- `{"cmd": "load", "board": "/path/to/board.kicad_pcb", "project": "...", "rules": "..."}`
  Loads the board plus sibling (or explicit) `.kicad_pro` and `.kicad_dru`.
- `{"cmd": "board_info", "include_pads": true, "include_tracks": true, "include_ratsnest": true}`
  Returns copper layers, nets, pads, tracks, vias, ratsnest edges, and `unrouted_count`.
- `{"cmd": "route_track", "start": [x, y], "layer": "F.Cu", "points": [[x1, y1], [x2, y2, "B.Cu"]], "mode": "walkaround|shove|highlight", "diff_pair": false, "width_mm": 0.25, "diff_pair_gap_mm": 0.2, "via_diameter_mm": 0.6, "via_drill_mm": 0.3}`
  Routes a single trace or coupled differential pair with walkaround, shove, and automatic via placement on layer changes.
- `{"cmd": "drag_track", "start": [x, y], "target": [x2, y2], "layer": "F.Cu", "mode": "shove", "drag_mode": "any|segment|corner|via"}`
  Drags an existing segment, corner, or via.
- `{"cmd": "checkpoint"}` / `{"cmd": "rollback", "checkpoint_id": 1}`
  Snapshots and restores board tracks/vias in memory.
- `{"cmd": "delete_net_tracks", "nets": ["SIG1"]}` (or `{"cmd": "delete_net_tracks", "all": true}`)
  Removes tracks and vias for the specified nets.
- `{"cmd": "save", "output": "/path/to/out.kicad_pcb"}`
  Writes the `.kicad_pcb` back to disk.
- `{"cmd": "quit"}`
  Exits cleanly.

## Verification

```bash
python3 examples/smoke_test.py
```

`smoke_test.py` tests walkaround, direct shove, via layer transition, coupled differential pair routing, track dragging, checkpoint/rollback, and validates the saved board with `/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli pcb drc`.

## License

GNU General Public License v3.0 (GPL-3.0), matching KiCad.
