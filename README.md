# kicad-pns

Standalone headless Push-and-Shove (PNS) PCB repair, routing, tuning, optimization, zone-fill, rendering, and DRC workbench built directly on KiCad 10.0.4, paired with an agent-first MCP server (`kicad-pns-mcp`) and 3 on-demand repair skills.

## Overview

`kicad-pns` compiles KiCad 10.0.4's core PCB data model, connectivity engine, 25 native DRC test providers, `ZONE_FILLER`, `TRACKS_CLEANER`, `PNS::OPTIMIZER`, and `PNS::ROUTER` into a standalone headless executable (`kicad-pns`, ~11 MB binary; ~43 MB self-contained macOS arm64 `.tar.gz` including all bundled dylibs and built-in Cairo PNG rendering).

It requires no GUI, no X11/Xvfb, no OpenCASCADE, no ngspice, no SWIG, and no KiCad IPC socket.

### Agent-Repair Architecture

1. **Headless C++ Engine (`src/`, `kicad-pns serve`)**
   - Persistent JSON-lines protocol keeping the board and PNS spatial index hot in memory.
   - **Short semantic handles** (`OPEN_i`, `DRC_i`, `S_i`, `V_i`, `"U3.12"`) and copper-island endpoint recognition (connects existing partial copper as well as bare pads).
   - **Local 2.5D multi-layer A\* + weighted min-cut bottleneck analyzer** (`src/pns_pathfinder.cpp`): returns obstacle-free waypoints when a channel exists, or the minimal set of 1–3 blocking unlocked nets/tracks (`S_i`/`V_i`) and crossing coordinates when trapped.
   - **KiCad-native legal via landing-spot scanner** (`find_via_spots`) using `PNS::NODE::CheckColliding`.
   - **Atomic `swap_route` & `guard_regression`**: checkpoints before edits, displaces specified blocking nets/items, routes & protects the target, re-routes every displaced net, checks connectivity & DRC deltas, and automatically rolls back with actionable blocker diagnostics on any regression.
   - **Built-in zoomed Cairo PNG renderer** (`src/pns_render.cpp`): reuses `libcairo` already linked into `kicad-pns` (zero extra dependencies) to draw zoomed focus views with dimmed background copper, yellow target net, magenta blockers with short handle labels, green via spots, DRC crosshairs, and millimeter rulers on all 4 edges.
2. **MCP Server (`mcp/`, `kicad-pns-mcp`)**
   - Exposes **7 consolidated tools** (`pcb_pns_*` namespace) with MCP tool annotations, `response_format: "concise" | "detailed"`, explicit `_mm` units, pagination/truncation steering hints, native `image/png` content blocks, MCP Elicitation for destructive/in-place overwrite/locked-item actions, and MCP Tasks support (`taskSupport: "optional"`) on `pcb_pns_polish`:
     - `pcb_pns_open` — `load`, `save`, `checkpoint`, `rollback`, `release_checkpoint`, `list_checkpoints`
     - `pcb_pns_triage` — prioritized opens (`OPEN_i`), grouped DRC violations (`DRC_i`), polish hints
     - `pcb_pns_inspect` — inspect `OPEN_i`, `DRC_i`, `net`, or `bbox_mm` with min-cut blockers, via spots, and optional zoomed PNG
     - `pcb_pns_route` — single net, coupled diff pair, or atomic swap-route (`displace_nets` / `displace_items` / `displace_bbox_mm`) with `guard_regression`
     - `pcb_pns_edit` — `drag`, `move_via`, `ripup`, `lock`, `unlock` by short handles, nets, or `bbox_mm`
     - `pcb_pns_tune` — native KiCad meander tuning (`single`, `diff_pair`, `diff_pair_skew`) by handle or coordinates
     - `pcb_pns_polish` — consolidated `optimize_tracks` → `cleanup_tracks` → `fill_zones` → full in-process KiCad 10 DRC
3. **3 On-Demand Skills (`skills/`, exposed over MCP Resources `skill://kicad-pns/*/SKILL.md` and Prompts)**
   - `pcb-repair-opens` — escalating repair playbook for stubborn remaining opens
   - `pcb-fix-drc` — playbook for clearing post-routing DRC violations
   - `pcb-polish-highspeed` — diff-pair cleanup, skew/length meander tuning, locking, and final polish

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

3. Build the headless C++ engine:

```bash
./scripts/build.sh
```

4. Build the TypeScript MCP server:

```bash
cd mcp && npm install && npm run build
```

## Relocatable Packaging (macOS arm64)

```bash
./scripts/package-mac.sh
```

Optional Developer ID signing:

```bash
CODESIGN_IDENTITY="Developer ID Application: Your Name (TEAMID)" ./scripts/package-mac.sh
```

`package-mac.sh` bundles all non-system dylibs into `dist/kicad-pns-macos-arm64/lib/`, rewrites Mach-O load paths to `@executable_path/../lib/...`, runs a strict `otool -L` / `LC_RPATH` linkage audit (0 external non-system paths), codesigns and verifies every Mach-O file, includes GPL-3.0 legal files and upstream patch, builds `dist/kicad-pns-macos-arm64.tar.gz` + `.sha256`, and runs an isolated `env -i` test from `/tmp`.

## Running the MCP Server

```bash
KICAD_PNS_BIN=/path/to/kicad-pns node mcp/dist/index.js
```

Example MCP client configuration:

```json
{
  "mcpServers": {
    "kicad-pns": {
      "command": "node",
      "args": ["/path/to/kicad-pns/mcp/dist/index.js"],
      "env": {
        "KICAD_PNS_BIN": "/path/to/kicad-pns/dist/kicad-pns-macos-arm64/bin/kicad-pns"
      }
    }
  }
}
```

## Verification & Evaluations

```bash
# 22-check C++ engine verification (including official kicad-cli DRC)
python3 examples/full_test.py

# 11-check end-to-end MCP protocol, elicitation, tasks, PNG, min-cut, swap-route & tuning test
node eval/mcp_e2e_test.mjs

# 4-board real KiCad 10 production PCB post-autorouter repair benchmark (2 dev + 2 held-out)
node eval/real_boards_eval.mjs
```

## License

GNU General Public License v3.0 (GPL-3.0), matching KiCad.
