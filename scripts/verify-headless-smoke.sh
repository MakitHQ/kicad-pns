#!/usr/bin/env bash
set -euo pipefail

# Isolated env -i smoke test suite for a relocated kicad-headless bundle.
# Usage: verify-headless-smoke.sh <bundle_root_or_tar_xz> [sample_project_dir] [stdlibs_tar_xz]

if [ $# -lt 1 ]; then
    echo "Usage: $0 <bundle_root_or_tar_xz> [sample_project_dir] [stdlibs_tar_xz]" >&2
    exit 2
fi

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
TARGET="$1"
# The default sample is a small committed board that uses only KiCad standard
# symbols and footprints, so the netlist sync test resolves every footprint
# from the standard libraries archive.
SAMPLE_SRC="${2:-$ROOT_DIR/examples/smoke-board}"
STDLIBS_ARCHIVE="${3:-$ROOT_DIR/dist/kicad-stdlibs-10.0.4.tar.xz}"

VERIFY_DIR="$(mktemp -d /tmp/kicad-headless-verify.XXXXXX)"
trap 'rm -rf "$VERIFY_DIR"' EXIT

VERIFY_HOME="$VERIFY_DIR/home"
VERIFY_TMP="$VERIFY_DIR/tmp"
VERIFY_BOARD_DIR="$VERIFY_DIR/board"
VERIFY_OUT="$VERIFY_DIR/out"
mkdir -p "$VERIFY_HOME" "$VERIFY_TMP" "$VERIFY_BOARD_DIR" "$VERIFY_OUT"

if [ -f "$TARGET" ]; then
    echo "=== Extracting archive to $VERIFY_DIR/bundle ==="
    mkdir -p "$VERIFY_DIR/bundle"
    tar -xJf "$TARGET" --strip-components=1 -C "$VERIFY_DIR/bundle"
    BUNDLE_ROOT="$VERIFY_DIR/bundle"
else
    BUNDLE_ROOT="$(cd "$TARGET" && pwd)"
fi

CLI="$BUNDLE_ROOT/bin/kicad-cli"
PNS="$BUNDLE_ROOT/bin/kicad-pns"
KPY="$BUNDLE_ROOT/bin/kicad-python"

if [ ! -x "$CLI" ] || [ ! -x "$PNS" ]; then
    echo "ERROR: Expected executables not found in $BUNDLE_ROOT/bin/" >&2
    exit 1
fi

# Copy sample KiCad project (read-only copy into /tmp)
if [ ! -d "$SAMPLE_SRC" ]; then
    echo "ERROR: Sample board directory not found: $SAMPLE_SRC" >&2
    exit 1
fi
cp "$SAMPLE_SRC"/*.kicad_pcb "$VERIFY_BOARD_DIR/"
cp "$SAMPLE_SRC"/*.kicad_sch "$VERIFY_BOARD_DIR/"
cp "$SAMPLE_SRC"/*.kicad_pro "$VERIFY_BOARD_DIR/" 2>/dev/null || true

PCB_FILE="$(find "$VERIFY_BOARD_DIR" -maxdepth 1 -name '*.kicad_pcb' | head -1)"
SCH_FILE="$(find "$VERIFY_BOARD_DIR" -maxdepth 1 -name '*.kicad_sch' | head -1)"
echo "=== Smoke test workspace: $VERIFY_DIR ==="
echo "  Bundle: $BUNDLE_ROOT"
echo "  PCB:    $(basename "$PCB_FILE")"
echo "  SCH:    $(basename "$SCH_FILE")"

run_iso() {
    env -i \
        HOME="$VERIFY_HOME" \
        KICAD_CONFIG_HOME="$VERIFY_HOME/.config/kicad" \
        KICAD_CACHE_HOME="$VERIFY_HOME/.cache" \
        KICAD_DOCUMENTS_HOME="$VERIFY_HOME/Documents" \
        XDG_CONFIG_HOME="$VERIFY_HOME/.config" \
        XDG_CACHE_HOME="$VERIFY_HOME/.cache" \
        TMPDIR="$VERIFY_TMP" \
        PATH="/usr/bin:/bin" \
        "$@"
}

PASS_COUNT=0
FAIL_COUNT=0

check() {
    local name="$1"
    shift
    echo "--- [$name] ---"
    if ( set -euo pipefail; "$@" ); then
        echo "PASS: $name"
        PASS_COUNT=$((PASS_COUNT + 1))
    else
        echo "FAIL: $name"
        FAIL_COUNT=$((FAIL_COUNT + 1))
    fi
}

test_version() {
    local v1 v2
    v1="$(run_iso "$CLI" --version)"
    v2="$(run_iso "$CLI" version)"
    echo "  --version: $v1 | version: $v2"
    [[ "$v1" == *"10.0.4"* ]] && [[ "$v2" == *"10.0.4"* ]]
}

test_pcb_drc() {
    local out_json="$VERIFY_OUT/drc.json"
    local rc=0
    run_iso "$CLI" pcb drc --all-track-errors --schematic-parity --format json --severity-all --output "$out_json" --exit-code-violations "$PCB_FILE" || rc=$?
    echo "  drc exit=$rc"
    [ "$rc" -eq 0 ] || [ "$rc" -eq 5 ]
    /usr/bin/python3 -c "import json,sys; d=json.load(open(sys.argv[1])); assert 'violations' in d and 'unconnected_items' in d; print(f'  violations={len(d[\"violations\"])}, unconnected={len(d[\"unconnected_items\"])}')" "$out_json"
    # Also verify --refill-zones variant
    local out_refill="$VERIFY_OUT/drc_refill.json"
    run_iso "$CLI" pcb drc --refill-zones --all-track-errors --severity-error --format json --output "$out_refill" "$PCB_FILE"
    /usr/bin/python3 -c "import json,sys; d=json.load(open(sys.argv[1])); assert 'violations' in d" "$out_refill"
}

test_pcb_gerbers() {
    local gdir="$VERIFY_OUT/gerbers"
    mkdir -p "$gdir"
    run_iso "$CLI" pcb export gerbers \
        --output "$gdir/" \
        --layers F.Cu,B.Cu,F.SilkS,B.SilkS,F.Mask,B.Mask,F.Paste,B.Paste,Edge.Cuts \
        --subtract-soldermask --check-zones "$PCB_FILE"
    local cnt
    cnt="$(find "$gdir" -type f -size +0c | wc -l | tr -d ' ')"
    echo "  gerber files produced: $cnt"
    [ "$cnt" -ge 5 ]
}

test_pcb_drill() {
    local ddir="$VERIFY_OUT/drill"
    mkdir -p "$ddir"
    run_iso "$CLI" pcb export drill \
        --output "$ddir/" \
        --excellon-separate-th \
        --generate-report --report-path "$ddir/report.txt" \
        "$PCB_FILE"
    local drl_cnt
    drl_cnt="$(find "$ddir" -name '*.drl' -size +0c | wc -l | tr -d ' ')"
    echo "  drill files=$drl_cnt, report=$(wc -c < "$ddir/report.txt" | tr -d ' ') bytes"
    [ "$drl_cnt" -ge 1 ] && [ -s "$ddir/report.txt" ]
}

test_pcb_pos() {
    local pos_csv="$VERIFY_OUT/placement.csv"
    run_iso "$CLI" pcb export pos --output "$pos_csv" --format csv --units mm --side both "$PCB_FILE"
    local lines
    lines="$(wc -l < "$pos_csv" | tr -d ' ')"
    echo "  placement.csv lines=$lines"
    [ "$lines" -ge 2 ]
}

test_pcb_svg() {
    local top_svg="$VERIFY_OUT/top.svg"
    run_iso "$CLI" pcb export svg --output "$top_svg" --mode-single --page-size-mode 2 --exclude-drawing-sheet --layers F.Cu,Edge.Cuts,F.SilkS "$PCB_FILE"
    echo "  top.svg size=$(wc -c < "$top_svg" | tr -d ' ') bytes"
    grep -q "<svg" "$top_svg"
}

test_pcb_step() {
    local step_out="$VERIFY_OUT/assembly.step"
    run_iso "$CLI" pcb export step --output "$step_out" --force --include-tracks --include-pads --include-zones --include-inner-copper "$PCB_FILE"
    local sz
    sz="$(wc -c < "$step_out" | tr -d ' ')"
    echo "  assembly.step size=$sz bytes"
    head -n 5 "$step_out" | grep -q "ISO-10303-21;"
    [ "$sz" -gt 10240 ]
}

test_pcb_render() {
    local top_png="$VERIFY_OUT/top.png"
    run_iso "$CLI" pcb render --output "$top_png" --side top --quality basic "$PCB_FILE"
    local sz
    sz="$(wc -c < "$top_png" | tr -d ' ')"
    echo "  top.png size=$sz bytes"
    /usr/bin/python3 -c "import sys; b=open(sys.argv[1],'rb').read(8); assert b==b'\x89PNG\r\n\x1a\n', f'bad PNG magic: {b!r}'" "$top_png"
    [ "$sz" -gt 1024 ]
}

test_sch_erc() {
    local erc_json="$VERIFY_OUT/erc.json"
    local rc=0
    run_iso "$CLI" sch erc --format json --severity-all --output "$erc_json" --exit-code-violations "$SCH_FILE" || rc=$?
    echo "  erc exit=$rc"
    [ "$rc" -eq 0 ] || [ "$rc" -eq 5 ]
    /usr/bin/python3 -c "import json,sys; d=json.load(open(sys.argv[1])); assert 'sheets' in d; print(f'  sheets={len(d[\"sheets\"])}')" "$erc_json"
}

test_sch_netlist() {
    local net_out="$VERIFY_OUT/sch.net"
    run_iso "$CLI" sch export netlist --format kicadsexpr --output "$net_out" "$SCH_FILE"
    echo "  sch.net size=$(wc -c < "$net_out" | tr -d ' ') bytes"
    grep -q "(export" "$net_out" && grep -q "(nets" "$net_out"
}

test_sch_svg() {
    local sdir="$VERIFY_OUT/sch_svg"
    mkdir -p "$sdir"
    run_iso "$CLI" sch export svg --output "$sdir" "$SCH_FILE"
    local svg_file
    svg_file="$(find "$sdir" -name '*.svg' -size +0c | head -1)"
    echo "  sch svg=$(basename "${svg_file:-NONE}") ($(wc -c < "$svg_file" | tr -d ' ') bytes)"
    [ -n "$svg_file" ] && grep -q "<svg" "$svg_file"
}

test_sch_bom() {
    local bom_csv="$VERIFY_OUT/bom.csv"
    run_iso "$CLI" sch export bom --output "$bom_csv" --fields Reference,Value,Footprint,QUANTITY,DNP --labels Refs,Value,Footprint,Qty,DNP "$SCH_FILE"
    local lines
    lines="$(wc -l < "$bom_csv" | tr -d ' ')"
    echo "  bom.csv lines=$lines | header=$(head -n 1 "$bom_csv")"
    [ "$lines" -ge 2 ]
}

test_kicad_pns_serve() {
    local saved_pcb="$VERIFY_OUT/pns_saved.kicad_pcb"
    local pns_ver
    pns_ver="$(run_iso "$PNS" --version)"
    echo "  kicad-pns --version: $pns_ver"
    # Test JSON-lines serve: load -> run_drc -> triage -> save -> quit
    local resp
    resp="$(printf '{"cmd":"load","board":"%s"}\n{"cmd":"run_drc"}\n{"cmd":"triage"}\n{"cmd":"save","output":"%s"}\n{"cmd":"quit"}\n' "$PCB_FILE" "$saved_pcb" | run_iso "$PNS" serve)"
    echo "$resp" | /usr/bin/python3 -c "
import json, sys
lines = [json.loads(ln) for ln in sys.stdin if ln.strip()]
assert len(lines) >= 4, f'Expected >=4 responses, got {len(lines)}'
for i, obj in enumerate(lines[:4]):
    assert obj.get('ok') is True, f'Command {i} failed: {obj}'
print(f'  serve responses={len(lines)} all ok=True (drc={lines[1].get(\"violation_count\", lines[1].get(\"errors\", \"?\"))}, triage_keys={sorted(lines[2].keys())[:5]})')
"
    [ -s "$saved_pcb" ]

    # Also run full_test.py using our relocated kicad-cli (zero /Applications/KiCad!)
    if [ -f "$ROOT_DIR/examples/full_test.py" ]; then
        local pns_out="$VERIFY_OUT/pns_full_test"
        mkdir -p "$pns_out"
        env -i \
            HOME="$VERIFY_HOME" \
            KICAD_CONFIG_HOME="$VERIFY_HOME/.config/kicad" \
            KICAD_CACHE_HOME="$VERIFY_HOME/.cache" \
            KICAD_DOCUMENTS_HOME="$VERIFY_HOME/Documents" \
            TMPDIR="$VERIFY_TMP" \
            PATH="/usr/bin:/bin" \
            KICAD_PNS_BIN="$PNS" \
            KICAD_CLI="$CLI" \
            KICAD_PNS_OUT_DIR="$pns_out" \
            /usr/bin/python3 "$ROOT_DIR/examples/full_test.py"
    fi
}

test_kicad_python() {
    if [ ! -x "$KPY" ]; then
        echo "  SKIP: kicad-python not present in bundle"
        return 1
    fi
    # Verify host PYTHONHOME contamination is ignored, pcbnew loads cleanly, and
    # EVERY SWIG 4.5 container iterator (GetFootprints/GetTracks/Zones/GetDrawings/
    # GraphicalItems/Pads/SHAPE_COMPOUND.GetSubshapes) works without Python 2 .next() failures.
    env -i \
        HOME="$VERIFY_HOME" \
        PYTHONHOME="/nonexistent/host/python" \
        KICAD_CONFIG_HOME="$VERIFY_HOME/.config/kicad" \
        TMPDIR="$VERIFY_TMP" \
        PATH="/usr/bin:/bin" \
        "$KPY" -c "
import os, sys, pcbnew
b = pcbnew.LoadBoard(sys.argv[1])
fps = list(b.GetFootprints())
tracks = list(b.GetTracks())
zones = list(b.Zones())
drawings = list(b.GetDrawings())
fp_gfx = sum(len(list(fp.GraphicalItems())) for fp in fps)
fp_pads = sum(len(list(fp.Pads())) for fp in fps)
nets = list(b.GetNetInfo().NetsByNetcode().items())
subshapes = []
for fp in fps:
    sh = fp.GetEffectiveShape().Cast()
    if isinstance(sh, pcbnew.SHAPE_COMPOUND):
        subshapes = list(sh.GetSubshapes())
        if subshapes:
            break
easyeda = pcbnew.PCB_IO_MGR.EASYEDAPRO
print(f'  python={sys.version.split()[0]} fps={len(fps)} tracks={len(tracks)} zones={len(zones)} drawings={len(drawings)} fp_gfx={fp_gfx} pads={fp_pads} nets={len(nets)} subshapes={len(subshapes)} EASYEDAPRO={easyeda}')
assert len(fps) > 0 and len(tracks) > 0 and len(drawings) > 0 and fp_gfx > 0 and fp_pads > 0 and len(subshapes) > 0
" "$PCB_FILE" || return 1

    # Also verify script execution with sibling module import (no safe_path breakage)
    local pydir="$VERIFY_OUT/pyscript"
    mkdir -p "$pydir"
    printf 'MAGIC = 42\n' > "$pydir/sibling_mod.py"
    printf 'import sys, sibling_mod, pcbnew\nb = pcbnew.LoadBoard(sys.argv[1])\nassert sibling_mod.MAGIC == 42 and len(list(b.GetFootprints())) > 0 and len(list(b.GetDrawings())) > 0\nprint("  sibling import + pcbnew OK")\n' > "$pydir/run_check.py"
    run_iso "$KPY" "$pydir/run_check.py" "$PCB_FILE" || return 1

    # Exercise full real-world Makit audit_board.py script under env -i if present
    local makit_audit="${MAKIT_AUDIT_BOARD_SCRIPT:-$ROOT_DIR/../makit/resources/pcb-scripts/audit_board.py}"
    if [ -f "$makit_audit" ]; then
        local audit_out
        audit_out="$(run_iso "$KPY" "$makit_audit" "$PCB_FILE" '{"sections":["board","components","drills","routing","boardEdgeLint","planeIntegrity","powerDetour","inductorCoupling"]}')" || return 1
        echo "$audit_out" | /usr/bin/python3 -c "
import json, sys
marker = 'MAKIT_MEASURE '
lines = [ln for ln in sys.stdin if ln.startswith(marker)]
assert lines, 'Missing MAKIT_MEASURE output from audit_board.py'
data = json.loads(lines[-1][len(marker):])
assert data['board']['footprintCount'] > 0
assert 'components' in data and 'drills' in data and 'routing' in data
print(f'  audit_board.py full-sections OK (fps={data[\"board\"][\"footprintCount\"]}, copper_layers={data[\"board\"][\"copperLayerCount\"]})')
" || return 1
    fi
}

test_kicad_pns_place_footprints() {
    local work_pcb="$VERIFY_OUT/place_test.kicad_pcb"
    local poly_pcb="$VERIFY_OUT/place_poly.kicad_pcb"
    local placed_svg="$VERIFY_OUT/placed_top.svg"
    cp "$PCB_FILE" "$work_pcb"

    # Discover two real footprints from the sample board
    local refs_out
    refs_out="$(printf '{"cmd":"load","board":"%s"}\n{"cmd":"board_info","include_footprints":true,"include_pads":false,"include_tracks":false,"include_ratsnest":false}\n{"cmd":"quit"}\n' "$work_pcb" | run_iso "$PNS" serve)"

    local ref1 ref2
    read -r ref1 ref2 < <(echo "$refs_out" | /usr/bin/python3 -c "
import json, sys
lines = [json.loads(ln) for ln in sys.stdin if ln.strip()]
assert lines[0]['ok'] and lines[1]['ok']
fps = lines[1]['footprints']
assert len(fps) >= 2, f'Need >=2 footprints, got {len(fps)}'
print(fps[0]['ref'], fps[1]['ref'])
")

    local cmds
    cmds="$(/usr/bin/python3 -c "
import json, sys
pcb, poly_pcb, r1, r2 = sys.argv[1:5]
reqs = [
    {'cmd': 'load', 'board': pcb},
    {
        'cmd': 'place_footprints',
        'placements': [
            {
                'ref': r1,
                'x_mm': 20.5,
                'y_mm': 15.25,
                'rotation_deg': 90,
                'side': 'bottom',
                'ref_visible': True,
                'ref_offset_mm': [1.5, -2.0],
                'value_visible': False,
            },
            {
                'ref': r2,
                'x_mm': 35.0,
                'y_mm': 22.0,
                'rotation_deg': 180,
                'side': 'top',
                'ref_visible': False,
                'value_visible': True,
            },
            {
                'ref': 'NONEXISTENT_REF_999',
                'x_mm': 10.0,
                'y_mm': 10.0,
            },
        ],
        'board_outline': {
            'kind': 'rect',
            'min_x_mm': 0.0,
            'min_y_mm': 0.0,
            'max_x_mm': 60.0,
            'max_y_mm': 40.0,
            'corner_radius_mm': 2.5,
        },
    },
    {'cmd': 'board_info', 'include_footprints': True, 'include_outline': True, 'include_pads': False, 'include_tracks': False, 'include_ratsnest': False},
    {'cmd': 'save', 'output': pcb},
    {
        'cmd': 'place_footprints',
        'placements': [],
        'board_outline': {
            'kind': 'polygon',
            'points_mm': [[0.0, 0.0], [50.0, 0.0], [55.0, 10.0], [55.0, 35.0], [0.0, 35.0]],
        },
    },
    {'cmd': 'board_info', 'include_footprints': False, 'include_outline': True, 'include_pads': False, 'include_tracks': False, 'include_ratsnest': False},
    {'cmd': 'save', 'output': poly_pcb},
    {'cmd': 'quit'},
]
for r in reqs:
    print(json.dumps(r))
" "$work_pcb" "$poly_pcb" "$ref1" "$ref2")"

    local resp
    resp="$(printf '%s\n' "$cmds" | run_iso "$PNS" serve)"
    echo "$resp" | /usr/bin/python3 -c "
import json, sys
r1, r2 = sys.argv[1], sys.argv[2]
lines = [json.loads(ln) for ln in sys.stdin if ln.strip()]
assert len(lines) >= 7, f'Expected >=7 responses, got {len(lines)}'
for i, obj in enumerate(lines[:7]):
    assert obj.get('ok') is True, f'Command {i} failed: {obj}'

p1 = lines[1]
assert p1['moved'] == [r1, r2], f'Unexpected moved: {p1}'
assert p1['missing_refs'] == ['NONEXISTENT_REF_999'], f'Unexpected missing_refs: {p1}'
assert p1['outline_updated'] is True
assert p1['footprint_count'] >= 2

info1 = lines[2]
by_ref = {fp['ref']: fp for fp in info1['footprints']}
f1, f2 = by_ref[r1], by_ref[r2]
assert abs(f1['x_mm'] - 20.5) < 1e-3 and abs(f1['y_mm'] - 15.25) < 1e-3, f'Bad f1 pos: {f1}'
assert abs(f1['orientation_deg'] - 90.0) < 1e-3, f'Bad f1 orient: {f1}'
assert f1['layer'] == 'B.Cu', f'Bad f1 layer: {f1}'
assert abs(f2['x_mm'] - 35.0) < 1e-3 and abs(f2['y_mm'] - 22.0) < 1e-3, f'Bad f2 pos: {f2}'
assert abs(abs(f2['orientation_deg']) - 180.0) < 1e-3, f'Bad f2 orient: {f2}'
assert f2['layer'] == 'F.Cu', f'Bad f2 layer: {f2}'
bb1 = info1['board_bbox_mm']
assert abs(bb1['min_x'] - 0.0) < 0.1 and abs(bb1['max_x'] - 60.0) < 0.1 and abs(bb1['max_y'] - 40.0) < 0.1, f'Bad rect bbox: {bb1}'
assert len(info1.get('board_outline_mm', [])) >= 1, 'Expected closed rounded-rect outline'

p2 = lines[4]
assert p2['outline_updated'] is True
info2 = lines[5]
bb2 = info2['board_bbox_mm']
assert abs(bb2['min_x'] - 0.0) < 0.1 and abs(bb2['max_x'] - 55.0) < 0.1 and abs(bb2['max_y'] - 35.0) < 0.1, f'Bad poly bbox: {bb2}'
assert len(info2.get('board_outline_mm', [])) >= 1, 'Expected closed polygon outline'
print(f'  placed {r1}@(20.5,15.25,90,B.Cu) & {r2}@(35,22,180,F.Cu), rect+arc & polygon outlines OK')
" "$ref1" "$ref2"

    # Verify saved board renders cleanly via kicad-cli
    run_iso "$CLI" pcb export svg --output "$placed_svg" --mode-single --page-size-mode 2 --exclude-drawing-sheet --layers F.Cu,B.Cu,Edge.Cuts,F.SilkS,B.SilkS "$work_pcb"
    grep -q "<svg" "$placed_svg"
}

test_kicad_pns_sync_netlist() {
    if [ ! -f "$STDLIBS_ARCHIVE" ]; then
        echo "  ERROR: Standard libraries archive not found: $STDLIBS_ARCHIVE" >&2
        return 1
    fi

    local stdlibs_dir="$VERIFY_DIR/stdlibs"
    local sync_dir="$VERIFY_OUT/sync_project"
    mkdir -p "$stdlibs_dir" "$sync_dir"
    tar -xJf "$STDLIBS_ARCHIVE" --strip-components=1 -C "$stdlibs_dir"

    local sync_sch="$sync_dir/board.kicad_sch"
    local sync_pcb="$sync_dir/board.kicad_pcb"
    local sync_net="$sync_dir/board.net"
    local sync_drc="$sync_dir/drc.json"
    cp "$SCH_FILE" "$sync_sch"

    # 1. Export real KiCad S-expression netlist from schematic
    run_iso "$CLI" sch export netlist --format kicadsexpr --output "$sync_net" "$sync_sch"
    grep -q "Resistor_SMD:R_0603_1608Metric" "$sync_net"

    # 2. Create a brand-new empty KiCad 10 .kicad_pcb
    cat > "$sync_pcb" <<'EOF'
(kicad_pcb
	(version 20260206)
	(generator "kicad-pns-smoke")
	(generator_version "10.0")
	(general
		(thickness 1.6)
		(legacy_teardrops no)
	)
	(paper "A4")
	(layers
		(0 "F.Cu" signal)
		(2 "B.Cu" signal)
		(9 "F.Adhes" user "F.Adhesive")
		(11 "B.Adhes" user "B.Adhesive")
		(13 "F.Paste" user)
		(15 "B.Paste" user)
		(5 "F.SilkS" user "F.Silkscreen")
		(7 "B.SilkS" user "B.Silkscreen")
		(1 "F.Mask" user)
		(3 "B.Mask" user)
		(17 "Dwgs.User" user "User.Drawings")
		(19 "Cmts.User" user "User.Comments")
		(21 "Eco1.User" user "User.Eco1")
		(23 "Eco2.User" user "User.Eco2")
		(25 "Edge.Cuts" user)
		(27 "Margin" user)
		(31 "F.CrtYd" user "F.Courtyard")
		(29 "B.CrtYd" user "B.Courtyard")
		(35 "F.Fab" user)
		(33 "B.Fab" user)
	)
	(setup
		(pad_to_mask_clearance 0)
		(allow_soldermask_bridges_in_footprints no)
	)
	(net 0 "")
)
EOF

    # 3. Sync netlist onto empty board -> place_footprints -> save -> idempotent re-sync -> save
    local fp_table="$stdlibs_dir/template/fp-lib-table"
    local cmds1
    cmds1="$(/usr/bin/python3 -c "
import json, sys
pcb, net, tbl = sys.argv[1:4]
for r in [
    {'cmd': 'load', 'board': pcb},
    {'cmd': 'sync_netlist', 'netlist_path': net, 'fp_lib_table_path': tbl},
    {'cmd': 'board_info', 'include_footprints': True, 'include_pads': True, 'include_tracks': False, 'include_ratsnest': False},
    {'cmd': 'save', 'output': pcb},
    {'cmd': 'quit'},
]:
    print(json.dumps(r))
" "$sync_pcb" "$sync_net" "$fp_table")"

    local resp1
    resp1="$(printf '%s\n' "$cmds1" | run_iso "$PNS" serve)"
    local r0603_ref
    r0603_ref="$(echo "$resp1" | /usr/bin/python3 -c "
import json, sys
lines = [json.loads(ln) for ln in sys.stdin if ln.strip()]
for i, obj in enumerate(lines[:4]):
    assert obj.get('ok') is True, f'Sync step {i} failed: {obj}'
s = lines[1]
assert len(s['added']) >= 10, f'Expected >=10 added footprints, got {s}'
assert s['missing_footprints'] == [], f'Unexpected missing footprints: {s[\"missing_footprints\"]}'
assert s['removed'] == [], f'Unexpected removed on empty board: {s[\"removed\"]}'

info = lines[2]
fps = info['footprints']
assert len(fps) == len(s['added']), f'Footprint count mismatch: {len(fps)} vs {len(s[\"added\"])}'

# Verify staging grid has zero overlapping footprint bounding boxes
for i in range(len(fps)):
    a = fps[i]['bbox_mm']
    for j in range(i + 1, len(fps)):
        b = fps[j]['bbox_mm']
        ov_x = min(a['max_x'], b['max_x']) - max(a['min_x'], b['min_x'])
        ov_y = min(a['max_y'], b['max_y']) - max(a['min_y'], b['min_y'])
        assert not (ov_x > 0.01 and ov_y > 0.01), f'Overlap between {fps[i][\"ref\"]} and {fps[j][\"ref\"]}: {a} vs {b}'

# Pick a real resistor ref (R*) to move & verify preservation across re-sync
r_refs = sorted([fp['ref'] for fp in fps if fp['ref'].startswith('R')])
assert r_refs, 'Expected at least one R* footprint'
print(r_refs[0])
")"
    grep -q "Resistor_SMD:R_0603_1608Metric" "$sync_pcb"

    # 4. Place board outline + move R* footprint, then re-sync netlist to verify idempotency & preservation
    local cmds2
    cmds2="$(/usr/bin/python3 -c "
import json, sys
pcb, net, tbl, rref = sys.argv[1:5]
for r in [
    {'cmd': 'load', 'board': pcb},
    {
        'cmd': 'place_footprints',
        'placements': [
            {'ref': rref, 'x_mm': 25.0, 'y_mm': 20.0, 'rotation_deg': 90.0, 'side': 'bottom', 'ref_visible': True, 'value_visible': False},
        ],
        'board_outline': {'kind': 'rect', 'min_x_mm': 0.0, 'min_y_mm': 0.0, 'max_x_mm': 120.0, 'max_y_mm': 90.0, 'corner_radius_mm': 2.0},
    },
    {'cmd': 'sync_netlist', 'netlist_path': net, 'fp_lib_table_path': tbl},
    {'cmd': 'board_info', 'include_footprints': True, 'include_pads': False, 'include_tracks': False, 'include_ratsnest': False},
    {'cmd': 'save', 'output': pcb},
    {'cmd': 'quit'},
]:
    print(json.dumps(r))
" "$sync_pcb" "$sync_net" "$fp_table" "$r0603_ref")"

    local resp2
    resp2="$(printf '%s\n' "$cmds2" | run_iso "$PNS" serve)"
    echo "$resp2" | /usr/bin/python3 -c "
import json, sys
rref = sys.argv[1]
lines = [json.loads(ln) for ln in sys.stdin if ln.strip()]
for i, obj in enumerate(lines[:5]):
    assert obj.get('ok') is True, f'Re-sync step {i} failed: {obj}'
s2 = lines[2]
assert s2['added'] == [], f'Expected 0 added on re-sync, got {s2[\"added\"]}'
assert s2['removed'] == [], f'Expected 0 removed on re-sync, got {s2[\"removed\"]}'
assert s2['missing_footprints'] == [], f'Expected 0 missing on re-sync, got {s2[\"missing_footprints\"]}'
by_ref = {fp['ref']: fp for fp in lines[3]['footprints']}
rf = by_ref[rref]
assert abs(rf['x_mm'] - 25.0) < 1e-3 and abs(rf['y_mm'] - 20.0) < 1e-3, f'Position not preserved: {rf}'
assert abs(rf['orientation_deg'] - 90.0) < 1e-3, f'Orientation not preserved: {rf}'
assert rf['layer'] == 'B.Cu', f'Side not preserved: {rf}'
print(f'  synced {s2[\"footprint_count\"]} footprints ({s2[\"net_count\"]} nets), preserved {rref}@(25,20,90,B.Cu) across re-sync')
" "$r0603_ref"

    # 5. Verify kicad-cli pcb drc --schematic-parity reports ZERO parity/net-conflict/missing/extra errors!
    local rc=0
    run_iso "$CLI" pcb drc --schematic-parity --format json --severity-all --output "$sync_drc" --exit-code-violations "$sync_pcb" || rc=$?
    [ "$rc" -eq 0 ] || [ "$rc" -eq 5 ]
    /usr/bin/python3 -c "
import json, sys
d = json.load(open(sys.argv[1]))
bad_types = {'missing_footprint', 'extra_footprint', 'duplicate_footprint', 'schematic_parity', 'schematic_fields_parity', 'net_conflict'}
parity_errs = list(d.get('schematic_parity', []))
parity_errs += [v for v in d.get('violations', []) if v.get('type') in bad_types]
assert not parity_errs, f'Schematic parity DRC violations ({len(parity_errs)}): {parity_errs[:5]}'
print(f'  kicad-cli pcb drc --schematic-parity: 0 parity issues (total_violations={len(d[\"violations\"])}, unconnected={len(d[\"unconnected_items\"])})')
" "$sync_drc"

    # 6. Verify delete_extra_footprints removes a component dropped from netlist
    local trimmed_net="$sync_dir/trimmed.net"
    local trimmed_pcb="$sync_dir/trimmed.kicad_pcb"
    cp "$sync_pcb" "$trimmed_pcb"
    /usr/bin/python3 -c "
import re, sys
src, dst, drop_ref = sys.argv[1:4]
text = open(src, 'r', encoding='utf-8').read()
# Remove the (comp ... (ref \"<drop_ref>\") ... ) s-expr block cleanly
m = re.search(r'\(comp\s+\(ref\s+\"?' + re.escape(drop_ref) + r'\"?\)', text)
assert m is not None, f'Could not find comp ref {drop_ref} in netlist'
idx = m.start()
depth = 0
end = idx
for i in range(idx, len(text)):
    if text[i] == '(':
        depth += 1
    elif text[i] == ')':
        depth -= 1
        if depth == 0:
            end = i + 1
            break
out = text[:idx] + text[end:]
# Also remove node references to drop_ref in (nets ...)
out = re.sub(r'\(node\s+\(ref\s+\"?' + re.escape(drop_ref) + r'\"?\)[^\n]*\)\n?', '', out)
open(dst, 'w', encoding='utf-8').write(out)
" "$sync_net" "$trimmed_net" "$r0603_ref"

    local resp3
    resp3="$(printf '{"cmd":"load","board":"%s"}\n{"cmd":"sync_netlist","netlist_path":"%s","fp_lib_table_path":"%s","delete_extra_footprints":true}\n{"cmd":"quit"}\n' "$trimmed_pcb" "$trimmed_net" "$fp_table" | run_iso "$PNS" serve)"
    echo "$resp3" | /usr/bin/python3 -c "
import json, sys
drop_ref = sys.argv[1]
lines = [json.loads(ln) for ln in sys.stdin if ln.strip()]
assert lines[0]['ok'] and lines[1]['ok'], f'Trimmed sync failed: {lines}'
assert lines[1]['removed'] == [drop_ref], f'Expected [{drop_ref}] removed, got {lines[1][\"removed\"]}'
print(f'  delete_extra_footprints removed {drop_ref} cleanly (remaining={lines[1][\"footprint_count\"]})')
" "$r0603_ref"
}

check "1. kicad-cli --version" test_version
check "2. kicad-cli pcb drc (json + schematic-parity + refill-zones)" test_pcb_drc
check "3. kicad-cli pcb export gerbers" test_pcb_gerbers
check "4. kicad-cli pcb export drill" test_pcb_drill
check "5. kicad-cli pcb export pos" test_pcb_pos
check "6. kicad-cli pcb export svg" test_pcb_svg
check "7. kicad-cli pcb export step (OCCT 7.9.3)" test_pcb_step
check "8. kicad-cli pcb render --side top (CPU raytrace)" test_pcb_render
check "9. kicad-cli sch erc (json, no libngspice)" test_sch_erc
check "10. kicad-cli sch export netlist (kicadsexpr)" test_sch_netlist
check "11. kicad-cli sch export svg" test_sch_svg
check "12. kicad-cli sch export bom" test_sch_bom
check "13. kicad-pns serve + full_test.py" test_kicad_pns_serve
check "14. kicad-python import pcbnew" test_kicad_python
check "15. kicad-pns place_footprints (move/rotate/flip/outline)" test_kicad_pns_place_footprints
check "16. kicad-pns sync_netlist (sch->net->empty/existing pcb->drc)" test_kicad_pns_sync_netlist

echo "=========================================="
echo "SMOKE SUMMARY: PASS=$PASS_COUNT FAIL=$FAIL_COUNT"
echo "=========================================="
[ "$FAIL_COUNT" -eq 0 ]
