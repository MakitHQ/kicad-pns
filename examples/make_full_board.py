#!/usr/bin/env python3
"""Generate a comprehensive KiCad 10 board testing every kicad-pns capability."""

import json
import os
import sys
import uuid


def uid() -> str:
    return str(uuid.uuid4())


def make_pad_fp(ref: str, x: float, y: float, net_code: int, net_name: str, layer: str = "F.Cu") -> str:
    if layer == "F.Cu":
        layers = '"F.Cu" "F.Mask" "F.Paste"'
    else:
        layers = '"B.Cu" "B.Mask" "B.Paste"'
    return f"""
	(footprint "Test:Pad1"
		(layer "{layer}")
		(uuid "{uid()}")
		(at {x:.3f} {y:.3f})
		(property "Reference" "{ref}" (at 0 -2.0 0) (layer "F.SilkS") (uuid "{uid()}") (effects (font (size 1.0 1.0) (thickness 0.15))))
		(property "Value" "PAD" (at 0 2.0 0) (layer "F.Fab") (uuid "{uid()}") (effects (font (size 1.0 1.0) (thickness 0.15))))
		(pad "1" smd roundrect
			(at 0 0)
			(size 1.0 1.0)
			(layers {layers})
			(roundrect_rratio 0.25)
			(net {net_code} "{net_name}")
			(uuid "{uid()}")
		)
	)"""


def main() -> None:
    out_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__))
    os.makedirs(out_dir, exist_ok=True)
    pcb_path = os.path.join(out_dir, "pns_full.kicad_pcb")
    pro_path = os.path.join(out_dir, "pns_full.kicad_pro")

    nets = [
        (0, ""),
        (1, "SIG_WALK"),
        (2, "OBS_PAD"),
        (3, "SIG_SHOVER"),
        (4, "SIG_SHOVED"),
        (5, "SIG_VIA"),
        (6, "USB_D+"),
        (7, "USB_D-"),
        (8, "SIG_DRAG"),
        (9, "SIG_TUNE"),
        (10, "SIG_STEP"),
        (11, "SIG_OPT"),
        (12, "GND"),
        (13, "CLK_P+"),
        (14, "CLK_P-"),
    ]
    net_lines = "\n".join(f'\t(net {c} "{n}")' for c, n in nets)

    fps = [
        # 1. Walkaround
        make_pad_fp("P_W1", 10.0, 8.0, 1, "SIG_WALK", "F.Cu"),
        make_pad_fp("P_W2", 30.0, 8.0, 1, "SIG_WALK", "F.Cu"),
        make_pad_fp("P_OBS", 20.0, 8.0, 2, "OBS_PAD", "F.Cu"),
        # 2. Direct shove
        make_pad_fp("P_S1", 10.0, 18.0, 3, "SIG_SHOVER", "F.Cu"),
        make_pad_fp("P_S2", 21.5, 18.0, 3, "SIG_SHOVER", "F.Cu"),
        make_pad_fp("P_V1", 20.0, 13.0, 4, "SIG_SHOVED", "F.Cu"),
        make_pad_fp("P_V2", 20.0, 23.0, 4, "SIG_SHOVED", "F.Cu"),
        # 3. Via + layer transition
        make_pad_fp("P_VIA1", 10.0, 28.0, 5, "SIG_VIA", "F.Cu"),
        make_pad_fp("P_VIA2", 30.0, 28.0, 5, "SIG_VIA", "B.Cu"),
        # 4. Differential pair (USB_D+ / USB_D-)
        make_pad_fp("P_DP1", 10.0, 35.0, 6, "USB_D+", "F.Cu"),
        make_pad_fp("P_DN1", 10.0, 37.0, 7, "USB_D-", "F.Cu"),
        make_pad_fp("P_DP2", 35.0, 35.0, 6, "USB_D+", "F.Cu"),
        make_pad_fp("P_DN2", 35.0, 37.0, 7, "USB_D-", "F.Cu"),
        # 5. Drag track
        make_pad_fp("P_D1", 40.0, 13.0, 8, "SIG_DRAG", "F.Cu"),
        make_pad_fp("P_D2", 40.0, 23.0, 8, "SIG_DRAG", "F.Cu"),
        # 6. Single-track length tuning (straight 25mm run with open room around y=46)
        make_pad_fp("P_T1", 10.0, 46.0, 9, "SIG_TUNE", "F.Cu"),
        make_pad_fp("P_T2", 35.0, 46.0, 9, "SIG_TUNE", "F.Cu"),
        # 7. Interactive step-by-step route (F.Cu -> via -> B.Cu)
        make_pad_fp("P_ST1", 10.0, 56.0, 10, "SIG_STEP", "F.Cu"),
        make_pad_fp("P_ST2", 35.0, 56.0, 10, "SIG_STEP", "B.Cu"),
        # 8. Track optimizer test (pre-routed with unnecessary zig-zag detour)
        make_pad_fp("P_OP1", 48.0, 46.0, 11, "SIG_OPT", "F.Cu"),
        make_pad_fp("P_OP2", 68.0, 46.0, 11, "SIG_OPT", "F.Cu"),
        # 9. Copper zone fill test: two GND SMD pads on B.Cu inside a GND zone
        make_pad_fp("P_G1", 50.0, 56.0, 12, "GND", "B.Cu"),
        make_pad_fp("P_G2", 66.0, 56.0, 12, "GND", "B.Cu"),
        # 10. Diff-pair skew tuning test: CLK_P+ is slightly shorter than CLK_P-
        make_pad_fp("P_SKP1", 48.0, 28.0, 13, "CLK_P+", "F.Cu"),
        make_pad_fp("P_SKN1", 48.0, 30.0, 14, "CLK_P-", "F.Cu"),
        make_pad_fp("P_SKP2", 68.0, 28.0, 13, "CLK_P+", "F.Cu"),
        make_pad_fp("P_SKN2", 71.0, 30.0, 14, "CLK_P-", "F.Cu"),
    ]

    existing_tracks = f"""
	(segment (start 20.0 13.0) (end 20.0 23.0) (width 0.25) (layer "F.Cu") (net 4) (uuid "{uid()}"))
	(segment (start 40.0 13.0) (end 40.0 23.0) (width 0.25) (layer "F.Cu") (net 8) (uuid "{uid()}"))
	(segment (start 48.0 46.0) (end 54.0 46.0) (width 0.25) (layer "F.Cu") (net 11) (uuid "{uid()}"))
	(segment (start 54.0 46.0) (end 56.0 44.0) (width 0.25) (layer "F.Cu") (net 11) (uuid "{uid()}"))
	(segment (start 56.0 44.0) (end 60.0 44.0) (width 0.25) (layer "F.Cu") (net 11) (uuid "{uid()}"))
	(segment (start 60.0 44.0) (end 62.0 46.0) (width 0.25) (layer "F.Cu") (net 11) (uuid "{uid()}"))
	(segment (start 62.0 46.0) (end 68.0 46.0) (width 0.25) (layer "F.Cu") (net 11) (uuid "{uid()}"))
	(segment (start 48.0 28.0) (end 68.0 28.0) (width 0.20) (layer "F.Cu") (net 13) (uuid "{uid()}"))
	(segment (start 48.0 30.0) (end 71.0 30.0) (width 0.20) (layer "F.Cu") (net 14) (uuid "{uid()}"))"""

    # Copper GND zone on B.Cu covering P_G1 and P_G2 (initially unfilled)
    gnd_zone = f"""
	(zone
		(net 12)
		(net_name "GND")
		(layer "B.Cu")
		(uuid "{uid()}")
		(hatch edge 0.5)
		(connect_pads (clearance 0.25))
		(min_thickness 0.2)
		(filled_areas_thickness no)
		(fill (thermal_gap 0.3) (thermal_bridge_width 0.3))
		(polygon
			(pts
				(xy 45.0 51.0)
				(xy 71.0 51.0)
				(xy 71.0 61.0)
				(xy 45.0 61.0)
			)
		)
	)"""

    board = f"""(kicad_pcb
	(version 20241229)
	(generator "kicad-pns-full")
	(generator_version "0.1")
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
		(25 "Edge.Cuts" user)
		(31 "F.Fab" user)
		(33 "B.Fab" user)
	)
	(setup
		(pad_to_mask_clearance 0)
	)
{net_lines}
	(gr_rect
		(start 0 0)
		(end 78 68)
		(stroke (width 0.15) (type solid))
		(fill no)
		(layer "Edge.Cuts")
		(uuid "{uid()}")
	)
{"".join(fps)}
{existing_tracks}
{gnd_zone}
)
"""

    project = {
        "board": {
            "design_settings": {
                "rules": {
                    "min_clearance": 0.2,
                    "min_copper_edge_clearance": 0.5,
                    "min_hole_clearance": 0.25,
                    "min_hole_to_hole": 0.25,
                    "min_track_width": 0.15,
                    "min_via_annular_width": 0.125,
                    "min_via_diameter": 0.5,
                    "min_through_hole_diameter": 0.25,
                },
                "defaults": {
                    "track_width": 0.25,
                    "via_diameter": 0.6,
                    "via_drill": 0.3,
                },
            }
        },
        "net_settings": {
            "classes": [
                {
                    "name": "Default",
                    "clearance": 0.2,
                    "track_width": 0.25,
                    "via_diameter": 0.6,
                    "via_drill": 0.3,
                    "diff_pair_width": 0.2,
                    "diff_pair_gap": 0.2,
                    "diff_pair_via_gap": 0.2,
                }
            ]
        },
    }

    with open(pcb_path, "w", encoding="utf-8") as f:
        f.write(board)
    with open(pro_path, "w", encoding="utf-8") as f:
        json.dump(project, f, indent=2)

    print(f"Wrote {pcb_path} and {pro_path}")


if __name__ == "__main__":
    main()
