#!/usr/bin/env python3
"""Generate a minimal KiCad 10 test board covering walkaround, shove, via, drag, and diff pair."""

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
		(property "Reference" "{ref}" (at 0 -2.0 0) (layer "F.SilkS") (uuid "{uid()}") (effects (font (size 0.6 0.6) (thickness 0.1))))
		(property "Value" "PAD" (at 0 2.0 0) (layer "F.Fab") (uuid "{uid()}") (effects (font (size 0.6 0.6) (thickness 0.1))))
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
    pcb_path = os.path.join(out_dir, "pns_smoke.kicad_pcb")
    pro_path = os.path.join(out_dir, "pns_smoke.kicad_pro")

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
    ]
    net_lines = "\n".join(f'\t(net {c} "{n}")' for c, n in nets)

    fps = [
        # 1. Walkaround: SIG_WALK from (10, 8) to (30, 8) around OBS_PAD at (20, 8)
        make_pad_fp("P_W1", 10.0, 8.0, 1, "SIG_WALK", "F.Cu"),
        make_pad_fp("P_W2", 30.0, 8.0, 1, "SIG_WALK", "F.Cu"),
        make_pad_fp("P_OBS", 20.0, 8.0, 2, "OBS_PAD", "F.Cu"),
        # 2. Direct shove: SIG_SHOVED runs vertically at x=20 from y=14 to y=24;
        #    SIG_SHOVER routes from (10, 19) to (21.5, 19) in shove mode, pushing SIG_SHOVED right.
        make_pad_fp("P_S1", 10.0, 19.0, 3, "SIG_SHOVER", "F.Cu"),
        make_pad_fp("P_S2", 21.5, 19.0, 3, "SIG_SHOVER", "F.Cu"),
        make_pad_fp("P_V1", 20.0, 14.0, 4, "SIG_SHOVED", "F.Cu"),
        make_pad_fp("P_V2", 20.0, 24.0, 4, "SIG_SHOVED", "F.Cu"),
        # 3. Via + layer transition: F.Cu (10, 30) -> via -> B.Cu (30, 30)
        make_pad_fp("P_VIA1", 10.0, 30.0, 5, "SIG_VIA", "F.Cu"),
        make_pad_fp("P_VIA2", 30.0, 30.0, 5, "SIG_VIA", "B.Cu"),
        # 4. Differential pair: USB_D+ / USB_D- from x=10 to x=30 on F.Cu
        make_pad_fp("P_DP1", 10.0, 38.0, 6, "USB_D+", "F.Cu"),
        make_pad_fp("P_DN1", 10.0, 40.0, 7, "USB_D-", "F.Cu"),
        make_pad_fp("P_DP2", 30.0, 38.0, 6, "USB_D+", "F.Cu"),
        make_pad_fp("P_DN2", 30.0, 40.0, 7, "USB_D-", "F.Cu"),
        # 5. Drag track test: SIG_DRAG vertical line at x=37 from y=14 to y=24
        make_pad_fp("P_D1", 37.0, 14.0, 8, "SIG_DRAG", "F.Cu"),
        make_pad_fp("P_D2", 37.0, 24.0, 8, "SIG_DRAG", "F.Cu"),
    ]

    existing_tracks = f"""
	(segment
		(start 20.0 14.0)
		(end 20.0 24.0)
		(width 0.25)
		(layer "F.Cu")
		(net 4)
		(uuid "{uid()}")
	)
	(segment
		(start 37.0 14.0)
		(end 37.0 24.0)
		(width 0.25)
		(layer "F.Cu")
		(net 8)
		(uuid "{uid()}")
	)"""

    board = f"""(kicad_pcb
	(version 20241229)
	(generator "kicad-pns-smoke")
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
		(end 46 46)
		(stroke (width 0.15) (type solid))
		(fill no)
		(layer "Edge.Cuts")
		(uuid "{uid()}")
	)
{"".join(fps)}
{existing_tracks}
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
