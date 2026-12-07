#!/usr/bin/env python3
"""End-to-end smoke test for standalone headless kicad-pns + kicad-cli DRC."""

import json
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.environ.get("KICAD_PNS_BIN", os.path.join(ROOT, "build", "kicad_pns", "kicad-pns"))
KICAD_CLI = os.environ.get("KICAD_CLI", "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")
OUT_DIR = os.path.join(ROOT, "examples", "out")


class PnsClient:
    def __init__(self, bin_path: str):
        self.proc = subprocess.Popen(
            [bin_path, "serve"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self._id = 0

    def call(self, cmd: str, **kwargs) -> dict:
        self._id += 1
        req = {"id": self._id, "cmd": cmd, **kwargs}
        assert self.proc.stdin and self.proc.stdout
        self.proc.stdin.write(json.dumps(req) + "\n")
        self.proc.stdin.flush()
        line = self.proc.stdout.readline()
        if not line:
            err = self.proc.stderr.read() if self.proc.stderr else ""
            raise RuntimeError(f"kicad-pns exited early. stderr:\n{err}")
        return json.loads(line)

    def close(self) -> None:
        try:
            self.call("quit")
        except Exception:
            pass
        self.proc.wait(timeout=5)


def main() -> None:
    os.makedirs(OUT_DIR, exist_ok=True)
    subprocess.run([sys.executable, os.path.join(ROOT, "examples", "make_smoke_board.py"), OUT_DIR], check=True)

    in_pcb = os.path.join(OUT_DIR, "pns_smoke.kicad_pcb")
    out_pcb = os.path.join(OUT_DIR, "pns_smoke_routed.kicad_pcb")
    drc_json = os.path.join(OUT_DIR, "pns_smoke_drc.json")

    client = PnsClient(BIN)
    try:
        r = client.call("load", board=in_pcb)
        print("load:", json.dumps(r))
        assert r["ok"], r

        info = client.call("board_info", include_pads=False, include_tracks=False)
        print("initial unrouted:", info["unrouted_count"], "ratsnest:", len(info["ratsnest"]))

        # 1. Walkaround: route SIG_WALK around OBS_PAD at (20, 8)
        r_walk = client.call(
            "route_track",
            start=[10.0, 8.0],
            layer="F.Cu",
            points=[[30.0, 8.0]],
            mode="walkaround",
            width_mm=0.25,
        )
        print("route walkaround:", json.dumps(r_walk))
        assert r_walk["ok"] and r_walk["success"], r_walk

        # 2. Direct Shove: route SIG_SHOVER from (10, 19) to (21.5, 19), pushing SIG_SHOVED out of the way
        r_shove = client.call(
            "route_track",
            start=[10.0, 19.0],
            layer="F.Cu",
            points=[[21.5, 19.0]],
            mode="shove",
            width_mm=0.25,
        )
        print("route shove:", json.dumps(r_shove))
        assert r_shove["ok"] and r_shove["success"], r_shove

        # 3. Via + layer transition: F.Cu (10, 30) -> (20, 30) -> via to B.Cu -> (30, 30)
        r_via = client.call(
            "route_track",
            start=[10.0, 30.0],
            layer="F.Cu",
            points=[[20.0, 30.0, "F.Cu"], [30.0, 30.0, "B.Cu"]],
            mode="walkaround",
            width_mm=0.25,
            via_diameter_mm=0.6,
            via_drill_mm=0.3,
        )
        print("route via:", json.dumps(r_via))
        assert r_via["ok"] and r_via["success"], r_via

        # 4. Differential pair: USB_D+ / USB_D-
        r_dp = client.call(
            "route_track",
            start=[10.0, 38.0],
            layer="F.Cu",
            points=[[30.0, 38.0]],
            mode="walkaround",
            diff_pair=True,
            width_mm=0.2,
            diff_pair_gap_mm=0.2,
        )
        print("route diff_pair:", json.dumps(r_dp))
        assert r_dp["ok"] and r_dp["success"], r_dp

        # 5. Drag track: push SIG_DRAG vertical track from x=37 to x=40
        r_drag = client.call(
            "drag_track",
            start=[37.0, 19.0],
            target=[40.0, 19.0],
            layer="F.Cu",
            mode="shove",
            drag_mode="segment",
        )
        print("drag_track:", json.dumps(r_drag))
        assert r_drag["ok"] and r_drag["success"], r_drag

        # 6. Checkpoint + rollback test
        ckpt = client.call("checkpoint")
        tracks_before = ckpt["track_count"]
        d_res = client.call("delete_net_tracks", nets=["SIG_WALK"])
        assert d_res["removed_count"] > 0, d_res
        rb = client.call("rollback", checkpoint_id=ckpt["checkpoint_id"])
        print("rollback:", json.dumps(rb))
        assert rb["ok"] and rb["track_count"] == tracks_before, rb

        # Inspect final state
        final_info = client.call("board_info", include_pads=False, include_tracks=True)
        print(
            "final board:",
            "tracks=", len(final_info["tracks"]),
            "vias=", len(final_info["vias"]),
            "unrouted=", final_info["unrouted_count"],
        )

        # Save final board
        r_save = client.call("save", output=out_pcb)
        print("save:", json.dumps(r_save))
        assert r_save["ok"]
    finally:
        client.close()

    # Run KiCad 10 official DRC on the output board
    if os.path.exists(KICAD_CLI):
        subprocess.run(
            [KICAD_CLI, "pcb", "drc", "--format", "json", "--severity-all", "-o", drc_json, out_pcb],
            check=False,
        )
        with open(drc_json, "r", encoding="utf-8") as f:
            drc = json.load(f)
        violations = drc.get("violations", [])
        unconnected = drc.get("unconnected_items", [])
        errors = [v for v in violations if v.get("severity") == "error"]
        print(
            f"KiCad CLI DRC: {len(errors)} errors, {len(violations)} total violations, "
            f"{len(unconnected)} unconnected"
        )
        for v in violations:
            if v.get("type") != "lib_footprint_issues":
                print("  DRC:", v.get("severity"), v.get("type"), v.get("description"))
        for u in unconnected:
            print("  UNCONNECTED:", u.get("type"), u.get("description"))
        assert len(errors) == 0, f"Expected 0 DRC errors, got {len(errors)}"
        assert len(unconnected) == 0, f"Expected 0 unconnected items, got {len(unconnected)}"


if __name__ == "__main__":
    main()
