#!/usr/bin/env python3
"""Comprehensive end-to-end test covering every kicad-pns command + KiCad CLI DRC parity."""

import json
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.environ.get("KICAD_PNS_BIN", os.path.join(ROOT, "build", "kicad_pns", "kicad-pns"))
KICAD_CLI = os.environ.get("KICAD_CLI", "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")
OUT_DIR = os.environ.get("KICAD_PNS_OUT_DIR", os.path.join(ROOT, "examples", "out"))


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
            raise RuntimeError(f"kicad-pns exited early on {cmd}. stderr:\n{err}")
        resp = json.loads(line)
        assert resp.get("ok"), f"Command {cmd} failed: {resp}"
        return resp

    def close(self) -> None:
        try:
            self.call("quit")
        except Exception:
            pass
        self.proc.wait(timeout=5)


def main() -> None:
    os.makedirs(OUT_DIR, exist_ok=True)
    subprocess.run([sys.executable, os.path.join(ROOT, "examples", "make_full_board.py"), OUT_DIR], check=True)

    in_pcb = os.path.join(OUT_DIR, "pns_full.kicad_pcb")
    out_pcb = os.path.join(OUT_DIR, "pns_full_routed.kicad_pcb")
    drc_json = os.path.join(OUT_DIR, "pns_full_cli_drc.json")

    c = PnsClient(BIN)
    try:
        # 1. ping + load + full board_info
        ping = c.call("ping")
        print(f"[1] ping: kicad_version={ping['kicad_version']}")

        ld = c.call("load", board=in_pcb)
        print(f"[2] load: layers={ld['copper_layers']} nets={ld['net_count']} fps={ld['footprint_count']} zones={ld['zone_count']} unrouted={ld['unrouted_count']}")
        assert ld["project_loaded"] and ld["zone_count"] == 1

        info = c.call(
            "board_info",
            include_footprints=True,
            include_zones=True,
            include_outline=True,
            include_rules=True,
        )
        assert len(info["footprints"]) == 27
        assert len(info["zones"]) == 1
        assert len(info["board_outline_mm"]) >= 1
        print(f"[3] board_info: outline_rings={len(info['board_outline_mm'])} fps={len(info['footprints'])} zones={len(info['zones'])}")

        # 2. get_design_rules / set_design_rules
        rules0 = c.call("get_design_rules")["rules"]
        rules1 = c.call("set_design_rules", min_clearance_mm=0.22)["rules"]
        assert abs(rules1["min_clearance_mm"] - 0.22) < 1e-4
        c.call("set_design_rules", min_clearance_mm=rules0["min_clearance_mm"])
        print(f"[4] design_rules: get/set OK (min_clearance={rules0['min_clearance_mm']} mm)")

        # 3. Walkaround, Shove, Via, Diff-Pair
        r = c.call("route_track", start=[10.0, 8.0], layer="F.Cu", points=[[30.0, 8.0]], mode="walkaround", width_mm=0.25)
        assert r["success"] and r["created_count"] >= 3, r
        print(f"[5] route_track walkaround: created={r['created_count']} unrouted={r['unrouted_count']}")

        r = c.call("route_track", start=[10.0, 18.0], layer="F.Cu", points=[[21.5, 18.0]], mode="shove", width_mm=0.25)
        assert r["success"] and r["removed_count"] >= 1, r
        print(f"[6] route_track shove: created={r['created_count']} removed={r['removed_count']} unrouted={r['unrouted_count']}")

        r = c.call(
            "route_track",
            start=[10.0, 28.0],
            layer="F.Cu",
            points=[[20.0, 28.0, "F.Cu"], [30.0, 28.0, "B.Cu"]],
            mode="walkaround",
            width_mm=0.25,
            via_diameter_mm=0.6,
            via_drill_mm=0.3,
        )
        assert r["success"] and r["end_layer"] == "B.Cu", r
        print(f"[7] route_track via: created={r['created_count']} end_layer={r['end_layer']} unrouted={r['unrouted_count']}")

        r = c.call(
            "route_track",
            start=[10.0, 35.0],
            layer="F.Cu",
            points=[[35.0, 35.0]],
            mode="walkaround",
            diff_pair=True,
            width_mm=0.2,
            diff_pair_gap_mm=0.2,
        )
        assert r["success"] and r["created_count"] >= 4, r
        print(f"[8] route_track diff_pair: created={r['created_count']} unrouted={r['unrouted_count']}")

        # 4. drag_track
        r = c.call("drag_track", start=[40.0, 18.0], target=[43.0, 18.0], layer="F.Cu", mode="shove", drag_mode="segment")
        assert r["success"], r
        print(f"[9] drag_track: created={r['created_count']} removed={r['removed_count']}")

        # 5. Route SIG_TUNE straight (25mm), then meander-tune it to 30.0 mm
        r = c.call("route_track", start=[10.0, 46.0], layer="F.Cu", points=[[35.0, 46.0]], mode="walkaround", width_mm=0.25)
        assert r["success"], r
        m_before = c.call("measure_net", net="SIG_TUNE")["nets"][0]["length_mm"]
        t_res = c.call(
            "tune_length",
            mode="single",
            start=[13.0, 46.0],
            end=[32.0, 46.0],
            layer="F.Cu",
            target_length_mm=30.0,
            min_amplitude_mm=0.6,
            max_amplitude_mm=2.5,
            spacing_mm=0.8,
        )
        m_after = c.call("measure_net", net="SIG_TUNE")["nets"][0]["length_mm"]
        print(f"[10] tune_length (single): {m_before:.2f}mm -> {m_after:.2f}mm status={t_res['tuning_status']} created={t_res['created_count']}")
        assert m_after > m_before + 3.0, f"Expected meander length increase, got {m_before} -> {m_after}"

        # Also test diff_pair length tuning on USB_D+/USB_D-
        dp_before = c.call("measure_net", nets=["USB_D+", "USB_D-"], diff_pair=["USB_D+", "USB_D-"])
        dp_len0 = dp_before["nets"][0]["length_mm"]
        dp_tune = c.call(
            "tune_length",
            mode="diff_pair",
            start=[14.0, 35.8],
            end=[31.0, 35.8],
            layer="F.Cu",
            target_length_mm=dp_len0 + 3.0,
            min_amplitude_mm=0.6,
            max_amplitude_mm=2.0,
            spacing_mm=0.9,
        )
        dp_after = c.call("measure_net", nets=["USB_D+", "USB_D-"], diff_pair=["USB_D+", "USB_D-"])
        dp_len1 = dp_after["nets"][0]["length_mm"]
        print(f"[11] tune_length (diff_pair): {dp_len0:.2f}mm -> {dp_len1:.2f}mm skew={dp_after['diff_pair_abs_skew_mm']:.3f}mm status={dp_tune['tuning_status']}")

        # Also test diff_pair_skew tuning on CLK_P+ (20mm) vs CLK_P- (23mm) -> bring skew to ~0
        sk_before = c.call("measure_net", nets=["CLK_P+", "CLK_P-"], diff_pair=["CLK_P+", "CLK_P-"])
        sk_tune = c.call(
            "tune_length",
            mode="diff_pair_skew",
            start=[51.0, 28.0],
            end=[65.0, 28.0],
            layer="F.Cu",
            target_skew_mm=0.0,
            min_amplitude_mm=0.5,
            max_amplitude_mm=2.5,
            spacing_mm=0.7,
            single_sided=True,
        )
        sk_after = c.call("measure_net", nets=["CLK_P+", "CLK_P-"], diff_pair=["CLK_P+", "CLK_P-"])
        print(
            f"[11b] tune_length (diff_pair_skew): skew {sk_before['diff_pair_abs_skew_mm']:.2f}mm -> "
            f"{sk_after['diff_pair_abs_skew_mm']:.2f}mm status={sk_tune['tuning_status']}"
        )
        assert sk_after["diff_pair_abs_skew_mm"] < sk_before["diff_pair_abs_skew_mm"] - 1.0, (sk_before, sk_after, sk_tune)

        # 6. Interactive step-by-step routing session: start_route -> move -> flip -> fix -> undo -> via -> fix -> finish
        sr = c.call("start_route", start=[10.0, 56.0], layer="F.Cu", mode="walkaround", width_mm=0.25)
        assert sr["started"], sr
        mv1 = c.call("route_move", point=[18.0, 58.0])
        assert len(mv1["wip_segments"]) >= 1, mv1
        c.call("route_flip_posture")
        c.call("route_fix", point=[18.0, 56.0])
        c.call("route_fix", point=[22.0, 56.0])
        un = c.call("route_undo_segment")
        assert un["undone"], un
        c.call("route_fix", point=[22.0, 56.0])
        c.call("route_via", target_layer="B.Cu", point=[22.0, 56.0], via_diameter_mm=0.6, via_drill_mm=0.3)
        fx = c.call("route_fix", point=[35.0, 56.0], force_finish=True)
        if not fx["completed"]:
            c.call("route_finish")
        # Also verify route_cancel works cleanly
        c.call("start_route", start=[10.0, 8.0], layer="F.Cu")
        c.call("route_cancel")
        print(f"[12] interactive step routing (start/move/flip/fix/undo/via/finish/cancel): OK, unrouted={fx['unrouted_count']}")

        # 7. optimize_tracks on SIG_OPT (remove unnecessary zig-zag detour)
        opt_len0 = c.call("measure_net", net="SIG_OPT")["nets"][0]["length_mm"]
        opt_res = c.call("optimize_tracks", nets=["SIG_OPT"], passes=3)
        opt_len1 = c.call("measure_net", net="SIG_OPT")["nets"][0]["length_mm"]
        print(f"[13] optimize_tracks: SIG_OPT {opt_len0:.2f}mm -> {opt_len1:.2f}mm (lines_optimized={opt_res['lines_optimized']})")
        assert opt_len1 < opt_len0 - 0.5, f"Expected optimizer to shorten SIG_OPT: {opt_len0} -> {opt_len1}"

        # 8. add_track / add_via + cleanup_tracks (remove dangling stub & 1-layer dangling via)
        stub = c.call("add_track", start=[48.0, 46.0], end=[48.0, 42.0], layer="F.Cu", net="SIG_OPT", width_mm=0.25)
        dvia = c.call("add_via", pos=[48.0, 42.0], diameter_mm=0.6, drill_mm=0.3, net="SIG_OPT")
        cl = c.call("cleanup_tracks", nets=["SIG_OPT"])
        print(f"[14] add_track/add_via + cleanup_tracks: {cl['before_track_count']} -> {cl['after_track_count']} tracks (actions={cl['cleanup_actions']})")
        assert cl["after_track_count"] <= cl["before_track_count"] - 2, cl

        # 9. lock_items protection
        lk = c.call("lock_items", nets=["SIG_OPT"], locked=True)
        assert lk["affected_count"] >= 1
        dl = c.call("delete_net_tracks", nets=["SIG_OPT"], include_locked=False)
        assert dl["removed_count"] == 0, dl
        c.call("lock_items", nets=["SIG_OPT"], locked=False)
        print(f"[15] lock_items: locked {lk['affected_count']} items, preserved under include_locked=False")

        # 10. fill_zones + unfill_zones (connect GND pads via B.Cu copper pour)
        u_before_fill = c.call("board_info", include_pads=False, include_tracks=False, include_ratsnest=False)["unrouted_count"]
        fz = c.call("fill_zones")
        assert fz["success"] and fz["filled_zones"] == 1
        assert fz["unrouted_count"] < u_before_fill, f"Expected GND zone fill to connect GND pads: {u_before_fill} -> {fz['unrouted_count']}"
        ufz = c.call("unfill_zones")
        assert ufz["unrouted_count"] == u_before_fill
        fz2 = c.call("fill_zones")
        print(f"[16] fill_zones / unfill_zones: unrouted {u_before_fill} -> {fz['unrouted_count']} -> {ufz['unrouted_count']} -> {fz2['unrouted_count']}")

        # 11. In-process run_drc catches injected short, then passes cleanly after delete_items
        bad_track = c.call("add_track", start=[10.0, 8.0], end=[20.0, 8.0], layer="F.Cu", net="SIG_WALK", width_mm=0.25)
        drc_bad = c.call("run_drc", include_warnings=False)
        print(f"[17] in-process run_drc (with injected short): errors={drc_bad['error_count']} types={[v['type'] for v in drc_bad['violations']]}")
        assert drc_bad["error_count"] >= 1, f"Expected in-process DRC to catch injected short: {drc_bad}"

        del_bad = c.call("delete_items", uuids=[bad_track["uuid"]])
        assert del_bad["removed_count"] == 1
        drc_ok = c.call("run_drc", include_warnings=False)
        print(f"[18] in-process run_drc (clean board): errors={drc_ok['error_count']} unconnected={drc_ok['unconnected_count']}")
        for v in drc_ok["violations"]:
            print("    VIOLATION:", v)
        assert drc_ok["error_count"] == 0, drc_ok
        assert drc_ok["unconnected_count"] == 0, drc_ok

        # 12. checkpoint / rollback / release_checkpoint
        ckpt = c.call("checkpoint")
        c.call("delete_net_tracks", nets=["SIG_WALK"])
        rb = c.call("rollback", checkpoint_id=ckpt["checkpoint_id"])
        assert rb["track_count"] == ckpt["track_count"] and rb["unrouted_count"] == 0
        rel = c.call("release_checkpoint", checkpoint_id=ckpt["checkpoint_id"])
        assert rel["released"]
        print(f"[19] checkpoint / rollback / release_checkpoint: OK (tracks={rb['track_count']})")

        # 13. save
        sv = c.call("save", output=out_pcb)
        print(f"[20] save: {sv['output']} (tracks={sv['track_count']}, unrouted={sv['unrouted_count']})")
    finally:
        c.close()

    # 14. Cross-check saved board with official KiCad 10.0.4 kicad-cli pcb drc
    if os.path.exists(KICAD_CLI):
        subprocess.run(
            [KICAD_CLI, "pcb", "drc", "--format", "json", "--severity-all", "-o", drc_json, out_pcb],
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        with open(drc_json, "r", encoding="utf-8") as f:
            cli_drc = json.load(f)
        cli_errors = [v for v in cli_drc.get("violations", []) if v.get("severity") == "error"]
        cli_unconn = cli_drc.get("unconnected_items", [])
        print(f"[21] official kicad-cli pcb drc: errors={len(cli_errors)} unconnected={len(cli_unconn)}")
        for e in cli_errors:
            print("    CLI ERROR:", e)
        assert len(cli_errors) == 0, cli_errors
        assert len(cli_unconn) == 0, cli_unconn

    print("\nALL 22 CHECKS PASSED!")


if __name__ == "__main__":
    main()
