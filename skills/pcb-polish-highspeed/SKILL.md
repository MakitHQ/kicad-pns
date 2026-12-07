---
name: pcb-polish-highspeed
description: Clean up split differential pairs, match intra-pair skew and total trace lengths with KiCad PNS meander tuning, lock critical nets, and run final optimization and zone fill.
---

# Polishing High-Speed Nets & Final Cleanup

Use this workflow after connectivity is complete to clean up differential pairs, tune skew/length, reduce excess vias/detours, and prepare the board for manufacturing.

## Step 1: Identify High-Speed & Polish Targets
1. Save a checkpoint with `pcb_pns_open(action: "checkpoint", name: "before_polish")`.
2. Call `pcb_pns_triage` (`include_polish_hints: true`) and check:
   - `polish_hints.skewed_diff_pairs` (pairs with length mismatch >= 0.20 mm)
   - `polish_hints.high_via_nets` (nets with >= 4 vias)
   - `polish_hints.unfilled_zones` / `zones_need_refill`
3. For any target net or diff pair, call `pcb_pns_inspect(net: "<NET_NAME>", render_image: true)` to check exact `length_mm`, `length_by_layer_mm`, `diff_pair.skew_mm`, netclass `diff_pair_width_mm` / `diff_pair_gap_mm`, and segment handles (`S_i`).

## Step 2: Re-Route Split or Poorly Coupled Diff Pairs (If Needed)
If a differential pair was routed as two separate single-ended traces around different obstacles:
1. Rip up both halves together: `pcb_pns_edit(action: "ripup", nets: ["<NET_P>", "<NET_N>"])`.
2. Re-route them coupled with native KiCad PNS diff-pair routing: `pcb_pns_route(open_id: "OPEN_0", diff_pair: true, mode: "shove", guard_regression: true)`.
3. Lock the coupled pair once satisfied (`pcb_pns_edit(action: "lock", nets: ["<NET_P>", "<NET_N>"])`) so later polish passes do not disturb it.

## Step 3: Skew & Length Tuning (Meanders)
Always match **intra-pair skew before total length**:
1. Pick a straight, unobstructed segment handle `S_i` on the shorter leg (visible in `pcb_pns_inspect(net: ..., render_image: true)`).
2. **Intra-pair skew:** call `pcb_pns_tune` with `mode: "diff_pair_skew"`, `handle: "S_i"`, `target_skew_mm: 0`.
3. **Total length (single net or diff pair):** call `pcb_pns_tune` with `mode: "single"` or `"diff_pair"`, `handle: "S_i"`, `target_length_mm: <target>`.
4. Re-inspect with `pcb_pns_inspect(net: "<NET_NAME>")` to verify exact post-tune `length_mm` and `diff_pair.abs_skew_mm`.
5. Lock tuned nets (`pcb_pns_edit(action: "lock", nets: [...])`) before global track optimization so meanders are never straightened back out.

## Step 4: Global Polish & Final Sign-Off
1. Run `pcb_pns_polish` (`optimize_tracks: true`, `cleanup_tracks: true`, `fill_zones: true`, `run_drc: true`).
2. Review `length_saved_mm`, `cleanup_actions`, `filled_zones`, `unrouted_after`, and `drc_errors`.
3. Save the finished board to a new output path (or confirm before overwriting in place) via `pcb_pns_open(action: "save", output_path: ...)`.
