---
name: pcb-repair-opens
description: Repair remaining stubborn unrouted connections (opens) after bulk autorouting using KiCad 10 Push-and-Shove routing, min-cut bottleneck analysis, atomic swap-routing, and zoomed visual inspection.
---

# Repairing Stubborn Unrouted Connections

Use this workflow after an autorouter has finished most of the board and a small set of stubborn opens remain.

## Step 1: Triage & Checkpoint
1. Call `pcb_pns_open` with `action: "checkpoint"` and a descriptive `name` (for example `"before_open_repair"`).
2. Call `pcb_pns_triage` (`response_format: "concise"`). Note `unrouted_count`, `drc_errors`, and the prioritized `opens` list (`OPEN_0`, `OPEN_1`, ...).
   - Prioritize diff-pair opens and short/near-complete opens first; clearing easy shorts often frees channels for harder ones.

## Step 2: Escalation Ladder (Per Open)
For each `OPEN_i`:

### Tier 1 — Direct Inspection & Free-Channel Route (Text-Only First)
1. Call `pcb_pns_inspect` with `open_id: "OPEN_i"` (`render_image: false` first to save context).
2. Check `analysis.free_path_found`:
   - If `true`: call `pcb_pns_route` with `open_id: "OPEN_i"`, `mode: "shove"`, `guard_regression: true`.
   - If it succeeds, move to the next open (`pcb_pns_triage` refreshes `OPEN_i` handles after edits).

### Tier 2 — Atomic Swap-Route Through Min-Cut Blockers
1. When `analysis.free_path_found` is `false`, inspect `analysis.min_cut_nets` and `analysis.blockers`.
2. If `min_cut_nets` lists 1 to 3 unlocked nets:
   - Call `pcb_pns_route` with `open_id: "OPEN_i"`, `displace_nets: analysis.min_cut_nets`, `guard_regression: true`.
   - The engine atomically checkpoints, clears those blockers, routes and temporarily locks the target net, re-routes every displaced net, and automatically rolls back if `unrouted_count` or `drc_errors` gets worse.
3. If `error_code: "LOCKED_ITEMS"` appears, do not force-unlock on your own; ask the user before passing `force_unlock: true`.

### Tier 3 — Visual Inspection & Surgical Local Escape
Only if Tier 1 and Tier 2 both roll back:
1. Call `pcb_pns_inspect` with `open_id: "OPEN_i"` and `render_image: true` to inspect the zoomed PNG (dimmed unrelated copper, yellow target net, cyan ratsnest, magenta blockers labeled `S_i`/`V_i`, green verified via landing spots `VS1..VS4`, and mm rulers on all 4 edges).
2. Pick the narrowest surgical move:
   - **Move a blocking via or track:** `pcb_pns_edit` (`action: "move_via"` or `"drag"`, `handle: "V7"` / `"S42"`, `to_mm: [x, y]`, `guard_regression: true`).
   - **Escape a trapped SMD pad via a verified spot:** `pcb_pns_route` with `open_id: "OPEN_i"` and `via_waypoints_mm` stepping through a coordinate from `via_spots_near_from` or `via_spots_near_to`.
   - **Widen swap set:** include the adjacent net blocking the displaced net's re-route (up to 4 nets), or rip up a local congestion box with `pcb_pns_edit(action: "ripup", bbox_mm: [...])` and re-route the affected opens one by one.
3. If a branch of manual edits makes `unrouted_count` worse after 2 attempts, roll back cleanly via `pcb_pns_open(action: "rollback", name: ...)`.

## Step 3: Final Polish & Verify
1. Once all targeted opens are connected, call `pcb_pns_polish` (`optimize_tracks: true`, `cleanup_tracks: true`, `fill_zones: true`, `run_drc: true`).
2. Confirm `unrouted_after == 0` and `drc_errors == 0` before saving with `pcb_pns_open(action: "save", output_path: ...)`.
