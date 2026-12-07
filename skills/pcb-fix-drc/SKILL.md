---
name: pcb-fix-drc
description: Diagnose and eliminate KiCad 10 DRC errors and warnings (clearances, shorts, dangling stubs/vias, edge/hole clearance, stale zones) without introducing connectivity regressions.
---

# Fixing Post-Routing DRC Violations

Use this workflow when a routed board has remaining DRC errors or warnings.

## Step 1: Group & Triage
1. Create a safety checkpoint with `pcb_pns_open(action: "checkpoint", name: "before_drc_fix")`.
2. Call `pcb_pns_triage` with `only_errors: true` (`response_format: "concise"`).
3. Inspect `summary.drc_by_type` and `polish_hints.zones_need_refill` / `unfilled_zones`.

## Step 2: Clear Bulk Mechanical Faults First
Before fixing individual markers, check if `drc_by_type` contains any of:
- `dangling_track`, `dangling_via`
- `clearance` / `shorting_items` caused by stale or unfilled copper zones (`zones_need_refill: true` or `unfilled_zones > 0`)

If so, run `pcb_pns_polish` (`optimize_tracks: false`, `cleanup_tracks: true`, `fill_zones: true`, `run_drc: true`). Re-run `pcb_pns_triage(only_errors: true)` — many post-autorouter DRC errors disappear in one pass.

## Step 3: Fix Remaining Violations by Type
For each remaining `DRC_i`:
1. Call `pcb_pns_inspect` with `drc_id: "DRC_i"` (`render_image: true` when geometry is tight). Review `involved_items` (handles `S_i`, `V_i`, `"U3.12"`).
2. Apply the targeted fix:
   - **Copper `clearance` / `tracks_crossing` between two unlocked tracks:** nudge one segment away using `pcb_pns_edit(action: "drag", handle: "S_i", to_mm: [x, y], guard_regression: true)`. If dragging is constrained, rip up just that segment or its net (`pcb_pns_edit(action: "ripup", handles: ["S_i"])`) and immediately re-route the resulting open with `pcb_pns_route`.
   - **`shorting_items`:** rip up the offending shorting track segment handle (`pcb_pns_edit(action: "ripup", handles: ["S_i"])`), run `pcb_pns_triage` to confirm whether an open appeared, and re-route cleanly with `pcb_pns_route(guard_regression: true)`.
   - **`hole_clearance` / `edge_clearance` / `drilled_holes_too_close` involving a via (`V_i`):** move the via using `pcb_pns_edit(action: "move_via", handle: "V_i", to_mm: [x, y], guard_regression: true)` toward open space away from the hole or board edge.
   - **Locked item involved:** inspect whether the unlocked neighbor can move instead; only ask the user to unlock if both items are locked.

## Step 4: Refill Zones & Confirm Clean DRC
1. Run `pcb_pns_polish` (`optimize_tracks: true`, `cleanup_tracks: true`, `fill_zones: true`, `run_drc: true`).
2. Confirm `drc_errors == 0` and `unrouted_after == 0` (or no worse than baseline) before saving.
