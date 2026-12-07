#!/usr/bin/env node
/**
 * Comprehensive End-to-End MCP Protocol + Agent-Repair Core Test
 *
 * Exercises a real stdio MCP Client <-> kicad-pns-mcp <-> kicad-pns serve:
 *   1. Exact 7-tool surface + pcb_pns_* namespace + MCP annotations
 *   2. 3 Skills over MCP (Resources + Prompts)
 *   3. MCP Elicitation safety (in-place overwrite guard + locked-item guard)
 *   4. Trapped pocket min-cut diagnosis + zoomed Cairo PNG image/png block
 *   5. Guarded rollback on failure + Atomic swap-route (displace_nets + restore)
 *   6. DRC fault inspection (zoomed PNG) + handle-based edit/ripup/lock
 *   7. Diff-pair skew detection (polish_hints) + handle-based meander tuning
 *   8. MCP Tasks async invocation of pcb_pns_polish
 *   9. Independent verification with official KiCad 10.0.4 kicad-cli pcb drc
 */

import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { Client } from '../mcp/node_modules/@modelcontextprotocol/sdk/dist/esm/client/index.js';
import { StdioClientTransport } from '../mcp/node_modules/@modelcontextprotocol/sdk/dist/esm/client/stdio.js';
import { ElicitRequestSchema } from '../mcp/node_modules/@modelcontextprotocol/sdk/dist/esm/types.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const REPO_ROOT = path.resolve(__dirname, '..');
const MCP_ENTRY = path.join(REPO_ROOT, 'mcp', 'dist', 'index.js');
const ENGINE_BIN =
  process.env.KICAD_PNS_BIN || path.join(REPO_ROOT, 'build', 'kicad_pns', 'kicad-pns');
const KICAD_CLI = '/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli';
const SCRATCH_DIR =
  process.env.SAVE_PNG_DIR ||
  '/Users/c3ll256/.gemini/antigravity/brain/3bbeae4c-839a-404c-ae45-2f6e0eac4a46/scratch';

/**
 * Generates a realistic 2-layer post-autorouter repair board:
 *  - Trapped pocket: NET_TRAPPED (U1.1 -> U2.1 on F.Cu) is completely boxed in by
 *    NET_BLK_A and NET_BLK_B on F.Cu + a locked shield wall on B.Cu so 0-crossing fails
 *    unless NET_BLK_A / NET_BLK_B are displaced (atomic swap-route!).
 *  - Locked blocker test: NET_LOCK_TEST has a locked track on F.Cu.
 *  - Injected DRC faults: a shorting segment on F.Cu + a dangling stub segment.
 *  - Skewed differential pair: USB_D+ (25 mm) vs USB_D- (28 mm, +3 mm skew) on F.Cu.
 *  - Ground zone on B.Cu (unfilled initially, filled in polish).
 */
function writeTrappedRepairBoard(dir) {
  const pcbPath = path.join(dir, 'eval_trapped_repair.kicad_pcb');
  const proPath = path.join(dir, 'eval_trapped_repair.kicad_pro');

  const smdPad = (ref, x, y, netIdx, netName, layer = 'F.Cu') => `
  (footprint "Test:Pad"
    (layer "${layer}")
    (at ${x} ${y})
    (property "Reference" "${ref}" (at 0 -1.5 0) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.12))))
    (property "Value" "PAD" (at 0 1.5 0) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))
    (pad "1" smd rect (at 0 0) (size 0.9 0.9) (layers "${layer}") (net ${netIdx} "${netName}"))
  )`;

  const thPad = (ref, x, y, netIdx, netName) => `
  (footprint "Test:TH"
    (layer "F.Cu")
    (at ${x} ${y})
    (property "Reference" "${ref}" (at 0 -2.4 0) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.12))))
    (property "Value" "TH" (at 0 1.8 0) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))
    (pad "1" thru_hole circle (at 0 0) (size 1.4 1.4) (drill 0.7) (layers "*.Cu" "*.Mask") (net ${netIdx} "${netName}"))
  )`;

  const seg = (x1, y1, x2, y2, netIdx, layer = 'F.Cu', width = 0.25, locked = false) =>
    `  (segment (start ${x1} ${y1}) (end ${x2} ${y2}) (width ${width}) (layer "${layer}") (net ${netIdx})${locked ? ' (locked yes)' : ''})`;

  const pcb = `(kicad_pcb
  (version 20241229)
  (generator "kicad-pns-eval")
  (generator_version "10.0")
  (general (thickness 1.6))
  (paper "A4")
  (layers
    (0 "F.Cu" signal)
    (2 "B.Cu" signal)
    (44 "Edge.Cuts" user)
    (36 "B.SilkS" user)
    (37 "F.SilkS" user)
    (38 "B.Mask" user)
    (39 "F.Mask" user)
    (48 "B.Fab" user)
    (49 "F.Fab" user)
  )
  (setup
    (pad_to_mask_clearance 0.05)
    (pcbplotparams (layerselection 0x00010fc_ffffffff))
  )
  (net 0 "")
  (net 1 "NET_TRAPPED")
  (net 2 "NET_BLK_A")
  (net 3 "NET_BLK_B")
  (net 4 "NET_SHIELD")
  (net 5 "USB_D+")
  (net 6 "USB_D-")
  (net 7 "NET_SHORT_VICTIM")
  (net 8 "GND")

  (gr_rect (start 0 0) (end 70 50) (stroke (width 0.15) (type solid)) (fill none) (layer "Edge.Cuts"))

  ${smdPad('U1', 15, 15, 1, 'NET_TRAPPED', 'F.Cu')}
  ${smdPad('U2', 32, 15, 1, 'NET_TRAPPED', 'F.Cu')}

  ${thPad('BA1', 10, 8, 2, 'NET_BLK_A')}
  ${thPad('BA2', 10, 22, 2, 'NET_BLK_A')}
  ${seg(10, 8, 16.2, 8, 2, 'F.Cu')}
  ${seg(16.2, 8, 16.2, 13.3, 2, 'F.Cu')}
  ${seg(16.2, 13.3, 13.3, 13.3, 2, 'F.Cu')}
  ${seg(13.3, 13.3, 13.3, 16.7, 2, 'F.Cu')}
  ${seg(13.3, 16.7, 16.2, 16.7, 2, 'F.Cu')}
  ${seg(16.2, 16.7, 16.2, 22, 2, 'F.Cu')}
  ${seg(16.2, 22, 10, 22, 2, 'F.Cu')}

  ${thPad('BB1', 21, 10, 3, 'NET_BLK_B')}
  ${thPad('BB2', 21, 20, 3, 'NET_BLK_B')}
  ${seg(21, 10, 16.8, 13.0, 3, 'F.Cu')}
  ${seg(16.8, 13.0, 16.8, 17.0, 3, 'F.Cu')}
  ${seg(16.8, 17.0, 21, 20, 3, 'F.Cu')}

  (zone
    (net 0)
    (net_name "")
    (layers "F.Cu" "B.Cu")
    (hatch edge 0.5)
    (keepout (tracks allowed) (vias not_allowed) (pads allowed) (copperpour allowed) (footprints allowed))
    (polygon (pts (xy 12.2 12.2) (xy 17.6 12.2) (xy 17.6 17.8) (xy 12.2 17.8)))
  )

  ${thPad('DP1', 10, 34, 5, 'USB_D+')}
  ${thPad('DP2', 35, 34, 5, 'USB_D+')}
  ${thPad('DN1', 10, 36, 6, 'USB_D-')}
  ${thPad('DN2', 35, 36, 6, 'USB_D-')}
  ${seg(10, 34, 35, 34, 5, 'F.Cu', 0.25)}
  ${seg(10, 36, 20, 36, 6, 'F.Cu', 0.25)}
  ${seg(20, 36, 20, 37.5, 6, 'F.Cu', 0.25)}
  ${seg(20, 37.5, 25, 37.5, 6, 'F.Cu', 0.25)}
  ${seg(25, 37.5, 25, 36, 6, 'F.Cu', 0.25)}
  ${seg(25, 36, 35, 36, 6, 'F.Cu', 0.25)}

  ${thPad('SV1', 48, 12, 7, 'NET_SHORT_VICTIM')}
  ${thPad('SV2', 60, 12, 7, 'NET_SHORT_VICTIM')}
  ${thPad('G3', 54, 7, 8, 'GND')}
  ${seg(48, 12, 60, 12, 7, 'F.Cu', 0.25)}
  ${seg(54, 7, 54, 14, 8, 'F.Cu', 0.25)}
  ${seg(60, 12, 63, 15, 7, 'F.Cu', 0.25)}

  ${thPad('G1', 50, 35, 8, 'GND')}
  ${thPad('G2', 62, 35, 8, 'GND')}
  (zone
    (net 8)
    (net_name "GND")
    (layer "B.Cu")
    (hatch edge 0.5)
    (connect_pads (clearance 0.3))
    (min_thickness 0.25)
    (fill (thermal_gap 0.3) (thermal_bridge_width 0.4))
    (polygon (pts (xy 42 4) (xy 68 4) (xy 68 46) (xy 42 46)))
  )
)
`;

  const pro = {
    board: {
      design_settings: {
        rules: {
          min_clearance: 0.2,
          min_track_width: 0.2,
          min_via_diameter: 0.6,
          min_through_hole_diameter: 0.3,
          min_via_annular_width: 0.125,
          min_copper_edge_clearance: 0.3,
          min_hole_clearance: 0.25,
          min_hole_to_hole: 0.25,
        },
        defaults: {
          track_min_width: 0.2,
          via_min_size: 0.6,
          via_min_drill: 0.3,
        },
      },
    },
    net_settings: {
      classes: [
        {
          name: 'Default',
          clearance: 0.2,
          track_width: 0.25,
          via_diameter: 0.6,
          via_drill: 0.3,
          diff_pair_width: 0.25,
          diff_pair_gap: 0.25,
        },
      ],
    },
  };

  fs.writeFileSync(pcbPath, pcb, 'utf8');
  fs.writeFileSync(proPath, JSON.stringify(pro, null, 2), 'utf8');
  return { pcbPath, proPath };
}

function parseToolJson(res) {
  const textBlock = res.content.find((c) => c.type === 'text');
  assert.ok(textBlock, 'Expected a text content block in tool result');
  return JSON.parse(textBlock.text);
}

function runOfficialKicadDrc(boardPath, tmpDir) {
  const outJson = path.join(tmpDir, 'kicad_cli_drc.json');
  execFileSync(KICAD_CLI, ['pcb', 'drc', '--format', 'json', '--output', outJson, boardPath], {
    stdio: 'pipe',
  });
  const report = JSON.parse(fs.readFileSync(outJson, 'utf8'));
  const errors = (report.violations || []).filter((v) => v.severity === 'error');
  const warnings = (report.violations || []).filter((v) => v.severity === 'warning');
  const unconnected = report.unconnected_items || [];
  return { errors, warnings, unconnected };
}

async function runTests() {
  const tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), 'kicad-pns-mcp-e2e-'));
  const { pcbPath } = writeTrappedRepairBoard(tmpDir);
  const outPcbPath = path.join(tmpDir, 'eval_trapped_repaired.kicad_pcb');

  let elicitMode = 'decline';
  const elicitMessages = [];

  const transport = new StdioClientTransport({
    command: process.execPath,
    args: [MCP_ENTRY],
    env: { ...process.env, KICAD_PNS_BIN: ENGINE_BIN },
  });

  const client = new Client(
    { name: 'kicad-pns-eval-client', version: '1.0.0' },
    {
      capabilities: {
        elicitation: {},
      },
    }
  );

  client.setRequestHandler(ElicitRequestSchema, async (req) => {
    elicitMessages.push(req.params.message);
    if (elicitMode === 'accept') {
      return { action: 'accept', content: { confirm: true } };
    }
    return { action: 'decline' };
  });

  try {
    await client.connect(transport);
    console.log('[1] Connected to kicad-pns-mcp over stdio JSON-RPC');

    // --- 1. Tool surface & annotations ---
    const { tools } = await client.listTools();
    const names = tools.map((t) => t.name).sort();
    assert.deepEqual(names, [
      'pcb_pns_edit',
      'pcb_pns_inspect',
      'pcb_pns_open',
      'pcb_pns_polish',
      'pcb_pns_route',
      'pcb_pns_triage',
      'pcb_pns_tune',
    ]);
    const byName = Object.fromEntries(tools.map((t) => [t.name, t]));
    assert.equal(byName.pcb_pns_triage.annotations?.readOnlyHint, true);
    assert.equal(byName.pcb_pns_inspect.annotations?.readOnlyHint, true);
    assert.equal(byName.pcb_pns_edit.annotations?.destructiveHint, true);
    assert.equal(byName.pcb_pns_polish.execution?.taskSupport, 'optional');
    console.log('[2] Verified exact 7 pcb_pns_* tools, MCP annotations, and taskSupport=optional');

    // --- 2. Skills over MCP (Resources + Prompts) ---
    const { resources } = await client.listResources();
    assert.equal(resources.length, 3);
    for (const r of resources) {
      assert.match(r.uri, /^skill:\/\/kicad-pns\/pcb-.*\/SKILL\.md$/);
      const readRes = await client.readResource({ uri: r.uri });
      assert.ok(readRes.contents[0].text.includes('pcb_pns_'));
    }
    const { prompts } = await client.listPrompts();
    assert.equal(prompts.length, 3);
    const pRes = await client.getPrompt({ name: 'pcb-repair-opens' });
    assert.ok(pRes.messages[0].content.text.includes('Escalation Ladder'));
    console.log('[3] Verified 3 Skills exposed via MCP Resources (skill://) and Prompts');

    // --- 3. Load + Checkpoint + Elicitation overwrite guard ---
    const loadRes = parseToolJson(
      await client.callTool({
        name: 'pcb_pns_open',
        arguments: { action: 'load', board_path: pcbPath },
      })
    );
    assert.equal(loadRes.ok, true, `load failed: ${JSON.stringify(loadRes)}`);
    assert.equal(loadRes.unrouted_count, 3); // NET_TRAPPED + G3 + G1-G2 (unfilled zone)

    const ckptRes = parseToolJson(
      await client.callTool({
        name: 'pcb_pns_open',
        arguments: { action: 'checkpoint', name: 'initial' },
      })
    );
    assert.equal(ckptRes.name, 'initial');

    // Test in-place save overwrite with elicitation DECLINED
    elicitMode = 'decline';
    const saveDenied = await client.callTool({
      name: 'pcb_pns_open',
      arguments: { action: 'save' },
    });
    assert.equal(saveDenied.isError, true);
    assert.equal(elicitMessages.length, 1);
    assert.match(elicitMessages[0], /Overwrite/);
    console.log('[4] Verified load, named checkpoint, and MCP Elicitation in-place overwrite guard');

    // --- 4. Triage (concise mode + skewed diff pair hint + DRC + opens) ---
    const triage = parseToolJson(
      await client.callTool({
        name: 'pcb_pns_triage',
        arguments: { response_format: 'concise', limit: 10 },
      })
    );
    assert.equal(triage.ok, true);
    assert.equal(triage.summary.unrouted_count, 3);
    assert.ok(triage.summary.drc_errors >= 1, `Expected injected short DRC error, got: ${JSON.stringify(triage.summary)} ${JSON.stringify(triage.drc_issues)}`);
    assert.equal(triage.polish_hints.unfilled_zones, 1);
    assert.equal(triage.polish_hints.skewed_diff_pairs.length, 1);
    assert.ok(triage.polish_hints.skewed_diff_pairs[0].skew_mm >= 2.9);
    const trappedOpen = triage.opens.find((o) => o.net === 'NET_TRAPPED');
    assert.ok(trappedOpen, 'Expected NET_TRAPPED in opens');
    console.log(
      `[5] Triage concise payload=${JSON.stringify(triage).length} chars, opens=${triage.opens.length}, drc_errors=${triage.summary.drc_errors}, skewed_pairs=${triage.polish_hints.skewed_diff_pairs.length}`
    );

    // --- 5. Inspect trapped open WITH Cairo PNG render (verify min-cut blockers + image/png block!) ---
    const inspRaw = await client.callTool({
      name: 'pcb_pns_inspect',
      arguments: { open_id: trappedOpen.open_id, render_image: true },
    });
    const inspJson = parseToolJson(inspRaw);
    const imgBlock = inspRaw.content.find((c) => c.type === 'image');
    assert.ok(imgBlock, 'Expected native MCP image content block');
    assert.equal(imgBlock.mimeType, 'image/png');
    const pngBytes = Buffer.from(imgBlock.data, 'base64');
    assert.equal(pngBytes.subarray(0, 4).toString('hex'), '89504e47', 'Valid PNG magic header');
    if (fs.existsSync(SCRATCH_DIR)) {
      fs.writeFileSync(path.join(SCRATCH_DIR, 'eval_trapped_open.png'), pngBytes);
    }

    assert.equal(inspJson.analysis.free_path_found, false, 'Trapped pocket should have no 0-crossing path');
    assert.equal(inspJson.analysis.min_cut_found, true, 'Min-cut analyzer should find crossing blockers');
    assert.ok(inspJson.analysis.min_cut_nets.length >= 1, 'Expected min_cut_nets');
    console.log(
      `[6] Inspect trapped open: free_path=false, min_cut_nets=${JSON.stringify(inspJson.analysis.min_cut_nets)}, blockers=${inspJson.analysis.blockers.map((b) => `${b.handle}(${b.net})`).join(', ')}, PNG=${pngBytes.length} bytes`
    );

    // --- 6. Guarded failure rollback (walkaround without displacement) + Atomic swap-route ---
    const failRoute = parseToolJson(
      await client.callTool({
        name: 'pcb_pns_route',
        arguments: { open_id: trappedOpen.open_id, mode: 'walkaround', guard_regression: true },
      })
    );
    assert.equal(failRoute.success, false);
    assert.equal(failRoute.rolled_back, true);
    assert.ok(failRoute.min_cut_nets.length >= 1);
    assert.ok(failRoute.suggestion.includes('displace_nets'));

    // Also test locked-item protection + elicitation!
    const blockerNet = inspJson.analysis.min_cut_nets[0];
    await client.callTool({
      name: 'pcb_pns_edit',
      arguments: { action: 'lock', nets: [blockerNet] },
    });
    elicitMode = 'decline';
    const lockRefused = parseToolJson(
      await client.callTool({
        name: 'pcb_pns_route',
        arguments: { open_id: trappedOpen.open_id, displace_nets: inspJson.analysis.min_cut_nets },
      })
    );
    assert.equal(lockRefused.success, false);
    assert.equal(lockRefused.error_code, 'LOCKED_ITEMS');
    assert.ok(elicitMessages.some((m) => m.includes('locked items')));

    // Unlock and run real atomic swap-route!
    await client.callTool({
      name: 'pcb_pns_edit',
      arguments: { action: 'unlock', nets: [blockerNet] },
    });
    const swapRes = parseToolJson(
      await client.callTool({
        name: 'pcb_pns_route',
        arguments: {
          open_id: trappedOpen.open_id,
          displace_nets: inspJson.analysis.min_cut_nets,
          guard_regression: true,
        },
      })
    );
    assert.equal(swapRes.success, true, `Expected atomic swap-route to succeed: ${JSON.stringify(swapRes)}`);
    assert.equal(swapRes.unrouted_delta, -1);
    assert.deepEqual(swapRes.restored_nets, inspJson.analysis.min_cut_nets);
    console.log(
      `[7] Atomic swap-route SUCCEEDED: displaced=${JSON.stringify(swapRes.displaced_nets)}, restored=${JSON.stringify(swapRes.restored_nets)}, unrouted ${swapRes.unrouted_before}->${swapRes.unrouted_after}`
    );

    // --- 7. Inspect DRC short WITH Cairo PNG + surgical handle ripup ---
    const triage2 = parseToolJson(
      await client.callTool({
        name: 'pcb_pns_triage',
        arguments: { only_errors: true },
      })
    );
    const shortDrc = triage2.drc_issues.find(
      (d) => d.type === 'shorting_items' || d.type === 'tracks_crossing'
    );
    assert.ok(shortDrc, `Expected shorting/crossing DRC, got: ${JSON.stringify(triage2.drc_issues)}`);

    const drcInspRaw = await client.callTool({
      name: 'pcb_pns_inspect',
      arguments: { drc_id: shortDrc.drc_id, render_image: true },
    });
    const drcInsp = parseToolJson(drcInspRaw);
    const drcImg = drcInspRaw.content.find((c) => c.type === 'image');
    assert.ok(drcImg);
    if (fs.existsSync(SCRATCH_DIR)) {
      fs.writeFileSync(
        path.join(SCRATCH_DIR, 'eval_drc_short.png'),
        Buffer.from(drcImg.data, 'base64')
      );
    }

    const gndShortSeg = drcInsp.involved_items.find((it) => it.net === 'GND');
    assert.ok(gndShortSeg, 'Expected GND offending segment handle in DRC inspect');
    const ripRes = parseToolJson(
      await client.callTool({
        name: 'pcb_pns_edit',
        arguments: { action: 'ripup', handle: gndShortSeg.handle },
      })
    );
    assert.equal(ripRes.removed_count, 1);
    console.log(`[8] DRC short inspected (PNG saved) & cleared by ripping handle ${gndShortSeg.handle}`);

    // --- 8. Diff-pair skew tuning via short handle ---
    const dpInsp = parseToolJson(
      await client.callTool({
        name: 'pcb_pns_inspect',
        arguments: { net: 'USB_D+' },
      })
    );
    assert.ok(dpInsp.diff_pair.abs_skew_mm >= 2.9);
    const dpSeg = dpInsp.items.find((it) => it.kind === 'segment');
    assert.ok(dpSeg, 'Expected USB_D+ segment handle');

    const tuneRes = parseToolJson(
      await client.callTool({
        name: 'pcb_pns_tune',
        arguments: {
          mode: 'diff_pair_skew',
          handle: dpSeg.handle,
          target_skew_mm: 0,
        },
      })
    );
    assert.equal(tuneRes.success, true);
    assert.equal(tuneRes.tuning_status, 'tuned');

    const dpAfter = parseToolJson(
      await client.callTool({
        name: 'pcb_pns_inspect',
        arguments: { net: 'USB_D+' },
      })
    );
    assert.ok(
      dpAfter.diff_pair.abs_skew_mm < 0.05,
      `Expected tuned skew < 0.05 mm, got ${dpAfter.diff_pair.abs_skew_mm}`
    );
    // Lock tuned diff pair before polish so optimizer keeps meanders!
    await client.callTool({
      name: 'pcb_pns_edit',
      arguments: { action: 'lock', nets: ['USB_D+', 'USB_D-'] },
    });
    console.log(
      `[9] Tuned USB_D+/USB_D- via handle ${dpSeg.handle}: skew ${dpInsp.diff_pair.abs_skew_mm}mm -> ${dpAfter.diff_pair.abs_skew_mm}mm`
    );

    // --- 9. MCP Tasks async invocation of pcb_pns_polish ---
    const polishTaskStream = client.experimental.tasks.callToolStream(
      {
        name: 'pcb_pns_polish',
        arguments: { optimize_tracks: true, cleanup_tracks: true, fill_zones: true, run_drc: true },
      },
      undefined,
      { task: { ttl: 60_000 } }
    );
    let sawTaskCreated = false;
    let polishFinal = null;
    for await (const msg of polishTaskStream) {
      if (msg.type === 'taskCreated') sawTaskCreated = true;
      if (msg.type === 'result') polishFinal = parseToolJson(msg.result);
    }
    assert.equal(sawTaskCreated, true, 'Expected MCP Task creation event');
    assert.ok(polishFinal && polishFinal.ok, 'Expected completed polish result from MCP Task');
    assert.equal(polishFinal.unrouted_after, 0);
    assert.equal(polishFinal.drc_errors, 0);
    assert.equal(polishFinal.filled_zones, 1);
    console.log(
      `[10] MCP Tasks pcb_pns_polish completed: cleanup=${polishFinal.cleanup_actions}, filled_zones=${polishFinal.filled_zones}, unrouted=${polishFinal.unrouted_after}, drc_errors=${polishFinal.drc_errors}`
    );

    // --- 10. Save to new path + official KiCad 10.0.4 kicad-cli DRC verification ---
    const saveRes = parseToolJson(
      await client.callTool({
        name: 'pcb_pns_open',
        arguments: { action: 'save', output_path: outPcbPath },
      })
    );
    assert.equal(saveRes.ok, true);

    const cliDrc = runOfficialKicadDrc(outPcbPath, tmpDir);
    assert.equal(
      cliDrc.errors.length,
      0,
      `kicad-cli reported errors: ${JSON.stringify(cliDrc.errors)}`
    );
    assert.equal(
      cliDrc.unconnected.length,
      0,
      `kicad-cli reported unconnected: ${JSON.stringify(cliDrc.unconnected)}`
    );
    console.log(
      `[11] Official KiCad 10.0.4 kicad-cli pcb drc: errors=${cliDrc.errors.length}, warnings=${cliDrc.warnings.length}, unconnected=${cliDrc.unconnected.length}`
    );
    console.log('\nALL 11 END-TO-END MCP CHECKS PASSED!');
  } finally {
    await client.close();
    fs.rmSync(tmpDir, { recursive: true, force: true });
  }
}

runTests().catch((err) => {
  console.error('MCP E2E TEST FAILED:', err);
  process.exit(1);
});
