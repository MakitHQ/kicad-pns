#!/usr/bin/env node
/**
 * Auditable MCP Agent Driver for Real-Board Hard-Open Repair Testing.
 *
 * Modes:
 *   1. setup <boardName> <workDir>
 *        Copies the demo board (+ .kicad_pro/.kicad_dru), runs the exact same
 *        4-net ripup + fixed-rule script pass as real_boards_eval.mjs, and saves
 *        the post-script board (the exact hard opens left behind) + baseline DRC.
 *   2. batch <workDir> <actionsJson>
 *        Starts a real kicad-pns-mcp server, loads <workDir>/work.kicad_pcb,
 *        executes a JSON array of { tool, args } strictly through MCP tools,
 *        saves any MCP image/png content blocks to <workDir>/img_<n>.png,
 *        logs call count / payload bytes to <workDir>/mcp_log.jsonl,
 *        and saves <workDir>/work.kicad_pcb if any mutating tool succeeded.
 *   3. verify <workDir>
 *        Runs official KiCad 10.0.4 kicad-cli pcb drc on <workDir>/work.kicad_pcb
 *        and compares against baseline DRC.
 */

import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { Client } from '../mcp/node_modules/@modelcontextprotocol/sdk/dist/esm/client/index.js';
import { StdioClientTransport } from '../mcp/node_modules/@modelcontextprotocol/sdk/dist/esm/client/stdio.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const REPO_ROOT = path.resolve(__dirname, '..');
const MCP_ENTRY = path.join(REPO_ROOT, 'mcp', 'dist', 'index.js');
const ENGINE_BIN =
  process.env.KICAD_PNS_BIN ||
  path.join(REPO_ROOT, 'dist', 'kicad-pns-macos-arm64', 'bin', 'kicad-pns');
const KICAD_CLI = '/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli';
const DEMOS_DIR = path.join(REPO_ROOT, 'third_party', 'kicad', 'demos');

const BOARD_SPECS = {
  StickHub: { split: 'dev', rel: 'stickhub/StickHub.kicad_pcb', minSegs: 4, maxSegs: 16 },
  pic_programmer: { split: 'dev', rel: 'pic_programmer/pic_programmer.kicad_pcb', minSegs: 4, maxSegs: 16 },
  video: { split: 'held-out', rel: 'video/video.kicad_pcb', minSegs: 4, maxSegs: 16 },
  CM5_MINIMA_3: { split: 'held-out', rel: 'cm5_minima/CM5_MINIMA_3.kicad_pcb', minSegs: 4, maxSegs: 18 },
};

function runKicadCliDrc(boardPath, outJson) {
  execFileSync(KICAD_CLI, ['pcb', 'drc', '--format', 'json', '--output', outJson, boardPath], {
    stdio: 'pipe',
  });
  const d = JSON.parse(fs.readFileSync(outJson, 'utf8'));
  const errors = (d.violations || []).filter((v) => v.severity === 'error');
  const warnings = (d.violations || []).filter((v) => v.severity === 'warning');
  const unconnected = d.unconnected_items || [];
  const errTypes = {};
  for (const e of errors) errTypes[e.type] = (errTypes[e.type] || 0) + 1;
  return { errors: errors.length, warnings: warnings.length, unconnected: unconnected.length, errTypes };
}

function pickNets(boardPath, minSegs, maxSegs) {
  const req =
    JSON.stringify({ cmd: 'load', board: boardPath }) +
    '\n' +
    JSON.stringify({ cmd: 'measure_net' }) +
    '\n';
  const lines = execFileSync(ENGINE_BIN, ['serve'], { input: req, encoding: 'utf8' })
    .trim()
    .split('\n')
    .map((l) => JSON.parse(l));
  const nets = (lines[1].nets || []).filter((n) => {
    const nm = n.net || '';
    if (!nm || nm.startsWith('unconnected-')) return false;
    const u = nm.toUpperCase();
    if (
      u.includes('GND') || u.includes('VCC') || u.includes('VDD') ||
      u.includes('3V3') || u.includes('5V') || u.includes('1V8') ||
      u.includes('VBUS') || u.includes('PWR') || u.startsWith('+')
    ) return false;
    return n.segments >= minSegs && n.segments <= maxSegs;
  });
  const stride = Math.max(1, Math.floor(nets.length / 4));
  const picked = [];
  for (let i = 0; i < nets.length && picked.length < 4; i += stride) picked.push(nets[i].net);
  return picked;
}

async function withMcpClient(fn) {
  const transport = new StdioClientTransport({
    command: process.execPath,
    args: [MCP_ENTRY],
    env: { ...process.env, KICAD_PNS_BIN: ENGINE_BIN },
  });
  const client = new Client({ name: 'agent-repair-driver', version: '1.0.0' });
  await client.connect(transport);
  try {
    return await fn(client);
  } finally {
    await client.close();
  }
}

async function cmdSetup(boardName, workDir) {
  const spec = BOARD_SPECS[boardName];
  if (!spec) throw new Error(`Unknown board: ${boardName}`);
  fs.mkdirSync(workDir, { recursive: true });

  const srcBoard = path.join(DEMOS_DIR, spec.rel);
  const srcDir = path.dirname(srcBoard);
  const base = path.basename(srcBoard, '.kicad_pcb');
  const workBoard = path.join(workDir, 'work.kicad_pcb');

  fs.copyFileSync(srcBoard, workBoard);
  for (const ext of ['.kicad_pro', '.kicad_dru']) {
    const s = path.join(srcDir, base + ext);
    if (fs.existsSync(s)) fs.copyFileSync(s, path.join(workDir, 'work' + ext));
  }

  const baselineDrc = runKicadCliDrc(workBoard, path.join(workDir, 'drc_baseline.json'));
  const rippedNets = pickNets(workBoard, spec.minSegs, spec.maxSegs);

  const summary = await withMcpClient(async (client) => {
    const call = async (name, args) => {
      const r = await client.callTool({ name, arguments: args });
      const tb = r.content.find((c) => c.type === 'text');
      return tb ? JSON.parse(tb.text) : {};
    };
    const loaded = await call('pcb_pns_open', { action: 'load', board_path: workBoard });
    await call('pcb_pns_edit', { action: 'ripup', nets: rippedNets });
    const initTri = await call('pcb_pns_triage', { response_format: 'concise', limit: 30 });
    const initialOpens = initTri.summary.unrouted_count;

    // Run the exact same fixed-rule pass so we start from the remaining stubborn opens
    const failed = new Set();
    let iters = Math.max(12, initialOpens * 3);
    while (iters-- > 0) {
      const tri = await call('pcb_pns_triage', { response_format: 'concise', limit: 30 });
      if (!tri.opens?.length) break;
      const cand = tri.opens.find((o) => !failed.has(`${o.net}|${o.from}|${o.to}`));
      if (!cand) break;
      const key = `${cand.net}|${cand.from}|${cand.to}`;
      const insp = await call('pcb_pns_inspect', { open_id: cand.open_id, render_image: false });
      let ok = false;
      if (insp.analysis?.free_path_found) {
        ok = (await call('pcb_pns_route', { open_id: cand.open_id, mode: 'shove', guard_regression: true })).success === true;
      }
      const swappable = [...new Set((insp.analysis?.blockers || []).filter((b) => !b.locked && b.net && (b.net_segments ?? 0) < 35).map((b) => b.net))];
      if (!ok && swappable.length > 0 && swappable.length <= 3) {
        ok = (await call('pcb_pns_route', { open_id: cand.open_id, displace_nets: swappable, guard_regression: true })).success === true;
      }
      if (!ok) {
        ok = (await call('pcb_pns_route', { open_id: cand.open_id, mode: 'shove', guard_regression: true })).success === true;
      }
      if (!ok) failed.add(key);
    }

    const postTri = await call('pcb_pns_triage', { response_format: 'concise', limit: 30 });
    await call('pcb_pns_open', { action: 'save', output_path: workBoard, allow_overwrite: true });
    // Also save a backup right before agent intervention
    fs.copyFileSync(workBoard, path.join(workDir, 'post_script_backup.kicad_pcb'));
    return {
      board: boardName,
      split: spec.split,
      layers: loaded.copper_layers,
      rippedNets,
      baselineDrc,
      initialOpens,
      afterScriptOpens: postTri.summary.unrouted_count,
      remainingOpens: postTri.opens,
    };
  });

  fs.writeFileSync(path.join(workDir, 'meta.json'), JSON.stringify(summary, null, 2));
  console.log(JSON.stringify(summary, null, 2));
}

async function cmdBatch(workDir, actionsJson) {
  const actions = JSON.parse(actionsJson);
  const workBoard = path.join(workDir, 'work.kicad_pcb');
  const logFile = path.join(workDir, 'mcp_log.jsonl');
  const MUTATING = new Set(['pcb_pns_route', 'pcb_pns_edit', 'pcb_pns_tune', 'pcb_pns_polish']);

  let imgCounter = fs.readdirSync(workDir).filter((f) => f.startsWith('img_') && f.endsWith('.png')).length;

  await withMcpClient(async (client) => {
    await client.callTool({ name: 'pcb_pns_open', arguments: { action: 'load', board_path: workBoard } });
    let mutated = false;
    const outputs = [];

    for (const step of actions) {
      const t0 = Date.now();
      const res = await client.callTool({ name: step.tool, arguments: step.args || {} });
      const ms = Date.now() - t0;
      const tb = res.content.find((c) => c.type === 'text');
      const ib = res.content.find((c) => c.type === 'image');
      let parsed = tb ? JSON.parse(tb.text) : {};
      let imgPath = null;
      if (ib) {
        imgCounter++;
        imgPath = path.join(workDir, `img_${imgCounter}.png`);
        fs.writeFileSync(imgPath, Buffer.from(ib.data, 'base64'));
      }
      if (MUTATING.has(step.tool) && parsed.ok !== false) mutated = true;
      fs.appendFileSync(
        logFile,
        JSON.stringify({
          tool: step.tool,
          args: step.args || {},
          ms,
          textChars: tb ? tb.text.length : 0,
          hasImage: !!ib,
          ok: parsed.ok ?? !res.isError,
          success: parsed.success,
        }) + '\n'
      );
      outputs.push({ tool: step.tool, result: parsed, image_path: imgPath });
    }

    if (mutated) {
      await client.callTool({
        name: 'pcb_pns_open',
        arguments: { action: 'save', output_path: workBoard, allow_overwrite: true },
      });
    }
    console.log(JSON.stringify(outputs, null, 2));
  });
}

function cmdVerify(workDir) {
  const workBoard = path.join(workDir, 'work.kicad_pcb');
  const meta = JSON.parse(fs.readFileSync(path.join(workDir, 'meta.json'), 'utf8'));
  const finalDrc = runKicadCliDrc(workBoard, path.join(workDir, 'drc_final.json'));
  const logLines = fs.existsSync(path.join(workDir, 'mcp_log.jsonl'))
    ? fs.readFileSync(path.join(workDir, 'mcp_log.jsonl'), 'utf8').trim().split('\n').filter(Boolean).map((l) => JSON.parse(l))
    : [];
  const totalCalls = logLines.length;
  const totalKb = (logLines.reduce((s, r) => s + (r.textChars || 0), 0) / 1024).toFixed(1);
  const totalImages = logLines.filter((r) => r.hasImage).length;

  console.log(
    JSON.stringify(
      {
        board: meta.board,
        split: meta.split,
        layers: meta.layers,
        initialOpens: meta.initialOpens,
        afterScriptOpens: meta.afterScriptOpens,
        finalUnrouted: finalDrc.unconnected,
        baselineDrcErrors: meta.baselineDrc.errors,
        finalDrcErrors: finalDrc.errors,
        drcDelta: finalDrc.errors - meta.baselineDrc.errors,
        errTypes: finalDrc.errTypes,
        agentCalls: totalCalls,
        agentTextKb: Number(totalKb),
        agentImages: totalImages,
      },
      null,
      2
    )
  );
}

const [, , mode, a1, a2] = process.argv;
if (mode === 'setup') await cmdSetup(a1, a2);
else if (mode === 'batch') await cmdBatch(a1, a2);
else if (mode === 'verify') cmdVerify(a1);
else {
  console.error('Usage: mcp_agent_driver.mjs <setup|batch|verify> ...');
  process.exit(1);
}
