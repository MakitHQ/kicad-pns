#!/usr/bin/env node
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { McpServer } from '@modelcontextprotocol/sdk/server/mcp.js';
import { StdioServerTransport } from '@modelcontextprotocol/sdk/server/stdio.js';
import { InMemoryTaskStore } from '@modelcontextprotocol/sdk/experimental/tasks/stores/in-memory.js';
import type { CallToolResult } from '@modelcontextprotocol/sdk/types.js';
import { z } from 'zod';

import { KicadPnsEngineClient, type EngineResponse } from './engine-client.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const REPO_ROOT = path.resolve(__dirname, '..', '..');
const SKILLS_DIR = path.join(REPO_ROOT, 'skills');
const MAX_TEXT_CHARS = 24_000;

interface SkillSpec {
  id: string;
  title: string;
  description: string;
  filePath: string;
}

const SKILLS: SkillSpec[] = [
  {
    id: 'pcb-repair-opens',
    title: 'PCB Repair: Stubborn Opens',
    description:
      'Step-by-step playbook for finishing remaining unrouted connections after autorouting using min-cut blocker analysis, atomic swap-routing, and zoomed visual inspection.',
    filePath: path.join(SKILLS_DIR, 'pcb-repair-opens', 'SKILL.md'),
  },
  {
    id: 'pcb-fix-drc',
    title: 'PCB Repair: DRC Violations',
    description:
      'Playbook for diagnosing and clearing KiCad 10 DRC errors (clearances, shorts, dangling tracks/vias, hole/edge clearance, stale zones) without connectivity regressions.',
    filePath: path.join(SKILLS_DIR, 'pcb-fix-drc', 'SKILL.md'),
  },
  {
    id: 'pcb-polish-highspeed',
    title: 'PCB Polish: Diff Pairs & Tuning',
    description:
      'Playbook for fixing split differential pairs, meander skew/length tuning, locking critical nets, and running final track optimization and zone fill.',
    filePath: path.join(SKILLS_DIR, 'pcb-polish-highspeed', 'SKILL.md'),
  },
];

function formatJsonResult(data: unknown, steeringHint?: string): string {
  const raw = JSON.stringify(data, null, 2);
  if (raw.length <= MAX_TEXT_CHARS) {
    return raw;
  }
  const hint =
    steeringHint ??
    'Output truncated to protect context budget. Re-run with response_format="concise", smaller limit, or a narrower net_filter / bbox_mm.';
  const compact = JSON.stringify(data);
  if (compact.length <= MAX_TEXT_CHARS) {
    return compact;
  }
  const preview = compact.slice(0, MAX_TEXT_CHARS - 400);
  return JSON.stringify(
    {
      ok: true,
      truncated: true,
      original_chars: compact.length,
      steering_hint: hint,
      preview,
    },
    null,
    2
  );
}

function makeErrorResult(message: string, suggestion?: string): CallToolResult {
  const payload: Record<string, unknown> = { ok: false, error: message };
  if (suggestion) {
    payload.suggestion = suggestion;
  }
  return {
    isError: true,
    content: [{ type: 'text', text: JSON.stringify(payload, null, 2) }],
  };
}

function assertEngineOk(res: EngineResponse, suggestion?: string): CallToolResult | null {
  if (!res.ok) {
    return makeErrorResult(
      typeof res.error === 'string' ? res.error : 'kicad-pns engine returned an error',
      suggestion
    );
  }
  return null;
}

async function tryConfirmWithUser(
  server: McpServer,
  message: string
): Promise<'accepted' | 'declined' | 'unsupported'> {
  const caps = server.server.getClientCapabilities();
  if (!caps?.elicitation) {
    return 'unsupported';
  }
  try {
    const result = await server.server.elicitInput({
      mode: 'form',
      message,
      requestedSchema: {
        type: 'object',
        properties: {
          confirm: {
            type: 'boolean',
            title: 'Confirm action',
            description: 'Approve this operation on the PCB?',
            default: false,
          },
        },
        required: ['confirm'],
      },
    });
    if (result.action === 'accept' && result.content?.confirm === true) {
      return 'accepted';
    }
    return 'declined';
  } catch {
    return 'unsupported';
  }
}

const AnchorSchema = z
  .union([
    z.string().describe('Pad ref.pin (e.g. "U3.12") or short copper handle ("S42", "V7")'),
    z
      .tuple([z.number(), z.number()])
      .describe('[x_mm, y_mm] coordinates in millimeters'),
    z
      .tuple([z.number(), z.number(), z.string()])
      .describe('[x_mm, y_mm, layer] e.g. [45.2, 30.1, "F.Cu"]'),
  ])
  .describe('Pad ("U3.12"), track/via handle ("S42"/"V7"), or [x_mm, y_mm, layer?]');

const BboxMmSchema = z
  .tuple([z.number(), z.number(), z.number(), z.number()])
  .describe('[min_x_mm, min_y_mm, max_x_mm, max_y_mm] in millimeters');

const ResponseFormatSchema = z
  .enum(['concise', 'detailed'])
  .default('concise')
  .describe('Use "concise" (default) for compact summaries; "detailed" for full coordinates and lists');

export function createKicadPnsMcpServer(engine?: KicadPnsEngineClient): {
  server: McpServer;
  engine: KicadPnsEngineClient;
} {
  const client = engine ?? new KicadPnsEngineClient();
  const taskStore = new InMemoryTaskStore();

  const server = new McpServer(
    {
      name: 'kicad-pns',
      version: '0.2.0',
    },
    {
      taskStore,
      capabilities: {
        tools: {},
        resources: {},
        prompts: {},
        tasks: {
          list: {},
          cancel: {},
          requests: {
            tools: {
              call: {},
            },
          },
        },
      },
      instructions:
        'KiCad 10.0.4 headless Push-and-Shove (PNS) PCB repair workbench. ' +
        'Start by loading a board with pcb_pns_open, then call pcb_pns_triage to inspect prioritized opens (OPEN_i) and DRC errors (DRC_i). ' +
        'Load the on-demand skills (skill://kicad-pns/pcb-repair-opens/SKILL.md, pcb-fix-drc, pcb-polish-highspeed) for detailed repair playbooks. ' +
        'All linear units are millimeters (_mm). Use short handles (OPEN_i, DRC_i, S_i, V_i, "U3.12") returned by triage/inspect.',
    }
  );

  // -------------------------------------------------------------------------
  // Expose 3 focused Skills over MCP (both Resources and Prompts for broad client support)
  // -------------------------------------------------------------------------
  for (const skill of SKILLS) {
    const uri = `skill://kicad-pns/${skill.id}/SKILL.md`;
    server.registerResource(
      skill.id,
      uri,
      {
        title: skill.title,
        description: skill.description,
        mimeType: 'text/markdown',
      },
      async () => {
        const text = fs.existsSync(skill.filePath)
          ? fs.readFileSync(skill.filePath, 'utf8')
          : `# ${skill.title}\nSkill file missing at ${skill.filePath}`;
        return {
          contents: [
            {
              uri,
              mimeType: 'text/markdown',
              text,
            },
          ],
        };
      }
    );

    server.registerPrompt(
      skill.id,
      {
        title: skill.title,
        description: skill.description,
      },
      async () => {
        const text = fs.existsSync(skill.filePath)
          ? fs.readFileSync(skill.filePath, 'utf8')
          : `# ${skill.title}\nSkill file missing at ${skill.filePath}`;
        return {
          description: skill.description,
          messages: [
            {
              role: 'user',
              content: { type: 'text', text },
            },
          ],
        };
      }
    );
  }

  // -------------------------------------------------------------------------
  // Tool 1: pcb_pns_open (load / save / checkpoint / rollback / list_checkpoints)
  // -------------------------------------------------------------------------
  server.registerTool(
    'pcb_pns_open',
    {
      title: 'Load, Save, or Checkpoint PCB',
      description:
        'Manage the active KiCad (.kicad_pcb) session: load a board, save to disk, or manage named in-memory rollback checkpoints. ' +
        'Saving to a new output_path is safe; overwriting the originally loaded file requires allow_overwrite=true or user confirmation.',
      inputSchema: {
        action: z
          .enum([
            'load',
            'save',
            'checkpoint',
            'rollback',
            'release_checkpoint',
            'list_checkpoints',
          ])
          .describe('Session lifecycle action to perform'),
        board_path: z
          .string()
          .optional()
          .describe('Absolute path to .kicad_pcb file (required for action="load")'),
        project_path: z
          .string()
          .optional()
          .describe('Optional .kicad_pro path (auto-detected beside board_path when omitted)'),
        rules_path: z
          .string()
          .optional()
          .describe('Optional .kicad_dru custom rules path (auto-detected beside board_path when omitted)'),
        output_path: z
          .string()
          .optional()
          .describe('Destination .kicad_pcb path for action="save"'),
        allow_overwrite: z
          .boolean()
          .optional()
          .describe('Set true to allow overwriting the original loaded board file in place'),
        name: z
          .string()
          .optional()
          .describe('Human-readable checkpoint name (e.g. "before_usb_fix") for checkpoint/rollback/release'),
        checkpoint_id: z
          .number()
          .int()
          .optional()
          .describe('Numeric checkpoint ID for rollback/release when not using name'),
        release: z
          .boolean()
          .optional()
          .describe('If true on rollback, also release the checkpoint after restoring'),
      },
      annotations: {
        readOnlyHint: false,
        destructiveHint: false,
        idempotentHint: false,
        openWorldHint: false,
      },
    },
    async (args) => {
      try {
        if (args.action === 'load') {
          if (!args.board_path) {
            return makeErrorResult(
              'action="load" requires board_path.',
              'Pass the absolute path to a .kicad_pcb file in board_path.'
            );
          }
          const params: Record<string, unknown> = { board: args.board_path };
          if (args.project_path) params.project = args.project_path;
          if (args.rules_path) params.rules = args.rules_path;
          const res = await client.call('load', params);
          const err = assertEngineOk(res, 'Verify that board_path exists and is a valid KiCad PCB file.');
          if (err) return err;
          client.setLoadedBoardPath(path.resolve(args.board_path));
          return { content: [{ type: 'text', text: formatJsonResult(res) }] };
        }

        if (args.action === 'save') {
          const loaded = client.getLoadedBoardPath();
          const target = args.output_path ? path.resolve(args.output_path) : loaded;
          if (!target) {
            return makeErrorResult(
              'No board loaded or output_path specified.',
              'Call pcb_pns_open(action="load", board_path=...) first.'
            );
          }
          const isInPlaceOverwrite = loaded !== null && path.resolve(target) === path.resolve(loaded);
          if (isInPlaceOverwrite && !args.allow_overwrite) {
            const verdict = await tryConfirmWithUser(
              server,
              `Overwrite the source PCB file in place?\n${target}`
            );
            if (verdict !== 'accepted') {
              return makeErrorResult(
                `Refused to overwrite source file in place: ${target}`,
                'Provide a distinct output_path (recommended), or re-call with allow_overwrite=true after confirming with the user.'
              );
            }
          }
          const res = await client.call('save', { output: target });
          const err = assertEngineOk(res);
          if (err) return err;
          return { content: [{ type: 'text', text: formatJsonResult(res) }] };
        }

        if (args.action === 'checkpoint') {
          const params: Record<string, unknown> = {};
          if (args.name) params.name = args.name;
          const res = await client.call('checkpoint', params);
          const err = assertEngineOk(res);
          if (err) return err;
          return { content: [{ type: 'text', text: formatJsonResult(res) }] };
        }

        if (args.action === 'rollback') {
          const params: Record<string, unknown> = {};
          if (args.name) params.name = args.name;
          if (args.checkpoint_id !== undefined) params.checkpoint_id = args.checkpoint_id;
          if (args.release !== undefined) params.release = args.release;
          const res = await client.call('rollback', params);
          const err = assertEngineOk(
            res,
            'Call pcb_pns_open(action="list_checkpoints") to see active checkpoints.'
          );
          if (err) return err;
          return { content: [{ type: 'text', text: formatJsonResult(res) }] };
        }

        if (args.action === 'release_checkpoint') {
          const params: Record<string, unknown> = {};
          if (args.name) params.name = args.name;
          if (args.checkpoint_id !== undefined) params.checkpoint_id = args.checkpoint_id;
          const res = await client.call('release_checkpoint', params);
          const err = assertEngineOk(res);
          if (err) return err;
          return { content: [{ type: 'text', text: formatJsonResult(res) }] };
        }

        const res = await client.call('list_checkpoints');
        const err = assertEngineOk(res);
        if (err) return err;
        return { content: [{ type: 'text', text: formatJsonResult(res) }] };
      } catch (e) {
        return makeErrorResult(e instanceof Error ? e.message : String(e));
      }
    }
  );

  // -------------------------------------------------------------------------
  // Tool 2: pcb_pns_triage (readOnly)
  // -------------------------------------------------------------------------
  server.registerTool(
    'pcb_pns_triage',
    {
      title: 'Triage Board Opens, DRC, and Polish Hints',
      description:
        'Scan the loaded board and return a compact prioritized repair queue: unrouted connections (OPEN_0..), grouped KiCad 10 DRC violations (DRC_0..), and polish hints (stale/unfilled zones, skewed diff pairs, high-via nets). ' +
        'Call this first after loading a board and again after edits to refresh OPEN_i / DRC_i handles.',
      inputSchema: {
        response_format: ResponseFormatSchema,
        only_errors: z
          .boolean()
          .default(false)
          .describe('If true, exclude DRC warnings and show only DRC errors'),
        net_filter: z
          .string()
          .optional()
          .describe('Substring filter on net names to narrow opens and DRC issues'),
        limit: z
          .number()
          .int()
          .min(1)
          .max(50)
          .default(15)
          .describe('Maximum opens and DRC items to return per page (default 15)'),
        offset: z
          .number()
          .int()
          .min(0)
          .default(0)
          .describe('Pagination offset when opens_has_more or drc_has_more is true'),
        include_polish_hints: z
          .boolean()
          .default(true)
          .describe('Include unfilled/stale zones, skewed diff pairs, and high-via nets'),
      },
      annotations: {
        readOnlyHint: true,
        destructiveHint: false,
        idempotentHint: true,
        openWorldHint: false,
      },
    },
    async (args) => {
      try {
        const res = await client.call('triage', {
          response_format: args.response_format,
          only_errors: args.only_errors,
          net_filter: args.net_filter ?? '',
          limit: args.limit,
          offset: args.offset,
          include_polish_hints: args.include_polish_hints,
        });
        const err = assertEngineOk(res, 'Ensure a board is loaded via pcb_pns_open(action="load").');
        if (err) return err;
        return {
          content: [
            {
              type: 'text',
              text: formatJsonResult(
                res,
                'Pass a smaller limit or filter with net_filter to focus on specific nets.'
              ),
            },
          ],
        };
      } catch (e) {
        return makeErrorResult(e instanceof Error ? e.message : String(e));
      }
    }
  );

  // -------------------------------------------------------------------------
  // Tool 3: pcb_pns_inspect (readOnly + optional Cairo PNG image content block)
  // -------------------------------------------------------------------------
  server.registerTool(
    'pcb_pns_inspect',
    {
      title: 'Inspect Open, DRC Issue, Net, or Region',
      description:
        'Inspect a single target in depth: an open connection (OPEN_i -> automatic A* free-path check, min-cut blocking nets/handles, and verified legal via landing spots), a DRC violation (DRC_i -> involved handles and local neighbors), a net (length, layer split, diff-pair skew, rules, handles), or a bbox_mm region. ' +
        'Set render_image=true to attach a zoomed high-contrast PNG with dimmed background copper, labeled handles (S_i, V_i, U3.12), green via spots, and millimeter rulers on all 4 edges.',
      inputSchema: {
        open_id: z.string().optional().describe('Open handle from triage, e.g. "OPEN_0"'),
        drc_id: z.string().optional().describe('DRC handle from triage, e.g. "DRC_0"'),
        net: z.string().optional().describe('Exact net name to measure and inspect'),
        bbox_mm: BboxMmSchema.optional(),
        padding_mm: z
          .number()
          .positive()
          .optional()
          .describe('Extra viewport/search padding around target in mm'),
        layer_filter: z
          .array(z.string())
          .optional()
          .describe('Optional copper layers to filter view/analysis, e.g. ["F.Cu", "B.Cu"]'),
        render_image: z
          .boolean()
          .default(false)
          .describe('When true, render and attach a zoomed focus PNG image block (use when blocked or inspecting geometry)'),
        width_px: z
          .number()
          .int()
          .min(480)
          .max(1400)
          .default(900)
          .describe('PNG width in pixels when render_image=true'),
        max_items: z
          .number()
          .int()
          .min(5)
          .max(100)
          .default(35)
          .describe('Maximum local track/via/pad items to include'),
        response_format: ResponseFormatSchema,
      },
      annotations: {
        readOnlyHint: true,
        destructiveHint: false,
        idempotentHint: true,
        openWorldHint: false,
      },
    },
    async (args) => {
      try {
        const targets = [args.open_id, args.drc_id, args.net, args.bbox_mm].filter(
          (v) => v !== undefined
        );
        if (targets.length !== 1) {
          return makeErrorResult(
            'Provide exactly one target: open_id, drc_id, net, or bbox_mm.',
            'Call pcb_pns_triage first to get valid OPEN_i or DRC_i handles.'
          );
        }

        const params: Record<string, unknown> = {
          render_image: args.render_image,
          width_px: args.width_px,
          max_items: args.max_items,
          response_format: args.response_format,
        };
        if (args.open_id) params.open_id = args.open_id;
        if (args.drc_id) params.drc_id = args.drc_id;
        if (args.net) params.net = args.net;
        if (args.bbox_mm) params.bbox_mm = args.bbox_mm;
        if (args.padding_mm !== undefined) params.padding_mm = args.padding_mm;
        if (args.layer_filter) params.layer_filter = args.layer_filter;

        const res = await client.call('inspect', params);
        const err = assertEngineOk(res, 'Run pcb_pns_triage to refresh current OPEN_i and DRC_i handles.');
        if (err) return err;

        const content: CallToolResult['content'] = [];
        let imageBase64: string | null = null;

        if (args.render_image && res.image && typeof res.image === 'object') {
          const imgInfo = res.image as { path?: string; width_px?: number; height_px?: number };
          if (imgInfo.path && fs.existsSync(imgInfo.path)) {
            imageBase64 = fs.readFileSync(imgInfo.path).toString('base64');
            try {
              fs.unlinkSync(imgInfo.path);
            } catch {
              // ignore cleanup error
            }
            // Strip local temp file path from JSON text to avoid clutter
            delete imgInfo.path;
          }
        }

        content.push({ type: 'text', text: formatJsonResult(res) });
        if (imageBase64) {
          content.push({
            type: 'image',
            data: imageBase64,
            mimeType: 'image/png',
          });
        }

        return { content };
      } catch (e) {
        return makeErrorResult(e instanceof Error ? e.message : String(e));
      }
    }
  );

  // -------------------------------------------------------------------------
  // Tool 4: pcb_pns_route (single net, diff pair, or atomic swap-route)
  // -------------------------------------------------------------------------
  server.registerTool(
    'pcb_pns_route',
    {
      title: 'Route Connection or Atomic Swap-Route',
      description:
        'Route an unrouted connection (by open_id or custom from_anchor/to_anchor) using multi-layer A* guidance plus KiCad 10 native Push-and-Shove (shove/walkaround/diff_pair). ' +
        'To clear a trapped channel atomically, pass displace_nets (e.g. from inspect analysis.min_cut_nets), displace_items, or displace_bbox_mm: the engine checkpoints, clears blockers, routes & protects the target, and re-routes every displaced net. ' +
        'With guard_regression=true (default), any failure or DRC/unrouted regression automatically rolls back and returns exact blockers and next-step suggestions.',
      inputSchema: {
        open_id: z
          .string()
          .optional()
          .describe('Open connection handle from triage (e.g. "OPEN_0"). Alternative to from_anchor/to_anchor.'),
        from_anchor: AnchorSchema.optional(),
        to_anchor: AnchorSchema.optional(),
        net: z
          .string()
          .optional()
          .describe('Explicit net name (optional when using open_id or pad/track anchors)'),
        diff_pair: z
          .boolean()
          .default(false)
          .describe('Route as a coupled differential pair using KiCad PNS diff-pair placer'),
        mode: z
          .enum(['shove', 'walkaround', 'highlight'])
          .default('shove')
          .describe('KiCad PNS posture (default "shove")'),
        prefer_layers: z
          .array(z.string())
          .optional()
          .describe('Restrict routing search to specific copper layers, e.g. ["F.Cu", "B.Cu"]'),
        via_waypoints_mm: z
          .array(
            z.union([
              z.tuple([z.number(), z.number()]),
              z.tuple([z.number(), z.number(), z.string()]),
            ])
          )
          .optional()
          .describe('Optional manual intermediate waypoints [[x_mm, y_mm, layer?], ...]'),
        width_mm: z.number().positive().optional().describe('Override track width in mm'),
        diff_pair_gap_mm: z.number().positive().optional().describe('Override diff-pair gap in mm'),
        via_diameter_mm: z.number().positive().optional().describe('Override via outer diameter in mm'),
        via_drill_mm: z.number().positive().optional().describe('Override via drill diameter in mm'),
        displace_nets: z
          .array(z.string())
          .optional()
          .describe('Blocking net names to displace and atomically re-route (swap-route)'),
        displace_items: z
          .array(z.string())
          .optional()
          .describe('Blocking short handles (e.g. ["S42", "V7"]) to displace and re-route'),
        displace_bbox_mm: BboxMmSchema.optional().describe(
          'Local bounding box of blocking tracks/vias to displace and re-route'
        ),
        force_unlock: z
          .boolean()
          .default(false)
          .describe('Allow displacing locked items (requires explicit user confirmation)'),
        lock_on_success: z
          .boolean()
          .default(false)
          .describe('Lock newly created tracks/vias after a successful route'),
        guard_regression: z
          .boolean()
          .default(true)
          .describe('Roll back automatically if unrouted_count fails to improve or DRC errors increase'),
        response_format: ResponseFormatSchema,
      },
      annotations: {
        readOnlyHint: false,
        destructiveHint: false,
        idempotentHint: false,
        openWorldHint: false,
      },
    },
    async (args) => {
      try {
        if (!args.open_id && !(args.from_anchor && args.to_anchor)) {
          return makeErrorResult(
            'Provide open_id OR both from_anchor and to_anchor.',
            'Call pcb_pns_triage to list OPEN_i handles.'
          );
        }

        const buildParams = (forceUnlock: boolean): Record<string, unknown> => {
          const p: Record<string, unknown> = {
            diff_pair: args.diff_pair,
            mode: args.mode,
            force_unlock: forceUnlock,
            lock_on_success: args.lock_on_success,
            guard_regression: args.guard_regression,
            response_format: args.response_format,
          };
          if (args.open_id) p.open_id = args.open_id;
          if (args.from_anchor) p.from_anchor = args.from_anchor;
          if (args.to_anchor) p.to_anchor = args.to_anchor;
          if (args.net) p.net = args.net;
          if (args.prefer_layers) p.prefer_layers = args.prefer_layers;
          if (args.via_waypoints_mm) p.via_waypoints_mm = args.via_waypoints_mm;
          if (args.width_mm !== undefined) p.width_mm = args.width_mm;
          if (args.diff_pair_gap_mm !== undefined) p.diff_pair_gap_mm = args.diff_pair_gap_mm;
          if (args.via_diameter_mm !== undefined) p.via_diameter_mm = args.via_diameter_mm;
          if (args.via_drill_mm !== undefined) p.via_drill_mm = args.via_drill_mm;
          if (args.displace_nets) p.displace_nets = args.displace_nets;
          if (args.displace_items) p.displace_items = args.displace_items;
          if (args.displace_bbox_mm) p.displace_bbox_mm = args.displace_bbox_mm;
          return p;
        };

        let res = await client.call('auto_route', buildParams(args.force_unlock));
        const err = assertEngineOk(res);
        if (err) return err;

        // If blocked solely by locked items, elicit confirmation when supported
        if (res.success === false && res.error_code === 'LOCKED_ITEMS' && !args.force_unlock) {
          const locked = Array.isArray(res.locked_handles) ? res.locked_handles.join(', ') : 'unknown';
          const verdict = await tryConfirmWithUser(
            server,
            `Swap-route requires unlocking and displacing locked items (${locked}). Proceed?`
          );
          if (verdict === 'accepted') {
            res = await client.call('auto_route', buildParams(true));
            const err2 = assertEngineOk(res);
            if (err2) return err2;
          }
        }

        return { content: [{ type: 'text', text: formatJsonResult(res) }] };
      } catch (e) {
        return makeErrorResult(e instanceof Error ? e.message : String(e));
      }
    }
  );

  // -------------------------------------------------------------------------
  // Tool 5: pcb_pns_edit (destructive local edits: drag / move_via / ripup / lock / unlock)
  // -------------------------------------------------------------------------
  server.registerTool(
    'pcb_pns_edit',
    {
      title: 'Edit Local Copper (Drag, Move Via, Rip Up, Lock)',
      description:
        'Perform surgical local copper edits using short handles (S_i, V_i), net names, or a bbox_mm region: ' +
        'drag a track segment with PNS shove, move a via while keeping attached traces connected, rip up specific segments/nets/box, or lock/unlock protected copper.',
      inputSchema: {
        action: z
          .enum(['drag', 'move_via', 'ripup', 'lock', 'unlock'])
          .describe('Edit action to execute'),
        handle: z
          .string()
          .optional()
          .describe('Single short handle (e.g. "S42" for drag/ripup, "V7" for move_via)'),
        handles: z
          .array(z.string())
          .optional()
          .describe('Multiple short handles (e.g. ["S42", "S43", "V7"]) for ripup/lock/unlock'),
        nets: z
          .array(z.string())
          .optional()
          .describe('Net names for ripup/lock/unlock'),
        bbox_mm: BboxMmSchema.optional().describe('Local bounding box filter for ripup/lock/unlock'),
        layer_filter: z
          .array(z.string())
          .optional()
          .describe('Optional copper layer filter for ripup/lock/unlock'),
        pos_mm: z
          .tuple([z.number(), z.number()])
          .optional()
          .describe('Fallback start [x_mm, y_mm] for drag/move_via when not using handle'),
        layer: z
          .string()
          .optional()
          .describe('Layer name when using pos_mm for drag/move_via'),
        to_mm: z
          .tuple([z.number(), z.number()])
          .optional()
          .describe('Target [x_mm, y_mm] position (required for drag and move_via)'),
        mode: z
          .enum(['shove', 'walkaround', 'highlight'])
          .default('shove')
          .describe('PNS posture for drag/move_via (default "shove")'),
        force_unlock: z
          .boolean()
          .default(false)
          .describe('Allow editing/ripping locked items'),
        guard_regression: z
          .boolean()
          .optional()
          .describe('Roll back if DRC or unrouted worsens (defaults to true for drag/move_via, false for ripup)'),
      },
      annotations: {
        readOnlyHint: false,
        destructiveHint: true,
        idempotentHint: false,
        openWorldHint: false,
      },
    },
    async (args) => {
      try {
        // Confirm wide multi-net ripups when client supports elicitation
        if (args.action === 'ripup' && args.nets && args.nets.length >= 5) {
          const verdict = await tryConfirmWithUser(
            server,
            `Rip up all tracks and vias on ${args.nets.length} nets (${args.nets.slice(0, 5).join(', ')}...)?`
          );
          if (verdict === 'declined') {
            return makeErrorResult('Ripup cancelled by user.');
          }
        }

        const params: Record<string, unknown> = {
          action: args.action,
          mode: args.mode,
          force_unlock: args.force_unlock,
        };
        if (args.handle) params.handle = args.handle;
        if (args.handles) params.handles = args.handles;
        if (args.nets) params.nets = args.nets;
        if (args.bbox_mm) params.bbox_mm = args.bbox_mm;
        if (args.layer_filter) params.layer_filter = args.layer_filter;
        if (args.pos_mm) params.pos_mm = args.pos_mm;
        if (args.layer) params.layer = args.layer;
        if (args.to_mm) params.to_mm = args.to_mm;
        if (args.guard_regression !== undefined) params.guard_regression = args.guard_regression;

        const res = await client.call('edit_local', params);
        const err = assertEngineOk(res);
        if (err) return err;
        return { content: [{ type: 'text', text: formatJsonResult(res) }] };
      } catch (e) {
        return makeErrorResult(e instanceof Error ? e.message : String(e));
      }
    }
  );

  // -------------------------------------------------------------------------
  // Tool 6: pcb_pns_tune (length & diff-pair skew tuning)
  // -------------------------------------------------------------------------
  server.registerTool(
    'pcb_pns_tune',
    {
      title: 'Tune Track Length or Diff-Pair Skew',
      description:
        'Generate KiCad 10 native serpentine meanders to match single-ended trace length, differential pair total length, or intra-pair skew. ' +
        'Pass a track segment handle (e.g. "S42" from pcb_pns_inspect) or explicit start_mm/end_mm coordinates on the target segment.',
      inputSchema: {
        mode: z
          .enum(['single', 'diff_pair', 'diff_pair_skew'])
          .describe('Tuning mode: single net length, coupled diff-pair length, or intra-pair skew'),
        handle: z
          .string()
          .optional()
          .describe('Track segment handle (e.g. "S42") to tune along; automatically selects its layer and endpoints'),
        start_mm: z
          .tuple([z.number(), z.number()])
          .optional()
          .describe('Optional start [x_mm, y_mm] on the segment (overrides handle start)'),
        end_mm: z
          .tuple([z.number(), z.number()])
          .optional()
          .describe('Optional end [x_mm, y_mm] along the segment (overrides handle end)'),
        layer: z
          .string()
          .optional()
          .describe('Copper layer name when not using handle (e.g. "F.Cu")'),
        target_length_mm: z
          .number()
          .positive()
          .optional()
          .describe('Target total net length in mm (required for mode="single" and mode="diff_pair")'),
        target_skew_mm: z
          .number()
          .default(0)
          .describe('Target intra-pair skew in mm for mode="diff_pair_skew" (default 0)'),
        min_amplitude_mm: z.number().positive().optional().describe('Minimum meander amplitude in mm'),
        max_amplitude_mm: z.number().positive().optional().describe('Maximum meander amplitude in mm'),
        spacing_mm: z.number().positive().optional().describe('Meander pitch/spacing in mm'),
        diff_pair_gap_mm: z.number().positive().optional().describe('Override diff-pair gap in mm'),
        single_sided: z.boolean().optional().describe('Keep meanders on one side of the trace'),
        tolerance_mm: z.number().positive().optional().describe('Acceptable length tolerance in mm'),
      },
      annotations: {
        readOnlyHint: false,
        destructiveHint: false,
        idempotentHint: false,
        openWorldHint: false,
      },
    },
    async (args) => {
      try {
        if (!args.handle && !(args.start_mm && args.end_mm)) {
          return makeErrorResult(
            'Provide handle (e.g. "S42") OR both start_mm and end_mm.',
            'Call pcb_pns_inspect(net="<NET>") to find segment handles on the net.'
          );
        }
        const params: Record<string, unknown> = {
          mode: args.mode,
          target_skew_mm: args.target_skew_mm,
        };
        if (args.handle) params.handle = args.handle;
        if (args.start_mm) params.start = args.start_mm;
        if (args.end_mm) params.end = args.end_mm;
        if (args.layer) params.layer = args.layer;
        if (args.target_length_mm !== undefined) params.target_length_mm = args.target_length_mm;
        if (args.min_amplitude_mm !== undefined) params.min_amplitude_mm = args.min_amplitude_mm;
        if (args.max_amplitude_mm !== undefined) params.max_amplitude_mm = args.max_amplitude_mm;
        if (args.spacing_mm !== undefined) params.spacing_mm = args.spacing_mm;
        if (args.diff_pair_gap_mm !== undefined) params.diff_pair_gap_mm = args.diff_pair_gap_mm;
        if (args.single_sided !== undefined) params.single_sided = args.single_sided;
        if (args.tolerance_mm !== undefined) params.tolerance_mm = args.tolerance_mm;

        const res = await client.call('tune_length', params);
        const err = assertEngineOk(res);
        if (err) return err;
        return { content: [{ type: 'text', text: formatJsonResult(res) }] };
      } catch (e) {
        return makeErrorResult(e instanceof Error ? e.message : String(e));
      }
    }
  );

  // -------------------------------------------------------------------------
  // Tool 7: pcb_pns_polish (Tasks-capable consolidated finish pipeline)
  // -------------------------------------------------------------------------
  const polishInputSchema = {
    optimize_tracks: z
      .boolean()
      .default(true)
      .describe('Straighten redundant bends and merge collinear segments on unlocked tracks'),
    optimize_passes: z
      .number()
      .int()
      .min(1)
      .max(5)
      .default(2)
      .describe('Number of PNS optimizer passes'),
    cleanup_tracks: z
      .boolean()
      .default(true)
      .describe('Remove dangling tracks, dangling vias, redundant vias, and tracks inside pads'),
    fill_zones: z
      .boolean()
      .default(true)
      .describe('Refill copper zones before running final DRC (recommended after any track edit)'),
    run_drc: z
      .boolean()
      .default(true)
      .describe('Run full in-process KiCad 10 DRC and return final error/warning counts'),
    nets: z
      .array(z.string())
      .optional()
      .describe('Optional subset of net names to polish'),
  };

  const runPolish = async (args: {
    optimize_tracks: boolean;
    optimize_passes: number;
    cleanup_tracks: boolean;
    fill_zones: boolean;
    run_drc: boolean;
    nets?: string[];
  }): Promise<CallToolResult> => {
    try {
      const params: Record<string, unknown> = {
        optimize_tracks: args.optimize_tracks,
        optimize_passes: args.optimize_passes,
        cleanup_tracks: args.cleanup_tracks,
        fill_zones: args.fill_zones,
        run_drc: args.run_drc,
      };
      if (args.nets) params.nets = args.nets;

      const res = await client.call('polish', params, 180_000);
      const err = assertEngineOk(res);
      if (err) return err;
      return { content: [{ type: 'text', text: formatJsonResult(res) }] };
    } catch (e) {
      return makeErrorResult(e instanceof Error ? e.message : String(e));
    }
  };

  server.experimental.tasks.registerToolTask(
    'pcb_pns_polish',
    {
      title: 'Polish Board (Optimize, Cleanup, Fill Zones, DRC)',
      description:
        'Run the consolidated finishing pipeline in optimal order: optimize_tracks -> cleanup_tracks -> fill_zones -> full in-process KiCad 10 DRC. ' +
        'Supports both direct calls and MCP Tasks async execution for large boards with many zones.',
      inputSchema: polishInputSchema,
      annotations: {
        readOnlyHint: false,
        destructiveHint: false,
        idempotentHint: true,
        openWorldHint: false,
      },
      execution: {
        taskSupport: 'optional',
      },
    },
    {
      createTask: async (args, extra) => {
        const task = await extra.taskStore.createTask({
          ttl: 300_000,
          pollInterval: 250,
        });
        void (async () => {
          try {
            const result = await runPolish(args);
            await extra.taskStore.storeTaskResult(task.taskId, 'completed', result);
          } catch (err) {
            await extra.taskStore.storeTaskResult(
              task.taskId,
              'failed',
              makeErrorResult(err instanceof Error ? err.message : String(err))
            );
          }
        })();
        return { task };
      },
      getTask: async (_args, extra) => {
        const t = await extra.taskStore.getTask(extra.taskId);
        if (!t) {
          throw new Error(`Task not found: ${extra.taskId}`);
        }
        return t;
      },
      getTaskResult: async (_args, extra) => {
        return (await extra.taskStore.getTaskResult(extra.taskId)) as CallToolResult;
      },
    }
  );

  return { server, engine: client };
}

async function main(): Promise<void> {
  const { server, engine } = createKicadPnsMcpServer();
  const transport = new StdioServerTransport();

  const shutdown = (): void => {
    engine.close();
    process.exit(0);
  };
  process.on('SIGINT', shutdown);
  process.on('SIGTERM', shutdown);

  await server.connect(transport);
}

const isEntrypoint =
  process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url);
if (isEntrypoint) {
  main().catch((err) => {
    process.stderr.write(`[kicad-pns-mcp] fatal: ${err instanceof Error ? err.stack : String(err)}\n`);
    process.exit(1);
  });
}
