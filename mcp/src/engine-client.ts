import { spawn, type ChildProcessWithoutNullStreams } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import readline from 'node:readline';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const REPO_ROOT = path.resolve(__dirname, '..', '..');

export function resolveEngineBinary(): string {
  if (process.env.KICAD_PNS_BIN && fs.existsSync(process.env.KICAD_PNS_BIN)) {
    return process.env.KICAD_PNS_BIN;
  }

  const candidates = [
    path.join(REPO_ROOT, 'dist', 'kicad-pns-macos-arm64', 'bin', 'kicad-pns'),
    path.join(REPO_ROOT, 'build', 'kicad_pns', 'kicad-pns'),
    path.join(REPO_ROOT, 'bin', 'kicad-pns'),
  ];

  for (const cand of candidates) {
    if (fs.existsSync(cand)) {
      return cand;
    }
  }

  return 'kicad-pns';
}

export type EngineResponse = Record<string, unknown> & {
  ok: boolean;
  error?: string;
};

interface PendingRequest {
  resolve: (value: EngineResponse) => void;
  reject: (err: Error) => void;
  timer: NodeJS.Timeout;
}

export class KicadPnsEngineClient {
  private proc: ChildProcessWithoutNullStreams | null = null;
  private rl: readline.Interface | null = null;
  private nextId = 1;
  private pending = new Map<number, PendingRequest>();
  private queue: Promise<unknown> = Promise.resolve();
  private readonly binaryPath: string;
  private loadedBoardPath: string | null = null;

  constructor(binaryPath?: string) {
    this.binaryPath = binaryPath ?? resolveEngineBinary();
  }

  getBinaryPath(): string {
    return this.binaryPath;
  }

  getLoadedBoardPath(): string | null {
    return this.loadedBoardPath;
  }

  setLoadedBoardPath(boardPath: string | null): void {
    this.loadedBoardPath = boardPath;
  }

  private ensureStarted(): void {
    if (this.proc && !this.proc.killed && this.proc.exitCode === null) {
      return;
    }

    const child = spawn(this.binaryPath, ['serve'], {
      stdio: ['pipe', 'pipe', 'pipe'],
      env: process.env,
    });

    child.stderr.on('data', (chunk: Buffer) => {
      const msg = chunk.toString('utf8').trim();
      if (msg) {
        process.stderr.write(`[kicad-pns] ${msg}\n`);
      }
    });

    child.on('exit', (code, signal) => {
      const err = new Error(
        `kicad-pns engine exited unexpectedly (code=${code ?? 'null'}, signal=${signal ?? 'null'})`
      );
      for (const [, req] of this.pending) {
        clearTimeout(req.timer);
        req.reject(err);
      }
      this.pending.clear();
      this.rl?.close();
      this.rl = null;
      this.proc = null;
      this.loadedBoardPath = null;
    });

    child.on('error', (err) => {
      for (const [, req] of this.pending) {
        clearTimeout(req.timer);
        req.reject(err);
      }
      this.pending.clear();
      this.proc = null;
    });

    const rl = readline.createInterface({ input: child.stdout, crlfDelay: Infinity });
    rl.on('line', (line) => {
      const trimmed = line.trim();
      if (!trimmed) return;
      let parsed: EngineResponse;
      try {
        parsed = JSON.parse(trimmed) as EngineResponse;
      } catch {
        process.stderr.write(`[kicad-pns] non-JSON stdout ignored: ${trimmed.slice(0, 200)}\n`);
        return;
      }
      const id = typeof parsed.id === 'number' ? parsed.id : undefined;
      if (id !== undefined && this.pending.has(id)) {
        const entry = this.pending.get(id)!;
        this.pending.delete(id);
        clearTimeout(entry.timer);
        entry.resolve(parsed);
      }
    });

    this.proc = child;
    this.rl = rl;
  }

  async call(
    cmd: string,
    params: Record<string, unknown> = {},
    timeoutMs = 120_000
  ): Promise<EngineResponse> {
    const task = this.queue.then(() => this.sendOnce(cmd, params, timeoutMs));
    // Keep queue alive even if a single call rejects
    this.queue = task.catch(() => undefined);
    return task;
  }

  private sendOnce(
    cmd: string,
    params: Record<string, unknown>,
    timeoutMs: number
  ): Promise<EngineResponse> {
    this.ensureStarted();
    const proc = this.proc;
    if (!proc) {
      return Promise.reject(new Error(`Failed to start kicad-pns engine at ${this.binaryPath}`));
    }

    const id = this.nextId++;
    const payload = JSON.stringify({ id, cmd, ...params }) + '\n';

    return new Promise<EngineResponse>((resolve, reject) => {
      const timer = setTimeout(() => {
        this.pending.delete(id);
        reject(new Error(`kicad-pns command '${cmd}' timed out after ${timeoutMs}ms`));
      }, timeoutMs);

      this.pending.set(id, { resolve, reject, timer });
      proc.stdin.write(payload, 'utf8', (err) => {
        if (err) {
          clearTimeout(timer);
          this.pending.delete(id);
          reject(err);
        }
      });
    });
  }

  close(): void {
    if (this.proc && !this.proc.killed) {
      try {
        this.proc.stdin.end();
      } catch {
        // ignore
      }
      this.proc.kill('SIGTERM');
    }
    this.rl?.close();
    this.proc = null;
    this.rl = null;
  }
}
