/**
 * A FakeDevice listening on TCP like a Wi-Fi board (ADR-0010), for the
 * browser specs: `python -m robotic_simulator.hardware.devices.fake --tcp 0`.
 * Its first stdout line is the address it listens on. Extra arguments
 * describe a smaller board (`--features ""`, `--control 1=velocity`…).
 *
 * Set ROBOTIC_SIMULATOR_PYTHON if the Python with the backend installed
 * isn't next to ROBOTIC_SIMULATOR_CMD.
 */
import { spawn, type ChildProcessWithoutNullStreams } from 'node:child_process';
import path from 'node:path';
import { createInterface } from 'node:readline';

function backendPython(): string {
  if (process.env.ROBOTIC_SIMULATOR_PYTHON) return process.env.ROBOTIC_SIMULATOR_PYTHON;
  const cmd = process.env.ROBOTIC_SIMULATOR_CMD;
  return cmd && cmd.includes('/') ? path.join(path.dirname(cmd), 'python') : 'python3';
}

export class TcpFake {
  private constructor(
    private readonly proc: ChildProcessWithoutNullStreams,
    readonly host: string,
    readonly port: number,
  ) {}

  static async start(...args: string[]): Promise<TcpFake> {
    const proc = spawn(backendPython(), ['-m', 'robotic_simulator.hardware.devices.fake', '--tcp', '0', ...args], {
      stdio: 'pipe',
    });
    let stderr = '';
    proc.stderr.on('data', (d: Buffer) => (stderr += d.toString()));
    const lines = createInterface({ input: proc.stdout })[Symbol.asyncIterator]();
    const first = await Promise.race([
      lines.next(),
      new Promise<never>((_, reject) =>
        setTimeout(() => reject(new Error(`the TCP FakeDevice did not start: ${stderr}`)), 15_000),
      ),
    ]);
    const m = first.done ? null : /^(.+):(\d+)$/.exec(first.value.trim());
    if (!m) throw new Error(`unexpected first line: ${String(first.value)} ${stderr}`);
    return new TcpFake(proc, m[1]!, Number(m[2]));
  }

  stop(): void {
    this.proc.kill('SIGINT');
  }
}
