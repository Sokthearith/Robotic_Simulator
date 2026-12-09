/**
 * Read a picked STEP file (ADR-0032): checks it, then tessellates it in a
 * Web Worker (`step.worker.ts`), or on the main thread if a worker can't
 * start. `occt-import-js` and its wasm load only here, on first use.
 */
import { stepFileProblem, type StepRead } from './model';

export type ReadStage = 'loading' | 'reading';

/** A STEP file the editor can't read; the message is for the user. */
export class StepFileError extends Error {}

export async function readStepFile(file: File, onStage: (stage: ReadStage) => void): Promise<StepRead> {
  const head = new TextDecoder('latin1').decode(await file.slice(0, 64).arrayBuffer());
  const problem = stepFileProblem(file.name, file.size, head);
  if (problem) throw new StepFileError(problem);
  const bytes = await file.arrayBuffer();
  let read: StepRead;
  try {
    read = await inWorker(bytes.slice(0), onStage);
  } catch (err) {
    if (!(err instanceof WorkerStartError)) throw new StepFileError(`${file.name} couldn't be read: ${message(err)}`);
    const { readStepBytes } = await import('./occt');
    try {
      read = await readStepBytes(new Uint8Array(bytes), onStage);
    } catch (inner) {
      throw new StepFileError(`${file.name} couldn't be read: ${message(inner)}`);
    }
  }
  if (!read.meshes.some((m) => m.indices.length)) throw new StepFileError(`${file.name} has no solid parts to draw.`);
  return read;
}

class WorkerStartError extends Error {}

function inWorker(bytes: ArrayBuffer, onStage: (stage: ReadStage) => void): Promise<StepRead> {
  return new Promise((resolve, reject) => {
    let worker: Worker;
    try {
      worker = new Worker(new URL('./step.worker.ts', import.meta.url), { type: 'module' });
    } catch (err) {
      reject(new WorkerStartError(message(err)));
      return;
    }
    let started = false;
    worker.onmessage = (event: MessageEvent<{ type: string; stage?: ReadStage; read?: StepRead; message?: string }>) => {
      const data = event.data;
      if (data.type === 'stage' && data.stage) {
        started = true;
        onStage(data.stage);
        return;
      }
      worker.terminate();
      if (data.type === 'done' && data.read) resolve(data.read);
      else reject(new Error(data.message ?? 'the reader stopped'));
    };
    worker.onerror = (event) => {
      worker.terminate();
      event.preventDefault();
      reject(started ? new Error(event.message || 'the reader stopped') : new WorkerStartError(event.message));
    };
    worker.postMessage({ bytes }, [bytes]);
  });
}

function message(err: unknown): string {
  return err instanceof Error ? err.message : String(err);
}
