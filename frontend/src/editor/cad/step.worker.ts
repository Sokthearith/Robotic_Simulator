/**
 * The STEP reader's worker (ADR-0032): reads the file off the main thread so
 * the page stays responsive. In: `{bytes: ArrayBuffer}`. Out: `{type:
 * 'stage', stage}`, then `{type: 'done', read}` (typed arrays transferred) or
 * `{type: 'error', message}`.
 */
import { readStepBytes } from './occt';

self.onmessage = async (event: MessageEvent<{ bytes: ArrayBuffer }>) => {
  try {
    const read = await readStepBytes(new Uint8Array(event.data.bytes), (stage) => self.postMessage({ type: 'stage', stage }));
    const transfer = read.meshes.flatMap((m) => [m.positions.buffer, m.indices.buffer]);
    (self as unknown as Worker).postMessage({ type: 'done', read }, transfer);
  } catch (err) {
    self.postMessage({ type: 'error', message: err instanceof Error ? err.message : String(err) });
  }
};
