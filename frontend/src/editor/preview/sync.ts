/**
 * Keep the editor's preview in step with the draft (P6-T7): ask the backend
 * for the draft's frames (`POST /api/editor/preview`) at the preview's joint
 * values, one request at a time. While one is out, only the newest next
 * request waits (the latest wins), so fast typing or the demo sweep never
 * queues up stale work. Every reply is handed on; the newest one is drawn last.
 * No DOM: the unit tests drive it with a fake fetcher.
 */
import type { EditorDraft } from '../../api/messages';
import type { PreviewReply } from './skeleton';

export type PreviewFetcher = (draft: EditorDraft, q?: readonly number[]) => Promise<PreviewReply>;

export interface PreviewRequest {
  draft: EditorDraft;
  /** Joint values (SI, the draft's moving joints in order); undefined: the home pose. */
  q: readonly number[] | undefined;
}

export class PreviewSync {
  private busy = false;
  private pending: PreviewRequest | null = null;
  /** Replies so far (tests and the page's test hook read it). */
  replies = 0;

  constructor(
    private readonly fetcher: PreviewFetcher,
    private readonly onReply: (reply: PreviewReply, request: PreviewRequest) => void,
    private readonly onError: (err: unknown, request: PreviewRequest) => void,
  ) {}

  /** Ask for the draft's frames at `q`. */
  request(draft: EditorDraft, q?: readonly number[]): void {
    const request: PreviewRequest = { draft, q };
    if (this.busy) {
      this.pending = request;
      return;
    }
    void this.run(request);
  }

  /** Whether a request is out or waiting. */
  get idle(): boolean {
    return !this.busy && this.pending === null;
  }

  private async run(request: PreviewRequest): Promise<void> {
    this.busy = true;
    try {
      const reply = await this.fetcher(request.draft, request.q);
      this.replies += 1;
      this.onReply(reply, request);
    } catch (err) {
      this.onError(err, request);
    } finally {
      this.busy = false;
      const next = this.pending;
      this.pending = null;
      if (next) void this.run(next);
    }
  }
}

/**
 * The demo sweep (P6-T7, as v6's "Demo" mode): every joint swings through
 * 80 % of its range, each a little out of phase with the one before, one
 * swing per `period` seconds. `ranges` are SI `[lower, upper]` per joint.
 */
export function sweepPose(ranges: readonly (readonly [number, number])[], t: number, period = 6): number[] {
  return ranges.map(([lower, upper], i) => {
    const mid = (lower + upper) / 2;
    const half = ((upper - lower) / 2) * 0.8;
    return mid + half * Math.sin((2 * Math.PI * t) / period + i * 0.9);
  });
}
