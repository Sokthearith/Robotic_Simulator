/**
 * One backend request at a time, the newest waiting (Phase 7 builder; the
 * preview's `PreviewSync` pattern): while a request is out, only the latest
 * next one waits, so a slider drag never queues stale work. Every reply is
 * handed on in order, so the newest is applied last. `cancel` drops the
 * waiting request and the reply still out (undo, a new template). No DOM.
 */
export class LatestSync<In, Out> {
  private busy = false;
  private pending: In | null = null;
  private generation = 0;
  /** Replies handed on so far (tests read it). */
  replies = 0;

  constructor(
    private readonly fetcher: (input: In) => Promise<Out>,
    private readonly onReply: (reply: Out, input: In) => void,
    private readonly onError: (err: unknown, input: In) => void,
  ) {}

  request(input: In): void {
    if (this.busy) {
      this.pending = input;
      return;
    }
    void this.run(input);
  }

  /** Forget the waiting request and ignore the reply still out. */
  cancel(): void {
    this.pending = null;
    this.generation += 1;
  }

  /** Whether nothing is out or waiting. */
  get idle(): boolean {
    return !this.busy && this.pending === null;
  }

  private async run(input: In): Promise<void> {
    this.busy = true;
    const generation = this.generation;
    try {
      const reply = await this.fetcher(input);
      if (generation === this.generation) {
        this.replies += 1;
        this.onReply(reply, input);
      }
    } catch (err) {
      if (generation === this.generation) this.onError(err, input);
    } finally {
      this.busy = false;
      const next = this.pending;
      this.pending = null;
      if (next !== null) void this.run(next);
    }
  }
}
