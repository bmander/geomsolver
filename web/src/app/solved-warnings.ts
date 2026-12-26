/* **What is warned of a drawing once it is solved is asked in a worker**: a face that turns into an
 * arc (W118), one plane read as two (W113), an outline that loops at a round (W123), a union its
 * body's cuts take whole (W119), one that fills a cut again (W124).  Each is legal, builds, and is seldom what was meant; reading the last two may
 * make Booleans of the solids, which an edit is never held for.
 *
 * Asked where the claims are (`SketchView.readBehind`): at the end of an edit and at the release of a
 * drag, never during one, and only of a drawing something could be warned of (`Document.mayWarn`).
 * The answer is one drawing's, its text and where it stands: anything else is a new job, and an old
 * job's answer is ignored. */
import { handed, ModuleOutbox, type Handed } from '../core/modules.js';
import type { Diagnostic, Document } from '../core/program.js';
import { samePose } from './claim-judging.js';

/** What the page asks of the worker: one drawing's warnings, or to stop. */
export type WarningsJob = {
  kind: 'warnings';
  id: number;
  text: string;
  /** The modules the text reaches (`ModuleOutbox`). */
  modules: Handed[];
  /** The page's parameter values: the worker's drawing is this one, not a fresh solve. */
  x: Float64Array;
} | { kind: 'cancel'; id: number };

/** What the worker hands back: the warnings, or why there are none. */
export interface WarningsFrame {
  id: number;
  warnings?: Diagnostic[];
  error?: string;
}

/** The worker, as this file uses it: a test hands in a stub. */
export interface WarningsWorker {
  postMessage(job: WarningsJob): void;
  onmessage: ((ev: MessageEvent<WarningsFrame>) => void) | null;
  onerror: ((ev: ErrorEvent) => void) | null;
  onmessageerror: ((ev: MessageEvent) => void) | null;
}

const spawnWorker = (): WarningsWorker =>
  new Worker(new URL('./mesh-worker.bundle.js', import.meta.url),
    { type: 'module' }) as unknown as WarningsWorker;

export class SolvedWarnings {
  private worker: WarningsWorker | null = null;
  private outbox = new ModuleOutbox();
  private job = 0;
  /** The drawing the job in hand (or its warnings) is of. */
  private of: { text: string; x: Float64Array } | null = null;
  private said: Diagnostic[] = [];

  /** `told` hears the warnings as they change, `failed` why none could be asked; with no worker (a
   *  test's view, node) nothing is asked. */
  constructor(private readonly told: (warnings: Diagnostic[]) => void,
              private readonly failed: (why: string) => void,
              private readonly spawn: (() => WarningsWorker) | null =
                typeof Worker === 'undefined' ? null : spawnWorker) {}

  /** What was said of the drawing asked of last: none until its answer is here. */
  get warnings(): Diagnostic[] { return this.said; }

  /** Ask of this document at the pose it stands in, unless that was asked. */
  start(doc: Document): void {
    if (!this.spawn) return;
    if (!doc.mayWarn) {
      if (this.of) this.worker?.postMessage({ kind: 'cancel', id: ++this.job });
      this.of = null;
      return this.say([]);
    }
    const x = doc.sketch.getX();
    if (this.of && this.of.text === doc.text && samePose(this.of.x, x)) return;
    this.of = { text: doc.text, x };
    this.say([]);
    if (!this.worker) {
      const w = this.spawn();
      w.onmessage = (ev) => this.receive(ev.data);
      w.onerror = (ev) => this.fail(ev.message || 'the worker reading the warnings stopped');
      w.onmessageerror = () => this.fail('the worker reading the warnings sent what could not be read');
      this.worker = w;
      this.outbox = new ModuleOutbox();
    }
    this.worker.postMessage({ kind: 'warnings', id: ++this.job, text: doc.text,
                              modules: this.outbox.send(handed(doc.text)), x });
  }

  private say(warnings: Diagnostic[]): void {
    if (!warnings.length && !this.said.length) return;
    this.said = warnings;
    this.told(warnings);
  }

  private fail(why: string): void {
    this.of = null;                   // the next edit asks again
    this.failed(`the drawing's warnings were not read: ${why}`);
  }

  private receive(f: WarningsFrame): void {
    if (f.id !== this.job || !this.of) return;
    if (f.error) return this.fail(f.error);
    this.say(f.warnings ?? []);
  }
}
