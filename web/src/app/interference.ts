/* **Every pair of the solids shown, checked for shared material in a worker** (#539, #540), when a
 * person asks: where the drawing stands — at the instant the timeline shows — or over a parameter
 * it declares.
 *
 * A check builds each solid exactly and measures every pair that comes near, seconds to minutes of
 * work, so a worker holding its own copy of the core steps it (`InterferenceCheck`), saying between
 * steps where it stands and what it has found, in the core's words.  A check belongs to one state
 * of the drawing (`CheckOf`): once that has changed its findings are of an earlier drawing, which
 * the page says (`isOf`) rather than throwing them away — the person reading them is often the one
 * mending what they say. */
import type {
  InterferenceAsk, InterferenceFound, InterferenceProgress,
} from '../core/interference.js';
import { handed, ModuleOutbox, type Handed } from '../core/modules.js';
import { samePose } from './claim-judging.js';

/** An instant of a declared parameter a drawing is shown at. */
export interface Instant {
  name: string;
  at: number;
}

/** What the page asks of the worker: to check the solids of one drawing, or to stop. */
export type InterferenceJob = {
  kind: 'interference';
  id: number;
  text: string;
  /** The modules the page handed over and the text reaches (`ModuleOutbox`). */
  modules: Handed[];
  /** The page's parameter values where the drawing is drawn, and the instant it is shown at. */
  x: Float64Array;
  stand: Instant | null;
  /** The solids to check, as the page's core numbers and names them: the worker checks its own
   *  drawing names the same. */
  solids: { index: number; name: string }[];
  over: string | null;
} | { kind: 'cancel'; id: number };

/** What the worker hands back: where the check stands and what it has found so far, `done` once
 *  that is all of it, or why it stopped. */
export interface InterferenceFrame {
  id: number;
  progress?: InterferenceProgress;
  found?: InterferenceFound;
  done?: boolean;
  error?: string;
}

/** The drawing a check is of: its text, its pose at home, the solids shown, and — for a check
 *  where it stands — the instant it was shown at. */
export interface CheckOf {
  text: string;
  x: Float64Array;
  stand: Instant | null;
  solids: { index: number; name: string }[];
}

/** A check as the page tells it. */
export interface Checking {
  over: string | null;
  progress?: InterferenceProgress;
  found?: InterferenceFound;
  state: 'going' | 'done' | 'stopped' | 'failed';
  error?: string;
  since: number;
}

/** The worker, as this file uses it: a test hands in a stub. */
export interface CheckWorker {
  postMessage(job: InterferenceJob): void;
  onmessage: ((ev: MessageEvent<InterferenceFrame>) => void) | null;
  onerror: ((ev: ErrorEvent) => void) | null;
  onmessageerror: ((ev: MessageEvent) => void) | null;
}

const spawnWorker = (): CheckWorker =>
  new Worker(new URL('./mesh-worker.bundle.js', import.meta.url),
    { type: 'module' }) as unknown as CheckWorker;

/** What the core is asked for a job. */
export function askOf(job: { solids: { index: number }[]; over: string | null }): InterferenceAsk {
  return { solids: job.solids.map((s) => s.index), over: job.over };
}

/** Why the solids a worker was asked to check are not the ones its own drawing has, or nothing. */
export function unpairedSolids(asked: { index: number; name: string }[],
                               found: { index: number; name: string }[]): string | undefined {
  const names = new Map(found.map((s) => [s.index, s.name]));
  return asked.every((s) => names.get(s.index) === s.name) ? undefined
    : 'the worker\'s drawing does not have the solids the page\'s does';
}

const sameSolids = (a: CheckOf['solids'], b: CheckOf['solids']): boolean =>
  a.length === b.length && a.every((s, i) => s.index === b[i].index && s.name === b[i].name);

export class InterferenceChecking {
  private worker: CheckWorker | null = null;
  private outbox = new ModuleOutbox();
  private job = 0;
  private of: CheckOf | null = null;
  private state: Checking | null = null;

  /** `told` hears the check as it moves. */
  constructor(private readonly told: () => void,
              private readonly spawn: (() => CheckWorker) | null =
                typeof Worker === 'undefined' ? null : spawnWorker) {}

  /** The check asked for last, if any. */
  get checking(): Checking | null { return this.state; }

  /** Whether the check is of this drawing as it now stands.  A check over a parameter is of every
   *  instant of it, whatever one is shown. */
  isOf(now: CheckOf): boolean {
    const of = this.of;
    if (!of || !this.state) return false;
    const stood = this.state.over !== null
      || (of.stand?.name === now.stand?.name && of.stand?.at === now.stand?.at);
    return of.text === now.text && stood && samePose(of.x, now.x) && sameSolids(of.solids, now.solids);
  }

  /** Check every pair of `of.solids`, over a parameter or — null — where the drawing stands: the
   *  check in hand, if any, ends at the worker's next step. */
  start(of: CheckOf, over: string | null): void {
    if (!this.spawn) return;
    this.job += 1;
    this.of = of;
    this.state = { over, state: 'going', since: performance.now() };
    if (!this.worker) {
      const w = this.spawn();
      w.onmessage = (ev) => this.receive(ev.data);
      w.onerror = (ev) => this.fail(ev.message || 'the worker checking the solids stopped');
      w.onmessageerror = () => this.fail('the worker checking the solids sent what could not be read');
      this.worker = w;
      this.outbox = new ModuleOutbox();
    }
    this.worker.postMessage({
      kind: 'interference', id: this.job, text: of.text, modules: this.outbox.send(handed(of.text)),
      x: of.x, stand: over === null ? of.stand : null, solids: of.solids, over,
    });
    this.told();
  }

  /** Stop the check in hand, what it has found so far kept. */
  stop(): void {
    if (this.state?.state !== 'going') return;
    this.job += 1;
    this.worker?.postMessage({ kind: 'cancel', id: this.job });
    this.state = { ...this.state, state: 'stopped' };
    this.told();
  }

  private fail(error: string): void {
    if (this.state?.state !== 'going') return;
    this.state = { ...this.state, state: 'failed', error };
    this.told();
  }

  private receive(f: InterferenceFrame): void {
    if (f.id !== this.job || this.state?.state !== 'going') return;
    if (f.error) return this.fail(f.error);
    this.state = { ...this.state, progress: f.progress ?? this.state.progress,
                   found: f.found ?? this.state.found, state: f.done ? 'done' : 'going' };
    this.told();
  }
}
