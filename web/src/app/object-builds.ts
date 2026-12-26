/* **Every object is built off the page's thread, exactly, and drawn as it arrives** (#671).
 *
 * An object is its exact B-rep, built as the STEP export builds it (`brep::export::Builder`), or it
 * is unbuilt with the kernel's reason: the page never meshes a field, and its own thread builds
 * no object.  Its sketch is told so (`supplyObjects`) and names the builds (`objectJobs`): one a
 * binding — the placements of one build share it, and the core places each — each keyed by a
 * digest of what it reads, so equal keys are an equal surface on any core.  A pool of workers
 * (`build-work.ts`, at most `MAX_WORKERS`, one core short of the machine's) takes the jobs, the
 * swept ones first, each worker one at a time to the end; what one hands back is supplied to the
 * page's core (`supplyObject`), and picking, sections, bounds and the outline read it.
 *
 * **The jobs are dealt ahead** (#668): each worker has its next ones in hand (`AHEAD`), so it goes
 * from one to the next without the page, whose thread a solve, a drawing or a timeline's march may
 * hold for seconds.  A worker left idle takes the last of the longest hand.
 *
 * **A build is asked once.**  A job whose key the page holds a build for — this drawing's, an
 * earlier edit's, or the store's from an earlier opening (`surface-store.ts`, #673) — is supplied
 * at once and asked of no worker; a new drawing ends the builds it no longer wants at their next
 * stage, and the ones it still wants carry on.  While its new build is made, an object an edit
 * changed is drawn as its last build was, stale (#672). */
import { published } from './published.js';
import { objectJobs, drawWithout, refuseObject, supplyObject, supplyObjects, type ObjectJob } from '../core/objects.js';
import type { Sketch } from '../core/model.js';
import { handed, ModuleOutbox } from '../core/modules.js';
import type { Document } from '../core/program.js';
import type { BuildAsk, BuildReply, Drawing } from './build-work.js';
import type { SurfaceStore } from './surface-store.js';

/** The most workers building at once: each holds a core and a document, 70 MB of wasm for the
 *  largest assembly in the library, whose longest sweep alone is what a larger pool would wait for
 *  (docs/build-performance.md). */
export const MAX_WORKERS = 4;

/** The most jobs a worker has in hand, the one it is building among them: each message carries the
 *  drawing's text, so a drawing of thousands is not copied for every one of them at once. */
export const AHEAD = 32;

/** How many bytes of builds no longer asked for the page keeps, for an undo. */
const EARLIER_BYTES = 64 * 1024 * 1024;

/** How many workers this machine is given: one core short of its count, at most `MAX_WORKERS`. */
export function poolSize(): number {
  const cores = typeof navigator !== 'undefined' ? navigator.hardwareConcurrency || 2 : 2;
  return Math.max(1, Math.min(cores - 1, MAX_WORKERS));
}

/** A pool worker, as this file uses it: a test hands in one of its own. */
export interface PoolWorker {
  postMessage(ask: BuildAsk): void;
  onmessage: ((ev: MessageEvent<BuildReply>) => void) | null;
  onerror: ((ev: ErrorEvent) => void) | null;
  onmessageerror: ((ev: MessageEvent) => void) | null;
  terminate?(): void;
}

const spawnWorker = (): PoolWorker =>
  new Worker(new URL('./mesh-worker.bundle.js', import.meta.url), { type: 'module' }) as unknown as PoolWorker;

/** **One job as the page tells it** (the build bar, #672): what it builds and stands for, and
 *  where it stands — waiting for a worker, building (its next stage in the core's words, the stages
 *  run and in all, the last thing a stage said, since when), built (and in what time, or taken from
 *  the store), or refused in the export's words. */
export interface BuildRow {
  key: string;
  name: string;
  solid: number;
  objects: number[];
  swept: boolean;
  state: 'waiting' | 'building' | 'built' | 'refused';
  doing: string;
  done: number;
  total: number;
  said?: string;
  /** When its build began (`performance.now()`). */
  since?: number;
  /** How long it took, once built or refused (milliseconds). */
  ms?: number;
  why?: string;
  /** Built at an earlier opening, and taken from the store. */
  stored?: boolean;
}

/** A worker and the builds it has in hand: the first the one it is at, the rest in the order it
 *  takes them. */
interface Slot {
  w: PoolWorker;
  hand: { id: number; key: string }[];
  /** The page's account of its modules, made with it. */
  outbox: ModuleOutbox;
}

/** Once the frame now being drawn has been painted: two animation frames, since the first runs
 *  before that paint; without animation frames (a test's page) or with the page hidden, at once. */
function afterPaint(then: () => void): void {
  if (typeof requestAnimationFrame === 'undefined' || typeof document === 'undefined' || document.hidden) {
    setTimeout(then, 0);
  }
  else requestAnimationFrame(() => requestAnimationFrame(then));
}

/** A build refused: the refusal's words, and the part without the rounds refused in it (#961). */
interface Refused { why: string; without?: Uint8Array }

export class ObjectBuilds {
  private slots: Slot[] = [];
  private sketch: Sketch | null = null;
  private drawing: Drawing | null = null;
  /** This drawing's jobs, by key, in the order asked. */
  private jobs = new Map<string, ObjectJob>();
  private rowsBy = new Map<string, BuildRow>();
  /** The keys waiting for a worker, first first. */
  private queue: string[] = [];
  /** Builds and refusals in hand, by key: this drawing's. */
  private built = new Map<string, Uint8Array>();
  private refused = new Map<string, Refused>();
  /** The last build of each object by name: offered to the next drawing, which holds it current
   *  where what the object reads is what it read, else draws it stale while the new one is made. */
  private lastByName = new Map<string, Uint8Array>();
  /** What the sketch in hand holds, by the solid a job builds: the key of the build or refusal it
   *  was last given, so nothing it holds is handed it again. */
  private given = new Map<number, string>();
  /** Each object's row, by its index. */
  private byObject = new Map<number, BuildRow>();
  private telling = false;
  private ids = 0;
  /** Which drawing is the latest (`start`): a store's late answer is supplied only to its own. */
  private generation = 0;
  private redrawing = false;
  /** How many workers were made, in all: a test counts them. */
  spawned = 0;

  /** `arrived` redraws, once a frame at most; `progressed` hears every change of a row; `spawn`
   *  makes a pool worker — with none (a test's view, node) the page builds its objects itself, as
   *  the terminal does — and `store` remembers builds across openings. */
  constructor(private readonly arrived: (error?: string) => void,
              private readonly progressed: (rows: BuildRow[]) => void = () => {},
              private readonly spawn: (() => PoolWorker) | null = typeof Worker === 'undefined' ? null : spawnWorker,
              private readonly store: SurfaceStore | null = null,
              private readonly size = poolSize()) {}

  /** Whether the page's objects are built here: with a pool, and so never on its thread. */
  get pooled(): boolean { return !!this.spawn; }

  /** Every job of the drawing in hand, as the page tells it. */
  get rows(): BuildRow[] { return [...this.rowsBy.values()]; }

  /** The job object `index` stands in, if any. */
  rowOf(index: number): BuildRow | undefined { return this.byObject.get(index); }

  /** **Build this document's objects**: its sketch told to build none itself, each job whose build
   *  is in hand (or the store's) supplied at once, the rest asked of the pool. */
  start(doc: Document): void {
    if (!this.spawn) return;
    const sk = doc.sketch;
    // a numeric edit keeps its sketch, and what it was given
    if (sk !== this.sketch) this.given.clear();
    this.sketch = sk;
    supplyObjects(sk);
    const jobs = objectJobs(sk);
    this.generation += 1;
    // the outgoing drawing's builds by object, for what this one changed
    for (const j of this.jobs.values()) {
      const b = this.built.get(j.key);
      if (b) this.lastByName.set(j.name, b);
    }
    this.drawing = { text: doc.text, x: sk.getX(), modules: handed(doc.text) };
    this.jobs = new Map(jobs.map((j) => [j.key, j]));
    const names = new Set(jobs.map((j) => j.name));
    // an earlier drawing's builds are kept, the latest first, up to `EARLIER_BYTES`: an undo
    // asks for them again
    let earlier = 0;
    for (const [k, b] of [...this.built].reverse()) {
      if (this.jobs.has(k)) continue;
      earlier += b.byteLength;
      if (earlier > EARLIER_BYTES) this.built.delete(k);
    }
    for (const k of [...this.refused.keys()]) if (!this.jobs.has(k)) this.refused.delete(k);
    for (const n of [...this.lastByName.keys()]) if (!names.has(n)) this.lastByName.delete(n);
    // a build this drawing no longer wants ends at its next stage; one it wants carries on
    for (const s of this.slots) {
      for (const h of s.hand) if (!this.jobs.has(h.key)) s.w.postMessage({ kind: 'drop', id: h.id });
      s.hand = s.hand.filter((h) => this.jobs.has(h.key));
    }
    const rows = new Map<string, BuildRow>();
    this.byObject.clear();
    for (const j of jobs) {
      const old = this.rowsBy.get(j.key);
      const row: BuildRow = old ? { ...old, name: j.name, solid: j.solid, objects: j.objects }
        : { key: j.key, name: j.name, solid: j.solid, objects: j.objects, swept: j.swept, state: 'waiting',
            doing: 'waiting', done: 0, total: 1 };
      rows.set(j.key, row);
      for (const o of j.objects) this.byObject.set(o, row);
    }
    this.rowsBy = rows;
    let supplied = false;
    const asked: string[] = [];
    for (const j of jobs) {
      const row = rows.get(j.key)!;
      const b = this.built.get(j.key);
      const why = this.refused.get(j.key);
      if (b || why) {
        if (this.given.get(j.solid) !== j.key) supplied = (b ? !!this.give(j, b, true) : this.refuse(j, why!)) || supplied;
        if (b && row.state !== 'built') Object.assign(row, { state: 'built', doing: 'built' });
        continue;
      }
      // its last build, an earlier drawing's: current where a solve settling the drawing again
      // left what it reads within its tolerance — then this job's build — else drawn stale
      const last = this.lastByName.get(j.name);
      const offered = last ? this.give(j, last, false) : false;
      supplied ||= !!offered;
      if (offered === 'current') {
        this.built.set(j.key, last!);
        Object.assign(row, { state: 'built', doing: 'built' });
      } else if (!this.running(j.key)) asked.push(j.key);
    }
    this.queue = asked;
    this.told();
    if (supplied) this.redraw();
    if ((!this.store && !published.hasSurfaces) || !asked.length) { this.dispatch(); return; }
    // the store asked first, all at once; what it holds is supplied and asked of no worker
    const generation = this.generation;
    published.surfaces(asked, this.store).then((hits) => {
      if (generation !== this.generation) return;
      let any = false;
      for (const [key, bytes] of hits) {
        if (!this.queue.includes(key)) continue;
        this.queue = this.queue.filter((k) => k !== key);
        any = this.arrive(key, bytes, { stored: true }) || any;
      }
      if (any) this.redraw();
      this.dispatch();
    }, () => { if (generation === this.generation) this.dispatch(); });
  }

  /** Whether a worker has `key` in hand. */
  private running(key: string): boolean {
    return this.slots.some((s) => s.hand.some((h) => h.key === key));
  }

  /** The jobs waiting dealt, each to the worker with the fewest in hand, workers made as they are
   *  wanted; and with none waiting, an idle worker given the last job of the longest hand. */
  private dispatch(): void {
    while (this.queue.length && this.drawing) {
      let slot = this.shortest();
      if (slot?.hand.length !== 0 && this.slots.length < this.size) slot = this.make();
      if (!slot || slot.hand.length >= AHEAD) break;
      const job = this.jobs.get(this.queue.shift()!);
      if (job) this.ask(slot, job);
    }
    while (!this.queue.length && this.drawing) {
      const idle = this.shortest();
      const longest = this.slots.reduce<Slot | undefined>((a, b) => (a && a.hand.length >= b.hand.length ? a : b), undefined);
      if (!idle || idle.hand.length || !longest || longest.hand.length < 2) break;
      const { id, key } = longest.hand.pop()!;
      longest.w.postMessage({ kind: 'drop', id });
      const job = this.jobs.get(key);
      if (job) this.ask(idle, job);
    }
    for (const s of this.slots) this.begun(s);
    this.told();
  }

  /** The worker with the fewest jobs in hand. */
  private shortest(): Slot | undefined {
    return this.slots.reduce<Slot | undefined>((a, b) => (a && a.hand.length <= b.hand.length ? a : b), undefined);
  }

  /** `job` put last in a worker's hand. */
  private ask(slot: Slot, job: ObjectJob): void {
    const id = ++this.ids;
    slot.hand.push({ id, key: job.key });
    // a module's text crosses to a worker once: after, it is named by its digest
    const drawing = { ...this.drawing!, modules: slot.outbox.send(this.drawing!.modules) };
    slot.w.postMessage({ kind: 'build', id, drawing, job });
  }

  /** The first job in a worker's hand told as the one it is at. */
  private begun(slot: Slot): void {
    const r = slot.hand[0] && this.rowsBy.get(slot.hand[0].key);
    if (r && r.state === 'waiting') {
      Object.assign(r, { state: 'building', doing: 'starting', done: 0, total: 1, since: performance.now() });
    }
  }

  private make(): Slot {
    const slot: Slot = { w: this.spawn!(), hand: [], outbox: new ModuleOutbox() };
    this.spawned += 1;
    slot.w.onmessage = (ev) => this.receive(slot, ev.data);
    // a worker that dies says nothing of itself: the build it was at is refused, the rest of its
    // hand waits for another, and the worker goes
    const gone = (why: string): void => {
      const [at, ...rest] = slot.hand;
      slot.hand = [];
      this.slots = this.slots.filter((s) => s !== slot);
      slot.w.terminate?.();
      this.queue = [...rest.map((h) => h.key), ...this.queue];
      if (at) this.fail(at.key, why);
      this.dispatch();
    };
    slot.w.onerror = (ev) => gone(ev.message || 'a build worker stopped');
    slot.w.onmessageerror = () => gone('a build worker sent what could not be read');
    this.slots.push(slot);
    return slot;
  }

  /** A worker's word on its build: where it stands, its buffer, or its refusal. */
  private receive(slot: Slot, r: BuildReply): void {
    const at = slot.hand.findIndex((h) => h.id === r.id);
    if (at < 0) {
      // a dropped build's: nothing, unless it was finished before the word reached its worker and
      // is wanted still — a key is the same build whoever makes it — which the other then need not
      const other = this.slots.find((s) => s.hand.some((h) => h.key === r.key));
      if (!r.display || !other) return;
      const k = other.hand.findIndex((h) => h.key === r.key);
      other.w.postMessage({ kind: 'drop', id: other.hand[k].id });
      other.hand.splice(k, 1);
    }
    const row = this.rowsBy.get(r.key);
    if (row && r.progress) {
      Object.assign(row, { doing: r.progress.doing, done: r.progress.done, total: r.progress.total,
        said: r.progress.said ?? row.said });
    }
    if (r.display) {
      if (at >= 0) slot.hand.splice(at, 1);
      performance.mark('gcs:built', { detail: { name: row?.name, ms: r.ms, read: r.read,
        bytes: r.display.byteLength, memory: r.memory, worker: this.slots.indexOf(slot) } });
      void this.store?.put(r.key, r.display).catch(() => {});
      if (this.arrive(r.key, r.display, { ms: r.ms })) this.redraw();
      this.dispatch();
      return;
    }
    if (r.refused !== undefined) {
      slot.hand.splice(at, 1);
      this.fail(r.key, r.refused, r.ms, r.without);
      this.dispatch();
      return;
    }
    this.told();
  }

  /** A build of `key` in hand: kept, and supplied where this drawing asks for it. */
  private arrive(key: string, bytes: Uint8Array, how: { ms?: number; stored?: boolean }): boolean {
    const job = this.jobs.get(key);
    if (!job) return false;
    this.built.delete(key);
    this.built.set(key, bytes);
    const row = this.rowsBy.get(key);
    if (row) {
      Object.assign(row, { state: 'built', doing: 'built', ms: how.ms, stored: how.stored });
      row.done = row.total = Math.max(row.total, 1);
    }
    const given = !!this.give(job, bytes, true);
    this.told();
    return given;
  }

  /** The build of `key` refused (or its worker lost), in the refusal's words, with the part
   *  without the rounds refused in it where the worker built one. */
  private fail(key: string, why: string, ms?: number, without?: Uint8Array): void {
    const job = this.jobs.get(key);
    if (!job) return;
    const refused = { why, without };
    this.refused.set(key, refused);
    const row = this.rowsBy.get(key);
    if (row) Object.assign(row, { state: 'refused', doing: 'refused', why, ms });
    performance.mark('gcs:unbuilt', { detail: { name: job.name, error: why } });
    if (this.refuse(job, refused)) this.redraw();
    this.told();
  }

  /** Supply a build to the page's core, which holds it current or stale by what it was built
   *  from — which it says — or nothing where it will not take it: one built for `job`'s key
   *  (`fresh`) said on the User Timing line, and refused as the build's refusal. */
  private give(job: ObjectJob, bytes: Uint8Array, fresh: boolean): 'current' | 'stale' | false {
    if (!this.sketch) return false;
    try {
      const current = supplyObject(this.sketch, job.solid, bytes);
      if (current) this.given.set(job.solid, job.key);
      else this.given.delete(job.solid);
      if (fresh) performance.mark('gcs:surface', { detail: { name: job.name, exact: true } });
      return current ? 'current' : 'stale';
    } catch (e) {
      if (fresh) this.fail(job.key, e instanceof Error ? e.message : String(e));
      return false;
    }
  }

  private refuse(job: ObjectJob, { why, without }: Refused): boolean {
    if (!this.sketch) return false;
    try { refuseObject(this.sketch, job.solid, why); this.given.set(job.solid, job.key); } catch { return false; }
    // (a part the core will not take is not drawn, and the refusal stands)
    if (without) try { drawWithout(this.sketch, job.solid, without); } catch { /* the reason alone */ }
    return true;
  }

  /** The rows told, once the frame in hand is painted: a burst of progress, one telling. */
  private told(): void {
    if (this.telling) return;
    this.telling = true;
    afterPaint(() => { this.telling = false; this.progressed(this.rows); });
  }

  /** The page redrawn once the frame in hand is painted: builds arriving together, one redraw. */
  private redraw(): void {
    if (this.redrawing) return;
    this.redrawing = true;
    // (a pool let go redraws nothing: its drawing may be gone)
    afterPaint(() => { this.redrawing = false; if (this.sketch) this.arrived(); });
  }

  /** Whether builds are kept between openings (`surface-store.ts`). */
  get remembers(): boolean { return !!this.store; }

  /** Forget every build kept between openings. */
  async forget(): Promise<void> { await this.store?.clear(); }

  /** Let every worker go, and hear nothing more of them: the page is closing, another pool takes
   *  over, or a test is done — a build arriving late is never supplied to a drawing let go. */
  dispose(): void {
    for (const s of this.slots) {
      s.hand = [];
      s.w.onmessage = null;
      s.w.terminate?.();
    }
    this.slots = [];
    this.queue = [];
    this.sketch = null;
    this.drawing = null;
    this.jobs.clear();
    this.generation += 1;
  }
}
