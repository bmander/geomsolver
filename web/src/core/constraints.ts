/* Constraint types — generated from the core's own registry.
 *
 * The core declares every type's `spec` (its constructor arguments as (attribute, kind) pairs);
 * this module turns that declaration into classes, so adding a constraint type in Rust makes it
 * appear here with its attributes, its JSON form and its value editing, with nothing to change.
 *
 * A constraint can be built before it belongs to a sketch: until `Sketch.add` binds it, its
 * arguments live locally; afterwards every read and write goes through the core.
 */
import {
  ConstraintRecord, Entity, KINDS, Kind, Param, Primitive, Sketch, fromWire,
  registerConstraintFactory,
} from './model.js';
import { core, lastError, onInit, takeJson, takeStr, withBuf, withJson, withStr } from './wasm.js';

export type SpecKind =
  | 'point' | 'line' | 'circle' | 'arc' | 'circle_or_arc' | 'spline'
  | 'curve' | 'envelope' | 'meshing' | 'motion' | 'traced' | 'solid' | 'carrier' | 'against'
  | 'plane' | 'axis' | 'direction'
  | 'along' | 'length' | 'angle' | 'ratio' | 'float' | 'int' | 'str' | 'bool'
  | 'param';

export const ENTITY_KINDS: ReadonlySet<string> =
  new Set(['point', 'line', 'circle', 'arc', 'circle_or_arc', 'spline', 'curve', 'envelope',
           'meshing', 'motion', 'traced', 'solid', 'carrier', 'against', 'plane', 'axis',
           'direction', 'along']);
export const DIMENSION_KINDS: ReadonlySet<string> = new Set(['length', 'angle', 'ratio']);
/** A hidden unknown the constraint owns — where along a curve a contact sits.  It reads as the
 *  number the solver currently has it at and cannot be written: nobody states a curve
 *  parameter, and the core refuses the write anyway. */
export const PARAM_KINDS: ReadonlySet<string> = new Set(['param']);

export type Spec = readonly (readonly [string, SpecKind])[];
export type Entity_ = Primitive;

interface TypeEntry {
  name: string;
  spec: [string, SpecKind][];
  defaults: unknown[];
  /** The words each slot will take, per slot and `null` where it takes none — the core's own
   *  vocabulary (`CKind::words`), published so a front end offers what the core accepts rather
   *  than keeping a second list of it (issue #48, item 4). */
  words: (string[] | null)[];
  soft: boolean;
  commutative: boolean;
  kernel: number;
}

interface KernelEntry {
  name: string;
  nRes: number;
  nPar: number;
  nConst: number;
}

/** What the core says about its parametric curves — the degree it compiles kernels for, and the
 *  fewest control points that make one.  The app reads `minCtrl` rather than writing the number
 *  down again. */
export interface CurveInfo {
  degree: number;
  minCtrl: number;
}

/** One entry of the core's tangency table (`constraints::tangency_at`, #5): two kinds touching
 *  at a point the drawing already holds — each side's end by its word, `null` where the point
 *  is on it but none of its ends — and the regular constraint that says so, its operands
 *  `swap`ped or not, `at` naming an end of the one written first. */
interface TangencyEntry {
  a: string;
  aEnd: string | null;
  b: string;
  bEnd: string | null;
  type: string;
  swap: boolean;
  at: string | null;
}

interface Registry {
  types: TypeEntry[];
  kernels: KernelEntry[];
  tangencyAt: TangencyEntry[];
  curve: CurveInfo;
  /** The kinds the workspace draws and their bits (`model::Kinds`), which `KIND_BIT` is. */
  shown: { name: string; bit: number }[];
}

let registry: Registry | null = null;

/** The core's constraint-type and kernel registry.  Read once, after `initCore`. */
export function REGISTRY(): Registry {
  if (!registry) registry = takeJson<Registry>(core().gcs_registry_json());
  return registry;
}

/** The core's parametric-curve facts, so a front end never writes the degree down again. */
export function curveInfo(): CurveInfo {
  return REGISTRY().curve;
}


export abstract class Constraint {
  static readonly spec: Spec = [];
  static readonly defaults: readonly unknown[] = [];
  static readonly commutative: boolean = false;
  static readonly softByDefault: boolean = false;
  static readonly kernelId: number = -1;

  /* Spec-declared arguments are also exposed as properties (`c.d`, `c.side`, `c.external`),
   * defined by the generated subclass — hence the index signature. */
  [key: string]: unknown;

  args: unknown[] = [];
  /** attribute → expression text, for each dimension written as one (`w = 1`, `h = w * 2`).
   *  The attribute itself is the number it evaluates to, like any other dimension. */
  exprs: Record<string, string> = {};
  /** Its dimension as the statement wrote it, where that is not the text above: `w`, for a
   *  `param` the core worked out to the number this constraint holds.  What its callout draws. */
  written: string | null = null;
  soft = false;
  intrinsic = false;
  /** a `claim` (Solvent §9.7): expected to add no rank, judged by the diagnosis, never solved */
  claim = false;
  /** the `claim { … }` block it was written in (Solvent §9.7, #460): a relation of the block's
   *  witnesses, solved for them after the drawing; null for every other constraint */
  witness: number | null = null;
  /** Document-stable identity, -1 until a sketch adopts it. */
  id = -1;
  sketch: Sketch | null = null;

  get spec(): Spec {
    return (this.constructor as typeof Constraint).spec;
  }

  get commutative(): boolean {
    return (this.constructor as typeof Constraint).commutative;
  }

  get kernelId(): number {
    return (this.constructor as typeof Constraint).kernelId;
  }

  get typeName(): string {
    return this.constructor.name;
  }

  get nResiduals(): number {
    return this.widths().nRes;
  }

  /** Its rows and columns, the core's: a kernel built at its operands' width (a spline's
   *  length reads every control point) has none the registry could publish. */
  private widths(): { nRes: number; nPar: number } {
    return this.evaluated((sk, id) => withBuf(2, 4, (b) => {
      core().gcs_constraint_widths(sk.handle, id, b.ptr);
      return { nRes: b.i32[0], nPar: b.i32[1] };
    }));
  }

  /** Entities this constraint references directly, in spec order.  A slot the core fills in
   *  from the geometry (a `project`'s two planes, read off its points' memberships) is null
   *  until the constraint is bound, and is left out here rather than handed to a caller about
   *  to read its children; so is an axis (an ordinate's direction), which has no proxy. */
  entities(): Primitive[] {
    return this.spec.flatMap(([, k], i) =>
      (ENTITY_KINDS.has(k) && this.args[i] instanceof Entity ? [this.args[i] as Primitive] : []));
  }

  /** The (attribute, kind) pairs of this constraint's dimension values. */
  dimensions(): (readonly [string, SpecKind])[] {
    return this.spec.filter(([, k]) => DIMENSION_KINDS.has(k));
  }

  /** The sketch this constraint belongs to, or the one its entities come from. */
  get owner(): Sketch {
    if (this.sketch) return this.sketch;
    for (const e of this.entities()) if (e) return e.sketch;
    throw new Error(`${this.typeName} references no sketch`);
  }

  toRecord(): {
    type: string; args: unknown[]; soft: boolean; intrinsic: boolean; claim: boolean;
    witness?: number;
  } {
    const args = this.spec.map(([, kind], i) => {
      const v = this.args[i];
      return ENTITY_KINDS.has(kind) && v instanceof Entity ? (v as Primitive).ref : v;
    });
    const rec = { type: this.typeName, args, soft: this.soft, intrinsic: this.intrinsic, claim: this.claim };
    return this.witness === null ? rec : { ...rec, witness: this.witness };
  }

  bind(sk: Sketch): void {
    if (this.id >= 0 && this.sketch === sk) return;
    const id = withJson(this.toRecord(), (p, n) => core().gcs_constraint_add(sk.handle, p, n));
    if (id < 0) throw new Error(lastError() || 'constraint rejected');
    this.sketch = sk;
    this.id = id;
    sk.byId.set(id, this);
    // the core may have filled in a value we left to the geometry (a tangency's side)
    const rec = takeJson<ConstraintRecord>(core().gcs_constraint_json(sk.handle, id));
    if (rec) this.absorb(sk, rec);
  }

  unbind(): void {
    this.id = -1;
  }

  absorb(sk: Sketch, rec: ConstraintRecord): void {
    this.sketch = sk;
    this.id = rec.id;
    this.soft = rec.soft;
    this.intrinsic = rec.intrinsic;
    this.claim = rec.claim;
    this.witness = rec.witness ?? null;
    this.args = this.spec.map(([, kind], i) => fromJson(sk, rec.args[i], kind));
    this.exprs = rec.exprs ?? {};
    this.written = rec.written ?? null;
  }

  /** The expression text behind a dimension, or null when it is a plain number. */
  expr(name: string): string | null {
    this.sketch?.sync();
    return this.exprs[name] ?? null;
  }

  /** Write a dimension from text: a bare number is a constant, anything else an expression
   *  (`w = 1`, `h = w * 2`) the core evaluates with the rest of the document's.  Throws when
   *  the text does not parse (nothing changes); returns why it could not be computed yet (a
   *  name nothing defines), or null when it did. */
  setDimension(name: string, text: string): string | null {
    if (this.id < 0 || !this.sketch) throw new Error('constraint is not in a sketch');
    const sk = this.sketch;
    const r = withStr(name, (p, n) => withStr(text, (tp, tn) =>
      core().gcs_constraint_set_dimension(sk.handle, this.id, p, n, tp, tn)));
    if (r < 0) throw new Error(lastError() || 'bad expression');
    sk.touch();   // every proxy re-reads its numbers: whatever read this name moved too
    return r > 0 ? (lastError() || 'could not be evaluated') : null;
  }

  setValue(name: string, v: unknown): void {
    const i = this.spec.findIndex(([n]) => n === name);
    if (i < 0) return;
    const kind = this.spec[i][1];
    this.args[i] = v;
    // a string argument is not a number: `Number('start')` is NaN, and sending that replaced the
    // string in the core with NaN while the proxy went on showing 'start'
    if (this.id >= 0 && this.sketch && !ENTITY_KINDS.has(kind)) {
      withStr(name, (p, n) => (kind === 'str'
        ? withStr(String(v), (vp, vn) =>
          core().gcs_constraint_set_str(this.sketch!.handle, this.id, p, n, vp, vn))
        : core().gcs_constraint_set_num(this.sketch!.handle, this.id, p, n, Number(v))));
    }
  }

  /** The values of the params the kernel's columns refer to. */
  localValues(): Float64Array {
    const { nPar } = this.widths();
    return this.evaluated((sk, id) => withBuf(nPar, 8, (b) => {
      const n = core().gcs_constraint_local_values(sk.handle, id, b.ptr);
      return b.f64.slice(0, n);
    }));
  }

  /** The global Param indices the kernel's columns refer to. */
  paramIndices(): number[] {
    const { nPar } = this.widths();
    return this.evaluated((sk, id) => withBuf(nPar, 4, (b) => {
      const n = core().gcs_constraint_params(sk.handle, id, b.ptr);
      return [...b.i32.subarray(0, n)];
    }));
  }

  residual(v: ArrayLike<number>): Float64Array {
    return this.eval(v).r;
  }

  /** nResiduals x nParams, row-major, as the kernel computes it. */
  jacobian(v: ArrayLike<number>): { rows: number; cols: number; data: Float64Array } {
    const { r, j, nPar } = this.eval(v);
    return { rows: r.length, cols: nPar, data: j };
  }

  private eval(v: ArrayLike<number>): { r: Float64Array; j: Float64Array; nPar: number } {
    const { nRes, nPar: width } = this.widths();
    return this.evaluated((sk, id) => withBuf(v.length, 8, (vb) => withBuf(nRes, 8, (rb) =>
      withBuf(nRes * width, 8, (jb) => {
        vb.set(v);
        const nPar = core().gcs_constraint_eval(sk.handle, id, vb.ptr, rb.ptr, jb.ptr);
        return { r: rb.f64.slice(), j: jb.f64.slice(0, nRes * nPar), nPar };
      }))));
  }

  /** Current residual norm (convenience for reporting). */
  error(): number {
    return this.evaluated((sk, id) => core().gcs_constraint_error(sk.handle, id));
  }

  /** The core's one-liner for this constraint.  Given the document it came from, every entity
   *  in it is named as the source names it (`corner distance(60) along`); without one, as the
   *  sketch does (`P0 distance(60) P1`).  The wording is the core's either way. */
  describe(doc?: { readonly handle: number }): string {
    return this.evaluated((sk, id) => takeStr(doc
      ? core().gcs_elab_describe(doc.handle, sk.handle, id)
      : core().gcs_describe(sk.handle, id)));
  }

  /** Run against the core.  A constraint the user has not added yet is placed in its entities'
   *  sketch for the call and taken out again. */
  private evaluated<T>(fn: (sk: Sketch, id: number) => T): T {
    if (this.id >= 0 && this.sketch) return fn(this.sketch, this.id);
    const sk = this.owner;
    const temp = new (this.constructor as new (...a: never[]) => Constraint)();
    temp.args = this.args.slice();
    temp.soft = this.soft;
    temp.intrinsic = this.intrinsic;
    temp.claim = this.claim;
    temp.witness = this.witness;
    temp.bind(sk);
    try {
      this.args = temp.args.slice();   // a value the core filled in belongs to the original too
      return fn(sk, temp.id);
    } finally {
      sk.remove(temp);
    }
  }
}

function fromJson(sk: Sketch, v: unknown, kind: SpecKind): unknown {
  if (ENTITY_KINDS.has(kind) && Array.isArray(v)) {
    const [w, i] = v as [string, number];
    const k = fromWire(w) as Kind;
    // a kind with no proxy here: the reference is kept as it came, and handed back the same way
    if (!KINDS.includes(k)) return v;
    return sk.entities(k)[i];
  }
  return v;
}

/** The constraint in `sk` already stating the same *relation* as `c` — the same type on the same
 *  entities, whatever number it states — or null: what an *edit* of a dimension would land on,
 *  for a caller that wants to offer one.  The app does not: it states the second dimension and
 *  lets the diagnosis say what came of it. */
export function stating(sk: Sketch, c: Constraint): Constraint | null {
  const id = withJson(c.toRecord(), (p, n) => core().gcs_constraint_stating(sk.handle, p, n));
  return (id < 0 ? null : sk.constraintById(id)) ?? null;
}

/** True when two constraints say exactly the same thing: same type, the same entities in the same
 *  roles, the same values.  `commutative` types also match with their first two entities swapped.
 *
 *  A duplicate adds equations without adding rank, and a structural matching cannot see that, so
 *  it stays invisible until some unrelated edit tips the block into a spurious over-constrained
 *  report — which is why it is worth keeping out. */
export function sameConstraint(a: Constraint, b: Constraint): boolean {
  if (a.constructor !== b.constructor) return false;
  const ea = a.entities(), eb = b.entities();
  if (!ea.length || !eb.length) return false;      // every type has one, but do not assume it
  if (ea[0].sketch !== eb[0].sketch) return false; // references into different documents
  return withJson(a.toRecord(), (ap, an) => withJson(b.toRecord(), (bp, bn) =>
    core().gcs_same_constraint(ea[0].sketch.handle, ap, an, bp, bn) === 1));
}

/* -- generated types --------------------------------------------------------- */

export type ConstraintCtor = (new (...args: any[]) => Constraint) & {
  spec: Spec;
  defaults: readonly unknown[];
  commutative: boolean;
  softByDefault: boolean;
  kernelId: number;
};

export const CONSTRAINT_TYPES: Record<string, ConstraintCtor> = {};

function make(entry: TypeEntry): ConstraintCtor {
  const spec = entry.spec.map(([n, k]) => [n, k] as const);
  const cls = class extends Constraint {
    constructor(...args: unknown[]) {
      super();
      // an omitted value takes the core's own default (a drag weight of 1, an external tangency,
      // a tangency side read off the geometry)
      this.args = spec.map((_, i) => (args[i] === undefined ? entry.defaults[i] : args[i]));
      this.soft = entry.soft;
    }
  };
  Object.defineProperty(cls, 'name', { value: entry.name });
  Object.defineProperties(cls, {
    spec: { value: spec },
    defaults: { value: entry.defaults },
    words: { value: entry.words ?? spec.map(() => null) },
    commutative: { value: entry.commutative },
    softByDefault: { value: entry.soft },
    kernelId: { value: entry.kernel },
  });
  spec.forEach(([attr, kind], i) => {
    Object.defineProperty(cls.prototype, attr, {
      get(this: Constraint) {
        this.sketch?.sync();   // a dimension's number may have moved with another's edit
        return this.args[i];
      },
      ...(PARAM_KINDS.has(kind) ? {} : {
        set(this: Constraint, v: unknown) {
          this.setValue(attr, v);
        },
      }),
    });
  });
  return cls as unknown as ConstraintCtor;
}

/** Build the classes from the core's registry.  Idempotent; run by `initCore`. */
export function initTypes(): Record<string, ConstraintCtor> {
  if (Object.keys(CONSTRAINT_TYPES).length) return CONSTRAINT_TYPES;
  for (const entry of REGISTRY().types) CONSTRAINT_TYPES[entry.name] = make(entry);
  registerConstraintFactory((sk, rec) => {
    const Cls = CONSTRAINT_TYPES[rec.type];
    const c = Object.create(Cls.prototype) as Constraint;
    c.args = [];
    c.soft = false;
    c.intrinsic = false;
    c.id = -1;
    c.sketch = sk;
    c.absorb(sk, rec);
    return c;
  });
  ({
    Coincident, Distance, Midpoint, DragTarget, Horizontal, Vertical, Parallel, Perpendicular,
    Angle, ParallelDistance, EqualLength, PointOnLine, PointLineDistance, PointOnCircle, Radius,
    EqualRadius, AnnularDistance, TangentLineCircle, TangentCircleCircle, TangentArcLine,
    TangentLineCircleAt, Symmetric, PointOnSpline, SplineTangentLine, SplineCurvature,
    Ordinate, Level, PointOnCurve, CurveTangentLine, CurveCurvature, Project,
  } = CONSTRAINT_TYPES);
  return CONSTRAINT_TYPES;
}

/* The types themselves.  They are live bindings, filled in by `initTypes` once the core is up —
 * the registry is the core's, so there is nothing to declare twice. */
export let Coincident: ConstraintCtor;
export let Distance: ConstraintCtor;
export let Midpoint: ConstraintCtor;
export let DragTarget: ConstraintCtor;
export let Horizontal: ConstraintCtor;
export let Vertical: ConstraintCtor;
export let Parallel: ConstraintCtor;
export let Perpendicular: ConstraintCtor;
export let Angle: ConstraintCtor;
export let ParallelDistance: ConstraintCtor;
export let EqualLength: ConstraintCtor;
export let PointOnLine: ConstraintCtor;
export let PointLineDistance: ConstraintCtor;
export let PointOnCircle: ConstraintCtor;
export let Radius: ConstraintCtor;
export let EqualRadius: ConstraintCtor;
export let AnnularDistance: ConstraintCtor;
export let TangentLineCircle: ConstraintCtor;
export let TangentCircleCircle: ConstraintCtor;
export let TangentArcLine: ConstraintCtor;
export let TangentLineCircleAt: ConstraintCtor;
export let Symmetric: ConstraintCtor;
export let PointOnSpline: ConstraintCtor;
export let SplineTangentLine: ConstraintCtor;
export let SplineCurvature: ConstraintCtor;
/** How far `q` stands from `p` along a direction, `(p, q, t, d, along)`: `t` an axis or a line,
 *  or left null with `along` a word the core reads it off — `x` and `y` the run and the rise in
 *  the points' view (`docs/ordinate-plan.md`).  Its form is the core's. */
export let Ordinate: ConstraintCtor;
/** The ordinate's zero, `(p, q, t, along)`: the two level along `t` — `p level(up) q`. */
export let Level: ConstraintCtor;
/** The three contacts with a curve written in the language: a point on it, a line tangent to
 *  it, a circle osculating it.  Each owns the curve's parameter, as a spline's contacts do. */
export let PointOnCurve: ConstraintCtor;
export let CurveTangentLine: ConstraintCtor;
export let CurveCurvature: ConstraintCtor;
/** `a project b`: two points are images of one point in space.  Its two plane slots are left
 *  out — the core reads them off the points' memberships, as it reads a tangency's side. */
export let Project: ConstraintCtor;

onInit(() => {
  initTypes();
});

/** Type test by name.  `instanceof` on a generated class narrows both branches to `Constraint`,
 *  which makes a chain of checks collapse to `never`; asking the constraint what it is keeps the
 *  chain readable and needs no per-type declaration. */
export function isType(c: Constraint | null | undefined, name: string): boolean {
  return !!c && c.typeName === name;
}

/** The words a constraint's slot takes, in the core's order — empty where it takes none. */
export function wordsFor(c: Constraint, slot: string): string[] {
  const i = c.spec.findIndex(([n]) => n === slot);
  const words = (c.constructor as unknown as { words?: (string[] | null)[] }).words;
  return (i < 0 ? null : words?.[i]) ?? [];
}

/** The side of its line a tangency's circle is drawn on, in the core's word; null for any other
 *  constraint, and for one no sketch holds. */
export function drawnSide(c: Constraint): string | null {
  if (c.id < 0 || !c.sketch) return null;
  return takeJson<string | null>(core().gcs_constraint_drawn_side(c.sketch.handle, c.id));
}

/** The constraint type a word (`coincident`, `parallel`, …) means between two things selected,
 *  by their kind ids, in no order — the core's own reading of the word (`word_between`), or null
 *  where it relates them neither way. */
export function wordBetween(word: string, a: number, b: number): string | null {
  const name = withStr(word, (p, n) => takeStr(core().gcs_word_between(p, n, a, b)));
  return name || null;
}

/** A constraint type by name — the generic path the toolbar applier and I/O use. */
export function type(name: string): ConstraintCtor {
  const t = initTypes()[name];
  if (!t) throw new Error(`unknown constraint type: ${name}`);
  return t;
}

export function build(name: string, args: unknown[]): Constraint {
  const Cls = type(name) as unknown as new (...a: unknown[]) => Constraint;
  return new Cls(...args);
}

/** A tangency between `a` and `b` stated *at* the point they already share — `aEnd`/`bEnd` the
 *  end of each that point is, `null` where it is on its rim — or `null` where there is no
 *  regular form.  The form is the core's table, asked rather than kept here: unstated at its
 *  contact, a held point on the rim plus the bare tangency is a double root. */
export function tangencyAt(
  a: Primitive, aEnd: string | null, b: Primitive, bEnd: string | null,
): Constraint | null {
  const e = REGISTRY().tangencyAt.find((t) =>
    t.a === a.kind && t.aEnd === aEnd && t.b === b.kind && t.bEnd === bEnd);
  if (!e) return null;
  const [x, y] = e.swap ? [b, a] : [a, b];
  if (e.at === null) return build(e.type, [x, y]);
  // the form reads the end by its word, or — between two rounds — as the point it is
  const point = REGISTRY().types.find((t) => t.name === e.type)!.spec
    .some(([name, kind]) => name === 'at' && kind === 'point');
  return build(e.type, [x, y, point ? (x as unknown as Record<string, Primitive>)[e.at] : e.at]);
}

/** DragTarget's mutable target — the one write the hot path performs. */
export function setTarget(c: Constraint, tx: number, ty: number): void {
  c.args[1] = tx;
  c.args[2] = ty;
  if (c.id >= 0 && c.sketch) core().gcs_constraint_set_target(c.sketch.handle, c.id, tx, ty);
}

export type { Param, Primitive };
