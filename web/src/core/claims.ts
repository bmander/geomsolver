/* The drawing's claims about solids and over sets of faces, judged a pose or a claim at a time.
 *
 * A claim about solids (`claim a clear(1mm) b`, `claim over turn in (0deg, 360deg) { … }`) reads
 * the solved pose and enters nothing else the diagnosis says, and judging one is seconds of solids
 * evaluated — 37 poses for a claim over a sweep.  So a page's diagnosis leaves them out
 * (`diagnose(…, { solidClaims: false })`) and a worker steps a `ClaimJudge`
 * (`program::ClaimsJudge`), saying between poses where it stands, in the core's words.  A claim over
 * a set of faces (`claim every b in bores.faces: radius(b) >= 3mm`) builds the solid the faces are
 * of, so it is judged there too, after those, a step each. */
import { core, lastError, takeJson } from './wasm.js';

/** A claim about solids or over a set of faces as the drawing states it: its statement and its
 *  words.  A curve said to lie on a face (`score in body.far`), stated or claimed, is among them,
 *  after those about solids: it is read off the solid as they are. */
export interface SolidClaim {
  stmt: number;
  text: string;
}

/** Where the judging stands: `doing` is the core's words for it, which a page shows as they are
 *  (`judging claim a clear(1mm) b (2 of 3), pose 5 of 37`); `fraction` the whole of it done. */
export interface ClaimProgress {
  doing: string;
  fraction: number;
  claim: number;
  claims: number;
  pose: number;
  poses: number;
  stmt: number | null;
}

/** What a claim came to (`ClaimsJudge::verdicts_json`): `line` is the report's own sentence for
 *  it.  A claim over a set of faces measures no one distance, and one two solids' boxes settle
 *  none at all, so neither has a `measured` or `nearest`. */
export interface ClaimVerdict {
  stmt: number;
  line: string;
  statement: string;
  verdict: 'holds' | 'sampled-success' | 'refuted' | 'undecided';
  measured: number | null;
  tolerance: number | null;
  /** Where it was measured (`clear::Nearest`): the face of each solid by path, and a world point
   *  on each — one point where they touch, and the deepest of their common material where they
   *  overlap (`deepest`). */
  nearest: Nearest | null;
}

/** The faces of a claim's two solids and the points of each where it was measured. */
export interface Nearest {
  a: string;
  b: string;
  atA: [number, number, number];
  atB: [number, number, number];
  deepest: boolean;
}

/** **The claims of one drawing, judged a pose at a time** — the drawing at the pose it stands in
 *  when the judge is made; it judges a copy, so the sketch may change or go meanwhile. */
export class ClaimJudge {
  private constructor(private h: number) {}

  /** `Document.judgeClaims` is the call: of the elaboration and the sketch by their handles. */
  static create(elab: number, sketch: number): ClaimJudge {
    const h = core().gcs_claim_judge_new(elab, sketch);
    if (!h) throw new Error(lastError());
    return new ClaimJudge(h);
  }

  /** Judge the next pose: true once every claim is judged. */
  step(): boolean {
    const r = core().gcs_claim_judge_step(this.h);
    if (r < 0) throw new Error(lastError());
    return r === 1;
  }

  progress(): ClaimProgress {
    return takeJson<ClaimProgress>(core().gcs_claim_judge_progress(this.h));
  }

  /** The verdicts so far, in the drawing's order. */
  verdicts(): ClaimVerdict[] {
    return takeJson<ClaimVerdict[]>(core().gcs_claim_judge_verdicts_json(this.h)) ?? [];
  }

  dispose(): void {
    if (this.h) core().gcs_claim_judge_free(this.h);
    this.h = 0;
  }
}
