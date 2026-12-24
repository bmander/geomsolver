/* Every pair of a drawing's solids checked for shared material (#539, #540), a step at a time:
 * where the drawing stands, or at each sample of a parameter it declares.
 *
 * Building one solid exactly, or measuring one pair, can be seconds, so a worker steps the check
 * (`clear::Checking`) and says between steps where it stands and what it has found so far, in the
 * words `solventc --interference` prints. */
import type { Nearest } from './claims.js';
import type { Sketch } from './model.js';
import { core, lastError, takeJson, withJson } from './wasm.js';

/** What to check: the solids by index, each against each, and the parameter to run over — null for
 *  where the drawing stands. */
export interface InterferenceAsk {
  solids: number[];
  over: string | null;
}

/** Where the check stands: the core's words for it, and how much of it is done. */
export interface InterferenceProgress {
  doing: string;
  fraction: number;
}

/** One finding, in the report's order: two solids sharing material, a pair it could not decide, a
 *  solid it did not check, or an instant the drawing does not reach. */
export interface InterferenceRow {
  kind: 'shared' | 'undecided' | 'unchecked' | 'missed';
  /** The report's own sentence for it. */
  said: string;
  /** The solids it is about, by index. */
  solids: number[];
  /** The parameter's value it is said at; null where the drawing stands. */
  at: number | null;
  /** How deep the pair's material is shared. */
  depth: number | null;
  /** The faces and points the depth was read at. */
  nearest: Nearest | null;
}

/** What a check has found (`report::checked_json`): the report's first line, whether every pair was
 *  checked and shares nothing, and a row a finding. */
export interface InterferenceFound {
  head: string;
  clear: boolean;
  rows: InterferenceRow[];
}

/** **A check stepped by its host**, of the drawing as it stands when the check is made: it checks a
 *  copy, so the sketch may change or go meanwhile. */
export class InterferenceCheck {
  private constructor(private h: number) {}

  static create(sk: Sketch, ask: InterferenceAsk): InterferenceCheck {
    const h = withJson(ask, (p, n) => core().gcs_interference_new(sk.handle, p, n));
    if (!h) throw new Error(lastError());
    return new InterferenceCheck(h);
  }

  /** Build the next solid or measure the next pair: true once every pair is checked. */
  step(): boolean {
    const r = core().gcs_interference_step(this.h);
    if (r < 0) throw new Error(lastError());
    return r === 1;
  }

  progress(): InterferenceProgress {
    return takeJson<InterferenceProgress>(core().gcs_interference_progress(this.h));
  }

  /** What it has found so far: all of it once it is done. */
  found(): InterferenceFound {
    return takeJson<InterferenceFound>(core().gcs_interference_found_json(this.h));
  }

  dispose(): void {
    if (this.h) core().gcs_interference_free(this.h);
    this.h = 0;
  }
}
