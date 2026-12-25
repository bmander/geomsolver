/* A sketch as the core's own JSON writer has it: what a test compares two sketches by.
 *
 * The app writes no such file — a document is saved as its source (#6).  This is kept for the tests
 * because it is independent of the printer: two sketches compared by their source go through the
 * printer both times, so a field it dropped would be missing from both and never seen. */
import type { Sketch } from '../core/model.js';
import { core, takeStr } from '../core/wasm.js';

export interface SketchJSON {
  version: number;
  points: { x: number; y: number; fixed: boolean }[];
  lines: { p1: number; p2: number; class: string[] }[];
  circles: { center: number; r: number; fixed: boolean; class: string[] }[];
  arcs: { center: number; start: number; end: number; r: number; fixed: boolean; class: string[] }[];
  constraints: { type: string; args: unknown[] }[];
  branches: Record<string, number>;
  /** The unit a `unit` line named — `null` where none did, and the document is in millimetres
   *  (Solvent §3.3.2). */
  unit: string | null;
}

export function dumps(sk: Sketch, space = -1): string {
  return takeStr(core().gcs_sketch_to_json(sk.handle, space));
}

export function toJSON(sk: Sketch): SketchJSON {
  return JSON.parse(dumps(sk)) as SketchJSON;
}
