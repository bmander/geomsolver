/* Editing the document: adding and removing constraints, and what the selection can be told to
 * do — delete, package as a component, mark as reference geometry, copy, cut, paste, fix.  Each
 * is one thing the user did, so each is one undo entry, one solve and one diagnosis, and each
 * says what came of it. */
import type { Clip } from '../core/program.js';
import { conflictSaid } from '../core/diagnose.js';
import * as io from '../core/io.js';
import * as dim from '../core/callout.js';
import { Constraint, build, sameConstraint } from '../core/constraints.js';
import { Arc, Circle, Line, Plane, Point, Primitive, Sketch, Spline } from '../core/model.js';
import { SolveResult } from '../core/system.js';
import { objectsPicked } from './view.js';
import type { SketchView } from './view.js';

/** How far a paste lands from what it was copied from, in screen px — far enough to see, near
 *  enough to drag.  Screen-constant, so a paste looks the same at any zoom, and successive
 *  pastes cascade rather than pile up. */
const PASTE_PX = 24;

/** Add one or more constraints as a single edit: one undo entry, one solve, one
 *  diagnosis.  A multi-entity action (an equality set, Horizontal over several lines)
 *  is one thing the user did, so it should take one Ctrl+Z to undo. */
export function addConstraints(v: SketchView, ...cs: Constraint[]): void {
  if (!cs.length) return;
  v.pushUndo();
  // nothing added — every one a repeat, or the core refused it — is nothing to come back from
  if (!applyConstraints(v, ...cs).length) v.dropUndo();
}

/** The level `horizontal` or `vertical` says of two points: no step along the view's `v`, or its
 *  `u`.  The direction is a word: the core reads the axis off the view the two are drawn in. */
export function levelled(a: Point, b: Point, word: 'horizontal' | 'vertical'): Constraint {
  return build('Level', [a, b, null, word === 'horizontal' ? 'v' : 'u']);
}

/** Lines held level, or plumb, each said in the library's word for it, `horizontal l` of
 *  `std.place` (§9.9), its `use` brought in — or, where one has no name to write, as the level of
 *  its ends, whose statement mints the name.  A line that is so already is left. */
export function levelLines(v: SketchView, all: Line[], word: 'horizontal' | 'vertical'): void {
  v.syncSource();
  const have = v.sketch.userConstraints();
  const lines = all.filter((l) => {
    const c = levelled(l.p1, l.p2, word);
    return !have.some((e) => sameConstraint(e, c));
  });
  if (!lines.length) return v.onStatus(`already ${word} — nothing added`);
  const names = lines.map((l) => v.doc.nameOf(l)).filter((n): n is string => !!n);
  if (names.length < lines.length) {
    return addConstraints(v, ...lines.map((l) => levelled(l.p1, l.p2, word)));
  }
  // the lines cross the edits by name, and the whole is one step back
  let made = 0;
  for (const l of names) {
    const e = v.doc.writeWord({ id: `std.place.${word} (prefix)`, args: { l } });
    if (v.apply(e) && made++) v.dropUndo();
  }
}

/** The same, without the undo entry: for an edit that is still being made, and so does not
 *  know yet whether it will come to anything.  Returns the ones that were actually added.
 *
 *  A *relation* that repeats one the sketch already has is dropped: it says nothing the sketch
 *  does not already say, and it adds equations without adding rank, which the structural check
 *  cannot see — so it lurks until an unrelated edit tips its block into a spurious
 *  over-constrained report, a long way from the click that caused it.
 *
 *  A *dimension* is not dropped, even an identical one.  It states a number, and whether a
 *  second number on the same feature is redundant or a contradiction is what the solve and the
 *  diagnosis are for: it comes back as `over` with both named, which is something the drawing
 *  can show and the user can act on.  Refusing it here would decide that quietly instead. */
export function applyConstraints(v: SketchView, ...cs: Constraint[]): Constraint[] {
  if (!cs.length) return [];
  const have = v.sketch.userConstraints();
  const fresh: Constraint[] = [];
  for (const c of cs) {                        // ...against this batch too, not just the sketch
    const dup = !c.dimensions().length
      && (have.some((e) => sameConstraint(e, c)) || fresh.some((e) => sameConstraint(e, c)));
    if (!dup) fresh.push(c);
  }
  if (!fresh.length) {
    const kinds = [...new Set(cs.map((c) => c.typeName))].join(' + ');
    v.onStatus(`${kinds} is already on this selection — nothing added`);
    return [];
  }
  const skipped = cs.length - fresh.length;
  cs = fresh;
  const impliedBefore = new Set(v.diagnosis?.implied ?? []);
  // the core may refuse one outright — a `project` between two points of one view, or of a
  // point on no view — and its message is the whole of what there is to say.  Whatever of the
  // batch was bound before the refusal comes back out, so a refused edit is no edit at all.
  try {
    v.sketch.add(...cs);
  } catch (err) {
    for (const c of cs) if (c.id >= 0 && c.sketch === v.sketch) v.sketch.remove(c);
    v.onStatus((err as Error).message);
    return [];
  }
  const res = v.afterEdit();
  // a dimension still being carried has not been judged — `afterEdit` did not diagnose it —
  // so what it came to is reported when it lands instead of now
  if (!v.liveDim?.placing) reportAdded(v, cs, skipped, impliedBefore, res);
  return cs;
}

/** What the sketch made of what was just added.  Said once, from a fresh diagnosis: which is
 *  why a dimension being placed waits until it lands to hear it. */
export function reportAdded(v: SketchView, cs: Constraint[], skipped: number,
                            impliedBefore: Set<Constraint>, res: SolveResult | null): void {
  const d = v.diagnosis;
  const st = d?.status ?? 'well';
  const kinds = [...new Set(cs.map((c) => c.typeName))].join(' + ');
  const what = cs.length === 1 ? kinds : `${cs.length} × ${kinds}`;
  const dup = skipped ? ` (${skipped} duplicate${skipped > 1 ? 's' : ''} skipped)` : '';
  // a new theorem is worth a word (the user may not have seen it coming), in the register of
  // a remark rather than a warning: the sketch is consistent and nothing needs doing
  const newlyImplied = (d?.implied ?? []).filter((k) => !impliedBefore.has(k));
  const why = st === 'conflict' && d?.conflicts?.length
    ? ` — CONFLICT, remove one of: ${conflictSaid(d, v.doc).join(', ')}`
    : st === 'over' ? ' — redundant (consistent) with existing constraints'
    : res && !res.settled
    ? ` — solver did NOT converge${d?.searching ? '; looking for what conflicts' : ''}`
    : newlyImplied.length
    ? ` — consistent; ${newlyImplied.map((k) => io.describe(k, v.doc)).join(', ')} now follow from the rest`
    : '';
  v.onStatus(`added ${what}${dup}${why}`);
}

export function removeConstraint(v: SketchView, c: Constraint): void {
  v.pushUndo();
  v.sketch.remove(c);
  v.afterEdit();
}
/** Delete what is selected — as a **source edit**: the statements that declare them go, and every
 *  statement that named one goes with them, which is the rule `graft::without` follows on a sketch
 *  said about text instead.  A rebuild would have been simpler and would have flattened the
 *  document to a list of points on the first deletion; this leaves everything else written.
 *
 *  Everything selected goes **except** what came out of a component: there is no one statement to
 *  delete for that, and taking the component out is a far larger edit than the gesture asked for.
 *  So a band swept over the drawing that also caught the standard datums deletes the drawing, and
 *  says what it left; it is refused only when that is all there was. */
export function deleteSelected(v: SketchView): void {
  // the traced picture, when that is what is selected — which is the only time it can be, the
  // two selections being exclusive.  It is not in the document, so this is not an `apply`:
  // nothing is spliced, nothing is solved and there is nothing for undo to come back to.
  if (v.underlay?.picked) {
    v.removeImage();          // which says so itself, so the menu item and this agree
    return;
  }
  // the solids, when they are what is selected — the selections being exclusive, again.  A face
  // or an edge has no statement of its own: it stands for the object it is part of
  const solids = objectsPicked(v.selectedSolids);
  if (solids.length) {
    const refs = solids.map((s) => ({ ref: ['solid', s.index] as const }));
    const what = solids.length === 1 ? solids[0].name : `${solids.length} solids`;
    if (v.apply(v.doc.remove(refs), `deleted ${what}`)) v.onSelect();
    return;
  }
  if (!v.selected.length) {
    // a set is drawn because a point is put on it, and what it is stays written: neither is this
    // key's to take
    if (v.selectedSets.length) v.onStatus('a set is taken away where it is written, in the program');
    return;
  }
  const e = v.doc.remove(v.selected);
  const n = v.selected.length - e.kept;
  const left = e.kept ? `; ${e.kept} made by a component stay` : '';
  if (!v.apply(e, `deleted ${n} entit${n === 1 ? 'y' : 'ies'}${left}`)) return;
  // what stayed was never what the gesture was for, so it does not stay selected either
  v.selected = [];
  v.onSelect();
}

/** Package the selection as a component of the document (`edit::make_component`): what made
 *  it moves into a `component` definition, one instance of it stands where it was, and the
 *  drawing is the same drawing.  `name` is the component's, else the core mints one.  What a
 *  module made (std's datums, which a band over the origin catches) stays, and is said.
 *
 *  The selection follows what was packaged: it is named through the instance now (`a` is
 *  `part0.a`), so it is carried across by those names rather than the ones it had. */
export function makeComponent(v: SketchView, name?: string): boolean {
  if (!v.selected.length) {
    v.onStatus('select what the component is to be made of');
    return false;
  }
  const held = v.selected.map((p) => v.doc.nameOf(p)).filter((n): n is string => !!n);
  const e = v.doc.makeComponent(v.selected, [], name);
  const [comp, inst] = e.names;
  const left = e.kept ? `; ${e.kept} made by a module stay${e.kept === 1 ? 's' : ''}` : '';
  if (!v.apply(e, `made component ${comp}, drawn as ${inst}${left}`)) return false;
  v.selected = held.flatMap((n) => v.doc.entity(`${inst}.${n}`) ?? []);
  v.onSelect();
  return true;
}

/** Flip reference/normal on the selected lines, circles and arcs. */
export function toggleConstructionSelected(v: SketchView): void {
  const ents = v.selected.filter(
    (e): e is Line | Circle | Arc => e instanceof Line || e instanceof Circle || e instanceof Arc,
  );
  if (!ents.length) {
    v.onStatus('select line(s), circle(s) or arc(s) to toggle reference geometry');
    return;
  }
  v.pushUndo();
  // `construction` is a *class* now, and the base sheet is what draws it dashed: the toggle
  // sets and clears the name, and knows nothing about what it looks like
  const all = ents.every((e) => e.hasClass('construction'));
  for (const e of ents) e.setClass('construction', !all);
  v.onStatus(`${ents.length} entit${ents.length === 1 ? 'y' : 'ies'} `
    + `${all ? 'back to normal geometry' : 'marked as construction'}`);
  v.syncSource();      // a flag is document state, so the source has to say so
  v.onChanged();
  v.draw();
}

/** Copy the selection.  Returns what went onto the clipboard, so the caller can say so; a
 *  selection nothing came of leaves the previous clipboard alone — `REFUSED` where that is
 *  because a curve picked cannot be copied, which is said here. */
export function copySelected(v: SketchView): number {
  if (!v.selected.length) return 0;
  const clip = v.doc.copy(v.selected);
  const n = drawn(clip.sketch, [...clip.sketch.primitives(), ...clip.sketch.curves]).length;
  if (!n) {
    clip.sketch.dispose();
    if (!clip.left) return 0;
    v.onStatus('not copied: only a curve a component traces is said apart from its drawing');
    return REFUSED;
  }
  v.clipboard?.sketch.dispose();
  v.clipboard = clip;
  v.pastes = 0;
  return n;
}

/** A clipboard command that was refused, and has said why. */
export const REFUSED = -1;

/** What was picked and what it is made of: the plane it is drawn in rides along on a copy, origin
 *  and all, and is no part of what the person copied or pasted. */
function drawn(sk: Sketch, es: Primitive[]): Primitive[] {
  return es.filter((e) => !(e instanceof Plane) && !sk.planes.some((pl) => pl.origin === e));
}

/** Copy the selection and take it out of the sketch — but not where a curve in it was not copied,
 *  which taking it out would lose. */
export function cutSelected(v: SketchView): number {
  const n = copySelected(v);
  if (n > 0 && v.clipboard?.left) {
    v.onStatus('copied, not cut: a curve in the selection stays with its drawing');
    return REFUSED;
  }
  if (n > 0) deleteSelected(v);
  return n;
}

/** Paste the clipboard, nudged clear of whatever it landed on and left selected, so it can be
 *  dragged where it belongs straight away.  The copy is independent: it brings its own
 *  constraints and is joined to nothing. */
export function pasteClipboard(v: SketchView): number {
  const clip = v.clipboard;
  if (!clip || !clip.sketch.primitives().length && !clip.sketch.curves.length) return 0;
  const nth = v.pastes + 1;
  const d = v.world(PASTE_PX * nth);
  if (clip.source) return pasteWritten(v, clip, d, nth);
  v.pushUndo();
  v.pastes = nth;
  const made = drawn(v.sketch, io.paste(v.sketch, clip.sketch, d, -d));
  v.selected = made;
  v.litConstraint = null;
  v.highlight = [];
  v.releasePlan();
  v.afterEdit();
  v.onSelect();
  return made.length;
}

/** A paste with a traced curve in it, which is an edit of the program: the component the curve is
 *  traced by is text, and comes as text (`edit::paste`).  Refused, in the core's words, where the
 *  curve would not come out as it was copied. */
function pasteWritten(v: SketchView, clip: Clip, d: number, nth: number): number {
  const e = v.doc.paste(clip, d, -d);
  if (!v.apply(e)) return REFUSED;
  v.pastes = nth;                  // taking the text started the cascade over
  v.selected = drawn(v.sketch, e.names.flatMap((n) => v.doc.entity(n) ?? []));
  v.draw();
  v.onSelect();
  return v.selected.length;
}

/** Put dimension callouts back where the layout would place them: one of them, or all of
 *  them.  A drawing that has been rearranged by hand and then edited into a mess needs a way
 *  back, and this is it. */
export function resetCallouts(v: SketchView, c?: Constraint | null): number {
  const cs = c ? [c] : v.sketch.userConstraints();
  const before = v.source;
  const n = cs.filter((k) => dim.reset(v.sketch, k.id)).length;
  if (!n) return 0;             // nothing was out of place: no edit, and no history entry
  v.pushUndo(before);
  v.draw();
  return n;
}

export function toggleFixSelected(v: SketchView): void {
  const pts = v.selected.filter((e): e is Point => e instanceof Point);
  if (!pts.length) return;
  v.pushUndo();
  const allFixed = pts.every((p) => p.isFixed);
  for (const p of pts) p.fix(!allFixed);
  v.afterEdit();
}

/** Another control point on `curve`, nearest (x, y).  The curve does not move: this is knot
 *  insertion, so every contact keeps its parameter and its place, and the sketch stays solved.
 *  It is `closest` that turns the click into a parameter — the same projection the pick test
 *  used to decide the click was on this curve at all. */
export function insertControl(v: SketchView, curve: Spline, x: number, y: number): void {
  v.pushUndo();
  const made = curve.insertControl(curve.closest(x, y).t);
  if (!made) {
    v.dropUndo();
    v.onStatus('no control point can be added there');
    return;
  }
  v.selected = [made];
  v.releasePlan();
  v.afterEdit();
  v.onSelect();
  v.onStatus(`${curve.name} now has ${curve.ctrl.length} control points`);
}
