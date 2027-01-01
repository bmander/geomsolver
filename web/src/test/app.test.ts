/* The app layer: `SketchView`'s gesture and animation lifecycles, against a stubbed canvas.
 *
 * These are the parts of the front end that own core handles — a drag, a compiled plan, an
 * interval — and the bugs worth a test here are the ones where a handle outlives what it was made
 * for. */
import assert from 'node:assert/strict';
import { readFileSync, readdirSync } from 'node:fs';
import test from 'node:test';

import * as C from '../core/constraints.js';
import { Constraint } from '../core/constraints.js';
import * as examples from '../core/examples.js';
import * as io from '../core/io.js';
import { Axis, Line, Plane, Point, Sketch, Traced, dimensionBetweenLines } from '../core/model.js';
import { Document, fromSketch } from '../core/program.js';
import { meant, sortSelection, stated } from '../app/relate.js';
import type { Diagnosis } from '../core/diagnose.js';
import { callouts, pairOf } from '../core/callout.js';
import type { PairDimension } from '../core/callout.js';
import { PlanDrag } from '../core/decompose.js';
import { solve } from '../core/system.js';
import { DimAlt, SketchView, partOf } from '../app/view.js';
import { clipPlane, reachAlong } from '../core/section.js';
import { hitName } from '../app/view.js';
import type { Hit, SolidPick } from '../app/view.js';
import { eyeFrame, lookOf, pickEdgeSeen, roundSize, solidEdges } from '../core/workspace.js';
import { overview3 } from '../core/overview.js';
import type { SolidEdge } from '../core/workspace.js';
import { importedJson, openedFile, savedFile } from '../app/files.js';
import { contains, corners, toImage, toWorld } from '../app/underlay.js';
import type { Bitmap } from '../app/underlay.js';
import { initCore } from '../core/wasm.js';
import { canvasOf, fakeCanvas, pointer } from './canvas.js';
import { click, clickSeen, clickWith, docView, seenAt } from './views.js';
import { dumps } from './saved.js';
import { paintCallouts } from '../app/paint.js';
import { ScenarioReading, readScenarios, typed } from '../app/scenario-view.js';
import type { ReadWorker, Reading, ScenarioFrame, ScenarioJob } from '../app/scenario-view.js';

// the view schedules its repaints; nothing is being looked at, so run them inline
(globalThis as { requestAnimationFrame?: unknown }).requestAnimationFrame ??=
  (fn: FrameRequestCallback) => { fn(0); return 0; };
(globalThis as { cancelAnimationFrame?: unknown }).cancelAnimationFrame ??= () => {};

await initCore();

/** A fixed base with one free apex, over-determined once the apex is pinned — so a drag on it
 *  takes the numeric path, with a core handle of its own to keep alive and to free. */
function pinnedApex(): Sketch {
  const sk = new Sketch();
  const a = sk.point(0, 0, true), b = sk.point(10, 0, true), c = sk.point(5, 4);
  sk.add(new C.Distance(a, c, 6.4), new C.Distance(b, c, 6.4));
  return sk;
}

/** A view on a sketch built by hand — lifted into the program it is written as, because that is
 *  what a view holds now.  What the view draws is the *elaboration*, a different sketch with the
 *  same numbers in the same order, so a test may still measure through the one it built but must
 *  compare identity against `view.sketch`. */
function viewOn(sk: Sketch): SketchView {
  const view = new SketchView(fakeCanvas(), Document.read(fromSketch(sk)));
  view.autoSolve = false;
  return view;
}

const PROJECTED_CIRCLE = 'use std\nuse std.solids\nin std.front {\no := point\nrim := circle(center: o) hint(r: 10)\n}\n'
  + 'body := solid(std.solids.Prism(face(rim), from: -8, to: 0))\n';

test('project file navigation isolates undo and clears pending model interactions', (t) => {
  const v = new SketchView(fakeCanvas(), Document.read('a := point hint(x: 10)\n'));
  t.after(() => { v.doc.dispose(); });
  v.pushUndo();
  v.setProgram('a := point hint(x: 20)\n');
  v.setTool('line');
  v.pending = [v.sketch.points[0]];
  v.pauseEditing();
  assert.equal(v.pending.length, 0);
  let loads = 0;
  v.onLoad = () => { loads++; };
  const other = 'b := point hint(x: 30)\n';
  assert.equal(v.openProjectFile(other), true);
  assert.equal(loads, 0, 'switching files must not reset the containing project');
  v.undo();
  assert.equal(v.source, other, 'undo cannot restore another file into this one');
  v.pushUndo();
  v.setProgram('b := point hint(x: 40)\n');
  v.undo();
  assert.equal(v.source, other, 'edits within the new file remain undoable');
});

test('the model canvas calls out its dimensions, and off shows only the one being edited', (t) => {
  t.mock.method(globalThis, 'requestAnimationFrame', () => 1);
  const v = new SketchView(fakeCanvas(), Document.read(examples.source('rect_fillets')));
  t.after(() => { v.doc.dispose(); });
  const painted: string[] = [];
  v.ctx = new Proxy(v.ctx, { get: (target, key) => key === 'fillText'
    ? (text: string) => painted.push(text) : Reflect.get(target, key) });
  const all = callouts(v.sketch, v.unit).items;
  assert.ok(all.length > 1);
  assert.equal(v.showDimensions, true, 'callouts are on by default');
  paintCallouts(v);
  assert.equal(painted.length, all.length);

  v.showDimensions = false;
  painted.length = 0;
  paintCallouts(v);
  assert.equal(painted.length, 0);
  const target = v.sketch.constraintById(all[0].id)!;
  assert.ok(v.startDimension([target], false, null));
  paintCallouts(v);
  assert.deepEqual(painted, [all[0].text]);
  assert.equal(v.showDimensions, false, 'editing does not switch them all back on');
  assert.deepEqual(callouts(v.sketch, v.unit, []).items, []);

  v.load(examples.source('square'));
  assert.equal(v.showDimensions, false, 'the choice is view state and survives a load');
});

test('a second pointer does not take over a live drag', () => {
  const sk = pinnedApex();
  const view = viewOn(sk);
  const cv = canvasOf(view);
  const apex = view.sketch.points[2];
  const [sx, sy] = view.w2s(...apex.xy);

  cv.fire('pointerdown', pointer(sx, sy, { pointerId: 1 }));
  assert.deepEqual(view.selected, [apex]);
  assert.equal(PlanDrag.live, 1, 'the drag should have a live handle');

  // a second finger, far from anything: on its own that would clear the selection and start a
  // rubber band, dropping the live drag with its core handle and its target still in the sketch
  cv.fire('pointerdown', pointer(sx + 300, sy + 300, { pointerId: 2 }));
  cv.fire('pointermove', pointer(sx + 320, sy + 320, { pointerId: 2 }));
  cv.fire('pointerup', pointer(sx + 320, sy + 320, { pointerId: 2 }));
  assert.deepEqual(view.selected, [apex], 'the second pointer took over');
  assert.equal(PlanDrag.live, 1, 'the first drag was dropped without ending');

  cv.fire('pointerup', pointer(sx, sy, { pointerId: 1 }));
  assert.equal(PlanDrag.live, 0, 'ending the drag has to free its handle');
});

test('a cancelled pointer ends the drag it owned', () => {
  const sk = pinnedApex();
  const view = viewOn(sk);
  const cv = canvasOf(view);
  const [sx, sy] = view.w2s(...sk.points[2].xy);

  cv.fire('pointerdown', pointer(sx, sy, { pointerId: 1 }));
  assert.equal(PlanDrag.live, 1);
  cv.fire('pointercancel', pointer(sx, sy, { pointerId: 1 }));
  assert.equal(PlanDrag.live, 0, 'a cancelled touch left the drag behind');

  // and the view is usable afterwards: a fresh press starts a fresh drag
  cv.fire('pointerdown', pointer(sx, sy, { pointerId: 3 }));
  assert.equal(PlanDrag.live, 1);
  cv.fire('pointerup', pointer(sx, sy, { pointerId: 3 }));
  assert.equal(PlanDrag.live, 0);
});

test('losing pointer capture ends the drag too', () => {
  const sk = pinnedApex();
  const view = viewOn(sk);
  const cv = canvasOf(view);
  const [sx, sy] = view.w2s(...sk.points[2].xy);

  cv.fire('pointerdown', pointer(sx, sy, { pointerId: 1 }));
  assert.equal(PlanDrag.live, 1);
  cv.fire('lostpointercapture', pointer(sx, sy, { pointerId: 1 }));
  assert.equal(PlanDrag.live, 0);
});

test('letting go of one copy says once what the source cannot keep', (t) => {
  const view = new SketchView(fakeCanvas(), Document.read(
    'use std\nin std.front {\n  repeat 3 as i {\n    p := point hint((10 * i, 0))\n  }\n}\n'));
  t.after(() => { view.doc.dispose(); });
  const said: string[] = [];
  view.onStatus = (m) => { said.push(m); };
  const cv = canvasOf(view);
  const p = view.sketch.points.find((q) => q.x.value === 20)!;
  const [sx, sy] = view.camOf(view.viewOf(p))!.w2s(...p.xy);
  cv.fire('pointerdown', pointer(sx, sy, { pointerId: 1 }));
  cv.fire('pointermove', pointer(sx + 15, sy + 10, { pointerId: 1 }));
  cv.fire('pointermove', pointer(sx + 30, sy + 20, { pointerId: 1 }));
  assert.deepEqual(said, [], 'nothing is said while it moves');
  cv.fire('pointerup', pointer(sx + 30, sy + 20, { pointerId: 1 }));
  assert.deepEqual(said, ['`p` is one statement of 3 copies: where it was dragged is not kept']);
  assert.notEqual(p.x.value, 20, 'the drawing stays where it was left');
});

test('a point in space is dragged where the eye sees it', (t) => {
  const view = new SketchView(fakeCanvas(), Document.read('l := line\n'));
  t.after(() => { view.doc.dispose(); });
  view.orbit = { az: 0.6, el: 0.4 };                   // three quarters: depth is not the page's y
  const cv = canvasOf(view);
  const end = view.sketch.points[1];
  assert.ok(view.inSpace(end), 'a line no `in` reaches stands in space');
  const [sx, sy] = view.seen(end);
  const before = view.source;

  cv.fire('pointerdown', pointer(sx, sy, { pointerId: 1 }));
  assert.equal(PlanDrag.live, 1, 'a press on a point in space starts a drag');
  cv.fire('pointermove', pointer(sx + 40, sy + 25, { pointerId: 1 }));
  const [ex, ey] = view.seen(end);
  assert.ok(Math.hypot(ex - sx - 40, ey - sy - 25) < 1e-6, `seen at (${ex}, ${ey})`);
  cv.fire('pointerup', pointer(sx + 40, sy + 25, { pointerId: 1 }));
  assert.equal(PlanDrag.live, 0);
  assert.notEqual(view.source, before, 'the drag is written back as the end\'s seeds');
  const [fx, fy] = view.seen(view.sketch.points[1]);
  assert.ok(Math.hypot(fx - sx - 40, fy - sy - 25) < 1e-6, 'and the source says where it went');
});

/* -- navigating: pinch, trackpad ------------------------------------------------------- */

const finger = (x: number, y: number, id: number): Record<string, unknown> =>
  pointer(x, y, { pointerId: id, pointerType: 'touch' });

test('two fingers pinch the workspace about their middle and carry it with them', () => {
  const sk = pinnedApex();
  const view = viewOn(sk);
  view.setTool('point');                     // a press would add a point: a pinch must not
  const cv = canvasOf(view);
  const before = view.source;
  const scale = view.cam.scale;
  const anchor = view.cam.s2w(400, 300);

  cv.fire('pointerdown', finger(350, 300, 1));
  cv.fire('pointerdown', finger(450, 300, 2));
  cv.fire('pointermove', finger(300, 300, 1));
  cv.fire('pointermove', finger(500, 300, 2));
  assert.ok(Math.abs(view.cam.scale / scale - 2) < 1e-12, 'twice the spread is twice the zoom');
  const still = view.cam.s2w(400, 300);
  assert.ok(Math.hypot(still[0] - anchor[0], still[1] - anchor[1]) < 1e-9,
    'what is between the fingers stays between them');

  cv.fire('pointermove', finger(330, 340, 1));
  cv.fire('pointermove', finger(530, 340, 2));
  const carried = view.cam.s2w(430, 340);
  assert.ok(Math.hypot(carried[0] - anchor[0], carried[1] - anchor[1]) < 1e-9,
    'and moving them together pans');

  cv.fire('pointerup', finger(330, 340, 1));
  cv.fire('pointermove', finger(560, 360, 2));   // the finger left down does nothing
  cv.fire('pointerup', finger(560, 360, 2));
  assert.equal(view.source, before, 'the first finger\'s press was the pinch\'s, not the tool\'s');
  assert.equal(PlanDrag.live, 0);
  assert.equal(view.gesturePointer, null);
});

test('a lone finger is a pointer: it drags, and a second finger settles the drag', () => {
  const sk = pinnedApex();
  const view = viewOn(sk);
  const cv = canvasOf(view);
  const apex = view.sketch.points[2];
  const [sx, sy] = view.w2s(...apex.xy);

  cv.fire('pointerdown', finger(sx, sy, 1));
  assert.equal(PlanDrag.live, 0, 'held back until it is sure to be one finger');
  cv.fire('pointermove', finger(sx + 20, sy, 1));
  assert.equal(PlanDrag.live, 1, 'moved past the slop, the press is the drag\'s');
  assert.deepEqual(view.selected, [apex]);

  const scale = view.cam.scale;
  cv.fire('pointerdown', finger(sx + 200, sy, 2));
  assert.equal(PlanDrag.live, 0, 'the second finger ended the drag, freeing its handle');
  cv.fire('pointermove', finger(sx + 300, sy, 2));
  assert.ok(view.cam.scale > scale, 'and the two pinch');
  cv.fire('pointerup', finger(sx + 20, sy, 1));
  cv.fire('pointerup', finger(sx + 300, sy, 2));
  assert.equal(PlanDrag.live, 0);
});

test('a tap is a click', () => {
  const sk = pinnedApex();
  const view = viewOn(sk);
  const cv = canvasOf(view);
  const apex = view.sketch.points[2];
  const [sx, sy] = view.w2s(...apex.xy);
  cv.fire('pointerdown', finger(sx, sy, 1));
  cv.fire('pointerup', finger(sx, sy, 1));
  assert.deepEqual(view.selected, [apex]);
  assert.equal(PlanDrag.live, 0);
  assert.equal(view.gesturePointer, null);
});

test('a tap reaches as far as a fingertip covers, and a cursor only its own tolerance', () => {
  const sk = pinnedApex();
  const view = viewOn(sk);
  const cv = canvasOf(view);
  const apex = view.sketch.points[2];
  const [sx, sy] = view.w2s(...apex.xy);
  const near = sy - 16;                       // past a cursor's 8 px, inside a finger's 22
  cv.fire('pointerdown', pointer(sx, near, { pointerType: 'mouse' }));
  cv.fire('pointerup', pointer(sx, near, { pointerType: 'mouse' }));
  // (the front's pane runs round the drawing just there: a click on its frame is the plane's)
  assert.ok(!view.selected.includes(apex), 'a click that far off does not pick the point');
  cv.fire('pointerdown', finger(sx, near, 1));
  cv.fire('pointerup', finger(sx, near, 1));
  assert.deepEqual(view.selected, [apex], 'a tap there lands on the point');
  cv.fire('pointermove', pointer(sx, near, { pointerType: 'mouse', buttons: 0 }));
  assert.equal(view.pickPx, 8, 'and the mouse coming back takes its own tolerance back');
});

test('a trackpad pinches by ctrl and its wheel, and pans by scrolling', () => {
  const view = viewOn(pinnedApex());
  const cv = canvasOf(view);
  const wheel = (init: Record<string, unknown>): void => cv.fire('wheel',
    { clientX: 400, clientY: 300, deltaX: 0, deltaY: 0, deltaMode: 0, ctrlKey: false, ...init });
  const at = (): [number, number] => view.cam.s2w(400, 300);

  const scale = view.cam.scale, anchor = at();
  wheel({ ctrlKey: true, deltaY: -10 });
  assert.ok(view.cam.scale > scale, 'pinching out zooms in');
  assert.ok(Math.hypot(at()[0] - anchor[0], at()[1] - anchor[1]) < 1e-9, 'about the cursor');

  const zoomed = view.cam.scale, x = view.cam.originX, y = view.cam.originY;
  wheel({ deltaX: 12, deltaY: 5 });
  assert.equal(view.cam.scale, zoomed, 'a scroll does not zoom');
  assert.deepEqual([view.cam.originX, view.cam.originY], [x - 12, y - 5]);
  wheel({ deltaY: 7, wheelDeltaY: -21 });       // straight down, as only a trackpad reports it
  assert.deepEqual([view.cam.originX, view.cam.originY], [x - 12, y - 12]);

  wheel({ deltaY: -100, wheelDeltaY: 120 });    // a wheel's notch still zooms
  assert.ok(view.cam.scale > zoomed);
});

/* -- dimension callouts ---------------------------------------------------------------- */

/** A dimensioned span, drawn: two points 60 apart with a Distance on them. */
function dimensioned(): Sketch {
  const sk = new Sketch();
  const a = sk.point(0, 0, true), b = sk.point(60, 0);
  sk.add(new C.Distance(a, b, 60));
  return sk;
}

test('the drawing calls out every dimension it has', () => {
  const sk = dimensioned();
  const view = viewOn(sk);
  view.draw();                     // paint them too, so the painter is exercised as well
  const cs = callouts(view.sketch, view.unit);
  assert.equal(cs.items.length, 1);
  assert.equal(cs.items[0].text, '60');
  assert.equal(cs.items[0].id, view.sketch.userConstraints()[0].id);
  assert.ok(cs.items[0].solid.length >= 1 && cs.items[0].arrows.length === 2);
  assert.ok(cs.font > 0 && cs.arrow > 0 && cs.barb > 0, 'the drawing style comes from the core');
});

test('clicking a callout picks its constraint instead of the geometry', () => {
  const sk = dimensioned();
  const view = viewOn(sk);
  const cv = canvasOf(view);
  view.draw();
  const picked: Constraint[] = [];
  view.onPickConstraint = (c) => picked.push(c);

  const [ax, ay] = view.w2s(...sk.points[0].xy);
  cv.fire('pointerdown', pointer(ax, ay - 30));   // on the dimension line, above the span
  cv.fire('pointerup', pointer(ax, ay - 30));
  assert.deepEqual(picked, [view.sketch.userConstraints()[0]]);
  assert.deepEqual(view.selected, [], 'a dimension is not part of the geometry selection');
});

test('a click that misses every callout still reaches the sketch', () => {
  const sk = dimensioned();
  const view = viewOn(sk);
  const cv = canvasOf(view);
  view.draw();
  let picked = 0;
  view.onPickConstraint = () => { picked += 1; };

  const [bx, by] = view.w2s(...sk.points[1].xy);
  cv.fire('pointerdown', pointer(bx, by));
  cv.fire('pointerup', pointer(bx, by));
  assert.equal(picked, 0);
  assert.deepEqual(view.selected, [view.sketch.points[1]]);
});

test("a radius's leader does not shadow the centre it comes out of", () => {
  // the figure runs from the centre to the rim, so the one point a circle has lies on the
  // callout: a press there means the point, which is the thing the next constraint is about
  const built = new Sketch();
  const circle0 = built.circle(built.point(0, 0), 20);
  built.add(new C.Radius(circle0, 20));
  const view = viewOn(built);
  const c = view.sketch.points[0];
  const cv = canvasOf(view);
  view.draw();
  let picked = 0;
  view.onPickConstraint = () => { picked += 1; };

  const [cx, cy] = view.w2s(...c.xy);
  assert.equal(view.pickCallout(cx, cy), null, 'the callout claimed the centre');
  cv.fire('pointerdown', pointer(cx, cy));
  cv.fire('pointerup', pointer(cx, cy));
  assert.equal(picked, 0);
  assert.deepEqual(view.selected, [c]);

  // and the callout is still there to be taken hold of, out along the leader
  const k = callouts(view.sketch, view.unit).items[0];
  assert.ok(view.pickCallout(...view.w2s(k.arrows[0].at[0], k.arrows[0].at[1])));
});

test('double-clicking a callout opens its value', () => {
  const sk = dimensioned();
  const view = viewOn(sk);
  const cv = canvasOf(view);
  view.draw();
  const edited: Constraint[] = [];
  view.onEditConstraint = (c) => edited.push(c);

  const [ax, ay] = view.w2s(...sk.points[0].xy);
  cv.fire('dblclick', { clientX: ax, clientY: ay - 30 });
  assert.deepEqual(edited, [view.sketch.userConstraints()[0]]);
  cv.fire('dblclick', { clientX: ax, clientY: ay + 200 });
  assert.equal(edited.length, 1, 'a double-click on empty canvas edits nothing');
});

test('switching the dimensions off leaves nothing to click on', () => {
  const sk = dimensioned();
  const view = viewOn(sk);
  view.showDimensions = false;
  view.draw();
  const [ax, ay] = view.w2s(...sk.points[0].xy);
  assert.equal(view.pickCallout(ax, ay - 30), null);
});

/** Where the dimension line sits, in screen y — what dragging a linear callout moves. */
function dimY(view: SketchView, sk: Sketch): number {
  const k = callouts(sk, view.unit).items[0];
  return view.w2s(k.solid[0][0][0], k.solid[0][0][1])[1];
}

test('dragging a callout moves it, and it stays moved', () => {
  const sk = dimensioned();
  const view = viewOn(sk);
  const cv = canvasOf(view);
  view.draw();
  const before = dimY(view, view.sketch);
  const [ax] = view.w2s(...view.sketch.points[0].xy);

  cv.fire('pointerdown', pointer(ax, before));      // take hold of the dimension line
  cv.fire('pointermove', pointer(ax, before - 60));
  cv.fire('pointerup', pointer(ax, before - 60));
  const after = dimY(view, view.sketch);
  assert.ok(Math.abs(after - (before - 60)) < 1, `${before} → ${after}`);

  // it is the document that remembers, so it survives a re-solve and a round trip
  view.solveNow();
  assert.ok(Math.abs(dimY(view, view.sketch) - after) < 1e-6, 'a solve moved the callout');
  const reloaded = io.loads(dumps(view.sketch));
  const view2 = viewOn(reloaded);
  Object.assign(view2.cam, view.cam);       // the same camera, so the same screen positions
  assert.ok(Math.abs(dimY(view2, reloaded) - after) < 1e-6, 'the placement did not save');
});

test('a callout follows the point it was grabbed at, not the pointer', () => {
  const sk = dimensioned();
  const view = viewOn(sk);
  const cv = canvasOf(view);
  view.draw();
  const before = dimY(view, view.sketch);
  const [ax] = view.w2s(...view.sketch.points[0].xy);

  // press 6px below the line, then move 40px up: the line should move 40, not 46
  cv.fire('pointerdown', pointer(ax, before + 6));
  cv.fire('pointermove', pointer(ax, before + 6 - 40));
  cv.fire('pointerup', pointer(ax, before + 6 - 40));
  assert.ok(Math.abs(dimY(view, view.sketch) - (before - 40)) < 1,
            'the callout jumped to the pointer');
});

test('a click on a callout that never moves is not an edit', () => {
  const sk = dimensioned();
  const view = viewOn(sk);
  const cv = canvasOf(view);
  view.draw();
  const before = dimY(view, sk);
  const [ax] = view.w2s(...sk.points[0].xy);

  cv.fire('pointerdown', pointer(ax, before));
  cv.fire('pointerup', pointer(ax, before));
  assert.equal(dimY(view, sk), before);
  view.undo();
  assert.equal(dimY(view, sk), before, 'the click went onto the undo stack');
});

test('re-placing puts a dragged callout back', () => {
  const sk = dimensioned();
  const view = viewOn(sk);
  const cv = canvasOf(view);
  view.draw();
  const before = dimY(view, view.sketch);
  const [ax] = view.w2s(...view.sketch.points[0].xy);
  cv.fire('pointerdown', pointer(ax, before));
  cv.fire('pointermove', pointer(ax, before - 60));
  cv.fire('pointerup', pointer(ax, before - 60));
  assert.notEqual(dimY(view, view.sketch), before);

  // Preview placements are session state; .sv only records geometry.
  assert.ok(!/at \(/.test(view.source), `no presentation in the model: ${view.source}`);

  view.resetCallouts();
  assert.ok(Math.abs(dimY(view, view.sketch) - before) < 1e-9);
  view.setProgram(view.source, false);
  assert.ok(Math.abs(dimY(view, view.sketch) - before) < 1e-9);

  // and undoing it keeps the drawing: the snapshot it takes is program text, so undo restores a
  // document — where a serialised sketch would come back from `Document.read` as an empty one
  const points = view.sketch.points.length;
  view.undo();
  assert.equal(view.sketch.points.length, points, 'undo kept the drawing');
  assert.ok(/^\w+ := point/.test(view.source), 'undo restored the source, not a dump');
});

/* -- copy and paste -------------------------------------------------------------------- */

/** Two points and a line between them, with a length on it. */
function oneLine(): Sketch {
  const sk = new Sketch();
  const a = sk.point(0, 0, true), b = sk.point(60, 0);
  sk.line(a, b);
  sk.add(new C.Distance(a, b, 60));
  return sk;
}

test('copying a line takes its points and its dimension', () => {
  const sk = oneLine();
  const view = viewOn(sk);
  view.selected = [view.sketch.lines[0]];
  assert.equal(view.copySelected(), 3, 'the line and its two ends');

  assert.equal(view.pasteClipboard(), 3);
  assert.equal(view.sketch.points.length, 4 + 1, 'and the origin of the plane they are drawn in');
  assert.equal(view.sketch.lines.length, 2);
  assert.equal(view.sketch.userConstraints().length, 2, 'the copy brought its own Distance');
});

test('a paste is selected, and lands clear of what it came from', () => {
  const sk = oneLine();
  const view = viewOn(sk);
  view.selected = [view.sketch.lines[0]];
  view.copySelected();
  view.pasteClipboard();

  // the pasted two, after the original's two and the origin of the plane they are drawn in
  const [p3, p4] = view.sketch.points.slice(-2);
  assert.deepEqual(view.selected, [p3, p4, view.sketch.lines[1]]);
  const [x0, y0] = view.sketch.points[0].xy;
  const [x1, y1] = p3.xy;
  assert.ok(x1 > x0 && y1 < y0, `the copy should be nudged clear: ${x1},${y1} vs ${x0},${y0}`);
});

test('successive pastes cascade instead of piling up', () => {
  const sk = oneLine();
  const view = viewOn(sk);
  view.selected = [view.sketch.lines[0]];
  view.copySelected();
  view.pasteClipboard();
  const first = view.sketch.points[3].xy;
  view.pasteClipboard();
  const second = view.sketch.points[5].xy;
  assert.notDeepEqual(second, first, 'the second paste landed on the first');
  assert.ok(second[0] > first[0]);
});

test('a pasted copy is independent of the original', () => {
  const sk = oneLine();
  const view = viewOn(sk);
  view.selected = [view.sketch.lines[0]];
  view.copySelected();
  view.pasteClipboard();

  // the pasted Distance names the pasted points and nothing else
  const pasted = view.sketch.userConstraints()[1];
  assert.deepEqual(pasted.entities(), view.sketch.points.slice(-2));
});

test('copying nothing leaves the clipboard as it was', () => {
  const sk = oneLine();
  const view = viewOn(sk);
  view.selected = [view.sketch.lines[0]];
  assert.equal(view.copySelected(), 3);
  view.selected = [];
  assert.equal(view.copySelected(), 0, 'an empty selection is not a copy');
  assert.equal(view.pasteClipboard(), 3, 'the earlier copy should still be there');
});

test('pasting with an empty clipboard changes nothing', () => {
  const sk = oneLine();
  const view = viewOn(sk);
  const before = dumps(sk);
  assert.equal(view.pasteClipboard(), 0);
  assert.equal(dumps(sk), before);
  view.undo();
  assert.equal(dumps(sk), before, 'the no-op went onto the undo stack');
});

test('a paste undoes in one step', () => {
  const sk = oneLine();
  const view = viewOn(sk);
  const before = dumps(view.sketch);
  view.selected = [view.sketch.lines[0]];
  view.copySelected();
  view.pasteClipboard();
  assert.notEqual(dumps(view.sketch), before);
  view.undo();
  assert.equal(dumps(view.sketch), before);
});

test('cut takes the selection out and keeps it', () => {
  const sk = oneLine();
  const view = viewOn(sk);
  view.selected = [view.sketch.lines[0]];
  assert.equal(view.cutSelected(), 3);
  assert.equal(view.sketch.lines.length, 0, 'the line should be gone');
  assert.equal(view.pasteClipboard(), 3, 'and still on the clipboard');
  assert.equal(view.sketch.lines.length, 1);
});

test('a traced curve is pasted with the component it is traced by, into another unit too', () => {
  const parab = 'component Parab(o: point, w: Length, u: Length) {\n'
    + '  q := point(x: o.x + u, y: o.y + u^2 / w)\n}\n';
  const view = viewOn(new Sketch());
  const open = (src: string) => view.takeDocument(Document.read(src));
  open(`unit in\nuse std\nuse std.place (horizontal)\n${parab}in std.front {\n  a := point\n  fix((1in, 0in)) a\n}\n`
    + 'k := trace(Parab(a, w: 1in).q over u in (0in, 2in))\n');
  view.selected = [view.sketch.curves[0]];
  assert.equal(view.copySelected(), 2, 'the curve and the point it is written over');
  open('use std\nin std.front {\n  p := point hint((1, 1))\n}\n');
  assert.equal(view.pasteClipboard(), 2);
  assert.equal(view.selected.filter((e) => e.kind === 'curve').length, 1, 'and is selected');
  assert.ok(view.source.includes(parab.trimEnd()), view.source);
  const xs = view.sketch.curves[0].polyline().map(([x]) => x);
  assert.ok(Math.abs(xs[xs.length - 1] - xs[0] - 50.8) < 1e-6, `${xs[0]}..${xs[xs.length - 1]}`);
  assert.equal(view.pasteClipboard(), 2);
  assert.equal(view.source.split('component').length, 2, 'one component for the two');
  const [k0, k1] = view.sketch.curves.map((k) => k.polyline()[0][0]);
  assert.ok(k1 > k0, 'the second lands clear of the first');
  view.undo();
  assert.equal(view.sketch.curves.length, 1, 'one step back is one paste');
});

test('the clipboard outlives the sketch it came from', () => {
  const sk = oneLine();
  const view = viewOn(sk);
  view.selected = [view.sketch.lines[0]];
  view.copySelected();
  view.setSketch(new Sketch());          // a fresh sheet
  assert.equal(view.pasteClipboard(), 3);
  assert.equal(view.sketch.lines.length, 1);
  assert.equal(view.sketch.userConstraints().length, 1);
});

/* -- the spline fit tool ------------------------------------------------------- */

/** Click the fit tool at each screen position, then finish. */
function fitThrough(view: SketchView, at: [number, number][]): void {
  const cv = canvasOf(view);
  view.setTool('splinefit');
  for (const [x, y] of at) {
    cv.fire('pointerdown', pointer(x, y));
    cv.fire('pointerup', pointer(x, y));
  }
  view.finishSplineFit();
}

/** The points a drawing has of its own: not the standard datums' `use std` brings. */
function ownPoints(view: SketchView): Point[] {
  return view.sketch.points.filter((p) => !view.doc.nameOf(p)?.startsWith('std.'));
}

test('a curve fitted through free clicks leaves no points behind and no constraints', () => {
  const view = docView('use std\nuse std.solids\n');
  fitThrough(view, [[100, 100], [200, 60], [300, 160], [400, 80], [500, 140]]);
  assert.equal(view.sketch.splines.length, 1);
  assert.equal(ownPoints(view).length, 5, 'the control polygon, and nothing else');
  assert.deepEqual(ownPoints(view).map((p) => p.index), view.sketch.splines[0].ctrl.map((p) => p.index));
  assert.equal(view.sketch.userConstraints().length, 0, 'a free click is a place, not a promise');
});

test('a fit click that lands on a point holds the curve to it', () => {
  const view = docView('use std\nuse std.solids\n');
  // two points already in the sketch, drawn on the front at screen positions the tool will snap to
  const [ax, ay] = view.s2w(200, 60);
  const [bx, by] = view.s2w(400, 80);
  const a = view.sketch.point(ax, ay), b = view.sketch.point(bx, by);
  // the fit tool draws in the standard plane the eye faces: square on, the front
  a.plane = planeNamed(view, 'std.front');
  b.plane = planeNamed(view, 'std.front');
  fitThrough(view, [[100, 100], [200, 60], [300, 160], [400, 80], [500, 140]]);

  assert.equal(view.sketch.splines.length, 1);
  const curve = view.sketch.splines[0];
  const held = view.sketch.userConstraints().filter((c) => c.typeName === 'PointOnSpline');
  assert.equal(held.length, 2, 'both snapped clicks became constraints');
  assert.deepEqual(held.map((c) => (c.args[0] as { index: number }).index).sort(),
                   [a.index, b.index].sort());
  // the snapped points are not control points: they were already in the sketch
  assert.equal(curve.ctrl.length, 5);
  assert.ok(!curve.ctrl.some((p) => p === a || p === b));
  // and the curve already passes through them, so the constraints hold with nothing to solve
  for (const p of [a, b]) assert.ok(curve.closest(p.x.value, p.y.value).distance < 1e-9);
  assert.ok(solve(view.sketch).success);
  for (const p of [a, b]) assert.ok(curve.closest(p.x.value, p.y.value).distance < 1e-9);
});

test('an abandoned fit leaves the sketch untouched', () => {
  const view = docView('use std\nuse std.solids\n');
  const before = dumps(view.sketch);
  const cv = canvasOf(view);
  view.setTool('splinefit');
  for (const [x, y] of [[100, 100], [200, 60], [300, 160]] as [number, number][]) {
    cv.fire('pointerdown', pointer(x, y));
    cv.fire('pointerup', pointer(x, y));
  }
  view.cancelTool();
  assert.equal(dumps(view.sketch), before, 'the tool left something behind');
});

/* -- dimensioning something already dimensioned -------------------------------- */

test('the core says which constraint states the same relation', () => {
  // a question the core answers; the front end no longer asks it before writing a dimension,
  // since what a second number on a pair comes to is the diagnosis's reading and not a button's
  const sk = new Sketch();
  const a = sk.point(0, 0), b = sk.point(10, 0);
  const first = new C.Distance(a, b, 80);
  sk.add(first);
  assert.equal(C.stating(sk, new C.Distance(a, b, 60)), first, 'a different number, one relation');
  assert.equal(C.stating(sk, new C.Distance(b, a, 60)), first, 'and either way round');
  assert.equal(C.stating(sk, new C.Distance(a, sk.point(0, 10), 80)), null, 'a different pair');
  assert.equal(C.stating(sk, new C.Coincident(a, b)), null, 'a different type');
  sk.dispose();
});

test('a repeated relation is dropped, a repeated dimension is not', () => {
  const built = new Sketch();
  built.line(built.point(0, 0, true), built.point(60, 0));
  const view = viewOn(built);
  const [a, b] = view.sketch.points;
  const line = view.sketch.lines[0];
  view.addConstraints(C.build('Level', [line.p1, line.p2, null, 'v']));
  view.addConstraints(C.build('Level', [line.p1, line.p2, null, 'v']));
  assert.equal(view.sketch.userConstraints().length, 1, 'the same relation twice says nothing new');

  // the same number twice is a claim about the drawing, so it is written and then judged
  const d1 = new C.Distance(a, b, 60), d2 = new C.Distance(a, b, 60);
  view.addConstraints(d1);
  view.addConstraints(d2);
  assert.equal(view.sketch.userConstraints().length, 3, 'the second dimension was refused');
  assert.equal(view.diagnosis?.status, 'over', 'nobody said the sketch was over-constrained');
  const over = view.diagnosis?.over ?? [];
  assert.ok(over.includes(d1) && over.includes(d2), 'and did not name what to choose between');
});

/* -- writing a dimension --------------------------------------------------------------- */

/** Two free points on a diagonal, and the three dimensions they could take — the same
 *  alternatives the Dimension button builds. */
function pairToDimension(): { view: SketchView; sk: Sketch; alt: DimAlt } {
  const built = new Sketch();
  built.point(0, 0, true);
  built.point(40, 40);
  const view = viewOn(built);
  const sk = view.sketch;
  const [a, b] = sk.points;
  return { view, sk, alt: { a, b, make: pairMaker(a, b) } };
}

/** The three dimensions of a pair, as `commands::pairDim` states them: the length, and the run
 *  and the rise — an ordinate along the view's `u` and `v`. */
function pairMaker(a: Point, b: Point): (kind: PairDimension) => Constraint {
  return (kind) => kind === 'length'
    ? C.build('Distance', [a, b, Math.hypot(b.x.value - a.x.value, b.y.value - a.y.value)])
    : C.build('Ordinate', [a, b, null, kind === 'run' ? b.x.value - a.x.value
      : b.y.value - a.y.value, kind === 'run' ? 'u' : 'v']);
}

test('where the number is put is which dimension it is', () => {
  const { view, sk, alt } = pairToDimension();
  const cv = canvasOf(view);
  const first = alt.make('length');
  assert.ok(view.startDimension([first], true, alt));
  assert.equal(sk.userConstraints().length, 1, 'stated at once, not after a dialog');

  const at = (dx: number, dy: number): [number, number] => view.w2s(20 + dx, 20 + dy);
  const kind = (): PairDimension | null => pairOf(view.liveDim!.targets[0]);
  cv.fire('pointermove', pointer(...at(-30, 30)));      // across the pair: its own length
  assert.equal(kind(), 'length');
  cv.fire('pointermove', pointer(...at(0, 40)));        // above it: the run
  assert.equal(kind(), 'run');
  assert.equal(view.sketch.userConstraints().length, 1, 'the old one should have gone');
  assert.equal((view.liveDim!.targets[0] as unknown as { d: number }).d, 40);
  cv.fire('pointermove', pointer(...at(40, 0)));        // out to the side: the rise
  assert.equal(kind(), 'rise');

  // the number goes where it is put: the callout's placement follows the pointer
  const k = callouts(sk, view.unit).items[0];
  const [sx, sy] = view.w2s(...k.anchor);
  const [px, py] = at(40, 0);
  assert.ok(Math.hypot(sx - px, sy - py) < 30, `the callout stayed behind: ${sx}, ${sy}`);
});

test('a dimension being written is one edit, and Escape takes all of it back', () => {
  const { view, sk, alt } = pairToDimension();
  const cv = canvasOf(view);
  const before = dumps(sk);
  const first = alt.make('length');
  view.startDimension([first], true, alt);
  cv.fire('pointermove', pointer(...view.w2s(20, 60)));
  view.endDimension(false);
  assert.equal(sk.userConstraints().length, 0, 'the constraint should have come back out');
  assert.equal(dumps(sk), before, 'and its placement with it');
  assert.equal(view.liveDim, null);

  // accepted, it is one step back — the constraint, where it was put and what it says together
  const c = alt.make('length');
  view.startDimension([c], true, alt);
  cv.fire('pointermove', pointer(...view.w2s(20, 60)));
  view.endDimension(true);
  assert.equal(sk.userConstraints().length, 1);
  const points = view.sketch.points.length;
  view.undo();
  assert.equal(view.sketch.userConstraints().length, 0);
  // the drawing comes back, rather than the undo blanking it: the snapshot a dimension takes is
  // program text like every other, and a serialised sketch fed to `Document.read` would come
  // back as an empty document rather than as a refusal
  assert.equal(view.sketch.points.length, points, 'undo kept the drawing');
  assert.ok(/^\w+ := point/.test(view.source), `undo restored the source, not a dump: ${view.source.slice(0, 40)}`);
});

test('a click plants the number, and the pointer stops carrying it', () => {
  const { view, sk, alt } = pairToDimension();
  const cv = canvasOf(view);
  const c = alt.make('length');
  view.startDimension([c], true, alt);
  cv.fire('pointermove', pointer(...view.w2s(-20, 20)));
  const kind = view.liveDim!.targets[0].typeName;
  cv.fire('pointerdown', pointer(...view.w2s(-20, 20)));
  cv.fire('pointerup', pointer(...view.w2s(-20, 20)));
  assert.equal(view.liveDim!.placing, false);
  const where = callouts(sk, view.unit).items[0].anchor;

  // moving on now leaves it where it was put, and does not turn it into a different dimension
  cv.fire('pointermove', pointer(...view.w2s(20, 60)));
  assert.equal(view.liveDim!.targets[0].typeName, kind);
  assert.deepEqual(callouts(sk, view.unit).items[0].anchor, where);

  // but it is still being written, so taking hold of it goes on choosing which one it is
  const on = view.w2s(...callouts(sk, view.unit).items[0].anchor);
  cv.fire('pointerdown', pointer(...on));
  cv.fire('pointermove', pointer(...view.w2s(20, 60)));
  assert.equal(pairOf(view.liveDim!.targets[0]), 'run');
  cv.fire('pointerup', pointer(...view.w2s(20, 60)));
  view.endDimension(true);
});

test('a pair with a length on it can still be given its run', () => {
  const { view, sk, alt } = pairToDimension();
  const cv = canvasOf(view);
  const first = alt.make('length');
  view.startDimension([first], true, alt);
  cv.fire('pointermove', pointer(...view.w2s(-10, 50)));    // across the pair: its own length
  view.endDimension(true);
  assert.equal(sk.userConstraints().length, 1);

  // asking again writes a second dimension rather than reopening the first, so the pointer
  // still gets to say which of the three it is — the run, which is a fact the length is not
  const second = alt.make('length');
  assert.ok(view.startDimension([second], true, alt), 'a second dimension was refused');
  cv.fire('pointermove', pointer(...view.w2s(20, 60)));     // above it: the run
  assert.equal(pairOf(view.liveDim!.targets[0]), 'run');
  view.endDimension(true);
  assert.deepEqual(sk.userConstraints().map((c) => pairOf(c)).sort(), ['length', 'run']);
});

test('a dimension already on the drawing is opened, not stated twice', () => {
  const { view, sk, alt } = pairToDimension();
  const c = alt.make('length');
  view.startDimension([c], true, alt);
  view.endDimension(true);
  const there = sk.userConstraints()[0];

  // what `commands::editDimension` does: a target that is already in the sketch, nothing fresh
  assert.ok(view.startDimension([there], false, null));
  assert.equal(sk.userConstraints().length, 1);
  assert.equal(view.liveDim!.placing, false, 'an existing dimension is not being placed');
  view.endDimension(false);
  assert.equal(sk.userConstraints().length, 1, 'refusing an edit must not remove it');
});

test('nothing is solved or judged while a dimension is being laid down', () => {
  // a sketch with an unsatisfied constraint waiting in it, so any solve is visible: the free
  // point moves out to 50 the moment one runs
  const built = new Sketch();
  const a0 = built.point(0, 0, true);
  built.point(40, 40);
  const c0 = built.point(10, 0);
  built.add(new C.Distance(a0, c0, 50));
  const view = new SketchView(fakeCanvas(), Document.read(fromSketch(built)));  // auto-solve on
  const [a, b, c] = view.sketch.points;
  const cv = canvasOf(view);
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  let refreshes = 0;
  view.onChanged = () => { refreshes += 1; };
  const still = c.xy;
  const judged = (): Diagnosis | null => view.diagnosis;
  const make = pairMaker(a, b);

  const first = make('length');
  const was = judged();
  view.startDimension([first], true, { a, b, make });
  assert.deepEqual(c.xy, still, 'stating the dimension solved the sketch');
  cv.fire('pointermove', pointer(...view.w2s(20, 60)));
  cv.fire('pointermove', pointer(...view.w2s(60, 20)));
  assert.deepEqual(c.xy, still, 'carrying the number about solved the sketch');
  // nor is it judged while it is carried: no re-diagnosis, so nothing changes colour and the
  // banner does not come and go under the pointer
  assert.equal(was, judged(), 'the sketch was re-diagnosed while the number was carried');
  assert.equal(refreshes, 0, 'the shell was told to rebuild while the number was carried');
  assert.ok(!said.some((m) => m.startsWith('added ')), 'it was reported before it landed');

  // the click that plants it is when it takes effect
  cv.fire('pointerdown', pointer(...view.w2s(60, 20)));
  cv.fire('pointerup', pointer(...view.w2s(60, 20)));
  assert.ok(Math.abs(c.xy[0] - 50) < 1e-6, `the plant did not solve: ${c.xy}`);
  assert.ok(said.some((m) => m.startsWith('added ')), `what it came to was never said: ${said}`);

  // and the editor is still open: what it says has not been settled by planting it
  assert.ok(view.liveDim && !view.liveDim.placing);
  view.endDimension(true);
  built.dispose();
});

/* -- the two layers ------------------------------------------------------------------------
 *
 * The camera is the front end's whole linear algebra and the core is its whole geometry, so
 * what these check is the seam between them: a click becomes a world place and a pixel
 * tolerance becomes a world length, and the answer comes back from the core. */

test('the camera carries a length whichever way it is measured', () => {
  const view = viewOn(new Sketch());
  view.cam.zoomAt(300, 200, 1.7);            // an ordinary pan-and-zoom, not the default pose
  view.cam.panBy(-40, 25);
  const [sx, sy] = view.w2s(3, -7);
  const back = view.s2w(sx, sy);
  assert.ok(Math.hypot(back[0] - 3, back[1] + 7) < 1e-9, 'w2s and s2w are inverses');
  assert.ok(Math.abs(view.len(view.world(12)) - 12) < 1e-9, 'len and world are inverses');
  // a similarity carries lengths, which is what lets a pick tolerance travel in world units
  const [ax, ay] = view.w2s(0, 0);
  const [bx, by] = view.w2s(5, 12);
  assert.ok(Math.abs(Math.hypot(bx - ax, by - ay) - view.len(13)) < 1e-9);
  // and turns angles into the canvas's, which run the other way
  const [dx, dy] = view.viewCam().dir(1, 2);
  assert.ok(Math.abs(dx - 1 / Math.sqrt(5)) < 1e-12 && Math.abs(dy + 2 / Math.sqrt(5)) < 1e-12);
  assert.ok(Math.abs(view.viewCam().angle(Math.PI / 4) + Math.PI / 4) < 1e-12);
});

test('picking measures what is drawn, and does it in the core', () => {
  // off the x axis, which is drawn across the whole workspace and would answer a pick past the
  // segment's end were the segment on it
  const built = new Sketch();
  built.line(built.point(0, 5), built.point(10, 5));
  const view = viewOn(built);
  const b = view.sketch.points[1];
  const line = view.sketch.lines[0];
  const at = (x: number, y: number): [number, number] => view.w2s(x, y);
  assert.equal(view.pick(...at(5, 5)), line);
  assert.equal(view.pick(...at(5, 5.2)), line, 'within a few pixels of the segment');
  // the infinite line a dimension would measure to reaches out here; what is drawn does not
  assert.equal(view.pick(...at(30, 5)), null);
  // a point within reach wins over the edge it is an end of
  assert.equal(view.pick(...at(9.95, 5)), b);
  // the tolerance is in pixels, so it covers less of the drawing the further in you zoom
  const off = view.world(6);                 // six pixels off the segment
  assert.equal(view.pick(...at(5, 5 + off)), line);
  view.cam.zoomAt(0, 0, 4);
  assert.equal(view.pick(...at(5, 5 + off)), null, 'zoomed in, the same place is well clear of it');
});

/* -- the source is the document -------------------------------------------------------- */

const ANNOTATED = `\
// a base, and this comment must survive every gesture
use std
use std.place (horizontal)
use std.solids
in std.front {
a := point
b := point hint((100, 0))
ab := line(a, b)      // the base
horizontal ab
fix((0, 0)) a
a distance(100) b
}
`;

test('a gesture is a source edit, and leaves everything else written', () => {
  const view = docView(ANNOTATED);
  const cv = canvasOf(view);
  view.setTool('line');
  cv.fire('pointerdown', pointer(...view.w2s(0, 60)));
  cv.fire('pointerup', pointer(...view.w2s(0, 60)));
  cv.fire('pointerdown', pointer(...view.w2s(80, 60)));
  cv.fire('pointerup', pointer(...view.w2s(80, 60)));

  assert.equal(view.sketch.lines.length, 2, 'the line was drawn');
  for (const line of ANNOTATED.split('\n').filter((l) => l.trim())) {
    assert.ok(view.source.includes(line), `the gesture rewrote: ${line}\n${view.source}`);
  }
  assert.ok(/\nl0 := line\(p0, p1\)/.test(view.source), view.source);
  // and the source is a document: reading it back gives the same drawing — the same points where
  // they were, drawn where they were (renumbered: what was written comes before what `use std`
  // brings, where the gesture's points came after it)
  const again = Document.read(view.source);
  assert.ok(again.ok, JSON.stringify(again.diagnostics));
  for (const n of ['a', 'b', 'p0', 'p1']) {
    const [p, q] = [pointNamed(view, n), again.entity(n) as Point];
    assert.deepEqual(q.xy, p.xy, n);
    // `a` and `b` in the front, the gesture's points in space
    assert.equal(q.plane && again.nameOf(q.plane), p.plane && view.doc.nameOf(p.plane), n);
  }
  assert.equal(again.sketch.lines.length, view.sketch.lines.length);
  assert.equal(again.sketch.userConstraints().length, view.sketch.userConstraints().length);
  again.dispose();
});

test('Save writes the document as written, and Open reads it back (#6)', () => {
  // a drawing whose shape is a curve family's instance: the JSON of the sketch it comes to holds
  // no family, and reads back as nothing
  const text = examples.source('gear');
  const view = docView(text);
  const [name, saved] = savedFile(view);
  assert.equal(name, 'sketch.sv');
  assert.equal(saved, text, 'the source, its comments and components with it');
  const [curves, rows] = [view.sketch.curves.length, view.sketch.userConstraints().length];
  assert.ok(curves > 0);
  const other = docView('use std\n');
  assert.ok(openedFile(other, saved));
  assert.equal(other.source, text);
  assert.deepEqual([other.sketch.curves.length, other.sketch.userConstraints().length],
                   [curves, rows]);
  // a draft that does not elaborate yet is saved as it stands
  assert.deepEqual(savedFile(view, 'use std\na := '), ['sketch.sv', 'use std\na := ']);
});

test('a sketch saved as JSON is imported as the program it is written as (#6)', () => {
  const json = dumps(pinnedApex());
  const view = docView('use std\n');
  importedJson(view, json);
  assert.equal(view.sketch.userConstraints().length, 2);
  assert.match(view.source, /distance\(6\.4\)/);
  const before = view.source;
  assert.throws(() => importedJson(view, 'a := point'));
  assert.equal(view.source, before, 'what is no sketch leaves the drawing');
  // a drawing on a curve lost the curve when it was saved so, and the refusal says that
  const gear = dumps(docView(examples.source('gear')).sketch);
  assert.throws(() => importedJson(view, gear), /the JSON of a sketch holds none/);
  assert.equal(view.source, before);
});

test('the app writes no JSON of a sketch (#6)', () => {
  const src = new URL('../../src/', import.meta.url);
  const files = ['app', 'core'].flatMap((d) =>
    readdirSync(new URL(`${d}/`, src)).map((f) => `${d}/${f}`)).filter((f) => f.endsWith('.ts'));
  assert.ok(files.length > 50);
  const said = files.filter((f) =>
    readFileSync(new URL(f, src), 'utf8').includes('gcs_sketch_to_json'));
  assert.deepEqual(said, ['core/wasm.ts'], 'declared for the tests, and called by no module');
});

test('a drag writes its seeds back, once, and nothing else', () => {
  const view = docView(ANNOTATED.replace('a distance(100) b\n', ''));
  const cv = canvasOf(view);
  const b = view.sketch.points[1];
  const [sx, sy] = view.w2s(...b.xy);
  let wrote = 0;
  view.onProgram = () => { wrote += 1; };

  cv.fire('pointerdown', pointer(sx, sy));
  for (let i = 1; i <= 5; i++) cv.fire('pointermove', pointer(sx + 4 * i, sy - 4 * i));
  assert.equal(wrote, 0, 'the source was written while the pointer was down');
  const sketchDuring = view.sketch;
  cv.fire('pointerup', pointer(sx + 20, sy - 20));

  assert.equal(view.sketch, sketchDuring, 'a drag must not re-elaborate the drawing');
  assert.equal(wrote, 1, 'a drag is one edit');
  assert.ok(view.source.includes('// a base, and this comment must survive every gesture'));
  assert.ok(view.source.includes('ab := line(a, b)      // the base'));
  assert.ok(!view.source.includes('b := point hint((100, 0))'), `the seed did not move:\n${view.source}`);
  assert.ok(/b := point hint\(/.test(view.source), 'and it is still a seed');
});

test('deleting takes the statements that named it, and leaves the comments', () => {
  const view = docView(ANNOTATED);
  view.selected = [view.sketch.points[1]];
  view.deleteSelected();
  assert.ok(!view.source.includes('b := point'), view.source);
  assert.ok(!view.source.includes('ab := line'), 'the line that named it went too');
  assert.ok(!view.source.includes('horizontal ab'), 'and the constraint on that line');
  assert.ok(view.source.includes('// a base, and this comment must survive every gesture'));
  assert.ok(view.source.includes('fix((0, 0)) a'));
  assert.equal(view.sketch.points.length, 1 + 5, 'a, and the five the standard datums bring');
});

test('undo is the source, so it comes back word for word', () => {
  const view = docView(ANNOTATED);
  view.selected = [view.sketch.points[1]];
  view.deleteSelected();
  view.undo();
  assert.equal(view.source, ANNOTATED, 'undo restored a print-out instead of the document');
  assert.equal(view.sketch.points.length, 2 + 5);
});

test('Delete takes everything a band selected, and leaves the datums std made', () => {
  const view = docView(ANNOTATED);
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  // a band over the whole base, which also catches the standard datums' points at the origin
  drag(view, view.w2s(-30, 30), view.w2s(130, -30));
  assert.ok(view.selected.length > 3, `the band caught ${view.selected.length}`);
  const fromStd = view.selected.filter((p) => view.doc.nameOf(p)?.startsWith('std.')).length;
  assert.ok(fromStd > 0, 'and some of them are std\'s');
  const n = view.selected.length - fromStd;
  view.deleteSelected();
  assert.ok(!view.source.includes('a := point'), view.source);
  assert.ok(!view.source.includes('b := point'), view.source);
  assert.ok(!view.source.includes('ab := line'), view.source);
  assert.ok(view.source.includes('// a base, and this comment must survive every gesture'));
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  assert.equal(said.at(-1), `deleted ${n} entities; ${fromStd} made by a component stay`);
  assert.deepEqual(view.selected, [], 'what stayed is not left selected');
});

test('Component packages what a band selected, and the selection follows it in', () => {
  const view = docView(ANNOTATED);
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  drag(view, view.w2s(-30, 30), view.w2s(130, -30));
  const fromStd = view.selected.filter((p) => view.doc.nameOf(p)?.startsWith('std.')).length;
  const ours = view.selected.length - fromStd;
  assert.ok(fromStd > 0 && ours >= 3, `the band caught ${ours} and ${fromStd} of std's`);
  assert.ok(view.makeComponent());
  assert.ok(view.source.includes('component Part(front: plane) {\n  in front {\n    a := point\n'),
            view.source);
  assert.ok(view.source.includes('    ab := line(a, b)      // the base\n    horizontal ab\n'),
            'the line and the relations on it went in, comment and all');
  assert.ok(view.source.includes('\npart0 := Part(std.front)\n'), view.source);
  assert.ok(view.source.startsWith('// a base, and this comment must survive every gesture\n'));
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  assert.equal(said.at(-1),
               `made component Part, drawn as part0; ${fromStd} made by a module stay`);
  // what was selected is still selected, under the names the instance gives it
  const names = view.selected.map((p) => view.doc.nameOf(p)).sort();
  assert.equal(names.length, ours);
  assert.ok(names.every((n) => n?.startsWith('part0.')), names.join(' '));
  view.undo();
  assert.equal(view.source, ANNOTATED, 'one undo step, word for word');
});

/** A definition determines what it makes (#562): a point packaged into a component is where its
 *  rows put it, so a drag finds no freedom to take it off there, and the next edit keeps it. */
test('a point packaged into a component stays where its definition puts it', () => {
  const view = docView(ANNOTATED);
  view.autoSolve = true;
  drag(view, view.w2s(-30, 30), view.w2s(130, -30));
  assert.ok(view.makeComponent());
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  view.selected = [];
  const [sx, sy] = view.w2s(...(view.doc.entity('part0.b') as Point).xy);
  drag(view, [sx, sy], [sx + 20, sy - 40]);
  const held = (view.doc.entity('part0.b') as Point).xy;
  assert.ok(Math.hypot(held[0] - 100, held[1]) < 1e-6, `the drag left it: ${held}`);
  view.addDatum('axis');                // a structural edit: the document is read again
  const after = (view.doc.entity('part0.b') as Point).xy;
  assert.ok(Math.hypot(after[0] - 100, after[1]) < 1e-6, `${after}`);
});

test('Component is refused, saying why, with nothing of the document selected', () => {
  const view = docView(ANNOTATED);
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  assert.ok(!view.makeComponent());
  assert.equal(said.at(-1), 'select what the component is to be made of');
  view.selected = [view.doc.entity('std.origin') as Point];
  assert.ok(!view.makeComponent());
  assert.match(said.at(-1) ?? '', /no statement here to package/);
  assert.equal(view.source, ANNOTATED);
});

test('a gesture beside a component leaves the component written', () => {
  const view = docView(examples.source('gear'));
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics.slice(0, 3)));
  const before = view.sketch.points.length;
  const cv = canvasOf(view);
  view.setTool('point');
  cv.fire('pointerdown', pointer(...view.w2s(200, 0)));
  cv.fire('pointerup', pointer(...view.w2s(200, 0)));

  assert.equal(view.sketch.points.length, before + 1);
  assert.ok(view.source.includes('component Involute(c: circle, phase: Angle, u: Angle) {'));
  assert.ok(view.source.includes('component Flank('));
  assert.ok(view.source.includes('ring N about center {'));
  assert.ok(view.source.includes('g := Gear(N: 30, m: 3, phi: 25, ded: 1)'));
  // in space, at (200, 0, 0): a nought z is not written
  assert.ok(/p0 := point hint\(\(200, 0\)\)\n/.test(view.source), view.source);
  assert.equal(pointNamed(view, 'p0').plane, null);
});

test('a sketch writes the digits its zoom justifies, and no more', () => {
  const view = docView('a := point hint((0, 0))\n');
  const cv = canvasOf(view);
  // a press at a canvas pixel: where it falls on the page has every digit a double holds
  const press = (sx: number, sy: number) => {
    cv.fire('pointerdown', pointer(sx, sy));
    cv.fire('pointerup', pointer(sx, sy));
  };
  const hint = (name: string) => {
    const m = new RegExp(`${name} := [^\\n]*hint\\(([^)]*)\\)`).exec(view.source);
    assert.ok(m, `${name} has a hint:\n${view.source}`);
    return m[1].replace(/[(]/g, '').split(',').map((s) => s.replace(/^.*:/, '').trim());
  };
  const decimals = (s: string) => (s.split('.')[1] ?? '').length;
  for (const [scale, digits] of [[6, 1], [600, 3], [0.06, 0]] as const) {
    view.cam.scale = scale;
    view.cam.originX = 80.37;
    view.cam.originY = 500.21;
    const px = 1 / scale;
    view.setTool('point');
    press(331, 217);
    // a point in space, each of its three coordinates rounded: square on to the front, x and z
    // are across the screen, so it is seen within half a pixel each way of the press
    const p = view.sketch.points.at(-1)!;
    const [sx, sy] = view.seen(p);
    assert.ok(Math.abs(sx - 331) <= 0.5 + 1e-9 && Math.abs(sy - 217) <= 0.5 + 1e-9,
              `the place moved less than half a pixel: ${sx}, ${sy} (${px} a pixel)`);
    const [hx, hy, hz] = hint(view.doc.nameOf(p)!);
    for (const s of [hx, hy, hz]) {
      assert.ok(decimals(s) <= digits, `${s} at ${scale} pixels a unit:\n${view.source}`);
    }
    assert.deepEqual([Number(hx), Number(hy)], p.xy, 'the source says where the drawing is');
    // a circle's radius is a length the gesture measured: the same digits
    view.setTool('circle');
    press(331, 217);
    press(402, 263);
    const c = view.sketch.circles.at(-1)!;
    const [r] = hint(view.doc.nameOf(c)!);
    assert.ok(decimals(r) <= digits, `r: ${r} at ${scale}:\n${view.source}`);
    view.setTool('select');
  }
});


/* -- views: drawing in space, membership and projection -------------------------------------
 *
 * Everything is drawn in space: a point a tool mints stands in no plane, where the eye saw the
 * click, and a plane is a thing drawn like any other.  What is worth a test is the seam: what a
 * click writes, a snap that leaves a point where it was drawn, a plane's deletion taking its
 * clauses with it, and a projection the core refuses leaving nothing behind. */

/** Two planes of the document's own, the front's and the top's, and a point drawn in
 *  `std.front` away from either plane's origin. */
const VIEWS = `\
use std
use std.solids
front := plane(u: std.x, v: std.z)
fix(origin == (0, 0, 0)) front
top := plane(u: std.x, v: std.y)
fix(origin == (0, 0, 0)) top
o := point in std.front
fix((30, 30)) o
`;

function planeNamed(view: SketchView, name: string): Plane {
  const p = view.doc.entity(name);
  assert.ok(p instanceof Plane, `${name} is a plane`);
  return p;
}

function pointNamed(view: SketchView, name: string): Point {
  const p = view.doc.entity(name);
  assert.ok(p instanceof Point, `${name} is a point`);
  return p;
}

test('a point is drawn in space where it was seen, and a snapped point stays where it was', () => {
  const view = docView(VIEWS);
  view.setTool('point');
  click(view, 20, 10);
  // square on to the front the eye's picture plane is (x, z), and the depth it cannot see nought
  assert.ok(/p0 := point hint\(\(20, 0, 10\)\)\n/.test(view.source), view.source);
  assert.equal(pointNamed(view, 'p0').plane, null, 'in no plane');
  // a click on a point of a plane standing there snaps to it, and does not pull it into space
  const n = view.sketch.points.length;
  click(view, 30, 30);
  assert.equal(view.sketch.points.length, n, 'the click snapped rather than minting');
  assert.ok(view.source.includes('o := point in std.front\n'), view.source);
  assert.equal(view.doc.nameOf(pointNamed(view, 'o').plane!), 'std.front');
});

test('a projection is one constraint, and the source says `project`', () => {
  const view = docView(`${VIEWS}a := point in front hint((10, 5))\n`
                       + 'b := point in top hint((10, 100))\n');
  view.addConstraints(new C.Project(pointNamed(view, 'a'), pointNamed(view, 'b')));
  const cs = view.sketch.userConstraints();
  assert.equal(cs.length, 1);
  assert.equal(cs[0].typeName, 'Project');
  assert.equal(cs[0].entities().length, 4, 'the core filled the two views in');
  assert.ok(/\na project b\n/.test(view.source), view.source);
  assert.ok(!view.source.includes('project('), `the views are never spelled:\n${view.source}`);
  view.undo();
  assert.equal(view.sketch.userConstraints().length, 0, 'and it is one step back');
});

test('a refused projection changes nothing, says why, and leaves nothing to undo', () => {
  const view = docView(`${VIEWS}a := point in front hint((10, 5))\n`
                       + 'b := point in front hint((20, 5))\nc := point hint((30, 30))\n');
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  const before = view.source;
  view.addConstraints(new C.Project(pointNamed(view, 'a'), pointNamed(view, 'b')));
  assert.equal(view.sketch.userConstraints().length, 0, 'two points of one view');
  assert.ok(said.some((m) => /itself/.test(m)), said.join('\n'));
  view.addConstraints(new C.Project(pointNamed(view, 'a'), pointNamed(view, 'c')));
  assert.equal(view.sketch.userConstraints().length, 0, 'a point on no view');
  assert.ok(said.some((m) => /on no plane/.test(m)), said.join('\n'));
  assert.equal(view.source, before, 'the source did not move');
  view.undo();
  assert.equal(said[said.length - 1], 'nothing to undo');
});

test('deleting a plane takes its clauses and what was projected into it', () => {
  // a projection into the view about to go: its statement never names the plane, so whether
  // it goes too is the model's to say — through the live sketch, which the elaboration's
  // own was taken out into
  const view = docView(`${VIEWS}a := point hint((5, 5)) in front\nb := point hint((5, 85)) in top\na project b\n`);
  // deleting it takes the clauses and the statement
  view.selected = [planeNamed(view, 'top')];
  view.deleteSelected();
  assert.ok(!view.source.includes('top := plane'), view.source);
  assert.ok(view.source.includes('front := plane'), 'the other plane stays');
  assert.ok(!view.source.includes('project'), `the projection went with it: ${view.source}`);
  assert.ok(view.source.includes('b := point hint((5, 85))\n'), `the clause came out: ${view.source}`);
  assert.equal(view.sketch.userConstraints().length, 0);
});

test('a named plane is dropped over the selection, and selected', () => {
  const view = docView(`${VIEWS}in std.front {\nab := line(hint((0, 0)), hint((40, 0)))\n`
                       + 'ac := line(hint((0, 0)), hint((0, 30)))\n}\n');
  view.selected = [view.doc.entity('ab')!, view.doc.entity('ac')!];
  assert.ok(view.addDatum('plane', 'aux'));
  assert.ok(view.source.includes('aux := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1)))'),
            view.source);
  assert.ok(view.source.includes('ab coincident aux\nac coincident aux'), view.source);
  const aux = planeNamed(view, 'aux');
  assert.deepEqual(view.selected, [aux]);
  // holding both lines: the front's own attitude
  const { u, v } = aux.basis;
  assert.ok(Math.hypot(u[0] - 1, u[1], u[2]) < 1e-9 && Math.hypot(v[0], v[1], v[2] - 1) < 1e-9,
            `${u} ${v}`);
});

/* -- the traced picture ------------------------------------------------------------
 *
 * The placement is a similarity in world coordinates, so all of it can be checked without a
 * browser: a `Bitmap` is two numbers, and the fake canvas swallows the one `drawImage` call.
 * What is worth a test is what a person doing the tracing would notice — that the picture is
 * handled like everything else on the canvas, that the drawing still outranks it, and that none
 * of it reaches the document. */

/** A picture, without one.  Everything below is a fact about the placement, not the pixels. */
function bitmap(width = 400, height = 300): Bitmap {
  return { width, height };
}

/** A view with a picture on it, dropped again so the tests start where a user would: with it
 *  on the canvas and nothing selected.  (`traceImage` leaves it selected, which is its own
 *  case below.) */
function traced(text = ANNOTATED): SketchView {
  const view = docView(text);
  view.traceImage(bitmap(), 'photo.png');
  view.dropImage();
  return view;
}

/** Press, move and release on the canvas, as the pointer handlers see it. */
function drag(view: SketchView, from: [number, number], to: [number, number]): void {
  const cv = canvasOf(view);
  cv.fire('pointerdown', pointer(...from));
  cv.fire('pointermove', pointer(...to));
  cv.fire('pointerup', pointer(...to));
}

/** A screen point a given number of pixels along the picture's top edge, which is the frame —
 *  the only part of it a press takes hold of while it is not selected. */
function onFrame(view: SketchView): [number, number] {
  const [tl, tr] = corners(view.underlay!).map(([x, y]) => view.w2s(x, y));
  return [(tl[0] + tr[0]) / 2, (tl[1] + tr[1]) / 2];
}

test('a traced picture lands in the middle of the view, edges in sight, and selected', () => {
  const view = docView(ANNOTATED);
  view.traceImage(bitmap(), 'photo.png');
  const u = view.underlay!;
  assert.deepEqual([u.x, u.y], view.s2w(view.width / 2, view.height / 2));
  assert.equal(u.angle, 0);
  assert.ok(u.picked, 'the handles that place it should be there to be used at once');
  // the longer side spans some but not all of the shorter side of the canvas
  const span = view.len(u.scale * u.image.width);
  assert.ok(span > 0.3 * view.height && span < view.height, `spanned ${span}px`);
  // on it, and only just: a corner is the edge of it, so what is measured is either side
  assert.ok(contains(u, u.x, u.y));
  const [cx, cy] = corners(u)[0];
  const in3 = u.scale * 3;
  assert.ok(contains(u, cx + in3, cy - in3), 'three pixels inside the top-left corner is not on it');
  assert.ok(!contains(u, cx - in3, cy + in3), 'three pixels outside it is');
});

test('world and image coordinates are inverses, turned and scaled or not', () => {
  const view = traced();
  const u = view.underlay!;
  u.angle = 0.7;
  u.scale = 0.42;
  for (const [px, py] of [[0, 0], [37, -11], [-200, 150]]) {
    const back = toImage(u, ...toWorld(u, px, py));
    assert.ok(Math.hypot(back[0] - px, back[1] - py) < 1e-9, `${back} for ${[px, py]}`);
  }
  // and the corners come back in image order: the first is the top-left one, which at a
  // rotation of zero is up and to the left of the centre — the picture is not mirrored
  u.angle = 0;
  const [tl, tr, , bl] = corners(u);
  assert.ok(tl[0] < u.x && tl[1] > u.y, `top-left at ${tl}`);
  assert.ok(tr[0] > u.x && tr[1] > u.y, `top-right at ${tr}`);
  assert.ok(bl[0] < u.x && bl[1] < u.y, `bottom-left at ${bl}`);
});

test('unselected, only its frame answers a press — the middle of it is where you draw', () => {
  const view = traced();
  const u = view.underlay!;
  const middle = view.w2s(u.x, u.y);
  const before = view.sketch.points.length;

  // a click in the middle of it selects nothing and starts a band, exactly as bare canvas does
  drag(view, middle, [middle[0] + 40, middle[1] + 40]);
  assert.ok(!u.picked, 'clicking through it took hold of it');

  // and a drawing tool puts a point down on top of it
  view.setTool('point');
  drag(view, middle, middle);
  assert.equal(view.sketch.points.length, before + 1);
  assert.ok(!u.picked);
  view.setTool('select');

  // its frame, though, is a click target like any other
  drag(view, onFrame(view), onFrame(view));
  assert.ok(u.picked, 'the frame is the handle, and it did not answer');
});

test('selecting the picture and selecting geometry are exclusive', () => {
  const view = traced();
  const u = view.underlay!;
  const a = view.sketch.points[0];
  view.selected = [a];

  drag(view, onFrame(view), onFrame(view));
  assert.ok(u.picked);
  assert.deepEqual(view.selected, [], 'a photograph is not a Primitive and cannot join the list');

  // and back: taking hold of a point lets the picture go
  const on = view.w2s(...a.xy);
  drag(view, on, on);
  assert.deepEqual(view.selected, [a]);
  assert.ok(!u.picked);

  // and it is the *assignment* that lets it go, not the gesture that happened to make one —
  // paste, a rubber band and the constraint list all write this field and none of them can be
  // expected to remember the picture.  Delete would otherwise take the photograph instead.
  view.pickImage();
  assert.ok(u.picked);
  view.selected = [a];
  assert.ok(!u.picked, 'selecting geometry by any route should let the picture go');
});

const BLOCK = `unit mm
use std
use std.solids
in std.top {
a := point hint((0, 0))
b := point hint((20, 0))
c := point hint((20, 10))
d := point hint((0, 10))
ab := line(a, b)
bc := line(b, c)
cd := line(c, d)
da := line(d, a)
}
block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -5, to: 0))
`;

test('a click on a solid selects it by the face it lands on, apart from the drawing', () => {
  const view = docView(BLOCK);
  view.orbit = { az: 0.6, el: 0.5 };
  const top = seenAt(view, [10, 5, 0]);
  drag(view, top, top);
  assert.equal(view.selectedSolids.length, 1);
  const [pick] = view.selectedSolids;
  assert.equal(pick.name, 'block');
  assert.ok(pick.face.startsWith('block.'), pick.face);
  assert.deepEqual(view.selected, []);
  // the drawing outranks what is beneath it, and taking hold of it lets the solid go
  const edge = seenAt(view, [10, 0, 0]);
  drag(view, edge, edge);
  assert.deepEqual(view.selected, [view.doc.entity('ab')]);
  assert.deepEqual(view.selectedSolids, []);
  // and back: picking the solid lets the drawing go; shift toggles it out again
  drag(view, top, top);
  assert.deepEqual(view.selected, []);
  assert.equal(view.selectedSolids.length, 1);
  const cv = canvasOf(view);
  cv.fire('pointerdown', pointer(...top, { shiftKey: true }));
  cv.fire('pointerup', pointer(...top, { shiftKey: true }));
  assert.deepEqual(view.selectedSolids, []);
  // assigning the drawing's selection by any route lets it go, even to nothing — a press on a
  // callout or a constraint's row selects that instead
  drag(view, top, top);
  view.selected = [];
  assert.deepEqual(view.selectedSolids, []);
  // a press on nothing lets it go too
  drag(view, top, top);
  const away = seenAt(view, [10, 80, 0]);
  drag(view, away, away);
  assert.deepEqual(view.selectedSolids, []);
});

test('a solid selected crosses an edit by name, and Delete takes its statement out', () => {
  const view = docView(BLOCK);
  view.orbit = { az: 0.6, el: 0.5 };
  const top = seenAt(view, [10, 5, 0]);
  drag(view, top, top);
  assert.ok(view.apply(view.doc.addEntity('line', ['a', 'c'])));
  assert.deepEqual(view.selectedSolids.map((s) => s.name), ['block'], 'still held, by name');
  view.deleteSelected();
  assert.ok(!view.source.includes('block :='), view.source);
  assert.deepEqual(view.selectedSolids, []);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
});

test('the drawing outranks the picture: a line across it is what a click on the line picks', () => {
  const view = traced();
  const u = view.underlay!;
  const ln = view.sketch.lines[0];
  // put the picture over the line, so the two are under the same pixel
  const mid: [number, number] = [(ln.p1.xy[0] + ln.p2.xy[0]) / 2, (ln.p1.xy[1] + ln.p2.xy[1]) / 2];
  [u.x, u.y] = mid;
  const on = view.w2s(...mid);

  drag(view, on, on);
  assert.deepEqual(view.selected, [ln], 'the picture swallowed a click meant for the drawing');
  assert.ok(!u.picked);
});

test('dragging the picture keeps the place that was grabbed under the pointer', () => {
  const view = traced();
  const u = view.underlay!;
  view.pickImage();                      // selected, so the whole of it drags
  const from = view.w2s(u.x + 3, u.y - 2);
  const held = toImage(u, ...view.s2w(...from));
  const size = u.scale;

  drag(view, from, [from[0] + 55, from[1] - 30]);
  const now = toImage(u, ...view.s2w(from[0] + 55, from[1] - 30));
  assert.ok(Math.hypot(now[0] - held[0], now[1] - held[1]) < 1e-6,
            `the picture slipped: ${held} became ${now}`);
  assert.equal(u.scale, size, 'a move is not a resize');
  assert.equal(u.angle, 0, 'and not a rotation');
});

test('a press on the frame selects and moves it in the one gesture', () => {
  const view = traced();
  const u = view.underlay!;
  const from = onFrame(view);
  const was: [number, number] = [u.x, u.y];

  drag(view, from, [from[0] + 40, from[1]]);
  assert.ok(u.picked);
  assert.ok(Math.abs(u.x - was[0] - view.world(40)) < 1e-9, 'it did not follow the pointer');
  assert.equal(u.y, was[1]);
});

test('dragging a corner sizes and turns it about a centre that stays put', () => {
  const view = traced();
  const u = view.underlay!;
  view.pickImage();                      // handles exist only while it is selected
  const centre: [number, number] = [u.x, u.y];
  const grip = view.w2s(...corners(u)[0]);
  const to: [number, number] = [grip[0] - 60, grip[1] + 25];

  drag(view, grip, to);
  assert.deepEqual([u.x, u.y], centre, 'the centre moved');
  assert.ok(u.angle !== 0, 'it did not turn');
  // the corner that was taken hold of is where the pointer left it — which is the whole of
  // what makes one handle do both jobs without a mode
  const at = view.w2s(...corners(u)[0]);
  assert.ok(Math.hypot(at[0] - to[0], at[1] - to[1]) < 1e-6, `corner at ${at}, pointer at ${to}`);
  // and the scale stayed uniform: the two sides keep the ratio the pixels have
  const side = (a: number[], b: number[]): number => Math.hypot(b[0] - a[0], b[1] - a[1]);
  const [tl, tr, , bl] = corners(u);
  assert.ok(Math.abs(side(tl, tr) / side(tl, bl) - u.image.width / u.image.height) < 1e-9,
            'the picture was squashed');
});

test('a corner handle is not there to be grabbed until the picture is selected', () => {
  const view = traced();
  const u = view.underlay!;
  const grip = view.w2s(...corners(u)[0]);
  const was = { scale: u.scale, angle: u.angle };

  drag(view, grip, [grip[0] - 60, grip[1] + 25]);
  assert.deepEqual({ scale: u.scale, angle: u.angle }, was, 'an unselected corner resized it');
});

test('Delete takes the picture when the picture is what is selected, and only then', () => {
  const view = traced();
  view.selected = [view.sketch.points[0]];
  const points = view.sketch.points.length;
  view.deleteSelected();
  assert.ok(view.underlay, 'deleting a point took the photograph with it');
  assert.equal(view.sketch.points.length, points - 1);

  view.pickImage();
  const source = view.source;
  view.deleteSelected();
  assert.equal(view.underlay, null);
  assert.equal(view.source, source, 'removing the picture spliced the document');
});

test('Space selects nothing: the drawing\'s selection, the picture and the solids let go', () => {
  const view = traced();
  let told = 0;
  view.onSelect = () => { told++; };
  view.selected = [view.sketch.points[0], view.sketch.points[1]];
  const source = view.source;
  view.selectNone();
  assert.deepEqual(view.selected, []);
  assert.equal(told, 1, 'the shell was not told, so a focused constraint would stay focused');
  view.pickImage();
  view.selectNone();
  assert.ok(view.underlay && !view.underlay.picked, 'the picture stayed selected');
  assert.ok(view.underlay, 'letting the picture go took it away');
  assert.equal(view.source, source, 'selecting nothing edited the document');

  const solid = extruding('block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -5, to: 0))\n');
  solid.pickSolid({
    name: 'block', index: solid.doc.solids().find((s) => s.name === 'block')!.index, face: '',
  });
  solid.selectNone();
  assert.equal(solid.selectedSolids.length, 0);
  assert.equal(solid.tool, 'extrude', 'selecting nothing put the tool down');
});

test('the picture is not in the document: nothing it does is written, saved or undone', () => {
  const view = traced();
  const u = view.underlay!;
  const source = view.source;
  view.pickImage();
  const on = view.w2s(u.x, u.y);

  drag(view, on, [on[0] + 90, on[1] + 15]);
  assert.notEqual(u.x, view.s2w(...on)[0], 'the test moved nothing');
  assert.equal(view.source, source, 'a traced picture wrote itself into the document');
  view.undo();
  assert.equal(view.source, source, 'undo stepped over a document edit that never happened');
  assert.ok(view.underlay, 'and undo took the photograph away');
  assert.ok(!dumps(view.sketch).includes('photo.png'));
});

test('fading is kept on the scale, from either end', () => {
  const view = traced();
  const u = view.underlay!;
  for (let i = 0; i < 20; i++) view.fadeImage(-0.1);
  assert.equal(u.opacity, 0);
  for (let i = 0; i < 20; i++) view.fadeImage(0.1);
  assert.equal(u.opacity, 1);
});

test('a three-point arc is drawn in the standard plane the eye faces, its core-minted centre too',
     () => {
  const view = docView(VIEWS);
  view.orbit = { az: -Math.PI / 2, el: Math.PI / 2 };   // straight down: the top faces the eye
  view.setTool('arc3');
  const top = planeNamed(view, 'std.top');
  assert.equal(view.toolPlane, top);
  click(view, 0, 60);
  click(view, 40, 60);
  click(view, 20, 75);            // the third click makes the circumcircle, and its centre
  assert.equal(view.sketch.arcs.length, 1);
  const arc = view.sketch.arcs[0];
  // the centre is minted inside the core, after the two ends were joined: left in space it
  // is a straddling statement no `in` clause can say, and the source stops tracking the drawing
  assert.equal(arc.children.length, 3, 'centre, start and end');
  for (const p of arc.children) {
    assert.equal(p.plane, top, 'every point of the arc is in the plane');
  }
  view.afterEdit();
  assert.ok(view.source.includes('\nin std.top {\n'), view.source);
  // and the source keeps up: a second sync is not refused
  const before = view.source;
  view.syncSource();
  assert.equal(view.source, before);
});

test('a plane selected is drawn on no more than anything else is', () => {
  const view = docView(VIEWS);
  const top = planeNamed(view, 'top');
  view.selected = [top];
  // a structural edit re-elaborates and rebinds the selection: the plane comes back selected
  assert.ok(view.apply(view.doc.addPoint(3, 4)));
  assert.deepEqual(view.namesOf(view.selected), ['top']);
  view.selected = [];
  view.setTool('point');
  click(view, 12, 12);
  assert.equal(view.sketch.points.at(-1)!.plane, null, 'the next point stands in space');
});

/* -- the workspace: every sketch on its own plane, seen by one eye ---------------------------
 *
 * Where a view stands in space and how the eye sees it is the core's, and tested there
 * (`workspace.rs`).  What is worth a test here is the view's side of it: what a tool draws in
 * space, the standard plane a tool that cannot yet draws in, a standard plane coming in on its
 * first use, a drag that stays in its own plane, the camera's buttons and what a fit frames. */

const FRONT = { az: -Math.PI / 2, el: 0 };

function closeTo(a: readonly number[], b: readonly number[], tol = 1e-6): boolean {
  return a.length === b.length && a.every((x, i) => Math.abs(x - b[i]) < tol);
}

test('a flat drawing opens square on to the front, and one with a solid from three quarters', () => {
  const view = docView(examples.source('rect_fillets'));
  view.load(examples.source('rect_fillets'));
  assert.ok(closeTo([view.orbit.az, view.orbit.el], [FRONT.az, FRONT.el]), JSON.stringify(view.orbit));
  view.load(PROJECTED_CIRCLE);
  assert.ok(view.orbit.el > 0.1, `a solid is looked at from above the horizon: ${view.orbit.el}`);
  view.doc.dispose();
});

test('a tool that cannot draw in space yet draws in the standard plane the eye faces', () => {
  const view = docView(VIEWS);
  // the section bar offers the standard planes and the document's own
  assert.deepEqual(view.planeChoices(), ['std.front', 'std.side', 'std.top', 'front', 'top']);
  assert.equal(view.facingPlane(), 'std.front', 'square on to the front');
  view.setTool('line');
  assert.equal(view.toolPlane, null, 'a line is drawn in space');
  view.setTool('arc3');
  assert.equal(view.toolPlane, planeNamed(view, 'std.front'));
  // from above, the top faces the eye, and the arc's points are drawn in it
  view.orbit = { az: -Math.PI / 3, el: 1.2 };
  assert.equal(view.facingPlane(), 'std.top');
  click(view, 20, 110);
  click(view, 60, 110);
  click(view, 40, 125);
  assert.equal(view.sketch.arcs.length, 1);
  for (const p of view.sketch.arcs[0].children) {
    assert.equal(p.plane, planeNamed(view, 'std.top'));
  }
  assert.ok(view.source.includes('\nin std.top {\n'), view.source);
});

test('what a tool mints stands in no plane, where it was seen', () => {
  const view = docView(VIEWS);
  view.orbit = { az: 0.3, el: 0.4 };
  view.setTool('line');
  click(view, 10, 20);
  click(view, 40, -5);
  const at = /\bp(\d) := point hint\(\((-?[\d.e-]+), (-?[\d.e-]+), (-?[\d.e-]+)\)\)\n/g;
  const written = [...view.source.matchAll(at)];
  assert.equal(written.length, 2, view.source);
  for (const [, n] of written) {
    const p = pointNamed(view, `p${n}`);
    assert.equal(p.plane, null);
    assert.ok(view.inSpace(p), `p${n} stands in space`);
  }
  // each where the eye saw the click, to the half pixel its digits are rounded to
  assert.ok(closeTo(view.seen(pointNamed(view, 'p0')), view.w2s(10, 20), 0.5 + 1e-9));
  assert.ok(closeTo(view.seen(pointNamed(view, 'p1')), view.w2s(40, -5), 0.5 + 1e-9));
  assert.ok(/:= line\(p0, p1\)/.test(view.source), view.source);
  // and the eye stays where it was: there is no plane to face
  assert.ok(closeTo([view.orbit.az, view.orbit.el], [0.3, 0.4]));
});

test('an arc over points in space is written, and drawn through its three points', () => {
  const view = docView(VIEWS);
  view.setTool('arc');
  click(view, 10, 10);
  click(view, 40, 10);
  click(view, 16, 50);            // off the radius: the end is put on it, along its ray
  assert.ok(/a\d+ := arc\(center: p0, start: p1, end: p2\)( hint\(r: [\d.]+\))?\n/.test(view.source),
            view.source);
  // and the solve moved neither the centre nor the start from where they were clicked
  assert.ok(view.source.includes('p0 := point hint((10, 0, 10))\n'), view.source);
  assert.ok(view.source.includes('p1 := point hint((40, 0, 10))\n'), view.source);
  const [c, e] = [pointNamed(view, 'p0'), pointNamed(view, 'p2')];
  assert.ok(Math.abs(Math.hypot(...[0, 1].map((k) => view.seen(e)[k] - view.seen(c)[k]))
                     - view.len(30)) < 1e-6, 'the end is on the radius');
  assert.ok(!/arc\(.*\) in /.test(view.source), `no plane is named: ${view.source}`);
  assert.equal(view.sketch.arcs.length, 1);
  // one step back takes the arc and its points together
  view.undo();
  assert.equal(view.source, VIEWS);
});

test('a circle is drawn in space square to the line of sight, its radius as the eye sees it',
     () => {
  const view = docView(VIEWS);
  view.orbit = { az: 0.3, el: 0.4 };
  view.setTool('circle');
  assert.equal(view.toolPlane, null, 'a circle is drawn in space');
  click(view, 10, 20);
  click(view, 40, 20);
  // its centre a point in space, and the circle square to an axis of its own along the sight
  const m = /c\d+ := circle\(center: p0, normal: hint\(dir: \(([^)]*)\)\)\) hint\(r: ([\d.]+)\)\n/
    .exec(view.source);
  assert.ok(m, view.source);
  assert.equal(Number(m[2]), 30, 'the radius the eye measured');
  const { toward } = eyeFrame(0.3, 0.4);
  const dir = m[1].split(',').map(Number);
  assert.ok(m[1].split(',').every((s) => (s.split('.')[1] ?? '').length <= 4),
            `the sight to four places, and not written back longer: ${m[1]}`);
  assert.ok(Math.abs(dir.reduce((s, x, k) => s + x * toward[k], 0) - 1) < 1e-3, `${dir}`);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  assert.ok(view.inSpace(pointNamed(view, 'p0')));
  assert.ok(Math.abs(view.sketch.circles[0].radius.value - 30) < 1e-9, 'and it stands so');
  // one step back takes the circle and its centre together
  view.undo();
  assert.equal(view.source, VIEWS);
});

test('held to a plane, what is drawn is drawn in it and written in its block', () => {
  // a plane through (0, 0, 10), tilted up 45° about x
  const src = `${VIEWS}w := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 1)))`
    + ' hint(origin: (0, 0, 10))\nfix(origin == (0, 0, 10)) w\n';
  const view = docView(src);
  view.orbit = { az: 0.3, el: 0.4 };
  view.holdTo('w');
  const w = planeNamed(view, 'w');
  assert.equal(view.heldPlane, w);
  view.setTool('line');
  assert.equal(view.toolPlane, w, 'every tool draws in it');
  click(view, 10, 20);
  click(view, 40, 30);
  assert.ok(/\nin w \{\n  p0 := point hint\(\([^)]*\)\)\n  p1 := point hint\(\([^)]*\)\)\n  l0 := line\(p0, p1\)\n\}\n$/
    .test(view.source), view.source);
  for (const n of ['p0', 'p1']) assert.equal(pointNamed(view, n).plane, w, `${n} is drawn in w`);
  // a circle drawn on goes on in the same block
  view.setTool('circle');
  click(view, 70, 20);
  click(view, 90, 20);
  assert.equal(view.source.split('in w {').length, 2, view.source);
  assert.ok(/\n  c0 := circle\(center: p2\)[^\n]*\n\}\n$/.test(view.source), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  // let go, a point is drawn in space again, after the block
  view.holdTo(null);
  assert.equal(view.heldPlane, null);
  view.setTool('point');
  click(view, 5, 5);
  assert.ok(/\}\np3 := point hint\(\([^)]*, [^)]*, [^)]*\)\)\n$/.test(view.source), view.source);
  assert.ok(view.inSpace(pointNamed(view, 'p3')));
});

test('held to a face, what is drawn is held to the plane lying on it, or one written there', () => {
  const view = docView(BLOCK);
  view.orbit = { az: 0.3, el: 0.4 };
  const index = view.doc.solids().find((s) => s.name === 'block')!.index;
  // the near cap lies on the profile's own plane: held to that, and nothing is written
  const before = view.source;
  view.holdToFace({ name: 'block', index, face: 'block.near', at: [10, 5, 0] });
  assert.equal(view.heldTo, 'std.top');
  assert.equal(view.source, before);
  // the far one has none: a plane is written touching it, and the drawing held to that
  view.holdToFace({ name: 'block', index, face: 'block.far', at: [10, 5, -5] });
  const name = view.heldTo!;
  assert.ok(name && name !== 'std.top', `held to ${name}`);
  assert.ok(view.source.includes(`${name}.origin in boundary(block.far.side)`), view.source);
  view.setTool('point');
  click(view, 10, 20);
  assert.ok(new RegExp(`\\nin ${name} \\{\\n  p0 := point hint\\(\\([^)]*\\)\\)\\n\\}\\n$`)
              .test(view.source), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  // the plane written is an edit like any other: undone, the drawing lets it go
  view.undo();
  view.undo();
  assert.equal(view.source, before);
  assert.equal(view.heldPlane, null);
  assert.equal(view.heldTo, null);
});

test('held to a turned face, what is drawn is held to a plane touching it where it was clicked', () => {
  // a cylinder of radius 10 about the upright
  const view = docView(`use std
use std.solids
in std.front {
  o := point hint((0, 0))
  e := point hint((10, 0))
  g := point hint((10, 30))
  h := point hint((0, 30))
  base := line(o, e)
  side := line(e, g)
  top := line(g, h)
  up := line(h, o)
}
fix((0, 0)) o
fix((10, 0)) e
fix((10, 30)) g
fix((0, 30)) h
drum := solid(std.solids.Revolution(face(base, side, top, up), about: up))
`);
  const index = view.doc.solids().find((s) => s.name === 'drum')!.index;
  view.holdToFace({ name: 'drum', index, face: 'drum.side', at: [0, -10, 12] });
  const name = view.heldTo!;
  assert.ok(name, view.source);
  assert.ok(view.source.includes(`${name} tangent(at: ${name}.origin) boundary(drum.side.side)`),
            view.source);
  assert.ok(view.source.includes('hint(origin: (0, -10, 12))'), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
});

test('held to the cut end of a partial turn, what is drawn lies on it', () => {
  const drum = (turn: string) => docView(`use std
use std.place (horizontal)
use std.solids
in std.front {
  o := point hint((0, 0))
  e := point hint((10, 0))
  g := point hint((10, 30))
  h := point hint((0, 30))
  base := line(o, e)
  side := line(e, g)
  top := line(g, h)
  up := line(h, o)
}
fix((0, 0)) o
fix((10, 0)) e
fix((10, 30)) g
fix((0, 30)) h
drum := solid(std.solids.Revolution(face(base, side, top, up), about: up, to: ${turn}))
`);
  const view = drum('60deg');
  const index = view.doc.solids().find((s) => s.name === 'drum')!.index;
  view.holdToFace({ name: 'drum', index, face: 'drum.end', at: [3, -3 * Math.sqrt(3), 12] });
  const name = view.heldTo!;
  assert.ok(name, view.source);
  assert.ok(view.source.includes(`${name} tangent(at: ${name}.origin) boundary(drum.end.side)`),
            view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  // held to it again, the same plane is found
  view.holdTo(null);
  view.holdToFace({ name: 'drum', index, face: 'drum.end', at: [2, -2 * Math.sqrt(3), 20] });
  assert.equal(view.heldTo, name);
  // and one that stops on a plane there already is held to that
  const quarter = drum('90deg');
  quarter.holdToFace({ name: 'drum', index, face: 'drum.end', at: [0, -5, 12] });
  assert.equal(quarter.heldTo, 'std.side');
});

test('a point put on a face stands on it, selected, and is one step to undo', () => {
  const view = docView(BLOCK);
  const index = view.doc.solids().find((s) => s.name === 'block')!.index;
  const before = view.source;
  view.pointOnFace({ name: 'block', index, face: 'block.far', at: [10, 5, -4.7] });
  assert.ok(view.source.includes('p0 in boundary(block.far.side)'), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  assert.deepEqual(view.selected, [pointNamed(view, 'p0')]);
  view.undo();
  assert.equal(view.source, before);
  // a face that is no set is said, and nothing written
  view.pointOnFace({ name: 'block', index, face: 'block.nowhere', at: [0, 0, 0] });
  assert.equal(view.source, before);
});

test('a spline over points in space is written, and read again as a curve in space', () => {
  const view = docView(VIEWS);
  view.setTool('spline');
  for (const [x, y] of [[10, 10], [30, 40], [60, 20], [90, 50]]) click(view, x, y);
  view.finishCurve();
  assert.ok(/s\d+ := spline\(p0, p1, p2, p3\)\n/.test(view.source), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  for (const n of ['p0', 'p1', 'p2', 'p3']) assert.ok(view.inSpace(pointNamed(view, n)), n);
});

test('a spline in space is picked where it is seen, selected, and deleted', () => {
  const view = docView('use std\na := point hint((0, 0, 0))\nb := point hint((10, 20, 5))\n'
    + 'c := point hint((30, -10, 15))\nd := point hint((40, 10, 0))\ns := spline(a, b, c, d)\n');
  view.orbit = { az: 0.6, el: 0.5 };
  // where the box draws it: the curve traced in space the spline is
  const drawn = overview3(view.sketch, 0, 'datums').find((i) => i.kind === 'traced')!;
  assert.ok(drawn, 'the spline is drawn as a curve in space');
  const at = seenAt(view, drawn.pts[Math.floor(drawn.pts.length / 2)]);
  const hit = view.pick(...at);
  assert.ok(hit instanceof Traced, `picked ${hit?.kind}`);
  assert.equal(view.doc.nameOf(hit), 's', 'by the name the document gave the spline');
  view.setTool('select');
  drag(view, at, at);
  assert.deepEqual(view.selected, [hit]);
  view.deleteSelected();
  assert.ok(!view.source.includes('s := spline'), view.source);
  assert.ok(view.source.includes('d := point hint((40, 10, 0))'), 'its points stay');
});

test('a standard plane the document does not have comes in with `use std` on the first press', () => {
  const view = docView('w := 100\n');
  view.orbit = { az: 0, el: 0 };              // looking at the side from +x
  assert.equal(view.facingPlane(), 'std.side');
  view.setTool('arc3');
  click(view, 10, 20);
  click(view, 50, 20);
  click(view, 30, 35);
  assert.equal(view.doc.nameOf(view.sketch.arcs[0].children[0].plane!), 'std.side');
  assert.ok(view.source.startsWith('use std\n'), view.source);
  assert.ok(view.source.includes('\nin std.side {\n'), view.source);
  assert.ok(!view.source.includes('fix('), view.source);
  // and undo takes the whole of it back, the `use` included
  view.undo();
  view.undo();
  assert.equal(view.source, 'w := 100\n');
});

test('a point on a plane seen at an angle drags along that plane', () => {
  const view = docView(`${VIEWS}a := point in top hint((10, 120))\n`);
  view.orbit = { az: -Math.PI / 3, el: Math.PI / 6 };
  const a = pointNamed(view, 'a');
  const at = view.seen(a);
  const to: [number, number] = [at[0] + 30, at[1] - 10];
  drag(view, at, to);
  const moved = pointNamed(view, 'a');
  // where the pointer let go, read on the top plane, is where the point now is — to the digits
  // a pixel of that plane justifies, so within half of one each way
  const want = view.inView(view.viewOf(moved), () => view.s2w(...to))!;
  const px = view.camOf(view.viewOf(moved))!.pixel;
  assert.ok(closeTo(moved.xy, want, px / 2 + 1e-9), `${moved.xy} ${want}`);
  assert.ok(closeTo(view.seen(moved), to, 1), 'and it is seen under the pointer');
  assert.equal(moved.plane, planeNamed(view, 'top'));
});

test('the right button turns the workspace and the middle one slides it; neither edits', () => {
  const view = docView(examples.source('rect_fillets'));
  const before = view.source;
  const cv = canvasOf(view);
  const orbit = { ...view.orbit };
  cv.fire('pointerdown', pointer(400, 300, { button: 2, buttons: 2 }));
  cv.fire('pointermove', pointer(460, 280, { button: 2, buttons: 2 }));
  cv.fire('pointerup', pointer(460, 280, { button: 2, buttons: 0 }));
  assert.ok(!closeTo([view.orbit.az, view.orbit.el], [orbit.az, orbit.el]), 'the eye turned');
  const x0 = view.cam.originX;
  cv.fire('pointerdown', pointer(400, 300, { button: 1, buttons: 4 }));
  cv.fire('pointermove', pointer(430, 300, { button: 1, buttons: 4 }));
  cv.fire('pointerup', pointer(430, 300, { button: 1, buttons: 0 }));
  assert.equal(view.cam.originX, x0 + 30, 'the middle button slides it');
  assert.equal(view.source, before, 'and nothing in the document moved');
});

test('a click picks what is seen under it, though another view lies there on the page', () => {
  const view = docView('use std\nuse std.solids\nf := point hint((10, 10)) in std.front\nfix((10, 10)) f\n'
    + 's := point hint((10, 10)) in std.side\nfix((10, 10)) s\n');
  view.orbit = { az: -Math.PI / 4, el: Math.PI / 6 };
  const f = pointNamed(view, 'f'), s = pointNamed(view, 's');
  assert.notDeepEqual(view.seen(f), view.seen(s), 'one place on the page, two in space');
  assert.equal(view.pick(...view.seen(f)), f);
  assert.equal(view.pick(...view.seen(s)), s);
  // and a band round one of them takes that one alone
  const cv = canvasOf(view);
  const [x, y] = view.seen(s);
  cv.fire('pointerdown', pointer(x - 6, y - 6));
  cv.fire('pointermove', pointer(x + 6, y + 6));
  cv.fire('pointerup', pointer(x + 6, y + 6));
  assert.deepEqual(view.selected, [s]);
});

test('a band takes whatever it touches, though neither end of a line is inside it', () => {
  const view = docView('use std\nuse std.solids\nin std.front {\na := point hint((0, 0))\nfix((0, 0)) a\n'
    + 'b := point hint((100, 0))\nfix((100, 0)) b\nab := line(a, b)\n'
    + 'c := point hint((0, 60))\nfix((0, 60)) c\nd := point hint((100, 60))\nfix((100, 60)) d\n'
    + 'cd := line(c, d)\n}\n');
  view.orbit = { ...FRONT };
  const cv = canvasOf(view);
  const [x0, y] = view.seen(pointNamed(view, 'a'));
  const [x1] = view.seen(pointNamed(view, 'b'));
  const x = (x0 + x1) / 2;
  cv.fire('pointerdown', pointer(x - 4, y - 4));
  cv.fire('pointermove', pointer(x + 4, y + 4));
  cv.fire('pointerup', pointer(x + 4, y + 4));
  assert.deepEqual(view.selected, [view.doc.entity('ab')]);
});

test('a fit frames everything the workspace shows, solids included', () => {
  const view = docView(examples.source('solid_flange'));
  assert.ok(solve(view.sketch).success);
  view.orbit = { ...FRONT };
  view.fit();
  // the section draws only the half right of the axis; the turned part reaches as far left
  const axis = view.seen(pointNamed(view, 'std.origin'));
  const rim = view.seen(pointNamed(view, 'ab.p2'));
  const reach = rim[0] - axis[0];
  assert.ok(reach > 0);
  assert.ok(axis[0] - reach >= 0, `the far side of the turned part is on screen: ${axis[0] - reach}`);
  assert.ok(rim[0] <= view.width);
  view.doc.dispose();
});

test('a new document is one undo step, and takes nothing in flight with it', () => {
  const view = docView(examples.source('rect_fillets'));
  const before = view.source;
  // half a spline fit, a plane armed: state that points into the sketch about to be replaced
  view.setTool('splinefit');
  click(view, 30, 30);
  click(view, 60, 40);
  assert.equal(view.pendingFit.length, 2, 'two places collected');
  view.newDocument();
  assert.notEqual(view.source, before, 'a fresh sheet');
  assert.deepEqual(view.pendingFit, [], 'the fit did not come along');
  assert.deepEqual(view.pending, []);
  // ⌘Z is the drawing that was replaced — the *last* state of it, not an older one — and ⌘⇧Z
  // is the fresh sheet again
  view.undo();
  assert.equal(view.source, before, 'undo restores the document New replaced');
  view.redo();
  assert.notEqual(view.source, before, 'and redo is the new one again');
  // a test case loaded from the menu goes the same way
  view.load(examples.source('bracket'));
  assert.ok(view.sketch.planes.length, 'the bracket');
  view.undo();
  assert.notEqual(view.source, before);
  assert.equal(view.source, 'use std\n', 'back to the sheet it replaced');
});

/** The spatial demos the menu offers as files: each opens and solves, and the one freedom the
 *  sphere demo leaves — a point of the side view on the ball — drags, staying on the ball. */
test('the spatial demos open, and the point on the ball drags', async () => {
  const { readFile } = await import('node:fs/promises');
  const files: Record<string, string> =
    JSON.parse(await readFile(new URL('../examples/sources.json', import.meta.url), 'utf8'));
  for (const name of ['skew_axes', 'hypoid_pitch_cones', 'sphere_cone_cylinder']) {
    const view = docView(files[`${name}.sv`]);
    assert.ok(view.doc.ok, `${name}: ${JSON.stringify(view.doc.diagnostics)}`);
    assert.ok(solve(view.sketch).success, `${name} solves`);
    if (name !== 'sphere_cone_cylinder') continue;
    // the side view is `std.side`, the plane x = 0, its x the world's y and up as up; the ball
    // is 12 about (-8, 0, 38).  Looked at from three quarters, the point is dragged on the side
    // view's plane, wherever it is seen
    view.orbit = { az: -Math.PI / 4, el: Math.PI / 6 };
    const pb = pointNamed(view, 'pb');
    const onBall = ([x, y]: [number, number]) => Math.hypot(8, x, y - 38);
    const before = pb.xy;
    assert.ok(Math.abs(onBall(before) - 12) < 1e-6, `pb on the ball: ${onBall(before)}`);
    const at = view.seen(pb);
    drag(view, at, [at[0] + 10, at[1] - 25]);
    const after = pointNamed(view, 'pb').xy;
    assert.notDeepEqual(after, before, 'the point moved');
    assert.ok(Math.abs(onBall(after) - 12) < 1e-6, `and is still on the ball: ${onBall(after)}`);
  }
});

test('a dimension over a param opens as written, and an edit of it goes into the source', (t) => {
  t.mock.method(globalThis, 'requestAnimationFrame', () => 1);
  const v = new SketchView(fakeCanvas(), Document.read(examples.source('rect_fillets')));
  t.after(() => { v.doc.dispose(); });
  const width = (): Constraint => v.sketch.userConstraints()
    .find((c) => c.typeName === 'Distance' && c.written === 'w')!;
  const c = width();
  assert.ok(c, 'the width is written `w`, and the record says so');
  assert.equal(c.d, 100, 'and holds the number the param came to');

  // an expression over the other param: the source says it, and the drawing holds to it
  assert.ok(v.startDimension([c], false, null));
  assert.equal(v.rewriteDimension('2 * h'), null);
  assert.equal(v.liveDim, null, 'accepting it ends the dimension');
  assert.match(v.source, /l1 distance\(2 \* h\) r2/);
  const now = v.sketch.userConstraints().find((k) => k.written === '2 * h');
  assert.ok(now, 'drawn as written');
  assert.equal(now.d, 120, 'h is the param, not an unknown of the sketch');
  v.undo();
  assert.match(v.source, /l1 distance\(w\) r2/, 'one undo step back');

  // a text that does not elaborate is refused, and the dimension stays open to correct it
  assert.ok(v.startDimension([width()], false, null));
  assert.notEqual(v.rewriteDimension('2 *'), null);
  assert.ok(v.liveDim, 'still being edited');
  assert.match(v.source, /l1 distance\(w\) r2/);
  v.endDimension(false);
});

test('a point in space is drawn and picked where it stands, whichever way the eye looks', () => {
  const view = docView('use std\nuse std.solids\np := point hint((10, 20, 30))\n'
    + 'in std.front {\n  f := point\n  fix((10, 30)) f\n}\n'
    + 'in std.top {\n  t := point\n  fix((10, 20)) t\n}\n');
  const named = (n: string) => view.doc.entity(n) as Point;
  const [p, f, t] = [named('p'), named('f'), named('t')];
  // square on to the front, p is seen where its x and z are; from above, where its x and y are
  const faceOn = (name: string) => {
    view.orbit = lookOf(view.workspace(), planeNamed(view, name).index)!;
  };
  faceOn('std.front');
  assert.ok(closeTo(view.seen(p), view.seen(f)), `${view.seen(p)} vs ${view.seen(f)}`);
  faceOn('std.top');
  assert.ok(closeTo(view.seen(p), view.seen(t)), `${view.seen(p)} vs ${view.seen(t)}`);
  // from the side the three stand apart, and a click on p picks p
  faceOn('std.side');
  assert.equal(view.pick(...view.seen(p)), p, 'a click on it picks it');
  view.doc.dispose();
});

/* -- the datum buttons (#162 F1) ------------------------------------------------------- */

/** On the front: `a` at (10, 0), `c` at (40, 30), `ab` along x to (40, 0) — and far enough out
 *  that the standard axes, drawn across the drawing's reach, reach past where they are clicked. */
const DATUMS = `use std
use std.solids
in std.front {
a := point hint((10, 0))
b := point hint((40, 0))
c := point hint((40, 30))
ab := line(a, b)
fix((10, 0)) a
fix((40, 0)) b
fix((40, 30)) c
}
`;

test('Plane and Axis drop a free datum with nothing selected, and select it', () => {
  const view = docView(DATUMS);
  view.selected = [];
  assert.ok(view.addDatum('plane'));
  assert.ok(view.source.includes('v0 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1))) '
                                 + 'hint(origin: (0, '), view.source);
  const v0 = view.doc.entity('v0');
  assert.ok(v0 instanceof Plane);
  assert.deepEqual(view.selected, [v0]);
  view.selected = [];
  assert.ok(view.addDatum('axis'));
  assert.ok(/x0 := axis hint\(dir: \(/.test(view.source), view.source);
  assert.ok(view.doc.entity('x0') instanceof Axis);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
});

test('a datum dropped on a selection is constrained to it, and a selection no rule takes is '
     + 'refused', () => {
  const view = docView(`${DATUMS}in std.front {\nk := circle(center: a) hint(r: 3)\n}\n`);
  const ent = (n: string) => view.doc.entity(n)!;
  // three points: a plane through them
  view.selected = [ent('a'), ent('b'), ent('c')];
  assert.ok(view.addDatum('plane'));
  assert.ok(view.source.includes('v0 coincident a\nv0 coincident b\nv0 coincident c'), view.source);
  // two points: an axis through both
  view.selected = [ent('a'), ent('c')];
  assert.ok(view.addDatum('axis'));
  assert.ok(view.source.includes('a coincident x0\nc coincident x0'), view.source);
  // a point and a plane: the plane's normal through the point
  view.selected = [ent('c'), ent('std.top')];
  assert.ok(view.addDatum('axis'));
  assert.ok(view.source.includes('c coincident x1\nx1 perpendicular std.top'), view.source);
  // a point and an axis: a plane through the point, square to the axis
  view.selected = [ent('b'), ent('x1')];
  assert.ok(view.addDatum('plane'));
  assert.ok(view.source.includes('v1 coincident b\nx1 perpendicular v1'), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  // a circle places nothing: refused, the text untouched
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  const before = view.source;
  view.selected = [ent('k')];
  assert.equal(view.addDatum('plane'), false);
  assert.equal(view.source, before);
  assert.ok(said.some((m) => /does not place/.test(m)), said.join('\n'));
});

test('the constraint bar relates points, lines, axes and planes by what is selected', () => {
  const view = docView(`${DATUMS}t := axis hint(dir: (0, 0, 1))\n`
                       + 'fix(dir == (0, 0, 1), origin == (5, 5, 0)) t\n'
                       + 'w := plane(u: std.x, v: std.y) hint(origin: (0, 0, 10))\n');
  const ent = (n: string) => view.doc.entity(n)!;
  const said = (word: string, ...sel: string[]): string | undefined =>
    meant(word, sortSelection(sel.map(ent)))?.name;
  assert.equal(said('coincident', 'c', 'w'), 'PointOnPlane');
  assert.equal(said('coincident', 'w', 'c'), 'PointOnPlane', 'whichever is picked first');
  assert.equal(said('coincident', 'w', 'ab'), 'LineOnPlane');
  assert.equal(said('coincident', 't', 'w'), 'AxisOnPlane');
  assert.equal(said('coincident', 'c', 't'), 'PointOnAxis');
  assert.equal(said('coincident', 't', 'ab'), 'LineOnAxis');
  assert.equal(said('coincident', 't', 'std.z'), 'AxisCoincident');
  assert.equal(said('coincident', 'a', 'c'), 'Coincident', 'two points meet, as on a page');
  assert.equal(said('parallel', 'ab', 't'), 'Parallel3');
  assert.equal(said('parallel', 't', 'w'), 'AxisParallelPlane');
  assert.equal(said('parallel', 'w', 'std.top'), 'PlaneParallel');
  assert.equal(said('perpendicular', 't', 'w'), 'AxisPerpendicularPlane');
  assert.equal(said('perpendicular', 'ab', 'w'), 'LinePerpendicularPlane');
  assert.equal(said('perpendicular', 't', 'std.x'), 'Perpendicular3');
  assert.equal(said('parallel', 'c', 'w'), undefined, 'a point is parallel to nothing');
  assert.equal(said('coincident', 'a', 'b', 'c'), undefined, 'a pair, not three');
  // stated, a ray slot takes the line before the axis; written back, each is its word
  const c = stated(meant('parallel', sortSelection([ent('t'), ent('ab')]))!,
                   sortSelection([ent('t'), ent('ab')]));
  view.addConstraints(c);
  assert.ok(view.source.includes('ab parallel t'), view.source);
});

test('on a page the bar states the 2D kinds, and a number on two lines is a gap or an angle', () => {
  const view = docView(`use std
use std.solids
in std.front {
a := point hint((0, 0))
b := point hint((40, 0))
c := point hint((0, 10))
d := point hint((40, 10))
e := point hint((0, 30))
m := point hint((20, 5))
ab := line(a, b)
cd := line(c, d)
ae := line(a, e)
k := circle(center: m) hint(r: 5)
q := arc(center: m) hint(r: 8)
}
`);
  const ent = (n: string) => view.doc.entity(n)!;
  const said = (word: string, ...sel: string[]): string | undefined =>
    meant(word, sortSelection(sel.map(ent)))?.name;
  assert.equal(said('parallel', 'ab', 'cd'), 'Parallel', 'two lines on a page, not in space');
  assert.equal(said('perpendicular', 'ab', 'ae'), 'Perpendicular');
  assert.equal(said('coincident', 'ab', 'm'), 'PointOnLine');
  assert.equal(said('coincident', 'm', 'k'), 'PointOnCircle');
  assert.equal(said('coincident', 'q', 'e'), 'PointOnCircle', 'an arc is a circle here');
  assert.equal(said('coincident', 'ab', 'cd'), 'LineOnLine', 'two lines on one line');
  assert.equal(said('midpoint', 'ab', 'm'), 'Midpoint');
  assert.equal(said('midpoint', 'm', 'e'), undefined);
  assert.equal(said('parallel', 'k', 'q'), undefined);
  const line = (n: string) => ent(n) as Line;
  assert.equal(dimensionBetweenLines(line('ab'), line('cd')), 'gap');
  assert.equal(dimensionBetweenLines(line('ab'), line('ae')), 'angle');
});

test('an axis is picked with the select tool where the box draws it, and Delete takes it out', () => {
  const view = docView(`${DATUMS}t := axis hint(dir: (0, 1, 0))\n`
                       + 'fix(dir == (0, 1, 0), origin == (20, 0, 20)) t\n');
  view.orbit = { az: 0.6, el: 0.5 };
  const on = seenAt(view, [20, 25, 20]);
  drag(view, on, on);
  const t = view.doc.entity('t');
  assert.ok(t instanceof Axis);
  assert.deepEqual(view.selected, [t]);
  view.deleteSelected();
  assert.ok(!view.source.includes('t :='), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
});


test('a plane is picked by its pane\'s frame and dragged where the eye sees it, carried and not '
     + 'turned', () => {
  const view = docView(DATUMS);
  view.selected = [];
  assert.ok(view.addDatum('plane'));
  view.selected = [];
  view.orbit = { az: 0.6, el: 0.5 };
  const plane = (): Plane => view.doc.entity('v0') as Plane;
  const pane = overview3(view.sketch, 0, 'datums')
    .find((i) => i.part === 'face' && i.kind === 'plane' && i.index === plane().index)!;
  const on = seenAt(view, pane.pts[2]);
  // a press inside the pane does not pick its plane: only the frame does
  const off = [0, 1, 2].map((k) => (4 * pane.pts[0][k] + pane.pts[1][k] + pane.pts[2][k]) / 6);
  const inside = seenAt(view, off as [number, number, number]);
  drag(view, inside, inside);
  assert.ok(!view.selected.includes(plane()), 'the inside of a pane picked its plane');
  // a press on its frame picks it; a drag carries it where the eye sees the pointer
  drag(view, on, on);
  assert.deepEqual(view.selected, [plane()]);
  const before = view.source;
  const { u, v, o } = plane().frame3;
  const from = view.seen(plane().origin);
  drag(view, on, [on[0] + 40, on[1] + 25]);
  assert.equal(PlanDrag.live, 0);
  assert.notEqual(view.source, before, 'the drag is written back as the plane\'s seeds');
  const now = plane().frame3;
  const to = view.seen(plane().origin);
  assert.ok(Math.hypot(to[0] - from[0] - 40, to[1] - from[1] - 25) < 1e-6, `seen at ${to}`);
  const { toward } = eyeFrame(view.orbit.az, view.orbit.el);
  const depth = toward.reduce((d, t, k) => d + t * (now.o[k] - o[k]), 0);
  assert.ok(Math.abs(depth) < 1e-6, `moved ${depth} along the line of sight`);
  for (const [a, b] of [[u, now.u], [v, now.v]]) {
    assert.ok(a.every((x, k) => Math.abs(x - b[k]) < 1e-9), `turned: ${a} to ${b}`);
  }
  assert.deepEqual(view.selected, [plane()], 'still selected, by name');
});

test('a shift-drag on a free plane\'s frame turns it in space about its origin, written back',
     () => {
  const view = docView(DATUMS);
  view.selected = [];
  assert.ok(view.addDatum('plane'));
  view.selected = [];
  view.orbit = { az: 0.6, el: 0.5 };
  const plane = (): Plane => view.doc.entity('v0') as Plane;
  const pane = overview3(view.sketch, 0, 'datums')
    .find((i) => i.part === 'face' && i.kind === 'plane' && i.index === plane().index)!;
  const on = seenAt(view, pane.pts[2]);
  const before = view.source;
  const { u, v, o } = plane().frame3;
  const cv = canvasOf(view);
  cv.fire('pointerdown', pointer(...on, { shiftKey: true }));
  for (let k = 1; k <= 6; k++) cv.fire('pointermove', pointer(on[0] + 10 * k, on[1], { shiftKey: true }));
  cv.fire('pointerup', pointer(on[0] + 60, on[1], { shiftKey: true }));
  assert.deepEqual(view.selected, [plane()], 'the plane turned is the selection');
  assert.notEqual(view.source, before, 'the turn is written back as the plane\'s seeds');
  const now = plane().frame3;
  assert.ok(o.every((x, k) => Math.abs(x - now.o[k]) < 1e-6), `moved: ${o} to ${now.o}`);
  // sixty pixels to the right: about the eye's up, by what an orbit that far turns
  const { up } = eyeFrame(view.orbit.az, view.orbit.el);
  const t = 60 * 0.008;
  const turned = (a: number[]): number[] => {
    const kxa = [up[1] * a[2] - up[2] * a[1], up[2] * a[0] - up[0] * a[2], up[0] * a[1] - up[1] * a[0]];
    const ka = up[0] * a[0] + up[1] * a[1] + up[2] * a[2];
    return a.map((x, k) => x * Math.cos(t) + kxa[k] * Math.sin(t) + up[k] * ka * (1 - Math.cos(t)));
  };
  for (const [a, b] of [[u, now.u], [v, now.v]]) {
    const want = turned(a);
    assert.ok(want.every((x, k) => Math.abs(x - b[k]) < 1e-6), `${b}, not ${want}`);
  }
  // and the text reads back to the attitude it was left at
  const back = Document.read(view.source);
  const again = (back.entity('v0') as Plane).frame3;
  assert.ok(now.u.every((x, k) => Math.abs(x - again.u[k]) < 1e-6), `${again.u}`);
});

test('a shift-drag on the frame of a plane held at its origin still turns it there', () => {
  const view = docView(`use std
use std.solids
v0 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1))) hint(origin: (0, -10, 0))
fix(origin == (0, -10, 0)) v0
`);
  view.orbit = { az: 0.6, el: 0.5 };
  const plane = (): Plane => view.doc.entity('v0') as Plane;
  const pane = overview3(view.sketch, 0, 'datums')
    .find((i) => i.part === 'face' && i.kind === 'plane' && i.index === plane().index)!;
  const on = seenAt(view, pane.pts[2]);
  const { u, o } = plane().frame3;
  const cv = canvasOf(view);
  cv.fire('pointerdown', pointer(...on, { shiftKey: true }));
  for (let k = 1; k <= 4; k++) cv.fire('pointermove', pointer(on[0], on[1] + 10 * k, { shiftKey: true }));
  cv.fire('pointerup', pointer(on[0], on[1] + 40, { shiftKey: true }));
  assert.deepEqual(view.selected, [plane()]);
  const now = plane().frame3;
  assert.ok(o.every((x, k) => Math.abs(x - now.o[k]) < 1e-9), `moved: ${now.o}`);
  assert.ok(u.some((x, k) => Math.abs(x - now.u[k]) > 1e-3), `not turned: ${now.u}`);
});

test('a shift-drag on a figure turns it in its plane about its middle; a shift-click toggles it',
     () => {
  const view = docView(`use std
use std.solids
in std.front {
a := point hint((0, 0))
b := point hint((20, 0))
l := line(a, b)
c := point hint((0, 30))
}
`);
  const [a, b, l, c] = ['a', 'b', 'l', 'c'].map((n) => view.doc.entity(n)!);
  const cv = canvasOf(view);
  const at = (x: number, z: number): [number, number] => seenAt(view, [x, 0, z]);
  // a shift-click toggles, and a press that strays less than a few pixels is still a click
  cv.fire('pointerdown', pointer(...at(0, 30), { shiftKey: true }));
  cv.fire('pointerup', pointer(...at(0, 30), { shiftKey: true }));
  assert.deepEqual(view.selected, [c]);
  const p = at(5, 0);
  cv.fire('pointerdown', pointer(...p, { shiftKey: true }));
  cv.fire('pointermove', pointer(p[0] + 1, p[1], { shiftKey: true }));
  cv.fire('pointerup', pointer(p[0] + 1, p[1], { shiftKey: true }));
  assert.deepEqual(view.selected, [c, l]);
  const before = view.source;
  // a shift-drag on the line, not in the selection with it, turns it alone: the pointer swept a
  // quarter clockwise round its middle, (10, 0)
  view.selected = [];
  cv.fire('pointerdown', pointer(...p, { shiftKey: true }));
  for (let k = 1; k <= 12; k++) {
    const s = Math.PI * (1 - k / 24);
    cv.fire('pointermove', pointer(...at(10 + 5 * Math.cos(s), 5 * Math.sin(s)), { shiftKey: true }));
  }
  cv.fire('pointerup', pointer(...at(10, 5), { shiftKey: true }));
  assert.deepEqual(view.selected, [l]);
  const [pa, pb] = [a, b].map((e) => (e as Point).xy);
  assert.ok(Math.hypot(pa[0] - 10, pa[1] - 10) < 1e-6, `a at ${pa}`);
  assert.ok(Math.hypot(pb[0] - 10, pb[1] + 10) < 1e-6, `b at ${pb}`);
  assert.deepEqual((c as Point).xy, [0, 30], 'what was not turned stays');
  assert.notEqual(view.source, before, 'the turn is written back');
});

/* -- extrude (#162 F2) ------------------------------------------------------------------- */

/** On the front: a 60 × 40 rectangle `ab…da` swept 5 behind as `block`, a circle `hole` inside it
 *  and a 10 × 10 square `pq…sp` beside it. */
const EXTRUDING = `use std
use std.solids
in std.front {
a := point
b := point
c := point
d := point
ab := line(a, b)
bc := line(b, c)
cd := line(c, d)
da := line(d, a)
o := point
hole := circle(center: o)
p := point
q := point
r := point
s := point
pq := line(p, q)
qr := line(q, r)
rs := line(r, s)
sp := line(s, p)
fix((0, 0)) a
fix((60, 0)) b
fix((60, 40)) c
fix((0, 40)) d
fix((30, 20)) o
fix(r == 5) hole
fix((80, 0)) p
fix((90, 0)) q
fix((90, 10)) r
fix((80, 10)) s
}
`;

function extruding(body = ''): SketchView {
  const view = docView(EXTRUDING + body);
  view.setTool('extrude');
  return view;
}

test('the Extrude tool washes the region under the pointer, and a click drops a solid', () => {
  const view = extruding();
  const cv = canvasOf(view);
  cv.fire('pointermove', pointer(...view.w2s(85, 5)));
  const r = view.hoverRegion;
  assert.ok(r && !('refused' in r), JSON.stringify(r));
  assert.deepEqual([...r.outer].sort(), ['pq', 'qr', 'rs', 'sp']);
  cv.fire('pointermove', pointer(...view.w2s(85, 50)));
  assert.equal(view.hoverRegion, null, 'outside every loop');
  const before = view.source;
  click(view, 85, 5);
  assert.ok(view.source.includes('f0 := face(pq, qr, rs, sp)\nb0 := solid(std.solids.Prism(f0, from: -'),
            view.source);
  assert.deepEqual(view.selectedSolids.map((s) => s.name), ['b0']);
  assert.deepEqual(view.liveExtent && { ...view.liveExtent, d: 0 },
                   { kind: 'extrusion', solid: 'b0', way: 'behind', d: 0 });
  assert.equal(view.tool, 'extrude', 'the tool stays down for the next');
  // Escape: done sizing, the tool still down; again, the tool goes
  view.cancelTool();
  assert.equal(view.liveExtent, null);
  assert.equal(view.tool, 'extrude');
  view.cancelTool();
  assert.equal(view.tool, 'select');
  view.undo();
  assert.equal(view.source, before, 'the click is one undo step');
});

test('a thickness typed or dragged rewrites the solid in place, in the click\'s undo step', () => {
  const view = extruding();
  const before = view.source;
  click(view, 85, 5);
  assert.equal(view.commitExtent('12'), null);
  assert.ok(view.source.includes('b0 := solid(std.solids.Prism(f0, from: -12, to: 0))'), view.source);
  // dragged from three quarters: in front of the face (the front's −y), then both ways with ⇧
  view.orbit = { az: 0.6, el: 0.5 };
  const arrow = view.extentArrow();
  assert.ok(arrow?.tip, 'the arrow is seen from three quarters');
  const cv = canvasOf(view);
  const to = seenAt(view, [85, -15, 5]);
  cv.fire('pointerdown', pointer(...arrow.tip));
  cv.fire('pointermove', pointer(...to));
  assert.ok(view.source.includes('b0 := solid(std.solids.Prism(f0, from: -12, to: 0))'),
            'nothing is written while it is dragged');
  cv.fire('pointerup', pointer(...to));
  assert.ok(view.source.includes('b0 := solid(std.solids.Prism(f0, from: 0, to: 15))'), view.source);
  const tip = view.extentArrow()!.tip!;
  cv.fire('pointerdown', pointer(...tip, { shiftKey: true }));
  cv.fire('pointermove', pointer(...to, { shiftKey: true }));
  cv.fire('pointerup', pointer(...to, { shiftKey: true }));
  assert.ok(view.source.includes('b0 := solid(std.solids.Prism(f0, from: -15, to: 15))'), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  view.undo();
  assert.equal(view.source, before, 'the sizing joined the extrusion\'s own undo step');
});

/** A double-click where the eye sees a point of space, as the browser sends one: two clicks, then
 *  the double-click. */
function doubleClickAt(view: SketchView, p: [number, number, number]): void {
  const at = pointer(...seenAt(view, p));
  const cv = canvasOf(view);
  for (let k = 0; k < 2; k++) {
    cv.fire('pointerdown', at);
    cv.fire('pointerup', at);
  }
  cv.fire('dblclick', at);
}

test('a double-click on a solid opens its size again, written as a step of its own', () => {
  const view = docView(EXTRUDING
    + 'block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -5 - 3, to: 0))\n');
  view.orbit = { az: 0.6, el: 0.5 };
  const before = view.source;
  // a prism's front, at its face in the front plane
  doubleClickAt(view, [10, 0, 30]);
  assert.deepEqual(view.liveExtent, { kind: 'extrusion', solid: 'block', way: 'behind', d: 8 });
  // left at the size it had, its text stands
  assert.equal(view.commitExtent('8'), null);
  assert.equal(view.source, before);
  assert.equal(view.commitExtent('12'), null);
  const sized = 'block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -12, to: 0))';
  assert.ok(view.source.includes(sized), view.source);
  assert.equal(view.commitExtent('14'), null);
  assert.ok(view.source.includes('from: -14, to: 0'), view.source);
  // a press on nothing is done with it, and the sizing is one undo step
  click(view, 300, 300);
  assert.equal(view.liveExtent, null);
  view.undo();
  assert.equal(view.source, before);
});

test('a double-click on a body opens the operand its face is of, and says what has no size', () => {
  const said: string[] = [];
  const view = docView(EXTRUDING + 'use std.solids (union)\n'
    + 'block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -5, to: 0))\n'
    + 'boss := solid(std.solids.Prism(face(pq, qr, rs, sp), from: -9, to: 0))\n'
    + 'body := solid(block)\nboss union body\n');
  view.onStatus = (m) => said.push(m);
  view.orbit = { az: 0.6, el: 0.5 };
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  doubleClickAt(view, [85, 0, 5]);
  assert.deepEqual(view.liveExtent, { kind: 'extrusion', solid: 'boss', way: 'behind', d: 9 });
  view.endExtent();
  // a prism through everything has no size
  const through = docView(EXTRUDING + 'use std.solids (cut)\n'
    + 'block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -5, to: 0))\n'
    + 'bore := solid(std.solids.Through(face(pq, qr, rs, sp)))\nbore cut block\n');
  through.onStatus = (m) => said.push(m);
  through.sizeAgain({
    name: 'bore', index: through.doc.solids().find((s) => s.name === 'bore')!.index, face: 'bore.pq',
  });
  assert.equal(through.liveExtent, null);
  assert.ok(said.some((m) => /change it where it is written/.test(m)), said.join('\n'));
});

test('a double-click on a turn that starts off its face opens the end it is nearer', () => {
  const view = docView(`use std
use std.solids
in std.front {
  o := point hint((0, 0))
  e := point hint((10, 0))
  g := point hint((10, 30))
  h := point hint((0, 30))
  base := line(o, e)
  side := line(e, g)
  top := line(g, h)
  up := line(h, o)
}
drum := solid(std.solids.Revolution(face(base, side, top, up), about: up, from: 5deg * 2, to: 60deg))
`);
  view.orbit = { az: 0.6, el: 0.5 };
  const before = view.source;
  const drum = view.doc.solids()[0].index;
  // `up` runs down, so the middle (5, 0, 15) turned φ about it is at (5 cos φ, −5 sin φ, 15)
  const turned = (deg: number, r = 5): [number, number, number] => {
    const a = deg * Math.PI / 180;
    return [r * Math.cos(a), -r * Math.sin(a), 15];
  };
  const live = (): { kind: string; end: string; d: number } => {
    const l = view.liveExtent;
    assert.ok(l && l.kind === 'turn-end', JSON.stringify(l));
    return { ...l, d: Math.round(l.d * 1e9) / 1e9 };
  };
  doubleClickAt(view, turned(55, 10));
  assert.deepEqual([live().end, live().d], ['to', 60]);
  const arrow = view.extentArrow();
  assert.ok(arrow?.tip && arrow.arc && arrow.arc.length > 2, 'the handle is seen from here');
  // left where it was, its text stands
  assert.equal(view.commitExtent('60'), null);
  assert.equal(view.source, before);
  // dragged, that end turns and the other keeps its text; never past the other end
  const drag = (deg: number): void => view.sizeExtent(...seenAt(view, turned(deg)));
  drag(90);
  assert.equal(live().d, 90);
  drag(5);
  assert.equal(live().d, 90);
  assert.equal(view.source, before, 'nothing is written while it is dragged');
  assert.equal(view.commitExtent(), null);
  assert.ok(view.source.includes('from: 5deg * 2, to: 90)'), view.source);
  assert.equal(view.commitExtent('30deg * 4'), null);
  assert.ok(view.source.includes('from: 5deg * 2, to: 30deg * 4)'), view.source);
  assert.equal(live().d, 120);
  // an end past the other is refused in the core's words, and what stands stands
  assert.match(view.commitExtent('-20') ?? '', /the lesser roll/);
  assert.ok(view.source.includes('to: 30deg * 4)'), view.source);
  view.endExtent();
  view.undo();
  assert.equal(view.source, before);
  // from the other side, the other end; put at its face, the turn is one number from there
  view.sizeAgain({ name: 'drum', index: drum, face: 'drum.side', at: turned(15, 10) });
  assert.deepEqual([live().end, live().d], ['from', 10]);
  assert.equal(view.commitExtent('0'), null);
  assert.ok(view.source.includes('from: 0, to: 60deg)'), view.source);
  assert.equal(view.liveExtent?.kind, 'turn');
});

test('a double-click on an extrusion of uneven ends opens the end it is nearer', () => {
  const view = docView(EXTRUDING
    + 'block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -5 - 3, to: 2))\n');
  view.orbit = { az: 0.6 - Math.PI / 2, el: 0.3 };
  const before = view.source;
  // the front's normal is −y: the near cap, `to`, is at y = −2
  doubleClickAt(view, [10, -2, 30]);
  assert.deepEqual(view.liveExtent, { kind: 'end', solid: 'block', end: 'to', d: 2 });
  // left where it was, its text stands
  assert.equal(view.commitExtent('2'), null);
  assert.equal(view.source, before);
  // dragged, that end moves and the other keeps its text; never onto the other end or past it
  const drag = (y: number): void => view.sizeExtent(...seenAt(view, [30, y, 20]));
  drag(-6);
  assert.deepEqual(view.liveExtent, { kind: 'end', solid: 'block', end: 'to', d: 6 });
  drag(20);
  assert.equal((view.liveExtent as { d: number }).d, 6);
  assert.equal(view.commitExtent(), null);
  assert.ok(view.source.includes('from: -5 - 3, to: 6)'), view.source);
  assert.equal(view.commitExtent('3 * 3'), null);
  assert.ok(view.source.includes('from: -5 - 3, to: 3 * 3)'), view.source);
  assert.equal((view.liveExtent as { d: number }).d, 9);
  // an end past the other is refused in the core's words, and what stands stands
  assert.match(view.commitExtent('-20') ?? '', /the lesser ordinate/);
  assert.ok(view.source.includes('to: 3 * 3)'), view.source);
  view.endExtent();
  view.undo();
  assert.equal(view.source, before);
  // and from the other cap, the other end
  const block = view.doc.solids()[0].index;
  view.sizeAgain({ name: 'block', index: block, face: 'block.far', at: [30, 8, 20] });
  assert.deepEqual(view.liveExtent, { kind: 'end', solid: 'block', end: 'from', d: -8 });
});

test('a solid deleted takes the body word it is named by', () => {
  const view = docView(EXTRUDING + 'use std.solids (union)\n'
    + 'block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -5, to: 0))\n'
    + 'boss := solid(std.solids.Prism(face(pq, qr, rs, sp), from: -9, to: 0))\n'
    + 'boss union block\n');
  const before = view.source;
  view.pickSolid({
    name: 'boss', index: view.doc.solids().find((s) => s.name === 'boss')!.index, face: '',
  });
  view.deleteSelected();
  assert.ok(!/boss/.test(view.source), view.source);
  assert.ok(view.source.includes('block := solid('), view.source);
  view.undo();
  assert.equal(view.source, before);
});

test('with a body selected an extrusion joins it, cuts it with ⌥, and cuts through with ⌥⇧', () => {
  const view = extruding('block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -5, to: 0))\n');
  const block = (): SolidPick => ({
    name: 'block', index: view.doc.solids().find((s) => s.name === 'block')!.index, face: '',
  });
  view.pickSolid(block());
  click(view, 85, 5);
  assert.ok(view.source.includes('b0 union block'), view.source);
  view.pickSolid(block());
  clickWith(view, 30, 20, { altKey: true });
  assert.ok(view.source.includes('b1 := solid(std.solids.Prism(f1, from: -'), view.source);
  assert.ok(view.source.includes('b1 cut block'), view.source);
  view.pickSolid(block());
  clickWith(view, 30, 20, { altKey: true, shiftKey: true });
  assert.ok(view.source.includes('b2 := solid(std.solids.Through(f2))\nb2 cut block'), view.source);
  assert.equal(view.liveExtent, null, 'a cut through all has no depth to size');
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  // a cut with nothing selected says what it wants
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  view.selected = [];
  clickWith(view, 85, 5, { altKey: true });
  assert.ok(said.some((m) => /select the body/.test(m)), said.join('\n'));
});

/* -- revolve (#162 F3) ------------------------------------------------------------------- */

/** On the front: a 4 × 4 square `ab…da` from (10, 2) to (14, 6), and a line `ax` up x = 20. */
const REVOLVING = `use std
use std.solids
in std.front {
a := point
b := point
c := point
d := point
ab := line(a, b)
bc := line(b, c)
cd := line(c, d)
da := line(d, a)
q0 := point
q1 := point
ax := line(q0, q1)
fix((10, 2)) a
fix((14, 2)) b
fix((14, 6)) c
fix((10, 6)) d
fix((20, 0)) q0
fix((20, 10)) q1
}
`;

function revolving(body = ''): SketchView {
  const view = docView(REVOLVING + body);
  view.setTool('revolve');
  return view;
}

test('the Revolve tool takes a region, then the line to turn it about, as one undo step', () => {
  const view = revolving();
  const cv = canvasOf(view);
  cv.fire('pointermove', pointer(...view.w2s(12, 4)));
  const r = view.hoverRegion;
  assert.ok(r && !('refused' in r), JSON.stringify(r));
  assert.deepEqual([...r.outer].sort(), ['ab', 'bc', 'cd', 'da']);
  const before = view.source;
  click(view, 12, 4);
  assert.equal(view.source, before, 'a region alone writes nothing');
  assert.ok(view.pendingRevolve);
  // the region chosen stays, washed, and the line a click would turn it about is lit
  cv.fire('pointermove', pointer(...view.w2s(20, 5)));
  assert.deepEqual(view.pendingRevolve?.outer, r.outer, 'the region chosen stays');
  assert.deepEqual(view.highlight.map((e) => view.doc.nameOf(e)), ['ax']);
  // a click on nothing to turn about says what it wants, and waits
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  click(view, 30, 30);
  assert.ok(said.some((m) => /line .* or an axis/.test(m)), said.join('\n'));
  assert.equal(view.source, before);
  click(view, 20, 5);
  assert.ok(view.source.endsWith('f0 := face(ab, bc, cd, da)\nb0 := solid(std.solids.Revolution(f0, about: ax))\n'),
            view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  assert.deepEqual(view.selectedSolids.map((s) => s.name), ['b0']);
  assert.deepEqual(view.liveExtent, { kind: 'turn', solid: 'b0', d: 360 });
  assert.equal(view.pendingRevolve, null);
  assert.equal(view.tool, 'revolve', 'the tool stays down for the next');
  view.cancelTool();
  assert.equal(view.liveExtent, null);
  view.undo();
  assert.equal(view.source, before, 'the two clicks are one undo step');
  // Escape with a region chosen lets it go, the tool still down
  click(view, 12, 4);
  view.cancelTool();
  assert.equal(view.pendingRevolve, null);
  assert.equal(view.tool, 'revolve');
});

test('about an axis already selected a click revolves at once, and its turn is typed or dragged',
     () => {
  const view = revolving();
  const z = view.doc.entity('std.z');
  assert.ok(z instanceof Axis);
  view.selected = [z];
  const before = view.source;
  click(view, 12, 4);
  assert.ok(view.source.endsWith('b0 := solid(std.solids.Revolution(f0, about: std.z))\n'), view.source);
  assert.equal(view.commitExtent('90'), null);
  assert.ok(view.source.includes('b0 := solid(std.solids.Revolution(f0, about: std.z, to: 90))'), view.source);
  // dragged from three quarters: the square's middle (12, 0, 4) turns about z toward +y, so a
  // half turn is over at (−12, 0, 4)
  view.orbit = { az: 0.6, el: 0.5 };
  const arrow = view.extentArrow();
  assert.ok(arrow?.tip && arrow.arc && arrow.arc.length > 2, 'the handle is seen from here');
  const cv = canvasOf(view);
  const to = seenAt(view, [-12, 0, 4]);
  cv.fire('pointerdown', pointer(...arrow.tip));
  cv.fire('pointermove', pointer(...seenAt(view, [-8.5, 8.5, 4])));
  cv.fire('pointermove', pointer(...to));
  assert.ok(view.source.includes('b0 := solid(std.solids.Revolution(f0, about: std.z, to: 90))'),
            'nothing is written while it is dragged');
  cv.fire('pointerup', pointer(...to));
  assert.ok(view.source.includes('b0 := solid(std.solids.Revolution(f0, about: std.z, to: 180))'), view.source);
  // a minus typed turns it the other way, and a whole turn is written as none
  assert.equal(view.commitExtent('-45'), null);
  assert.ok(view.source.includes('b0 := solid(std.solids.Revolution(f0, about: std.z, from: -45, to: 0deg))'),
            view.source);
  assert.deepEqual(view.liveExtent, { kind: 'turn', solid: 'b0', d: -45 });
  assert.equal(view.commitExtent('360'), null);
  assert.ok(view.source.endsWith('b0 := solid(std.solids.Revolution(f0, about: std.z))\n'), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  view.undo();
  assert.equal(view.source, before, 'the sizing joined the revolution\'s own undo step');
});

test('with a body selected a revolution joins it, or cuts it with ⌥', () => {
  const view = revolving('block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -5, to: 0))\n');
  const block = (): SolidPick => ({
    name: 'block', index: view.doc.solids().find((s) => s.name === 'block')!.index, face: '',
  });
  view.pickSolid(block());
  click(view, 12, 4);
  click(view, 20, 5);
  assert.ok(view.source.endsWith('b0 := solid(std.solids.Revolution(f0, about: ax))\nb0 union block\n'), view.source);
  view.pickSolid(block());
  clickWith(view, 12, 4, { altKey: true });
  clickWith(view, 20, 5, { altKey: true });
  assert.ok(view.source.endsWith('b1 := solid(std.solids.Revolution(f1, about: ax))\nb1 cut block\n'), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
});

/* -- union, cut, intersect (#162 F4) ------------------------------------------------------ */

/** EXTRUDING's rectangle as `block`, 5 behind the front; a peg through it on its circle, standing
 *  10 out either side; and its square, beside it, as `side`.  Seen square on to the front. */
function combining(more = ''): SketchView {
  const view = docView(`${EXTRUDING}block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -5, to: 0))\n`
                       + 'peg := solid(std.solids.Prism(face(hole), from: -10, to: 10))\n'
                       + `side := solid(std.solids.Prism(face(pq, qr, rs, sp), from: -5, to: 0))\n${more}`);
  view.orbit = { az: -Math.PI / 2, el: 0 };
  return view;
}

test('a Boolean tool takes the body to change, then its tools, and writes them as one step', () => {
  const view = combining();
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  view.setTool('cut');
  assert.ok(said.some((m) => /click the body to cut/.test(m)), said.join('\n'));
  const before = view.source;
  const names = () => view.selectedSolids.map((s) => s.name);
  const pending = () => view.combining;
  clickSeen(view, [10, 0, 10]);
  assert.deepEqual(names(), ['block'], 'the first body clicked is the target');
  assert.equal(pending(), null, 'nothing to preview without a tool');
  clickSeen(view, [30, 0, 20]);
  clickSeen(view, [85, 0, 5]);
  assert.deepEqual(names(), ['block', 'peg', 'side']);
  const c = pending();
  assert.deepEqual(c && [c.target.name, c.word, c.tools.map((t) => t.name)],
                   ['block', 'cut', ['peg', 'side']], 'the preview is of what would be written');
  clickSeen(view, [85, 0, 5]);
  assert.deepEqual(names(), ['block', 'peg'], 'a tool clicked again is let go');
  assert.equal(view.source, before, 'nothing is written while bodies are picked');
  // a click back on the target writes the Boolean, and leaves it selected for the next
  clickSeen(view, [10, 0, 10]);
  assert.ok(view.source.endsWith('peg cut block\n'), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  assert.deepEqual(names(), ['block']);
  assert.equal(view.tool, 'cut', 'the tool stays down for the next');
  view.undo();
  assert.equal(view.source, before, 'the Boolean is one undo step');
  // Escape lets the tools go, then the target, then puts the tool down
  view.pickSolid(view.solidAt(...seenAt(view, [10, 0, 10]))!);
  clickSeen(view, [30, 0, 20]);
  view.cancelTool();
  assert.deepEqual(names(), ['block']);
  view.cancelTool();
  assert.deepEqual(names(), []);
  assert.equal(view.tool, 'cut');
  view.cancelTool();
  assert.equal(view.tool, 'select');
});

test('a Boolean starts from the bodies selected, and Enter writes it; Intersect is `common`', () => {
  const view = combining();
  view.pickSolid(view.solidAt(...seenAt(view, [10, 0, 10]))!);
  view.pickSolid(view.solidAt(...seenAt(view, [30, 0, 20]))!, true);
  view.pickSolid(view.solidAt(...seenAt(view, [85, 0, 5]))!, true);
  view.setTool('union');
  assert.deepEqual(view.combining?.tools.map((t) => t.name), ['peg', 'side']);
  view.finishCurve();                       // Enter
  assert.ok(view.source.endsWith('peg union block\nside union block\n'), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  view.undo();
  view.setTool('common');
  clickSeen(view, [10, 0, 10]);
  clickSeen(view, [30, 0, 20]);
  view.finishCurve();
  assert.ok(view.source.endsWith('peg common block\n'), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
});

test('a Boolean the language refuses is refused at the gesture, in its words', () => {
  // `shell` is made of `block`: cutting it from `block` would make `block` of itself (E041)
  const view = combining('shell := solid(block)\n');
  const at = (name: string): SolidPick => ({
    name, index: view.doc.solids().find((s) => s.name === name)!.index, face: '',
  });
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  view.pickSolid(at('block'));
  view.pickSolid(at('shell'), true);
  view.setTool('cut');
  const before = view.source;
  view.finishCurve();
  assert.equal(view.source, before);
  assert.ok(said.some((m) => /made of itself/.test(m)), said.join('\n'));
});

/** Where an edge's first stretch is middled, in space. */
function middle(e: SolidEdge): [number, number, number] {
  const s = e.segs[0];
  return [(s[0] + s[3]) / 2, (s[1] + s[4]) / 2, (s[2] + s[5]) / 2];
}

test('the Fillet tool picks edges a click at a time, and Enter writes them as std\'s round', () => {
  const view = docView(BLOCK);
  view.orbit = { az: 0.6, el: 0.5 };
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  const asked: (string | null)[] = [];
  view.onRound = (r, _at, size) => asked.push(r ? size : null);
  view.setTool('fillet');
  assert.ok(said.some((m) => /click edges of a solid to round them/.test(m)), said.join('\n'));
  const block = view.doc.solids().find((s) => s.name === 'block')!;
  const edges = solidEdges(view.sketch, block.index);
  const size = roundSize(view.sketch, block.index);
  assert.equal(edges.length, 12, 'a box\'s twelve edges, each named by its two faces');
  // the edges the eye sees: a click at the middle of one picks it
  const { az, el } = view.orbit;
  const seen = edges.filter((e) => {
    const hit = pickEdgeSeen(view.sketch, az, el, ...view.eye(...seenAt(view, middle(e))),
                             view.world(view.pickPx));
    return hit?.faces.join() === e.faces.join();
  });
  assert.ok(seen.length >= 3 && seen.length < 12, `${seen.length} seen`);
  const [e1, e2] = seen;
  const before = view.source;
  clickSeen(view, middle(e1));
  clickSeen(view, middle(e2));
  assert.deepEqual(view.rounding?.edges, [e1.faces, e2.faces]);
  assert.equal(asked.at(-1), io.fmt(size!, 6), 'the size offered is the core\'s');
  // a second click on an edge lets it go, and a third picks it again
  clickSeen(view, middle(e2));
  assert.deepEqual(view.rounding?.edges, [e1.faces]);
  clickSeen(view, middle(e2));
  assert.equal(view.source, before, 'nothing is written while edges are picked');
  view.finishCurve();                       // Enter, at the size offered
  const face = (f: string) => `block.${f.split('.')[1]}`;
  const statement = (e: SolidEdge) =>
    `${face(e.faces[0])} round(r: ${io.fmt(size!, 6)}) ${face(e.faces[1])}`;
  assert.ok(view.source.includes(`\n${statement(e1)}\n${statement(e2)}\n`), view.source);
  assert.ok(view.source.includes('use std\nuse std.solids\nuse std.rounds (round)\n'), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  assert.equal(view.rounding, null);
  assert.equal(asked.at(-1), null, 'the number\'s box is closed');
  assert.equal(view.tool, 'fillet', 'the tool stays down for the next');
  view.undo();
  assert.equal(view.source, before, 'the round is one undo step');
});

test('a section cuts the objects: the box caps them, a pick passes by what it took', () => {
  const view = docView(BLOCK);
  view.orbit = { az: 0.6, el: 0.5 };
  assert.equal(clipPlane(view.sketch), null, 'nothing is cut until asked');
  view.setSection({ plane: 'std.top', flip: false, offset: 0 });
  const frame = view.sectionFrame()!;
  const [lo, hi] = reachAlong(view.sketch, frame)!;
  assert.ok(hi - lo > 4.9 && hi - lo < 5.1, 'the block reaches its depth along the top plane');
  const mid = (lo + hi) / 2;
  const at = (z: number) => view.solidAt(...seenAt(view, [10, 5, z]))!;
  const whole = at(mid);
  assert.equal(partOf(whole), 'face', 'uncut where the plane passes it by, a face is picked');
  // through the middle, the half toward the plane's normal (up) taken away: looking down onto the
  // cut, the ray meets the face it leaves, and that is the block whole
  view.setSection({ plane: 'std.top', flip: false, offset: mid });
  view.box3d.sync(view);
  assert.equal(view.box3d.stats.capped, 1, 'the block is capped');
  assert.ok(clipPlane(view.sketch), 'the box clips by the core\'s plane');
  assert.equal(partOf(at(mid)), 'body', 'the cut face is the object\'s');
  // kept the other way, the upper half stands and its top is a face again
  view.setSection({ plane: 'std.top', flip: true, offset: mid });
  assert.equal(partOf(at(mid)), 'face');
  // an edit keeps the section by its plane's name; a load lets it go
  view.setProgram(view.source + '\n', false);
  assert.deepEqual(view.section, { plane: 'std.top', flip: true, offset: mid });
  assert.ok(clipPlane(view.sketch), 'set on the drawing just taken');
  view.load(BLOCK);
  assert.equal(view.section, null);
  assert.equal(clipPlane(view.sketch), null);
  view.box3d.sync(view);
  assert.equal(view.box3d.stats.capped, 0, 'no section, no caps');
  // toggled on, it cuts by the standard plane the eye faces: from above, the top
  view.orbit = { az: 0.6, el: 1.3 };
  view.toggleSection();
  const now = (v: SketchView) => v.section;
  assert.equal(now(view)?.plane, 'std.top');
  view.toggleSection();
  assert.equal(view.section, null);
});

test('the Chamfer tool takes a face for every edge of it, at the size typed; Esc lets go', () => {
  const view = docView(BLOCK);
  view.orbit = { az: 0.6, el: 0.5 };
  view.setTool('chamfer');
  const top = view.solidAt(...seenAt(view, [10, 5, 0]))!;
  assert.ok(top.face, 'a face under the pointer');
  clickSeen(view, [10, 5, 0]);
  assert.deepEqual(view.rounding?.faces, [top.face]);
  assert.deepEqual(view.rounding?.edges, []);
  // Escape lets what was picked go, the tool still down
  view.cancelTool();
  assert.equal(view.rounding, null);
  assert.equal(view.tool, 'chamfer');
  clickSeen(view, [10, 5, 0]);
  assert.equal(view.finishRound('1'), null);
  const chamfered = `\nblock.${top.face.split('.')[1]} chamfer(d: 1) block\n`;
  assert.ok(view.source.endsWith(chamfered), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  // a size the language refuses is refused in its words, and the picks stay
  clickSeen(view, [10, 5, 0]);
  const was = view.source;
  assert.ok(view.finishRound('2deg'));
  assert.equal(view.source, was);
  assert.ok(view.rounding);
});

/** The part of an object under the pointer, lit, or null for none or something drawn. */
function hoveredPick(view: SketchView): SolidPick | null {
  const h = view.hovered;
  return h?.kind === 'solid' ? h.pick : null;
}

/** The parts of objects selected — read afresh, past what an assertion narrowed. */
function picks(view: SketchView): readonly SolidPick[] {
  return view.selectedSolids;
}

/** The block's edges where the eye sees them from `view`'s orbit (`seen`), or where it does not
 *  (`hidden`), none of them under a line of the drawing: an edge a click picks as itself. */
function edgesOf(view: SketchView, seen: boolean): SolidEdge[] {
  const block = view.doc.solids().find((s) => s.name === 'block')!;
  const { az, el } = view.orbit;
  return solidEdges(view.sketch, block.index).filter((e) => {
    const at = seenAt(view, middle(e));
    const hit = pickEdgeSeen(view.sketch, az, el, ...view.eye(...at), view.world(view.pickPx));
    return (hit?.faces.join() === e.faces.join()) === seen && !view.pick(...at);
  });
}

test('the pointer lights what a click would take as it moves, and a click takes it', () => {
  const view = docView(BLOCK);
  view.orbit = { az: 0.6, el: 0.5 };
  const cv = canvasOf(view);
  const move = (at: [number, number]) => cv.fire('pointermove', pointer(...at, { buttons: 0 }));
  // over the top face: the face, not yet the body
  const top = seenAt(view, [10, 5, 0]);
  move(top);
  const face = hoveredPick(view)!;
  assert.ok(face?.face.startsWith('block.') && !face.edge, JSON.stringify(view.hovered));
  // over a line of the drawing: the line, lit in the highlight's ink
  const ab = view.doc.entity('ab')!;
  move(seenAt(view, [10, 0, 0]));
  assert.deepEqual(view.hovered, { kind: 'entity', ent: ab });
  assert.ok(view.lit.includes(ab));
  // over an edge of the block no line is drawn on: the edge, by the two faces meeting there
  const [e1, e2] = edgesOf(view, true);
  assert.ok(e1 && e2, 'edges the eye sees, off the drawing');
  move(seenAt(view, middle(e1)));
  assert.deepEqual(hoveredPick(view)?.edge, e1.faces);
  // nothing lit off everything, nor once the pointer has left
  move(seenAt(view, [10, 80, 0]));
  assert.equal(view.hovered, null);
  move(top);
  cv.fire('pointerleave', pointer(...top));
  assert.equal(view.hovered, null);
  // a click takes the edge, a shift-click adds the face beside it, again lets it go
  clickSeen(view, middle(e1));
  assert.deepEqual(view.selectedSolids.map((s) => [s.name, s.edge, s.face]),
                   [['block', e1.faces, '']]);
  cv.fire('pointerdown', pointer(...top, { shiftKey: true }));
  cv.fire('pointerup', pointer(...top, { shiftKey: true }));
  assert.deepEqual(view.selectedSolids.map((s) => s.face), ['', face.face]);
  cv.fire('pointerdown', pointer(...top, { shiftKey: true }));
  cv.fire('pointerup', pointer(...top, { shiftKey: true }));
  assert.equal(view.selectedSolids.length, 1);
  // an edge stands for its object where a statement is wanted: Delete takes the block, once
  cv.fire('pointerdown', pointer(...top, { shiftKey: true }));
  cv.fire('pointerup', pointer(...top, { shiftKey: true }));
  view.deleteSelected();
  assert.ok(!view.source.includes('block :='), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
});

test('edges selected are where the Fillet tool starts, and a body selected is every edge', () => {
  const view = docView(BLOCK);
  view.orbit = { az: 0.6, el: 0.5 };
  const asked: (string | null)[] = [];
  view.onRound = (r, _at, size) => asked.push(r ? size : null);
  const block = view.doc.solids().find((s) => s.name === 'block')!;
  const size = io.fmt(roundSize(view.sketch, block.index)!, 6);
  const [e1, e2] = edgesOf(view, true);
  clickSeen(view, middle(e1));
  const cv = canvasOf(view);
  cv.fire('pointerdown', pointer(...seenAt(view, middle(e2)), { shiftKey: true }));
  cv.fire('pointerup', pointer(...seenAt(view, middle(e2)), { shiftKey: true }));
  view.setTool('fillet');
  assert.deepEqual(view.rounding?.edges, [e1.faces, e2.faces]);
  assert.equal(asked.at(-1), size, 'the number is asked at once');
  view.finishCurve();                       // Enter
  const face = (f: string) => `block.${f.split('.')[1]}`;
  for (const e of [e1, e2]) {
    assert.ok(view.source.includes(`\n${face(e.faces[0])} round(r: ${size}) ${face(e.faces[1])}\n`),
              view.source);
  }
  assert.deepEqual(view.selectedSolids, [], 'what was rounded is let go');
  view.undo();
  // the body whole: the word over the body, every edge of it
  view.setTool('select');
  view.pickSolid({ name: 'block', index: block.index, face: '' });
  view.setTool('chamfer');
  assert.equal(view.rounding?.whole, true);
  assert.equal(view.finishRound('1'), null);
  assert.ok(view.source.endsWith('\nchamfer(d: 1) block\n'), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
});

test('a ⌘-click lists everything under the pointer, and the one chosen is taken as a click', () => {
  const view = docView(BLOCK);
  view.orbit = { az: 0.6, el: 0.5 };
  const lists: Hit[][] = [];
  view.onChoose = (hits) => lists.push(hits);
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  const cv = canvasOf(view);
  const choose = (at: [number, number], mods: Record<string, boolean> = { metaKey: true }) => {
    cv.fire('pointerdown', pointer(...at, mods));
    cv.fire('pointerup', pointer(...at, mods));
    return lists.at(-1)!;
  };
  // on the line the block's top edge was drawn by: the line over everything, then the edge, the
  // faces it bounds, and the block itself last
  const ab = view.doc.entity('ab')!;
  const hits = choose(seenAt(view, [10, 0, 0]));
  const named = hits.map((h) => hitName(view.doc, h));
  assert.deepEqual(hits[0], { kind: 'entity', ent: ab });
  assert.deepEqual(named[0], { kind: 'line', name: 'ab', hidden: false });
  assert.ok(named.some((n) => n.kind === 'edge' && !n.hidden), JSON.stringify(named));
  assert.ok(named.filter((n) => n.kind === 'face').length >= 1, JSON.stringify(named));
  assert.deepEqual(named.at(-1), { kind: 'body', name: 'block', hidden: false });
  assert.deepEqual(view.selected, [], 'nothing is taken until one is chosen');
  // the row pointed at is lit; the one chosen is taken, and with shift added
  const edge = hits.find((h) => h.kind === 'solid' && h.pick.edge)!;
  view.hoverHit(edge);
  assert.equal(view.hovered, edge);
  view.takeHit(edge);
  assert.equal(view.hovered, null);
  assert.equal(view.selectedSolids.length, 1);
  assert.ok(view.selectedSolids[0].edge);
  view.takeHit(hits.at(-1)!, true);
  assert.deepEqual(view.selectedSolids.map((s) => s.edge ? 'edge' : s.face || 'body'),
                   ['edge', 'body']);
  view.takeHit(hits[0]);
  assert.deepEqual(view.selected, [ab]);
  assert.deepEqual(view.selectedSolids, []);
  // an edge behind the material is listed too, said hidden, and can be chosen — Ctrl off a Mac
  const [hidden] = edgesOf(view, false);
  assert.ok(hidden, 'an edge the eye does not see');
  const behind = choose(seenAt(view, middle(hidden)), { ctrlKey: true });
  const back = behind.find((h) => h.kind === 'solid'
    && h.pick.edge?.join() === hidden.faces.join());
  assert.ok(back && hitName(view.doc, back).hidden,
            JSON.stringify(behind.map((h) => hitName(view.doc, h))));
  view.takeHit(back);
  assert.deepEqual(picks(view)[0].edge, hidden.faces);
  // with the Fillet tool down only the object's parts are listed, and the one chosen is picked
  view.setTool('fillet');
  const parts = choose(seenAt(view, [10, 0, 0]));
  assert.ok(parts.length && parts.every((h) => h.kind === 'solid'), JSON.stringify(parts));
  const top = parts.find((h) => h.kind === 'solid' && h.pick.face)!;
  view.takeHit(top);
  assert.ok(view.rounding?.faces.includes((top as { pick: SolidPick }).pick.face));
  // and a Boolean only bodies: one alone is taken at once, as a click on it — the target
  view.setTool('union');
  const n0 = lists.length;
  choose(seenAt(view, [10, 5, 0]));
  assert.equal(lists.length, n0, 'nothing to choose among');
  assert.deepEqual(picks(view).map((s) => [s.name, s.face, s.edge]), [['block', '', undefined]]);
  // on nothing, it says so
  view.setTool('select');
  const n = lists.length;
  choose(seenAt(view, [10, 80, 60]));
  assert.equal(lists.length, n);
  assert.match(said.at(-1)!, /nothing is under the pointer/);
});

test('in orbit mode a drag turns the workspace, whatever tool is down, and draws nothing', () => {
  const view = docView('use std\nuse std.solids\nin std.front {\na := point hint((0, 0))\n}\n');
  view.setTool('line');
  view.setOrbitMode(true);
  const before = { ...view.orbit };
  const points = view.sketch.points.length;
  drag(view, [200, 200], [260, 230]);
  assert.notDeepEqual(view.orbit, before, 'the view turned');
  assert.equal(view.sketch.points.length, points, 'the line tool drew nothing');
  assert.equal(view.tool, 'line', 'the tool is still down for when orbit mode is put down');
  view.setOrbitMode(false);
  click(view, 10, 10);
  assert.equal(view.sketch.points.length, points + 1, 'out of orbit mode the tool draws again');
});

test('a plane set off another is sized by its arrow, written once, in the plane\'s undo step',
     () => {
  const view = docView(DATUMS);
  view.selected = [view.doc.entity('std.top')!];
  assert.ok(view.addDatum('plane'));
  assert.ok(/v0 parallel std\.top\nstd\.top distance\([\d.]+\) v0\n/.test(view.source),
            view.source);
  assert.equal(view.liveExtent?.kind, 'offset');
  view.orbit = { az: 0.6, el: 0.5 };
  const tip = view.extentArrow()?.tip;
  assert.ok(tip, 'an arrow to take hold of');
  const programs: string[] = [];
  view.onProgram = () => programs.push(view.source);
  drag(view, tip, seenAt(view, [0, 0, 30]));
  assert.ok(view.source.includes('std.top distance(30) v0\n'), view.source);
  assert.equal(new Set(programs).size, 1, 'written once, at the release');
  assert.ok(Math.abs(planeNamed(view, 'v0').frame3.o[2] - 30) < 1e-9, 'set off to 30');
  // typed instead
  assert.equal(view.commitExtent('12'), null);
  assert.ok(view.source.includes('std.top distance(12) v0\n'), view.source);
  // a press elsewhere is done with it
  click(view, 200, 200);
  assert.equal(view.liveExtent, null);
  view.undo();
  assert.ok(!view.source.includes('v0'), `the plane and its sizing are one undo step\n${view.source}`);
});

/** A web built in along its root and loaded along its end, read in plane stress: its free corner
 *  `end_high` moves the drawing a scenario is read over. */
const LOADED_WEB = `unit mm
use std
use std.solids
alloy := material(E: 70GPa, nu: 0.33, rho: 2700kg / 1m^3, yield: 240MPa)
in std.front {
  root_low := point
  end_low := point
  end_high := point hint((160, 60))
  root_high := point
  fix((0mm, 0mm)) root_low
  fix((160mm, 0mm)) end_low
  fix((0mm, 60mm)) root_high
  low := line(root_low, end_low)
  end := line(end_low, end_high)
  top := line(end_high, root_high)
  root := line(root_high, root_low)
  plate := face(low, end, top, root)
}
down := axis
fix(dir == (0, 0, -1), origin == (0, 0, 0)) down
web := solid(std.solids.Prism(plate, from: -2.5mm, to: 2.5mm)) of alloy
scenario hung {
  plane stress web
  fixed web.root
  load web.end 2kN along: down
}
`;

test('a drag let go reads the scenario drawn again, where the drawing was let go', (t) => {
  // hidden while the drawing moves, the picture must not come back as it stood before the drag
  const view = new SketchView(fakeCanvas(), Document.read(LOADED_WEB));
  t.after(() => { view.doc.dispose(); });
  assert.ok(view.load(LOADED_WEB));
  view.chooseScenario('hung');
  const before = view.picture;
  assert.ok(before && before.bodies.length === 1, JSON.stringify(view.scenarioReading));
  const corner = view.sketch.points.find((p) => view.doc.nameOf(p) === 'end_high')!;
  const cv = canvasOf(view);
  const [sx, sy] = view.seen(corner);
  cv.fire('pointerdown', pointer(sx, sy, { pointerId: 1 }));
  assert.equal(PlanDrag.live, 1, 'a press on the free corner starts a drag');
  cv.fire('pointermove', pointer(sx + 40, sy - 30, { pointerId: 1 }));
  view.box3d.scenario.paint(view);
  assert.ok(!view.box3d.scenario.group.visible, 'the scenario is hidden while the drawing moves');
  cv.fire('pointerup', pointer(sx + 40, sy - 30, { pointerId: 1 }));
  assert.equal(PlanDrag.live, 0);
  const after = view.picture;
  assert.ok(after && after !== before, 'the drag let go left the picture of the pose before it');
  assert.equal(view.scenarioReading?.reading, false);
  const most = (b: Float32Array): number => b.reduce((m, x) => Math.max(m, Math.abs(x)), 0);
  assert.ok(Math.abs(most(after.bodies[0].rest) - most(before.bodies[0].rest)) > 1,
    'the picture is of the plate as it was let go');
});

test('choosing a scenario writes nothing, and draws its marks and how the drawing moves', () => {
  // the rounded bracket's shelf (#510): read on this thread with no worker, as the page reads it
  // in one — its answers to the footer with the drawing's mass claims, its marks at once, its
  // picture with them
  const src = examples.source('rounded_bracket');
  const view = new SketchView(fakeCanvas(), Document.read(src));
  assert.ok(view.load(src));
  const text = view.source;
  assert.deepEqual(view.scenarioNames().map((n) => n.name), ['shelf']);
  assert.equal(view.scenario, '');
  assert.equal(view.picture, null);
  assert.ok(view.scenarios.length === 1 && view.scenarios[0].answers.length === 2);
  assert.ok(view.measures.length === 2 && view.measures.every((m) => m.holds === true),
    JSON.stringify(view.measures));
  view.chooseScenario('shelf');
  assert.equal(view.source, text, 'choosing a scenario wrote to the document');
  assert.ok(view.scenarioMarks.length >= 4, JSON.stringify(view.scenarioMarks.map((m) => m.kind)));
  const p = view.picture!;
  assert.ok(p && p.bodies.length === 1 && p.bodies[0].kind === 'region', JSON.stringify(p?.words));
  assert.ok(p.bodies[0].rest instanceof Float32Array && p.largest > 0);
  assert.equal(view.scenarioFactor, p.scale);
  // the box ghosts the solid deformed, scales every glyph to the pixel, morphs by the factor
  const scene = view.box3d.scenario;
  scene.paint(view);
  assert.ok(scene.group.visible);
  assert.deepEqual([...scene.ghosted(view)], [p.bodies[0].solid]);
  view.scenarioScale = 3;
  scene.paint(view);
  const morphs: number[] = [];
  scene.group.traverse((o) => {
    const m = o as { morphTargetInfluences?: number[] };
    if (m.morphTargetInfluences) morphs.push(m.morphTargetInfluences[0]);
  });
  assert.ok(morphs.length >= 1 && morphs.every((s) => s === 3), JSON.stringify(morphs));
  // an edit keeps the scenario by its name; another document lets it go
  view.setProgram(view.source + '\n');
  assert.equal(view.scenario, 'shelf');
  assert.ok(view.picture);
  view.chooseScenario('');
  assert.equal(view.picture, null);
  assert.deepEqual(view.scenarioMarks, []);
  scene.paint(view);
  assert.ok(!scene.group.visible);
  view.chooseScenario('shelf');
  assert.ok(view.load('use std\nuse std.solids\n'));
  assert.equal(view.scenario, '');
  assert.deepEqual(view.scenarioNames(), []);
});

test('a scenario read in a worker arrives a level at a time, the last its reading', () => {
  // the shelf bracket (#510): a stub worker answers the job as the mesh worker does — each level
  // of `Document.scenarioLevels`, posted in turn — and the reading tells each: a coarser level's
  // answers still reading, with what it is, then the last, which is the reading made at once
  const src = examples.source('shelf_bracket');
  const doc = Document.read(src);
  assert.ok(solve(doc.sketch).success);
  const jobs: ScenarioJob[] = [];
  const stub: ReadWorker = { postMessage: (j) => jobs.push(j), onmessage: null, onerror: null,
                             onmessageerror: null };
  const told: (Reading | null)[] = [];
  const reading = new ScenarioReading((r) => told.push(r && { ...r }), () => stub);
  reading.start(doc, 'shelf');
  const job = jobs[0];
  assert.ok(job.kind === 'scenario' && told.at(-1)?.reading);
  const levels = doc.scenarioLevels(0);
  const frames: ScenarioFrame[] = [];
  for (let l = levels.next(); l; l = levels.next()) {
    frames.push({ id: job.id, scenarios: l.scenarios, picture: typed(l.picture), final: l.final,
                  levelText: l.levelText });
  }
  levels.dispose();
  assert.deepEqual(frames.map((f) => f.final), [false, false, true]);
  // a frame of an older job is not heard
  const heard = told.length;
  stub.onmessage!({ data: { ...frames[0], id: job.id - 1 } } as MessageEvent<ScenarioFrame>);
  assert.equal(told.length, heard);
  for (const f of frames) stub.onmessage!({ data: f } as MessageEvent<ScenarioFrame>);
  const said = told.slice(heard);
  assert.deepEqual(said.map((r) => r?.reading), [true, true, false]);
  assert.ok(said[0]?.levelText && said[1]?.levelText && !said[2]?.levelText,
            JSON.stringify(said.map((r) => r?.levelText)));
  assert.ok(said[0]?.picture && said[0].scenarios?.length === 1);
  assert.deepEqual(said[2]?.scenarios, readScenarios(doc, 'shelf').scenarios);
  doc.dispose();
});

/* -- loft (#243 L10) --------------------------------------------------------------------- */

/** On the top a 20 mm square about (0, 0) and, 40 above it, a 10 mm one about (30, 0) of the page. */
const LOFTING = `unit mm
use std
use std.solids
lid := plane
fix(origin == (30mm, 0mm, 40mm)) lid
fix(dir == (1, 0, 0)) lid.u
fix(dir == (0, 1, 0)) lid.v
in std.top {
a0 := point
a1 := point
a2 := point
a3 := point
fix((-10, -10)) a0
fix((10, -10)) a1
fix((10, 10)) a2
fix((-10, 10)) a3
al := line(a0, a1)
am := line(a1, a2)
an := line(a2, a3)
ao := line(a3, a0)
}
in lid {
b0 := point
b1 := point
b2 := point
b3 := point
fix((-5, -5)) b0
fix((5, -5)) b1
fix((5, 5)) b2
fix((-5, 5)) b3
bl := line(b0, b1)
bm := line(b1, b2)
bn := line(b2, b3)
bo := line(b3, b0)
c := point
fix((20, 0)) c
k := circle(center: c)
radius(4) k
}
`;

test('the Loft tool takes two sections, each from the corner clicked, as one undo step', () => {
  const view = docView(LOFTING);
  view.orbit = { az: -Math.PI / 2, el: Math.PI / 2 };   // straight down, `x` right and `y` up
  view.setTool('loft');
  const before = view.source;
  click(view, -8, -8);
  assert.equal(view.source, before, 'one section alone writes nothing');
  assert.deepEqual(view.pendingLoft?.corners, ['a0', 'a1', 'a2', 'a3']);
  // the section a second click would loft it to is found as the pointer moves
  canvasOf(view).fire('pointermove', pointer(...view.w2s(34, -4)));
  const r = view.hoverRegion;
  assert.ok(r && !('refused' in r) && r.corners[0] === 'b1', JSON.stringify(r));
  // a round one is refused in the core's words, the first section still chosen
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  click(view, 50, 0);
  assert.ok(said.some((m) => /`k` is a circle/.test(m)), said.join('\n'));
  assert.equal(view.source, before);
  assert.ok(view.pendingLoft);
  click(view, 34, -4);
  assert.ok(view.source.endsWith(`f0 := face(a0, a1, a2, a3, -> close)
f1 := face(b1, b2, b3, b0, -> close)
param s: Scalar over (0, 1)
b4 := solid({ p | some s: p in std.stations.Ruled(f0, f1).f at s })
`), view.source);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  assert.deepEqual(view.selectedSolids.map((s) => s.name), ['b4']);
  assert.equal(view.pendingLoft, null);
  assert.equal(view.tool, 'loft', 'the tool stays down for the next');
  view.undo();
  assert.equal(view.source, before, 'the two clicks are one undo step');
  // Escape lets a chosen section go, the tool still down
  click(view, -8, -8);
  view.cancelTool();
  assert.equal(view.pendingLoft, null);
  assert.equal(view.tool, 'loft');
});

/* -- sweep (#243 L10) -------------------------------------------------------------------- */

/** On the top a line along `x` and a quarter turn on from it, a circle off by itself, and on a
 *  plane across where the line starts, which a click straight down cannot reach, a section. */
const SWEEPING = `unit mm
use std
use std.solids
lean := plane
fix(origin == (0mm, 0mm, 0mm)) lean
fix(dir == (0.6, 0, 0.8)) lean.u
fix(dir == (0, 1, 0)) lean.v
in std.top {
a := point
b := point
c := point
d := point
o := point
fix((0, 0)) a
fix((30, 0)) b
fix((30, 25)) c
fix((55, 25)) d
fix((80, 0)) o
l0 := line(a, b)
k1 := arc(center: c, start: b, end: d) hint(r: 25)
ring := circle(center: o) hint(r: 5)
radius(5) ring
}
in lean {
p := point
fix((0, 12)) p
k := circle(center: p)
radius(4) k
}
`;

test('the Sweep tool takes a section, then the path, as one undo step', () => {
  const view = docView(SWEEPING);
  view.orbit = { az: -Math.PI / 2, el: Math.PI / 2 };   // straight down, `x` right and `y` up
  const cv = canvasOf(view);
  view.setTool('sweep');
  const before = view.source;
  click(view, 0, 12);
  assert.equal(view.source, before, 'a section alone writes nothing');
  assert.deepEqual(view.pendingSweep?.outer, ['k']);
  cv.fire('pointermove', pointer(...view.w2s(15, 0)));
  assert.deepEqual(view.highlight.map((e) => view.doc.nameOf(e)), ['l0']);
  const said: string[] = [];
  view.onStatus = (m) => said.push(m);
  click(view, 15, -30);
  assert.ok(said.some((m) => /click a line, an arc or a curve/.test(m)), said.join('\n'));
  // a path no section is carried along is refused in the core's words, the section still chosen
  click(view, 85, 0);
  assert.ok(said.some((m) => /a circle closes/.test(m)), said.join('\n'));
  assert.equal(view.source, before);
  assert.ok(view.pendingSweep);
  click(view, 15, 0);
  assert.ok(view.source.endsWith(`f0 := face(k)
route := l0 -> k1
along := std.stations.Along(route, up: std.z)
param s: Scalar over (0, 2)
b0 := solid({ p | some s: p in f0 at(under: along.f) s })
`), `${view.source}\n${said.join('\n')}`);
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  assert.deepEqual(view.selectedSolids.map((s) => s.name), ['b0']);
  assert.equal(view.pendingSweep, null);
  assert.equal(view.tool, 'sweep', 'the tool stays down for the next');
  view.undo();
  assert.equal(view.source, before, 'the two clicks are one undo step');
  click(view, 0, 12);
  view.cancelTool();
  assert.equal(view.pendingSweep, null);
  assert.equal(view.tool, 'sweep');
});
