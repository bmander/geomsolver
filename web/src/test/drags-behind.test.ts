/* Drags too slow for the page, made in a worker (`app/drags-behind.ts`): the page against the
 * worker's own half (`app/drag-work.ts`), each answer given when the test says. */
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';

import { DragWork, type DragFrame, type DragJob } from '../app/drag-work.js';
import { DragsBehind, HOLD_S, type DragWorker } from '../app/drags-behind.js';
import type { SketchView } from '../app/view.js';
import { PlanDrag } from '../core/decompose.js';
import * as modules from '../core/modules.js';
import { initCore } from '../core/wasm.js';
import { canvasOf, pointer } from './canvas.js';
import { docView } from './views.js';

await initCore();
globalThis.requestAnimationFrame ??= () => 0;

/** The worker as the page has it: what it is asked is done when the test says. */
class Held implements DragWorker {
  jobs: DragJob[] = [];
  let_go = 0;
  onmessage: ((ev: MessageEvent<DragFrame>) => void) | null = null;
  onerror: ((ev: ErrorEvent) => void) | null = null;
  onmessageerror: ((ev: MessageEvent) => void) | null = null;
  private work = new DragWork((f) => this.onmessage!({ data: f } as MessageEvent<DragFrame>));
  postMessage(job: DragJob): void { this.jobs.push(job); }
  terminate(): void { this.let_go += 1; }
  /** Do everything asked so far, and what the answers bring: the jobs done. */
  run(): string[] {
    const done: string[] = [];
    for (let job = this.jobs.shift(); job; job = this.jobs.shift()) {
      done.push(job.ask);
      this.work.receive(job);
    }
    return done;
  }
}

/** A bar of 30 about a fixed end, and a circle about its other end. */
const BAR = `unit mm
use std
in std.front {
  o := fix((0, 0)) point
  p := point hint((30, 0))
  o distance(30) p
  c := circle(center: p) hint(r: 5)
}
`;

/** A view whose moves are slow, known from its opening or found at the first one the page makes. */
function slowed(text: string, from: 'start' | 'move' = 'start'): { v: SketchView; workers: Held[] } {
  modules.forget();
  const v = docView(text), workers: Held[] = [];
  v.autoSolve = true;
  v.drags = new DragsBehind(() => { workers.push(new Held()); return workers[workers.length - 1]; });
  const { opened, moved } = v.drags;
  v.drags.opened = (sk) => opened.call(v.drags, sk, from === 'start' ? 2 * HOLD_S : 0);
  v.drags.moved = (sk) => moved.call(v.drags, sk, 2 * HOLD_S);
  v.afterEdit();
  return { v, workers };
}

const at = (v: SketchView, x: number, y: number): [number, number] => v.w2s(x, y);
const xy = (v: SketchView, name = 'p'): number[] => {
  const p = v.doc.entity(name) as unknown as { xy: [number, number] };
  return p.xy.map((n) => Math.round(n * 1e6) / 1e6);
};

test('a slow drag is the worker\'s: the last place is asked for, each frame shown, and it is met', () => {
  const { v, workers } = slowed(BAR), cv = canvasOf(v);
  const text = v.source;
  cv.fire('pointerdown', pointer(...at(v, 30, 0)));
  assert.equal(PlanDrag.live, 0, 'the page takes hold of nothing');
  assert.deepEqual(workers[0].run(), ['hold'], 'and the worker, which has read it, is asked nothing');
  cv.fire('pointermove', pointer(...at(v, 25, 25)));
  const w = workers[0];
  assert.deepEqual(w.jobs.map((j) => j.ask), ['take', 'move']);
  // while that is solved the pointer goes on, and only where it is last is asked
  cv.fire('pointermove', pointer(...at(v, 10, 40)));
  cv.fire('pointermove', pointer(...at(v, 0, 40)));
  assert.equal(w.jobs.length, 2);
  assert.deepEqual(xy(v), [30, 0], 'nothing unsolved is shown');
  assert.deepEqual(w.run(), ['take', 'move', 'move']);
  assert.ok(Math.abs(Math.hypot(...xy(v) as [number, number]) - 30) < 1e-6 && xy(v)[1] > 29);

  // let go while a frame is solved: committed once the worker has settled it
  cv.fire('pointermove', pointer(...at(v, -40, 0)));
  cv.fire('pointerup', pointer(...at(v, -40, 0)));
  cv.fire('lostpointercapture', pointer(...at(v, -40, 0)));
  assert.equal(v.source, text);
  // and the drawing it left is read there for the next
  assert.deepEqual(w.run(), ['move', 'settle', 'hold']);
  assert.equal(v.gesture, null);
  assert.ok(xy(v)[0] < -29.9, `${xy(v)}`);
  assert.notEqual(v.source, text, 'where it is, is written down');
  assert.equal(PlanDrag.live, 0);
  v.doc.dispose();
});

test('the worker leaves what the page\'s own drag does', () => {
  const path: [number, number][] = [[28, 12], [20, 25], [5, 33], [-12, 30], [-30, 9]];
  const drawn = (v: SketchView, done: () => void): number[] => {
    const cv = canvasOf(v);
    cv.fire('pointerdown', pointer(...at(v, 30, 0)));
    for (const to of path) { cv.fire('pointermove', pointer(...at(v, ...to))); done(); }
    cv.fire('pointerup', pointer(...at(v, ...path[path.length - 1])));
    done();
    return [...v.sketch.getX()];
  };
  const { v, workers } = slowed(BAR);
  const theirs = drawn(v, () => workers[0]?.run());
  // from the page's first move on
  const second = slowed(BAR, 'move');
  const handed = drawn(second.v, () => second.workers[0]?.run());
  assert.equal(second.workers.length, 1);
  const page = docView(BAR);
  page.autoSolve = true;
  page.afterEdit();
  const own = drawn(page, () => {});
  for (const x of [theirs, handed]) {
    assert.equal(x.length, own.length);
    x.forEach((n, i) => assert.ok(Math.abs(n - own[i]) < 1e-6, `${i}: ${n} for ${own[i]}`));
  }
  assert.equal(v.source, page.source);
  for (const d of [v, second.v, page]) d.doc.dispose();
});

test('what is done next is done where the drag was last shown', () => {
  const { v, workers } = slowed(BAR), cv = canvasOf(v);
  cv.fire('pointerdown', pointer(...at(v, 30, 0)));
  cv.fire('pointermove', pointer(...at(v, 0, 40)));
  workers[0].run();
  const shown = xy(v);
  cv.fire('pointermove', pointer(...at(v, -40, 0)));
  cv.fire('pointerup', pointer(...at(v, -40, 0)));
  assert.ok(v.gesture?.landing);
  cv.fire('pointerdown', pointer(...at(v, 60, 60)));
  assert.equal(workers[0].let_go, 1, 'a worker in a solve is let go');
  assert.deepEqual(xy(v), shown);
  cv.fire('pointerup', pointer(...at(v, 60, 60)));
  v.undo();
  assert.deepEqual(xy(v), [30, 0], 'and the drag is one step back');
  v.doc.dispose();
});

test('a click on a slow drawing asks nothing, and a quick one is never handed over', () => {
  const { v, workers } = slowed(BAR), cv = canvasOf(v);
  const text = v.source;
  cv.fire('pointerdown', pointer(...at(v, 30, 0)));
  cv.fire('pointerup', pointer(...at(v, 30, 0)));
  assert.deepEqual([v.gesture, v.source, v.selected.length], [null, text, 1]);
  assert.ok(!workers.length || workers[0].jobs.every((j) => j.ask === 'hold'));
  // what opening it took says which it is, till a move has: that is what is known from then on
  const d = new DragsBehind(() => { throw new Error('asked for'); });
  assert.equal(d.slow(v.sketch), false);
  d.opened(v.sketch, 2 * HOLD_S);
  assert.equal(d.slow(v.sketch), true);
  assert.equal(d.moved(v.sketch, HOLD_S / 2), false);
  d.opened(v.sketch, 2 * HOLD_S);
  assert.equal(d.slow(v.sketch), false);
  d.hold(v.doc);
  // with no worker to be had, a slow one is the page's too
  const alone = new DragsBehind(null);
  alone.opened(v.sketch, 1);
  assert.deepEqual([alone.moved(v.sketch, 1), alone.slow(v.sketch)], [false, false]);
  v.doc.dispose();
});

test('a slow drawing whose moves the worker finds quick is the page\'s again', () => {
  const { v, workers } = slowed(BAR), cv = canvasOf(v);
  delete (v.drags as { moved?: unknown }).moved;
  cv.fire('pointerdown', pointer(...at(v, 30, 0)));
  cv.fire('pointermove', pointer(...at(v, 0, 40)));
  workers[0].run();
  cv.fire('pointerup', pointer(...at(v, 0, 40)));
  workers[0].run();
  assert.deepEqual([v.gesture, v.drags.slow(v.sketch)], [null, false]);
  v.doc.dispose();
});

test('a curve is drawn on the chords the worker traced', () => {
  const { v, workers } = slowed(`unit mm
use std
component Bow(q: point, d: Length) gives (p: point) {
  p := point hint((30mm + d, d))
  q distance(d, along: u) p
  q distance(d * d / 20mm, along: v) p
}
in std.front {
  b := point hint((30, 0))
}
bow := trace(Bow(b).p over d in (1mm, 20mm))
`), cv = canvasOf(v);
  cv.fire('pointerdown', pointer(...at(v, 30, 0)));
  cv.fire('pointermove', pointer(...at(v, 0, 40)));
  // told apart from the page's own by a place it would not trace
  const hear = workers[0].onmessage!;
  workers[0].onmessage = (ev) =>
    hear.call(workers[0], { data: { ...ev.data, curves: ev.data.curves!.map((c) => c.map((n) => n + 5)) } } as typeof ev);
  workers[0].run();
  const [bow] = v.sketch.curves, drawn = bow.traced();
  assert.ok(drawn.length > 20 && Math.abs(drawn[0] - xy(v, 'b')[0] - 1 - 5) < 1e-5, `${drawn.slice(0, 4)}`);
  cv.fire('pointerup', pointer(...at(v, 0, 40)));
  v.doc.dispose();
});

test('a rim and a turned body are the worker\'s too', () => {
  const { v, workers } = slowed(BAR), cv = canvasOf(v);
  const r = (): number => (v.doc.entity('c') as unknown as { radius: { value: number } }).radius.value;
  v.showDimensions = false;       // the bar's own number stands on the rim there
  cv.fire('pointerdown', pointer(...at(v, 30, 5)));
  cv.fire('pointermove', pointer(...at(v, 30, 12)));
  workers[0].run();
  cv.fire('pointerup', pointer(...at(v, 30, 12)));
  workers[0].run();
  assert.ok(Math.abs(r() - 12) < 0.2, `${r()}`);
  assert.equal(v.gesture, null);
  v.doc.dispose();

  const free = slowed('unit mm\nuse std\nin std.front {\n  a := point hint((0, 0))\n'
    + '  b := point hint((20, 0))\n  l := line(a, b)\n}\n');
  const c2 = canvasOf(free.v);
  const shift = { shiftKey: true };
  c2.fire('pointerdown', pointer(...at(free.v, 15, 0), shift));
  c2.fire('pointermove', pointer(...at(free.v, 15, 3), shift));
  c2.fire('pointermove', pointer(...at(free.v, 10, 8), shift));
  free.workers[0].run();
  c2.fire('pointerup', pointer(...at(free.v, 10, 8), shift));
  free.workers[0].run();
  // a quarter turn about its middle
  const [a, b] = [xy(free.v, 'a'), xy(free.v, 'b')];
  assert.ok(Math.abs(b[0] - a[0]) < 0.5 && Math.abs(b[1] - a[1] - 20) < 0.5, `${a} ${b}`);
  free.v.doc.dispose();
});

test('a worker that dies leaves the drag where it was shown, and the next is the page\'s', () => {
  const { v, workers } = slowed(BAR), cv = canvasOf(v), said: string[] = [];
  v.onStatus = (s) => said.push(s);
  cv.fire('pointerdown', pointer(...at(v, 30, 0)));
  cv.fire('pointermove', pointer(...at(v, 0, 40)));
  workers[0].run();
  const shown = xy(v);
  cv.fire('pointermove', pointer(...at(v, -40, 0)));
  cv.fire('pointerup', pointer(...at(v, -40, 0)));
  workers[0].onerror!({ message: 'gone' } as ErrorEvent);
  assert.match(said.join('\n'), /the drag stopped where it is: gone/);
  assert.deepEqual([v.gesture, xy(v)], [null, shown]);
  const live = PlanDrag.live;
  cv.fire('pointerdown', pointer(...at(v, shown[0], shown[1])));
  assert.equal(PlanDrag.live, live + 1);
  cv.fire('pointerup', pointer(...at(v, shown[0], shown[1])));
  v.doc.dispose();
});

test('a least along a curve let go is the page\'s own to the last digit shown', () => {
  const file = new URL('../../../rust/examples/generation/flattest_stride.sv', import.meta.url);
  const whole = readFileSync(file, 'utf8'), text = whole.replace(/fix\(\(0, 0\)\) axle.*/, '');
  assert.notEqual(text, whole);
  const ends = ['worker', 'page'].map((who) => {
    const { v, workers } = slowed(text), cv = canvasOf(v);
    if (who === 'page') v.drags = new DragsBehind(null);
    const [x, y] = xy(v, 'axle');
    cv.fire('pointerdown', pointer(...at(v, x, y)));
    assert.equal(v.selected.length, 1);
    for (let i = 1; i <= 3; i++) {
      cv.fire('pointermove', pointer(...at(v, x + 4 * i, y - 2 * i)));
      workers[0]?.run();
    }
    cv.fire('pointerup', pointer(...at(v, x + 12, y - 6)));
    workers[0]?.run();
    assert.equal(v.gesture, null);
    const out = [...v.sketch.getX()];
    v.doc.dispose();
    return out;
  });
  assert.equal(ends[0].length, ends[1].length);
  ends[0].forEach((n, i) => assert.ok(Math.abs(n - ends[1][i]) < 1e-5, `${i}: ${n} for ${ends[1][i]}`));
});
