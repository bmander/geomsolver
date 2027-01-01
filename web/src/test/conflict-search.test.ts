/* What conflicts in a drawing that does not solve, looked for off the page's thread
 * (`app/conflict-search.ts`): the page against a worker held by the test, and that worker's
 * `conflicts` job itself. */
import assert from 'node:assert/strict';
import test from 'node:test';

import type { ConflictFrame, ConflictJob, ConflictWorker } from '../app/conflict-search.js';
import { conflictSaid, diagnose } from '../core/diagnose.js';
import * as io from '../core/io.js';
import * as modules from '../core/modules.js';
import { Document } from '../core/program.js';
import { initCore } from '../core/wasm.js';
import { docView } from './views.js';

await initCore();
globalThis.requestAnimationFrame ??= () => 0;

/** Two triangles off one statement, the second's long side `long`. */
const pair = (long: number): string => `unit mm
use std
use std.place (horizontal)
component Tri(at: Length, long: Length) {
  in std.front {
    a := point hint((at, 0mm))
    b := point hint((at + 30mm, 0mm))
    c := point hint((at + 10mm, 18mm))
    fix((at, 0mm)) a
    datum := horizontal line(a, b)
    a distance(long) b
    b distance(20) c
    c distance(20) a
  }
}
one := Tri(at: 0, long: 30)
two := Tri(at: 100, long: ${long})
`;

/** The worker as the page has it, its answer given when the test says. */
class Held implements ConflictWorker {
  posted: ConflictJob[] = [];
  let_go = 0;
  onmessage: ((ev: MessageEvent<ConflictFrame>) => void) | null = null;
  onerror: ((ev: ErrorEvent) => void) | null = null;
  onmessageerror: ((ev: MessageEvent) => void) | null = null;
  postMessage(job: ConflictJob): void { this.posted.push(job); }
  terminate(): void { this.let_go += 1; }
  send(frame: ConflictFrame): void { this.onmessage!({ data: frame } as MessageEvent<ConflictFrame>); }
  get last(): ConflictJob { return this.posted[this.posted.length - 1]; }
}

/** The worker's own answer to a job. */
async function answered(job: ConflictJob): Promise<ConflictFrame> {
  const scope = globalThis as unknown as {
    onmessage: ((ev: MessageEvent<ConflictJob>) => void) | null;
    postMessage: (m: ConflictFrame) => void;
  };
  const got = new Promise<ConflictFrame>((resolve) => { scope.postMessage = resolve; });
  await import('../app/mesh-worker.js');
  scope.onmessage!({ data: job } as unknown as MessageEvent<ConflictJob>);
  return got;
}

test('an edit that does not solve is not held for what conflicts, which is said when found', async () => {
  modules.forget();
  const view = docView(pair(30)), worker = new Held();
  view.autoSolve = true;
  view.searchIn(() => worker);
  view.afterEdit();
  assert.deepEqual([view.diagnosis!.searching, worker.posted.length], [false, 0], 'it solves');

  // two sides of 20 cannot span 50
  view.setProgram(pair(50));
  let d = view.diagnosis!;
  assert.deepEqual([d.status, d.searching, d.conflicts], ['unsolved', true, null]);
  assert.match(d.summary, /still being looked for/);
  assert.equal(worker.posted.length, 1);

  const frame = await answered(worker.last);
  worker.send(frame);
  d = view.diagnosis!;
  assert.deepEqual([d.status, d.searching], ['conflict', false]);
  // the second instance's three sides, of the statements both instances have
  assert.deepEqual(d.conflicts!.map((c) => io.describe(c, view.doc)).sort(), [
    'two.a distance(50mm) two.b', 'two.b distance(20) two.c', 'two.c distance(20) two.a']);
  // and all of it is what the page's core says searching itself
  const own = diagnose(view.sketch, { solidClaims: false, settled: false });
  assert.deepEqual([d.summary, d.conflicts!.map((c) => c.id)], [own.summary, own.conflicts!.map((c) => c.id)]);

  // the same drawing is not asked of again, and one that solves takes it down
  view.afterEdit();
  assert.deepEqual([worker.posted.length, view.diagnosis!.status], [1, 'conflict']);
  view.setProgram(pair(30));
  assert.deepEqual([view.diagnosis!.status, view.diagnosis!.conflicts], ['well', null]);
  view.doc.dispose();
});

test('a turn stated the wrong way round is found there too', async () => {
  modules.forget();
  // b is below the base by its two offsets, and the turn stated has it above (#1763)
  const view = docView(`unit mm
use std
in std.front {
  a := fix((0, 0)) point
  c := fix((40, 0)) point
  b := point hint((20, -15))
  a distance(20, along: u) b
  a distance(-15, along: v) b
  ccw(a, c, b)
}
`), worker = new Held();
  view.autoSolve = true;
  view.searchIn(() => worker);
  view.afterEdit();
  assert.deepEqual([view.diagnosis!.status, view.diagnosis!.searching], ['unsolved', true]);
  worker.send(await answered(worker.last));
  const d = view.diagnosis!;
  assert.deepEqual([d.status, d.searching], ['conflict', false]);
  const said = conflictSaid(d, view.doc);
  assert.equal(said[said.length - 1], 'ccw(a, c, b)');
  assert.ok(said.some((s) => s.includes('15')) && !said.some((s) => s.includes('20')), said.join('; '));
  view.doc.dispose();
});

test('a figure that cannot be drawn is found there too', async () => {
  modules.forget();
  // an arc's fixed ends unequally far from its fixed centre (#1723): its own rows, no statement
  const view = docView(`unit mm
use std
in std.top {
  o := fix((0, 0)) point
  s := fix((3, -8)) point
  t := fix((6, 8)) point
  rim := arc(center: o, start: t, end: s)
}
`), worker = new Held();
  view.autoSolve = true;
  view.searchIn(() => worker);
  view.afterEdit();
  assert.deepEqual([view.diagnosis!.status, view.diagnosis!.searching], ['unsolved', true]);
  worker.send(await answered(worker.last));
  const d = view.diagnosis!;
  assert.deepEqual([d.status, d.searching, d.conflicts], ['conflict', false, []]);
  assert.deepEqual(d.undrawable.map((u) => view.doc.nameOf(u.figure)), ['rim']);
  view.doc.dispose();
});

test('a length met only below nothing is found there, and a drawing merely unsolved', async () => {
  modules.forget();
  // c is d from a and d along u from b, which only d = -3 meets
  const view = docView(`unit mm
use std
in std.front {
  a := fix((0, 0)) point
  b := fix((3mm, 4mm)) point
  c := point hint((2, 1))
}
param d: Length hint(1mm)
a distance(d) c
b distance(d, along: std.front.u) c
c distance(1mm, along: std.front.v) b
`), worker = new Held();
  view.autoSolve = true;
  view.searchIn(() => worker);
  view.afterEdit();
  assert.deepEqual([view.diagnosis!.searching, view.diagnosis!.outOfReach], [true, []]);
  worker.send(await answered(worker.last));
  const d = view.diagnosis!;
  const own = diagnose(view.sketch, { solidClaims: false, settled: false });
  assert.deepEqual([d.status, d.searching, d.summary], ['conflict', false, own.summary]);
  assert.deepEqual(d.outOfReach.map((r) => r.text), own.outOfReach.map((r) => r.text));
  assert.equal(d.negative.length, 1);
  // what solved after all is unsolved here, and nothing is blamed
  view.setProgram(pair(50));
  worker.send({ id: worker.last.id, found: { rows: null, turns: [] } });
  assert.deepEqual([view.diagnosis!.status, view.diagnosis!.searching, view.diagnosis!.conflicts],
                   ['unsolved', false, null]);
  view.doc.dispose();
});

test('a drawing that moves on lets its search go, and a worker that dies is said', () => {
  modules.forget();
  const view = docView(pair(50)), workers: Held[] = [], said: string[] = [];
  view.autoSolve = true;
  view.onStatus = (s) => said.push(s);
  view.searchIn(() => { workers.push(new Held()); return workers[workers.length - 1]; });
  view.afterEdit();
  const old = workers[0].last;
  view.setProgram(pair(60));
  assert.deepEqual([workers.length, workers[0].let_go, workers[1].posted.length], [2, 1, 1]);
  // what the first found is of a drawing that is gone
  workers[1].send({ id: old.id, found: { rows: [], turns: [] } });
  assert.equal(view.diagnosis!.searching, true);
  workers[1].send({ id: workers[1].last.id, found: { rows: [], turns: [] } });
  assert.match(view.diagnosis!.summary, /no conflict found among them/);
  assert.equal(view.diagnosis!.status, 'unsolved');

  view.setProgram(pair(70));
  assert.equal(workers[1].posted.length, 2, 'a worker that has answered takes the next');
  workers[1].onerror!({ message: 'gone' } as ErrorEvent);
  assert.equal(said[said.length - 1], 'what conflicts was not looked for: gone');
  view.doc.dispose();
});

test('each constraint is said one way in every reading of a text', () => {
  modules.forget();
  const [a, b] = [Document.read(pair(30)), Document.read(pair(30))];
  const said = [...a.said().values()];
  assert.deepEqual(said, [...b.said().values()]);
  assert.equal(new Set(said).size, said.length);
  a.dispose(); b.dispose();
});
