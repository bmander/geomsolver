/* Every pair of the solids shown checked for shared material off the page's thread (#539, #540):
 * the core's stepped check through the binding (`core/interference.ts`), the page's half
 * (`app/interference.ts`) against a stub worker, the worker's job driven through its message
 * handler, and a finding's instant shown on the timeline. */
import assert from 'node:assert/strict';
import test from 'node:test';

import { markOf } from '../app/interference-panel.js';
import {
  InterferenceChecking, type CheckOf, type CheckWorker, type InterferenceFrame,
  type InterferenceJob,
} from '../app/interference.js';
import { SketchView } from '../app/view.js';
import { InterferenceCheck, type InterferenceFound } from '../core/interference.js';
import { shownObjects } from '../core/mesh.js';
import * as modules from '../core/modules.js';
import { Document } from '../core/program.js';
import { initCore } from '../core/wasm.js';
import { fakeCanvas } from './canvas.js';

(globalThis as { requestAnimationFrame?: unknown }).requestAnimationFrame ??=
  (fn: FrameRequestCallback) => { fn(0); return 0; };
(globalThis as { cancelAnimationFrame?: unknown }).cancelAnimationFrame ??= () => {};

await initCore();

/** An arm 40 by 6 swung about its end through a post of radius 4 on the diagonal. */
const SWUNG = `unit mm
use std
use std.solids
use std.place (vertical, coords, on_u)
use std.motion (turns)
use std.shapes
param t: Angle over (0deg, 90deg)
in std.front {
  construction pivot := vertical line(std.origin, hint((0, 10)))
  length(10mm) pivot
}
in std.top {
  ac := point hint((20, 0))
  ac on_u(d: 20mm) std.top
  arm_r := std.shapes.CenteredRectangle(ac, w: 40mm, h: 6mm)
  pc := point hint((25, 25))
  pc coords(du: 25mm, dv: 25mm) std.top
  post_r := radius(4mm) circle(center: pc)
}
swing := frame
swing turns(1) pivot
fix(value == t) swing
arm := solid(std.solids.Prism(face(arm_r.loop), from: 0mm, to: 5mm))
post := solid(std.solids.Prism(face(post_r), from: 0mm, to: 5mm))
arm_at := arm at swing
`;

function opened(text: string): SketchView {
  const view = new SketchView(fakeCanvas(), Document.read(text));
  assert.ok(view.doc.ok, JSON.stringify(view.doc.diagnostics));
  view.afterEdit();
  return view;
}

/** The arm as it swings and the post: of the solids shown, not the arm where it was drawn, which
 *  the swung one starts out in. */
const swung = (view: SketchView): CheckOf['solids'] =>
  shownObjects(view.sketch).filter((s) => s.name !== 'arm');

function drawn(view: SketchView): CheckOf {
  const shown = view.instant;
  return { text: view.doc.text, x: view.homeX(), solids: swung(view),
           stand: shown?.at != null ? { name: shown.name, at: shown.at } : null };
}

class Stub implements CheckWorker {
  posted: InterferenceJob[] = [];
  onmessage: ((ev: MessageEvent<InterferenceFrame>) => void) | null = null;
  onerror: ((ev: ErrorEvent) => void) | null = null;
  onmessageerror: ((ev: MessageEvent) => void) | null = null;
  postMessage(job: InterferenceJob): void { this.posted.push(job); }
  send(f: InterferenceFrame): void { this.onmessage!({ data: f } as MessageEvent<InterferenceFrame>); }
}

test('the stepped check says where it stands, and finds the arm in the post', () => {
  modules.forget();
  const view = opened(SWUNG);
  const solids = swung(view);
  assert.deepEqual(solids.map((s) => s.name).sort(), ['arm_at', 'post']);
  const run = (over: string | null): InterferenceFound => {
    const check = InterferenceCheck.create(view.sketch, { solids: solids.map((s) => s.index), over });
    let last = -1;
    do {
      const p = check.progress();
      assert.ok(p.fraction >= last && p.fraction < 1 && p.doing, JSON.stringify(p));
      last = p.fraction;
    } while (!check.step());
    assert.equal(check.progress().fraction, 1);
    const found = check.found();
    check.dispose();
    return found;
  };
  const here = run(null);
  assert.deepEqual([here.clear, here.rows], [true, []], 'clear of it where it is drawn');
  const over = run('t');
  assert.equal(over.clear, false);
  assert.equal(over.rows.length, 1);
  const [row] = over.rows;
  assert.equal(row.kind, 'shared');
  assert.ok(row.at! >= 42 && row.at! <= 48, `the worst at the diagonal: ${row.at}`);
  // it is marked by a ball as wide as the two are deep in each other, inside the post
  const mark = markOf(row)!;
  assert.ok(Math.abs(2 * mark.r - row.depth!) < 1e-12);
  assert.ok(Math.hypot(mark.at[0] - 25, mark.at[1] - 25) < 4, JSON.stringify(mark));

  assert.throws(() => InterferenceCheck.create(view.sketch, { solids: [], over: 'u' }),
                /declares no parameter `u`/);
  assert.throws(() => InterferenceCheck.create(view.sketch, { solids: [99], over: null }),
                /names a solid this drawing does not have/);
});

test('a check is of one drawing: another instant or an edit leaves its findings an earlier one\'s', () => {
  modules.forget();
  const stub = new Stub();
  let told = 0;
  const check = new InterferenceChecking(() => { told += 1; }, () => stub);
  const view = opened(SWUNG);
  const home = [...view.sketch.getX()];
  assert.ok(view.showInstant('t', 30));
  assert.notDeepEqual([...view.sketch.getX()], home);
  assert.deepEqual([...view.homeX()], home, 'where it is drawn, whatever is shown');
  assert.equal(view.instant?.at, 30, 'and what is shown is still shown');

  check.start(drawn(view), null);
  const job = stub.posted[0] as Extract<InterferenceJob, { kind: 'interference' }>;
  assert.deepEqual(job.stand, { name: 't', at: 30 });
  assert.ok(check.isOf(drawn(view)));
  view.showInstant('t', 40);
  assert.ok(!check.isOf(drawn(view)), 'where it stands is another place now');
  check.start(drawn(view), 't');
  assert.equal((stub.posted[1] as typeof job).stand, null);
  view.showInstant('t', null);
  assert.ok(check.isOf(drawn(view)), 'over the parameter, every instant is of the check');

  // a frame of the job before it is not its
  const found = { head: 'h', clear: true, rows: [] };
  stub.send({ id: job.id, found, done: true });
  assert.equal(check.checking?.state, 'going');
  stub.send({ id: job.id + 1, found });
  check.stop();
  assert.equal(stub.posted[2].kind, 'cancel');
  assert.deepEqual([check.checking?.state, check.checking?.found], ['stopped', found]);
  assert.ok(!check.isOf({ ...drawn(view), text: `${view.doc.text}\n` }));

  check.start(drawn(view), null);
  stub.onerror!({ message: 'gone' } as ErrorEvent);
  assert.deepEqual([check.checking?.state, check.checking?.error], ['failed', 'gone']);
  assert.ok(told > 3);
});

test('the worker checks the page\'s drawing at the instant it shows', async () => {
  modules.forget();
  const posted: InterferenceFrame[] = [];
  const scope = globalThis as unknown as {
    onmessage: ((ev: MessageEvent<InterferenceJob>) => void) | null;
    postMessage: (m: InterferenceFrame) => void;
  };
  scope.postMessage = (m) => posted.push(m);
  await import('../app/mesh-worker.js');
  const view = opened(SWUNG);
  const of = drawn(view);
  const run = async (id: number, more: object): Promise<InterferenceFrame> => {
    posted.length = 0;
    scope.onmessage!({ data: { kind: 'interference', id, modules: [], over: null, ...of, ...more } } as
      unknown as MessageEvent<InterferenceJob>);
    for (const end = performance.now() + 20000; performance.now() < end;) {
      const last = posted[posted.length - 1];
      if (last?.done || last?.error) return last;
      await new Promise((resolve) => setTimeout(resolve, 10));
    }
    throw new Error('no answer');
  };
  assert.equal((await run(1, {})).found?.clear, true);
  const at45 = await run(2, { stand: { name: 't', at: 45 } });
  assert.equal(at45.found?.rows.length, 1, at45.error);
  assert.equal(at45.found?.rows[0].at, null, 'said where the drawing stands');
  const over = await run(3, { over: 't' });
  assert.equal(over.found?.rows[0].kind, 'shared', over.error);
  assert.match((await run(4, { solids: [{ index: 0, name: 'other' }] })).error ?? '',
               /does not have the solids/);
});
