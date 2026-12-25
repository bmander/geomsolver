/* What is warned of the solved drawing, asked off the page's thread: the page's half
 * (`app/solved-warnings.ts`) against a stub worker, and the worker's `warnings` job itself. */
import assert from 'node:assert/strict';
import test from 'node:test';

import {
  SolvedWarnings, type WarningsFrame, type WarningsJob, type WarningsWorker,
} from '../app/solved-warnings.js';
import * as modules from '../core/modules.js';
import { Document, type Diagnostic } from '../core/program.js';
import { initCore } from '../core/wasm.js';

await initCore();

/** A block drilled through, its top raised over the block's own drilled face (W124), or over the
 *  face before it was drilled. */
const raised = (over: string): string => `unit mm
use std
use std.solids (cut, union)
// über der Bohrung — the offsets are the string's
in std.top {
  o := point
  a := point
  b := point
  c := point
  d := point
  fix((0, 0)) o
  fix((-20, -15)) a
  fix((20, -15)) b
  fix((20, 15)) c
  fix((-20, 15)) d
  foot := face(a, b, c, d, -> close)
  bore := circle(o)
  radius(4mm) bore
  hole := face(bore)
}
low := solid(std.solids.Prism(foot, from: 0mm, to: 10mm))
part := solid(low)
drill := solid(std.solids.Prism(hole, from: -5mm, to: 30mm))
drill cut part
more := solid({ p | p not in ${over}.near.side; p distance(<= 6mm, side: outside) ${over}.near; \
p in low.close0.side; p in low.close1.side; p in low.close2.side; p in low.close3.side })
more union part
`;
const FILLED = raised('part.low');
const PLAIN = 'unit mm\no := point\nfix((0, 0)) o\n';

class Stub implements WarningsWorker {
  posted: WarningsJob[] = [];
  onmessage: ((ev: MessageEvent<WarningsFrame>) => void) | null = null;
  onerror: ((ev: ErrorEvent) => void) | null = null;
  onmessageerror: ((ev: MessageEvent) => void) | null = null;
  postMessage(job: WarningsJob): void { this.posted.push(job); }
  send(frame: WarningsFrame): void { this.onmessage!({ data: frame } as MessageEvent<WarningsFrame>); }
  get last(): WarningsJob { return this.posted[this.posted.length - 1]; }
}

const WARNED: Diagnostic = { severity: 'warning', code: 'W124', message: 'filled', lo: 0, hi: 4, line: 1, col: 1 };

test('a drawing\'s warnings are asked for once, and only where there could be one', () => {
  modules.forget();
  const stub = new Stub();
  const told: Diagnostic[][] = [], failed: string[] = [];
  const bw = new SolvedWarnings((ws) => told.push(ws), (why) => failed.push(why), () => stub);
  const plain = Document.read(PLAIN), doc = Document.read(FILLED);
  bw.start(plain);
  assert.deepEqual([stub.posted, told], [[], []], 'nothing to ask, nothing asked');

  bw.start(doc);
  bw.start(doc);
  assert.equal(stub.posted.length, 1, 'the same drawing at the same pose');
  assert.equal(stub.last.kind, 'warnings');
  stub.send({ id: stub.last.id - 1, warnings: [WARNED] });
  assert.deepEqual(bw.warnings, [], 'an old job\'s answer is not this drawing\'s');
  stub.send({ id: stub.last.id, warnings: [WARNED] });
  assert.deepEqual([bw.warnings, told], [[WARNED], [[WARNED]]]);

  // another drawing takes them down at once, and one with nothing to ask ends the job
  const cut = Document.read(raised('low'));
  bw.start(cut);
  assert.deepEqual([bw.warnings, stub.posted.length], [[], 2]);
  bw.start(plain);
  assert.equal(stub.last.kind, 'cancel');
  assert.equal(told.length, 2, 'told only as they change');

  // a worker that dies is said, and the next edit asks again
  bw.start(doc);
  stub.onerror!({ message: 'gone' } as ErrorEvent);
  assert.deepEqual(failed, ['the drawing\'s warnings were not read: gone']);
  const asked = stub.posted.length;
  bw.start(doc);
  assert.equal(stub.posted.length, asked + 1);
  for (const d of [plain, doc, cut]) d.dispose();
});

/** A slot's end written with its `start:` and `end:` swapped, so the face is notched (W118). */
const NOTCHED = `unit mm
use std
in std.front {
  a := point
  b := point
  c := point
  d := point
  m := point
  fix((0, 0)) a
  fix((20, 0)) b
  fix((20, 10)) c
  fix((0, 10)) d
  fix((20, 5)) m
  foot := line(a, b)
  tip := arc(center: m, start: c, end: b)
  head := line(c, d)
  back := line(d, a)
}
f := face(foot, tip, head, back)
`;

test('the worker says what is warned of the drawing, at its statements', async () => {
  modules.forget();
  const posted: WarningsFrame[] = [];
  const scope = globalThis as unknown as {
    onmessage: ((ev: MessageEvent<WarningsJob>) => void) | null;
    postMessage: (m: WarningsFrame) => void;
  };
  scope.postMessage = (m) => posted.push(m);
  await import('../app/mesh-worker.js');
  const ask = async (id: number, text: string): Promise<Diagnostic[]> => {
    const doc = Document.read(text);
    assert.ok(doc.ok, JSON.stringify(doc.diagnostics));
    scope.onmessage!({ data: { kind: 'warnings', id, text, modules: [], x: doc.sketch.getX() } } as
      unknown as MessageEvent<WarningsJob>);
    doc.dispose();
    for (const end = performance.now() + 20000;
         !posted.some((f) => f.id === id) && performance.now() < end;) {
      await new Promise((resolve) => setTimeout(resolve, 10));
    }
    const f = posted.find((g) => g.id === id);
    assert.equal(f?.error, undefined, f?.error);
    return f!.warnings!;
  };
  const said = await ask(3, FILLED);
  assert.deepEqual(said.map((d) => [d.severity, d.code]), [['warning', 'W124']]);
  assert.equal(FILLED.slice(said[0].lo, said[0].hi), 'more union part');
  assert.match(said[0].message, /joined after `drill` is cut/);
  assert.deepEqual(await ask(4, raised('low')), []);
  const notch = await ask(5, NOTCHED);
  assert.deepEqual(notch.map((d) => d.code), ['W118']);
  assert.match(NOTCHED.slice(notch[0].lo, notch[0].hi), /^tip := arc/);
});
