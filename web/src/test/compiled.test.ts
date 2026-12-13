import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import test from 'node:test';
import { Document } from '../core/program.js';
import { provideProject } from '../core/modules.js';
import { drawingObjects, render } from '../core/drawing.js';
import { initCore } from '../core/wasm.js';
import { Published } from '../app/published.js';
import { MemoryStore } from '../app/surface-store.js';
import { docView } from './views.js';

globalThis.requestAnimationFrame ??= () => 0;
globalThis.cancelAnimationFrame ??= () => {};
await initCore();

const model = 'unit mm\nuse std\nin std.front {\na := point\nfix((0, 0)) a\n'
  + 'b := point hint((15,0))\nfix((20, 0)) b\nbar := line(a,b)\n}\n';

test('compiled models restore fresh editable documents and never substitute stale data', () => {
  const bytes = Document.compile(model, draft => {
    assert.equal(new TextDecoder().decode(draft.slice(0, 3)), 'SVO');
    const restored = Document.restore(model, draft)!;
    assert.equal(restored.result, null);
    restored.doc.dispose();
  });
  assert.equal(new TextDecoder().decode(bytes.slice(0, 3)), 'SVS');
  const pristine = Document.restore(model, bytes, false)!;
  const solved = Document.restore(model, bytes)!;
  const read = Document.read(model);
  try {
    assert.equal(pristine.result, null);
    assert.ok(solved.result?.success);
    assert.deepEqual(pristine.doc.sketch.getX(), read.sketch.getX());
    assert.deepEqual(solved.doc.map, read.map);
    assert.deepEqual(solved.doc.diagnostics, read.diagnostics);
    assert.equal(Document.restore(model + '\n', bytes), null);
    assert.equal(Document.restore(model, bytes.subarray(0, 10)), null);
    bytes[bytes.length - 1] ^= 1;
    assert.equal(Document.restore(model, bytes), null);
  } finally { pristine.doc.dispose(); solved.doc.dispose(); read.dispose(); }
});

test('a changed module invalidates the object even if the main text is identical', () => {
  const text = 'unit mm\nuse parts (Part)\npart := Part()\n';
  const part = 'unit mm\nuse std\ncomponent Part() { in std.front { a := point\nfix((0,0)) a } }\n';
  const project = (body: string) => provideProject('main.sv', { 'main.sv': text, 'parts.sv': body });
  project(part);
  try {
    const bytes = Document.compile(text);
    assert.ok(bytes.length);
    project(part.replace('0,0', '1,0'));
    assert.equal(Document.restore(text, bytes), null);
  } finally { provideProject('main.sv', {}); }
});

test('the editor skips exactly the opening solve and a drawing rechecks its source', () => {
  const bytes = Document.compile(model);
  const view = docView(model);
  const solve = view.solveOnce.bind(view);
  let calls = 0;
  view.autoSolve = true;
  view.solveOnce = () => { calls++; return solve(); };
  assert.ok(view.openProjectFile(model, bytes));
  assert.equal(calls, 0);
  assert.ok(view.lastResult?.success);
  view.afterEdit();
  assert.equal(calls, 1);
  assert.ok(view.openProjectFile(model.replace('20, 0', '25, 0'), bytes));
  assert.equal(calls, 2);
  view.doc.dispose();

  const sheet = 'model m from "part.sv" sheet s { sketch v(m) at (40mm,50mm) '
    + 'measure distance(m.a,m.b) in v offset 6mm }';
  const draw = (text: string) => render(sheet, 'part.svd', { 'part.sv': text });
  const before = draw(model);
  drawingObjects(new Map([['part.sv', bytes]]));
  try {
    assert.equal(draw(model), before);
    assert.match(draw(model.replace('20, 0', '25, 0')), />25<\/text>/);
  } finally { drawingObjects(new Map()); }
});

test('published assets require the matching core and hash, with local surfaces preferred', async () => {
  const original = globalThis.fetch;
  const bytes = new Uint8Array([7, 8, 9]);
  const digest = createHash('sha256').update(bytes).digest('hex');
  const index = {
    core: 'build',
    solutions: { solved: digest, good: '0'.repeat(64) },
    models: { solved: '0'.repeat(64), good: digest, corrupt: '0'.repeat(64) },
    surfaces: { body: digest },
  };
  let requests = 0;
  globalThis.fetch = async path => {
    if (String(path).endsWith('compiled.json')) return Response.json(index);
    requests++;
    return new Response(bytes);
  };
  try {
    assert.equal(await new Published('old').model('good'), undefined);
    const builds = new Published('build');
    assert.equal(await builds.model('missing'), undefined);
    assert.equal(requests, 0);
    assert.deepEqual(await builds.model('solved'), bytes);
    assert.equal(requests, 1); // a solution is self-contained
    assert.equal(await builds.model('corrupt'), undefined);
    assert.deepEqual(await builds.model('good'), bytes);
    const store = new MemoryStore();
    for (let i = 0; i < 2; i++) assert.deepEqual((await builds.surfaces(['body'], store)).get('body'), bytes);
    assert.equal(requests, 5);  // including a refused .svs and its .svo fallback
  } finally { globalThis.fetch = original; }
});
