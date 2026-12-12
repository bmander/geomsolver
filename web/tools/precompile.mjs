/* Compile the example library with the exact wasm shipped by this build. Each entry is
 * isolated so a timeout or a kernel refusal leaves the source (and any earlier stages)
 * usable. Pass paths relative to rust/examples for a partial build. */
import { createHash } from 'node:crypto';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { availableParallelism } from 'node:os';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import { initCore } from '../dist/core/wasm.js';
import { Document } from '../dist/core/program.js';
import { provideProject } from '../dist/core/modules.js';
import { ExactBuilder, objectJobs, supplyObjects } from '../dist/core/objects.js';

const dist = join(dirname(fileURLToPath(import.meta.url)), '../dist');
const dir = join(dist, 'examples');
const files = JSON.parse(readFileSync(join(dir, 'sources.json'), 'utf8'));
const hash = bytes => createHash('sha256').update(bytes).digest('hex');
function save(bytes, suffix) {
  const digest = hash(bytes);
  writeFileSync(join(dir, 'objects', digest + suffix), bytes);
  return digest;
}

async function compile(path) {
  await initCore({ module: workerData.module });
  provideProject(path, files);
  const text = files[path];
  const bytes = Document.compile(text, draft => {
    if (draft.length) parentPort.postMessage({ draft });
  });
  if (!bytes.length) return; // includes intentionally invalid examples
  const restored = Document.restore(text, bytes);
  if (!restored) throw new Error('the compiler rejected its own object');
  const { doc, result } = restored;
  try {
    parentPort.postMessage({ model: save(bytes, '.svo'), solved: !!result });
    if (!result) return;
    supplyObjects(doc.sketch);
    for (const job of objectJobs(doc.sketch)) {
      let builder;
      try {
        builder = ExactBuilder.create(doc.sketch, job.solid);
        while (!builder.step()) { /* staged builder, no UI on this thread */ }
        parentPort.postMessage({ key: job.key, surface: save(builder.display(), '.surface') });
      } catch (e) {
        console.warn(path, job.name, e.message);
      } finally { builder?.dispose(); }
    }
  } finally { doc.dispose(); }
}

if (!isMainThread) {
  await compile(workerData.path);
} else {
  const selected = process.argv.slice(2);
  const paths = selected.length ? selected : Object.keys(files).filter(p => p.endsWith('.sv'));
  if (paths.some(p => !(p in files))) throw new Error('use model paths relative to rust/examples');
  mkdirSync(join(dir, 'objects'), { recursive: true });
  const wasm = readFileSync(join(dist, 'wasm/gcs.wasm'));
  const core = hash(wasm).slice(0, 16);
  const module = await WebAssembly.compile(wasm);
  const models = Object.create(null), surfaces = Object.create(null);
  let solved = 0;
  const timeout = Number(process.env.SOLVENT_EXAMPLE_SECONDS || 180) * 1000;
  const queue = paths.slice();
  async function next() {
    while (queue.length) {
      const path = queue.shift();
      const w = new Worker(new URL(import.meta.url), { workerData: { path, module } });
      let draft;
      const timer = setTimeout(() => {
        console.warn(path, 'time budget reached, leaving remaining work to the page');
        void w.terminate();
      }, timeout);
      w.on('message', m => {
        if (m.draft) draft = m.draft;
        if (m.model) { models[path] = m.model; if (m.solved) solved++; }
        if (m.surface) surfaces[m.key] = m.surface;
      });
      w.on('error', e => console.warn(path, e.message));
      await new Promise(resolve => w.once('exit', resolve));
      clearTimeout(timer);
      if (!models[path] && draft) models[path] = save(draft, '.svo');
      if (!models[path]) console.warn(path, 'will open from source');
    }
  }
  await Promise.all(Array.from({ length: Math.min(4, availableParallelism()) }, next));
  const count = Object.keys(models).length;
  if (!count) throw new Error('no example compiled');
  const sorted = o => Object.fromEntries(Object.keys(o).sort().map(k => [k, o[k]]));
  writeFileSync(join(dir, 'compiled.json'), JSON.stringify({ core, models: sorted(models), surfaces: sorted(surfaces) }));
  console.log(`Compiled ${count}/${paths.length} models, ${solved} settled, ${Object.keys(surfaces).length} surfaces`);
}
