/* A set drawn from a point on it, picked in the workspace (#106): by the name the document has for
 * it, beside the points and lines a statement joins it to, marked where the text names it.  The
 * core's own gate is `rust/gcs-core/tests/set_picks.rs`. */
import assert from 'node:assert/strict';
import test from 'node:test';

import { Line, Point } from '../core/model.js';
import { symbols } from '../core/program.js';
import { initCore } from '../core/wasm.js';
import { Names, selectRows, selectionMarks } from '../app/names.js';
import type { SketchView } from '../app/view.js';
import { hitNamed, selectedHits } from '../app/wordbox.js';
import { clickSeen, docView } from './views.js';

(globalThis as { requestAnimationFrame?: unknown }).requestAnimationFrame ??=
  (fn: FrameRequestCallback) => { fn(0); return 0; };
(globalThis as { cancelAnimationFrame?: unknown }).cancelAnimationFrame ??= () => {};

await initCore();

/** A circle used twice, a disc used by its boundary, and a circle written where it is used; a
 *  point and a line on none of them. */
const DOC = 'use std\no := point in std.front\nfix((0, 0)) o\n'
  + 'S := { p | p distance(20) o }\nk := { p | p distance(<= 40) o }\n'
  + 'a := point in std.front hint((20, 0))\na in S\nb := point in std.front hint((0, 20))\nb in S\n'
  + 'c := point in std.front hint((40, 0))\nc in boundary(k)\n'
  + 'd := point in std.front hint((10, 0))\nd in { p | p distance(10) o }\n'
  + 'x := point in std.front hint((60, 0))\ny := point in std.front hint((60, 50))\nl := line(x, y)\n';

const names = (v: SketchView) => v.selectedSets.map((s) => s.set);
/** Click the front at (`x`, `z`). */
const click = (v: SketchView, x: number, z: number, shiftKey = false): void =>
  clickSeen(v, [x, 0, z], { shiftKey });

test('a click on a set selects it by its name, and shift adds it to a point', () => {
  const v = docView(DOC);
  click(v, -20, 0);
  assert.deepEqual(names(v), ['S']);
  assert.deepEqual(v.selected, []);
  click(v, -40, 0);
  assert.deepEqual(names(v), ['boundary(k)'], 'as the statement that drew it says it');
  click(v, 60, 0);
  assert.deepEqual(names(v), [], 'a click alone lets it go');
  assert.equal(v.selected.length, 1);
  click(v, -20, 0, true);
  assert.deepEqual(selectedHits(v).map((h) => hitNamed(v, h)),
                   [{ name: 'x', kind: 'point' }, { name: 'S', kind: 'set' }]);
  click(v, -20, 0, true);
  assert.deepEqual(names(v), [], 'and shift takes it out again');
  v.doc.dispose();
});

test('a point is put on the set picked, and a line made to touch it', () => {
  for (const [at, kind, word, said] of [
    [[60, 0], Point, 'in', 'x in S'], [[60, 25], Line, 'tangent', 'l tangent S'],
  ] as const) {
    const v = docView(DOC);
    click(v, at[0], at[1]);
    assert.ok(v.selected[0] instanceof kind);
    click(v, -20, 0, true);
    const entry = v.doc.lexicon().find((w) => w.id === word)!;
    const slots = entry.slots.filter((s) => s.role === 'left' || s.role === 'right');
    const args = Object.fromEntries(selectedHits(v).map((h, i) =>
      [slots[i].key, hitNamed(v, h)!.name]));
    assert.ok(v.apply(v.doc.writeWord({ id: word, args })), v.source);
    assert.ok(v.source.trimEnd().endsWith(said), v.source);
    assert.deepEqual(names(v), ['S'], 'still selected in the document it made');
    v.doc.dispose();
  }
});

test('a set selected is marked where it is named, and its name selects it', () => {
  const v = docView(DOC);
  const n = new Names(v.doc.text, symbols(v.doc.text), v.outline(), v.setUses());
  const at = (text: string) => { const i = DOC.indexOf(text); return i; };
  click(v, -20, 0);
  const lit = selectionMarks(v, n).map((m) => m.lo);
  assert.ok(lit.includes(at('S :=')) && lit.includes(at('a in S') + 5), `${lit}`);
  assert.ok(!lit.includes(at('k :=')));
  v.selected = [];
  assert.ok(selectRows(v, n.rowsAt(n.index.at(at('k :='))!)));
  assert.deepEqual(names(v), ['boundary(k)']);
  v.doc.dispose();
});

test('a set written where it is used has no name: its statement is what is shown', () => {
  const v = docView(DOC);
  click(v, -10, 0);
  assert.equal(v.selectedSets.length, 1);
  const [pick] = v.selectedSets;
  assert.equal(pick.named, false);
  assert.equal(hitNamed(v, { kind: 'set', pick }), null, 'no statement can name it');
  const { made, at } = v.setUses()[pick.of];
  assert.equal(made, null);
  assert.equal(DOC.slice(at!.lo, at!.hi), 'd in { p | p distance(10) o }');
  v.doc.dispose();
});
