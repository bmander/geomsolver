/* The model outline (#435): the document's instances as a tree, and hidden as view state — carried
 * across an edit and an undo by path, let go by a load, never written to the source.  Isolate and
 * Show all, a row framed by double-click, and a selection made in the workspace opening the tree
 * to its row. */
import assert from 'node:assert/strict';
import test from 'node:test';

import type { Row } from '../core/outline.js';
import { Point, fromWire } from '../core/model.js';
import type { Primitive } from '../core/model.js';
import {
  frameRow, hide, isHidden, rowKey, rowOf, selectRow, selectionRow, setRowHidden, walk,
} from '../app/hidden.js';
import { iconOf } from '../app/outline.js';
import type { Hit, SketchView } from '../app/view.js';
import { initCore } from '../core/wasm.js';
import { canvasOf, pointer } from './canvas.js';
import { docView, row, seenAt } from './views.js';

(globalThis as { requestAnimationFrame?: unknown }).requestAnimationFrame ??=
  (fn: FrameRequestCallback) => { fn(0); return 0; };
(globalThis as { cancelAnimationFrame?: unknown }).cancelAnimationFrame ??= () => {};

await initCore();

/** A component instance, a ring, an object made of two features and `use std` — the core's gate
 *  document (`tests/outline.rs`). */
const DOC = 'unit mm\nuse std\nuse std.place (horizontal)\nuse std.solids (cut)\n'
  + 'component Pin(c: point) {\n  q := point hint((3, 0))\n  c distance(3) q\n  arm := line(c, q)\n'
  + '  horizontal arm\n}\n'
  + 'in std.front {\n  hub := point\n  fix((0, 0)) hub\n'
  + '  ring 3 about hub {\n    tip := point hint((10, 1))\n    hub distance(10) tip\n'
  + '    chord := line(tip, next.tip)\n  }\n'
  + '  pin := Pin(hub)\n  o := point hint((40, 0))\n  fix((40, 0)) o\n'
  + '  rim := circle(center: o) hint(r: 20)\n  h := circle(center: o) hint(r: 5)\n  line(o, hub)\n'
  + '  seg := line(hint((0, -30)), hint((10, -30)))\n}\n'
  + 'stock := solid(std.solids.Prism(face(rim), from: -8, to: 0))\nbore := solid(std.solids.Prism(face(h), from: -8, to: 0))\nbore cut stock\n';

/** What the row carried by `path` made — by the outline's own name for it, `tip[1]` for a copy
 *  of a ring's, which the core holds by a key. */
function ent(v: SketchView, path: string): Primitive {
  const [kind, index] = row(v, path).ents[0];
  const e = v.doc.entityOf({ kind: fromWire(kind), index });
  assert.ok(e, path);
  return e;
}

test('the outline lists the document as it is written, std last', (t) => {
  const v = docView(DOC);
  t.after(() => v.doc.dispose());
  const rows = v.outline();
  assert.deepEqual(rows.map((r) => r.label),
    ['hub', '{tip, chord}[0‥2]', 'pin : Pin', 'o', 'rim', 'h', 'line', 'seg', 'stock', 'std']);
  const pin = row(v, 'pin');
  assert.equal(pin.component, 'Pin');
  // a span is the string's, ready for the editor's caret
  assert.ok(pin.span);
  assert.equal(v.source.slice(pin.span.lo, pin.span.hi), 'pin := Pin(hub)');
  assert.equal(rows[9].span, undefined, "std's datums are not the document's to go to");
});

test('each row is drawn with an icon of what it is', (t) => {
  const v = docView(DOC);
  t.after(() => v.doc.dispose());
  assert.deepEqual(v.outline().map(iconOf),
    ['point', 'block', 'instance', 'point', 'circle', 'circle', 'line', 'line', 'solid', 'datums']);
  assert.equal(iconOf(row(v, 'pin.arm')), 'line');
  const std = v.outline()[9];
  assert.ok(std.children.some((r) => iconOf(r) === 'plane'), 'a datum plane is a plane');
});

test('a hidden member stays hidden by path across an edit and its undo', (t) => {
  const v = docView(DOC);
  t.after(() => v.doc.dispose());
  v.fit();
  const q = ent(v, 'pin.q') as Point;
  assert.equal(v.pick(...v.seen(q)), q);
  // hiding something selected deselects it
  v.selected = [q];
  setRowHidden(v, row(v, 'pin'), true);
  assert.deepEqual(v.selected, []);
  assert.ok(v.hiddenEnts.has(q) && v.hiddenEnts.has(ent(v, 'pin.arm')));
  assert.ok(!v.hiddenEnts.has(ent(v, 'hub')), 'what the instance reads is not what it made');
  assert.notEqual(v.pick(...v.seen(q)), q, 'hidden is not picked');
  const text = v.source;

  // an edit elsewhere: a new drawing, the member hidden on it by its path
  assert.ok(v.apply(v.doc.addPoint(80, 80)));
  const edited = v.source;
  assert.ok(edited.length > text.length);
  assert.ok(v.hiddenEnts.has(ent(v, 'pin.q')), 'carried across the edit');
  assert.ok(!v.source.includes('hidden'), 'never written to the source');
  // and its undo
  v.undo();
  assert.ok(v.source.length < edited.length, 'the point is gone again');
  assert.ok(v.hiddenRows.has('pin'));
  const q2 = ent(v, 'pin.q') as Point;
  assert.ok(v.hiddenEnts.has(q2), 'carried across the undo');
  assert.notEqual(v.pick(...v.seen(q2)), q2);

  // selecting a hidden row from the tree shows it, and it alone
  selectRow(v, row(v, 'pin.q'));
  assert.deepEqual(v.selected, [q2]);
  assert.ok(!v.hiddenEnts.has(q2));
  assert.ok(v.hiddenEnts.has(ent(v, 'pin.arm')), 'its sibling stays hidden');
  assert.ok(!isHidden(v, row(v, 'pin')));
});

test('Isolate hides all but the selection and what made it; Show all shows it again', (t) => {
  const v = docView(DOC);
  t.after(() => v.doc.dispose());
  // nothing selected: refused, saying why
  let said = '';
  v.onStatus = (m) => { said = m; };
  assert.equal(v.isolate(), false);
  assert.match(said, /select/);

  const tip = ent(v, 'tip[1]');
  v.selected = [tip];
  assert.ok(v.isolate());
  assert.ok(!v.hiddenEnts.has(tip));
  for (const gone of ['hub', 'o', 'rim', 'tip[0]', 'tip[2]', 'chord[0]', 'pin.q', 'std.front']) {
    assert.ok(v.hiddenEnts.has(ent(v, gone)), gone);
  }
  assert.ok(v.hiddenSolids.size > 0, 'the object too');
  // the ring and the copy that made the selection are shown, the other copies not
  assert.ok(!isHidden(v, row(v, 'tip,chord')));
  assert.ok(!isHidden(v, row(v, 'tip,chord[1]')));
  assert.ok(isHidden(v, row(v, 'tip,chord[0]')));
  assert.deepEqual(v.selected, [tip], 'what is isolated stays selected');

  v.showAll();
  assert.equal(v.hiddenRows.size, 0);
  assert.equal(v.hiddenEnts.size, 0);
  assert.equal(v.hiddenSolids.size, 0);
});

test('a right-click asks what to do with what it is on, and Hide hides the row that made it',
     (t) => {
  const v = docView(DOC);
  t.after(() => v.doc.dispose());
  v.fit();
  const menus: [Hit | null, [number, number]][] = [];
  v.onContextMenu = (hit, at) => menus.push([hit, at]);
  let said = '';
  v.onStatus = (m) => { said = m; };
  const cv = canvasOf(v);
  const right = (from: [number, number], to = from) => {
    cv.fire('pointerdown', pointer(...from, { button: 2, buttons: 2 }));
    cv.fire('pointermove', pointer(...to, { button: 2, buttons: 2 }));
    cv.fire('pointerup', pointer(...to, { button: 2, buttons: 0 }));
  };
  // a drag of the right button turns the workspace, and asks nothing
  const orbit = { ...v.orbit };
  right([400, 300], [460, 280]);
  assert.equal(menus.length, 0);
  assert.notDeepEqual(v.orbit, orbit, 'the eye turned');
  v.orbit = orbit;

  // let go where it was pressed, on a member of an instance: the menu on that point
  const q = ent(v, 'pin.q') as Point;
  right(v.seen(q));
  assert.equal(menus.length, 1);
  assert.deepEqual(menus[0], [{ kind: 'entity', ent: q }, v.seen(q)]);
  const hid = hide(v, q);
  assert.equal(hid, row(v, 'pin.q'));
  assert.match(said, /hid q/);
  assert.ok(v.hiddenEnts.has(q));
  assert.ok(!v.hiddenEnts.has(ent(v, 'pin.arm')), 'its sibling is not what made it');
  assert.ok(!isHidden(v, row(v, 'pin')));
  assert.notEqual(v.pick(...v.seen(q)), q, 'hidden is not picked');

  // on an object's face, the object is hidden whole
  right(seenAt(v, [40, 0, 12]));
  const [onFace] = menus.at(-1)!;
  assert.ok(onFace?.kind === 'solid', JSON.stringify(onFace));
  const stock = row(v, 'stock');
  assert.equal(onFace.pick.index, stock.solid);
  assert.equal(hide(v, onFace.pick.index), stock);
  assert.ok(v.hiddenSolids.has(stock.solid!));

  // on nothing, the menu is still asked for: Show all is on it while anything is hidden
  right([5, 5]);
  assert.deepEqual(menus.at(-1)![0], null);
});

test('a right-click\'s Show definition and Show in model viewer go to the row that made it',
     (t) => {
  const v = docView(DOC);
  t.after(() => v.doc.dispose());
  const text = (r: Row | null) => r?.span && v.doc.text.slice(r.span.lo, r.span.hi);
  // a member of an instance: its row under the instance, its statement in the definition
  const q = rowOf(v, ent(v, 'pin.q'));
  assert.equal(q, row(v, 'pin.q'));
  assert.equal(text(q), 'q := point hint((3, 0))');
  // a copy of a ring's: the copy's row, written once in the ring
  assert.equal(rowOf(v, ent(v, 'tip[1]')), row(v, 'tip[1]'));
  assert.match(text(row(v, 'tip[1]'))!, /^tip := point/);
  // an object's face stands for the object: its row and its statement
  const stock = row(v, 'stock');
  assert.equal(rowOf(v, stock.solid!), stock);
  assert.match(text(stock)!, /^stock := solid/);
  // a module's datum has a row and no statement in the document: no definition to show
  const front = rowOf(v, ent(v, 'std.front'));
  assert.equal(front, row(v, 'std.front'));
  assert.equal(front.span, undefined);
});

test('a hidden object leaves the box, and comes back', (t) => {
  const v = docView(DOC);
  t.after(() => v.doc.dispose());
  const box = v.box3d;
  const placed = () => (box as unknown as { placed: Map<number, unknown> }).placed.size;
  box.sync(v);
  assert.equal(placed(), 1);
  setRowHidden(v, row(v, 'stock'), true);
  box.sync(v);
  assert.equal(placed(), 0);
  setRowHidden(v, row(v, 'stock'), false);
  box.sync(v);
  assert.equal(placed(), 1);
});

test('double-click frames a row: its subtree alone', (t) => {
  const v = docView(DOC);
  t.after(() => v.doc.dispose());
  v.fit();
  const whole = v.unit;
  assert.ok(frameRow(v, row(v, 'pin')));
  assert.ok(v.unit < whole / 4, `zoomed in on the pin: ${v.unit} against ${whole}`);
  for (const name of ['hub', 'pin.q']) {
    const [x, y] = v.seen(ent(v, name) as Point);
    assert.ok(x >= 0 && x <= v.width && y >= 0 && y <= v.height, `${name} on screen`);
  }
  const [far] = v.seen(ent(v, 'o') as Point);
  assert.ok(far > v.width, 'what the row did not make is not framed');
});

test('a selection in the workspace opens the tree to its row', (t) => {
  const v = docView(DOC);
  t.after(() => v.doc.dispose());
  v.selected = [ent(v, 'chord[2]')];
  const at = selectionRow(v);
  assert.ok(at);
  assert.equal(at.row.path, 'chord[2]');
  assert.deepEqual(at.above.map((r) => r.label), ['{tip, chord}[0‥2]', '{tip, chord}[2]']);
  // an object picked opens to the object's row
  const stock = v.solidPick(row(v, 'stock').solid!);
  assert.ok(stock);
  v.pickSolid(stock);
  assert.equal(selectionRow(v)?.row.path, 'stock');
  assert.equal(rowKey(selectionRow(v)!.row), 'stock');
});

test('drawing in a hidden plane shows it', (t) => {
  const v = docView(DOC);
  t.after(() => v.doc.dispose());
  setRowHidden(v, row(v, 'std'), true);
  assert.ok(v.hiddenEnts.has(ent(v, 'std.front')));
  // a three-point arc is drawn in the standard plane the eye faces: square on, the front
  v.orbit = { az: -Math.PI / 2, el: 0 };
  v.setTool('arc3');
  assert.ok(v.ensureToolPlane());
  assert.ok(!v.hiddenEnts.has(ent(v, 'std.front')));
  assert.ok(v.hiddenEnts.has(ent(v, 'std.top')), 'the rest of the group stays hidden');
});

test('a load lets what was hidden go', (t) => {
  const v = docView(DOC);
  t.after(() => v.doc.dispose());
  setRowHidden(v, row(v, 'pin'), true);
  setRowHidden(v, row(v, 'stock'), true);
  assert.ok(v.hiddenRows.size === 2);
  assert.ok(v.load(DOC));
  assert.equal(v.hiddenRows.size, 0);
  assert.equal(v.hiddenEnts.size, 0);
  assert.equal(v.hiddenSolids.size, 0);
  assert.equal(v.pick(...v.seen(ent(v, 'pin.q') as Point)), ent(v, 'pin.q'));
});
