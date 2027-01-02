/* The TypeScript binding against the Rust core: the compiled plan, both solvers, structural
 * diagnosis, the decomposition plan, witness analysis, homotopy enumeration, dragging and
 * JSON I/O.
 *
 * There is one implementation of all of it now; these tests check that the binding reaches it
 * faithfully, and that the ABI the two sides share stays in step. */
import assert from 'node:assert/strict';
import test from 'node:test';

import * as C from '../core/constraints.js';
import { Constraint } from '../core/constraints.js';
import * as examples from '../core/examples.js';
import { callouts, pairDimension } from '../core/callout.js';
import { expressions } from '../core/expr.js';
import * as graph from '../core/graph.js';
import * as io from '../core/io.js';
import { dumps, toJSON } from './saved.js';
import * as modules from '../core/modules.js';
import { PlanDrag, PlanSolver, buildGraph } from '../core/decompose.js';
import {
  diagnose, distanceRigidity, minimalConflictSet, violatedConstraints,
} from '../core/diagnose.js';
import { checkSketch } from '../core/fdcheck.js';
import { enumerateStep } from '../core/homotopy.js';
import { Axis, Plane, Point, Sketch, Spline } from '../core/model.js';
import { materials, mesh, objects, preview, stl, glb, unbuilt } from '../core/mesh.js';
import { FieldMesher, deferFields, fieldJobs, supplyField, unpaired } from '../core/field.js';
import { overview } from '../core/overview.js';
import { Document, fromSketch, highlight, ligatures } from '../core/program.js';
import { highlight as drawingHighlight } from '../core/drawing.js';
import { Drag, RadiusDrag, System, solve } from '../core/system.js';
import { analyze } from '../core/witness.js';
import { turnAt, turnHandle } from '../core/workspace.js';
import { EXTENSIONS } from '../app/project-explorer.js';
import { core, initCore } from '../core/wasm.js';

await initCore();

const allSatisfied = (sk: Sketch): boolean => {
  const s = new System(sk);
  try {
    return violatedConstraints(s).length === 0;
  } finally {
    s.dispose();
  }
};

const num = (v: unknown): number => Number(v);

/* -- graph algorithms ------------------------------------------------------- */

test('hopcroft-karp perfect and deficient matchings', () => {
  assert.equal(graph.hopcroftKarp([[0, 1], [1, 2], [2, 0]], 3).mateL.filter((m) => m >= 0).length, 3);
  assert.equal(graph.hopcroftKarp([[0], [0], [0]], 1).mateL.filter((m) => m >= 0).length, 1);
});

test('Dulmage-Mendelsohn blocks', () => {
  const dm = graph.dulmageMendelsohn([[0], [0], [1, 2]], 3);
  assert.deepEqual(dm.overRows.sort(), [0, 1]);
  assert.deepEqual(dm.overCols, [0]);
  assert.deepEqual(dm.underRows, [2]);
  assert.deepEqual(dm.underCols.sort(), [1, 2]);
  assert.equal(dm.nRedundant, 1);
  assert.equal(dm.nFree, 1);
  assert.equal(dm.rank, 2);
});

test('(2,3) pebble game basics', () => {
  assert.equal(graph.pebbleGame(3, [[0, 1], [1, 2], [2, 0]]).dof, 0);
  assert.equal(graph.pebbleGame(4, [[0, 1], [1, 2], [2, 3], [3, 0]]).dof, 1);
  const k4 = graph.pebbleGame(4, [[0, 1], [1, 2], [2, 3], [3, 0], [0, 2], [1, 3]]);
  assert.equal(k4.dof, 0);
  assert.deepEqual(k4.redundant, [5]);
  const bow = graph.pebbleGame(5, [[0, 1], [1, 2], [2, 0], [2, 3], [3, 4], [4, 2]]);
  assert.equal(bow.dof, 1);
  assert.deepEqual(bow.components.map((c) => [...c].sort((a, b) => a - b)).sort((a, b) => a[0] - b[0]),
                   [[0, 1, 2], [2, 3, 4]]);
});

test('pebble game recognises random Laman graphs', () => {
  for (let seed = 0; seed < 6; seed++) {
    const n = 4 + seed;
    const edges = examples.hennebergEdges(n, seed + 1);
    assert.equal(edges.length, 2 * n - 3);
    const res = graph.pebbleGame(n, edges);
    assert.equal(res.dof, 0, `seed ${seed}`);
    assert.equal(res.redundant.length, 0);
    assert.deepEqual(res.components.map((c) => c.length), [n]);
    assert.equal(graph.pebbleGame(n, edges.slice(1)).dof, 1);
  }
});

/* -- solving ---------------------------------------------------------------- */

for (const name of Object.keys(examples.EXAMPLES)) {
  for (const method of ['dogleg', 'lm'] as const) {
    test(`solve ${name} with ${method}`, () => {
      const sk = examples.EXAMPLES[name]();
      sk.perturb(1.0, 3);
      const res = solve(sk, { method });
      assert.ok(res.success, `${name}/${method}: max|r| = ${res.maxResidual}`);
      assert.ok(allSatisfied(sk));
    });
  }
}

test('a large truss solves on either Jacobian path', () => {
  for (const dense of [false, true]) {
    const sk = examples.truss(60);
    const sys = new System(sk);
    try {
      sk.perturb(0.4, 1);
      const res = sys.solve({ dense });
      assert.ok(res.success, `dense=${dense}: max|r| = ${res.maxResidual}`);
    } finally {
      sys.dispose();
    }
  }
});

test('a disposed System refuses to be used again', () => {
  const sys = new System(examples.truss(3));
  sys.dispose();
  assert.throws(() => sys.solve({}), /after dispose/);
});

test('a fully constrained sketch has rank equal to its free parameter count', () => {
  const sk = examples.rectFillets();
  const sys = new System(sk);
  try {
    // the core's own tolerance, not a second rank rule written here
    assert.equal(sys.rank(undefined, true), sys.nFree);
  } finally {
    sys.dispose();
  }
});

test('every example Jacobian agrees with finite differences', () => {
  for (const name of Object.keys(examples.EXAMPLES)) {
    assert.ok(checkSketch(examples.EXAMPLES[name]()) >= 0, name);
  }
});

/* -- diagnosis -------------------------------------------------------------- */

test('well-constrained examples diagnose clean', () => {
  for (const name of ['rect_fillets', 'slotted_link', 'truss']) {
    const d = diagnose(examples.EXAMPLES[name]());
    assert.equal(d.status, 'well', name);
    assert.equal(d.dof, 0, name);
    assert.equal(d.nRedundant, 0, name);
    assert.deepEqual(d.warnings, [], name);
    assert.ok([...d.entityState.values()].every((s) => s === 'well'), name);
  }
});

test('two contradicting widths give a two-constraint conflict set', () => {
  const sk = examples.rectFillets();
  // the width the case states, and a second number on the *same pair*: what makes this a
  // minimal conflict of two is that both name one length, not that both are lengths
  const width = sk.constraints.find((c) => c instanceof C.Distance && num(c.d) === 100)!;
  const [wp, wq] = [width.p as Point, width.q as Point];
  const extra = new C.Distance(wp, wq, 50);
  sk.add(extra);
  solve(sk);
  const d = diagnose(sk);
  assert.equal(d.status, 'conflict');
  assert.equal(d.nRedundant, 1);
  assert.deepEqual(new Set(d.conflicts ?? []), new Set([extra, width]));
  assert.equal(d.entityState.get(wp), 'conflict');
  assert.equal(d.entityState.get(wq), 'conflict');
});

test('a redundant but consistent member is over, not conflict', () => {
  const sk = examples.truss(4);
  const p = sk.points[0], q = sk.points[2];
  sk.add(new C.Distance(p, q, Math.hypot(p.x.value - q.x.value, p.y.value - q.y.value)));
  const d = diagnose(sk);
  assert.equal(d.status, 'over');
  assert.equal(d.nRedundant, 1);
  assert.equal(d.violated.length, 0);
  assert.equal(d.conflicts, null);
  assert.equal(d.redundantDistances.length, 1);
});

test('under-constrained slot reports the free parameters the null space sees', () => {
  const sk = examples.slottedLink();
  sk.constraints = sk.constraints.filter((c) => !(c instanceof C.Distance));
  const d = diagnose(sk);
  assert.equal(d.status, 'under');
  assert.equal(d.dof, 1);
  assert.deepEqual(new Set(d.underParams.map((p) => p.name)), new Set(['c2.x', 't2.x', 'b1.x']));
  assert.ok(['c2.x', 'c2.y'].every((n) => d.structuralUnderParams.some((p) => p.name === n)));
  assert.deepEqual(d.components.map((c) => c.dof).sort(), [0, 0, 1]);
  assert.equal(d.entityState.get(sk.points[1]), 'under');
  assert.equal(d.entityState.get(sk.points[0]), 'well');
});

test('the null space pins the left side of an undimensioned rectangle', () => {
  const sk = examples.rectFillets();
  const c = sk.constraints.find((k) => k instanceof C.Distance && num(k.d) === 100)!;
  sk.remove(c);
  const d = diagnose(sk);
  assert.equal(d.dof, 1);
  assert.deepEqual(new Set(d.underParams.map((p) => p.name)),
                   new Set(['b2.x', 'r1.x', 'r2.x', 't1.x', 'c_br.x', 'c_tr.x']));
  const ents = [...sk.lines, ...sk.arcs];
  assert.equal(d.entityState.get(ents[3]), 'well');     // left edge
  assert.equal(d.entityState.get(ents[6]), 'well');
  assert.equal(d.entityState.get(ents[7]), 'well');
  assert.equal(d.entityState.get(ents[0]), 'under');    // bottom, right, top
  assert.equal(d.entityState.get(ents[1]), 'under');
  assert.equal(d.entityState.get(ents[2]), 'under');
});

test('a theorem-type dependency is logged', () => {
  const d = diagnose(examples.polygonChain(8));
  assert.notEqual(d.numericRank, null);
  assert.equal(d.numericRank, d.structuralRank - 1);
  assert.ok(d.warnings.length);
});

test('a tangency at a line end on the circle is stated regular', () => {
  // the pair (PointOnCircle, TangentLineCircle) at one point is a double root; TangentLineCircleAt
  // says it as one regular statement, so the numeric rank agrees with the matching
  const sk = new Sketch();
  const c = sk.point(0, 0, true);
  const k = sk.circle(c, 17);
  const ln = sk.line(sk.point(17, 0), sk.point(17, 30));
  sk.add(new C.Radius(k, 17), new C.PointOnCircle(ln.p1, k),
         new C.TangentLineCircleAt(ln, k, 'p1'));
  solve(sk);
  const d = diagnose(sk);
  assert.equal(d.numericRank, d.structuralRank);
  assert.equal(d.shaky, 0);
  assert.equal(d.dof, 2);
  assert.equal(d.warnings.length, 0);
});

test('the binding asks the core which regular tangency a contact means', () => {
  // the core's table (`constraints::tangency_at`, #5), read through the registry: an arc's own
  // end first, then a line's against a rim; two round things touch at an arc's end
  const sk = new Sketch();
  const c = sk.point(0, 0, true);
  const k = sk.circle(c, 17);
  const ln = sk.line(sk.point(17, 0), sk.point(17, 30));
  const a = sk.arc(c, ln.p1, sk.point(0, 17));
  const atRim = C.tangencyAt(k, null, ln, 'p1');
  assert.ok(C.isType(atRim, 'TangentLineCircleAt'));
  assert.deepEqual(atRim!.args, [ln, k, 'p1']);
  const atEnd = C.tangencyAt(a, 'start', ln, 'p1');
  assert.ok(C.isType(atEnd, 'TangentArcLine'));
  assert.deepEqual(atEnd!.args, [a, ln, 'start']);
  // a line end on an arc's rim, none of its ends, is the line's end too
  assert.ok(C.isType(C.tangencyAt(a, null, ln, 'p2'), 'TangentLineCircleAt'));
  const atPoint = C.tangencyAt(k, null, a, 'end');
  assert.ok(C.isType(atPoint, 'TangentCirclesAt'));
  assert.deepEqual(atPoint!.args, [a, k, a.end]);
  assert.equal(C.tangencyAt(a, null, k, null), null);
});

test('a tangential contact stated the old way is rigid, not under', () => {
  // each end on its circle plus the line tangent to it: rank-deficient at every solution, and
  // the settle test counts the swimming motions out of the DOF
  const sk = examples.beltTangency();
  solve(sk);
  const d = diagnose(sk);
  assert.equal(d.dof, 0);
  assert.equal(d.status, 'well');
  assert.equal(d.over.length + d.implied.length, 0);
});

test('minimal conflict set of an impossible triangle', () => {
  const sk = examples.impossibleTriangle();
  solve(sk);
  const d = diagnose(sk);
  assert.equal(d.nRedundant, 0);           // the graph sees nothing wrong...
  assert.equal(d.status, 'conflict');      // ...but the numbers do
  const conf = minimalConflictSet(sk);
  assert.ok(conf.length >= 2 && conf.length <= 3);
  assert.ok(conf.every((x) => x instanceof C.Distance));
});

test('distance rigidity merges coincident points', () => {
  const empty = distanceRigidity(examples.polygonChain(5));
  assert.deepEqual(empty.clusters, []);
  assert.deepEqual(empty.redundant, []);
  const sk = new Sketch();
  const l1 = sk.lineXY(0, 0, 10, 0);
  const l2 = sk.lineXY(10, 0, 5, 8);
  const l3 = sk.lineXY(5, 8, 0, 0);
  sk.add(new C.Coincident(l1.p2, l2.p1), new C.Coincident(l2.p2, l3.p1),
         new C.Coincident(l3.p2, l1.p1));
  for (const l of [l1, l2, l3]) sk.add(new C.Distance(l.p1, l.p2, l.length()));
  const { clusters, redundant } = distanceRigidity(sk);
  assert.equal(clusters.length, 1);
  assert.equal(clusters[0].length, 6);
  assert.equal(redundant.length, 0);
});

test('the culprit member is found on a large truss', () => {
  const sk = examples.truss(30);
  const bad = new C.Distance(sk.points[0], sk.points[3], 999);
  sk.add(bad);
  const d = diagnose(sk);
  assert.equal(d.status, 'conflict');
  assert.ok((d.conflicts ?? []).includes(bad));
});

/* -- decomposition ----------------------------------------------------------- */

test('the constraint graph maps the examples', () => {
  let g = buildGraph(examples.rectFillets());
  assert.equal(g.nPoints, 12 + 5, 'its twelve, and the five the standard datums bring');
  assert.equal(g.lines.length, 4);
  assert.equal(g.unsupported.length, 0);
  assert.equal(g.virtuals.length, 8);         // one radius line per arc-endpoint tangency
  assert.equal(g.dirs.length, 4 + 8);         // H/V plus the tangency perpendiculars
  g = buildGraph(examples.truss());
  assert.equal(g.passive.length, 30);
  assert.equal(g.lines.length, 1);            // only the horizontal member is an element
  g = buildGraph(examples.polygonChain(6));
  assert.equal(g.unsupported.length, 6);      // EqualLength is not an F-H constraint
});

for (const name of ['rect_fillets', 'slotted_link', 'truss']) {
  test(`${name} fully decomposes and replays exactly`, () => {
    const sk = examples.EXAMPLES[name]();
    const ps = new PlanSolver(sk);
    try {
      assert.ok(ps.plan.fullyDecomposed, ps.plan.summary);
      for (let seed = 0; seed < 3; seed++) {
        sk.perturb(2.0, seed);
        const r = ps.solve(1e-9, false);
        assert.ok(r.success && !r.fellBack && r.maxResidual < 1e-8,
                  `${name} seed ${seed}: max|r| = ${r.maxResidual}`);
      }
      if (name === 'rect_fillets') {
        const d = sk.constraints.find((c) => c instanceof C.Distance && num(c.d) === 100)!;
        d.setValue('d', 140);                 // dimensions are read live: replay, no recompile
        const r = ps.solve(1e-9, false);
        assert.ok(r.success);
        assert.ok(Math.abs(Math.max(...sk.points.map((p) => p.x.value)) - 140) < 1e-6);
      }
    } finally {
      ps.dispose();
    }
  });
}

test('the two distance-to-a-line constraints are PL elements', () => {
  const sk = new Sketch();
  const base = sk.line(sk.point(0, 0, true), sk.point(10, 0, true));
  const other = sk.line(sk.point(1, 3), sk.point(12, 9));
  const p = sk.point(4, 9);
  sk.add(new C.Parallel(base, other), new C.ParallelDistance(base, other, 5),
         new C.Distance(base.p1, other.p1, 5), new C.Distance(other.p1, other.p2, 10),
         new C.PointLineDistance(p, base, 3), new C.Distance(base.p1, p, 5));
  assert.equal(buildGraph(sk).unsupported.length, 0);
  const ps = new PlanSolver(sk);
  try {
    assert.ok(ps.plan.fullyDecomposed, ps.plan.summary);
    const r = ps.solve(1e-9, false);
    assert.ok(r.success && r.maxResidual < 1e-8);
    assert.ok(Math.abs(other.p2.y.value - 5) < 1e-7 && Math.abs(p.y.value - 3) < 1e-7);
  } finally {
    ps.dispose();
  }
});

test('unsupported constraints fall back to the numeric core', () => {
  const sk = examples.polygonChain(8);
  const ps = new PlanSolver(sk);
  try {
    assert.ok(!ps.plan.fullyDecomposed);
    sk.perturb(2.0, 0);
    const r = ps.solve();
    assert.ok(r.success && r.fellBack);
  } finally {
    ps.dispose();
  }
});

test('chirality flags follow the current geometry', () => {
  const sk = new Sketch();
  const a = sk.point(0, 0, true), b = sk.point(10, 0, true);
  const c = sk.point(5, 4);
  sk.add(new C.Distance(a, c, 6), new C.Distance(b, c, 6));
  const ps = new PlanSolver(sk);
  try {
    assert.ok(ps.plan.fullyDecomposed);
    let r = ps.solve(1e-9, false);
    assert.ok(r.success && c.y.value > 0);
    const up = ps.plan.steps.filter((s) => s.ppp).map((s) => s.branch);
    c.y.value = -4;                            // flip the sketch to the other root
    r = ps.solve(1e-9, false);
    assert.ok(r.success && c.y.value < 0);
    assert.ok(up.length);
    assert.deepEqual(ps.plan.steps.filter((s) => s.ppp).map((s) => s.branch), up.map((s) => -s!));
    ps.stickyBranches = true;                  // the recorded root wins even if the sketch moved
    c.y.value = 4;
    ps.solve(1e-9, false);
    assert.ok(c.y.value < 0);
  } finally {
    ps.dispose();
  }
});

test('K3,3 needs a core merge and still decomposes', () => {
  const sk = examples.k33();
  const ps = new PlanSolver(sk);
  try {
    assert.ok(ps.plan.fullyDecomposed, ps.plan.summary);
    assert.ok(Math.max(...ps.plan.steps.map((s) => s.ids.length)) >= 4);
    sk.perturb(1.0, 1);
    const r = ps.solve(1e-9, false);
    assert.ok(r.success && r.maxResidual < 1e-8, `max|r| = ${r.maxResidual}`);
  } finally {
    ps.dispose();
  }
});

test('random Laman frameworks decompose fully', () => {
  for (let seed = 0; seed < 8; seed++) {
    const sk = examples.laman(4 + (seed % 9), 500 + seed);
    const ps = new PlanSolver(sk);
    try {
      assert.ok(ps.plan.fullyDecomposed, `seed ${seed}: ${ps.plan.summary}`);
      sk.perturb(1.0, seed);
      const r = ps.solve(1e-9, false);
      assert.ok(r.success && r.maxResidual < 1e-8, `seed ${seed}: max|r| = ${r.maxResidual}`);
    } finally {
      ps.dispose();
    }
  }
});

test('direction classes: a parallel pair is not a rigid pair', () => {
  const sk = new Sketch();
  const l1 = sk.line(sk.point(0, 0, true), sk.point(10, 0, true));
  const l2 = sk.line(sk.point(0, 5), sk.point(10, 5));
  const l3 = sk.line(sk.point(3, 5), sk.point(3, 12));
  sk.add(new C.Parallel(l1, l2), new C.Distance(l1.p1, l2.p1, 5), new C.Perpendicular(l3, l1),
         new C.Coincident(l3.p1, l2.p1), new C.Distance(l3.p1, l3.p2, 7),
         new C.Distance(l2.p1, l2.p2, 10));
  const ps = new PlanSolver(sk);
  try {
    sk.perturb(1.0, 0);
    assert.ok(ps.solve().success);
    assert.ok(allSatisfied(sk));
  } finally {
    ps.dispose();
  }
});

test('the plan and the numeric path agree', () => {
  for (const name of Object.keys(examples.EXAMPLES)) {
    for (let seed = 0; seed < 3; seed++) {
      const a = examples.EXAMPLES[name](), b = examples.EXAMPLES[name]();
      a.perturb(1.0, seed);
      b.perturb(1.0, seed);
      const ps = new PlanSolver(a);
      try {
        assert.ok(ps.solve().success, name);
      } finally {
        ps.dispose();
      }
      assert.ok(solve(b).success, name);
      assert.ok(allSatisfied(a) && allSatisfied(b), name);
      // Where the answer is unique the two paths must reach the same one.  Where it is not,
      // they need not: both are minimum-norm, but the plan has already moved the geometry
      // before its solver starts, so the two are least-change from different places.
      if (diagnose(b).dof === 0) {
        const xa = a.getX(), xb = b.getX();
        for (let i = 0; i < xa.length; i++) assert.ok(Math.abs(xa[i] - xb[i]) < 1e-4, `${name}[${i}]`);
      }
    }
  }
});

/* -- witness ----------------------------------------------------------------- */

test('the witness sees the concurrent-altitudes dependency', () => {
  const sk = examples.altitudes();
  solve(sk);
  const w = analyze(sk);
  assert.ok(w.dependencies.length >= 1, 'expected a dependent incidence');
  assert.ok(w.dependencies.some((d) => d.theorem));
  assert.ok(w.dependencies[0].impliedBy.length >= 1);
});

test('a floating rigid truss has exactly three rigid-body motions', () => {
  const sk = examples.trussFloating(6);
  const w = analyze(sk);
  assert.equal(w.motions.filter((m) => m.rigid).length, 3);
  assert.equal(w.motions.filter((m) => !m.rigid).length, 0);
});

test('a motion says which params it moves, and the core is what says so', () => {
  // the binding must not drift from `witness::moving_params` — which it would if it read the
  // velocities itself
  const sk = examples.rectFilletsUnder();
  const w = analyze(sk);
  assert.equal(w.motions.length, 1);
  const m = w.motions[0];
  assert.deepEqual(new Set(m.moving.map((p) => p.name)),
                   new Set(['b2.x', 'r1.x', 'r2.x', 't1.x', 'c_br.x', 'c_tr.x']));
  // every param it names is one the velocity actually moves, and the rest are still
  assert.ok(m.moving.length < m.velocity.length);
});

test('witness analysis of the equal-length ring finds the cycle redundancy', () => {
  const sk = examples.polygonChain(6);
  const w = analyze(sk);
  assert.ok(w.dependencies.length >= 1);
});

/* -- homotopy ----------------------------------------------------------------- */

test('homotopy enumerates alternative roots of a triangle merge', () => {
  const sk = new Sketch();
  const a = sk.point(0, 0, true), b = sk.point(10, 0, true);
  const c = sk.point(5, 4);
  sk.add(new C.Distance(a, c, 6), new C.Distance(b, c, 6));
  const ps = new PlanSolver(sk);
  try {
    ps.solve(1e-9, false);
    const idx = ps.plan.steps.findIndex((s) => s.ppp !== null);
    assert.ok(idx >= 0);
    const alts = enumerateStep(ps, idx);
    assert.ok(alts.length >= 2, `expected both roots, got ${alts.length}`);
    assert.ok(alts[0].distance < 1e-6);
  } finally {
    ps.dispose();
  }
});

/* -- dragging ------------------------------------------------------------------ */

test('numeric drag keeps the constraints satisfied', () => {
  const sk = examples.rectFillets();
  solve(sk);
  const sys = new System(sk);
  const p = sk.lines[1].p2;
  const d = new Drag(sk, p, p.x.value, p.y.value);
  try {
    for (let i = 0; i < 8; i++) {
      const r = d.move(p.x.value + 3, p.y.value + 1);
      assert.ok(sys.maxRelativeResidual() < 1e-6, `frame ${i}: ${r.maxResidual}`);
    }
  } finally {
    d.end();
    sys.dispose();
  }
});

test('dragging the edge of a free circle changes its radius', () => {
  const sk = new Sketch();
  const c = sk.circle(sk.point(0, 0, true), 10);
  const d = new RadiusDrag(sk, c, c.radius.value);
  try {
    for (const target of [25, 4, 12.5]) {
      assert.ok(d.move(target).success);
      assert.ok(Math.abs(c.radius.value - target) < 1e-6, `${c.radius.value} != ${target}`);
    }
  } finally {
    d.end();
  }
  assert.ok(!sk.constraints.some((x) => x.soft));
});

test('a dimensioned radius does not follow the cursor', () => {
  const sk = new Sketch();
  const c = sk.circle(sk.point(0, 0, true), 10);
  sk.add(new C.Radius(c, 10));
  const d = new RadiusDrag(sk, c, c.radius.value);
  try {
    d.move(30);
  } finally {
    d.end();
  }
  assert.ok(Math.abs(c.radius.value - 10) < 1e-6);
});

test('resizing an arc carries its endpoints', () => {
  const sk = new Sketch();
  const centre = sk.point(0, 0, true);
  const arc = sk.arc(centre, sk.point(10, 0), sk.point(0, 10));
  solve(sk);
  const d = new RadiusDrag(sk, arc, arc.radius.value);
  try {
    assert.ok(d.move(17).success);
  } finally {
    d.end();
  }
  assert.ok(Math.abs(arc.radius.value - 17) < 1e-6);
  for (const p of [arc.start, arc.end]) {
    assert.ok(Math.abs(Math.hypot(p.x.value, p.y.value) - 17) < 1e-6);
  }
});

test('resizing one circle of an EqualRadius pair carries the other', () => {
  const sk = new Sketch();
  const a = sk.circle(sk.point(0, 0, true), 10);
  const b = sk.circle(sk.point(40, 0, true), 10);
  sk.add(new C.EqualRadius(a, b));
  const d = new RadiusDrag(sk, a, a.radius.value);
  try {
    assert.ok(d.move(18).success);
  } finally {
    d.end();
  }
  assert.ok(Math.abs(a.radius.value - 18) < 1e-6);
  assert.ok(Math.abs(b.radius.value - 18) < 1e-6);
});

test('plan drag replays the cached plan', () => {
  const sk = examples.truss(8);
  solve(sk);
  const p = sk.points[10];
  const d = new PlanDrag(sk, p, p.x.value, p.y.value);
  try {
    for (let i = 0; i < 6; i++) {
      const r = d.move(p.x.value + 2, p.y.value + 2);
      assert.ok(r.success, `frame ${i}`);
    }
    assert.ok(allSatisfied(sk));
  } finally {
    d.end();
  }
});

/* -- I/O ------------------------------------------------------------------------ */

test('JSON round-trips every example', () => {
  for (const name of Object.keys(examples.EXAMPLES)) {
    const sk = examples.EXAMPLES[name]();
    const s = dumps(sk);
    const back = io.loads(s);
    assert.equal(dumps(back), s, name);
    assert.equal(back.constraints.length, sk.constraints.length, name);
    assert.ok(solve(back).success, name);
  }
});

test('removing an arc centre removes the arc and its tangencies', () => {
  const sk = examples.rectFillets();
  const nArcC = sk.constraints.filter((c) => C.isType(c, 'RunsOn')).length;
  const back = io.without(sk, [sk.arcs[0].center]);
  assert.equal(back.arcs.length, 3);
  assert.equal(back.constraints.filter((c) => C.isType(c, 'RunsOn')).length, nArcC - 2);
  dumps(back);          // every kept constraint references only live entities
});

test('every constraint type declares a spec that reconstructs it', () => {
  for (const [name, T] of Object.entries(C.CONSTRAINT_TYPES)) {
    assert.ok(T.spec.length > 0, name);
    assert.equal(T.defaults.length, T.spec.length, name);
  }
});

test('a live drag never reaches the document', () => {
  const sk = examples.slottedLink();
  const n = toJSON(sk).constraints.length;
  const d = new Drag(sk, sk.points[1], 1, 2);
  const r = new RadiusDrag(sk, sk.circles[0], 9);
  try {
    assert.equal(toJSON(sk).constraints.length, n);
    assert.equal(io.loads(dumps(sk)).constraints.length, sk.constraints.length - 2);
  } finally {
    r.end();
    d.end();
  }
});

test('a soft radius is not a known dimension', () => {
  const sk = new Sketch();
  const c = sk.circle(sk.point(0, 0, true), 10);
  const d = new RadiusDrag(sk, c, 10);
  try {
    assert.equal(Object.keys(buildGraph(sk).knownRadius).length, 0);
  } finally {
    d.end();
  }
});

test('window selection is exactly "the entity bounds are inside the box"', () => {
  const sk = new Sketch();
  const centre = sk.point(0, 0);
  const arc = sk.arc(centre, sk.point(5, 0), sk.point(-5, 0));   // half turn through the top
  const inside = (box: number[], b: number[]): boolean =>
    b[0] >= box[0] && b[1] >= box[1] && b[2] <= box[2] && b[3] <= box[3];
  assert.ok(inside([-6, -1, 6, 6], arc.bounds()));               // the bulge fits
  assert.ok(!inside([-6, -1, 6, 4], arc.bounds()));              // ...and is what excludes it
});

test('drawn bounds cover curves, not just points', () => {
  const sk = new Sketch();
  sk.circle(sk.point(0, 0), 10);
  assert.deepEqual(sk.bbox(), [0, 0, 0, 0]);
  assert.deepEqual(sk.drawnBounds(), [-10, -10, 10, 10]);

  const sk2 = new Sketch();
  const centre = sk2.point(0, 0);
  const arc = sk2.arc(centre, sk2.point(5, 0), sk2.point(0, 5));
  const close = (b: number[], want: number[]): void => {
    b.forEach((v, i) => assert.ok(Math.abs(v - want[i]) < 1e-9, `${b} != ${want}`));
  };
  close(arc.bounds(), [0, 0, 5, 5]);                 // a quarter turn: the ends bound it
  arc.end.x.value = -5; arc.end.y.value = 0;
  close(arc.bounds(), [-5, 0, 5, 5]);                // a half turn bulges through the top
  arc.end.x.value = 5; arc.end.y.value = -1e-12;
  close(arc.bounds(), [-5, -5, 5, 5]);               // nearly the whole circle
});

test('a three-point arc sweeps through the third point', () => {
  const sk = new Sketch();
  const a = sk.point(-5, 0), b = sk.point(5, 0);
  const up = sk.arcThrough(a, b, [0, 5])!;
  assert.ok(Math.hypot(...up.center.xy) < 1e-12);
  assert.ok(Math.abs(up.radius.value - 5) < 1e-12);
  assert.equal(up.start, b);
  assert.equal(up.end, a);
  const [a0, a1] = up.angles();
  assert.ok(Math.abs(a0) < 1e-12 && Math.abs(a1 - Math.PI) < 1e-12);

  const sk2 = new Sketch();
  const c = sk2.point(-5, 0), d = sk2.point(5, 0);
  const down = sk2.arcThrough(c, d, [0, -5])!;         // same chord, other side
  assert.equal(down.start, c);
  assert.equal(down.end, d);
  assert.ok(Math.abs(down.radius.value - 5) < 1e-12);
  const [b0, b1] = down.angles();
  assert.ok(Math.abs(b0 - Math.PI) < 1e-12 && Math.abs(b1 - 2 * Math.PI) < 1e-12);
  for (const arc of [up, down]) {
    for (const p of [arc.start, arc.end]) {
      const dist = Math.hypot(p.x.value - arc.center.x.value, p.y.value - arc.center.y.value);
      assert.ok(Math.abs(dist - arc.radius.value) < 1e-12);
    }
  }
});

test('a three-point arc refuses collinear input', () => {
  const sk = new Sketch();
  const a = sk.point(0, 0), b = sk.point(10, 0);
  const n = sk.points.length;
  assert.equal(sk.arcThrough(a, b, [5, 0]), null);
  assert.equal(sk.arcThrough(a, b, [20, 1e-12]), null);  // scale-free, not an absolute epsilon
  assert.equal(sk.points.length, n);                     // nothing was created
  assert.ok(sk.arcThrough(a, b, [5, 0.01]));             // a real, very flat arc is fine
});

test('DOF counts what can actually move, not what the matching sees', () => {
  const sk = examples.altitudes();            // the altitudes concur: only the numbers see it
  solve(sk);
  const d = diagnose(sk);
  assert.equal(d.geometricDependency, 1);
  assert.equal(d.structuralDof, 2);           // what the matching alone believes
  assert.equal(d.dof, 3);                     // what is actually free to move
  assert.equal(d.dof, d.nParams - (d.numericRank ?? 0));
  assert.ok(d.underParams.length >= d.dof);   // and dragging agrees with the count
});

test('a dependency with nothing to remove is not called over-constrained', () => {
  const sk = new Sketch();
  const a = sk.point(0, 0);
  const centre = sk.point(10, 0);
  const line = sk.line(a, centre);
  const arc = sk.arc(centre, sk.point(13, 4), sk.point(13, -4));
  sk.add(new C.Symmetric(arc.start, arc.end, line));
  solve(sk);
  const d = diagnose(sk);
  assert.equal(d.geometricDependency, 1);       // the deficiency is real...
  assert.equal(d.nRedundant, 1);
  assert.deepEqual(d.over, []);                 // ...but nothing is removable
  assert.equal(d.status, 'under');
  assert.ok(d.dof > 0);
});

test('redundancy the matching cannot see is counted and named as implied', () => {
  // a theorem among pure relations: counted, named (any of the six could go), but not `over`
  // — nothing can ever break it, so there is nothing to fix and no reason to paint it red
  const sk = examples.altitudes();
  solve(sk);
  const d = diagnose(sk);
  assert.equal(d.structuralNRedundant, 0);       // what the matching alone believes
  assert.equal(d.nRedundant, 1);
  assert.equal(d.status, 'under');
  assert.deepEqual(d.over, []);
  const named = new Set(d.implied.map((c) => io.describe(c)));
  assert.deepEqual([...named].sort(), [
    'L3 perpendicular L1', 'L4 perpendicular L2', 'L5 perpendicular L0',
    // `P3` is the concurrency point: `altitudes.sv` writes the three feet *in* the lines they
    // slide along (`line alt_a(A, hint((15, 5)))`), so those points are minted with the
    // lines and come after it
    'P3 in L3', 'P3 in L4', 'P3 in L5',
  ]);
  assert.ok([...d.entityState.values()].every((s) => s !== 'over'));
});

test('a relation-only theorem is implied, not over', () => {
  // two arcs on one centre, the centre on a line, equal radii, an endpoint of each mirrored
  // about the line: mirroring about a line through the centre preserves the distance to it, so
  // EqualRadius follows, and so does the centre being on the line.  No dimension takes part,
  // the sketch stays consistent wherever it is dragged — a remark, not a fault
  const sk = new Sketch();
  const a = sk.point(-20, 0), b = sk.point(40, 0);
  const line = sk.line(a, b);
  const c = sk.point(10, 0, true);
  const arc1 = sk.arc(c, sk.point(18, 6), sk.point(4, 8));
  const arc2 = sk.arc(c, sk.point(4, -8), sk.point(18, -6));
  const onLine = new C.PointOnLine(c, line), equal = new C.EqualRadius(arc1, arc2);
  sk.add(onLine, equal, new C.Symmetric(arc2.start, arc1.end, line));
  solve(sk);
  const d = diagnose(sk);
  assert.equal(d.geometricDependency, 1);
  assert.equal(d.nRedundant, 1);
  assert.equal(d.status, 'under');
  assert.deepEqual(d.over, []);
  assert.deepEqual(d.violated, []);
  assert.deepEqual(d.implied.map((k) => io.describe(k)).sort(),
                   [io.describe(onLine), io.describe(equal)].sort());
  assert.ok([...d.entityState.values()].every((s) => s !== 'over'));
});

test('a dependency that involves a dimension is still over', () => {
  // the same kind of theorem — two equal distances make EqualLength follow — but the rows that
  // take part carry dimensions, and editing either is a conflict: worth flagging now
  const sk = new Sketch();
  const p = sk.point(0, 0, true), q = sk.point(5, 0), r = sk.point(5, 5);
  const equal = new C.EqualLength(sk.line(p, q), sk.line(q, r));
  sk.add(new C.Distance(p, q, 5), new C.Distance(q, r, 5), equal);
  solve(sk);
  const d = diagnose(sk);
  assert.equal(d.geometricDependency, 1);
  assert.equal(d.status, 'over');
  assert.equal(d.over.length, 3);
  assert.ok(d.over.includes(equal));
  assert.deepEqual(d.implied, []);
});

test('DOF is unchanged when the two ranks agree', () => {
  const sk = examples.rectFillets();
  solve(sk);
  const d = diagnose(sk);
  assert.equal(d.geometricDependency, 0);
  assert.equal(d.dof, 0);
  assert.equal(d.structuralDof, 0);
  assert.equal(d.status, 'well');
  assert.equal(d.underParams.length, 0);
});

test('sameConstraint matches exact repeats', () => {
  const sk = new Sketch();
  const p = sk.point(0, 0), q = sk.point(3, 0), r = sk.point(0, 4);
  const line = sk.line(p, q);
  assert.ok(C.sameConstraint(new C.Coincident(p, q), new C.Coincident(p, q)));
  assert.ok(!C.sameConstraint(new C.Coincident(p, q), new C.Coincident(p, r)));
  assert.ok(!C.sameConstraint(new C.Coincident(p, q), new C.Midpoint(p, line)));
  assert.ok(C.sameConstraint(new C.Distance(p, q, 5), new C.Distance(p, q, 5)));
  assert.ok(!C.sameConstraint(new C.Distance(p, q, 5), new C.Distance(p, q, 6)));  // a conflict
  assert.ok(C.sameConstraint(new C.Symmetric(p, q, line), new C.Symmetric(p, q, line)));
});

test('sameConstraint sees through a swapped pair, but only where that is a no-op', () => {
  const sk = new Sketch();
  const p = sk.point(0, 0), q = sk.point(3, 0);
  const l1 = sk.line(p, q), l2 = sk.line(sk.point(0, 5), sk.point(3, 5));
  const c1 = sk.circle(p, 2), c2 = sk.circle(q, 3);
  assert.ok(C.sameConstraint(new C.Coincident(p, q), new C.Coincident(q, p)));
  assert.ok(C.sameConstraint(new C.Parallel(l1, l2), new C.Parallel(l2, l1)));
  assert.ok(C.sameConstraint(new C.Perpendicular(l1, l2), new C.Perpendicular(l2, l1)));
  assert.ok(C.sameConstraint(new C.EqualLength(l1, l2), new C.EqualLength(l2, l1)));
  assert.ok(C.sameConstraint(new C.EqualRadius(c1, c2), new C.EqualRadius(c2, c1)));
  assert.ok(C.sameConstraint(new C.Distance(p, q, 5), new C.Distance(q, p, 5)));
  assert.ok(C.sameConstraint(new C.Symmetric(p, q, l1), new C.Symmetric(q, p, l1)));
  // the first argument is the reference for these, so a swap means something else
  assert.ok(!C.sameConstraint(new C.Angle(l1, l2, 0.7), new C.Angle(l2, l1, 0.7)));
  assert.ok(!C.sameConstraint(new C.ParallelDistance(l1, l2, 4), new C.ParallelDistance(l2, l1, 4)));
  assert.ok(!C.sameConstraint(new C.AnnularDistance(c1, c2, 1), new C.AnnularDistance(c2, c1, 1)));
});

test('annular distance sets the ring thickness', () => {
  const sk = new Sketch();
  const c = sk.point(0, 0, true);
  const inner = sk.circle(c, 10), outer = sk.circle(c, 12);
  sk.add(new C.Radius(inner, 10), new C.AnnularDistance(inner, outer, 3));
  assert.ok(solve(sk).success);
  assert.ok(Math.abs(outer.radius.value - 13) < 1e-9);
});

test('annular distance is signed and drives either circle', () => {
  const sk = new Sketch();
  const c = sk.point(0, 0, true);
  const inner = sk.circle(c, 10), outer = sk.circle(c, 12);
  sk.add(new C.Radius(outer, 20), new C.AnnularDistance(inner, outer, -4));
  assert.ok(solve(sk).success);
  assert.ok(Math.abs(inner.radius.value - 24) < 1e-9);   // negative d flips which is outer
});

test('annular distance carries a known radius along a chain of rings', () => {
  const sk = new Sketch();
  const c = sk.point(0, 0, true);
  const inner = sk.circle(c, 10), mid = sk.circle(c, 13), outer = sk.circle(c, 15);
  sk.add(new C.Radius(inner, 10), new C.AnnularDistance(inner, mid, 3),
         new C.AnnularDistance(mid, outer, 2));
  const g = buildGraph(sk);
  assert.equal(g.unsupported.length, 0);
  assert.equal(g.knownRadius[String(mid.radius.index)], 13);   // resolves from the one dimension
  assert.equal(g.knownRadius[String(outer.radius.index)], 15);
});

test('point-line distance offsets a point from a line', () => {
  const sk = new Sketch();
  const base = sk.line(sk.point(0, 0, true), sk.point(10, 0, true));
  const p = sk.point(4, 9);
  sk.add(new C.PointLineDistance(p, base, 3));
  assert.ok(solve(sk).success);
  assert.ok(Math.abs(p.y.value - 3) < 1e-7);          // left of a +x base is +y
  assert.ok(Math.abs(p.x.value - 4) < 1e-7);          // it slides only perpendicular
});

test('the word on a point-line distance picks the side', () => {
  // the number is a magnitude and the side is a word (§9.2, issue #48 item 4): stated, the
  // solve puts the point there; left out, both sides are solutions and the seed decides
  const sk = new Sketch();
  const base = sk.line(sk.point(0, 0, true), sk.point(10, 0, true));
  const p = sk.point(4, 9);
  sk.add(new C.PointLineDistance(p, base, 3, 'right'));
  assert.ok(solve(sk).success);
  assert.ok(Math.abs(p.y.value + 3) < 1e-7);

  const sk2 = new Sketch();
  const b2 = sk2.line(sk2.point(0, 0, true), sk2.point(10, 0, true));
  const q = sk2.point(4, 9);
  sk2.add(new C.PointLineDistance(q, b2, 3));
  assert.ok(solve(sk2).success);
  assert.ok(Math.abs(q.y.value - 3) < 1e-7, 'seeded above, it stays above');
});

test('point-line distance measures to the infinite line', () => {
  const sk = new Sketch();
  const base = sk.line(sk.point(0, 0, true), sk.point(1, 0, true));
  const p = sk.point(50, 9);
  sk.add(new C.PointLineDistance(p, base, 3));
  assert.ok(solve(sk).success);
  assert.ok(Math.abs(p.y.value - 3) < 1e-7 && Math.abs(p.x.value - 50) < 1e-7);
});

test('parallel distance dimensions the gap between parallel lines', () => {
  const sk = new Sketch();
  const base = sk.line(sk.point(0, 0, true), sk.point(10, 0, true));
  const other = sk.line(sk.point(1, 3), sk.point(12, 9));
  sk.add(new C.Parallel(base, other), new C.ParallelDistance(base, other, 5));
  assert.ok(solve(sk).success);
  for (const p of [other.p1, other.p2]) assert.ok(Math.abs(p.y.value - 5) < 1e-7);
});

test('parallel distance does not itself make lines parallel', () => {
  const sk = new Sketch();
  const base = sk.line(sk.point(0, 0, true), sk.point(10, 0, true));
  const other = sk.line(sk.point(1, 3), sk.point(12, 9));
  sk.add(new C.ParallelDistance(base, other, 5));
  assert.ok(solve(sk).success);
  assert.ok(Math.abs(other.p1.y.value - 5) < 1e-7);
  const [d1, d2] = [base.direction(), other.direction()];
  assert.ok(Math.abs(d1[0] * d2[1] - d1[1] * d2[0]) > 1e-6);   // still skew
});

test('the word on a parallel distance picks the side', () => {
  const sk = new Sketch();
  const base = sk.line(sk.point(0, 0, true), sk.point(10, 0, true));
  const other = sk.line(sk.point(1, 3), sk.point(12, 9));
  sk.add(new C.Parallel(base, other), new C.ParallelDistance(base, other, 5, 'right'));
  assert.ok(solve(sk).success);
  assert.ok(Math.abs(other.p1.y.value + 5) < 1e-7);
});

test('a rectangle is rigid up to its five degrees of freedom', () => {
  const sk = new Sketch();
  const lines = sk.rectangleXY(0, 0, 40, 25);
  assert.equal(lines.length, 4);
  assert.equal(sk.points.length, 4);                 // corners are shared, not duplicated
  const d = diagnose(sk);
  assert.equal(d.nRedundant, 0);
  assert.equal(d.dof, 5);                            // position, rotation, width, height
  sk.perturb(3.0, 1);
  assert.ok(solve(sk).success);
  for (let i = 0; i < 4; i++) {
    const u = lines[i].direction(), v = lines[(i + 1) % 4].direction();
    assert.ok(Math.abs(u[0] * v[0] + u[1] * v[1]) < 1e-6, `corner ${i}`);
  }
});

test('symmetric mirrors two points about a line', () => {
  const sk = new Sketch();
  const a = sk.point(0, 0, true), b = sk.point(0, 10, true);    // the axis: x = 0
  const p = sk.point(-3, 4), q = sk.point(9, 1);
  sk.add(new C.Symmetric(p, q, sk.line(a, b)));
  assert.ok(solve(sk).success);
  assert.ok(Math.abs(p.x.value + q.x.value) < 1e-9);
  assert.ok(Math.abs(p.y.value - q.y.value) < 1e-9);
});

test('classes round-trip, and the core resolves what they look like', () => {
  const sk = examples.slottedLink();
  sk.lines[0].setClass('construction', true);
  sk.arcs[0].setClass('construction', true);
  sk.circles[0].setClass('construction', true);
  // the base sheet is what makes `construction` mean "dashed"; the class says only which rule
  assert.deepEqual(sk.lines[0].style.dash, [7, 4]);
  assert.deepEqual(sk.lines[1].style.dash, [], 'and plain geometry is solid');
  const s = dumps(sk);
  const back = io.loads(s);
  assert.deepEqual(back.lines.map((l) => l.classes), sk.lines.map((l) => l.classes));
  assert.deepEqual(back.arcs.map((a) => a.classes), sk.arcs.map((a) => a.classes));
  assert.deepEqual(back.circles.map((c) => c.classes), sk.circles.map((c) => c.classes));
  assert.equal(dumps(back), s);
});

test('a claimed callout takes the dimension rule and then its own', () => {
  // `paint.ts` asks for both classes, because a reference dimension *is* a dimension: a sheet
  // that recoloured `.dimension` alone would otherwise recolour only the unclaimed half
  const plain = Document.read('a := point hint((0, 0))\nb := point hint((60, 0))\n');
  assert.equal(plain.sketch.styleNamed('dimension').color, '#0f6f7a');
  assert.equal(plain.sketch.styleNamed('dimension reference').color, '#7aa7ad');
  assert.equal(plain.sketch.styleNamed('dimension reference').width,
    plain.sketch.styleNamed('dimension').width, 'the weight is shared, so only the ink differs');
  plain.dispose();

  const styled = Document.read(
    'style .dimension { color: #b00020; width: 2 }\na := point hint((0, 0))\n');
  assert.equal(styled.ok, false);
  assert.ok(styled.diagnostics.some(d => d.message.includes('.svd')));
  styled.dispose();
});

test('an entity with the old "construction" key is refused by name', () => {
  assert.throws(() => io.loads(JSON.stringify({
    version: 1,
    points: [{ x: 0, y: 0 }, { x: 10, y: 0 }],
    lines: [{ p1: 0, p2: 1, construction: true }],
    constraints: [],
  })), /`construction`/);
});

test('describe reads the spec', () => {
  const sk = examples.rectFillets();
  const d = sk.constraints.find((c) => c instanceof C.Distance)!;
  assert.match(io.describe(d), /^P\d+ distance\(100\) P\d+$/);
});

test('deleting an entity removes what depends on it', () => {
  const sk = examples.truss(4);
  const before = sk.constraints.length;
  const back = io.without(sk, [sk.points[0]]);
  assert.equal(back.points.length, sk.points.length - 1);
  assert.ok(back.constraints.length < before);
  assert.ok(solve(back).success);
});

/* -- the ABI between the binding and the core ----------------------------------- */

test('angleBetween and onRadius are the core\'s', async () => {
  const { angleBetween, onRadius } = await import('../core/model.js');
  const sk = new Sketch();
  const o = sk.point(0, 0);
  const east = sk.line(o, sk.point(10, 0)), north = sk.line(o, sk.point(0, 10));
  assert.ok(Math.abs(angleBetween(east, north) - Math.PI / 2) < 1e-12);
  assert.ok(Math.abs(angleBetween(north, east) + Math.PI / 2) < 1e-12);   // signed
  const q = onRadius(0, 0, 3, 4, 10)!;
  assert.ok(Math.abs(q[0] - 6) < 1e-12 && Math.abs(q[1] - 8) < 1e-12, `${q}`);
  assert.equal(onRadius(1, 1, 1, 1, 5), null);                            // no direction
});

test('a heap view does not survive a call that grows the core\'s memory', async () => {
  // Why the readers copy their numbers out before touching the sketch again: the module grows
  // its memory on any call, and every typed-array view over the old buffer detaches when it does.
  const { Buf } = await import('../core/wasm.js');
  const b = new Buf(4, 4);
  try {
    const view = b.i32;
    view[0] = 42;
    const copy = Int32Array.from(view);
    const big = core().gcs_malloc(64 * 1024 * 1024);   // enough to force a grow
    core().gcs_free(big, 64 * 1024 * 1024);
    assert.equal(copy[0], 42);                          // the copy is still readable
    assert.equal(b.i32[0], 42);                         // and a freshly taken view still is
  } finally {
    b.release();
  }
});

test('flip and guard readers survive a growing sketch', () => {
  // The same readers, exercised end to end: a sketch big enough that `points` allocates while
  // the buffer is still in hand.
  const sk = new Sketch();
  for (let i = 0; i < 400; i++) sk.point(i, (i * 7) % 13);
  const a = sk.point(0, 0, true), bb = sk.point(10, 0, true);
  const c = sk.point(5, 4);
  sk.add(new C.Distance(a, c, 6));
  const d = new Drag(sk, c, 5, 4, 'dogleg', 1.0, [[a, bb, c]], 1.0);
  try {
    d.move(5, -4);
    for (const t of d.flips) assert.ok(t.every((p) => p !== undefined));
  } finally {
    d.end();
  }
});

test('every argument a proxy holds reaches the core', () => {
  // A proxy showing one value while the core holds another is a sketch that solves to something
  // other than what the UI says.  `Number('start')` is NaN, and sending that replaced the string.
  const sk = new Sketch();
  const line = sk.line(sk.point(0, 0, true), sk.point(10, 0, true));
  const circle = sk.circle(sk.point(5, 3), 1);
  const t = new C.TangentLineCircle(line, circle);
  sk.add(t);
  t.side = 'right';
  const stored = () => JSON.parse(dumps(sk)).constraints as { type: string; args: unknown[] }[];
  assert.equal(stored()[0].args[2], 'right');

  const c2 = sk.circle(sk.point(30, 0), 2), c3 = sk.circle(sk.point(31, 0), 1);
  const tc = new C.TangentCircleCircle(c2, c3);
  sk.add(tc);
  const before = tc.external as boolean;
  tc.external = !before;
  assert.equal(stored()[1].args[2], !before);
  assert.equal(tc.external, !before);

  const arc = sk.arc(sk.point(0, 50), sk.point(6, 50), sk.point(0, 56));
  const ta = new C.TangentArcLine(arc, line, 'start');
  sk.add(ta);
  ta.at = 'end';
  assert.equal(stored().find((c) => c.type === 'TangentArcLine')!.args[2], 'end');
  assert.equal(ta.at, 'end');
});

test('setX refuses a vector that is not this sketch\'s', () => {
  // Writing the overlapping prefix scattered one sketch's coordinates over another's — the DOF
  // animation restoring its starting state into whatever sketch had replaced it, for one.
  const a = new Sketch(), b = new Sketch();
  a.point(1, 2);
  a.point(3, 4);
  b.point(9, 9);
  assert.throws(() => b.setX(a.getX()), /params/);
  assert.deepEqual(b.points[0].xy, [9, 9]);
});

test('the topology key distinguishes one constraint from another of the same type', () => {
  // A front end caches compiled plans against this.  Counts and type names alone are not enough:
  // delete one Distance and add another and both are identical, so the cache replays a plan that
  // still enforces the old dimension and ignores the new one.
  const sk = new Sketch();
  const p = [0, 1, 2, 3].map((i) => sk.point(i * 10, 0));
  const a = new C.Distance(p[0], p[1], 50);
  sk.add(a);
  const k1 = sk.topologyKey();
  sk.remove(a);
  sk.add(new C.Distance(p[2], p[3], 20));
  assert.notEqual(sk.topologyKey(), k1);

  const k2 = sk.topologyKey();
  p[0].fix(true);
  assert.notEqual(sk.topologyKey(), k2);
  p[0].fix(false);
  assert.equal(sk.topologyKey(), k2);
  p[0].x.value = 99;
  assert.equal(sk.topologyKey(), k2);   // moving geometry is not a topology change
});

test('a diagnosis run against a stale System does not name dead constraints', () => {
  // With auto-solve off the app can still be holding the System it last solved with.  A
  // constraint removed since must not come back as an `undefined` proxy.
  const sk = new Sketch();
  const a = sk.point(0, 0, true), b = sk.point(10, 0), c = sk.point(10, 10);
  const d1 = new C.Distance(a, b, 10), d2 = new C.Distance(b, c, 10);
  sk.add(d1, d2);
  const sys = new System(sk);
  try {
    sk.remove(d2);
    const d = diagnose(sk, { system: sys });
    for (const con of [...d.over, ...d.violated, ...(d.conflicts ?? [])]) {
      assert.ok(con !== undefined, 'diagnosis named a constraint the sketch no longer has');
    }
  } finally {
    sys.dispose();
  }
});

test('a tangency left open takes its branch from the geometry', () => {
  // The core reads a tangency's branch off the current sketch.  Substituting the registry's
  // constant for an omitted argument picks the branch in the binding — and the wrong one, so the
  // solve drags the circle through the line to reach the other side.
  const sk = new Sketch();
  const line = sk.line(sk.point(0, 0, true), sk.point(10, 0, true));
  const circle = sk.circle(sk.point(5, -3), 1);
  sk.add(new C.Radius(circle, 1));

  const t = new C.TangentLineCircle(line, circle);
  assert.equal(t.side, null);            // nothing decided before there is a sketch
  sk.add(t);
  assert.equal(t.side, 'right');

  assert.ok(solve(sk).success);
  assert.ok(Math.abs(circle.center.y.value + 1) < 1e-6, `${circle.center.y.value}`);

  // one whose statement names no side has the side it is drawn on, which is what a flip turns over
  t.setValue('side', '');
  assert.equal(C.drawnSide(t), 'right');
  assert.ok(solve(sk).success);
  assert.ok(Math.abs(circle.center.y.value + 1) < 1e-6, `${circle.center.y.value}`);

  const big = sk.circle(sk.point(100, 0), 5);
  const inside = sk.circle(sk.point(101, 0), 1);
  const apart = sk.circle(sk.point(200, 0), 2);
  const a = new C.TangentCircleCircle(big, inside), b = new C.TangentCircleCircle(big, apart);
  sk.add(a, b);
  assert.deepEqual([a.external, b.external], [false, true]);
});

test('constraint errors are sized from the plan, not the live sketch', () => {
  // The core reports one entry per *compiled* constraint; sizing from the live sketch's count
  // writes past the end of the buffers as soon as the sketch is edited.
  const sk = new Sketch();
  const a = sk.point(0, 0), b = sk.point(10, 0), c = sk.point(10, 10);
  const d1 = new C.Distance(a, b, 10), d2 = new C.Distance(b, c, 10);
  sk.add(d1, d2);
  const sys = new System(sk);
  try {
    assert.equal(sys.nConstraints, 2);
    sk.remove(d2);
    assert.equal(sys.constraintErrors().size, 1);   // d2's proxy is detached, d1's is not
    assert.equal(sys.nConstraints, 2);              // the plan did not recompile
  } finally {
    sys.dispose();
  }
});

test('a dangling reference in a document is an error, not a trap', () => {
  // A document is untrusted input; a bad index has to come back as a thrown error with the
  // wasm instance still usable afterwards.
  for (const bad of [
    '{"points":[{"x":0,"y":0}],"arcs":[{"center":7,"start":0,"end":0,"r":1}]}',
    '{"points":[{"x":0,"y":0}],"lines":[{"p1":0,"p2":4}]}',
    '{"points":[{"x":0,"y":0}],"circles":[{"center":-1,"r":1}]}',
    '{"points":[{"x":0,"y":0}],"constraints":[{"type":"EqualLength","args":[["line",0],["line",1]]}]}',
  ]) {
    assert.throws(() => io.loads(bad), /out of range/);
  }
  const sk = io.loads('{"points":[{"x":1,"y":2}]}');
  assert.deepEqual(sk.points[0].xy, [1, 2]);
});

test('rowOf an uncompiled constraint is -1, not a trap', () => {
  const sk = new Sketch();
  const a = sk.point(0, 0), b = sk.point(10, 0);
  sk.line(a, b);
  const d = new C.Distance(a, b, 10);
  sk.add(d);
  const sys = new System(sk);
  try {
    assert.ok(sys.rowOf(d) >= 0);
    const later = new C.Distance(a, b, 10);
    sk.add(later);
    assert.equal(sys.rowOf(later), -1);
  } finally {
    sys.dispose();
  }
});

test('every function the Abi interface declares is exported by the module', async () => {
  // one hand-kept list describes the boundary now (the `Abi` interface); this turns a
  // rename in Rust from a runtime failure into a test failure
  const { readFileSync } = await import('node:fs');
  const { fileURLToPath } = await import('node:url');
  const src = readFileSync(fileURLToPath(new URL('../../src/core/wasm.ts', import.meta.url)), 'utf8');
  const decl = src.slice(src.indexOf('export interface Abi'), src.indexOf('let abi:'));
  const names = [...new Set(decl.match(/\bgcs_\w+/g) ?? [])];
  assert.ok(names.length > 80, `expected the full API, found ${names.length}`);
  const m = core() as unknown as Record<string, unknown>;
  for (const n of names) assert.equal(typeof m[n], 'function', `${n} is declared but not exported`);
});

test('a solid crosses the ABI as a mesh a viewer can use', () => {
  // **Item 2 of what a B-rep was wanted for, and what it actually needed.**  A viewer takes
  // triangles, so what it wants of them is that they are grouped by the face the document names
  // — click one and it says `body.bore.wall` — and that a round face carries normals that turn
  // with it.  Both are in the buffers; this checks the *binding* reaches them, which is this
  // layer's business and not the geometry, whose test is `gcs-core/tests/mesh.rs`.
  const src = [
    'unit mm', 'use std', 'use std.place (horizontal, vertical)', 'use std.solids (cut)', 'in std.front {',
    'a := point', 'b := point hint((60, 0))',
    'c := point hint((60, 40))', 'd := point hint((0, 40))',
    '(ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close',
    'horizontal ab', 'vertical bc', 'a distance(60) b', 'a distance(40) d', 'fix((0, 0)) a',
    'o := point hint((30, 20))',
    'a distance(30, along: u) o', 'a distance(20, along: v) o',
    'hole := circle(center: o) hint(r: 8)', 'radius(8) hole', '}',
    'sec := face(ab, bc, cd, da)', 'hole_f := face(hole)',
    'stock := solid(std.solids.Prism(sec, from: -30mm, to: 0))', 'bore := solid(std.solids.Through(hole_f))',
    'body := solid(stock)', 'bore cut body', '',
  ].join('\n');
  const doc = Document.read(src);
  assert.ok(doc.ok, JSON.stringify(doc.diagnostics));
  assert.ok(solve(doc.sketch).success);
  // a viewer asks the document what solids it has; a solid is on no sheet and has no proxy
  const solids = doc.solids();
  assert.deepEqual(solids.map((x) => x.name), ['stock', 'bore', 'body']);
  const body = solids.find((x) => x.name === 'body')!;
  const m = mesh(doc.sketch, body.index, 2e-3);
  assert.ok(m.positions.length > 0, 'triangles came across');
  assert.equal(m.normals.length, m.positions.length, 'a normal a vertex');
  // the faces tile the buffer, in order, and are named as the document names them
  let at = 0;
  for (const f of m.faces) { assert.equal(f.start, at); at += f.count; }
  assert.equal(at * 9, m.positions.length, 'the faces cover the mesh');
  // the names are the document's own: the prism is `stock`, and the bore's wall is the circle
  // the face was written over
  const paths = m.faces.map((f) => f.path);
  assert.ok(paths.includes('bore.hole'), paths.join(', '));
  assert.ok(paths.includes('stock.near'), paths.join(', '));
  // a round face says so, and a flat one does not
  const wall = m.faces.find((f) => f.path === 'bore.hole')!;
  assert.equal(wall.smooth, true);
  assert.ok(m.faces.some((f) => !f.smooth), 'and a block has flat faces');
  // the normals are unit vectors — a viewer feeds these straight to a shader
  for (let i = 0; i < Math.min(m.normals.length, 300); i += 3) {
    const n = Math.hypot(m.normals[i], m.normals[i + 1], m.normals[i + 2]);
    assert.ok(Math.abs(n - 1) < 1e-9, `normal ${i / 3} has length ${n}`);
  }
});

test('a document says what its load scenarios answer, a claim refuted as well as kept', () => {
  // the rounded bracket under its own load keeps both its scenario's claims; under a hundred
  // thousand times that, the deflection and the factor of safety are refuted — and its mass,
  // claimed of the drawing and no scenario's, is kept either way, read beside the scenarios —
  // said in the core's words, the page's footer and its diagnosis reading these (#510)
  const read = (load: string) => {
    const src = examples.source('rounded_bracket').replace(/^P := 1kN$/m, `P := ${load}`);
    const doc = Document.read(src);
    assert.ok(doc.ok, JSON.stringify(doc.diagnostics));
    assert.ok(solve(doc.sketch).success);
    const ss = doc.scenarios();
    const measures = doc.scenariosPictured(-1).measures;
    assert.ok(measures.length === 2 && measures.every((m) => m.holds === true),
      JSON.stringify(measures));
    assert.match(measures[0].text, /^mass\(>= .*\) bracket: .* kg.* >= .* kg: claimed, kept$/);
    doc.dispose();
    return ss;
  };
  const kept = read('1kN');
  assert.deepEqual(kept.map((s) => s.name), ['shelf']);
  assert.equal(kept[0].answers.length, 2);
  assert.ok(kept[0].answers.every((a) => a.holds === true && a.grade === 'claim'),
    JSON.stringify(kept));
  const heavy = read('100000kN')[0].answers;
  assert.deepEqual(heavy.map((a) => a.holds), [false, false]);
  assert.match(heavy[1].text, /^scenario `shelf`: safety\(bracket\) is .*: claimed >= 1, refuted$/);
  assert.ok(heavy[0].value! > 1e4, `the tip moves ${heavy[0].value}mm`);
  // a document with no scenario says none
  const plain = Document.read('a := point hint((0, 0))\n');
  assert.deepEqual(plain.scenarios(), []);
  plain.dispose();
});

test('a filled body\'s drive is solventc\'s, and the page says so', () => {
  // the turned shaft's head driven to move 0.03mm (#567): natively a row moved by the shaft's
  // sheets, in the page's core none — the page solves on its own thread — and the requirement is
  // judged after the solve, in the core's words saying who drives it
  const src = examples.source('turned_shaft')
    .replace('  claim deflection(k, along: std.z) >= 0mm', '  deflection(k, along: std.z) == 0.03mm');
  const doc = Document.read(src);
  assert.ok(doc.ok, JSON.stringify(doc.diagnostics));
  assert.ok(solve(doc.sketch).success);
  const [answer] = doc.scenarios()[0].answers;
  assert.match(answer.text,
    /^scenario `pull`: deflection\(k, along: std\.z\) is .*: stated == 0\.03mm, which (holds|does not hold); `solventc` drives it, the page does not: a filled body's drive solves its mesh at every step$/);
  doc.dispose();
});

test('a figure that cannot be drawn is the conflict, named with why', () => {
  // an arc's fixed ends unequally far from its fixed centre (#1723): no statement to remove
  const doc = Document.read(`unit mm
use std
in std.top {
  o := fix((0, 0)) point
  s := fix((3, -8)) point
  t := fix((6, 8)) point
  rim := arc(center: o, start: t, end: s)
}
`);
  assert.ok(doc.ok, JSON.stringify(doc.diagnostics));
  assert.equal(solve(doc.sketch).success, false);
  const d = diagnose(doc.sketch, { settled: false });
  assert.equal(d.status, 'conflict');
  assert.deepEqual(d.conflicts, []);
  assert.equal(doc.nameOf(d.undrawable[0].figure), 'rim');
  assert.match(d.undrawable[0].text, /^its ends are held 10mm and 8\.544mm from its centre/);
  doc.dispose();
});

test('a requirement out of reach is said with why, where the page diagnoses it', () => {
  // the drilled plate loaded ten times over sinks least with no hole at all, far more than its
  // sag (#510 P7): the solve fails, and diagnosed at the pose the drawing had — what a page puts
  // back after a failed solve — the row is the conflict, with the core's words for why
  const src = examples.source('drilled_plate').replace(/^P := 2kN$/m, 'P := 20kN');
  const doc = Document.read(src);
  assert.ok(doc.ok, JSON.stringify(doc.diagnostics));
  const before = doc.sketch.getX();
  assert.equal(solve(doc.sketch).success, false);
  doc.sketch.setX(before);
  const d = diagnose(doc.sketch, { settled: false, solidClaims: false });
  assert.equal(d.status, 'conflict');
  assert.equal(d.outOfReach.length, 1, JSON.stringify(d.outOfReach.map((r) => r.text)));
  assert.deepEqual(d.conflicts, [d.outOfReach[0].constraint]);
  assert.match(d.outOfReach[0].text,
    /^out of reach of the dimensions that drive it: 4\.79\d*mm is the least they reach here$/);
  doc.dispose();
});

test('a drawing meshed again is read on its meshes by a copy of its source', () => {
  // the drilled plate under a quarter of its load is solved on a mesh made again where the
  // first one folded (#510 S2): a page's worker reads the same text afresh, meshes it where the
  // page did (`meshedAt`, `meshAt`) and stands it where it solved, and reads what the page does
  const src = examples.source('drilled_plate').replace(/^P := 2kN$/m, 'P := 0.5kN');
  const page = Document.read(src);
  assert.ok(page.ok, JSON.stringify(page.diagnostics));
  assert.equal(page.sketch.meshedAt(), null);
  assert.ok(solve(page.sketch).success);
  const at = page.sketch.meshedAt();
  assert.ok(at !== null && at.length === page.sketch.getX().length);
  const worker = Document.read(src);
  worker.sketch.meshAt(at);
  worker.sketch.setX(page.sketch.getX());
  const [mine, theirs] = [page, worker].map((d) => d.scenarios()[0].answers[0]);
  assert.match(mine.text, /driven == 0\.6mm, held$/);
  assert.deepEqual(theirs, mine);
  assert.throws(() => worker.sketch.meshAt([1, 2, 3]));
  page.dispose();
  worker.dispose();
});

test('a document says where its scenarios fall and how the drawing moves under one', () => {
  // the shelf bracket's one scenario (#510): a mark for each of its four lines, every place the
  // core's and each mark's span the line as written; its answers read with its picture are the
  // answers read alone, and its frame is drawn — the tip moving the 1.5mm the row drives
  const src = examples.source('shelf_bracket');
  const doc = Document.read(src);
  assert.ok(doc.ok, JSON.stringify(doc.diagnostics));
  assert.ok(solve(doc.sketch).success);
  assert.deepEqual(doc.scenarioNames(), [{ name: 'shelf', extends: null }]);
  const marks = doc.scenarioMarks(0);
  assert.deepEqual(marks.map((m) => m.kind), ['fixed', 'load', 'requirement', 'requirement']);
  assert.deepEqual(marks.map((m) => src.slice(...m.span!).trim()),
    ['fixed foot', 'load arm w along: down', 'deflection(tip, along: down) == sag',
     'claim safety(bracket) >= 2']);
  const load = marks[1];
  assert.equal(load.at.length, load.dir.length);
  assert.ok(load.dir.every((d) => d[0] === 0 && d[1] === 0 && d[2] === -1), JSON.stringify(load));
  assert.equal(load.text, '600N');
  assert.deepEqual(doc.scenarioMarks(7), []);
  const alone = doc.scenarios();
  const read = doc.scenariosPictured(0);
  assert.deepEqual(read.scenarios, alone);
  const p = read.picture!;
  assert.equal(p.bodies.length, 1);
  assert.equal(p.bodies[0].kind, 'frame');
  assert.equal(p.bodies[0].rest.length, p.bodies[0].moved.length);
  assert.equal(p.bodies[0].size.length * 3, p.bodies[0].rest.length);
  assert.ok(p.largest >= 1.5 && p.scale >= 1, JSON.stringify({ ...p, bodies: [] }));
  assert.equal(doc.scenariosPictured(-1).picture, null);
  doc.dispose();
  const plain = Document.read('a := point hint((0, 0))\n');
  assert.deepEqual(plain.scenarioNames(), []);
  plain.dispose();
});

test('a solid that does not evaluate is refused with the core\'s reason, its neighbours meshed, and listed as not drawn', () => {
  // the triangle turned about `std.x`, which crosses it: the box once threw on the null face
  // table on every paint, and the page stopped drawing
  const src = [
    'use std', 'use std.solids', 'in std.front {', 'a := point hint((-0.4, 0))', 'b := point hint((0.28, -0.4))',
    'c := point hint((0.28, 0.38))', 'ab := line(a, b)', 'bc := line(b, c)', 'ca := line(c, a)', '}',
    'f0 := face(ab, bc, ca)', 'b0 := solid(std.solids.Revolution(f0, about: bc, to: 271))',
    'f1 := face(ab, bc, ca)', 'b1 := solid(std.solids.Revolution(f1, about: std.x))', '',
  ].join('\n');
  const doc = Document.read(src);
  assert.ok(doc.ok, JSON.stringify(doc.diagnostics));
  const at = (name: string) => objects(doc.sketch).find((o) => o.name === name)!.index;
  assert.ok(mesh(doc.sketch, at('b0'), 0).positions.length > 0);
  assert.throws(() => mesh(doc.sketch, at('b1'), 0), /`b1`: the revolution axis crosses the profile/);
  // and the page is told which object is not drawn, and why
  assert.deepEqual(unbuilt(doc.sketch),
    [{ solid: at('b1'), name: 'b1', reason: '`b1`: the revolution axis crosses the profile' }]);
});

test('a named component chain reaches the browser as the same swept mesh', () => {
  const src = [
    'unit mm', 'use std', 'use std.solids', 'use components.parts', 'in std.front {', 'O := point',
    'fix((0, 0)) O',
    'boss := components.parts.Box(O, x0: 0mm, y0: 0mm, x1: 10mm, y1: 20mm)', '}',
    'block := solid(std.solids.Prism(boss.profile, from: -8mm, to: 0))', '',
  ].join('\n');
  const doc = Document.read(src);
  const sides = 'ab := line(boss.a, boss.b)\nbc := line(boss.b, boss.c)\ncd := line(boss.c, boss.d)\n'
    + 'da := line(boss.d, boss.a)\n';
  const old = Document.read(src.replace('}\n', `${sides}}\n`).replace('boss.profile', 'face(ab, bc, cd, da)'));
  for (const d of [doc, old]) {
    assert.ok(d.ok, JSON.stringify(d.diagnostics));
    assert.ok(solve(d.sketch).success);
  }
  assert.deepEqual(mesh(doc.sketch, doc.solids()[0].index, 2e-3),
    mesh(old.sketch, old.solids()[0].index, 2e-3));
  const bad = Document.read('use std\nuse std.solids\nin std.front {\ntrail := line -> line\n}\nbad := solid(std.solids.Prism(trail, from: -8, to: 0))\n');
  assert.equal(bad.ok, false);
  assert.ok(bad.diagnostics.some((d) => d.message.includes('open chain')));
});

test('invalid solid exports surface the cores geometry diagnostic', async () => {
  const { readFileSync } = await import('node:fs');
  for (const file of ['08-invalid_face_bowtie.sv', '09-invalid_revolve_crossing.sv']) {
    const src = readFileSync(new URL(`../../../rust/gcs-core/tests/fixtures/solid_issue50/${file}`, import.meta.url), 'utf8');
    const doc = Document.read(src);
    assert.ok(doc.ok, 'geometry is checked after the solve');
    assert.ok(solve(doc.sketch).success);
    assert.throws(() => stl(doc.sketch, 0), /profile|axis/);
    assert.throws(() => glb(doc.sketch, 0), /profile|axis/);
    doc.dispose();
  }
});

test('a material reaches the binding in SI, with the solids made of it (#510 P3)', () => {
  const doc = Document.read([
    'unit in', 'use std', 'use std.solids',
    'steel := material(E: 200GPa, nu: 0.3, rho: 7850kg / 1m^3, yield: 250MPa)',
    'in std.top {', '  rim := radius(1in) circle(center: std.top.origin)',
    '  disc := solid(std.solids.Prism(face(rim), from: -0.25in, to: 0)) of steel', '}', ''].join('\n'));
  assert.ok(doc.ok);
  const [m] = materials(doc.sketch);
  assert.equal(m.name, 'steel');
  assert.ok(Math.abs(m.E! - 200e9) < 1e-3, `${m.E}`);
  assert.equal(m.nu, 0.3);
  assert.equal(m.text, 'steel: E 200GPa, nu 0.3, rho 7850kg/m^3, yield 250MPa, of disc');
  const disc = objects(doc.sketch).find((o) => o.name === 'disc')!;
  assert.deepEqual(m.solids, [disc.index]);
  doc.dispose();
});

test('the drawing exports as SVG, laid out by the core', () => {
  // **the core draws it**, so what the figure is made of is the core's test to write and
  // `gcs-cli/tests/cli.rs::output_writes_an_svg` writes it — over this same document, down to
  // the four sides and the four fillets.  Asserting them again here would be a second copy of
  // the drawing rules, in the layer that has no say in them.  What is *this* layer's to check
  // is the three things that are true of the binding and of nothing else: the text crosses the
  // ABI whole, the width argument reaches the core as a number, and a class set through a proxy
  // is in the sheet by the time the export resolves a stroke.
  //
  // The width read back is not an equality: `render` grows the page by whatever the callouts overhang, so what comes
  // back is never the width that was asked for
  const w = (t: string) => Number(/width="([\d.]+)"/.exec(t)![1]);
  const sk = examples.rectFillets();
  assert.ok(solve(sk).success);
  const out = io.svg(sk, 400);
  assert.ok(out.startsWith('<svg xmlns="http://www.w3.org/2000/svg"'), out.slice(0, 60));
  assert.ok(out.trimEnd().endsWith('</svg>'), 'the string arrived whole, not truncated');
  // the page width is what fixes `unit`, so everything drawn at a constant size follows it
  const wide = io.svg(sk, 1200);
  assert.ok(w(wide) > w(out) * 2.5, `${w(out)} against ${w(wide)}`);
  // and a class the sheet knows reaches the stroke: reference geometry exports dashed
  sk.lines[0].setClass('construction', true);
  assert.ok(io.svg(sk, 400).includes('stroke-dasharray="7 4"'));
  sk.dispose();
});

test('the registry the binding generates its classes from matches the kernels', () => {
  const reg = C.REGISTRY();
  assert.equal(reg.kernels.length, core().gcs_kernel_count());
  assert.equal(reg.types.length, Object.keys(C.CONSTRAINT_TYPES).length);
  for (const t of reg.types) {
    // -1 means the kernel belongs to the curve *definition* rather than to the type: two curve
    // families read different numbers of coordinates, so they cannot share one — and a spline's
    // length is built at its spline's count, an envelope contact at its source's and its motion's,
    // a point on a meshing at its flanks' and its motion's (#283), and a motion's twist read at
    // its motion's and a contact with a body traced in space at its body's (#326), and a rate of
    // a contact at its source's (#365), and a frame's deflection and an equation of integrals at
    // its structure's (#510 S1, §6.25).  Every other type names a static kernel, and must.
    if (t.kernel === -1) {
      // exactly the kinds with a curve, an envelope, a meshing, a motion, a traced or a carrier
      // slot, the spline's length, an energy's stationarity and a least's rows (#74)
      const built = C.CONSTRAINT_TYPES[t.name].spec
        .some(([, k]) => k === 'curve' || k === 'envelope' || k === 'meshing' || k === 'motion'
          || k === 'traced' || k === 'carrier');
      assert.ok(built || t.name === 'SplineLength' || t.name === 'Stationary'
        || t.name === 'Least'
        || t.name === 'Deflection' || t.name === 'Integral',
      `${t.name} has no static kernel`);
    } else {
      assert.ok(t.kernel >= 0 && t.kernel < reg.kernels.length, t.name);
    }
    assert.equal(C.CONSTRAINT_TYPES[t.name].kernelId, t.kernel);
  }
});

/* -- dimension expressions ----------------------------------------------------- */

/** Three free segments, each dimensioned by the text given. */
function threeDims(texts: [string, string, string]): { sk: Sketch; cs: Constraint[] } {
  const sk = new Sketch();
  const cs = texts.map((t, i) => {
    const a = sk.point(10 * i, 0), b = sk.point(10 * i + 5, 0);
    const c = new C.Distance(a, b, t);
    sk.add(c);
    return c;
  });
  return { sk, cs };
}

test('dimensions written as expressions are evaluated', () => {
  const { sk, cs } = threeDims(['sin(30) * 4', '2 * 3', '8 / 2']);
  assert.ok(Math.abs(num(cs[0].d) - 2) < 1e-12);
  assert.equal(num(cs[1].d), 6);
  assert.equal(num(cs[2].d), 4);
  assert.equal(cs[1].expr('d'), '2 * 3');
  assert.equal(cs[1].describe(), 'P2 distance(2 * 3 = 6) P3');
  const items = expressions(sk);
  assert.deepEqual(items.map((it) => it.id), cs.map((c) => c.id));
  assert.ok(items.every((it) => it.error === null && it.deps.length === 0));
  // the solver sees the numbers
  assert.ok(solve(sk).success);
  const [p, q] = cs[1].entities() as [import('../core/model.js').Point, import('../core/model.js').Point];
  assert.ok(Math.abs(Math.hypot(p.x.value - q.x.value, p.y.value - q.y.value) - 6) < 1e-9);
});

test('a dimension read in terms of an unknown is tied to the others reading it', () => {
  const { sk, cs } = threeDims(['3', 'w * 2', 'w * 2 + 1']);
  assert.equal(expressions(sk).filter((it) => it.error).length, 0);
  assert.deepEqual(expressions(sk).map((it) => it.free), [['w'], ['w']]);
  // text that does not parse is refused and changes nothing; an expression defines nothing
  assert.throws(() => cs[0].setDimension('d', '1 +'));
  assert.throws(() => cs[0].setDimension('d', 'w := 5'));
  assert.equal(cs[0].d, 3);
  // a free name used in a way an affine form cannot hold is kept, and says why
  assert.match(cs[0].setDimension('d', 'q * q') ?? '', /`q` is free/);
  assert.equal(cs[0].d, 3);
  // angles are written in degrees — as text at construction too, where a bare number is a
  // constant under the same rule (what the Dimension tool sends)
  const sk2 = new Sketch();
  const l1 = sk2.lineXY(0, 0, 10, 0), l2 = sk2.lineXY(0, 0, 10, 5);
  const ang = new C.Angle(l1, l2, '30');
  sk2.add(ang);
  assert.ok(Math.abs(num(ang.theta) - Math.PI / 6) < 1e-12);
  assert.equal(ang.expr('theta'), null);
  ang.setDimension('theta', '15 * 2');
  assert.ok(Math.abs(num(ang.theta) - Math.PI / 6) < 1e-12);
  assert.equal(expressions(sk2)[0].value, 30);
  sk.dispose();
  sk2.dispose();
});

test('expressions round-trip through the document and survive a rebuild', () => {
  const { sk, cs } = threeDims(['1 + 2', '3 * 2', '6 + 1']);
  const sk2 = io.loads(dumps(sk));
  assert.equal(dumps(sk2), dumps(sk));
  assert.equal(sk2.constraints[1].expr('d'), '3 * 2');
  assert.equal(sk2.constraints[1].d, 6);
  const sk3 = io.without(sk, [], [cs[0]]);
  assert.equal(sk3.constraints[0].d, 6);
  assert.equal(expressions(sk3)[0].error, null);
  // the callout carries the expression itself, not what it came to
  const texts = callouts(sk, 1).items.map((k) => k.text);
  assert.deepEqual(texts, ['1 + 2', '3 * 2', '6 + 1']);
  sk.dispose();
  sk2.dispose();
  sk3.dispose();
});

test('an energy is told what its stationary curve is', () => {
  // the hanging rope (#121): its verdict comes from the core, by the statement's constraint, with
  // whether it is what the statement asked for — what the program panel's wash reads
  const sk = examples.build('catenary');
  assert.ok(solve(sk).success);
  const d = diagnose(sk);
  assert.equal(d.extrema.length, 1);
  const [x] = d.extrema;
  assert.equal(x.verdict, 'minimum');
  assert.ok(x.asked);
  assert.ok(io.describe(x.constraint).endsWith(' minimizes integral(p.y over p)'), io.describe(x.constraint));
  // the rope's shape is solved inside it and its length is held, so the energy compiles no row:
  // the binding asks the core, not a table
  assert.equal(x.constraint.nResiduals, 0);
  sk.dispose();
});

test('a least that is not told to be one is met, and not passed for one', () => {
  // `M` moves `L` at neither first nor second order here, so its freedom is kept and said
  const doc = Document.read(`unit mm
use std
param L: Length hint(18)
param M: Length hint(65)
least L
in std.front {
  a := fix((-30, 0)) point
  b := fix((30, 0)) point
  o := fix((22.5, 0)) point
  p := point hint((39, 5))
  u := line(a, p)
  v := line(p, b)
  length(M) u
  length(80mm - M) v
  w := line(o, p)
  length(L) w
}
`);
  assert.ok(solve(doc.sketch).success);
  const d = diagnose(doc.sketch);
  assert.equal(d.dof, 1);
  assert.deepEqual(d.leasts.map((x) => [x.met, x.told]), [[true, false]]);
  assert.match(d.leasts[0].text, /it may not be the least near where it is drawn$/);
  doc.dispose();
});

test('a least is met, said in the core\'s words, and kept by a drag', () => {
  // the shortest ladder over a wall (#74): `least L` takes its one freedom
  const sk = examples.build('shortest_ladder');
  assert.ok(solve(sk).success);
  const d = diagnose(sk);
  assert.equal(d.dof, 0);
  assert.equal(d.leasts.length, 1);
  assert.ok(d.leasts[0].met && d.leasts[0].told);
  assert.equal(io.describe(d.leasts[0].constraint), 'least L');
  assert.equal(d.leasts[0].text, 'least L: 4.99433m, least near where it is drawn');
  // its foot does not follow the pointer: anywhere else the ladder is longer
  const foot = sk.points.find((p) => Math.abs(p.x.value - 3.10488) < 1e-4 && Math.abs(p.y.value) < 1e-6)!;
  assert.ok(foot, 'the ladder stands on the ground');
  const drag = new PlanDrag(sk, foot, foot.x.value, foot.y.value);
  drag.move(4.2, 0);
  drag.end();
  assert.ok(Math.abs(foot.x.value - 3.104881262361839) < 1e-4, `${foot.x.value}`);
  sk.dispose();
});

test("a claim of a curve's points comes with its verdict and its place", () => {
  const head = 'unit mm\nuse std\nin std.front {\n  a := fix((0, 0)) point\n  b := fix((40, 0)) point\n'
    + '  l := line(a, b)\n}\n';
  const told = (claim: string) => {
    const doc = Document.read(`${head}${claim}\n`);
    assert.ok(solve(doc.sketch).success);
    const d = diagnose(doc.sketch);
    assert.equal(d.claimsAlong.length, 1);
    return { d, c: d.claimsAlong[0] };
  };
  const held = told('claim every q in l: q distance(<= 41mm) a');
  assert.equal(held.c.holds, true);
  assert.deepEqual(held.d.claimsTheorem, [held.c.constraint]);
  const broken = told('claim every q in l: q distance(<= 39mm) a');
  assert.equal(broken.c.holds, false);
  assert.deepEqual(broken.d.claimsViolated, [broken.c.constraint]);
  assert.ok(Math.abs(broken.c.past! - 1) < 1e-6 && Math.abs(broken.c.point![0] - 40) < 1e-6);
});

test('a bound claimed is judged as it is written, along a parameter too', () => {
  const doc = Document.read('unit mm\nuse std\nparam t: Angle over (0deg, 180deg)\nin std.front {\n'
    + '  o := fix((0, 0)) point\n  e := fix((5, 0)) point\n  p := point hint((10, 0))\n'
    + '  datum := line(o, e)\n  arm := line(o, p)\n}\nlength(10) arm\ndatum angle(t) arm\n'
    + 'claim o distance(<= 10) p\nclaim length(<= 9) arm\n'
    + 'claim every t: e distance(<= 15) p\nclaim every t: e distance(>= 6) p\n');
  assert.ok(solve(doc.sketch).success);
  const d = diagnose(doc.sketch);
  assert.equal(d.claimsTheorem.length, 1);
  assert.deepEqual(d.claimsOver.map((c) => c.holds), [true, false]);
  assert.equal(d.claimsViolated.length, 2);
  assert.equal(d.claimsViolated[1].id, d.claimsOver[1].constraint.id);
});

test('a drag of a least along a curve is met in full where it is let go', async () => {
  const { readFileSync } = await import('node:fs');
  const at = new URL('../../../rust/examples/generation/flattest_stride.sv', import.meta.url);
  const doc = Document.read(readFileSync(at, 'utf8').replace('  fix((0, 0)) axle\n', ''));
  const sk = doc.sketch;
  assert.ok(solve(sk).success);
  const [eps, was] = [() => diagnose(sk).leasts[0], diagnose(sk).leasts[0]];
  assert.ok(was.told);
  const axle = doc.map.entities.find((e) => e.name === 'axle')!;
  const p = sk.points[axle.index];
  const drag = new PlanDrag(sk, p, p.x.value, p.y.value);
  const [x, y] = [p.x.value + 3, p.y.value - 2];
  assert.ok(drag.move(x, y).success);
  drag.settle();
  assert.ok(Math.hypot(p.x.value - x, p.y.value - y) < 1e-5);
  assert.equal(eps().text, was.text);
  assert.ok(eps().told);
  drag.settle();                                    // once: a second is nothing
  sk.dispose();
});

test('a claim reads as one, and a claimed dimension is drawn as a reference dimension', () => {
  // what the app puts in a constraint row and on a callout comes from the core, so both
  // bindings say the same thing about a claim and neither has a rule of its own
  const sk = examples.peaucellier();
  assert.ok(solve(sk).success);
  const claim = sk.userConstraints().find((c) => c.claim)!;
  assert.ok(claim, 'peaucellier ends on a claim');
  assert.ok(io.describe(claim).startsWith('claim '), io.describe(claim));

  const d = diagnose(sk);
  assert.deepEqual(d.claimsTheorem, [claim], 'the straight line is a theorem');
  assert.equal(d.claimsViolated.length + d.claimsConsuming.length, 0);
  // and the claim is none of the ordinary readings, which is what lets the row say only its own
  assert.equal(d.over.length, 0);
  assert.ok(!d.implied.includes(claim));

  // a claimed dimension draws in parentheses; pythagoras is the case that has one
  const py = examples.pythagoras(30, 40);
  assert.ok(solve(py).success);
  const cc = py.userConstraints().find((c) => c.claim)!;
  const k = callouts(py, 1).items.find((it) => it.id === cc.id)!;
  assert.ok(k, 'the claimed hypotenuse is drawn');
  assert.ok(k.text.startsWith('(') && k.text.endsWith(')'), k.text);
});

test('a number with limits is drawn with them, and a claim of it is as drawn only (#1898)', () => {
  const src = (tol: string): string => `unit mm
use std
in std.front {
  o := fix((0mm, 0mm)) point
  p := point
  o distance(20mm${tol}, along: u) p
  o distance(0mm, along: v) p
  claim o distance(19mm, along: u) p
}
`;
  for (const [tol, drawn] of [['', '20mm'], [' +/- 0.1mm', '20mm \u00b10.1mm']]) {
    const { sketch } = Document.read(src(tol));
    assert.ok(solve(sketch).success);
    assert.equal(diagnose(sketch).claimsAsDrawnOnly, tol !== '');
    const texts = callouts(sketch, 1).items.map((it) => it.text);
    assert.ok(texts.includes(drawn), texts.join());
  }
});

test('pythagoras drawn with expressions holds, and stays true when a leg is edited', () => {
  // four a×b right triangles in a square of side a + b leave a square whose side is *claimed*
  // to be `c = hypot(a, b)`: judged a theorem, and still one after a leg is edited
  const check = (a: number, b: number): void => {
    const sk = examples.pythagoras(a, b);
    assert.ok(solve(sk).success);
    const c = Math.hypot(a, b);
    for (const ln of sk.lines.slice(-4)) {             // the hypotenuses are the inner square
      assert.ok(Math.abs(Math.hypot(ln.p1.x.value - ln.p2.x.value, ln.p1.y.value - ln.p2.y.value) - c) < 1e-6);
    }
    const cc = sk.constraints.find((k) => k.claim)!;
    assert.ok(Math.abs(num(cc.d) - c) < 1e-9);
    assert.ok(cc.claim, 'the hypotenuse is stated as a claim');
    const d = diagnose(sk);
    assert.equal(d.dof, 0);
    assert.equal(d.nRedundant, 0);
    assert.deepEqual(d.claimsTheorem, [cc]);
    assert.equal(d.claimsViolated.length + d.claimsConsuming.length, 0);
    assert.equal(d.violated.length, 0);
    assert.equal(d.conflicts?.length ?? 0, 0);
    sk.dispose();
  };
  // the legs are the document's inputs
  check(30, 40);
  check(50, 40);
});

/* -- parametric curves --------------------------------------------------------- */

function wave(n = 6): { sk: Sketch; sp: Spline } {
  const sk = new Sketch();
  const ctrl = Array.from({ length: n }, (_, i) => sk.point(i * 10, i % 2 ? 12 : 0));
  const sp = sk.spline(ctrl);
  assert.ok(sp, 'six control points make a cubic');
  return { sk, sp: sp! };
}

test('a spline is a control polygon of ordinary points', () => {
  const { sk, sp } = wave();
  assert.deepEqual(sp.ctrl.map((p) => p.index), sk.points.map((p) => p.index));
  assert.deepEqual(sp.knots, [0, 0, 0, 0, 1, 2, 3, 3, 3, 3]);
  assert.deepEqual(sp.domain, [0, 3]);
  // a clamped curve starts at its first control point and ends at its last
  for (const [t, p] of [[0, sk.points[0]], [3, sk.points[5]]] as [number, Point][]) {
    const [x, y] = sp.pointAt(t);
    assert.ok(Math.abs(x - p.x.value) < 1e-12 && Math.abs(y - p.y.value) < 1e-12);
  }
  sk.dispose();
});

test('too few control points is not a curve', () => {
  const sk = new Sketch();
  assert.equal(sk.spline([sk.point(0, 0), sk.point(1, 1), sk.point(2, 0)]), null);
  assert.equal(sk.splines.length, 0);
  sk.dispose();
});

test('the polyline the core hands over lands on the curve and follows the zoom', () => {
  const { sk, sp } = wave();
  const coarse = sp.polyline(1), fine = sp.polyline(0.01);
  assert.ok(fine.length > coarse.length);
  for (const [x, y] of fine) assert.ok(sp.closest(x, y).distance < 1e-6);
  sk.dispose();
});

test('a curve contact owns one unknown, reads as a number and cannot be written', () => {
  const { sk, sp } = wave();
  const p = sk.point(21, 30);
  const before = sk.params.length;
  const c = new C.PointOnSpline(p, sp);
  sk.add(c);
  assert.equal(sk.params.length, before + 1);
  assert.equal(typeof c.t, 'number');
  // no setter: the solver moves a curve parameter, nobody states one
  assert.throws(() => { (c as unknown as { t: number }).t = 0.5; }, TypeError);
  sk.dispose();
});

test('a point is pulled onto the curve and a line is made tangent to it', () => {
  const { sk, sp } = wave();
  for (const q of sp.ctrl) { q.x.fixed = true; q.y.fixed = true; }
  const p = sk.point(21, 30);
  sk.add(new C.PointOnSpline(p, sp));
  assert.ok(solve(sk).success);
  assert.ok(sp.closest(p.x.value, p.y.value).distance < 1e-9);

  // what tangency *means* is checked in the Rust test, where the kernel lives; here the point is
  // that the binding reaches it — the core says the constraint holds, and the contact the proxy
  // hands back is a real point of the curve
  const ln = sk.line(sk.point(0, -20), sk.point(50, -20));
  const c = new C.SplineTangentLine(sp, ln);
  sk.add(c);
  assert.ok(solve(sk).success);
  assert.ok(allSatisfied(sk));
  const [cx, cy] = sp.pointAt(c.t as number);
  assert.ok(sp.closest(cx, cy).distance < 1e-9);
  sk.dispose();
});

test('a contact settles on the drawn curve, not on the polynomial past its end', () => {
  const sk = new Sketch();
  const ctrl = ([[0, 0], [0, 10], [10, 10], [10, 0]] as [number, number][])
    .map(([x, y]) => sk.point(x, y));
  const sp = sk.spline(ctrl)!;
  for (const q of sp.ctrl) { q.x.fixed = true; q.y.fixed = true; }
  const ln = sk.line(sk.point(-6, 0), sk.point(-6, 10));
  const c = new C.SplineTangentLine(sp, ln);
  sk.add(c);
  assert.ok(solve(sk).success);
  const [t0, t1] = sp.domain;
  assert.ok((c.t as number) >= t0 - 1e-12 && (c.t as number) <= t1 + 1e-12, `t = ${c.t}`);
  sk.dispose();
});

test('a document keeps its curves and where they are touched', () => {
  const { sk, sp } = wave(7);
  const p = sk.point(21, 30);
  const c = new C.PointOnSpline(p, sp);
  sk.add(c);
  assert.ok(solve(sk).success);
  const text = dumps(sk);
  const back = io.loads(text);
  assert.equal(back.splines.length, 1);
  assert.deepEqual(back.splines[0].knots, sp.knots);
  const c2 = back.constraints.find((k) => k.typeName === 'PointOnSpline')!;
  assert.ok(Math.abs((c2.t as number) - (c.t as number)) < 1e-12);
  assert.equal(dumps(back), text);
  sk.dispose();
  back.dispose();
});

test('dragging a point along a curve carries it across a knot', () => {
  const { sk, sp } = wave(7);
  for (const q of sp.ctrl) { q.x.fixed = true; q.y.fixed = true; }
  const p = sk.point(2, 4);
  const c = new C.PointOnSpline(p, sp);
  sk.add(c);
  assert.ok(solve(sk).success);
  const first = Math.floor(c.t as number);
  const [, t1] = sp.domain;
  const far = sp.pointAt(t1 - 0.2);
  const d = new Drag(sk, p, p.x.value, p.y.value);
  d.move(far[0], far[1]);
  d.end();
  assert.ok(Math.floor(c.t as number) > first, `the contact never left span ${first}`);
  assert.ok(sp.closest(p.x.value, p.y.value).distance < 1e-6);
  sk.dispose();
});

test('deleting a control point shortens the curve instead of deleting it', () => {
  const { sk, sp } = wave(7);
  const out = io.without(sk, [sp.ctrl[3]]);
  assert.equal(out.splines.length, 1);
  assert.equal(out.splines[0].ctrl.length, 6);
  sk.dispose();
  out.dispose();
});

// that the curve does not move, that a fit passes through its points and what any of it costs
// in degrees of freedom are Rust tests, where the kernels are; these check the binding reaches
test('the binding can insert a control point', () => {
  const { sk, sp } = wave(6);
  const [t0, t1] = sp.domain;
  const made = sp.insertControl(t0 + (t1 - t0) * 0.4);
  assert.ok(made);
  assert.ok(sp.ctrl.includes(made!));
  assert.equal(sp.ctrl.length, 7);
  assert.equal(sp.insertControl(NaN), null);
  sk.dispose();
});

test('the binding can fit a curve through points, and hold it to them', () => {
  const pts: [number, number][] = [[0, 0], [10, 20], [30, 5], [50, 25], [70, 0]];
  const sk = new Sketch();
  assert.ok(sk.splineThrough(pts));
  assert.equal(sk.userConstraints().length, 0, 'nothing held, nothing said');
  assert.equal(sk.splineThrough(pts.slice(0, 3)), null);

  const held = new Sketch();
  const on = pts.map(([x, y]) => held.point(x, y));
  assert.ok(held.splineThrough(pts, on));
  assert.equal(held.userConstraints().length, pts.length, 'the hold list arrived');
  sk.dispose();
  held.dispose();
});

test('a dimension written as a mixed fraction keeps the way it was written', () => {
  // the number is for the graph and the text is for the drawing; what the language accepts is
  // the core's business, this is that the binding reaches it and both halves come back
  const sk = examples.rectFillets();
  const d = sk.constraints.find((c) => c.typeName === 'Distance')!;
  assert.equal(d.setDimension('d', '30 1/8'), null);
  assert.ok(Math.abs(num(d.d) - 30.125) < 1e-12);
  assert.equal(d.expr('d'), '30 1/8', 'the fraction was collapsed to its value');
  assert.ok(solve(sk).success);
  // and it reaches the drawing, which is the point of keeping it
  assert.ok(callouts(sk, 0.1).items.some((k) => k.text === '30 1/8'));

  assert.throws(() => d.setDimension('d', '3 1/0'));
  sk.dispose();
});

test('a circle against a curve is a curvature constraint', () => {
  const { sk, sp } = wave(6);
  for (const q of sp.ctrl) { q.x.fixed = true; q.y.fixed = true; }
  const o = sk.point(24, 30);
  const circle = sk.circle(o, 9);
  const c = new C.SplineCurvature(sp, circle);
  sk.add(c);
  assert.ok(solve(sk).success);
  assert.ok(allSatisfied(sk));
  // it ends up the curve's own circle there: touching, at the radius it now has
  const { p } = sp.eval(c.t as number);
  const r = Math.abs(circle.radius.value);
  assert.ok(Math.abs(Math.hypot(o.x.value - p[0], o.y.value - p[1]) - r) < 1e-6 * r);
  sk.dispose();
});

/** Points drawn in a front plane of their own: what a run, a rise or a level reads its axes off
 *  (`docs/ordinate-plan.md`) — a 2D sketch with no plane has none to name. */
function drawnInFront(sk: Sketch, ...pts: Point[]): Plane {
  const f = sk.plane([1, 0, 0], [0, 0, 1]);
  for (const p of pts) p.plane = f;
  return f;
}

test('two points can be levelled without a line between them', () => {
  const sk = new Sketch();
  const a = sk.point(0, 0), b = sk.point(10, 4), c = sk.point(3, 9);
  drawnInFront(sk, a, b, c);
  a.x.fixed = true;
  a.y.fixed = true;
  // level along the view's `v`, `a level(v) b`, and along its `u`, `a level(u) c`; the
  // core reads the axis off the view the two are drawn in
  sk.add(new C.Level(a, b, null, 'v'), new C.Level(a, c, null, 'u'));
  assert.ok(solve(sk).success);
  assert.ok(Math.abs(b.y.value - a.y.value) < 1e-9);
  assert.ok(Math.abs(c.x.value - a.x.value) < 1e-9);
  // and it is the same statement either way round, so a duplicate is caught
  assert.ok(C.sameConstraint(new C.Level(a, b, null, 'v'), new C.Level(b, a, null, 'v')));
  sk.dispose();
});

test('the run and the rise between two points are dimensions of their own', () => {
  const sk = new Sketch();
  const a = sk.point(0, 0), b = sk.point(10, 4);
  drawnInFront(sk, a, b);
  a.x.fixed = true;
  a.y.fixed = true;
  sk.add(new C.Ordinate(a, b, null, 30, 'u'), new C.Ordinate(a, b, null, -5, 'v'));
  assert.ok(solve(sk).success);
  assert.ok(Math.abs(b.x.value - 30) < 1e-9, `x ${b.x.value}`);
  assert.ok(Math.abs(b.y.value + 5) < 1e-9, `y ${b.y.value}`);
  // signed from the first point to the second, so the pair does not commute
  assert.ok(!C.sameConstraint(new C.Ordinate(a, b, null, 30, 'u'),
                              new C.Ordinate(b, a, null, 30, 'u')));
  // and which of the three a callout states comes from where it is put
  assert.equal(pairDimension([0, 0], [40, 40], [-10, 50]), 'length');
  assert.equal(pairDimension([0, 0], [40, 40], [20, 60]), 'run');
  assert.equal(pairDimension([0, 0], [40, 40], [60, 20]), 'rise');
  sk.dispose();
});

test('a name nothing defines is a free variable that ties the dimensions reading it', () => {
  // an unknown the solver moves, not a number: the two dimensions are tied to each other and
  // what they come to is one degree of freedom nobody stated
  const sk = new Sketch();
  const a = sk.point(0, 0, true), b = sk.point(30, 0);
  const c = sk.point(0, 10, true), d = sk.point(12, 10);
  const d1 = new C.Distance(a, b, 'q');
  const d2 = new C.Distance(c, d, 'q / 2');
  sk.add(d1);
  sk.add(d2);
  const items = expressions(sk);
  assert.deepEqual(items.map((it) => it.error), [null, null]);
  assert.deepEqual(items.map((it) => it.free), [['q'], ['q']]);
  assert.ok(solve(sk).success);
  const len = (p: Point, q: Point) => Math.hypot(q.x.value - p.x.value, q.y.value - p.y.value);
  assert.ok(Math.abs(len(c, d) - len(a, b) / 2) < 1e-6, `${len(a, b)} ${len(c, d)}`);
  // the drawing carries what was written; the list adds where it stands, marked as free
  assert.equal(callouts(sk, 1).items[0].text, 'q');
  assert.match(d1.describe(), /\(free\)/);
  // one degree of freedom more than the same drawing with the numbers stated
  const open = diagnose(sk).dof;
  d1.d = 20;
  d2.d = 10;
  assert.equal(diagnose(sk).dof, open - 1);
  // a free name can be scaled and offset and no more
  assert.match(d1.setDimension('d', 'sin(q)') ?? '', /`q` is free/);
  sk.dispose();
});

/* -- the ellipse: a library component, traced as a curve ------------------------------------ */

test('an ellipse is a curve of the library, and a point solves onto its rim', () => {
  const d = Document.read(
    'use std\nuse std.solids\nuse std.shapes\n'
    + 'in std.front {\no := point\nfix((10, 5)) o\np := point hint((11, 9))\n}\n'
    + 'e := trace(std.shapes.Ellipse(o, a: 8, b: 3, tilt: 0deg).p over u in (0, 360))\np in e hint(t: 80)\n');
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  const sk = d.sketch;
  assert.equal(sk.curves.length, 1);
  assert.equal(sk.constraints.filter((k) => k.typeName === 'PointOnCurve').length, 1);
  assert.ok(solve(sk).success);
  // about its centre the rim satisfies (x/a)² + (y/b)² = 1
  const p = d.entity('p') as Point;
  const [x, y] = [p.x.value - 10, p.y.value - 5];
  assert.ok(Math.abs((x / 8) ** 2 + (y / 3) ** 2 - 1) < 1e-6, `${x}, ${y}`);
  // the rim is what a click picks, and the inside is empty space
  assert.equal(sk.pick(10, 8.02, 0.2), sk.curves[0]);
  assert.equal(sk.pick(12, 5.8, 0.2), null);
  d.dispose();
});

/* -- planes: two axes and a place, membership, and projection between them ---------------- */

const near3 = (got: readonly number[], want: readonly number[], what: string): void => {
  for (let i = 0; i < 3; i++) {
    assert.ok(Math.abs(got[i] - want[i]) < 1e-12, `${what}: ${got} is not ${want}`);
  }
};

test('coordinates in a plane cross the ABI and round-trip as ordinary constraints', () => {
  const sk = new Sketch();
  const f = sk.plane([1, 0, 0], [0, 0, 1]);
  const p = sk.point(100, -200);
  p.plane = f;
  // an ordinate from the plane's origin along its own axes: the point's coordinates
  sk.add(new C.Ordinate(f.origin, p, null, -5, 'u'), new C.Ordinate(f.origin, p, null, 2, 'v'));
  assert.ok(solve(sk).success);
  assert.ok(Math.hypot(p.x.value + 5, p.y.value - 2) < 1e-6, `${p.x.value}, ${p.y.value}`);
  const back = io.loads(dumps(sk));
  assert.equal(back.constraints.filter(c => c.typeName === 'Ordinate').length, 2);
  assert.ok(allSatisfied(back));
  sk.dispose();
  back.dispose();
});

test('a plane faces the way two directions say, and a point may be drawn in it', () => {
  const sk = new Sketch();
  const pl = sk.plane([2, 0, 0], [1, 1, 0]);    // orthonormalised on the way in
  near3(pl.basis.u, [1, 0, 0], 'u');
  near3(pl.basis.v, [0, 1, 0], 'v');
  // its one point is its origin, drawn in it
  assert.ok(pl.origin instanceof Point);
  assert.equal(pl.origin.plane, pl);
  assert.equal(sk.userConstraints().length, 0, 'its axes\' intrinsics are nothing the user said');
  assert.throws(() => sk.plane([1, 0, 0], [2, 0, 0]), /span/);
  assert.equal(sk.planes.length, 1, 'and a refused one is not there');
  // membership is the core's: set, read back, and cleared
  const p = sk.point(12, 9);
  assert.equal(p.plane, null);
  p.plane = pl;
  assert.equal(p.plane, pl);
  // the document carries the basis and the membership
  const back = io.loads(dumps(sk));
  assert.equal(back.planes.length, 1);
  near3(back.planes[0].basis.v, [0, 1, 0], 'v after the round trip');
  assert.equal(back.points[p.index].plane, back.planes[0]);
  p.plane = null;
  assert.equal(p.plane, null);
  sk.dispose();
  back.dispose();
});

test('a projection binds over two points, and the core fills in their views', () => {
  const sk = new Sketch();
  // the front plane and the top, both through the origin
  const front = sk.plane([1, 0, 0], [0, 0, 1]);
  const top = sk.plane([1, 0, 0], [0, 1, 0]);
  const a = sk.point(30, 40);
  a.plane = front;
  const b = sk.point(30, 20);
  b.plane = top;
  const c = new C.Project(a, b);
  assert.deepEqual(c.entities(), [a, b], 'unbound, the plane slots are nothing yet');
  sk.add(c);
  assert.equal(c.pa, front, 'the core read a\'s view off a');
  assert.equal(c.pb, top);
  assert.deepEqual(c.entities(), [a, b, front, top]);
  // one row: the two images share their width across the fold, so moving one moves the other
  a.fix();
  a.x.value = 45;
  assert.ok(solve(sk).success);
  assert.ok(Math.abs(b.x.value - 45) < 1e-6, `b followed to ${b.x.value}`);
  // a refusal is the core's words, and adds nothing
  const n = sk.constraints.length;
  const a2 = sk.point(5, 5);
  a2.plane = front;
  assert.throws(() => sk.add(new C.Project(a, a2)), /itself/);
  assert.throws(() => sk.add(new C.Project(a, sk.point(9, 9))), /on no plane/);
  assert.equal(sk.constraints.length, n);
  // the document keeps the projection with both views in it
  const back = io.loads(dumps(sk));
  const again = back.constraints.find((k) => k.typeName === 'Project')!;
  assert.ok(again, 'the projection round-tripped');
  assert.equal(again.entities().length, 4);
  sk.dispose();
  back.dispose();
});

test('the overview folds the views into the box, and is flat looked at square on', () => {
  const sk = new Sketch();
  const front = sk.plane([1, 0, 0], [0, 0, 1]);
  const top = sk.plane([1, 0, 0], [0, 1, 0]);
  // one edge of the object: two corners, each drawn in both views and tied by `project`, with
  // the edge itself drawn in each — which is what makes it an edge of the solid and not a ray
  const af = sk.point(30, 40), bf = sk.point(60, 90);
  const atop = sk.point(30, 20), btop = sk.point(60, 20);
  for (const p of [af, bf]) p.plane = front;
  for (const p of [atop, btop]) p.plane = top;
  const lf = sk.line(af, bf);
  sk.line(atop, btop);
  sk.add(new C.Project(af, atop), new C.Project(bf, btop));

  // the front plane's viewer stands at −y: bearing −90° at no elevation, where the screen axes
  // are the front's own, so the front view comes out at the coordinates it was drawn in
  const s = overview(sk, 1, -Math.PI / 2, 0);
  const parts = (p: string): typeof s.items => s.items.filter((it) => it.part === p);
  assert.equal(parts('face').length, 2, 'one pane per view');
  assert.equal(parts('drawn').length, 2, "each view's own edge, standing on its plane");
  assert.equal(parts('solid').length, 1, 'and the object between them');
  assert.equal(parts('solid')[0].pts.length, 2, 'the polyline is paired up, not flat');

  const drawn = s.items.find((it) => it.part === 'drawn' && it.kind === 'line'
                                     && it.index === sk.lines.indexOf(lf));
  assert.ok(drawn, 'the front view names the line it is drawn from');
  assert.deepEqual(drawn.pts.map((p) => p.map((n) => Math.round(n * 1e9) / 1e9)),
                   [[30, 40], [60, 90]]);
  // and the bounds are the scene's own, which is what a fit in the box wants
  const xs = s.items.flatMap((it) => it.pts.map((p) => p[0]));
  assert.ok(Math.abs(s.bounds[0] - Math.min(...xs)) < 1e-9, `${s.bounds} against ${xs}`);
  assert.ok(Math.abs(s.bounds[2] - Math.max(...xs)) < 1e-9);
  sk.dispose();
});

test('a face, its solid and the body rule are written through the edit API by name', () => {
  const d = Document.read('use std\nuse std.solids\nin std.front {\na := point hint((0, 0))\n'
                          + 'b := point hint((60, 0))\nc := point hint((60, 40))\n'
                          + 'd := point hint((0, 40))\nab := line(a, b)\nbc := line(b, c)\n'
                          + 'cd := line(c, d)\nda := line(d, a)\no := point hint((30, 20))\n'
                          + 'hole := circle(center: o) hint(r: 5)\n}\n');
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  const face = d.addFace(['ab', 'bc', 'cd', 'da']);
  assert.equal(face.kind, 'structural');
  assert.deepEqual(face.names, ['f0']);
  assert.ok(face.text.endsWith('f0 := face(ab, bc, cd, da)\n'), face.text);
  const withFace = Document.read(face.text);
  const solid = withFace.addSolid({ face: 'f0', depth: '8' });
  assert.deepEqual(solid.names, ['b0']);
  assert.ok(solid.text.endsWith('b0 := solid(std.solids.Prism(f0, from: -8, to: 0))\n'), solid.text);
  const withSolid = Document.read(solid.text);
  assert.ok(withSolid.ok, JSON.stringify(withSolid.diagnostics));
  assert.deepEqual(withSolid.solids().map((s) => s.name), ['b0']);
  const hf = Document.read(withSolid.addFace(['hole'], [], 'hf').text);
  const made = hf.addSolid({ face: 'hf', through: 'b0', name: 'bore' });
  assert.equal(made.refused, null);
  const bore = Document.read(made.text);
  const cut = bore.addBodyWord('cut', ['bore'], 'b0');
  assert.equal(cut.refused, null);
  assert.ok(cut.text.endsWith('bore cut b0\n'), cut.text);
  assert.ok(Document.read(cut.text).ok);
  // refused with the cause, the text untouched: a mixture, and what the elaborator refuses
  assert.ok(withFace.addSolid({ face: 'f0', depth: '8', about: 'da' }).refused);
  assert.ok(withFace.addSolid({ face: 'nothing', depth: '8' }).refused);
  assert.ok(bore.addBodyWord('cut', ['b0'], 'b0').refused);
});

test('a Boolean is previewed by the core before it is written, and written as one splice', () => {
  const d = Document.read('use std\nuse std.solids\nin std.front {\na := point\nb := point\nc := point\n'
                          + 'k := point\nab := line(a, b)\nbc := line(b, c)\nck := line(c, k)\n'
                          + 'ka := line(k, a)\np := point\nq := point\nr := point\ns := point\n'
                          + 'pq := line(p, q)\nqr := line(q, r)\nrs := line(r, s)\nsp := line(s, p)\n'
                          + 'fix((0, 0)) a\nfix((60, 0)) b\nfix((60, 40)) c\nfix((0, 40)) k\n'
                          + 'fix((35, 15)) p\nfix((45, 15)) q\nfix((45, 25)) r\nfix((35, 25)) s\n}\n'
                          + 'plate := solid(std.solids.Prism(face(ab, bc, ck, ka), from: -4, to: 0))\n'
                          + 'boss := solid(std.solids.Prism(face(pq, qr, rs, sp), from: -8, to: 4))\n'
                          + 'pin := solid(std.solids.Prism(face(pq, qr, rs, sp), from: 4, to: 6))\n');
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  assert.ok(solve(d.sketch).success);
  const at = (name: string) => d.solids().find((s) => s.name === name)!.index;
  const [plate, boss] = [at('plate'), at('boss')];
  // the box of a preview along x and z, the front's own axes
  const span = (word: 'union' | 'cut' | 'common', tools: number[]) => {
    const p = preview(d.sketch, plate, word, tools).positions;
    const xs = p.filter((_, i) => i % 3 === 0);
    const zs = p.filter((_, i) => i % 3 === 2);
    return [Math.min(...xs), Math.max(...xs), Math.min(...zs), Math.max(...zs)].map(
      (v) => Math.round(v * 1e6) / 1e6);
  };
  assert.deepEqual(span('common', [boss]), [35, 45, 15, 25], 'what the two share');
  assert.deepEqual(span('cut', [boss]), [0, 60, 0, 40]);
  const before = d.solids().length;
  assert.throws(() => preview(d.sketch, plate, 'cut', [plate]), /`plate cut plate` joins a solid to itself/);
  assert.equal(d.solids().length, before, 'a preview writes nothing');
  const both = d.addBodyWord('union', ['boss', 'pin'], 'plate');
  assert.equal(both.refused, null);
  assert.ok(both.text.endsWith('boss union plate\npin union plate\n'), both.text);
  // the word written is named in the file's `use std.solids` (#783 P3)
  assert.ok(/use std\.solids \(union\)\n/.test(both.text), both.text);
  assert.ok(Document.read(both.text).ok);
});

test('an extrusion is written by name through the edit API, and resized in place', () => {
  const d = Document.read('use std\nuse std.solids\nin std.front {\na := point\nb := point\nc := point\n'
                          + 'k := point\nab := line(a, b)\nbc := line(b, c)\nck := line(c, k)\n'
                          + 'ka := line(k, a)\nfix((0, 0)) a\nfix((60, 0)) b\nfix((60, 40)) c\n'
                          + 'fix((0, 40)) k\n}\n');
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  const e = d.extrude(['ab', 'bc', 'ck', 'ka'], []);
  assert.equal(e.refused, null);
  assert.deepEqual(e.names, ['b0', 'f0']);
  assert.ok(/f0 := face\(ab, bc, ck, ka\)\nb0 := solid\(std\.solids\.Prism\(f0, from: -[\d.]+, to: 0\)\)\n$/
    .test(e.text), e.text);
  const next = Document.read(e.text);
  const b0 = next.solids().find((s) => s.name === 'b0')!.index;
  const wider = next.setSweep(b0, { from: '0', to: '7' });
  assert.ok(wider.text.includes('b0 := solid(std.solids.Prism(f0, from: 0, to: 7))'), wider.text);
  assert.ok(next.setSweep(b0, { depth: '7', about: 'ab' }).refused);
  const epoch = next.sketch.shapeEpoch;
  assert.ok(next.sketch.setPrism(b0, 'both', 6));
  assert.notEqual(next.sketch.shapeEpoch, epoch, 'a cached mesh is told');
  const cut = d.extrude(['ab', 'bc', 'ck', 'ka'], [], { word: 'cut', body: 'nothing' });
  assert.match(cut.refused ?? '', /nothing/);
});

test('a revolution is written by name through the edit API, and re-turned in place', () => {
  const d = Document.read('use std\nuse std.solids\nin std.front {\na := point\nb := point\nc := point\n'
                          + 'k := point\nab := line(a, b)\nbc := line(b, c)\nck := line(c, k)\n'
                          + 'ka := line(k, a)\nfix((10, 2)) a\nfix((14, 2)) b\nfix((14, 6)) c\n'
                          + 'fix((10, 6)) k\n}\n');
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  const e = d.revolve(['ab', 'bc', 'ck', 'ka'], [], 'std.z');
  assert.equal(e.refused, null);
  assert.deepEqual(e.names, ['b0', 'f0']);
  assert.ok(e.text.endsWith('f0 := face(ab, bc, ck, ka)\nb0 := solid(std.solids.Revolution(f0, about: std.z))\n'), e.text);
  const next = Document.read(e.text);
  assert.ok(next.ok, JSON.stringify(next.diagnostics));
  const b0 = next.solids().find((s) => s.name === 'b0')!.index;
  const quarter = next.setTurn(b0, '-90');
  assert.ok(quarter.text.includes('b0 := solid(std.solids.Revolution(f0, about: std.z, from: -90, to: 0deg))'),
            quarter.text);
  const epoch = next.sketch.shapeEpoch;
  assert.ok(next.sketch.setTurn(b0, -90));
  assert.notEqual(next.sketch.shapeEpoch, epoch, 'a cached mesh is told');
  // the handle runs a quarter turn clockwise about z, seen from three quarters
  const h = turnHandle(next.sketch, 0.6, 0.5, b0);
  assert.ok(h?.tip && Math.abs(h.turn! + 90) < 1e-9, JSON.stringify(h));
  assert.ok(Math.abs(turnAt(next.sketch, 0.6, 0.5, b0, ...h.tip, -80) + 90) < 1e-9);
  // `std.y` runs square to the front
  assert.match(d.revolve(['ab', 'bc', 'ck', 'ka'], [], 'std.y').refused ?? '',
               /square to the face's plane/);
});

test('a datum is dropped by name through the edit API, and refused with the cause', () => {
  const d = Document.read('use std\nuse std.solids\nin std.front {\na := point hint((0, 0))\n'
                          + 'c := point hint((30, 40))\nfix((0, 0)) a\nfix((30, 40)) c\n}\n');
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  const e = d.addDatum('axis', ['a', 'c'], undefined, 'hinge');
  assert.equal(e.refused, null);
  assert.deepEqual(e.names, ['hinge']);
  assert.ok(e.text.includes('hinge := axis hint(dir: (0.6, 0, 0.8))\na in hinge\n'
                            + 'c in hinge'), e.text);
  const next = Document.read(e.text);
  assert.ok(next.ok, JSON.stringify(next.diagnostics));
  assert.ok(next.entity('hinge') instanceof Axis, 'an axis has a proxy, found by its name');
  assert.ok(next.entity('std.x') instanceof Axis);
  const free = d.addDatum('plane', [], 'std.top');
  assert.ok(free.text.includes('v0 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))'),
            free.text);
  // two points in one place say no direction; a datum is a plane or an axis
  assert.match(d.addDatum('axis', ['a', 'a']).refused ?? '', /one place/);
  assert.match(d.addDatum('plane', ['nothing']).refused ?? '', /nothing in this drawing/);
});

test('the region around a place is named for a face, its holes beside it', () => {
  const d = Document.read('use std\nuse std.solids\nin std.front {\na := point hint((0, 0))\n'
                          + 'b := point hint((60, 0))\nc := point hint((60, 40))\n'
                          + 'd := point hint((0, 40))\nab := line(a, b)\nbc := line(b, c)\n'
                          + 'cd := line(c, d)\nda := line(d, a)\no := point hint((30, 20))\n'
                          + 'hole := circle(center: o) hint(r: 5)\n}\n');
  const front = d.entity('std.front');
  assert.ok(front instanceof Plane);
  // square on to the front, the eye sees (x, z) — the front's own (x, y) — where it is
  const square = -Math.PI / 2;
  const r = d.regionSeen(square, 0, 5, 5, 0.05);
  assert.ok(r && !('refused' in r), JSON.stringify(r));
  assert.equal(r.plane, front.index, 'on the front');
  assert.deepEqual([...r.outer].sort(), ['ab', 'bc', 'cd', 'da']);
  assert.deepEqual(r.holes, [['hole']]);
  assert.equal(r.rings.length, 2, 'the outer ring and the hole\'s');
  assert.equal(d.regionSeen(square, 0, 80, 5, 0.05), null, 'outside every loop');
  const face = d.addFace(r.outer, r.holes);
  assert.equal(face.refused, null);
  assert.ok(face.text.includes('holes: hole'), face.text);
  assert.ok(Document.read(face.text).ok);
});

test('a plane is written through the edit API over two lines, and its origin answers by name', () => {
  const d = Document.read('use std\nuse std.solids\nin std.front {\na := point hint((0, 0))\n'
                          + 'b := point hint((40, 0))\nc := point hint((0, 30))\n'
                          + 'ab := line(a, b)\nac := line(a, c)\n}\n');
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  const e = d.addEntity('plane', ['ab', 'ac'], [], 'tilted');
  assert.equal(e.kind, 'structural');
  assert.deepEqual(e.names, ['tilted']);
  assert.ok(e.text.includes('tilted := plane(u: ab, v: ac)'), e.text);
  const next = Document.read(e.text);
  assert.ok(next.ok, JSON.stringify(next.diagnostics));
  const pl = next.entity('tilted');
  assert.ok(pl instanceof Plane);
  assert.ok(next.entity('tilted.origin') instanceof Point, 'its origin is named by its path');
  // right along `ab`, the front's x; up along `ac`, the front's y, which is the world's z
  near3(pl.basis.u, [1, 0, 0], 'u');
  near3(pl.basis.v, [0, 0, 1], 'v');
  // a taken name is refused with the cause; an unnamed plane is minted one, as a view
  assert.ok(d.addEntity('plane', ['ab', 'ac'], [], 'ab').refused, 'the name is taken');
  assert.deepEqual(d.addEntity('plane', ['ab', 'ac']).names, ['v0']);
  // a membership set on the sketch before the source catches up is written as the clause
  const p = next.sketch.point(3, 4);
  p.plane = pl;
  const r = next.reconcile();
  assert.ok(!r.refused, r.refused ?? '');
  assert.ok(/\nin tilted \{\n  p0 := point hint\(\(3, 4\)\)\n\}/.test(r.text), r.text);
  next.dispose();
  d.dispose();
});

/* -- Solvent: the program a sketch is written as ---------------------------------- */

test('a sketch prints as a program and reads back the same', () => {
  for (const name of ['rect_fillets', 'slotted_link', 'truss', 'pythagoras']) {
    const sk = examples.build(name);
    const text = fromSketch(sk);
    assert.ok(text.length > 0, name);
    const d = Document.read(text);
    assert.ok(d.ok, `${name}: ${JSON.stringify(d.diagnostics)}`);
    assert.equal(dumps(d.sketch, 1), dumps(sk, 1), name);
    d.dispose();
    sk.dispose();
  }
});

test('a program written by hand draws', () => {
  const d = Document.read([
    'use std',
    'use std.place (horizontal)',
    'param w := 60',
    'in std.front {',
    'a := point',
    'b := point hint((100, 0))',
    'ab := line(a, b)',
    'a distance(w) b',
    'horizontal ab',
    'fix((0, 0)) a',
    '}',
  ].join('\n'));
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  assert.equal(d.sketch.points.length, 2 + 5, 'two, and the five the standard datums bring');
  assert.equal(d.sketch.lines.length, 1);
  d.dispose();
});

test('a program with a bad line reports it and draws the rest', () => {
  const d = Document.read('a := point hint((0, 0))\nnonsense here\nb := point hint((5, 5))\n');
  assert.ok(!d.ok);
  assert.ok(d.diagnostics.length > 0);
  assert.ok(d.diagnostics[0].line >= 1 && d.diagnostics[0].code.length === 4);
  assert.equal(d.sketch.points.length, 2, 'one bad line costs one line');
  d.dispose();
});

test('the source map says where each entity was written', () => {
  const sk = examples.build('slotted_link');
  const text = fromSketch(sk);
  const d = Document.read(text);
  assert.ok(d.map.entities.length >= sk.points.length);
  const p0 = d.map.entities.find((x) => x.name === 'p0')!;
  assert.ok(p0, 'p0 is in the map');
  assert.ok(text.slice(p0.lo, p0.hi).startsWith('p0 := point'), text.slice(p0.lo, p0.hi));
  d.dispose();
  sk.dispose();
});

test('the gear is a program, and its flanks are involutes the language defines', () => {
  const sk = examples.build('gear');
  const n = 30;
  assert.equal(sk.circles.length, 3, 'the base, root and tip circles');
  assert.equal(sk.curves.length, 2 * n, 'two involute flanks per tooth');
  assert.equal(sk.points.length, 1 + 4 * n + 5, 'a centre, two ends per flank, and std\'s five');
  const r = solve(sk);
  assert.ok(r.success, r.message);

  // every flank end is on the circle its statement named, and nothing said where
  const [rr, rt] = [42, 48];
  let onRoot = 0;
  let onTip = 0;
  for (let i = 0; i < sk.points.length; i++) {
    const p = sk.points[i];
    const rad = Math.hypot(p.x.value, p.y.value);
    if (rad < 1e-9) continue;    // the centre, and the standard planes' origins
    if (Math.abs(rad - rr) < 1e-6) onRoot++;
    else if (Math.abs(rad - rt) < 1e-6) onTip++;
    else assert.fail(`a flank end at radius ${rad}`);
  }
  assert.equal(onRoot, 2 * n);
  assert.equal(onTip, 2 * n);

  // and the drawn curve really is an involute: sampled along the polyline the core hands the
  // painter, every point is `rb` from the centre plus a string as long as the arc it unwound
  const rb = 45 * Math.cos((25 * Math.PI) / 180);
  for (const cv of sk.curves.slice(0, 4)) {
    const poly = cv.polyline();
    assert.ok(poly.length > 32, 'the core laid out a polyline');
    for (const [x, y] of poly) {
      const d = Math.hypot(x, y);
      // a point of an involute of radius rb is at distance sqrt(rb^2 + s^2) for a string s
      const s = Math.sqrt(Math.max(0, d * d - rb * rb));
      assert.ok(d >= rb - 1e-6, `inside the base circle at ${d}`);
      assert.ok(s <= rt, `absurd string length ${s}`);
    }
  }
  sk.dispose();
});

/* -- Solvent: the source is the document ------------------------------------------ */

const TRIANGLE = `\
// a triangle, and this comment must survive every edit
use std
use std.place (horizontal)
use std.solids
param w := 140
in std.front {
a := point
b := point hint((100, 0))
c := point hint((40, 70))

ab := line(a, b)      // the base
bc := line(b, c)
ca := line(c, a)

horizontal ab
a distance(w) b
fix((0, 0)) a
}
`;

test('an edit is a new text, and the document is unchanged until it is applied', () => {
  const d = Document.read(TRIANGLE);
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  const e = d.addPoint(12.5, -3);
  assert.equal(e.kind, 'structural');
  assert.deepEqual(e.names, ['p0']);
  assert.ok(e.text.includes('p0 := point hint((12.5, -3))'), e.text);
  assert.equal(d.text, TRIANGLE, 'the document has not moved');
  assert.equal(d.sketch.points.length, 3 + 5, 'its three, and the five the standard datums bring');
  const next = Document.read(e.text);
  assert.equal(next.sketch.points.length, 4 + 5);
  next.dispose();
  d.dispose();
});

test('a solve writes the seeds back and touches nothing else', () => {
  const d = Document.read(TRIANGLE);
  const r = solve(d.sketch);
  assert.ok(r.success, r.message);
  const e = d.commitSeeds();
  assert.equal(e.kind, 'numeric', 'a seed is not a statement');
  assert.ok(e.text.includes('// a triangle, and this comment must survive every edit'));
  assert.ok(e.text.includes('ab := line(a, b)      // the base'));
  assert.ok(e.text.includes('a distance(w) b'), 'the dimension is not a seed');
  const before = TRIANGLE.split('\n');
  const after = e.text.split('\n');
  assert.equal(before.length, after.length);
  for (let i = 0; i < before.length; i++) {
    if (before[i].includes(' := point ')) continue;
    assert.equal(after[i], before[i], `line ${i + 1} changed`);
  }
  d.dispose();
});

test('a drag of one copy is said not to be kept, and one of a written point is kept', () => {
  const d = Document.read(`use std
in std.front {
  a := point hint((0, 20))
  repeat 3 as i {
    p := point hint((10 * i, 0))
  }
}
`);
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  assert.ok(solve(d.sketch).success);
  const drag = (x: number, y: number) => {
    const p = d.sketch.points.find((q) => q.x.value === x && q.y.value === y)!;
    d.takeHold();
    const pull = new PlanDrag(d.sketch, p, x, y);
    pull.move(x + 2, y + 3);
    pull.end();
    return d.commitSeeds();
  };
  assert.equal(drag(10, 0).unkept,
               '`p` is one statement of 3 copies: where it was dragged is not kept');
  const kept = drag(0, 20);
  assert.equal(kept.unkept, null);
  assert.ok(kept.text.includes('hint((2, 23))'), kept.text);
  // nothing was taken hold of since, so nothing was dragged
  assert.equal(d.commitSeeds().unkept, null);
  d.dispose();
});

test('a name carries a selection from one document to the next', () => {
  const d = Document.read(TRIANGLE);
  const held = d.sketch.points[2];
  const name = d.nameOf(held);
  assert.equal(name, 'c');
  const e = d.addPoint(0, 0);
  const next = Document.read(e.text);
  const again = next.entity(name!);
  assert.ok(again, 'the same name reaches an entity in the new elaboration');
  assert.equal(again!.kind, 'point');
  assert.notEqual(again!.sketch, d.sketch, 'and it is a different sketch');
  next.dispose();
  d.dispose();
});

test('drawing a triangle by gestures writes six statements', () => {
  let d = Document.read('');
  const names: string[] = [];
  for (const [x, y] of [[0, 0], [60, 0], [60, 40]]) {
    const e = d.addPoint(x, y);
    names.push(e.names[0]);
    d.dispose();
    d = Document.read(e.text);
  }
  for (const [i, j] of [[0, 1], [1, 2], [2, 0]]) {
    const e = d.addEntity('line', [names[i], names[j]]);
    d.dispose();
    d = Document.read(e.text);
  }
  // the points stand in space, where two lines are square to each other as they are in a plane
  const e = d.addRelation('perpendicular', ['l0', 'l1']);
  assert.ok(!e.refused, e.refused ?? '');
  d.dispose();
  d = Document.read(e.text);
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  assert.equal(d.sketch.points.length, 3);
  assert.equal(d.sketch.lines.length, 3);
  assert.ok(d.text.includes('l0 perpendicular l1'), d.text);
  d.dispose();
});

test('an anonymous element is named the moment the source must say it', () => {
  // the name in a declaration is optional (issue #33): `line` alone draws, and stays unnamed
  // until a statement has to reference it — here a constraint applied the way the app applies
  // one, into the sketch and reconciled — at which point the core splices a real name in
  const d = Document.read('use std\nuse std.solids\nin std.front {\nline\n}\n');
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  assert.equal(d.sketch.lines.length, 1);
  assert.equal(d.sketch.points.length, 2 + 5);
  // no name is published for it — the hidden key is offset-derived, so a selection keyed on it
  // could land on a different entity after an edit — but its span still says where it was written
  assert.ok(!d.nameOf(d.sketch.lines[0]), 'an anonymous element has no published name');
  assert.ok(d.spanOf(d.sketch.lines[0]), 'and still has a place in the source');
  const drawn = d.sketch.lines[0];
  d.sketch.add(C.build('Level', [drawn.p1, drawn.p2, null, 'v']));
  const e = d.reconcile();
  assert.ok(!e.refused, e.refused ?? '');
  assert.ok(e.text.includes('l0 := line('), e.text);
  assert.ok(e.text.includes('l0.p1 level(v) l0.p2'), e.text);
  const next = Document.read(e.text);
  assert.ok(next.ok, JSON.stringify(next.diagnostics));
  assert.equal(next.sketch.userConstraints().length, 1);
  next.dispose();
  d.dispose();
});

test('the rect tool writes a component instance, and the component once', () => {
  let d = Document.read('use std\nuse std.solids\n');
  const first = d.addRectangle(120, 60, 'std.front');
  assert.equal(first.kind, 'structural');
  assert.deepEqual(first.names, ['r0', 'p0']);
  const definition = 'component Rectangle(corner: point, w: Length, h: Length)';
  assert.ok(first.text.includes(definition), first.text);
  const corner = 'p0 := point in std.front\nr0 := Rectangle(p0, w: 120, h: 60) in std.front';
  assert.ok(first.text.includes(corner), first.text);
  d.dispose();
  d = Document.read(first.text);
  assert.ok(d.ok, JSON.stringify(d.diagnostics));

  const second = d.addRectangle(40, 40, 'std.front');
  assert.deepEqual(second.names, ['r1', 'p1']);
  assert.equal(second.text.split('component Rectangle').length, 2, 'one definition, reused');
  d.dispose();
  d = Document.read(second.text);
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  assert.equal(d.sketch.lines.length, 8);
  // the corners the tool then seeds are addressable by name, through the instance
  for (const part of ['p0', 'r0.l1.p2', 'r0.l2.p2', 'r0.l3.p2']) {
    assert.ok(d.entity(part), `${part} resolves`);
  }
  d.dispose();
});

test('editing a number splices the number, and a name is a column', () => {
  const d = Document.read(TRIANGLE);
  const dim = d.sketch.constraints.find((c) => c.typeName === 'Distance')!;
  // the dimension reads `param w := 140`, so a number typed over it is the param's new value
  const typed = d.setDimension(dim.id, 'd', '160');
  assert.equal(typed.kind, 'structural', 'a param may feed anything');
  assert.ok(typed.text.includes('param w := 160'), typed.text);
  assert.ok(typed.text.includes('a distance(w) b'), typed.text);
  assert.ok(typed.text.includes('// the base'), 'and nothing else moved');

  // between two bare numbers there is nothing but the number: the plan survives it
  const plain = Document.read(TRIANGLE.replace('a distance(w) b', 'a distance(150) b'));
  const same = plain.sketch.constraints.find((c) => c.typeName === 'Distance')!;
  const again = plain.setDimension(same.id, 'd', '170');
  assert.equal(again.kind, 'numeric', 'a bare number cannot move the topology');
  assert.ok(again.text.includes('a distance(170) b'), again.text);

  const named = plain.setDimension(same.id, 'd', 'w / 2');
  assert.equal(named.kind, 'structural', 'a name may be an unknown');
  plain.dispose();
  d.dispose();
});

test('deleting a point takes the statements that named it', () => {
  const d = Document.read(TRIANGLE);
  const e = d.remove([d.sketch.points[2]]);
  assert.ok(!e.text.includes('c := point'), e.text);
  assert.ok(!e.text.includes('bc := line'), e.text);
  assert.ok(e.text.includes('ab := line(a, b)      // the base'));
  const next = Document.read(e.text);
  assert.equal(next.sketch.points.length, 2 + 5);
  assert.equal(next.sketch.lines.length, 1);
  next.dispose();
  d.dispose();
});

/* The colouring is the core's scan, so what a class *means* is tested in Rust.  What is worth
 * testing here is the seam: the offsets arrive in bytes and index a JS string on this side, and
 * the gear has an em dash in its second line. */
test('the coloured runs index the string, not the core\'s bytes', () => {
  const text = examples.source('gear');
  assert.ok(text.length !== Buffer.byteLength(text), 'the gear is not all ASCII');
  const runs = highlight(text);
  assert.ok(runs.length > 100);
  let end = 0;
  for (const r of runs) {
    assert.ok(r.lo >= end && r.hi > r.lo && r.hi <= text.length, `${r.cls} at ${r.lo}`);
    end = r.hi;
  }
  // the first run is the comment the file opens with, and it covers the whole of that line —
  // compared against the line itself rather than against its wording, which is prose and moves
  assert.equal(runs[0].cls, 'comment');
  assert.equal(text.slice(runs[0].lo, runs[0].hi), text.split('\n')[0]);
  // and a run past the em dash still lands on the word it names
  const family = runs.find((r) => r.cls === 'def' && text.slice(r.lo, r.hi) === 'Involute');
  assert.ok(family, 'the involute component names itself');
  assert.ok(text.slice(0, family.lo).includes('—'), 'which is past the first non-ASCII character');
});

test('a diagnostic and a source map index the string, not the core\'s bytes', () => {
  // `gear.sv` has an em dash in its second line, so every offset past it differs between the two
  const text = examples.source('gear');
  assert.ok(text.length !== Buffer.byteLength(text), 'the gear is not all ASCII');
  const dash = text.indexOf('\u2014');
  assert.ok(dash > 0 && dash < 300, 'the em dash is near the top, so most spans are past it');
  const d = Document.read(text);
  // the gear's centre is declared well past the em dash, so its span is only right if converted
  const centre = d.map.entities.find((x) => x.name === 'g.center')!;
  assert.ok(centre && centre.lo > dash, 'the centre is in the map, past the em dash');
  assert.equal(text.slice(centre.lo, centre.hi), 'center := point');
  const lo = d.map.entities.find((x) => /\.t\[0\]\.r\.lo$/.test(x.name ?? ''))!;
  assert.ok(lo, 'a flank end is in the map');
  assert.equal(text.slice(lo.lo, lo.hi), 'lo := point hint((0, 0))');
  d.dispose();

  // and a diagnostic points at the words it is about, on a line past the em dash
  const broken = `${text}\nnonsense here\n`;
  const b = Document.read(broken);
  const err = b.diagnostics.find((x) => x.severity === 'error')!;
  assert.ok(err, JSON.stringify(b.diagnostics));
  // `nonsense here` has the shape of a prefix statement — a word before its one operand — and
  // no file defines the word (§9.9), so what is complained about is the word
  assert.ok(broken.slice(err.lo, err.hi).startsWith('nonsense'),
            `the diagnostic covers ${JSON.stringify(broken.slice(err.lo, err.hi))}`);
  // the line the core counted and the line the string has agree
  assert.equal(broken.slice(0, err.lo).split('\n').length, err.line);
  b.dispose();
});

/* Which words are drawn as signs is tested in Rust (`syntax::ligatures`, #783 P2); here, the seam:
 * a sign past a non-ASCII character still lies over the words it stands for. */
test('a sign lies over its own words, indexing the string', () => {
  const text = '// a set — its points\nS := { q | q in A or q not in B }\n'
    + 'n := { q | some t in (0deg, 90deg): q in tool at(under: m) t }\n';
  const signs = ligatures(text).map((l) => [l.glyph, text.slice(l.lo, l.hi)]);
  assert.deepEqual(signs, [['∈', 'in'], ['∉', 'not in'], ['∃', 'some'], ['∈', 'in'], ['∈', 'in']]);
  // the block word, with nothing before it, is no sign, nor is a word in a comment
  assert.deepEqual(ligatures('in std.front {\n  p := point // p in S\n}\n'), []);
});

test('a program half-typed is still coloured', () => {
  const runs = highlight('point p hint(x: 0,\ncircle c(center: p, r');
  assert.equal(runs[0].cls, 'word');
  assert.ok(runs.some((r) => r.cls === 'label'), 'the labels of an unfinished call');
});

/* A drawing is coloured by its own scan through the same seam, so a run past a non-ASCII
 * character in a label still lands on the word it names. */
test('a drawing is coloured by its own grammar, indexing the string', () => {
  const text = 'model m from "a.sv"\nsheet s {\n'
    + '  label "Ø 20 — bore" at (1mm, 2mm)\n  scale 2\n}\n';
  const runs = drawingHighlight(text);
  const at = (cls: string, word: string) =>
    runs.some((r) => r.cls === cls && text.slice(r.lo, r.hi) === word);
  assert.ok(at('word', 'model') && at('def', 'm') && at('string', '"a.sv"'));
  assert.ok(at('string', '"Ø 20 — bore"'), 'a string past nothing but ASCII');
  assert.ok(at('word', 'scale') && at('number', '2'), 'and the words past the em dash');
});

test('dragging the gear does not rewrite the gear', () => {
  const d = Document.read(examples.source('gear'));
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  assert.ok(solve(d.sketch).success);
  for (const p of d.sketch.points) {
    p.x.value += 1.5;
    p.y.value -= 0.5;
  }
  const e = d.commitSeeds();
  assert.equal(e.text, d.text, 'a statement that makes thirty points records no one pose');
  assert.ok(e.text.includes('component Involute(c: circle, phase: Angle, u: Angle) gives (p: point) {'));
  d.dispose();
});

test('a rectangle joins the view it is drawn in, whole', () => {
  const d = Document.read('use std\nuse std.solids\n');
  const e = d.addRectangle(30, 20, 'std.front');
  assert.ok(e.text.includes(' := Rectangle(p0, w: 30, h: 20) in std.front'), e.text);
  const d2 = Document.read(e.text);
  assert.ok(d2.ok, d2.diagnostics.map((x) => x.message).join());
  const front = d2.entity('std.front');
  // the four corners the component makes — membership per point could never reach them
  const corners = d2.sketch.points.filter((p) => p.plane === front && !d2.nameOf(p)?.startsWith('std.'));
  assert.equal(corners.length, 4);
  d.dispose();
  d2.dispose();
});

test('a module the host hands over resolves a use before the library', async () => {
  const doc = 'use demo.parts\no := point\nfix((0, 0)) o\nr := demo.parts.Rung(o)\n';
  const mod = 'component Rung(a: point) {\n  b := point\n  e := line(a, b)\n  horizontal e\n  a distance(10) b\n}\n';
  assert.deepEqual(modules.uses(doc), ['demo.parts']);
  assert.equal(modules.pathOf('demo.parts'), 'demo/parts.sv');
  const unresolved = Document.read(doc);
  assert.ok(unresolved.diagnostics.some((d) => d.code === 'E070'), 'nothing to link against');
  unresolved.dispose();
  // the host fetches: one name asked once, a module of the library (`std`) left to it
  const asked: string[] = [];
  const got = await modules.link('use std\n' + doc, async (p) => {
    asked.push(p);
    return p === 'demo/parts.sv' ? mod : null;
  });
  assert.deepEqual(got, ['demo.parts']);
  // each of a name's paths in turn, the CLI's order, until one answers
  assert.deepEqual(asked, ['std.sv', 'std.step', 'std.stp', 'demo/parts.sv']);
  const linked = Document.read(doc);
  assert.ok(!linked.diagnostics.some((d) => d.code === 'E070'), 'the handed-over module links');
  linked.dispose();
  modules.forget();
  const again = Document.read(doc);
  assert.ok(again.diagnostics.some((d) => d.code === 'E070'), 'forgotten on request');
  again.dispose();
});

test('a use is looked for as .sv, .step then .stp in each directory, nearest first', () => {
  // the core's answer (`modules::search_paths`), as paths in the project
  assert.deepEqual(modules.searchPaths('bracket', 'parts/arm/model.sv'), [
    'parts/arm/bracket.sv', 'parts/arm/bracket.step', 'parts/arm/bracket.stp',
    'parts/bracket.sv', 'parts/bracket.step', 'parts/bracket.stp',
    'bracket.sv', 'bracket.step', 'bracket.stp']);
  assert.deepEqual(modules.searchPaths('vendor.bracket', 'model.sv'),
    ['vendor/bracket.sv', 'vendor/bracket.step', 'vendor/bracket.stp']);
  // the app's file kinds hold the core's: a module's sources, then its exchange files
  assert.deepEqual(modules.searchPaths('b', 'm.sv'),
    ['sv', ...EXTENSIONS.given].map((e) => `b.${e}`));
  assert.equal(modules.pathOf('vendor.bracket', 'ISO-10303-21;\n'), 'vendor/bracket.step');
  // a project's files: the first path it has wins — the Solvent document in one directory, and
  // a nearer exchange file over a farther document
  const step = 'ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n';
  const take = (files: Record<string, string>) => {
    modules.provideProject('parts/model.sv', { 'parts/model.sv': 'use bracket\n', ...files });
    try { return modules.source('bracket'); } finally { modules.forget(); }
  };
  assert.equal(take({ 'parts/bracket.stp': step, 'parts/bracket.sv': 'use std\n' }), 'use std\n');
  assert.equal(take({ 'parts/bracket.stp': step, 'parts/bracket.step': step + ' ' }), step + ' ');
  assert.equal(take({ 'bracket.sv': 'use std\n', 'parts/bracket.stp': step }), step);
  assert.equal(take({ 'bracket.sv': 'use std\n' }), 'use std\n');
});

test('an exchange file is handed over as it came and never asked for its uses', async () => {
  // a line `use demo.never` would be listed, were the file read as Solvent: it is not read so
  const step = ' ISO-10303-21;\nuse demo.never\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\n'
    + 'END-ISO-10303-21;\n';
  assert.deepEqual(modules.uses(step.slice(step.indexOf('use'))), ['demo.never']);
  assert.ok(modules.isStep(step) && modules.isStep('\uFEFF' + step) && !modules.isStep('use b\n'));
  assert.ok(modules.isStep('ISO-10303-21;' + ' '.repeat(1 << 20)), 'its head alone is read');
  assert.deepEqual(modules.uses(step), []);
  const asked: string[] = [];
  const got = await modules.link('use vendor.bracket\n', async (p) => {
    asked.push(p);
    return p === 'vendor/bracket.step' ? step : null;
  });
  try {
    assert.deepEqual(got, ['vendor.bracket']);
    assert.deepEqual(asked, ['vendor/bracket.sv', 'vendor/bracket.step']);
    assert.equal(modules.source('vendor.bracket'), step);
    // what a worker is given is the file's text, unchanged, under its `use` name
    const files = modules.related('use vendor.bracket\n');
    assert.deepEqual(files.map((f) => [f.name, f.path, f.provided]),
      [['vendor.bracket', 'vendor/bracket.step', true]]);
    const list = modules.handed('use vendor.bracket\n');
    assert.deepEqual(list.map(([name, , path, text]) => [name, path, text]),
      [['vendor.bracket', 'vendor/bracket.step', step]]);
    assert.match(list[0][1], /^[0-9a-f]{16}$/);
    modules.install(list);
    assert.equal(modules.source('vendor.bracket'), step);
  } finally {
    modules.forget();
  }
});

test('related files include transitive libraries and host overrides without duplicates or cycles', () => {
  const a = 'use demo.b\nuse std\n';
  const b = 'use demo.a\nuse hardware\nuse missing\n';
  modules.provide('demo.a', a);
  modules.provide('demo.b', b);
  try {
    const files = modules.related('use demo.a\nuse demo.b\n');
    // `hardware` brings `std.solids` and `std.shapes` in, and that `std.place`, modules under
    // `std` and files of their own
    assert.deepEqual(files.map((f) => f.path),
      ['demo/a.sv', 'demo/b.sv', 'std.sv', 'hardware.sv', 'std/solids.sv',
        'std/shapes.sv', 'std/place.sv']);
    // what the host handed over is marked, and the library's own is not
    assert.deepEqual(files.map((f) => f.provided), [true, true, false, false, false, false, false]);
    // installing a list replaces what was handed over with it
    modules.install([['demo.a', modules.digest('demo.a')!, '', a]]);
    assert.ok(modules.provided('demo.a') && !modules.provided('demo.b'));
    assert.equal(files[0].text, a);
    assert.equal(files[1].text, b);
    assert.ok(files[2].text.includes('component StandardDatums'));
    assert.equal(modules.source('missing'), null);
  } finally {
    modules.forget();
  }
  assert.equal(modules.source('demo.a'), null);
  assert.ok(modules.source('std')?.includes('component StandardDatums'));
});

test('a swept solid is refined in steps, and a deferring sketch draws only what it is given', async () => {
  const { readFileSync } = await import('node:fs');
  const text = readFileSync(new URL('../../../rust/examples/swept_torus.sv', import.meta.url), 'utf8');
  const page = Document.read(text), worker = Document.read(text);
  worker.sketch.setX(page.sketch.getX());
  const part = objects(page.sketch).find((o) => o.name === 'part')!;
  // what to mesh is the core's answer, and two cores reading one drawing give the same one
  const jobs = fieldJobs(page.sketch);
  assert.deepEqual(jobs.map((j) => [j.solid, j.name]), [[part.index, 'part']]);
  assert.match(jobs[0].key, /^[0-9a-f]{16}$/);
  assert.deepEqual(fieldJobs(worker.sketch), jobs);
  assert.equal(unpaired(jobs, fieldJobs(worker.sketch)), undefined);
  assert.match(unpaired(jobs, [{ ...jobs[0], key: '0'.repeat(16) }])!, /part/);
  const mesher = FieldMesher.create(worker.sketch, part.index);
  const counts: number[] = [];
  for (let done = false; !done;) {
    done = mesher.step(40);
    const s = mesher.snapshot();
    counts.push(s.triangles.length / 3);
    assert.equal(s.provisional, !done);
    assert.ok(mesher.progress().doing.startsWith(mesher.progress().phase));
  }
  const surface = mesher.snapshot();
  mesher.dispose();
  // a fineness the core does not offer is refused with its reason, through the ABI
  assert.throws(() => FieldMesher.create(worker.sketch, part.index, 0), /mesh fineness of 0 is outside 0.25 to 4/);
  assert.ok(counts.length > 3 && counts[0] < counts[counts.length - 1], `${counts}`);
  deferFields(page.sketch);
  assert.throws(() => mesh(page.sketch, part.index, 0));
  // the core checks what it is handed: a triangle past the vertices, a solid that is not there
  assert.throws(() => supplyField(page.sketch, part.index,
    { vertices: new Float64Array(9), triangles: new Uint32Array([0, 1, 3]), provisional: true }), /past the 3 given/);
  assert.throws(() => supplyField(page.sketch, -1, surface), /names no solid/);
  supplyField(page.sketch, part.index, surface);
  const m = mesh(page.sketch, part.index, 0);
  assert.equal(m.positions.length, surface.triangles.length * 3);   // three indices a triangle, nine numbers
  assert.ok(stl(page.sketch, part.index).length > 84);
  page.dispose();
  worker.dispose();
});

test('a sketch on a face is written by name through the edit API, and a plane already there is '
     + 'found', () => {
  const d = Document.read('use std\nuse std.solids\nin std.front {\na := point\nb := point\nc := point\n'
                          + 'k := point\nab := line(a, b)\nbc := line(b, c)\nck := line(c, k)\n'
                          + 'ka := line(k, a)\nfix((0, 0)) a\nfix((60, 0)) b\nfix((60, 40)) c\n'
                          + 'fix((0, 40)) k\n}\nb0 := solid(std.solids.Prism(face(ab, bc, ck, ka), from: -10, to: 0))\n');
  assert.ok(d.ok, JSON.stringify(d.diagnostics));
  const [b0] = d.solids();
  assert.equal(d.facePlane(b0.index, 'b0.near'), 'std.front', 'the cap on the profile');
  assert.equal(d.facePlane(b0.index, 'b0.far'), null);
  const e = d.sketchOnFace(b0.index, 'b0.far', [20, 4, 10]);
  assert.equal(e.refused, null);
  assert.deepEqual(e.names, ['v0']);
  assert.ok(e.text.endsWith('v0.origin in boundary(b0.far.side)\n'
                            + 'v0 tangent(at: v0.origin) boundary(b0.far.side)\n'),
            e.text);
  const on = Document.read(e.text);
  assert.ok(on.ok, JSON.stringify(on.diagnostics));
  assert.equal(on.facePlane(b0.index, 'b0.far'), 'v0');
  assert.ok(d.sketchOnFace(b0.index, 'b0.nothing').refused);
});

test('a module\'s text crosses to a worker once, and is named by its digest after', () => {
  const step = 'ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n';
  modules.provideProject('doc.sv', { 'doc.sv': 'use bracket\nuse demo.a\n', 'bracket.step': step,
                                     'demo/a.sv': 'use std\n' });
  try {
    const list = modules.handed('use bracket\nuse demo.a\n');
    assert.deepEqual(list.map(([name, , path, text]) => [name, path, text]),
      [['bracket', 'bracket.step', step], ['demo.a', 'demo/a.sv', 'use std\n']]);
    // the core's digest, the same however often it is asked, and another text's another
    assert.equal(list[0][1], modules.digest('bracket'));
    assert.deepEqual(modules.handed('use bracket\nuse demo.a\n'), list);
    assert.notEqual(list[0][1], list[1][1]);
    // the page's account of one worker: each text sent once, a list sent again names them
    const outbox = new modules.ModuleOutbox();
    const first = outbox.send(list);
    const second = outbox.send(list);
    assert.deepEqual(first, list);
    assert.deepEqual(second, list.map(([name, d, path]) => [name, d, path]));
    // a worker made afresh is sent every text again
    assert.deepEqual(new modules.ModuleOutbox().send(list), list);
    assert.equal(modules.modulesKey(first), modules.modulesKey(second));
    // a worker puts the texts back as each message arrives, and installs a list once
    const got = [modules.received(first), modules.received(second)];
    assert.deepEqual(got[1], list);
    modules.forget();
    modules.install(got[1]);
    assert.equal(modules.source('bracket'), step);
    // a text it was not sent, and does not hold, is said rather than read as no module
    assert.throws(() => modules.received([['other', '0123456789abcdef', '']]),
      /`other` was named without its text/);
  } finally {
    modules.forget();
  }
});

test('a file found as NAME.step that is no exchange file is refused at the use, once', () => {
  const doc = 'unit mm\nuse bracket\npart := solid(bracket)\n';
  const refused = () => {
    const d = Document.read(doc);
    try {
      const said = d.diagnostics.map((x) => `${x.code} ${x.message}`);
      assert.equal(said.length, 1, said.join('\n'));
      assert.match(said[0], /^E072 `bracket`: .*the file does not start `ISO-10303-21;`/);
    } finally {
      d.dispose();
    }
  };
  for (const text of ['', 'component Rung(a: point) {\n}\nhello world\n']) {
    modules.provideProject('doc.sv', { 'doc.sv': doc, 'bracket.step': text });
    try {
      refused();
      // handed to a worker, it goes with the path it was found at, and is read the same there
      const list = modules.handed(doc);
      assert.deepEqual(list.map(([name, , path, t]) => [name, path, t]), [['bracket', 'bracket.step', text]]);
      modules.forget();
      modules.install(modules.received(new modules.ModuleOutbox().send(list)));
      refused();
    } finally {
      modules.forget();
    }
  }
});

test('a document named like the file it reads reads the file, never itself', async () => {
  const { readFileSync } = await import('node:fs');
  const step = readFileSync(new URL('../../../rust/cad-kernel/tests/step_file/drilled_ap214.step',
                                    import.meta.url), 'utf8');
  const doc = 'unit mm\nuse foo\npart := solid(foo)\n';
  assert.deepEqual(modules.searchPaths('foo', 'parts/foo.sv').slice(0, 3),
    ['parts/foo.step', 'parts/foo.stp', 'foo.sv']);
  modules.provideProject('parts/foo.sv', { 'parts/foo.sv': doc, 'parts/foo.step': step });
  const d = Document.read(doc);
  try {
    assert.ok(d.ok, d.diagnostics.map((x) => x.message).join('\n'));
    assert.equal(modules.source('foo'), step);
  } finally {
    d.dispose();
    modules.forget();
  }
});

test('a face carried along a path is shown, and shown again where an edit puts it (#243)', () => {
  const src = (length: number) => [
    'unit mm', 'use std', 'use std.stations', 'in std.top {', 'a := point', 'fix((0, 0)) a',
    'b := point', `fix((${length}, 0)) b`, 'run := line(a, b)', '}', 'in std.side {', 'o := point',
    'fix((3, 5)) o', 'k := circle(center: o)', 'radius(4) k', '}', 'f0 := face(k)',
    'along := std.stations.Along(run, up: std.z)', 'param s: Scalar over (0, 1)',
    'bar := solid({ p | some s: p in f0 at(under: along.f) s })', '',
  ].join('\n');
  for (const length of [20, 35]) {
    const doc = Document.read(src(length));
    assert.ok(doc.ok, JSON.stringify(doc.diagnostics));
    assert.ok(solve(doc.sketch).success);
    const m = mesh(doc.sketch, doc.solids().find((x) => x.name === 'bar')!.index, 2e-3);
    assert.deepEqual(m.faces.map((f) => f.path).sort(), ['bar.end', 'bar.k', 'bar.start']);
    const [xs, ys, zs] = [0, 1, 2].map((k) => m.positions.filter((_, i) => i % 3 === k));
    const [x0, x1] = [Math.min(...xs), Math.max(...xs)];
    assert.ok(Math.abs(x0) < 1e-9 && Math.abs(x1 - length) < 1e-9, `${x0} to ${x1}`);
    // where the section was drawn, off the path
    const middle = (v: ArrayLike<number>) => (Math.min(...Array.from(v)) + Math.max(...Array.from(v))) / 2;
    assert.ok(Math.abs(middle(ys) - 3) < 0.02 && Math.abs(middle(zs) - 5) < 0.02,
      `${middle(ys)}, ${middle(zs)}`);
  }
});
