# Analytical solid sweeps from input to validated boundary

**Next milestone** — Carry one complete family through the interval search, source trims, visibility, sewing and independent checks. Use the two translating balls below. Freeze the Benchy cases as integration tests. A new singularity handler earns priority when it closes an identified gap in this chain.

## What counts as done

For a closed oriented solid B and a continuous rigid motion M on a compact time interval, return the boundary of the regularized union S = closure(⋃ₜ M(t) interior(B)). At regular spatial points, coverage is the initial inside indicator plus later entrances into the moving solid. Material has **positive** coverage. Further visits can raise coverage without adding a face. The output must separate material from exterior, with the right orientation, topology and geometric error bound.

Start with finite trimmed patches, piecewise smooth motion with explicit breakpoints, bounded parameter charts and evaluators that can enclose all required derivatives. Record restrictions per evaluator. Finiteness of the input alone does not bound the number of contacts. Even smooth motion can oscillate infinitely often near a stop. Persistent coincidence can occupy a whole region. A valid swept set can have a nonmanifold boundary.

We can enumerate the obligations of an answer. A short list of named singularities cannot guarantee termination for every motion. Require one of these outcomes per run.

* **Complete within contract** — every relevant domain is accounted for and all validation and error obligations hold.
* **Invalid or unsupported** — identify the failed input condition or a proved obstruction, including a nonmanifold result when a manifold shell is required.
* **Unresolved** — retain the smallest known domain, missing evidence and work limit. A preview or a numerically validated model can accompany this outcome with its own label.

## Dependency map

Read down the rows for one case. Different algorithms may discharge the same obligation. The evidence column describes existing work at `71d97dead` plus the new cell lemma. Each exit test applies to the **whole declared input**.

| ID | Required result | Existing evidence | Exit test |
|---|---|---|---|
| A | Input domains and tolerances | B-rep, trajectory and enclosure evaluators | Oriented, consistent trims, bounded charts and time slabs, certified outer extent, recorded source repairs and error budget |
| B | All possible boundary generators | [Contact degree](ContactDegree.md), [local burial](ContactTheta.md), [generator table](../src/swept/degree.rs) | Account for both caps, face contacts, sharp edges, knots, vertex paths, patch and motion breaks, including stationary intervals and one-sided limits |
| C | Complete support search | [Isolation](SectionIsolation.md), [interval index](../src/swept/degree/isolation.rs) and [strip graph](../src/swept/degree/isolation/atlas.rs) on test regions | Every initial domain covered by exclusions, regular branches or bounded event regions. Include isolated loops, repeated visits and all chart transitions |
| D | Active oriented visits | [Numerical clipping](../src/swept/degree/trim.rs) and local sign identities | Each branch has a source membership, time range, flow sign and unique owner over the entire cell. Split on changes. A failed numerical hit leaves an obligation open |
| E | Arrangement with incidence | [Continuation](Continuation.lean), [singular tests](../src/swept/degree/isolation/singular.rs) and local seams | Partition at every branch change, depth equality and event. Record the incident open regions on every arc and the cyclic sectors at every junction |
| F | Global selection | [Trace visibility](TraceVisibility.md), procedural sections, [cell transport](SectionCell.lean) | Complete ordered groups, consistent coverage from exterior, agreement on overlaps. Retain each zero-to-positive or positive-to-zero boundary once |
| G | Boundary topology | [Trim closure](TrimClosure.lean), [trace network](../src/swept/degree/network.rs) and Benchy construction | Selected regions induce oriented loops, holes and shells by shared identity. Check opposite edge uses, circular vertex links, nesting, orientation and absence of unintended intersections |
| H | Native geometry and validation | Analytical evaluation, interpolated geometry and native checks on selected examples | Bound error on faces, 3D edges and both parameter curves. Check the realized solid against the selected cells in both directions, including cavities and small components |
| I | Production and cost | Separate runners and phase timings | Default dispatch, explicit fallback status, reproducible robustness matrix and end-to-end timing. Target under 120 s for Benchy including native validation, with 60 s as the stretch goal. Time optional STEP export and regression readback separately |

C through E refine each other. A newly found trim or equality can force subdivision. The accounting must preserve the parent domain and every boundary shared by children. Specialized closed forms can bypass subdivision by supplying equivalent evidence directly.

## Where the current paths meet

* The audit in [section_audit.rs](../examples/section_audit.rs) follows roots of **untrimmed** equations. A strip link proves continuity of one support branch. It cannot establish which two exposed faces share a trim edge.
* The constructive path uses numerical sections, visibility and trace recovery. The archived yaw 80° run at `b1dff3b22` produced an OCCT-valid native solid with 980 faces, 2,640 shared edges and seven shells. It used interpolated contact geometry and a 0.461 nm source adjustment. Those checks leave search completeness and global approximation error open.
* **Missing connection** — pass named, clipped and oriented visits from C–D into E–F, then use the selected cells and their incidences as the input to G. Closing the last unknown support box alone would leave this connection open.

The four archived atlas runs used the aligned 257-face Benchy. Each yaw contributed three 1 mm × 1 mm origin squares, one per axis. Reference lines used a separate search in the same kernel.

| Yaw | Refined matches / reference roots | Unknown row boxes | Unknown 2D boxes |
|---|---:|---:|---:|
| 70° | 3,802 / 3,802 | 0 | 4,102 |
| 80° | 3,908 / 3,908 | 0 | 5,033 |
| 90° | 3,950 / 3,950 | 4 | 7,100 |
| 110° | 4,126 / 4,126 | 2 | 30,161 |
| Total | 15,786 / 15,786 | 6 | 46,396 |

These are local diagnostics on 192 lines and 12 squares. Box counts depend on subdivision. Even the 296,400 additional 2D boxes classified as regular at any root still lacked a complete strip. No percentage here measures progress toward a finished solid.

## How to enumerate events

For a line chart, a **cell** is a connected open region of line origins with a fixed list of continuous, named, clipped visits. Each visit has a depth along the line and a signed crossing. Distinguish visits by branch and preimage, even when they share a generator. Cut charts if continuation around a loop permutes the names.

| What can change? | What to isolate or prove |
|---|---|
| Visit exists | Source boundaries, trims, caps, knots, rank loss, births, deaths and closed components with no boundary seed |
| Visit contributes | Trim winding, flow sign, intrinsic contact degeneracy, zero velocity, changes in incident source features |
| View is regular | Projected tangencies and folds. Switch chart with a proved overlap where possible. A projection failure alone creates no physical seam |
| Relative depth | Equality between any two visits, including returns of the same patch, tangencies, multiple ties and coincident intervals or regions |
| Incidence or ownership | Endpoints and intersections of event curves, higher-order contacts, physical pinches, duplicated chart cuts and incompatible sector labels |

On open cells, [SectionCell.lean](SectionCell.lean) proves that both side counts and the exposure decision transport from one witness. It assumes intermediate values for depth differences and orientation scores, nowhere-zero scores, and that any equality persists throughout the cell. Sum the jumps of an entire tied group together. Equality at an isolated point requires a split. Overlapping numerical bounds do not prove equality.

The theorem works for **any supplied list**, even an incomplete one. The examples show a balanced omitted pair changing an exposed exit into a buried one. Establish completeness independently. At event curves and points, determine the incident sectors and their material labels before sewing. A fold witness alone gives neither side's ownership.

## Work in this order

1. **Establish a reference with a known answer.** Translate two disjoint unit balls centered at x = 0 and 4 by L along +x. At radial distance r < 1, write s = √(1 − r²). The occupied x intervals are [−s, L+s] and [4−s, 4+L+s]. The sign of L+2s−4 decides separation, contact or overlap. This gives a continuous range of answers independent of the kernel.
2. **Run A–H on the family.** Start with L = 3. The change of order is a circle at x = 3.5, r = √3/2. Inside it the two inner crossings are buried. Outside it both are exposed. Use a second view to check the cylinder walls. Require the correct seam, one shell and agreement with the interval union. Then check L = 1 (two shells), 2 (point contact), 4 (meeting at the cylinder ends) and 5 (coincident side area counted once). Test both sides of each transition. No ball-specific selection code.
3. **Expand one obligation at a time.** Vary the same geometry by reversing time, retracing the path, splitting a patch, changing chart and applying a rigid transform. The swept set must agree after undoing the transform. Add an annular source for holes, a polyhedron for sharp features, a rounded box for smooth joins and a trimmed spline for knots. Reuse [existing fixtures](../tests/swept_degree.rs). Check the torus and gear families before enabling general dispatch.
4. **Scale to Benchy.** Replay the four archived local probes, then cover the whole motion and spatial extent for every yaw. Track unsupported domains, unresolved volume or area by chart, lost incidences, geometry errors, phase times and peak memory. Report native validity and fallback separately. Promote to default only after the full gate report passes.

For every failure record the first open ID, input revision, domain or feature IDs, violated invariant, witness, tolerance and cost. Reduce it to a reusable fixture. Prioritize wrong accepted results, then missing connections between stages, then unresolved domains by impact and cost. Add third derivatives when a measured C or E obstruction needs them. Do not infer an error class from a yaw angle.

Run `lean SectionCell.lean` in this directory to check the transport proof and examples. [Section isolation](SectionIsolation.md) gives the Rust audit command and its assumptions.
