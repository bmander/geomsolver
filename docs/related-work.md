# Related work

What came before Solvent, idea by idea, and what is left that may be new. A claim of originality
is checked against this page first. The methods the core implements, and the papers they come from,
are the [bibliography](bibliography.md)'s.

**How far this goes.** It is the prior-art scan of 2026-10-02 (#61): web searches, not a systematic
review. The Chinese gear literature, constraint-solving workshops and unpublished commercial
solvers (D-Cubed) were thinly covered, and what was not read in full is listed under
[Not verified](#not-verified). "Done before" below is a finding; "may be new" is only the absence
of one.

## The language and how a drawing is edited

| Solvent | Closest prior art | Verdict |
|---|---|---|
| The source is the document; a drag is written back into it | Juno-2 (Heydon & Nelson, DEC SRC RR-131a, 1994): two views, hints rewritten on a drag. Sketch-n-Sketch ([PLDI 2016](https://arxiv.org/abs/1507.02988), [UIST 2019](https://arxiv.org/abs/1907.10699)) | A refinement. What may be new is the rule that a drag is written back only where exactly one instance path reaches the number, through components and `cycle` copies, and naming a thing when an edit first needs a name |
| `hint(…)` keeps a seed apart from a stated number | Juno-2's `VAR a ~ (x, y)`; Zoo KCL's `var` | Done before |
| An undefined name is a free unknown | METAFONT and MetaPost (Knuth): unknowns of linear equations | Done before in spirit |
| Units with rational exponents | Boost.Units; Kennedy's units in F#; Mathcad; Frink | Done before |
| A claim judged by the rank its rows add | The witness method (Michelucci & Foufou 2006; Thierry et al., CAD 2011); GeoGebra's Relation and Prove; GCLC's `prove` | The same algorithm. The three-way verdict as a statement of the language is a design contribution. It is a numeric test at one solution, not a proof |
| Which side of a line, and a distance to it as `\|g\| − d` | FreeCAD PlaneGCS's `ConstraintP2LDistance`; D-Cubed's half-space dimensions | Done before |

## The solver

| Solvent | Closest prior art | Verdict |
|---|---|---|
| A freedom blocked at second order (a tangency at its own contact) | The local dimension test (Bates, Hauenstein, Peterson & Sommese 2009; Wampler et al., MMT 2011); second-order rigidity (Connelly & Whiteley 1996) | Incremental: a cheap test for tangencies |
| Rows scaled by extent^degree, with an absolute rank tolerance | Dennis & Schnabel, ch. 7; equilibration | Known practice |
| Canonical records of the branch taken | Simulation of Simplicity (Edelsbrunner & Mücke 1990) | Done before |
| The block-triangular rescue | Ait-Aoudia, Jégou & Michelucci 1993; Modelica's block ordering | Done before |
| A drag whose cost follows the region it moves | Gleicher & Witkin 1991; Freixas, Joan-Arinyo & Soto-Riera, CAD 2010 | May be new as a combination |

## Traced loci

| Feature | Prior art |
|---|---|
| A point on a locus defined by constraints, solved both ways, for any sub-figure a user writes | Juno-2's existential predicates (`OnBezier(p, a, b, c, d) IS (E t ~ … :: …)`), compiled into one joint solve |
| The same in commercial sketchers, for any mechanism | Geometric constraint programming (Kinzel, Schmiedeler & Pennock, JMD 2006, doi:10.1115/1.2216735): a copy of the linkage per precision point |
| An inner Newton solve, with the traced curve's sensitivities by the implicit function theorem | Coros et al., SIGGRAPH 2013; Ha et al., RSS 2017 |
| A branch chosen by a triangle's orientation in a reference pose | LinkEdit, SIGGRAPH 2015 |
| A locus as a constraint's operand (incident, tangent, a point at a parameter) | Geometry Expressions (Todd, ADG 2006): one way only, the figure's position fixed |
| Tangency and curvature to a coupler curve, solved for the linkage | Geometric constraint programming with Bobillier constructions drawn by hand (Schmiedeler et al. 2011); nine-point synthesis (Wampler, Morgan & Sommese, JMD 1992): four-bars only |
| Loci inside constraint solving | Gao, Hoffmann & Yang, locus intersection, CAD 2004: internal, and sampled |

The mathematics is settled: a point on a locus is `∃u: p = π(q), G(q, u, θ) = 0`, the inner solve
is a Schur complement of the joint system (Wehage & Haug 1982), and tangency and curvature are its
first two derivatives. **What survives** is the packaging: tangency and curvature as relations
against the locus of any sub-figure a user writes, and against the envelope of a tool under a
motion, solved in one solve with the geometry that generates it, on one named curve instead of a
copy per contact. [motion-generation.md](motion-generation.md) has the scan for envelopes.

## Solids and the sheet

| Solvent | Closest prior art | Verdict |
|---|---|---|
| A body as a term with no order: its stock, what is in union, cut and common with it, said from anywhere | BOSL2's `diff()` and `tag("remove")`; Goldfeather's CSG normal form | A new combination |
| Faces named by the path of their operand | Classical CSG; Zoo KCL's tags; Manifold's face IDs; FreeCAD's element map | Incremental |
| Parts put together by their faces | RAPT (Ambler & Popplestone, *Artificial Intelligence* 6, 1975): `FACE … AGAINST FACE …`, positions worked out symbolically | Done before |
| Views and sections as outputs, hidden lines by casting rays | PADL-1 and PADL-2; Roth, *Ray casting for modeling solids*, CGIP 1982 | Done before |
| `clear` and `fits`, judged three ways with the faceting's error, and over a sweep | SolidWorks's interference check over a motion study | A new combination |

**`fits` is not RAPT's.** There it puts a shaft in a hole, a relation that places the part. Here
`claim head fits(0.15mm) trap` places nothing: it asks whether one solid is inside another with
that much to spare all round.

## Gears and generating sweeps

| Solvent | Closest prior art | Verdict |
|---|---|---|
| A gear as a blank less an exact sweep over the whole roll | BevelSim3D (Efstathiou & Tapoglou, 2021–22), at discrete cutter positions; Gleason CAGE and Klingelnberg KIMoS | May be new as part of a general constraint language |
| A sweep admitted or refused with a witness | Litvin & Fuentes 2004: the equation of meshing and the undercut condition; Adsul, Machchhar & Sohoni ([arXiv:1405.7457](https://arxiv.org/abs/1405.7457)) | Incremental |
| An interval certificate that a swept surface is regular | Hu's interval solid modelling, 1995 ([MIT](https://dspace.mit.edu/handle/1721.1/11447)); Reliable Sweeps (Zhang, Kim & Manocha 2009) | May be new as an application: the gear papers found check for singular points one point at a time |

## Swept volumes as fields

| Solvent | Closest prior art | Verdict |
|---|---|---|
| A sweep's field as a least value over time, cached, inside a Boolean | MERL's composite distance fields (Sullivan et al., CAD 2012); Erdim & Ilieş 2008; Keeter 2020; Barbier et al. 2025 | A combination. The part that may be new is a sound interval search over the roll inside a Boolean graph |
| Creases traced where the deciding operand changes, and kept in Delaunay refinement | CGAL's `Detect_features_in_image`; Ju et al., SIGGRAPH 2024; Lifted Surfacing 2025 | A new combination |
| Certified extraction, refusing what is ambiguous | Plantinga & Vegter 2004; Reliable Sweeps 2009; McConnell et al., *Certifying algorithms*, 2011 | Done in principle |

## What not to claim as new

- Seeds kept apart from stated numbers, and the source as the truth: Juno-2.
- Free unknowns from undefined names: METAFONT.
- Parts placed face against face: RAPT.
- Claims judged by rank: the witness method.
- A swept tool's field cached: MERL.
- A point on a locus, and a locus's sensitivities: Juno-2, geometric constraint programming, Coros
  et al.
- A branch chosen by orientation: LinkEdit.
- The mathematics of envelopes and undercut: Litvin.

**What may be new is the whole path**: a short text in a constraint language, solved and swept, out
to a checked file to make the part from. No system found does all of it.

## Measured

Two of the comparisons above, as numbers (#61): `cargo run --release -p gcs-core --bin bench
compared`, on a 2.3 GHz Xeon, medians. The other systems were not run: each comparison is between
two ways of doing the thing here.

**One traced curve against a copy of the linkage per contact**, which is how geometric constraint
programming holds a coupler curve to points. A four-bar's six lengths are unknown, and its coupler's
point is to pass through `n` given points. Both ways find the same lengths.

| Points | Traced: unknowns | solve | Copied: unknowns | solve |
|---|---|---|---|---|
| 1 | 17 | 0.50 ms | 17 | 0.05 ms |
| 2 | 18 | 1.0 ms | 26 | 0.09 ms |
| 4 | 20 | 2.0 ms | 44 | 0.22 ms |
| 6 | 22 | 2.9 ms | 62 | 0.40 ms |

The trace adds one unknown a contact and a copy adds nine, and **the copies solve 7 to 11 times
faster**: a trace solves its linkage again inside each evaluation. What a trace saves is what is
written, and the drawing has one curve to name. It is not the faster way to solve a linkage this
small.

With every length given, a point carried once round the curve costs less on the trace (0.006 ms a
frame against 0.027 ms, in 72 frames). Neither way left the branch it began on, in as few as three
frames a turn, whether or not the linkage states which way round its pins stand. In three frames a
turn the copy stopped short of the pointer once.

**A drag's frame against what it moves.** A drag that moves three points costs 0.007 to 0.008 ms a
frame in a drawing of 37 points and in one of 5125. Pulling the loose end of a chain of 128 folded
links straight on moves more of it the farther it goes, over forty frames:

| Pulled | Points moved | Median frame | Worst frame |
|---|---|---|---|
| 5 mm | 3 | 0.006 ms | under 0.1 ms |
| 20 mm | 10 | 0.03 ms | 0.1 ms |
| 40 mm | 20 | 0.08 ms | 0.2 ms |
| 80 mm | 39 | 0.3 ms | 2 ms |
| 120 mm | 62 | 0.4 ms | 3 ms |
| 200 mm | 98 | 0.3 ms | 3 ms |

Nine more such chains in the drawing change none of these. So a frame costs the region it moves and
not the drawing. Past 48 bodies (`decompose::WAVE_MAX`) the plain drag takes over. The worst frame
was 370 ms while a region too short to reach the pointer was solved for before it was grown (#1714).

**What these do not show.** One linkage and two figures, on one machine. Nothing is said of a longer
mechanism, of tangency or curvature to a trace (which a copy can only hold by a construction drawn
for it), of a drag with the lengths left free, or of any other program.

## Not verified

- Whether D-Cubed's evaluated parametrics can depend on variables being solved, and whether it
  does anything like the drag above.
- Todd, *Mathematics in Computer Science* 2020 (doi:10.1007/s11786-020-00490-0).
- Gao et al., ADG 2000 and CAD 2002.
- Baskar & Plecnik, ARK 2020, on higher-order synthesis of four-bars: not read in full.
