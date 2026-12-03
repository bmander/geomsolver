# The kernel's `Option`s, read once (#1080)

#1080 asks that every public function of `cad-kernel` returning an `Option` be read once: a `None`
that *is* the answer (no normal at a pole, not a plane, no shared face) stays an `Option`; a `None`
that *refuses* (a search that gave up, an `Err` swallowed with `.ok()?`, a fit whose system was
singular) is to become the kernel's error, carrying its kind and witness.

The reading below is that pass, against the tree as #1080 left it.  One conversion landed with
#1080: `Complex::cell_at` answers `Result<Option<usize>, KernelError>` — `None` where the point lies on
the complex's faces, the cells' refusal where they could not be found.  The rest are **not converted
yet**, on purpose: #1085's rule for this work is that no message the solver prints changes, and
almost every refusal here reaches a caller that prints its own guessed reason ("shares no face",
"could not be fitted (it is degenerate)", "no sheet at …").  Carrying the true reason up would change
those words, so each conversion is its own change, made where its messages are meant to change, the
callers that fall back by design last.

**140 functions** (`pub fn`, methods included, `pub(crate)`/`pub(super)` excluded; signatures joined up to their `{`; 125 `pub(crate)` ones not counted): **ANSWER 76**, **REFUSAL 29**, **MIXED 35**. Of the 64 REFUSAL/MIXED, **39 swallow an `Err` (`.ok()?`, `let Ok(..) else`, or a `Refused` arm mapped to `None`)**, and 6 refuse only by an unsupported kind (marked *unsupported*, a softer case).

The issue's 248 is not this count (with `pub(crate)` added it is 265); it was presumably counted another way. Two signatures a naive grep catches are not `Option` returns (`sew::sewn_open` and `roots::bracketed_root` take an `Option` argument), and four it misses span lines (`cubic::fit_sampled`, `fit_held`, `nurbs::fit_net`, `fit_curve`).

**Call sites** were counted by compiling a scratch copy of the workspace with `#[deprecated]` on each of the 64 (`cargo check --workspace --all-targets`): every use in every crate, tests and examples included, re-exports excluded — so generic names (`point`, `at`, `new`, `read`) are counted exactly. `src` covers cad-kernel, gcs-solve, gcs-core, gcs-cli, gcs-ffi.

**Patterns worth acting on first**

- *Refusal read as the answer.* `boolean::glued` (callers say 'shares no face'), `Surface::parallel`/`normal_moved` (callers say 'closes onto a curve or a point' / 'swept past the centre' even for an unsupported kind), `nurbs::fit_net`/`fit_curve` (callers say '(it is degenerate)'), `roots::newton_onto` (caller says 'no ball touches all three faces'), `query::enclosed_crossings` (`unwrap_or_default()`: a search over budget becomes 'no crossing, left unsplit'), `admission::Lone::read` (a prism whose cutter build failed becomes 'not a prism', another road taken).
- *A `Refused` with its witness dropped:* `query::curve_curve` maps `Meets::Refused(_)` to `None` (ellipse–circle, turned–circle).
- *`Trajectory::at`/`pose(..).ok()?`*: the whole swept tube/rings/depth family (`Tube::spine/point/at/side/on_end/depth_at`, `Collar::new/ab/point`, `depth::sheet/label_at`) drops the trajectory's `Err`; those `None`s then reach ~40 `ok_or_else(|| failed("no sheet/end pose/partner at …"))` sites in `tube/faces.rs`.
- *Fits and interpolations* (`cubic::*`, `nurbs::interpolate*`, `fit_*`, `net_parameters`): None = degenerate input or singular collocation; ~20 callers rebuild a reason ('could not be interpolated/fitted').
- *Fallback by design* (convert last, or keep with a reason inside an `Err` the caller ignores): `Surface::foot_from`, `linalg::null_full_row_rank` (SVD next), `Tube::jacobian_bound`/`contact_bound` (subdivide), `query::curve_curve`'s no-closed-form arm, `swept::through::cut` ('for the others to read').

## REFUSAL and MIXED

`file:line` is under `rust/cad-kernel/src/` (line of the `pub fn`). **[Err swallowed]** marks an `Err` (or a `Refused`) dropped inside the function.

| file:line | fn | class | why None is a refusal | call sites | callers fall back or fail |
|---|---|---|---|---|---|
| boolean.rs:166 | `boolean::glued` | MIXED | answer: no shared face; refusal: after a shared face is found, cut_at fails (edge not a curve) or runs no longer pair after cutting | 5 src, 3 test | fail: fillet::joined, build.rs (drafted prism), recipe chain each say 'shares no face/section' — the refusal is misreported as the answer; recipe's grown/glued loops try the next piece first (fallback), then fail |
| complex.rs:575 | `Complex::cell_at` | MIXED, converted (#1080) | answer: point on the complex's faces; refusal: self.cells().ok()? swallows Err (cells could not be found) **[Err swallowed]** | 0 src, 3 test | no caller in src (tests only) |
| cubic.rs:279 | `cubic::interpolating_ctrl` | REFUSAL | too few points, non-finite, coincident points; singular collocation (via _at) | 1 src | propagate: gcs-solve model/construction.rs `?` into an Option |
| cubic.rs:303 | `cubic::interpolating_ctrl_at` | REFUSAL | bad knots, singular LU, non-finite solve | 3 src | fail: swept/region.rs 'could not be interpolated'; propagate inside cubic.rs |
| cubic.rs:351 | `cubic::fit_sampled` | REFUSAL | no fit within tol | 2 src, 1 test | fail: swept/region.rs, swept/planar.rs 'could not be fitted within …' (the reason is guessed as tolerance) |
| cubic.rs:366 | `cubic::fit_held` | REFUSAL | no fit within tol; BSpline::new(..).ok()? swallows Err; interpolating_ctrl_at refusal propagated **[Err swallowed]** | 2 src, 4 test | propagate: gcs-solve solid/cad.rs fit_stretch → fit_curve → ok_or_else(unfitted) (fail) |
| geom.rs:489 | `Pipe::feet` | MIXED | answer: carry not a screw; refusal: isolate::roots_at(..).ok()? (search gave up/build stopped) swallows Err **[Err swallowed]** | 0 src, 1 test | no caller in src (one test); its twin `feet_over` is what nearest_feet uses |
| geom.rs:500 | `Pipe::nearest_feet` | MIXED | answer: not a screw; refusal: feet_over roots_at .ok()? swallows Err **[Err swallowed]** | 1 src, 1 test | propagate: geom.rs pipe_uv `?`, whose None the inverse falls back from (fallback) |
| geom.rs:597 | `Pipe::returns` | MIXED | answer: screw does not turn; refusal: isolate::solve(..).ok()? (search gave up) swallows Err **[Err swallowed]** | 3 src, 2 test | fail: swept/closed/twist.rs maps None to `refused()`; propagate: ssi.rs pipes_meeting `?` (that caller then traces generally: fallback) |
| geom.rs:1769 | `Surface::foot_from (doc hidden)` | REFUSAL | Newton from the hint (net_newton / continued_foot) does not settle | 7 src, 4 test | fallback: every caller (query.rs inverse, swept/general, swept/sheet, step_read/topology) filters or falls to the global foot |
| geom.rs:1999 | `Surface::parallel` | MIXED | answer: offset has none past a radius / no closed form; refusal(unsupported): kinds whose second partials are not read (curve turned, blend, family, image) | 8 src, 4 test | fail, reason guessed: fillet.rs/fillet/smooth.rs say 'closes … onto a curve or a point' or 'have no offset surfaces' for every None, unsupported kinds included; smooth.rs:463 returns None (propagate) |
| geom.rs:2019 | `Surface::normal_moved` | MIXED | answer: radius reaches nothing; refusal(unsupported): any other kind (has_normal_moved false) | 2 src, 3 test | fail, reason guessed: build.rs 'has no parallel', offset.rs 'swept past the centre … no point stands that far off it' for every None |
| nurbs.rs:156 | `BSpline::derivative_bounds` | REFUSAL | unsupported: rational curve has no bounds computed | 2 src | fallback: trajectory/along.rs stores the Option; propagate: ssi.rs section_bounds `?` (then 'cannot be searched') |
| nurbs.rs:602 | `nurbs::interpolate` | REFUSAL | degenerate input (<2 points, parameters not increasing) or singular collocation (lu_factor fails) | 41 src, 4 test | mixed: ~16 propagate `?` into Option fns, ~10 fail with 'could not be interpolated'/'a row not interpolated', 3 fallback (ssi.rs `else { break }`, meeting.rs, rings.rs let-else) |
| nurbs.rs:1039 | `Net::joined_u` | MIXED | answer: sheets do not so meet; refusal: net.check().ok()? swallows Err of the joined net **[Err swallowed]** | 3 src, 2 test | fallback: fillet.rs:185 tries the other order; propagate: fillet.rs:300 `?` |
| nurbs.rs:1097 | `Net::extended` | REFUSAL | unsupported: rational net | 3 src, 4 test | fallback: fillet.rs:3239 returns the surface unextended; fail: swept/sheet.rs 'a sheet's face is rational' (here the reason is right) |
| nurbs.rs:1141 | `nurbs::fit_net` | REFUSAL | interpolation of a row/column fails (singular collocation) inside the doubling | 7 src, 8 test, 1 example | fail: fit.rs 'could not be fitted (its surface is degenerate)' (reason guessed), tube/faces.rs, spill.rs 'not fitted' |
| nurbs.rs:1257 | `nurbs::fit_curve` | REFUSAL | interpolate fails (degenerate/singular) | 7 src, 1 test | fail: fillet.rs, spill.rs ×3 'could not be fitted', step.rs '(it is degenerate)' (guessed); propagate: step.rs fitted_stretches `?` |
| nurbs.rs:1452 | `nurbs::interpolate_net` | REFUSAL | degenerate grid (net_parameters) or interpolation fails | 2 src, 7 test | fail: gcs-solve brep/sweep/sector.rs 'the side's grid could not be interpolated'; internal via interpolate_creased |
| nurbs.rs:1468 | `nurbs::interpolate_creased` | REFUSAL | stretch between creases has fewer than four rows; degenerate grid; interpolate fails; net.check().ok()? swallows Err **[Err swallowed]** | 1 src, 1 test | fail: swept/sheet.rs 'the sheet grid could not be interpolated' |
| nurbs.rs:1499 | `nurbs::net_parameters` | REFUSAL | degenerate grid: <2 rows/columns, wrong length, coincident points (parameters not increasing) | 3 src, 1 test | fail: swept/sheet.rs 'the sheet's rows have no parameters'; propagate inside nurbs.rs |
| query.rs:85 | `query::curve_curve` | MIXED | answer: no closed form for these kinds; refusal: curve_surface's Meets::Refused(_) (a certified search that gave up, with its Refusal/witness) dropped as None (ellipse-circle, turned-circle) **[Err swallowed]** | 3 src, 15 test | fallback: boolean.rs:3081 samples instead; query::crossings_in tries screwed/carried readings next; propagate: swept/shadow.rs `?` |
| query.rs:411 | `query::enclosed_crossings` | MIXED | answer: the curves meet shallower than SHALLOW (one runs along the other, which the caller reads as "left unsplit"); refusal: the enclosure pairs do not thin out within the budget (>256 leaves or the 4096-step stack left) | 2 src, 3 test | fallback that hides the refusal: boolean.rs:1650 and :3786 `.unwrap_or_default()` — a search over budget is read as 'no crossing, left unsplit' |
| ssi.rs:3302 | `ssi::derivative_bounds` | REFUSAL | unsupported: no bounds for extrusion/revolution/sheet/family/offset/tube (and blend sections section_bounds can't read) | 2 src, 1 test | predicate: ssi::searched_over is `.is_some()`; fail: ssi.rs:3556 rebuilds the reason 'a {} cannot be searched' |
| trajectory.rs:443 | `Extremes::enclosed` | REFUSAL | Interval::new(..).ok()? swallows Err: a sample box that is no interval (NaN or crossed bounds), undocumented **[Err swallowed]** | 2 src | propagate: trajectory/along.rs and gcs-solve motion/track.rs return it as their own Option |
| turned.rs:439 | `turned::Exact::bounded (method)` | REFUSAL | an interval reading left its domain over the stretch: no enclosure where one exists | 0 src, 2 test | no caller in src (tests only) |
| fillet/smooth.rs:488 | `fillet::rolls_on` | MIXED | answer: the crease does not go on across a seam (carried None); refusal: meeting(b,at,tol).ok()? swallows Err **[Err swallowed]** | 1 src | propagate: gcs-solve solid/lowering/piece.rs `?` (the piece then built as its own) |
| step_read/geometry.rs:160 | `step_read Flat::scaled` | REFUSAL | unsupported: conic scaled unevenly; non-finite scale | 1 src, 1 test | fallback/drop: step_read/topology.rs filter_map drops the pcurve |
| util/linalg.rs:417 | `linalg::null_full_row_rank` | REFUSAL | matrix short of full row rank (or more rows than columns): refused for SVD to read instead | 1 src | fallback by design: gcs-solve diagnose/parts.rs falls to the SVD |
| util/roots.rs:190 | `roots::least_norm_step` | REFUSAL | gradients dependent (degenerate system), or wrong row count | 4 src, 5 test | fallback: geom.rs ×2 `else { break }`; propagate: roots::newton_onto, traced.rs `?` |
| util/roots.rs:216 | `roots::newton_onto` | REFUSAL | gradients dependent, non-finite step, read() ended, or 40 steps do not settle | 10 src, 4 test | propagate: gcs-solve crease/trace, lowering.rs `?`; fail, reason guessed: lowering/piece.rs 'a corner where no ball touches all three faces'; spill.rs, boolean.rs propagate/filter |
| swept/admission.rs:425 | `admission::Lone::read` | MIXED | answer: the tool is no lone prism; refusal: Errs swallowed building it (face at() Err, offset::plane_loop(..).ok()?, build::offset(..).ok()?, Cutter::extruded(..).ok()?) **[Err swallowed]** | 2 src, 3 test | fallback: swept/dispatch.rs and gcs-solve sweep_contacts.rs take another road (revolved cutter) — a prism whose cutter failed to build is silently read as 'not a prism' |
| swept/depth.rs:157 | `depth::sheet` | MIXED | answer: the contact has no such root; refusal: rings::rates(..).ok()? and path.pose(t).ok()? swallow Errs **[Err swallowed]** | 4 src, 5 test, 24 example | propagate: depth.rs ×3 `?`; skip: depth.rs:686 `continue` |
| swept/depth.rs:178 | `depth::label_at` | MIXED | answer: no root near; refusal: path.at(t).ok()? swallows Err **[Err swallowed]** | 1 src, 5 test, 19 example | propagate: depth.rs:655 `?` |
| swept/depth.rs:186 | `depth::far_depth` | MIXED | answer: no sheet point / not a far cover; refusal: cover(..).ok()? swallows Err (and sheet's) **[Err swallowed]** | 1 src, 2 test, 5 example | skip: depth.rs:674 filter_map drops the label |
| swept/planar.rs:265 | `InnerEnvelope::point` | MIXED | answer: piece index out of range; refusal: solve_at Newton does not settle / leaves reach, setting.rigid(..).ok() swallows Err **[Err swallowed]** | 7 src, 2 test | fallback: planar.rs NaN, gcs-solve solid/accuracy.rs map_or(INFINITY) / if-let |
| swept/planar_cut.rs:101 | `planar_cut::cut_at` | MIXED | answer: program is no motion / a line carried along itself has no cut; refusal: root not found or singular | 2 src, 8 test | fail: swept/extruded.rs:533 refused 'the section at …'; filter: extruded.rs:72 |
| swept/region.rs:691 | `SweptRegion::point` | MIXED | answer: the candidate's contact leaves its edge; refusal: Setting::rigid(u).ok()? swallows Err **[Err swallowed]** | 11 src | mixed: region.rs NaN / let-else / filter_map; fail: upright.rs 'a region's run cannot be read'; gcs-solve accuracy.rs map_or / `?` |
| swept/rings.rs:3856 | `rings::Collar::new` | MIXED | answer: the meridian is no arc's / (A,B) singular there; refusal: path.at(t).ok()? swallows Err, rates None **[Err swallowed]** | 2 src, 2 test, 1 example | propagate: swept/closed.rs and tube.rs (a None collar: no hole/pinch charted) |
| swept/rings.rs:3869 | `rings::Collar::ab` | REFUSAL | path.at(t).ok()? swallows Err (the arc check is an invariant of a built Collar) **[Err swallowed]** | 14 src, 1 test | propagate: rings.rs/tube.rs/faces.rs `?` (12 of 14); fallback: tube.rs:1151 map_or(rho) |
| swept/rings.rs:3890 | `rings::Collar::place` | REFUSAL | Newton does not settle, nor from rho/2 | 8 src, 1 test | propagate `?` ×5; predicate: tube.rs:1204 `.is_some()` (a collar is fresh where it settles); NaN: tube.rs:257 |
| swept/rings.rs:3926 | `rings::Collar::point` | REFUSAL | place does not settle; path.pose(t).ok()? swallows Err; on_arc None **[Err swallowed]** | 1 src, 2 test, 2 example | fail: rings.rs:4055 'the collar's meridian not read' |
| swept/rings.rs:4030 | `rings::Collar::hole` | REFUSAL | place does not settle somewhere round the rim ("rim not read") | 1 src, 1 test | propagate: swept/closed.rs and_then (no hole) |
| swept/through.rs:133 | `swept::through::cut` | MIXED | answer: the shadow rule does not apply (not a slide, not carried wholly through); refusal: within() drops the shadow's Err (any Unbuilt but Budget, printed only under debug), a prism's build Err, path.pose(..).ok()? **[Err swallowed]** | 0 src, 1 test | no caller in src (a test asserts None); production uses the pub(crate) `within`, which carries the same drop |
| swept/tool.rs:51 | `swept::tool::Tool::corner` | MIXED | answer: face index miss; refusal: every probe fails (ToolSurface::at(..).ok() swallows Err, turn_of None) **[Err swallowed]** | 3 src | forwarded unchanged by three trait impls (admission.rs, constant_twist.rs, gcs-solve sweep_contacts.rs) |
| swept/tube.rs:124 | `Tube::spine` | REFUSAL | path.at(t).ok()? swallows Err (the only None) **[Err swallowed]** | 7 src, 3 example | propagate `?` ×6; map: tube.rs:1372 |
| swept/tube.rs:138 | `Tube::point` | MIXED | answer: spine singular (a pinch, the collar's chart); refusal: spine's path.at Err swallowed **[Err swallowed]** | 19 src, 8 test, 7 example | mixed: ~9 propagate `?`, 4 fail 'no sheet at a cut/corner …' in tube/faces.rs, 3 NaN/INFINITY fallbacks |
| swept/tube.rs:155 | `Tube::jacobian` | MIXED | as point (pinch answer / path Err swallowed) **[Err swallowed]** | 7 src, 3 test, 8 example | propagate `?`; predicate: faces.rs:1077 is_some_and |
| swept/tube.rs:163 | `Tube::kernel` | MIXED | as point; parallel rates **[Err swallowed]** | 2 src, 2 example | propagate `?` ×2 |
| swept/tube.rs:173 | `Tube::jacobian_gradient` | MIXED | as jacobian at four neighbours **[Err swallowed]** | 3 src, 1 example | propagate `?` |
| swept/tube.rs:182 | `Tube::depth_at` | MIXED | answer: on the core circle's axis; refusal: path.pose(tau).ok()? swallows Err **[Err swallowed]** | 6 src, 4 test, 6 example | propagate `?` ×3; fallback map_or(INFINITY) ×2; fail: faces.rs 'no depth on a corner's join' |
| swept/tube.rs:197 | `Tube::reading(side,θ,t)` | MIXED | point (pinch/Err) then cover (Err swallowed) **[Err swallowed]** | 1 src, 1 test, 2 example | predicate: faces.rs:1339 `_ => false` (None read as not kept) |
| swept/tube.rs:203 | `Tube::cover` | REFUSAL | depth::cover(..).ok() swallows Err after the certified reading gives none **[Err swallowed]** | 2 src, 2 test, 2 example | propagate: Tube::reading, Depth::reading |
| swept/tube.rs:257 | `Tube::at` | MIXED | answer: sheet pinch; refusal: path.at(..).ok()? swallows Err; collar/band readings that do not settle **[Err swallowed]** | 41 src, 11 test, 2 example | mixed: ~16 fail 'no sheet/band/end pose at …' in tube/faces.rs, ~9 propagate `?`, ~12 NaN/false fallbacks in readers |
| swept/tube.rs:283 | `Tube::side` | MIXED | answer: deep in the pinch's hole / beyond a band's seam (another chart's); refusal: path.at(..).ok()? swallows Err; jacobian/at refusals propagate **[Err swallowed]** | 8 src, 4 test, 2 example | propagate `?` ×5; predicate is_some_and ×1; field closure |
| swept/tube.rs:453 | `Depth::reading` | MIXED | answer: point not kept (a hole's, a side not bounding); refusal: Tube::cover's swallowed Err and at()'s **[Err swallowed]** | 9 src, 4 test, 5 example | predicate/propagate: membership, faces.rs (`_ => false`), tube.rs `?` |
| swept/tube.rs:647 | `Tube::jacobian_bound` | MIXED | answer: sign not proved over the cell (sound, the subdivision goes on) / no motion rates; refusal: spine's path.at Err swallowed **[Err swallowed]** | 1 src, 1 test, 3 example | the zero-set field's bound: None = subdivide further (fallback by design) |
| swept/tube.rs:719 | `Tube::contact_bound` | MIXED | answer: sign not proved / no motion rates; refusal: path.at(..).ok()? swallows Err **[Err swallowed]** | 1 src, 1 test | as jacobian_bound (subdivide further) |
| swept/tube.rs:1147 | `Pinch::rim` | REFUSAL | Collar::place does not settle | 7 src, 1 test | fail: tube/faces.rs ×3 'the pinch's rim not read'; propagate collect::<Option>; NaN ×1 |
| swept/tube.rs:1292 | `Tube::net_point` | MIXED | answer: sheet pinch (point None); refusal: ring.ab/spine/path.at(..).ok()? swallow Errs, collar ab Err **[Err swallowed]** | 2 src, 3 test | fallback: NaN into a fit's sampler (tube.rs, faces.rs) — the fit then misses |
| swept/tube/band.rs:539 | `Tube::band_at` | MIXED | as Tube::point (pinch answer / path Err) **[Err swallowed]** | 1 src, 4 test | propagate via Tube::at |
| swept/tube/band.rs:548 | `Tube::band_side` | MIXED | as Tube::jacobian **[Err swallowed]** | 1 src, 1 test | propagate via Tube::side |
| swept/tube/faces.rs:65 | `tube::faces Tube::on_end` | REFUSAL | path.pose(..).ok()? swallows Err (the only None) **[Err swallowed]** | 12 src, 1 example | fail: tube/faces.rs ×7 'no end pose at …'; propagate `?` ×4; NaN ×1 |
| swept/tube/faces.rs:95 | `tube::faces Tube::partner` | REFUSAL | on_end's pose Err swallowed; settled/settled_on Newton does not settle; in a sheet that cannot be read **[Err swallowed]** | 7 src, 1 test | fail: tube/faces.rs ×6 'no partner of …'; propagate in membership.rs |

## ANSWER (stay as `Option`)

- affine.rs:78 `similarity` — not a similarity (predicate reading)
- canal.rs:116 `ball` — not a ball
- contact.rs:120 `normal_velocity` — normal undefined (pole/apex)
- contact.rs:137 `ring_contact` — not a ring surface / normal undefined
- contact.rs:158 `ruling_contact` — not a ruled surface
- contact.rs:168 `plane_contact` — not a plane
- fit.rs:324 `face_net` — not a net-written face (refusals already Some(Err))
- flush.rs:36 `flushed` — no face moves
- geom.rs:109 `through_span` — every box empty
- geom.rs:558 `radian` — does not turn
- geom.rs:580 `spread` — circle reaches the axis
- geom.rs:769 `carried_gap` — patch carried_uv does not read (kind check)
- geom.rs:925 `pipe` — not a pipe patch
- geom.rs:1751 `normal` — normal undefined
- geom.rs:1957 `offset` — no point stands d off / no closed form
- geom.rs:2374 `axis` — not a surface of revolution
- geom.rs:2416 `new` — sheet is no screwed line's
- geom.rs:2833 `surface` — offset not a surface
- geom.rs:2890 `period` — not periodic
- geom.rs:3041 `exact_span` — not an exact-span curve
- geom.rs:3268 `curve_domain` — a line is unbounded
- graph.rs:84 `brep` — not a leaf
- nurbs.rs:97 `looped` — does not close smoothly
- plane2.rs:61 `meet` — the two carriers are one carrier
- query.rs:1866 `domain` — unbounded surface
- recipe.rs:96 `offered` — lookup of a stratum may miss
- slid.rs:112 `folded` — regular all along (no fold)
- slid.rs:122 `meets_again` — no meeting again
- ssi.rs:555 `cone_apex_of` — not a cone / no finite apex
- ssi.rs:3439 `disc_reach` — not shown (sound conservative verdict, by design)
- step_file.rs:36 `list` — value accessor: not a list
- step_file.rs:37 `reference` — value accessor: not a ref
- step_file.rs:38 `number` — value accessor: not a number
- step_file.rs:40 `word` — value accessor: not an enum
- step_file.rs:41 `text` — value accessor: not a string
- step_file.rs:42 `logical` — value accessor: not .T./.F.
- step_file.rs:44 `name` — value accessor: not a string
- step_file.rs:46 `measure` — value accessor: not a measure
- step_file.rs:117 `simple` — entity not simple
- step_file.rs:118 `part` — part lookup by name
- step_file.rs:566 `find` — entity lookup by id
- topo.rs:453 `outward` — no normal at a pole
- topo.rs:1079 `turned` — predicate: loop does not turn against sense
- trajectory.rs:193 `axis` — twist does not turn
- trajectory.rs:257 `passing` — a turn holds it always or never
- trajectory.rs:694 `screw` — not a twist
- trajectory.rs:702 `fixed_point` — motion holds no fixed point
- step_read/geometry.rs:1193 `turned` — a line (or a kind the reader never gives) has no net of revolution
- util/interval.rs:226 `bounds` — empty interval
- util/json.rs:30 `get` — json key lookup / not an object
- util/space.rs:25 `normalised` — zero vector has no direction
- util/space.rs:91 `orthocentre` — degenerate triangle has no orthocentre
- util/space.rs:102 `circumcentre` — degenerate triangle has no circumcentre
- util/space.rs:111 `triangle_normal` — degenerate triangle has no normal
- util/interval/minimum.rs:48 `band` — search converged: no band
- recipe/plan.rs:692 `reads` — the walk does not know a lowered node's reads (unknown by design)
- swept/constant_twist.rs:885 `cylinder` — characteristic is not one ring
- swept/constant_twist.rs:1194 `once_round` — not a whole turn
- swept/constant_twist.rs:1200 `crossing` — no crossing
- swept/cutter.rs:387 `turned` — a prism does not turn
- swept/cutter.rs:441 `prism_profile` — not an undrafted prism
- swept/cutter.rs:447 `prism_walks` — not a prism
- swept/cutter.rs:533 `face_of` — a fan / prism side has no face
- swept/depth.rs:898 `cover` — no other basin holds it
- swept/depth.rs:924 `edge_on` — the ends do not bracket a change (precondition reading)
- swept/extruded.rs:195 `read` — the prism under the program is not a screw's sheet (shape/motion tests)
- swept/general.rs:444 `ended_on_rail_of` — test helper: the branch is not ended on a rail
- swept/read.rs:75 `witness` — names no face point
- swept/region.rs:722 `matching` — regions not alike loop for loop
- swept/region.rs:1043 `first_alike` — tool steps on (no period)
- swept/rings.rs:3649 `touched_whole` — no arc touched whole
- swept/surface.rs:160 `flat` — meridian not a line square to the axis
- swept/tool.rs:120 `revolved` — not a revolution
- swept/trace.rs:281 `sheared` — no slope helps
- swept/tube/band.rs:532 `band_holding` — no band holds the place
- swept/tube/membership.rs:42 `depth` — held or unread membership has no depth (variant reading)
