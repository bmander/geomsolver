# Motions, generation and swept export

Part of the [contract](../../CLAUDE.md) the code is held to. Read it when you touch `motion.rs`,
`generate.rs`, `solid/admission.rs`, `brep/sweep`, the kernel's `trajectory.rs` or `contact.rs`,
or the native export. An issue number (#n) or a
spec version ([0.n], see the [language changelog](../solvent-changelog.md)) says where a rule came
from.

**A swept cut's faces are named by the cutter's faces that made them** (#212): a traced sheet's
contacts each know the cutter piece they came from (`contact_trace::Station::starts`, `Loop::starts`,
a convex corner's fan `cutter::FAN`, unnamed), the rows are laid band by band so every column that
reaches the blank crosses from one cutter face to the next on one row (`Anchors`, `Rows::Walk` only;
a margin column crossing otherwise keeps walk-length rows), and the fitted net is cut there
(`Fitted::faces`, `build::sheets`, edges shared) — `Fitted::face` stays the one judged fit. Each
band is named by its face's path in the cutter (`Cutter::face_of` → `Sectioned::face_of`, a step
tagged by its profile edge; routes `SweptCut::routes`) and each placed copy keyed by its placement
(`cad::SweptCut::key`, `brep::recipe::NAMED`); a boolean never renames. The meridian blank and
`recipe::build` name faces by node too. `BodyFaces::read` reads a swept body (`solid::exact::swept`,
`exact::named`), `face_paths` lists a sweep's cutter faces and a region's terms, a region's term is
named by the set its body used (`Worded::through`), and `faces::face_source` reads a path back to its
analytic surface: a term's or a revolution's face (`RevolvedSurface`, `moved` by placements), or a
cutter face's envelope under the sweep (`FaceSource::Swept`, `within` the cutter's own placement).
The analytic snapshots are made of parts too (`GeneratedEnvelope::new`, `TrimmedPatch::of_envelope`,
`EnvelopeSeam::new` with structural ends, `BoundarySeam::new`, `SurfaceSeam::new`,
`BoundaryVertex::new`, `JunctionVertex::new`, `SpatialEdge::new`, `SpatialFaceBoundary::new`).
`tests/swept_faces.rs` is the gate.

A prism's sheet under a motion in its section's plane (`swept::extruded`, a rack's) is cut and
named the same way, by the side of the prism each stretch is a section of (`cutter::side_tag`; the
prism read off a B-rep names each side by its face, `Cutter::sided`) (#904 C9): it was one face with
no name, so `body.indexed[0].left` answered to nothing. A body built as **one sector turned round** is
named as one built whole: each copy's cut faces under the placement that stands there
(`Sector::keys`, `pattern::Built::rename`), where every copy had carried the sector's own
placement, one tooth space's name on all of them. A copy's spline edges are cut
to their stretch as its sheets are (`pattern::pattern`), an edge between two of a sheet's faces
being drawn along the whole of the cutter's. A planar sweep's envelope and a planar
subtraction's region are one surface over every side of the cutter: their faces are named by the
cut alone, and what names one of the cutter's faces there is told which cannot be read
(`BodyFaces::unnamed_over`). Gate: `rounds_on_swept.rs`, and the kernel's `swept_named.rs`.

**A frame's joint is its motion** (#383 stage 3, [frames plan](../frames-plan.md)): a frame's
`axis`, `ratio` and `advance` are minted where a reference names them (`Expansion::joints`, read in
`program::entities` by `Sketch::mint_joint`: an `AxisE`, its direction seeded along z then by
`seed_joints` from what holds it, and two parameters, ratio 1 and advance 0) and held by
ordinary relations: `std.motion`'s relation words `turns`, `screws`, `spins` (about the axis through
`o` square to `o.plane`) and `slides` ([0.154], #464).  The components `std.Turn`, `std.Spin` and
`std.Slide` they replaced are retired ([0.176], #562): each stated a fact about the frame it was
given, which no definition may (`tests/joint_words.rs`).  A `fix` of a joint holds its numbers to
what they are — a ratio a plain number, an advance a length (E103) — whoever states it, so a word
handing its own on (`f turns(2mm) l`) is refused as the components' typed formals refused it.
A `fix` in a word's body is held within, as a component's is (`ResolvedRelation::worded`), so a reconcile does not write it again at the root.  Before
the solve `program::motions` reads each joint's kind off its holding statements — `fix`'s
`ratio`/`advance` slots, `coincident` with a line or point, `parallel` with a view's normal — and
pushes the `MotionDef` the readers know: a line with a ratio stated 0 `Translation`, a line
`Rotation`, a
view's point with the axis square to it `Turn`, anything else `Joint { axis, ratio, advance }`,
which `Family::read` reads (ratio 0 a translation), the held steps read about the joint's own axis
as the solve places it (#366, [frames.md](frames.md)) and the planar program refuses.
A joint's number no `fix` states is the solve's (stage 5); a measured one is E107.  The joint's
`motion` is that node; a frame without a joint is the world.  `motions::reading_of` is every
reading's one entry (`under:` on a solid, envelopes, meshings, held and planar and extruded
envelopes, sweep claims, `under:` relations): the frame `under:` names (`reading`), or with
`under:` left out what the tool rides on ([frames.md](frames.md)), seen from another frame as
`relative(source, observer)`, memoized as `"m seen from g"`; a frame with no joint read `under:`
"does not move".  A traced body takes a frame formal as its motion's steps (no columns at
rest), `seen_from` composing them, and `traced::{lifted, columns, theta}` read a frame argument's
joint.  `motion::evaluate` takes radians, returns exact pose and derivative via
`Sketch::world_point`; relative is observer inverse times source.  Cycles and depth over 64
refused.  `gcs_frame_sample` (browser `core/frame.ts`, six doubles) samples a frame's joint and
`gcs_frame_moves` says whether it has one.  `motion(…)`, `m: motion`, `relative_to:` and `phase:`
are refused naming what they became, and no motion has a phase: `MotionDef`, the steps
`motion::Family` and `envelope::held` read and the planar tape (`generate::Op::Turn`) turn by the
ratio times the roll alone.  `tests/frames.rs` is the gate.
**A chain** (#383 stage 1, [frames plan](../frames-plan.md)): `Sketch::chain(outer, inner)` is the
pose `outer(τ)·inner(τ)`, lowered as it is pushed and never evaluated as a new step: two joints
over one axis entity (one line, one centre) whose numbers are stated fold to one joint, ratios
and advances adding (so `Family::screw`/`turning` and the generating classes read a train on one
shaft as its one turn); any other pair is `Relative { source: inner, observer: inv }` over a
minted `MotionDef::Inverse { of: outer }` — a joint's inverse runs back (numbers negated), a
relative's swaps its sides — read so by `Family::read` (`Step::inverse`), the planar program
(`generated::program_signed`) and the held steps (`envelope::held::motion`, the same axis columns).
`Family`'s shape queries read the root step, so an inverse's leftover steps hide no joint. Heights
count the minted nodes (an inverse is as deep as what it undoes). `tests/frames.rs` is the gate
(a planet against `R(τ)·(c + R(−3τ)(x − c))`, three turns against the hand product, a turn on a
slide against the cycloid, coaxial screws read as one screw, 64 levels), with a `CarriedPoint`
under a chain FD-checked over both axes in `tests/jacobians.rs`.

**A face family its statements say a frame carries is that motion's sweep** (#366, [0.138];
what a frame read at a roll is, and the station words written so, are [frames.md](frames.md)'s):
`solid::family::stated_carry` reads the rows of the station that read its running number, and
where every one is a `CarriedPoint` at a stated roll under one motion — one turn or screw about one
axis (`Family::turning`) or one slide (`Family::sliding`) — at a roll affine in it, the recipe's
`family` node carries that motion over the interval (`carry`, `Carry::Screw`/`Line`, written in
millimetres) and `brep::family` builds the walls on the first rim so carried, every wall still held
to the general sheets; read off the stations (`brep::family::carried`) only where no statement
says.  Recognised by what is stated, never by a word's name.  So `lofts/spring.sv`'s wire and
`swept_spring.sv`'s ball are one tube on one screw (`Blend`), the canal's half balls the only
difference, and both export alike.  A part walked for a station follows a motion to what it is
written over (`graft::Part::around_all`: a motion owns no number, so is never a wall).  The gate:
`tests/carried_family.rs` (the springs, the screw's walls, a station read otherwise).  A face
swept over an interval written in place under a screw, a slide or a turn (#846, [0.208]) is the
same carry with no station to solve: the recipe's `carried` node, the face's profile placed where
the interval begins and carried by `brep::build::carried` (`screwed`, `ruled` or `revolve`), its
`carry` written by the one writer a family's is (`cad::carry`) — [sets.md](sets.md)'s.

**A frame's numbers are stated or solved** (#383 stages 3 and 5): a ratio or advance measured
off the solved drawing (`ratio: -length(a) / length(b)`) is E107, as every measurement in a
number is, and the measured motion numbers of 0.27 are gone (`measure.rs`, `MotionE::measured`).
One no `fix` states is an unknown of the solve — [frames.md](frames.md)'s joints in the solve —
read after the solve where the solve left it (`MotionE::rotation`, `advance`, `Family::read`'s
`Joint`, `solid::reads`, so a cache key moves with it), and refused by the planar program
(`generated::program_signed`), whose numbers are constants of its tape.

**Solid placement:** `indexed := source at(under: indexing) 90deg` places a solid at a
motion's pose; `at:` is a constant Angle, not a hint or sweep. Repeatable, nestable, Boolean
operands; copy keeps source and motions, and the source stays an object of its own unless it
is `construction` or something else is made of it ([app.md](app.md), #904 A10). `make
solventc OCCT=1` builds in the oracle, OCCT over a C ABI (`--kernel occt`, `--stl-backend occt`):
static solids alone, the core supplying construction data, the CLI owning shapes and catching
exceptions. The
core's own STEP is parsed back by `step_check` and read by the kernel's reader (`step_read::read`,
`brep::export::step`: a file the reader refuses is refused, in its words, #993 stage 2). A STEP
OCCT writes is parsed back by `native::step_check`; `--verify-step full`
(`SOLVENT_STEP_VERIFY=full`, slow tier) also reads it through OCCT. STEP+STL build once, check both, then replace each. Their
units are mm; STL 0.01 mm deflection, 0.2 rad — settings, not an error bound. Every CAD face must
be meshed; `mesh::stl_shells` checks every component, cavities included, unwelded. Where it refuses
triangles with no area as written (`mesh::flat_triangles`), the core's export says where they are
(`brep::export::flattened`, #821): the solid, the B-rep faces its flat triangles are of and the faces beside the first, a point
near it (the refusal's witness), how long and thin it is, whether the mesh or float32 flattened it,
and, under the bar, the likely sliver of two cuts ending all but flush. Nothing is dropped: a triangle
dropped opens the shell (`brep_export.rs::a_sliver_float32_flattens_is_refused_naming_its_faces_and_where`).
**A sliver the B-rep holds is said wherever it stands** (#836, `brep::export::slivers`): a face of
the built solid thinner than the export's tolerance somewhere (the fabrication tolerance where none
is named), or an edge shorter than it (`brep::sliver::slivers`), is said beside every file written of
it — the STEP, a written STL, `--step-assembly` for each part, and `--png` of a solid drawn from
its exact build (`slivers_drawn`) — as `solventc: PATH: …`, in the core's words: the solid, how many
faces and edges, the first by name and how thin, the faces it is thin between, a point on it (the
witness), and what to move. A warning, not a refusal: the B-rep is exact and holds what was drawn,
the ends nearer than the Booleans' reach having been made one (brep.md, `brep::flush`), so what is
said is a step drawn under what can be made
(`brep_export::a_sliver_the_brep_holds_is_said_wherever_it_stands`).
The reader's own refusal names the triangle's number and where it is. Failure keeps
old outputs; renames are atomic per file, not across files. Native-path tests must not hide legacy
mesh defects.

**Planar generation (§6.15.1, #61):** `envelope(tool over t in (a, b), under: m, side:)` over a tool
of the sheet (point/line/circle/arc/spline/formula curve/traced curve) and a planar motion (`spins`, a turn about a
point of a view, is `MotionDef::Turn`, a rotation square to its view in space) is a **curve**
(`CurveBody::Envelope`, `program/generated.rs`, built with motions after the primitives, before
constraints): `F = X_s × X_t = 0` in the tool parameter, `C`..`C''` exact by `taylor::Jet`s, `C'''`
and θ gradients by difference (`generate.rs`); tool and motion geometry are its columns (shared ones
once; the motion's numbers ride past `tape::MAX_VARS` in `OUTER_MAX`).  Analytic tools are exact to
`C'''`, so a profile they cut may cut in turn (`generate::Tool::Envelope`, read as its Taylor
series); the encoding is `Generated::new` and `view` only.  Kernels are generic over
`kernels::{FORMULA,TRACE,ENVELOPE}` and ask a body for the orders they `need`. `tests/generation.rs`
is the gate.

**A spline tool, and a profile wider than a tape (#70):** `generate::Tool::Spline` reads a spline as
its basis over the span its root stands on, exact to the third derivative, never as a tape, so it is
not held to `tape::MAX_VARS`. A profile's gradient is `[f64; W]`, `W` the tape's sixteen or
`generate::WIDE` (128), chosen once when the definition's kernel is built (`kernels::wide`): each
Jacobian over an envelope has two instances, and every other curve's one. `tape::MAX_VARS` is a cost
every operation of every tape pays, so a wide tool is never made to fit by raising it. Of a spline's
columns only the four control points of its span, and what the motion reads, are differenced
(`View::bears`). A spline that comes back to where it started whatever its points' places is closed
(`generate::closes`, on its points' weights at the two ends) and its root runs on past the seam; past
an open one's end there is no cut (`View::stands`). A corner in the knots is refused. A profile is
built over the control points its spline had: a paste that loses one leaves the profile behind
(`graft`), and `curve::insert_control` puts none in a spline a profile is cut by
(`generation::a_profile_keeps_the_spline_it_was_built_over`). Gates:
`generation::a_spline_cam_cuts_its_conjugate` (a closed cam of 36 spans, 78 coordinates, against the
formula it follows), `…::a_straight_spline_cuts_as_its_line`,
`…::a_contact_on_a_spline_cams_cut_solves_its_control_point`, `…::a_spline_that_cannot_cut_is_refused`.

**A traced tool (#70):** `generate::Tool::Traced` reads a traced curve by solving its block at the place
its root stands (`locus::tool`), its point and three derivatives exact by the implicit function; nothing
is fitted or sampled. It is read on the branch it is drawn on: marched from its home, never solved from
its seeds at the place. Where it is anchored — its home, and its pose, or for a body that states a rate
the interval its march reaches over (`Sketch::trace_anchor`, one reading for a contact on the curve and
for a profile it cuts) — is the drawing's, so the definition leaves it blank and `generate::posed` writes
it wherever a profile is read (`Sketch::generated_flat`, `Generated::contact_consts`), and a cache of the
profile is keyed by it. Its poses are carried from one place asked to the next under the contact's own
key; a drawing's reading starts from none (`Work::drawn`), so what is drawn does not depend on what was
asked before. A tool whose columns are known only once the drawing's rows are stated — a point followed
along a parameter, a curve over a number left unknown — leaves its profile **waiting**: a curve of its
own name, with an empty encoding (`Sketch::curve_ungenerated`), generated with the followed points'
lowering (`generated::late`), before any relation held to it is stated; a face takes it for a whole loop
meanwhile, and asks again of the solved curve. A relation held to a profile a followed point cuts is no
row of that point's march (`Sketch::curve_through_followed`). Pasted, such a profile stays behind with
the lowering. A profile drawn is one march: each sample's root is carried from the last's, in steps no
longer than the march from the anchor takes (`generate::onward`), and only where that fails is it sought
afresh. Gates: `generation::a_traced_coupler_curve_cuts_its_conjugate` (against the linkage solved by
hand), `…::a_followed_coupler_curve_cuts_its_conjugate`, `…::a_traced_line_cuts_as_its_line`,
`…::a_curve_traced_from_a_rate_cuts_as_what_it_is`,
`…::a_contact_on_a_coupler_curves_cut_solves_its_link`,
`…::a_coupler_curves_cut_is_one_wherever_its_linkage_stands`,
`…::a_coupler_curves_cut_bounds_a_solid`, `…::a_followed_point_that_does_not_move_cuts_nothing`.

**One engine for a prism's side (#70):** `side := surface(prism, edge: e)` names a prism's side
too; its `envelope` under a motion keeping the prism's view is built with the drawing
(`generated::extruded_envelopes`, after memberships, before relations) as `e`'s planar envelope
marked `CurveE::extrusion`, the face in a view that stands where drawn. `p coincident
flank` from any view is `CKind::PointOnExtrusion` (`FamilyKernel::Extrusion`, consts
`kernels::EXTRUSION_FRAME` then the contact's; `Sketch::extrusion_frame`). The export builds a
prism cutter's sheet the same way: `brep::sweep::extruded` (the kernel's `brep::swept::extruded`,
#721 F2c, its cuts in closed form, `brep::swept::planar_cut`, held to `generate::cut_at`'s to
rounding by `generation::the_kernels_planar_cut_is_the_generated_profiles`; edges as lines/arcs, a smooth
joint (a round's end) as a convex corner with no fan, `swept_dispatch::a_smooth_joint_of_a_profile_is_a_convex_corner_with_no_fan`; convex corners as
points over their fans, `generate::cut_at`, Hermite spans, extruded; `Family::in_frame`), else
traced (`sweep::traced` kept to compare). `tests/extruded_envelope.rs`, `rack_cut.rs`.

**A piece of a profile's cut is left off its sheet by proof, not by samples (#699):** the sheet runs
over the pieces that reach the blank, and one is left out only where the blank's field proves its
whole stretch clear (`swept::extruded::reaches`): the field is one-Lipschitz, so a patch of the
sheet whose middle reads more than the patch reaches from it holds no point of the blank, and one
not so proven is halved, to the fit's bar. The sheet's ends, and a helical one's rims, are held out
of the blank the same way. (Asked at nine heights, a hoop standing between two of them kept its
whole ring where the rack should have cut it, written with nothing said.)
`swept_rack::a_rack_cuts_a_hoop_thinner_than_any_spacing_of_its_heights`,
`rack_cut::a_flange_thinner_than_the_heights_a_flank_was_asked_at_is_cut`,
`…::a_hoop_thinner_than_the_heights_a_flank_was_asked_at_is_not_left_whole`.

**A helical rack's flank is its transverse envelope carried up a helix (#826):** an undrafted prism
of lines and arcs whose extrusion leans along the rack's slide, under a slide seen from a turn (a
helical rack against the blank it cuts), is the same set slid along its extrusion, so its section
by a plane square to the turn's axis at height `h` is the base section slid `h·shift` along the
rack's line, and the roll carries a section so slid to its own envelope turned about the axis:
`E_h(t − lag·(h − b)) = R(rate·(h − b))·E_b(t)`, `rate` = `tan β / r` for a rack on a pitch circle
`r` (`brep::swept::extruded::Screwed`, read where `planar_sheet` reads no plane the motion keeps;
anything else — another curve in the profile, a drafted prism, a lean across the slide, any other
motion — is traced). An arc of the profile, a hob's tip round (#904 A6), is sectioned as an
ellipse, its circle's affine image stretched along the lean, on its principal axes; an ellipse
cuts in closed form as a circle does (`planar_cut::Cutting::Ellipse`: the root of `F` Newton
finds from the ellipse's support point toward the instant centre, refused unless its outward
normal faces that way on the side asked), so the round's trochoidal fillet is carried up the
helix with the flanks, not traced and fitted (it was 1.7e-2 mm and 4° off its contacts). A
corner where the section runs on smoothly, a round's end, is convex with an empty fan: its sides'
rolls there differ by the solve's rounding, either way round, so a corner whose cut travels nothing
(`STILL`) is no piece of the curve (#904 C9; halved to be fitted, it took every span allowed and
the gear was refused), `swept_rack::a_rounded_racks_envelope_takes_no_span_at_its_rounds_ends`. Its
heights are an arc's at its ends and where its height turns within its span.
`generation::an_ellipse_cuts_as_its_circle_does`, `helical_rack::a_helical_rack_with_rounded_tips_is_screwed`
and `…_cuts_its_space` (the space against the rounded transverse tooth's arithmetic). The sheet (`brep::sweep::extruded::screwed_sheet`) is the base section's
envelope read as a prism's is, its Hermite spans joined at knots of multiplicity two within a piece,
carried by the helix's cubic fitted within an eighth of the bar (`helix_fit`): each section pole
turned and raised by each helix pole, so the net's height runs with `v` alone. The identity is
held at both ends of the band to `1e-8 (1 + reach)` mm, the sheet's rims at those heights out of
the blank, and its contacts' normals are the helicoid's. A plane cutting a net whose height over it
runs with `v` alone, strictly, is cut along that iso line exactly (`ssi::level_iso`, a net of one
linear span across left to the case after it), so the blank's faces meet a flank in a pcurve that is
a line. `tests/helical_rack.rs` is the gate: every exact contact the trace finds within the
sheet's fit, the space's volume against the transverse tooth's arithmetic, and the 20-tooth gear's
STEP within twice its spur twin's entities (radiatorbot's 19-tooth, 25° gear: 107 623 entities
and 9.7 MB traced, 32 155 and 2.7 MB screwed, its spur twin 17 901).

**A ball swept is its tube** (#238, #684 D, `solid::canal`; the tube is the kernel's,
`brep::canal`, #721 F2c): a sweep whose tool's B-rep is one
ball (`brep::canal::ball`: every face on one sphere, however it was drawn, #721 F1c), under any motion, is the points within the radius of its centre's
path — the ball's disc square to the path carried along it, united with the half ball beyond each
end (sewn onto it where the end discs were, `build::canal`'s `ended`, nothing met in space: united by
the Boolean, a coil's wall was traced against each disc's plane, which its later turns cross;
`swept_through::a_canals_half_balls_are_sewn_onto_its_tube`, to Weyl's tube to 1e-9): exact, its end poses the construction's own, so no clearance (E1) is asked and a sweep may
stand alone. Under one turn, screw or slide (`Family::twist`) the path is closed form
(`brep::build::canal`): a partial `revolve`, a whole torus past a whole turn, the disc carried to
its screwed image by `build::ruled` along `Carry::Screw` (a `Blend` carried by a turn and a step),
or to its slid image along `Carry::Line` (a cylinder; a slide is a screw of no turn), refused (left
the constant twist's or the field's) where the centre stands within the radius of the axis or a
helix past a turn climbs no more than the diameter a turn. Under any other motion — a relative
roll, a frame along a path or one the drawing moves, a driven joint — the path is read off the
motion (`brep::canal::along`): the disc a face family's one closed `Run::Round` wall over the roll, its
stations the centre's point and the radius vectors of the frame square to the path, carried from
the start by double reflection (`brep::trajectory::reflected`) once, over 4096 steps of the roll, any other
roll one step from its nearest (`Carried`), its pieces of the roll (Gauss–Lobatto,
`brep::family::weights`) each held to the disc read near both its ends within a face family's `EXACT` (`brep::family::EXACT`) of
the diameter, so the wall is fitted, and lies on a cylinder or a torus where its
numbers do (`brep::family`'s `analytic`); built as the family and the end half balls united
(`build::capped`). Its rows, sampled at points an eighth of the radius apart along the path
(1024 to 32768) and said so, refuse it by name with a point of the path, in the canal class
(`dispatch::Asked::Canal`, asked first by the kernel's dispatch, `brep::swept::dispatch::sweep`):
**B1** the path never stops and turns nowhere tighter than the radius; **B2** it comes back within
the diameter (and the points' spacing) of itself nowhere half a turn of a circle of the radius
along it from (`canal::refusal`).  **A path that closes on itself** (`brep::canal::ring`,
an offset's tube about a closed edge) is a ring with no end: the frame carried round comes back
turned about the tangent by the path's holonomy (none on a plane), unwound evenly along the roll —
the disc is round, so the same tube — its last station its first to the bit, B2 read the shorter
way round; built by `brep::family::ring`, two faces on one sheet whose `s` runs round its interval
(`Sheet::ring_period`, so a foot past the seam is read across it, never held at the end).  The
kernel refuses by `Row` (B1 `Curvature`, B2 `Return`) and
what it saw (`Seen`: where the path stops, the radius it turns on, how near it comes back), with a
point of the path and how many points it read; `solid::canal` says that as the rows always said it
and reads the tool's recipe as a ball, lowers the motion and gates what the kernel builds. The recipe's `"canal"` node (`centre`, `radius`, the ball's
`face` naming every face, and either the axis `origin`/`axis`, `angle`, `advance` or the face
family's node as `tube`); gated by agreement with the sweep's
field (`Caches::canal`, which remembers the refusal too); `cad::contains_sweep`, `swept_cut` and
`sweeps_among` read such a sweep as static material. Seams run off the path's plane (`build::SEAM`)
and each half ball is a ball turned about an axis leaning off the path (`half_ball`, kept by
`build::kept`): a plane through a sphere's parameter pole is a meeting this kernel's Booleans do
not split. `swept_groove.sv`, `swept_spring.sv`, `solid_generating_sweep.sv`,
`solid_sweeps/path.sv`; `tests/canal.rs` (Pappus, to 1e-9) and `tests/ball_paths.rs` (a slide's
capsule, a spline in space, a roll's trochoid, an arc's torus, B1 and B2, each length integrated
apart) are the gate. Field-path tests sweep a cylinder along its axis instead
(`solid_sweep.rs::slid`).

**A motion's sweep is a set** (#737 P4, [0.199], [sets.md](sets.md)): `solid({ p | some t in (a,
b): p in tool at(under: m, seen_from: g) t })` ([0.205], lowered to `p inside(under: m,
seen_from: g, over t in (a, b)) tool`) — what the solid `tool` occupies under `m` at some roll
of the interval — is read by the flattener as the motion sweep of the same points
(`flatten/said.rs::moved`, its body one statement saying a sweep, in place or under a name)
and built as `SolidDef::Swept` with a stated roll; `over t` reads a declared parameter's interval.
With no `over` at all, `solid({ p | some t: p in tool at(under: m) t })` is what the tool occupies
at *any*
roll, the whole roll (`Sweep::Rolled`, `Roll::Through`), which **names no body** (#746): the
evaluator bounds it by its context, the material of every body it — or a copy of it placed at a
roll, `tool at(under: m) θ` — is cut from or kept in common with (`solid::applied_to`, the walk
`solid::uses`), so one sweep rolls through any number of bodies, and a pattern's copies cut from
one body read it once; cut from none, it is E080 at its declaration (`program/solids.rs`'s body
rule), and a tool always in mesh with the bodies is E080 asking for a whole period.
`sweep(…)` is retired (E001), the message naming the set it sweeps; the canonical printer
(`syntax/print.rs::sweep_text`) writes the set.  `tests/solids_as_sets.rs` is the gate.

**A sweep's roll through what it cuts** (#271, §6.9 [0.88]): the whole roll (through 0.198
`sweep(tool, through: body, under: m)`) is `SolidDef::Swept { roll: model::Roll::Through }`
(`Roll::Stated` is `over t in (a, b)`, an interval of the shared roll, `Running::roll`:
[parameters.md](parameters.md)), the roll about 0 during which the tool meets the material of the
bodies it is applied to, as they stand, one blank of them all (`document::applied_material`:
their stock and additions, never cuts, so `removal` cutting `body` is no cycle;
`evaluation_operands` reads them; a body cutting a member's sweep a union's is distributed into
cuts the union's, `distributed::union_of`, so the lowered copy reads the roll the drawing found).
The bodies are read as they stand, not carried back through a copy's placement as a prism through
everything's span is: right for a pattern turned about an axis its blank is round about, and a
gap for a copy placed elsewhere (the field has no inverse placement yet). **Every
reader asks `solid::roll::interval`**, never the extents (admission's `SweepContacts`, the field's
`SweptField`, `SweptCut` here and in the CLI, `faces::face_source`, `canal`, `planar_class`),
memoised against `solid::reads` (`Caches::roll`). Found by marching out from 0 a `STEP` (1°) at a
time, both ways and a few steps ahead on every core, to the first step the tool is proved clear over
(`roll::clear`: the tool's support and the step split by branch and bound, a box dropped where the
tool's field encloses it empty or the step's `Family::bounds` carry it where the body's field
encloses it clear, the step halved where poses smear a box past its size; a centre in both at the
middle pose ends a step early): conservative, a few degrees past first clearance, never short, so E1
holds by construction. The boxes are one tree whatever order they are walked in, so the answer is
the order's to choose freely: each step walks first the halves toward where the way's step before
ended (`roll::march`), and a step the tool has not cleared ends in a few dozen boxes, not hundreds
(the same rolls, a fraction of the time; a document's workers each find them before their first
surface). The march goes two turns each way (`roll::REACH`); under a screw or a slide it goes
instead as far as carries the tool's support wholly past the blank's along the axis, and a way it
has not proved clear sooner ends there (`roll::escape`: clear by the supports alone, so never
short), so a blank however long along a screw needs no roll stated (`square_thread.sv`). Refused naming why
(no meeting at 0, not clear within two turns, a tool with no bounded support). The spiral bevel,
the rack cuts and the lantern state no roll; the drill's flute and the Wankel's period are design.
`fixtures::gear::roll` restates one member's roll (negative controls).
`tests/roll_through.rs` is the gate (two balls parting at `2 asin(1/3)`; the square thread's bar
clearing its rod three and a half turns up; the pair at 10:48 admitted;
in the slow tier each member built as its stated roll built it).

**Generating sweeps and the export** ([docs/generating-sweeps.md](../generating-sweeps.md)):
**swept cuts are the core's kernel's alone** (#699 F): `--kernel occt` or `--stl-backend occt`, in
any build, refuses a body that has one at admission, naming it and the kernel that builds it,
nothing read of the sweep and the file there left as it was
(`cli::a_swept_cut_asked_of_occt_is_refused_by_name`). What OCCT's route was tested on, this kernel
builds on the cut's own boundary, read independently, or refuses at the stage
`tests/native_sweeps.rs` names; its recorded volumes stay as bars there and in
`gear_crowns::the_regions_cut_the_recorded_tooth_spaces`.
`solventc --step/--stl` builds swept cuts only for the bevel/hypoid generating class, the
constant-twist class (screws, turns and slides) and the planar classes (below).
`solid::admission::admit_body` checks rows T1–E4 (asked of each placement by the kernel,
`brep::swept::admission::check` and `check_screw`, #721 F2c; the solver says each `Row` as a
`Condition`) (revolved line/arc tools, rotation with changing
contact, clear at both limits, one contact per point, no fold, no self-crossing) and T3 where a
prism's cap reaches the blank, sampled, refusing
with row and witness; it checks a placement once when the blank reads alike at every point
checked. A rack is in the class (#61): a prism tool with its caps clear of the blank
(`ToolSurface::Extruded`, sides only; a cap in the blank below, #684 F), a translation seen from a rotation (contact affine in the
roll, `NormalVelocity::Affine`), sectioned along its extrusion (`brep::sweep::cutter`, a station a
distance), flat caps joined across sector sides (`brep::pattern`, `Kept::Flat`); a blank reaching
its axis is built whole. `tests/rack_cut.rs`, `examples/generation/rack_cut_gear.sv`. A fold is
the sign of the area factor times the contact condition's rate `f_t`, and both are read off one
closed form (#1119, `admission::area_factor`): the factor is `−F″/f_t` and the product `−F″`, `F″`
the second rate by the roll of the fixed point's distance from the tool, as the smooth road reads
its folds (`smooth::second_rate_of`, from the face's exact second partials, `ToolSurface::second`),
so nothing is read beside the point; gate
`swept_folds::an_area_factor_is_the_second_rate_over_the_first`. **`F″` is the one reading of a fold**
(#1119, `smooth::second_rate`): the constant twist's S3 and the contact road's folds are its sign
and its roots, and the two roads that read it by a closed form of their own, a ring's bend
(`rings::Ring::bend`) and a plane face's fold (`general::Tool::fold`), are held to it; gates
`swept_folds::the_second_rate_is_the_distances_own_on_every_kind_of_surface` (against the distance
itself, differenced) and `swept_folds::a_rings_bend_and_a_plane_faces_fold_are_the_second_rate`. A fold on a flat face under a
rack's roll (a slide square to the turn's axis) whose contacts in the blank reach past `R sin² αₜ`
inside the pitch line — R the slide's advance a radian over the turn's rate, αₜ the face normal's
slant from the slide with its part along the axis dropped — is an undercut, and E3 says it so
(`brep::swept::admission::Undercut`, #822): the flank, the base circle `R cos αₜ`, the reach and
the depth allowed, in millimetres, and the rack's shift, the teeth and the flank's end that clear
it; a fold that is not one keeps E3's own words, which name the tool face whose generated surface
folds (a crown's flank that undercuts its member: which blade to change, #904 A2;
`hypoid_machine::at_no_offset_the_pinions_two_flanks_tie`). `a_helical_racks_undercut_is_said_with_its_numbers`
(14 teeth at 25° refused so, 17 admitted). Building a leaned rack's undercut, as the planar
subtraction class builds a spur rack's, is left open: its tooth is no prism square to the plane. Built by
`brep::sweep` ([brep.md](brep.md)): contact
times from `SweepContacts::at_point_normal_over` (`PointContactError`), sheets traced and
resampled by the core (`solid::contact_trace`, fed section samples and nothing else; rows stop
outside the blank before a time leaps: `charted`, leaned across the stations where a leap pins
them in it: `sheared`; fall by walk length, or by length in space where
that fit misses or folds: `Rows`), indexed by the declared motion. The construction is in mm, a field in the document's
units: every field it asks is a `solid::Millimetres` (points, values, a probe's radius in mm; its
constructors read the scale), never a bare `SpatialField`/`MaterialField` and a hand `x/scale`
(`tests/millimetres.rs`).
`solid::agreement` probes 0.1 mm each
side (a one-sided disagreement withdrawn only where the centroid reads on the boundary); nothing
is written unless it agrees: outputs go through `cad::output::Staged`; a swept
construction needs `admission::Admission` (only `admit_body` makes one). Contracts in
`solid::contracts`; every refusal is one `solid::export::ExportRefusal` (`Stage`,
`SOLVENT_STAGE_TRACE`), reported at the solid's statement. Refine features:
`solid::blank_features` (`BlankTopology`). The configured pair is a 25 mm hypoid
(`spiral_angle`, and `pressure_shift` stated through `fixtures::gear::recorded_machine`,
`admission.rs::the_admission_grid`); recorded tests pin
`fixtures::gear::bevel` / `hypoid6` (`rust/fixtures`, dev-only);
`gcs-cli/tests/generating_harness.rs` (ignored) locates refusals by stage.
The pair carries **backlash** (`Tooth`, `Space`: each flank cone grown a quarter of it), **tip
relief** (`Topping`s and the crown's regions over their cones, cut by `Generated`, under `when`)
and **end relief** (`Blank`'s `std.rounds.Chamfered`); `fixtures::gear::design` pins all to zero,
`fixtures::gear::fabricated` sets them. Files:
`build/exports/hypoid-{pinion,gear}.{step,stl}`; `gcs-cli/tests/pair_check.rs` (ignored) checks
the pair from the STLs.

**The Formate pair (#283, step 1):** `spiral_bevel/formate.sv` imports `hypoid.sv`'s layout,
blanks and face mill and drops the crown from the pinion. The gear is formed: its blank less a
space copied at every tooth with no roll (`Copied`, static placements, no sweep), every space
flank one of the mill's cones. The pinion is its blank less the gear's tooth (`gear_tooth`,
`hypoid.sv`'s `Tooth` region, the ring between those cones) swept `under: gear_turn, seen_from: pinion_turn`, the ratio
the teeth — exactly conjugate at any offset, and in the generating class as the crown's sweep
is. Two limits shaped it: the core sections a cutter only of revolutions about parallel lines
(`brep::section`), so the pinion's cutter is one ring about one axis and the space, not the
tooth, takes its two flanks from two cutter placements; and a space bounds the tooth ahead by
its flank alone, since a second floor a gear pitch round (3.35° off the first) broke the
kernel's Boolean at one copy of 48 (`a_formed_gear_with_two_floors_a_space_builds`, an ignored
reproduction). `tests/formate.rs` (the cutter and motion, admission);
`pair_check`'s `the_exported_formate_pair_is_conjugate` (ignored) reads
`build/exports/formate-{pinion,gear}.stl` and holds the pair to an unvarying clearance and to
line contact through the mean section.

**The trajectory and the contact are the kernel's (#721 F2):** a motion reaches the kernel as a
`brep::trajectory::Trajectory` that keeps its structure as data — a constant twist exactly
(`Twist`, a `Screw`: a screw, a turn or a slide), one motion seen from another (`Relative`,
`observer⁻¹ · source`), a path taken at a pace (`Paced`, whose sweep is its path's over the pace's
range, `Trajectory::unpaced`, #684 L), a path of pieces each over its stretch of the parameter
(`Pieces`, refused by `Trajectory::pieces` where two do not meet, K1), and any other rigid motion
evaluated as a pose and its rate (`General`, K2) — among them a frame carried along a B-spline
from its start (`trajectory::Along`: the rotation-minimising frame by double reflection on a grid,
from a home anywhere on it, or the curve's own (Frenet) frame, over any curve that reads its jet
(`trajectory::Guide`: the kernel's B-spline, the drawing's path — `motion::guide` holds no copy),
its stretches enclosed by the curve's hodographs, a rational curve's and the Frenet frame's failing
closed;
`a_frame_along_a_curve_turns_only_as_its_tangent_does`), so a caller of the kernel sweeping along
a curve writes no path of its own.  `Family::trajectory` lowers a family step by
step: a turn, a screw or a slide to its constant twist, a driven joint to that twist taken at its
law (`Pace`), a relative to its two, a frame along a path or one the drawing moves to what it
evaluates to; its pose and rate are `Family::at`'s at every time, and its constant twist is
`Family::twist`'s wherever that reads one (`tests/trajectories.rs`,
`a_motion_lowers_to_the_kernels_trajectory`, over every motion of the sweeps', the generation's,
the mechanisms' and the paths' examples).  At each time a trajectory's twist is `Twist`, the field
`v(x) = v₀ + ω × x`, read in the world (`Twist::spatial`) or on what it carries (`Twist::body`, in
which a carried surface's contact is the world's envelope equation,
`a_carried_surfaces_contact_is_read_on_the_surface_as_written`); a screw's is the same at every
time (`a_screws_twist_is_its_poses_at_every_time`).  **Every kernel `Surface` answers its contact
under a twist** (`brep::contact`): the contact function `n̂ · v` (`Surface::normal_velocity`), and
in closed form where one exists (`Surface::contact_form`) — on each ring of a surface turned about
its frame's `z` (cylinder, cone, sphere, torus, revolution) `A cos u + B sin u + C`
(`ring_contact`, two roots, a double one, none or all round: `RingRoots`), along each ruling whose
normal stands still (plane, cylinder, cone, extrusion, a revolved line) `a + b v` (`ruling_contact`,
`RulingRoot`), and across a plane `a + b u + c v` (`plane_contact`); a blend, a B-spline and a face
family's wall are read numerically, the contact function's crossings along a line of parameters
(`contact_along`).  Each closed form is the contact function rearranged, held to it at sampled
parameters under seeded twists, each ring's roots to the numerical reading of the ring, and the
degenerate contacts the walk is built round (a ring in contact all round, a ruling all along, a flat
kept in its plane) to the root kind that names them (`tests/surface_contact.rs`).  Sampled.

**The constant twist is the kernel's (#721 F2b):** the walk of the characteristic and its rows
(`brep::swept::constant_twist`), the sheet fitted and judged (`brep::swept::sheet`: `Sheet`, `Grid`,
`settle`, `Fitted`, `Tolerance`) and the screw's sheet carried along (`brep::swept::helical`) are
in `cad-kernel`, on the tool as the kernel reads it (`brep::swept::tool::Tool`: its faces, a face of
revolution being `brep::swept::surface::RevolvedSurface`, its edges, creases and `Material`; whether a
point is on the tool, `Tool::on`, is `Material::near`, which a B-rep's `read::Boundary` reads off
the faces and edges within the threshold alone, the first within it deciding, where `value` reads
every face and edge nearer than the best found — a traced edge's foot by projections onto both
its surfaces, asked at every sample: a hypoid gear's admission 9.6 s, now 3.8 s) and the
lowered trajectory; `constant_twist::…`, `helical::…` and `sheet::settle` below name them there.
`solid::constant_twist::walk` hands the kernel the tool and the motion `SweepContacts` read off the
drawing and says the kernel's `Row` as admission's `Condition`; `brep::sweep::helical` hands it the
cut's name, scale, trajectory and roll.  The readers of a tool's faces off a drawing are the
solver's, as extension traits (`ReadRevolved`, `ReadExtruded`, `ReadCap`, `ReadProjector`).  With
the move the solver's duplicates went: `Family::at`, `Family::twist` and `Family::instantaneous`
read the lowered trajectory (`Family::path`, lowered once when the family is read; `twist` its
`Trajectory::screw`, a turn of no ratio being the slide it is and one that moves nothing none), and
a ring's contact and its roots are `brep::contact`'s (`RingFrame::coefficients`, a `Sinusoid`; its
roots on a chart of the ring `Sinusoid::roots_over`), read off the motion's velocity field as the
walk always read them.  `Screw::at` reads its unit axis as it is, so a constant twist's pose is
`Family::pose_at`'s to the bit (`a_motion_lowers_to_the_kernels_trajectory`).  The pose alone and
the speed bound are the trajectory's too (#721 F2c): `Trajectory::pose` (a pace's `Pace::value`, a
path's `Path::pose`) and `Trajectory::inverse_point_speed_bound(_over)` (a pace enclosed,
`Pace::enclose`; a path by its `Stretch`, `Path::stretch` and `Path::speed_over`), each read off
the tree the motion lowers to with the step-by-step reading's arithmetic, so `Family::pose_at` and
`Family::inverse_point_speed_bound` read the lowered trajectory and their step-by-step copies went.
Held as the moves are: every pose (2,862,428 distinct readings) and every point's speed bound
(1,763,988) the core suite reads, before and after, the same to the bit.  The move was held
walk by walk, as F3 was: every walk and every screw's sheet the suite makes written down at full
precision before and after, the same to the bit.  (Read through `Twist::body` and `Sinusoid::roots`
instead, the walk moves by an ulp, and that alone turns three triangles of the whole turn's mesh over
(`the_wheel_turned_once_leaves_its_shadow_all_round`): the mesher's, F4's to mend.)

**A path through the blank is read by how far off the blank stands (#699):** whether a point of the
characteristic reaches the blank is asked along its path (`constant_twist::reach`), and between two
reads the path is proven clear: `dispatch::Blank::clear` says how far about a point none of the
blank stands (the drawing's, its one-Lipschitz field), and the next read is that far on, the least
step a 64th of the old one (a degree of turn, or a 360th of a slide). Read at those steps alone, a
wall thinner than one was passed, the characteristic stopped short of what only that wall reached,
and it was left whole. What a placement's checks took to be clear a later one must be clear within
too, to be read alike (`admission::Reads::clear`). A blank that does not say is read by steps. The
characteristic itself is still read at its rings: a wall thinner than their spacing along the tool
is passed by. `swept_charts::a_wall_thinner_than_a_paths_steps_is_reached`,
`solid_sweeps_examples::a_portal_thinner_than_a_paths_steps_is_cut_with_the_block_under_it`.

**The tool read from its B-rep (#721 F1, #828 F1a; `brep::swept::read`, `Tool::read(&Brep, scale)`):**
the kernel reads a sweep's tool off the boundary it builds, by its faces' surfaces and the edges
they share, never by how it was drawn.  A face of revolution spanning a whole turn is read about
its own axis (`Cylinder`, `Cone`, `Sphere`, `Torus`, a `Revolution` of a line or a circle), and so
is a plane bounded by circles about one centre (#684 O).  A face whose one loop is two lines or two
coaxial arcs joined end to end by two lines is a strip (`ToolSurface::Extruded`, `Side::Straight`
where the far edge is the near one carried, `Side::Leaning` where not).  Strips sharing a ruling
are read one way round, each the way its neighbour reads the ruling, so a box is a prism one way of
three.  A face of revolution trimmed to part of a turn is its surface's whole turn, and a plane
sharing a circle with a revolution is a flat of it, one flat for each axis it shares a circle
with; in both cases the material tells the face from the rest, as the tool keeps the faces a
Boolean hides.  Any other plane is a cap, at the strips' far end where it meets a far rim.
Corners (`PatchEdge`) are two readings sharing an edge at an end of each one's meridian or edge,
and a meridian closed on itself meets itself at its seam.  Creases are two strips sharing a rim,
the one's far and the other's near, their rulings going on across it.  Each revolution about an
axis starts from the half-plane the first face about it does: its frame's `x`, the profile's
half-plane for a face a revolution built.  The walk reads two faces' corner there and starts round
a ring there.  The material is the boundary's (`read::Boundary`): the distance to the nearest
face's foot or edge, a seam bounding nothing.  It is signed by that face's outward normal, by the
edge's faces' summed normals inside an edge, and at a corner by the corner's angle-weighted
pseudo-normal (each face's normal there weighted by the angle its loop turns through at the corner,
F1b), or by the boundary's point location where none is read (an apex, a pole).  A face no reading takes is refused by its
geometry with a witness on it (`Unread::FreeForm`, G10: a B-spline, blend, face family, extrusion
or affine image; `Unread::Meridian`, G8: a revolution of another curve; `Unread::Unfit`).  The
classes read the tool this way since F1b (below).  The drawing's reading, the oracle the B-rep
reading was held to while the classes switched (F1a, F1b: the two readings one boundary, one
material, one set of corners and one walk over every example), is retired (F1c), and
`tests/tool_reading.rs` holds the reading to the B-rep it reads.  The gates are these:
- `the_catalogues_tools_read_from_their_boundaries`: every tool of the sweep catalogue is read, of
  every kind, and a refusal names a face of the B-rep with a point on it.
- `the_reading_bounds_its_brep`: each point of a read face on the tool lies on the B-rep's boundary
  by its point location, and each point of a B-rep face clear of its edges lies on a read face
  square to its normal.
- `the_reading_is_its_tools_material`: the reading's material agrees in sign with the drawing's field
  of the tool, the semantic reference, off the boundary, and reads nought on it.

These run over the sweep catalogue; `every_examples_tools_read_from_their_boundaries` is the slow
tier's, over every example.  `a_face_no_closed_form_reads_is_refused_by_name` holds the Wankel's
epitrochoid bore to `FreeForm`, its witness on the face.

**The classes switched onto the B-rep reading (#721 F1b):** `SweepContacts::read` builds the tool's
recipe into a B-rep and reads it (`Tool::read`); its material is the boundary's.  The recipe gates
`admission::tool` asked of the drawing are retired: T1 is now the reading's refusal, a face no
reading takes or a tool the kernel builds no boundary of, named with a point of the face where the
reading gives one (`dispatch::sweep`'s T1, #721 F1c).  A tool is one prism standing alone where its
B-rep is (`admission::Lone::read`): every face it reads a side running square along one direction,
no crease, and two caps, the boundary's planes square to that direction, each one loop of lines and
arcs; its cutter is that direction's prism of the nearer cap's loop (`Cutter::extruded`), however
the tool was drawn — a prism, one placed, a box a Boolean leaves — and the generating class's
prism sheets, across a cap (T3) or not, and the planar envelope's, are sectioned by that cutter
(`SweptCut::lone`), so admission's band and the build's stations are measured from one origin.  A
cutter of revolutions is still sectioned off its recipe (`Cutter::read`), F1d's.  So G9's
negative controls are admitted where the B-rep is ordinary faces: a bar a `common` leaves whole is
the bar, its cap cut as the lone bar's (`prism_caps::a_cap_of_a_prism_a_common_leaves_whole_cuts_as_the_bars`,
`prism_twists::a_cap_of_a_prism_a_common_leaves_whole_turned_cuts_as_the_bars`), and the rack's
tooth united with itself is the tooth (`rack_cut::the_tooth_united_with_itself_cuts_as_the_tooth_does`).
What the class still refuses it refuses by the geometry it reads: a plane that is no side and no
lone prism's cap passing through the blank (T1, asked by its own points where no strip's rim bounds
it: a partial revolution's end, a slanted cut, `prism_caps::a_cap_of_a_tool_no_lone_prism_is_refused`;
under a constant twist only where the motion's contact lies on it, #721 F1d below);
a crease where a drafted prism's halves fold, concave where it is drafted outward both ways (T2, as
a concave corner is, by the chord between points of the two halves beside it); a drafted corner
where an arc meets a side at an angle, which the kernel builds as the conic its plane and cone meet
in (#962) and the class pairs no corner of (T1, G8, `swept::read`'s `Tool::read`; and the cutter,
whose sections are no blends of its ends: `drafted_tools::a_drafted_tool_the_class_does_not_read_is_refused`).
The corner is read by its curve, a conic — one quadratic span, rational or not — between a plane
and a cone or two cones: two cones about parallel axes of different half-angles meet in no conic,
and a hypoid's crown space (its outer crown and its neighbour) is read as it was before #962, its
gear admitted (`hypoid_machine::the_pair_retargeted_finds_its_shift`, slow tier; refused from
2026-11-21 to #880 for any spline edge there).
The faces are named as the B-rep names them (`read::named`: the solid's key and the face's own, a
dot between), so a prism's caps are `far` (at its least height) and `near`, not the drawing's
`start` and `end`, and a corner names its faces in the B-rep's order.  Three notes F1a's review
left are settled here: a corner is probed where it lies on the tool (`Tool::corner`, round the turn
or out along the sides from the first place), not at a chart's start; a corner's side is its
pseudo-normal's, which retires the material's mesh; and faces a Boolean cuts from one surface whose
readings are one surface's alike are kept once (`read::once_a_surface`).  The two notes it left —
faces of one surface over different spans of its meridian, and a concave corner in the walk — are
settled in F1d, below.

**The dispatch is the kernel's (#721 F1c; `brep::swept::dispatch::sweep`):** one `sweep` takes the
tool's B-rep (millimetres), its trajectory and its roll (model units), the names a refusal says,
the blank at its placements (`dispatch::Blank`: membership, its support's box, its own boundary's
box) and how finely to sample (`dispatch::Ask`), and asks the classes in order, building by the
first that admits: the canal (a B-rep every face of which lies on one sphere, `canal::ball`; its
rows' refusal stands); the planar class (a stock cut by one pocket, every placement asked, its
refusal standing — the pocket read from the tool's B-rep, `Pocket::read`, F1d below); the planar subtraction class outright under a constant
twist (its tool read from the B-rep, `swept::subtraction`, below); the constant twist's rows under
a screw, a turn or a slide and the generating class's under any other motion (the tool read by
`Tool::read`, its refusal T1 with a witness; the motion charted, M1; the first placement asked and
each later one read alike to an earlier, by the drawing's proof where the blank is the same under
every turn about one line, `Ask::revolved`, else at every point the first's rows read, or asked
itself); the planar subtraction class in their place where they refuse and it reads the tool; and
the closed class (`closed::reads`, `closed::reads_general`) where every class asked refuses, its
own refusal never standing for theirs.  Every refusal is typed (`dispatch::Row`, which the solver's
`admission::Condition` is; `dispatch::Asked`; `dispatch::Seen`: words, a ball's path the canal
saw, or a motion with no chart) with a witness in the body.  `admission::admit_body` keeps the
drawing's reading — each sweep's tool built into its B-rep once (`cad::tool_brep`, remembered
against what the sweep reads), its motion lowered, its roll, the blank's field and boxes, the
placements and the proof that they read the blank alike, the pocket — asks the kernel for each
sweep side by side, and says the refusals in the drawing's words (a ball's path, an uncharted
motion, a member of a union tool).  A ball's tube the dispatch admits is static material the
drawing has already lowered; one asked here is one whose tube its gate refused, and admission says
the gate's refusal.  The recipe reading of the tool is retired (F1 decided): the drawing's reading
of a sweep's faces (`SweepContacts::drawn`, `ReadCap`, `ReadExtruded`) and its oracle tests are
gone, the canal reads its ball and the planar subtraction class its section from the B-rep.  A
sweep depends on the set: an end mill slid square to its axis, a drum turned about a line along
its own and a bar lying along a turn stand along the normal of a plane their motion keeps, and are
the planar subtraction class's now, before the constant twist's rows, each to the closed form it
was cut to before; a box rolled by two turns about parallel axes and a stepped disc's concave
corner, which the generating rows refuse at M2 and T2, are that class's in their place
(`admission::a_prism_whose_cap_passes_through_the_blank_is_planar_subtractions`,
`a_concave_corner_carried_through_the_blank_is_planar_subtractions`).  What F1d keeps open is below.  The gate is
`tests/swept_dispatch.rs`, in the kernel alone: a drum built as a disc's prism and as a rectangle's
revolution dispatched alike, the region each sweeps through a block one to 1e-9
(`a_drum_drawn_two_ways_is_one_tool_to_the_dispatch`); a ball the canal's, turned or slid; a tool
with no B-rep refused at T1 in the drawing's words.

**What F1b left (#721 F1d).**  *The drawing's field:* `SweepContacts::read` reads no field of the
drawing: the tool's material is its B-rep's (`read::Boundary`), and the accuracy meter trims a
generated foot to the cutter's own boundary, and reads which way it faces, by that material
(`SweepContacts::source_material`), not by the source's `SpatialField`.  It takes no axis tolerance
for that reason, and the planar class's stock is the B-rep's too (its pocket, below).
*The chart's start:* `Tool::read` starts each revolution's chart where its own surface's frame
does (`Reader::start`), no longer in a half-plane shared by every face about one axis, a convention
kept only so the walks could be held node for node to the drawing's.  Nothing the sweep reads
depends on where: a corner is probed with its second face at the first's half-plane
(`RevolvedSurface::turn_of`, `Tool::corner`); a convex corner's fan reads both faces' normals in the
half-plane of its ring's start (`constant_twist::corners`, which before read each at its own chart's
start and saw a fan at a smooth join where two charts started apart); faces a Boolean cuts from one
surface are told by their meridians about one axis (`read::once_a_surface`); and the walk crosses
from face to face by position.  The gate is `tests/swept_charts.rs`
(`a_walk_is_the_same_curve_wherever_its_charts_start`): a bull-nosed drum pushed through a plate,
drawn in three half-planes and dispatched, and its reading walked again with each face's chart
started further round (`RevolvedSurface::started`), every walk one curve to rounding.
*Prisms drafted and with holes:* `admission::Lone::read` reads one prism standing alone from its
B-rep drafted or not and of any loops: two caps, the boundary's planes square to the prism's
direction, every side's rulings along it or leaning to it alike — one draft one way, or out to a
parting plane and in past it, the halves meeting in creases (#684 G, P) — each side's draft read
as how far its ruling runs out across its outward normal square to the axis per unit along it.
Its cutter is that direction's prism of its widest section, the nearer cap's loops undrafted,
the wider cap's drafted one way, the parting plane's (the low cap's moved out to it) drafted both
ways (`Cutter::extruded`), laid from the cap the sides' rulings leave so its stations are measured
as before.  A cylinder or cone about a line along the prism is a side of it too (a round hole's
wall), and a cap a round hole passes through, read as flats of its wall, is a cap.  So a drafted
prism's sheets are sectioned by the cutter its B-rep reads (`SweptCut::cutter`), not the recipe's,
and the drafted racks' spaces are cut to the same volumes (`drafted_tools`).  Its caps are cut
too (G9): the constant twist walks the cap of any prism standing alone, drafted or with holes (a
drafted plane side's rim is a line, `ExtrudedSurface::straight`; a cap's contact line is cut where
the material leaves the cap, `cap_lines`), and T3 sections across a prism undrafted or drafted
with plane sides, of any loops (`Lone::sectioned_across`, `Cutter::across`): each stretch of it
along its extrusion whose sides run straight between its end sections (`Ends`: the undrafted
prism's one, a drafted prism's halves) carries each chord's ends up a ruling of each side, the
halves creased where they meet; a hole parts a section into chords, one loop each, and its ends
along `across` bound the stations as a corner does (`Spread::corners`, the stations run between the
nearest ends of holes either side of the band).  A drafted arc's point moves along a conic, whose
sections across are not built: such a prism's cap is refused at T1 as before.  The gates are
`drafted_tools::a_drafted_prisms_cutter_is_read_from_its_brep`,
`prism_twists::a_drafted_bars_flat_end_turned_cuts_a_floor` and
`a_bar_with_a_hole_turned_cuts_as_the_bar` (a hole clear of the end's contact line; one across it
parts that line, refused at S2, and the closed class builds it),
`prism_caps::a_bar_with_a_hole_cuts_the_floor_of_its_space` and
`a_drafted_bars_end_cuts_the_floor_of_its_space`, and
`swept_dispatch::a_prism_with_a_hole_is_one_prism`.  The helical rack's screwed sheet
(`brep::sweep::extruded::screwed_sheet`) takes the B-rep's prism too: its section and band are the
recipe's to rounding (2e-15), and the blank's faces cut both nets along iso lines alike; only a
traced meeting's sample count moves with how the tracer stepped (the outer rim's with a flank, 139
poles where the recipe's took 100), so
`helical_rack::a_helical_gears_step_is_about_its_spur_twins_size` bars a curve of 200 poles, still
far short of the many hundred #826 removed.
*Cutters of revolution off the recipe:* a tool whose B-rep is revolutions about parallel lines —
every face a cylinder, cone, sphere, torus or revolution of a line or circle about a line parallel
to the first face's, or a plane square to them — is sectioned from its B-rep
(`Sectioned::of_boundary`, `Cutter::of_boundary`, read once in `SweepContacts::read` as
`SweepContacts::revolved`), each face read as its surface's meridian in its own line's half-plane
over the span of it the face reaches, its ends on the circles its edges lie on, each step naming
its face.  Where every face is a whole turn about one line, every half-plane's section is the same,
the meridians joined end to end and closed along the line; else each half-plane is sectioned as it
is asked: each face's meridian carried into it (a `Chart`), or a plane's line across it, split
where another meets it, and the pieces whose middles lie on their faces of the B-rep kept and
joined into loops, so a crown bounded by its neighbour (the spiral bevel's and the hypoid's
cutters) is sectioned by its faces as its recipe's Boolean was.  `SweptCut::cutter` takes the
B-rep's prism, else its cutter of revolutions, and reads no recipe: `Cutter::read` and its recipe
prism are retired, and `Sectioned::of` a recipe stays only as the oracle the B-rep's sections
are held to.  The gate is
`tool_reading::the_catalogues_cutters_of_revolution_section_from_their_boundaries`: every catalogue
sweep the recipe sections as revolutions (23) the B-rep sections alike, the two sections at five
half-planes one region by their exact areas and a grid of points read in space; the slow tier's
`every_examples_cutters_of_revolution_section_from_their_boundaries` holds every example's 43,
the hypoid's and the spiral bevel's among them, none refused.
*Concave corners in the walk:* T2 is the generating class's row alone; the constant twist meets a
concave corner in its walk.  Where both faces' points meet the corner (`Junction::Edge` with no fan,
the roots one point), the walk crosses straight from one face to the next and marks the node a
crease (`Node::crease`), the normals turning there by more than `LEAST_TURN`: the sheet is fitted
creased along that point's path, as at a fan standing at one point (`Characteristic::creases`,
`Characteristic::concave`).  So a tool drawn with a concave corner — `union.sv`'s beads as one
revolution of their two discs' outline, or their union within an intersection, which no union
distributes — is the constant twist's, the rod losing what either bead's shadow covers to 1e-6
(`union_tools::a_tool_creased_at_a_concave_corner_cuts_as_its_members`,
`a_union_within_an_intersection_is_the_constant_twists`).  So a union that is one solid under a
constant twist is swept whole, as its set (`distributed::whole`: its B-rep's faces joined into one
solid and read by the kernel), not member by member: `union.sv`'s beads are one sweep, the same
groove as their members' to 2e-7 (`union_tools::the_union_cuts_what_its_members_cut_in_turn`), and
the grown bead its class refuses alone is built whole with its twin
(`a_member_its_class_refuses_alone_is_built_whole`).  A union of separate solids, or one under a
turn seen from a turn, is still its members' sweeps (#684 C).  Where the faces' points part at the
corner, the walk ends a stretch there (`Step::Concave`) and walks the others from the roots in the
blank no stretch holds yet (`Pass::others`, `Characteristic::others`), each ending at a concave
corner or past the blank; S2 takes a ring's two points in two such stretches.  Each stretch's sheet
is fitted on its own, its edge at a concave corner left in the blank (`Characteristic::concave`,
the edge check passing it over), and the blank is split by all of a sweep's sheets at once on one
arrangement (`Fitted::parted`, each sheet an operand of its own, `sector::whole`), each cell its
own selection so a sheet's end within a cell bounds nothing, the cells judged by the body's field
as a split's: so each stretch is trimmed against the next where they cross.  The gate is
`union_tools::a_characteristic_parted_at_a_concave_corner_cuts_as_its_swept_set`: a drum stepped
down through a cone, slid aslant past a plate's strip, the contact on the cone leaning off the
drums' line so the stretches part at the concave corner, built to 6e-7 of what the closed class
cuts from the plate by the tool's set alone (`graph::cut_from`).
*One reading a surface:* the faces a Boolean cuts from one surface of revolution are read once,
over the span of its meridian they reach together (`read::once_a_surface`: a reading lies on
another's surface where its meridian lies on the other's line or circle about one axis, the charts
outward alike, `one_surface`; the first's meridian carried past its ends over the hull,
`RevolvedSurface::meridian_param`, `RevolvedSurface::over`), and a corner where another face meets
a face of revolution along a ring partway along its meridian is read there (`PatchEdge::ends`
strictly between nought and one).  A part-cylinder's kind is no longer its loop's: a face over part
of a turn that shares a circle with a face read about that circle's axis — a part of a drum's,
cone's, ball's or ring's surface beside it, or a plane square to the axis — is read about the same
axis before any face is read as a strip (`Reader::beside`), so the faces of one turn read alike and
meet at corners along their meridians; a part-cylinder no face read whole round meets is a prism's
side, a strip, as before, and T1 asks a strip's rim only where it lies in a cap's plane (or a
lone prism's flat's: a cap a round hole passes through).  The walk reads a corner partway along a face: its stations hold the
corner's (`cut_at`), and where the walk stands on it and the face goes no further its way at that
point (`Walker::partway`, the material read just past it), it crosses the corner as at a face's
end (`Along::cuts`: onto the face beyond, round the corner's fan, onto a flat's line); onto a face
partway along it, it goes on the way the face is the tool's from that point (`Walker::onward`).
`Tool::corner` probes such a corner on the side its face goes on, and first at its own point
(`PatchEdge::at`, the middle of the B-rep's edge it is read off, within both faces), so not at a
partial revolution's chart start, where the chord would lie in its end plane.  No strip meets a face of revolution at a ring: a strip's
rim lies along a ring only about the strip's own axis, so a face over part of a turn that no strip
reading takes (a ball's, a ring's, a revolution of an arc) is read as a revolution first, and the
faces sharing its circles are read about its axis with it; the corner between them is a corner of
two revolutions, walked straight across where their points meet and round its fan where they
part.  A plane bounded by circles is a flat from its centre where its loops wind about it,
whatever radius they reach (a notched disc), and a corner the B-rep's edges split is read once.
The gates are `tests/swept_partway.rs`: a drum with a window ground down through its side and top
by a quarter-turn groove, its side read once whole round, the window's floor a flat and its back
wall a part-cylinder about its axis, the floor's corner partway along the side's meridian and the
back wall's partway along the top's (`a_windowed_drum_is_read_a_surface_at_a_time`), and turned
about a line square to its axis through a blank, its characteristic walked up the side, across the
floor and up the back wall, every node on that path to 1e-15
(`the_walk_crosses_a_corner_partway_along_a_face`); and the bull-nosed drum turned three quarters
of a turn, its side read about its axis with its rounds, the push's silhouette in what the three quarters
keep, pushed through the plate, its characteristic the whole drum's curve to 2e-15
(`a_partial_revolution_is_walked_as_its_whole_turn`); and a barrel whose side meets its ball
ends at a sharp corner, slid aslant so the faces' points part there, turned three quarters, its
characteristic run round the corner's fan and the whole barrel's curve to 2e-15
(`a_corner_where_the_points_part_is_walked_round_on_a_partial_revolution`).
*A partial revolution's ends:* the drawing's field reads a revolution over part of a turn
(`RevolvedRegion::spatial`: its whole turn's material in common with the wedge its turn spans, a
sector about the axis carried along it; `RevolvedRegion::classify` the same), where before it
refused any but a whole turn; and the kernel reads it by its faces, its ends planes through its
axis.  A plane that is no lone prism's cap is asked at T1, under either class, only where the
motion's contact lies on it at some pose of the roll sampled (`admission::holds_none`: `n·v` read
over its points on the tool at every pose, one sign throughout a plane that holds none): an end
the motion's normals never lie in is nothing of the sweep's boundary but at its end poses, and
passes through the blank unrefused (the three-quarter drum above).  A plane the contact crosses is
still refused at T1, no class reading a contact line across it but a lone prism's cap's; and a
turn of more than half a turn meets itself along its axis at a concave edge, which the generating
class refuses at T2 as any concave corner.  The gate is
`partial_turns::a_pin_turned_part_of_a_turn_is_the_generating_classs`: the lantern pinion's pin
turned 160° is admitted by the generating class as the whole pin is
(`revolved_regions::material_queries_are_snapshots_and_refuse_unsupported_or_nonfinite_geometry`
holds the field's half turn).
*The planar class's pocket:* read from the tool's B-rep (`pocket::Pocket::read`): two caps, planes
square to one direction each bounded by an outline and one hole, every other face standing along
it (a plane, a cylinder or a sweep of a curve along it); the hole the loop enclosing the less
(`Brep::loop_area`), its edges' curves walked as the loop walks them and read as one curve's parameter where they are
stretches of one curve end to end (`Hole`, a `planar::Section`).  The B-rep carries a point's path
under turns and slides at steady rates exactly: `generate::point_path` reads the drawing's envelope
of a point as terms `(a + b t) e^{iωt}` off its turn and slide ops (`brep::trochoid::Trochoid`,
its points and derivatives in closed form at every order, its speed bounded over any stretch, an
`Exact` curve), the recipe's profile writes its two halves as `trochoid` edges
(`cad::trochoid_halves`), and the extrusion's side over it is cut by a plane in closed form
(`ssi`).  So the Wankel's bore is its apex's path in the B-rep to rounding, the housing's volume
its closed form's to 1e-9 (`wankel::the_housing_is_its_case_less_the_bore`), and the rotor its
inner envelope read off that curve (`InnerEnvelope::new`), built to 1e-6 of its closed form
(`wankel::the_rotor_is_admitted_to_the_planar_class_and_built_as_its_closed_form`).  The stock's
material is its outline's prism (the outline's lines and circles read as themselves), so the bore
is no boundary of it, where the rotor's apex touches it; a loop's material in the plane is
`subtraction::Loops`, its edges held in a tree so a reading visits only those that may be nearest
and those the ray from the point can cross.  The dispatch is told only
whether the drawing writes the tool as a stock cut by one pocket (`Sweep::pocketed`), for which
the class's refusal stands; the drawing's `planar_class::read` and `Sweep::pocket` are retired, and
a refusal of the envelope is said in the motion's words (`Seen::Envelope`).

**The swept solid closed (#721 X0–X6) is designed in [docs/swept-solid-design.md](../swept-solid-design.md)**:
every candidate sheet a patch over an explicit domain cut at its branch and fold loci, a box holding
the sweep split by all of them, each cell classified by the kernel's membership test
(`brep::swept::member`, the definition read without the drawing: the point carried back lies in the
tool at some roll, by branch and bound over the trajectory's speed bound, `Unsettled` near the
boundary rather than guessed), the kept cells the closed solid; X1–X5 its cases.  Built
(`brep::swept::closed`): a polyhedral tool slid (a box aslant its zonotope to 1e-9, an L prism its
blocks' sweeps united), or turned where its edges run along the axis or square to it (a bar a quarter
turn beside the axis its polar integral to 2e-15), by the arrangement; and a **convex polyhedral tool
turned whole, however it leans, as its solid of revolution with no Boolean** — each slice convex, so
its radii one span `[ρ_min(z), ρ_max(z)]`, `ρ_max` reached on an edge (a hyperbola, its meridian a
rational quadratic) and `ρ_min` on the axis, a face's contact line or an edge, which one fixed
between the heights where two reach as far (`ρ²` quadratics equal or touching) or the axis crosses a
face; the profile cut there and turned once (`tests/swept_closed.rs`:
`a_block_leaning_to_the_axis_turned_whole_…`,
`a_block_straddling_the_axis_tipped_two_ways_turned_whole_…`, each the integral of its slices' radial
spans to 1e-6 and agreeing with membership).  **A leaning tool turned part of a turn** builds by the
arrangement, its edges' hyperboloids and faces' contact cones among the candidates: **one
arrangement of the box and every candidate, one selection by membership** (#735,
`brep::boolean::arrangement_within`, `Complex::select`) — no separator, no order of cuts, no Boolean
a cell, no union. A plane meets a hyperboloid of revolution in closed form (`brep::ssi`: an
ellipse or a hyperbola's branches held to the meridian's heights, as rational quadratics, or the two
rulings a plane holding one meets it in; `brep::surfaces_meet_in_curves_on_both`), and the
candidates' touches are the arrangement's (brep.md's tolerant rules: a touch laid as an edge, a
crossing where two meetings are tangent made one vertex, a piece with no inside merged into its
edge) (`a_block_leaning_to_the_axis_turned_part_of_a_turn_is_its_slices_swept`, slow tier: the volume
its slices sweep, each circle's arcs within a slice carried through the turn and united, to 1e-6, and
membership; built at 1e-6, and at 1e-7 in
`a_block_leaning_to_the_axis_turned_part_of_a_turn_holds_at_a_tenth_of_the_tolerance`).  X1–X5 are the pipeline's cases, not rows of their own: under a turn, a bar turned
through all but its own width meets itself, its end poses' faces and its edges' cylinders burying
one another where they meet (X5, X1; `a_bar_turned_through_all_but_its_width_meets_itself`, its
slices' arcs carried and united round the circle, to 1e-8), and an L-shaped prism's concave edge's
sheets cross and are trimmed (X3; `an_l_shaped_prism_turned_is_its_blocks_sweeps_united`, its two
blocks' arcs united, to 1e-7), each agreeing with membership.  **A bar under a screw** builds by the
same arrangement where its edges run along the axis or square to it: its faces at the end poses,
its edges along the axis and its side faces' contact lines as coaxial cylinders over the heights the
roll lifts them through, and its level edges' helicoidal sheets as open faces reaching past a box
square to the axis and as tall as the sweep (`swept::closed::screwed_sheet`). Its inner face at the
end pose holds a ruling of its inner level edge's sheet and touches it at the edge's foot, where
the cylinder of the foot's radius touches both: each pair met in closed form (brep.md's screwed
meetings), so the touch is one vertex of three exact curves.  Held to its volume in helical
coordinates `(ρ, ψ, ζ = z − k ψ)`, where the screw is a shift in `ψ`: each helix meets the bar in one
interval, lengthened by the turn `Θ`, so the sweep is `V + Θ ∫ ρ (h + k Δψ(ρ)) dρ`, for a unit cube
two out `1 + Θ (3 + k)` — built at 1e-6 and 1e-7, to 1e-9, agreeing with membership
(`a_bar_under_a_screw_closes_into_its_helical_sweep`, slow tier).  **A curved tool under a slide**
builds by the same arrangement where its faces are planes, cylinders, cones and balls and its edges
lines and circles: each round face at both end poses (its solid cylinder, frustum or ball over the
stretch it spans), each of its rulings whose normal is square to the slide (on a cone, the roots of
`A cos u + B sin u = C`) swept into the plane tangent along it — a cylinder along the slide swept
along itself, one cylinder — a ball's great circle square to the slide swept into the cylinder of
its radius along its centre's path, and each circle edge where its faces meet at an angle (a
smooth one, a ball on a cylinder, fans one normal) swept into an oblique cylinder, its disc's
cylinder sheared along the slide (`Brep::mapped`), whose meetings are the preimage's closed forms
(brep.md's affine images). A candidate whose solid stands clear of the domain's box is left out
of the arrangement. Held to a convex tool's sweep `V + |D| A`, `A` its shadow along the slide: a
drum slid aslant (`π r² cos θ + 2 r L sin θ`), a frustum slid aslant (two rims' ellipses' hull, one
stretch from two circles' hull), a capsule slid aslant (`π r² + 2 r h sin θ`) and a drum slid along
its axis, each to 1e-9 and agreeing with membership
(`swept_closed::a_drum_slid_aslant_closes_into_its_shadow_carried`,
`a_frustum_slid_aslant_closes_into_its_shadow_carried`,
`a_capsule_slid_aslant_closes_into_its_shadow_carried`, `a_drum_slid_along_its_axis_is_a_longer_drum`).
The constant-twist class's curved refusals it covers under a slide are its admitted cases now: a
hollow mill's ring bottom (G6, `flat_faces::a_hollow_mill_slid_across_the_block_cuts_a_whole_slot`,
a whole slot exactly), an engraving bit slid square to its axis (G5,
`turns_and_slides::an_engraving_bit_slid_square_to_its_axis_grooves_its_shadow`, its shadow's
triangle within the rod's disc in closed form; the dispatch asks no walk of it, the bit standing
along the normal of the planes its slide keeps) and a drill beside a post it does not pass wholly
through the heights of (`rings_all_round::a_drill_beside_a_post_bores_its_hole`) and a lens
stopping in a post at both ends (`admission::a_slide_that_ends_in_the_blank_is_the_closed_classs`),
each to 1e-9; and under a turn a corner holding the axis and a cap of a tool no lone prism, refused
at C3 until a plane touching a cone narrowing along its axis was met along their generator
(`prism_twists::a_corner_holding_the_turns_axis_is_the_closed_classs`,
`a_cap_of_a_tool_no_lone_prism_turned_is_the_closed_classs`).
**A torus under a slide** builds where the slide runs along its axis or square to it, its contacts
whole circles: along the axis its equators, swept into coaxial cylinders; across it its top and
bottom rings, within their level planes, and its meridians square to the slide, swept into
cylinders along it, each touching the torus at its end poses round that meridian (`ssi`'s
`tube_along_torus`, in closed form). A bull-nose mill slid to a stop inside a block keeps of each
level its strip and its half disc (`flat_faces::a_bull_nose_mill_slid_to_a_stop_inside_the_block`,
X1, the constant-twist class refusing it, to 1e-9).

**A curved tool under a turn** builds by the same arrangement where its round faces stand about
axes along the turn's, or are balls: a cylinder's or a cone's two generators in the plane through
both axes turned (a cylinder or a cone about the turn's axis), a ball's great circle in the plane
through the axis and its centre turned (a torus), a circle square to the axis its own plane, and
each round face at both end poses. The touches they make with the tool's end poses are met in
closed form (brep.md: parallel cylinders and cones touching along a line, a ball in a torus's
tube), and a face's pieces leaving one point tangent are ordered by their curvature
(`boolean::pieces_of_face`, ways within `TANGENT_TIE` read again at one length). Held to Pappus: a
drum, a frustum and a ball turned 100° (`swept_closed::round_tools_turned_part_of_a_turn_sweep_their_sections_by_pappus`),
and turned to a stop partway (`closed_class::a_drum_turned_partway_into_a_ring_sector_stops_there`),
each to 1e-9.  (The drum turned whole through a ring sector, the constant-twist class's S1, stands
along the turn's axis read from its B-rep, and is the planar subtraction class's since #721 F1c,
`closed_characteristics::the_drum_turned_a_whole_turn_bores_the_whole_ring`, within 1e-6.)
**A closed build is never returned wrong, and fails in seconds (#777 V).** Every closed or cut
build is judged by its definition before it is returned (`swept::closed::judge`): at a jittered
grid over its domain and at each cell's own points past the one that classified it, the solid's
exact point location is read against the sweep's membership (cut from a blank, against "in the
blank and no member"), and a boundary turned inside out (volume below nothing) is caught too; a
disagreement is `Unbuilt::Wrong {at, held}`, the witness point, never a solid
(`swept_closed::a_solid_built_wrong_is_refused_at_a_witness`). **Its boundary is read where it
stands** (#880 K1): at a 2 × 2 grid of each face's own points (those its point location places on
the face), a point a hair either side along the outward normal (`1e-4` of the solid's size, at
least 64 tolerances) is judged as every other — so a face off the swept boundary is refused
wherever it stands, where the grid over the domain reads a wrong part only by its volume. The bull
nose along a line, an arc and a line, built 0.70 over its sweep of 1523.47 (one part in 64 000 of
its box) and passed, is kept whole (`tests/swept_door/bull-nose-built-wrong.json`, `swept::dump`
writing a trace by its surfaces and its points) and refused `Wrong` a hair inside a face of it,
judged again apart from its build with no witness of its cells
(`swept_door::the_judge_refuses_the_bull_nose_built_wrong`). Point location is certified for
every surface the class emits (`query::curve_surface`'s certified readings: a plane, a cone, a
torus and a conic turned as polynomials along the line, a level rim's sheet on one unknown, any
other swept or B-spline sheet by the three-unknown search, `util::isolate`;
`swept_closed::every_surface_the_closed_class_emits_locates_points_exactly`, no point wrong and no
search sampled), and a Boolean's edges by the same readings, settled by one rule (#780 R2,
brep.md's `query::settled`; a conic edge and a spline edge against a plane certified too). Each
build's work is counted in steps per stage (`util::meter`: arrangement, trace, ray, outline,
inverse, membership, judge) against `closed::BUDGET`; past it every metered
loop winds down and the build is refused as `Unbuilt::Budget {stage, at, what}`, the same way at
every run (`swept_closed::a_build_past_its_budget_refuses_by_name_within_it`) — a curve's
crossings' search among them (`meeting::crossings`, #780), whose polish charges the inverse map
and once walked every pair of near chords on, 23 minutes, after the build was stopped; it
polishes only from a pair of chords no neighbouring pair stands closer than, since every pair of
two curves running within reach of one another walks to the same place (#780 C1: a short arc
beside a traced meeting, 26,000 pairs and no crossing among them, ran the build's inverse budget
down); it polishes first from each curve's own ends, where an end on the other curve is the
meeting exactly, keeps the nearest of the polishes landing on one crossing, and leaves a pair
farther apart than the reach and its chords' sags (#780 C2: a cone's contact ruling's foot, which a
polish from chords crawled toward along two tangent curves and stopped 4e-4 short of). A stopped
build is told by its type, never its words (#780 R3): every phase between its
stages asks the one check `util::meter::go_on`, whose `Stopped` names the stage and becomes
`Unbuilt::Budget`; a bounded search says why it gave up (`util::isolate::GaveUp`), so a certified
reading stopped by the build reads nothing more where one past its most boxes, or a pair with no
form, is sampled; and a sheet's inverse map searches no further
(`swept_closed::a_build_past_its_budget_stops_by_one_typed_check`,
`roots::a_search_says_why_it_gave_up`). The run #776 saw stall for hours, a ball-end mill screwed
through a ring sector (a ball beside a side about an axis along the screw's, admitted), is cut to
the volume it removes apart from the kernel, in helical coordinates to rounding, within a
millionth, and to a Monte Carlo of the sweep's definition within four of its standard errors
(`swept_closed::the_ball_end_mill_screwed_through_a_ring_sector_is_cut_right`, slow tier, about
ten seconds of build; until #780 C1 refused by its inverse stage after three minutes); its inverse
stage given a thousandth of `BUDGET`'s, every other stage its whole, it is refused there by name in
seconds, the same way twice
(`swept_closed::the_ball_end_mill_screwed_through_a_ring_sector_is_refused_by_its_inverse_maps_budget`).
`SOLVENT_SWEEP_PROFILE` prints a build's counts, its meetings in closed form against traced per
pair of surface kinds and the slowest, its curve–surface searches certified against sampled, and
its deepest outline: a performance change cites it before and after. `SOLVENT_SWEEP_DUMP=<dir>`
writes a failed build's domain and candidates whole (`swept::dump`), replayed alone and reduced
to the fewest candidates that still fail (`swept_closed::a_failed_builds_arrangement_is_dumped_replayed_and_reduced`;
the loop is docs/testing.md's). A build refused in its trim writes what the trim was given
(`dump::dump_trim`, #942 F5): the tool, the trajectory by its structure, the roll, the bar, the trim's
reading, the candidates with their face families' walls, rails and rims, and the given meetings;
`load_trim` reads them back, every candidate and meeting bit for bit
(`swept_general::the_general_roads_candidates_are_written_and_read_back_whole`), and its replay
refuses as the build did (`swept_general::a_refused_trim_replays_from_its_dump_to_the_same_refusal`,
and in the slow tier the bench's tumbling cube). A frame carried along a B-spline
(`trajectory::Along`) is written as its curve exactly, its home, which frame and its name, and made
again from them (`Path::along`), its poses and rates read back bit for bit
(`swept_rings::a_frame_carried_along_a_spline_is_written_and_read_back_whole`, #942 T1d-ring);
any other path read only by evaluating it, a pace and a path of pieces stay refused by name.

**A piece is one verdict all over, or a meeting is missing, and the trim completes it** (#942 F2,
`trim`'s `sided`, `missing_across` and `completed`): each piece is read at up to eight of its inner
points, the first that settles its verdict and as many as seven more that hold it there. Two that
differ, the one read off the boundary proved clear of it by `CLEAR` hairs (`Swept::beyond`), are a
witness: a meeting the trim was not given parts them. Where the result does not close, each edge it
uses once is read across, `ACROSS` hairs either way on every candidate face through its middle: the
face kept there read clear of the boundary, or a face not kept read as the boundary, is a witness
with the point its piece was read at. From a witness the face is walked between its two points in
its own parameters (`Located::uv`, the branch of a folded wall the face is on), and wherever another
candidate's face crosses the walk where no given curve passes, the two surfaces' meeting is traced
from the crossing (`ssi::trace`, else marched in their parameters), added to their given meeting or
given as a new one, and the trim run again, up to `ROUNDS` times. The gate has no sweep's road in
it (`swept_trim::a_meeting_given_with_a_branch_left_out_is_completed_from_its_witness`): the bar
screwed a half turn, its candidates entered by hand, each end pose's face given its closed-form
meeting with a helicoid patch less the branch across the patch, completed to the helical integral
apart from the build. On the general road's own candidates
(`swept_general::a_meeting_left_out_of_the_trim_is_completed_from_its_witness`): the cube tumbling
5°, its fans' branches beside their rails taken out of what it is given, completed to the volume the
whole given builds. A witness nothing missing crosses is the refusal, naming what parts it where it
can: a pair met by search that missed the crossing, or another face of the same surface crossing the
walk — the surface passing back through itself, which no given meeting of two surfaces lays (the
tumbling cube at 75°, its edge 5's fan crossing itself, until the general road cut such a fan into
runs, below). A mixed piece is never kept whole or dropped whole.
Faces whose surfaces a `Given` names are always met, where their boxes do (`trim`'s pairing): the
given curves are the meeting laid with no search, and near balls alone left a thin stretch's face
and the plane it crosses unpaired.

**Trimming by certified membership, face by face (#880 E1, `swept::trim`; docs/swept-solid-design.md
§12).** A closed swept solid is built from candidates given to it — the tool's faces at the end
poses, the sheets its contacts and edges sweep — and the meetings known by construction, with no
blank: each candidate meshed and zoned by the sweep's depth (`member::Swept::beyond`: a ball about a
triangle proved interior where `m < −r` at its middle, exterior where `m > r`, `m` being
1-Lipschitz, else halved to the resolution and left near; `None` the cautious answer past `L h ≤
r/4` or 256 stretches); two faces of two candidates met only where near balls of each stand within
reach (`boolean::trimmed`, the arrangement's phases with `boolean::Meet` filtering its edge–face
crossings and face pairs; no cell built); each piece kept where membership a hair to either side of
it differs — the hair at least four times the membership mesh's sag — turned so its member side
lies behind it; the kept pieces assembled and healed as a selection's are; and the result checked
and judged by its definition (`closed::judge`) before it is returned. With no filter the
arrangement is unchanged. The bar of `square-bar-screwed-through-rod`, screwed its four turns — the
arrangement refusing it ("a cylinder's pieces do not close") — is trimmed from hand-entered
candidates (each end-pose face a sheet past its edges, `trim::planes_past`; each edge along the axis
and each long face's contact line its cylinder; each level edge its helicoid's patch,
`trim::screwed_segment`) to the helical integral worked apart from the build to 1e-9, its STEP file
reading back, and cut from the rod by the ordinary Boolean it is the bench's settled solid to 1e-10
(`swept_trim::the_bar_screwed_through_the_rod_is_trimmed_over_its_whole_roll`; two turns,
`the_bar_screwed_two_turns_is_trimmed_from_hand_entered_candidates`). `closed`'s own candidates
trimmed (`closed::trimmed`) are the arrangement's solid from fewer meetings
(`swept_trim::closeds_candidates_trimmed_are_their_arrangements_solid`). The ring pushed past its fold,
its inner contact entered in arcs cut at its cusps and each sheet's second meeting with each end
pose given (`t = −2q ± √(2(2R²|D_xy|² − |p|² − R² + r²))` along the slide), is trimmed as far as its
cusps and refused there, never built wrong (`swept_trim::a_ring_past_its_fold_is_trimmed_up_to_its_cusps`,
slow tier): the open box is #880 T1's fold cut.

**A face's contact under a constant twist, in pieces (#880 Q1b S1, `swept::contacts`;
docs/swept-solid-design.md §13).** Under a slide, a turn or a screw the points of a tool in contact are
fixed on it, and a whole tool's contact is a graph: `contacts::face_contact` reads a face's as the zero
set of `g = n · v` over its parameters, for any surface. It samples `g` on a grid over the face's
parameter box (`Located::parameter_box`, its loops' outline's, as many cells each way as the side's
length in space asks, `CELLS` at least) and closes each change of sign on a cell's edge by bisection.
It links the roots cell by cell, a cell crossed four times through its double point where `∇g = 0`
there and `g` is nought (the pieces meeting there end `Singular`), else by its saddle's own value.
It cuts each polyline where it leaves the face (`Located::holds_parameters`, the outline's winding),
each end placed on the boundary by bisection along the curve, and settles each point onto `g = 0` by
Newton across the curve. Points are added until every chord is within the tolerance of the curve,
and pieces ending at one point either side of a seam are joined, a loop closed. A face the motion keeps
in its own surface (`g ≡ 0` over it) is `Whole`. A ring's two roots meeting is no branch of the set,
only where the curve turns back along the ring: the leaning torus of `torus-screwed-through-rod` is in
contact along one closed curve through both its seams, where the constant-twist class's walk refuses
it ("a double point on a ring"). Held on that torus, the V wheel of `v-wheel-screwed-through-rod`, a
box leaning to a screw and a drum turned about its own axis: every point within `1e-9` of `g`'s
greatest of nought and in its face; no change of sign on a grid four times finer without a piece
within a cell; each ring's two closed-form roots (`Surface::ring_contact`) on a piece within the
tolerance; a plane's contact a line across it ending on its boundary; the drum's side `Whole`
(`swept_contacts`).

**A piece carried over the roll, and a sweep's candidates under a constant twist (#880 Q1b S3, S4).**
A piece is fitted as the cubic B-spline through points of the contact by chord length
(`contacts::piece_curve`), within a tenth of the tolerance of the contact itself: from seventeen of
the piece's points spread along it, its ends among them, every span whose middle stands farther off
`g = 0` than that given a point between its two, the parameters' midpoint settled (a seam crossed
unwrapped by the surface's period). Every node is a point of the curve, so the fit closes at a
cubic's rate; read along the piece's polyline by its own chord length, whose speed jumps at each
vertex, it closed at a line's, doubled its spans to four thousand, and every inverse on the sheet
read them all (750 µs an inverse on the leaning torus's sheets, 28 µs now). It is carried exactly (`contacts::carried`):
placed at the roll's start and carried to its end as one face of a blend between the curve and its
image (`blend::Blend`, `Carry::Line` under a slide, `Carry::Screw` under a turn or a screw), its
rails the paths of its ends (`blend::Iso`), a closed piece's one rail its seam; the carry is held to
the path's own pose at the roll's end. `contacts::candidates` gives each face's pieces carried and
the tool at the roll's two ends; a face read whole is refused by name (`Curved`) before any face is
read. **A sharp edge's fan is a contact of its own** (S2, `contacts::fan_runs`): a point of an edge
between two faces not smooth there bounds the sweep where its velocity is square to a normal of the
fan between the faces' — where the two faces' `n · v` differ in sign — so each stretch of the edge
where they do, its ends roots of one face's `n · v` (bracketed over 512 points of the edge, the face
whose `n · v` turns there the one solved), a closed edge's stretch through its seam one, is a piece:
its section the edge itself, fitted through points of it, carried as any other, crossing each of its
two faces at an end pose simply (order one in `pose_meeting`, where a face's own contact touches it,
order two). On the V wheel's rim and the drum's (`swept_contacts::a_sharp_edges_fan_is_in_contact_between_its_faces_contacts`,
S2's gate): every stretch ends where `n · v` of one face is nought within the tolerance, and on a
grid a hundred times finer the faces' `n · v` differ in sign inside every stretch and agree between.

Each piece is cut into stretches, each a candidate of its own (`contacts::stretches`): the trim keeps
or drops a candidate's piece by membership and meets a candidate only with others, so the leaning
torus's one closed contact — its outer branch bounding the sweep and its inner one buried — was read at
a buried point and dropped whole. A closed piece is cut in four at least, no stretch longer than a
quarter of the tool, each fitted through its ends exactly; neighbouring stretches meet smoothly along
the rail they share, which is given (P4, `topo::Given`), not searched for. **Every two sheets are
given their whole meeting** (`shared_paths`): two sheets of one carry meet only along whole paths,
where their sections cross or touch in its invariants, so each pair is given those paths (each the
one sheet's `Iso` there, laid where both faces hold it), and a pair sharing none is given none and
not searched. Found from the invariant images' chords that cross or come within a thousandth of the
tool, closed on by damped Gauss–Newton, kept within the tolerance, and each valley of points whose
gap stays within it taken once, where the gap is least (golden section along one section of the
least over the other). At a double point of the contact — a saddle of `g`, the closed piece passing
it twice and each stretch turning a corner through it — the two stretches' sections touch in the
invariants, as every two curves through one point of the tool do (the invariants' differential has
the carry's velocity, which lies in the surface there, in its kernel), and their sheets touch along
that point's path: Newton alone, on that kinked double root, read five paths a hair apart, and
searched, the march along the one path crossed to the other where the sheets nearly touch between.
**A contact is cut at its double points** (`face_contact`): it is smooth but where two branches
cross, so a piece whose polyline turns by more than 30° there has passed one the grid did not see as
a saddle — the leaning torus's stands on the crossing of its two seams, a node of the grid, where its
one closed piece ran through it twice and turned a corner each time, and every sheet over such a
stretch is creased along that point's path. Cut there, the corner placed on the double point where
Newton finds `∇g = 0` within a cell, each end `Singular`, a closed piece opened at its first corner:
four stretches then end on the point's path. Every two of those part so slowly from it that the
sections' own fit can cross them again beside it (7e-3 along, on the torus, where laid as a path it
was a slit in the sheet), so a valley holding an exact root at an end of both sections is placed
there (`swept_contacts::every_two_sheets_of_one_carry_are_given_the_paths_they_share`). A rail is one point's
path and a sheet a union of paths, and two paths of one carry are one or apart, so a rail meets
another stretch's sheet nowhere or lies in it (`Blend::carried_gap` reads how far apart, in the
carry's invariants): each cut is moved, within a quarter of its stretch, to the point whose path
stands clearest of the piece's other points, by a thousandth of the tool where one does — a cut at an
even length on the torus stood 7e-6 from another stretch's paths, and its rail ran beside that sheet
its whole length, which no search settles. **Each sheet is given its whole meeting with the tool at
each end** (`pose_meeting`): with every face of the posed tool, the zero set of `F(u, v)`, the face's
signed distance at the sheet's point, read in the sheet's own parameters; and with the face its
section lies on, at the end its rim is carried to (`v = e`), where the sheet touches the face along
the rim and `F = (v − e)² h`, the zero set of `h` alone — what of a buried stretch passes back into
the tool a little way into the roll (on the torus, 9° on), reaching the rim where `h` changes sign
along it, and at a double point of the contact leaving the rim's corner. The rim itself is the
sheet's own edge, which the arrangement reads lying on the face, and is not given again (given, it
was laid a second time beside that edge, the two cut a hair apart). `h` is `F` less its value and
rate at the rim over `(v − e)²`, and within a hundred-thousandth of the roll of the rim its Taylor
series there, the one passing smoothly into the other, so the two readings are one function (one
jumping to the other made a sign change of its own along the rail, and at the kernel's tolerance
set a branch's points between two curves). **The rim's value and rate are read exactly** — `F` there,
and its gradient along the carry's own velocity (`Carry::rate`) — and the series' second and third
terms by differences of that rate: by five-point differences of `F` a thousandth of the roll apart,
on the leaning torus, whose carry moves a point a tenth of a millimetre in that step past a tube of
radius 2, the rate took the series' fifth-order truncation, 2.7e-5 for its own 1e-8, and the branch
beside the rim stood that much times `w` off the tool (4e-8, past the kernel's tolerance, refused
by the check). A branch is settled on `h` within a thousandth of the roll of the rim and on `F`
past four, and between on `F` less a share of the rim's value and rate that falls smoothly from all
of it to none, so its points lie on one curve passing from `h`'s zero set into `F`'s: settled on
the one or the other across a single edge, they stood between two curves a tenth of the kernel's
tolerance apart, and the fit chased them until four thousand nodes stood in a span. Each branch is marched over a grid of the
parameters, its crossings of the cells' edges exact, a branch's end beside a double point's corner
by no more than `h`'s rounding there puts it set on the corner, and fitted (`fitted`) from seventeen
of its points, a span split where its middle stands off the curve, measured across its chord from
the point it would be split at. Sought, a branch reaching the rim was marched to a stop a step
short of it, and at the double point laid beside the rim; given, the arrangement holds a given
meeting to the tolerance (`boolean`'s `triple_points`), not to the tolerance over the sine of its
surfaces' angle, a trace's, which at a double point, where every sheet and the pose are tangent,
grew until two given curves leaving the point a few degrees apart were cut a centimetre along
(`swept_contacts::each_sheet_is_given_its_meeting_with_the_tool_at_each_end`). The rim is given too:
the sheet's own edge and the rim given are one curve, merged where the meetings crossing them are
cut alike, and without it nothing lays the rim on the pose's face, which then stood whole.

**The trim of a screwed torus** (`swept_contacts::a_rod_grooved_by_a_leaning_torus_screwed_along_it_is_its_volume`,
S4's gate for `torus-screwed-through-rod`): the closed sweep trimmed from those candidates, judged,
and cut from the rod is the groove's volume computed apart from it (1460.6300031715, by the
helical heights the torus reaches at each radius) within ten tolerances, built to 1e-5 and to 1e-6.
Four things it took.
**A tool that is where each of its faces' surfaces has it inside is read exactly** (`member::Solid`,
`exactly`): its faces planes, cylinders, cones, balls or tori, the greatest of their signed
distances, each turned to read outward as its face does, is 1-Lipschitz, nought on the boundary and
negative inside, so membership has no sag; taken only where every point of the tool's mesh stands on
each surface's inner side (a concave tool is not that greatest: the solid a turned ring builds, read
so, stood 12 inside where it was out) and held to the tool's own point location at 512 points over
its box. A mesh's sag — a mesh's (a hundredth of the tool) set the hair a
piece's sides are read at, and two sheets touching along a path stand within a thousandth of each
other a centimetre off it, which no side read at that hair tells apart. **The hair is the
tolerance's**, a few of them (`Trim::hair`): above the sections' fit, below the thinnest piece
beside a touch; the tool's 1e-4 read those wrong. **A piece proved inside or outside the sweep at a
point of it bounds nothing** (`trim`'s `side`, `Swept::beyond` at `ON_CURVE` tolerances), read
before its sides. **A fit merges nodes within the tolerance** (`fitted`): a cubic through two
nodes a hair apart swung 160 off its branch between them, unread by a span too short to check,
and the flux and the mesh of the face it bounded read it so; and a branch two of whose roots
stood at one place was refused whole. Each piece of contact is cut at every double point it
passes (S1's gate: a piece ends on the face's boundary or where `∇g = 0`), where `|∇g|` falls to
a least and Newton holds one, as well as where it turns sharply. **At a finer tolerance**: a
branch of a sheet's meeting with a pose is settled on `h` and then onto `F` itself off the rim, a
move of a few tolerances (`h`'s zero set is where `F` is the rim's own value and rate carried out,
the section's fit, and a branch settled on it alone stood 2.5e-6 off the tool at 1e-6; Newton on
`F` alone wandered near a fold, where both its factors are small). The arrangement holds a given
meeting to the tolerance throughout (`brep.md`): where an edge meets a face whose surface a face it
bounds is given a meeting with and the search is refused, it is read off the given curves; a
touch run reaching an edge's own end is that end; two given meetings' crossing is kept where their
curves cross; and no vertex is taken onto a given meeting's curve from farther than `ON_CURVE`
tolerances. At a double point's corner, where `h` is nought but for its rounding, its zero line
clips the corner and leaves a root of rounding on each of the corner's two sides besides the
branch's own, three in one cell, which no pairing joins: the corner is the root those two stand
for, joined to the third (`pose_meeting`).

The build's tolerance must be one a fit can hold: a contact fitted within a tenth of
`geom::tolerance` (5e-10 of the size) takes thousands of spans, and its rim then stands off its face
past the tolerance (3.7e-8 against 2.45e-8 on the leaning torus), so the edge reads as crossing it.
**The front door** (`closed::closed`, `cut_from`): under a constant twist, what the closed class
refuses as `Curved` goes the contact's road (`closed::contacts_road`: the candidates, trimmed at a
hair of four tolerances or a millionth of the tool, judged, cut from the blank), and where that road
refuses too the closed class's refusal stands. S4's three cases are built
through it at 1e-5, each written as a STEP file that reads back as the solid
(`swept_contacts::…_through_the_front_door`): the torus screwed through the rod, to 1460.6300031715;
the V wheel, its rim's fan a sheet, to 1554.3809694 (the rod cut where the helical invariants
`(ρ, z − c φ)` lie in the wheel's shadow, the radii by Gauss–Legendre, moving 1e-5 a doubling at
forty points; built, 1554.3809657); and the drum leaning 25° to a screw through the ring sector,
both rims' fans sheets, to 50.2500186377 (the strip of helical heights its shadow covers at each
radius, integrated by Gauss–Legendre between the strip's kinks — where the shadow splits in two and
where its ends cross the window's — over sixteen pieces of each panel, eight giving 2e-10 less;
built, 50.2500191). At the
kernel's own tolerance (`geom::tolerance`, a billionth of the size, what the bench builds them at)
the three are built alike, to their volumes and their STEP files, in about a minute
(`swept_contacts::the_three_cases_are_cut_at_the_kernels_own_tolerance`, slow tier): the torus to
1460.6300031967, 2.5e-8 off. The sharp-rimmed round slid at a lean, #810's negative control,
builds through its fan to the meridian's own reading within 1e-5 of the volume
(`swept_slid::a_round_meeting_a_sharp_rim_at_a_lean_builds_through_its_fan`), its admission
(`closed::reads`) still refusing it as `Curved` at the rim.

**The front door, `graph::sweep(tool, path, roll, tolerance)`** (#880 T6, P1; `graph.rs`, its roads `swept/door.rs`):
the closed solid the tool fills over the roll, and nothing else — no argument, row or refusal of it
names a blank; subtracting is the ordinary Boolean's (`boolean::combined`, `Op::Cut`). It asks the
blank-free roads `closed::closed` asks with no blank, in that order, by what the tool and the motion
are: a whole turn by its quotient's closed form (`turned_whole`, a convex polyhedral tool) or its
shadow (`shadow::turned`); a slide, a turn, a screw or a path of pieces of them by the arrangement
of the closed class's candidates; under a constant twist, a tool that class refuses as `Curved` or
`Folded` by the contact's road, trimmed by membership; a motion keeping a plane by `planar_solid`
(a prism) or `upright` (an upright tool of revolution); any other motion by K2's sheet
(`patches`, a convex solid of revolution), the general road (`general`, a polyhedral tool, trimmed)
or the ring road and then the tube road (`rings`, `tube`); and what all of these refuse by the
trims of its sheets, traced (`traced`, `door::within`): any tool under any one smooth motion, over
seconds, so it is asked last. It counts against the same budget, and it is not asked where a closed
road went past its budget or found the solid no manifold, which are answers and not limits of the
road, nor for a tolerance under a thousandth (`shell::STATED`), which its fitted sheets do not hold: who
asks for closer is refused as before, and never given a fit unsaid. Gate:
`swept_door::a_sheet_coming_back_is_traced_through_the_door`. Every build is judged by its road as
before; the refusal returned is the one that names what stops the sweep (the closed class's where
the contact's road refuses too), an `Unbuilt` with its witness — `Curved`, `Folded`, `Returns`,
`Unsettled`, `Budget`, `Wrong` — and `Failed` before anything is read for a tool with no face or a
roll or a bar that is no number. **The bar is the door's** (`door::bar`): a thousandth of the
least radius the tool holds, its round faces' and its curved edges' (a circle's radius, any other
curve's least radius of curvature read at 64 points along it), or of its size where it holds none;
a caller with a bar of its own calls `closed::closed`. The spline bar screwed through the rod is the bar's
gate: at a thousandth of its size (0.0184) the contact's road refuses it `Curved`, at a thousandth
of its section's tip's radius of curvature (6.6e-4) it builds the solid the bench's 0.01 did.
`cut_from`, `dispatch::sweep` and the blank-scoped classes stay beside it, #699's. Gate:
`swept_door` — one case per road held to a volume made apart from the build (a block turned whole
to its annulus; the leaning V wheel turned whole to its shadow's integral and to the shadow called
directly; a block slid aslant to its zonotope; the leaning torus screwed and cut from its rod to
1460.6300031715 and to the contact's road called directly; the rack's tooth cut from its blank to
9042.502788955; a ball turned, read as any motion, to Pappus's volume; the tumbling cube to a Monte
Carlo of the definition and to `closed`, slow tier), the bar's rule, and one refusal of each kind
it can be asked into. **What it does not yet build that `cut_from` does** is measured case by case
in docs/swept-solid-design.md §14: a toolpath of many pieces (`pieces::cut` cuts piece by piece);
a sweep built only within a blank's reach (`clipped_road`, the general road's and the rack's
reach, the ring entered by depth). The bull nose along a line, an arc and a line, built 0.70 over
its sweep and passed by the judge until #880 K1 (the meetings at its joins, brep.md's
`tube_along_torus` and `tori_touching`), is built to its closed form `∫ (2ρL + πρ²) dz` to 1e-9
(`swept_door::a_bull_nose_along_a_line_an_arc_and_a_line_through_the_door_is_its_sweep`), its turn
alone from the pose its path places it at to Pappus's
(`swept_door::a_bull_nose_turned_from_a_pose_turned_two_radians_is_its_sweep`). **A path of pieces
with a screw among them is its pieces' sweeps united** (#880 K1, `closed::united`): where every
piece over the roll is a constant twist or one taken up where the piece before it left the tool
(`Trajectory::Placed`), and one is no slide or turn, each is swept alone over its stretch of the
roll by the road that takes it (`closed::build`, judged there; a placed one as the placed tool
under its twist), the sweeps united in the path's order by the ordinary Boolean
(`boolean::combined`, `Op::Union`) — the sweep over a concatenated roll being the union of the
sweeps over its stretches, and two pieces meeting where both hold the tool at their join — and the
union judged against the whole path's membership over a box a tenth of its size past it; cut from
a blank, the union cut. A path of slides and turns alone stays on the one arrangement. Gate:
`swept_door::a_square_thread_with_a_run_out_through_the_door_is_its_sweep` (slow tier), #886's bar
screwed 990° about z rising 6 a turn and slid 3 straight out along its length: the union to the
screw's closed form, the slide's new part and what of it the screw holds by a helix's entry into
the bar's arc integrated over its section, to 1e-8, and cut from the rod to brep-bench's settled
1364.02421385 and 822.6335769893.

**A slide through a blank, by its shadow** (`swept::through`): what the closed class refuses as
`Curved` or `Folded` under a slide that carries the tool from wholly before the blank to wholly past
it is cut by the tool's shadow along the slide, ahead of the contact's road. On every line along the
slide meeting the tool the blank lies between the tool's start and its end, so the sweep holds it,
and on a line missing the tool nothing does: the cut is the blank less a prism over the shadow. Each
face's contact under the slide (`contacts::face_contact_within`, its points filled to a
ten-thousandth of the tool chord by chord, each still settled within the tolerance; `piece_curve`
fits it, the buried parts left out) and each sharp edge, and each edge of a face in contact all over
(a line, a circle as its rational arc, or a B-spline; any other curve refuses the road), is carried
along the slide onto the plane square to it — affine, so a B-spline's poles carried are its image's,
exactly — and the images arranged as a turn's shadow is (`shadow::arranged`, shared with
`shadow::turned` through `shadow::Candidate`: split where two cross or one crosses itself, a closed
one at its middle too, kept where the shadow lies on one side alone, linked into regions and holes).
A side is read by whether the line along the slide through it meets the tool's mesh
(`member::Solid::line`: crossed through its triangles' boxes, inside where a stretch between two
crossings stands deeper than the mesh's sag, `mesh_sag`, not rounding's where the tool is read
exactly), and the loops' parity judged against it on a grid clear of the boundary. Each region is a
profile in the plane, each piece its candidate's stretch with its end poles on the arrangement's
vertices, extruded (`build::prism`, its walls `Surface::Extrusion`s) past the blank's heights within
the prism over the tool's box seen along the slide (`span_within`), and cut from the blank; a plane
of the blank the slide crosses meets a wall in its curve carried along the slide onto it, exactly
(`ssi`: a B-spline's or a line's, the plane meeting each generator at `SHALLOW` or more). Whether the
tool starts before the blank and ends past it is read on boxes, the blank's within that prism; a
slide that does not, or a shadow refused or judged wrong, is left to the contact's road. The gate:
`swept_through` — the coil spring through its plate at the kernel's tolerance (3541.9379700, two
solids walled by extrusions, a STEP file that reads back; 51 s by the contact's road, 0.6 s by its
shadow), a spheroid pushed aslant through a slab (its contact one closed curve; the slab less its
thickness times `π abc √(dᵀAd)/|d_z|`), and a ring pushed into a block and stopping there left to
the other roads.

**Poles: a turn or a screw past the axis, and rings in contact all round (#880 Q1b S5).** Under a
turn every point of a section runs round a circle about the axis, so **each sheet lies on the
surface of revolution of its section's meridian image** `(ρ, h)` (`contacts::meridian_surface`): a
plane, cylinder or cone where the image is a line within the tolerance, a ball or torus where it is a
circle (fitted by quarters where its ends meet), else a `Surface::Revolution` of the fitted
meridian, one surface reused for coincident images (a piece's mirror halves); the sheet's rails are
circles about the axis, its rims' parameter curves interpolated by angle about the axis (a point near
the axis takes its neighbour's angle, a torus's `v` its place on its own meridian, the end rim read
ahead by the turn so a turn past a whole one stands where the walk left it) and refined until they
stand within a tenth of the tolerance of the rim. Two sheets about one axis meet in circles, which the
arrangement reads in closed form: the turn's givens are the sheets' closed-form meetings less the
circles both sections end on (shared rails). **A section is cut where its meridian image folds back
and where it crosses the axis** (`folds`, `folded`): each side its own sheet, the axis point settled
onto the surface along the axis and the end `Singular`; an end on the axis does not move, its rail a
degenerate edge, and a pose meeting's branch from one pole to another meets nothing. **A part is
buried where its path dips into the tool on both sides** (`buried`): read at seven inner points to
second order — the face's normal curvature along the motion against the motion's own — where the
greatest of the faces' signed distances at the point moved a step either way falls below a
thousandth of the tool times the step's square; a point that does not move abstains. A ball is
redrawn with its poles off its contact (its contact the great circle through the axis). **A contact
along a face's own edge is the edge's** — read with the edge's fan, `fan_runs` taking a run where one
face's `n · v` is nought along at least three samples — **and one along its seam the face's own**
(the cone spun about a line through it, in contact along its seam's generator). **A piece reaching a
pole of the face's parameters runs on to it** (`face_contact`): a cone's apex, where no node of the
grid reads `g`, a branch ended a cell short; pieces meeting at the pole are not joined as across a
seam. The rod spun about a line through it (41.685706292608, the slices' areas closed in `ρ` and
Gauss–Legendre in height), the ball swung across its own centre line (59.333194348871), the coin
turned about a line through its rim (46.547001074918), the pin swung through a ring sector
(`80π/3 − (π/6)(57 + 1/6)`, closed) and the cone spun about a line through it (288.49505, the arcs
of each circle the cone holds swept on by the turn, by adaptive Gauss–Kronrod, known to 1e-5) are
each held to a volume made apart from the build and to a STEP file at 1e-5, and at the kernel's tolerance in the
slow tier (`swept_contacts::the_turned_cases_are_cut_at_the_kernels_own_tolerance`). Beside the
circle where the cone's two branches of contact cross, its sheet is covered by both end poses less
deeply than membership's sag: **a trimmed piece inside the tool at either end of the roll is inside
the sweep**, read exactly (`Located::solid_place`) before its sides.

**Screwed through whole turns** (`drum-end-screwed-through-rod`, `cone-point-screwed-through-rod`,
four turns rising 6, `swept_contacts::a_drum_end_and_a_cone_point_screwed_through_a_rod_are_cut_through_the_front_door`,
slow tier, each within its boundary's area times the kernel's tolerance of the volume made apart: the
rod less `20 ∫ ρ W(ρ) dρ`, `W` the width of the tool's section at radius `ρ` across the screw, the
roll passing the whole section at every height of the rod — 1339.548902340676 and 1513.245603582067).
**A sheet's meeting with a posed face is read only where the face is** (`pose_meeting`, its box grown
by two cells) **and not along its rim lifted whole turns on**, where the rim lies on the face's surface
again (a disc whose plane holds the screw's axis, touched by its rim's fan each turn): a touch, `F` a
square there, crossing nothing, whose rounding the grid read as crumbs of branches. Two fans of one
rim share the path of the rim's points a tenth of a turn apart and cross along it at under a degree,
so **an edge's crossing with a surface whose meeting with a face the edge bounds is given is where the
edge crosses the given curves** (`boolean`): the search's root, that tolerance over the sine off the
path, is moved onto the given crossing within a thousand tolerances of it, and a flat root lying on a
given curve is not moved onto another cut. Where membership a hair off **a piece of the tool's own
face at an end of the roll** cannot settle near that end (the start cone along its base rim, a band
narrower than the hair), behind it is the tool and ahead of it is swept where the face leads the
motion there (`trim`). A cycle of a face's pieces no outer cycle holds and smaller than a millionth
of the face's parameters — three faces of other operands all but tangent at its corner — bounds
nothing and is left out (`boolean`'s `pieces_of_face`). **A branch of a sheet's meeting with a posed
face the section does not lie on is clipped to that face** (`pose_meeting`, #880 T1e): where the
branch leaves the face (`query::Located::face_place` read along it, the crossing bisected) it ends,
and an end within the root of the tolerance of a corner of the sheet is put on the corner. Read
whole, a branch ran on over the face's surface past its rim, where nothing of the tool stands. With these the contact's road also builds
the screwed bull-nose (`swept_patches`) to the volume worked apart.

**Free-form faces (#880 Q1b S6).** A face's contact is read numerically on any surface, so S6 is
what the faces' shapes leave to the road's later steps. **A piece ending on the face's boundary ends
at `g`'s root along that edge** (`face_contact`): placed by halving across the boundary in the face's
own parameters, the coil spring's tube's contact and its ball cap's met the rim between them 4.3e-5
apart, and the two sheets' rails along that path did not close; read along the edge with the face's
normal, the two roots are one where the faces are tangent, each its own across a crease. **A face closed
by its own seam is unwrapped across it** (`piece_curve`, given the tool's `Located`): a parameter the
surface gives no period, whose box's two sides are one curve in space — an extrusion of a closed
spline — is read as one a period the box's width, so a piece joined across that seam is fitted
through points beside one another (fitted across the bar, the spline bar's inner contact took a cubic
61 long for its 17). **Membership's mesh is held to the sag measured over every triangle** (`member::Solid::new`): the
mesher reads a triangle's sag at its middle and its inner sides' alone, and on the drafted slot a point
of the tool's own cone stood 1.1e-3 off a mesh measured 9.5e-4 — past `Swept::beyond`'s margin, so a
piece of the end pose's face it bounds was proved outside and dropped; each triangle's sides' and
middle's distance from its face is measured too, the greater taken. The spheroid wheel screwed through a rod
(1559.464104558205: unrolled, the rod less `20 ∫ ρ W(ρ) dρ`, `W` the section's width across the
screw), the drafted slot screwed through it (1401.313962654651, the same way, its half height drafted)
and the coil spring slid aslant through a plate (3541.9379700: the plate less its thickness times the
spring's shadow along the slide, by scanlines). **A face's contact is cut where its burial changes**
(`cut_at_burial`, under a screw or a slide): where the path of its points passes from dipping inside
the tool to rising off it — read at 64 points along the piece and bisected to a point of it — the
sheet passes from sweeping only the inside to bounding, and its meeting with the posed tool leaves its
rim there; cut there as a corner (`Singular`), the meeting's branch ends on the corner. Cut at a length
instead, the spline bar's far contact left a buried stretch beside a bounding one and a sliver where
they and the pose met that no membership read settled. Two stretches with a buried one left out
between them are not neighbours and are given no rail: given the one's end as both's, the leaning
torus's sheets were given a path 0.48 off one of them. A closed spline's nearest point found at its
seam is refined from the seam's other end too and the nearer kept (`nurbs::BSpline`): held at the
seam, an extrusion's point beside it read a foot 0.07 off, and a spurious burial. **A meeting's end at a
vertex the face's boundary holds takes that node's parameters** (`boolean`'s `FaceCut::internal`),
where both are that point: at a sheet's corner where its two rates nearly agree the walked inverse
stood 0.017 along the rim from the corner's own, and the meeting hung there, parting nothing. The
spline bar screwed through the rod (1335.319593047173, unrolled, the most of `acos(x/ρ) − z/a` over
the section's lower left boundary) joins the other three, each cut at the kernel's tolerance within
its boundary's area times it (`swept_contacts::s6s_free_form_faces_are_cut_through_the_front_door`,
slow tier, S6's gate): all of Q1b's fourteen cases build (docs/swept-solid-design.md §13).

**A drawing reaches the contact's road through the closed class's admission** (`swept::dispatch`,
#880 Q1b): under a slide, a turn or a screw a tool the class reads no candidate for
(`closed::reads` refusing it `Curved`), or whose sheet folds (`Folded`), is admitted where the
class asked first refused it by a row the road answers (`road_answers`: the tool unread, T1 and T2;
a contact no regular curve, S1; an end of the roll in the blank, E1; a fold, E3 and S3, since #880
T1c), and its build takes the road. A stock reached twice on a ring (S2) and a sheet's crossing (E4,
S4) keep their first refusal. **Folds in drawings** (#880 T1c): `folded_ring.sv`, `leaning_ring.sv`'s
ring leaning past its fold, refused at E1 by the walk and read `Folded` by the class, is admitted
past both and built by the road to brep-bench's `ring-pushed-in-past-its-fold` within 1e-9
(`solid_sweeps_examples::the_ring_pushed_past_its_fold_bores_round_its_cusped_core`); `tight_ball.sv`,
brep-bench's ball round a tight helix inside a block, which the class takes as a ball under a screw
and whose build sends the fold to the road, to its ball within 1e-8
(`solid_sweeps_examples::the_ball_screwed_round_a_tight_helix_hollows_the_block`). Under a turn a
sheet lies on its meridian's surface of revolution, so a fold's two leaves lie on one surface and
overlap, and the trim keeps them once: `tangent_rod.sv`, a rod lying level along the way it turns,
the closed class reading its side curved past its candidates at the fold, is built by the road to
its arcs' closed form within 1e-6
(`solid_sweeps_examples::the_rod_turned_along_itself_hollows_the_block_past_its_fold`). **Two
sections whose images about a turn's axis are one curve sweep one surface** (`contacts::meridian_surface`):
the rod's two end rims, a tool's mirror pieces; the second is matched to the first's meridian
within twice the tolerance, measured on the fitted meridian itself (its polyline finds the stretch,
a golden section settles it), so their coincident pieces are one surface to `ssi::same` and the
trim keeps the lower operand's. The twist drill's
flute wheel too steep for its helix is admitted past S3 for the road
(`twist_drill::the_constant_twist_rows_refuse_by_name`) and built by it
(`twist_drill::the_steep_wheel_cuts_its_folded_flute_by_the_contacts_road`, slow tier: per
millimetre its 3 mm and 6 mm drills within 1e-6 of each other, the field's section area within
2e-3, each STL agreeing with the field). **A body mixing a closed sweep
with sheets** cuts the sheets' sweeps first (`brep::sweep::mixed_cut`), their cells judged by the
body's field less the closed sweeps (`MaterialField::read_less`, `sector::left_out`): with them, a
cell of the body clearance's the flute would split read both material and removed. (Cutting the
closed sweeps first instead loses them: the sheets' road rebuilds its blank from the recipe.)
**Where the whole sweep's trim does not close, the road trims it within the blank's reach**
(`closed::contacts_road`, `trim::Trim::reach`): cut from a blank, the sweep is wanted only inside a
box holding the blank, grown by 0.0937 of its diagonal so its planes stand clear of the blank's;
the candidates' pieces outside it are dropped, they are paired only near it, and the box's own
faces are kept where the sweep holds them. The judge reads membership inside the box, and the cut
is the same. The domed pin's whole trim does not close at its pole; within the reach it does
(`rings_all_round::a_turn_about_an_axis_the_tools_meets_builds_within_the_blanks_reach`, to its
closed form within 1e-9). The whole sweep is asked first: a torus screwed through a rod, its
stretches' rails crossing the box, is split there unlike its neighbours. The narrow wheel stays
S2's. **Cut from a blank under a screw, a turn or a slide, the road works first within the region the
cut can depend on** (`closed::clipped_road`): the motion keeps every point's distance from its axis,
so nothing of the tool farther from the axis than the blank reaches ever enters the blank. The
blank's reach about the axis is bounded before any surface is met (`closed::radial_reach`: a face on
a cylinder about the axis its radius, a plane square to it its edges', any other face its box's
corners); the sweep is trimmed within a cylinder about the axis 0.0937 of that reach past it
(`trim::Reach::Turned`, its box's corners outside it held by nothing in the judge,
`closed::judge_within`), and the tool is clipped to a square prism about the axis twice as far out
— the clip need only hold the reach, which the motion carries onto itself, and by planes it cuts a
swept face in that face's own curves where a cylinder cut it in traced ones, slow to read against
the sheets. Its candidates are read with every face lying wholly past the reach left out
(`contacts::candidates_beyond`: on a cylinder about the axis wider than the reach, or a plane along
the axis farther from it — what it sweeps stays past the reach — no sheet, no fan, no end meeting,
and no refusal where it is in contact all over), and the result is cut from the blank: the same cut.
Where the clipped road refuses, the whole road is taken; a build past its budget is refused as it is.
A tool within the clip already goes the whole road. **A cylinder about the axis a sheet is carried
round or along meets it in the sheet's paths** (`ssi::carried_round`): the sheet `carry_v(A(u))` of
one section carried by a screw about the cylinder's axis or a slide along it meets it exactly in the
`Iso` of each of the section's crossings of the cylinder, read certified (`query::curve_surface`) —
the trim's reach, a rod about the screw — and is traced only where the section touches it. Traced,
the reach's path round four turns was laid short of its end, and read slowly against every other
sheet. The spline bar screwed through a rod (brep-bench) builds so in 2 s where the whole road took
17, to the three kernels' volume within 5e-10
(`swept_reach::a_bar_screwed_through_a_rod_is_cut_within_the_rods_reach`; the paths,
`swept_reach::a_cylinder_about_the_screw_meets_a_carried_section_in_its_paths`). Clipped by a
cylinder, its end pose's face pieces did not close at the section's seam, beside the rod, where the
traced clip edges met the contact's rims. **A tool of revolution has its seams turned off its contact's folds** (`contacts::seated`,
#880 T1e): turned about its own axis, the same solid, every face's seam turned with it. Where its
contact folds (`contacts::piece_folds`) and a seam stands within a tenth
of a radian of a fold, the tool is turned to put the seams in the middle of the widest gap between
the folds' angles about the axis. A seam beside a fold put an edge of the tool's own through the
cusp's meetings on the tool posed at an end of the roll, every corner of the pieces there a
tangency: the twist drill's steep flute wheel, drawn in the plane where it grinds, its seams 0.056
rad from its fold, which the whole sweep's trim did not close. Seated, the flute's whole trim closes
cut from the stock (`twist_drill::the_steep_wheel_cuts_its_folded_flute_by_the_contacts_road`) and
alone, with no blank, as drawn and turned a quarter turn first within its area times the tolerance
of each other (`twist_drill::the_steep_wheels_flute_builds_alone`, 8e-6 of 0.028). The leaning rings'
seams stand a third of a radian off their folds and are left: turned, they were refused.
The admission keeps that first refusal (`dispatch::Closed::first`, `closed_class::Closed::first`),
and where the road refuses at the build the drawing is refused by it, not by the closed class's
`Curved` (the domed pin's pole, S1, refused so until the road trimmed within the blank's reach,
#880 T1c). The series' three drawings of the road, one a motion (`arched_bar.sv`, `coin.sv`,
`drum_end.sv`), are held to volumes made apart from the build (`solid_sweeps_examples`), and four
negative controls the walk refused by S1 or E1 are built and held to their definitions by a Monte
Carlo (`closed_class::kept_by_its_definition`). **A fold is read from steps past the tolerance**
(`contacts::folds`): a step of a section's meridian image within the tolerance its points hold says
no way, and where a section runs in square to the turn's velocity at its end its image barely moved
(1e-10 a step) and its points' own error turned it back and forth, the coin drawn on its rim cut
twice a hair from its end and its plane's pieces left open.

**A sheet that folds goes the contact's road too** (`closed::closed`, #880 T1): under a constant
twist the closed class's `Folded` — a ring slid leaning past `tan² β = (R − r)/r`, its inner contour
cusping seen down the push; a ball screwed round a helix tighter than its radius, its pipe folding —
is asked of the road as `Curved` is, and the trim keeps of each folded sheet what bounds the sweep.
brep-bench's `ring-pushed-in-past-its-fold` and `ball-screwed-round-a-tight-helix` build through
the front door to volumes made apart from the build — the ring line by line down the push, each
line's intervals a quartic's roots with the outline's crossings as breakpoints
(`swept_slid::torus_pushed_by_lines`), the ball circle by circle about the axis, each covered
`min(L, 2π)` (`swept_loci::swept_by_circles`, any ball, its pipe folding or not) — within ten
tolerances at 1e-5 and with STEP files that read back
(`swept_contacts::a_sheet_that_folds_is_cut_through_the_front_door`), and #805's two negative
controls, the ring slid at 60° and the ball screwed tighter than its radius, build within 1e-6
(`swept_slid::a_ring_slid_past_its_fold_is_swept_by_the_contacts_road`,
`swept_loci::a_ball_screwed_tighter_than_its_radius_is_swept_by_the_contacts_road`). The ring
stands 5e-10 off at the kernel's tolerance as at 1e-5: its reference reads each line's length
across `y` adaptively, to its share of the tolerance, where a fixed rule of 128 points a piece read
it 4.6e-7 of itself over and moved by 4e-7 when doubled — near the cusps a line's length runs
nearly square-root-like inside a piece. The balls' reference cuts each of its integrals where the
integrand's make-up changes — over `z` where the rolls reach a circle's height, the end poses stop
clamping them and whole circles start and stop; over `ρ` where a stretch of circles covered all
round is born or dies — where uncut it read the bench's ball 3.5e-6 low; and its halving is taken
only past three halvings (`swept_slid::kronrod`), the two rules having agreed on a piece both
misread by 1.65e-4. Read so, every folded case the road builds stands within its tolerance: at the
kernel's, the bench's ring 5e-10 off and its ball 4e-10, the ball screwed tighter than its radius
2.4e-10, its faces across the pipe's fold read by columns (`props`)
(`swept_contacts::the_fold_cases_hold_at_the_kernels_tolerance`,
`swept_loci::the_tight_ball_holds_at_the_kernels_tolerance`), and the ring slid at 60° within 1e-9
(`swept_slid::a_ring_slid_past_its_fold_is_swept_by_the_contacts_road`). **A stretch is cut
clear of the folds** (`contacts::stretches`, #880 T1b): not within half its reach of a fold, a
root of `F″` along the piece (`contacts::piece_folds`, #1119; a sharp edge's, whose `F″` is unbounded,
where its image in the motion's invariants turns back), nor of where the contact runs within a
tenth of a radian of the flow, beside one: that tenth is a clearance and reads no fold — with the
folds alone kept off, the ring pushed at 58° is refused, and at 60° bands of 0.08 to 0.11 build it
right, 1.5e-4 out or not at all, as the trim beside the cusp closes. Drawn to the clearest point, a cut found the cusp,
the swallowtail's tip, and the stretch ended on the fold's path, where the sheet's two rates run
together: its meeting with an end pose was traced near the cusp on either leaf, and the pieces did
not close (the ring slid at 60°, refused finer than 1e-6; pushed in at 60°, at every tolerance).
**At a node where a face's rates nearly run together** (`geom::NEAR_FOLD`) — a fold's path
through the middle of a stretch — a half's way is first read a fiftieth along it, not a
ten-thousandth (`boolean`'s `leave` and `arrive_back`; ways tied there are read again at one length):
there a point beside the node stands in the parameters at the square root of its distance in
space, and a curve leaving the cusp at an end pose read 0.26 radians for −2.3, its pieces open (the
ring at 65°, its cut held clear, at 1e-5). **A swallowtail is cut at its double point**
(`contacts::double_points`, `contacts::stretches`, #880 T1e): where a piece folds
twice, its outer leaves cross over one path, and a stretch holding both folds held both leaves of
that crossing — one sheet crossing itself, which the trim, meeting each candidate only with others,
never parts. Each double point is found exactly: seeded where two chords of the image cross with a
fold between, and settled by Newton's method on its four equations (two points of the face on the
contact, their images one) to the rounding, its two points apart; round a closed piece either way,
so a double point whose two points straddle where the piece is read from is found too. Under a screw
the image's height is read unwrapped along the piece, so only crossings within one turn are double
points: a sheet carried past a turn meets its next turn as any two sheets meet (the ball screwed round
a helix tighter than itself, whose image crosses itself at nine places modulo the rise). Two double
points whose spans nest or interleave are not cut (the ring at 70°, half a degree before its two
double points meet and vanish). The piece is cut at both of its
points, so its outer leaves are stretches of their own meeting along the path, and the tail between
(both folds and the middle leaf) is a stretch the trim reads buried. No cut is drawn onto a fold.
**Two splines of one meeting are crossed by their enclosures** (`boolean::crossings_among`,
`query::enclosed_crossings`): where `crossings_in` has no closed form for two curves given or found
for one pair of surfaces, their crossings are sought by their stretches' enclosures, each held back
a hundredth of itself from an end lying on the other (which `ends_on_one_another` lays, and where the
two may leave one another tangent); a meeting `enclosed_crossings` settles outside the stretches
asked about is not theirs, however shallow; and a crossing is kept only where it parts the two, each
standing more than eight tolerances off the other a thousand tolerances along it either way — two
fits of one touch wander about one another within the tolerance where they run together (a turned
coin's sheets on the torus its rim turns into, at the kernel's tolerance, read several crossings
there, `swept_contacts::the_turned_cases_are_cut_at_the_kernels_own_tolerance`). On the tool posed at the roll's start the rim of one
leaf crosses the other's branch over the double point, which no vertex parted, and the face's
pieces read a hole in no piece. The ring pushed in at 56°, its swallowtail 0.02 across, builds cut
and alone within ten tolerances (`swept_contacts::a_narrow_swallowtail_is_cut_at_its_double_point`,
1.5e-6 and 1.2e-6 as built), as do 58° and 60°
(`swept_contacts::swallowtails_cut_at_their_double_points_hold_past_the_fold`; 60° stood 1.6e-4 and
4.7e-4 off before). **A crossing of a surface read by inversion is placed on it**
(`boolean::on_surface`): where an edge crosses a swept sheet, a fitted net or a family's wall at a
shallow angle, the reading's root stands off the surface by what that angle makes of its own
tolerance, and is settled onto the crossing by Newton's method on `c(t) − S(u, v)` from the root and
its foot, taken where it settles to a thousandth of the tolerance within ten thousand of the root —
at 80° the torus's seam circle crossed a slid contact's sheet with its root 4e-5 off it, read
outside the sheet's face and dropped, and the branch the sheet meets the torus in crossed the seam
with no vertex: a hole in no piece. Every whole lean from 55° to 85° builds cut and alone within ten
tolerances of its volume (`swallowtails_cut_at_their_double_points_hold_past_the_fold` holds 58°,
60°, 70° and 80°); at exactly 57° the line integral reads 4.7e-4 low, the build smooth through it to
4e-8 at 1e-6 and the reference not, its second differences jumping there. **Not yet:** a swallowtail
being born, within a third of a degree of the fold (the ring at 54.75°, 54.8° and 54.9°, its tail
1e-7 to 5e-4 across), refused: its double point is found and cut, but its leaves cross there at a
vanishing angle, the two rails of the double point's path overlap most of their length, and pieces
of a thousandth of the ring stand beside them. (brep-bench's cadrs builds the ball to 282.091, 11% over the sweep's 253.4494.)

**A point's side off the nearest feature's pseudo-normal** (`member::Solid::signed_near`, #880
Q1b): a point whose nearest point of the tool's mesh lies on a vertex or an edge is read by that
feature's pseudo-normal — a vertex's, its triangles' unit normals weighted by their angles there; an
edge's, its two triangles' summed (Bærentzen & Aanæs 2005) — exact for a closed mesh turned
consistently outward, where it fell to the generalised winding number over every triangle; a point
member or not (`Swept::member`) is read so at every stretch of the roll as well (the winding over
every triangle there was nine tenths of the worm wheel's hobbing, 28 s of 31). A vertex
with an edge not bounding exactly two triangles, and such an edge, has none, and is read by the
winding. Zoning the leaning torus's sheet, where most of what is read is far from any pose of the
tool, fell from over twenty-five minutes to thirty-six seconds. Held at four thousand points about a
torus, a leaning V wheel and a box, every one farther than the mesh's sag from it, to the winding's
side, on meshes 99% of whose vertices have a pseudo-normal
(`swept_member::a_points_side_off_its_nearest_feature_is_the_windings`).

**A point's burial over the roll, and its witness** (#1121 §3, `swept::member`).
At instant `s`, `q(s) = M(s)⁻¹ x` and `φ(s)` is the tool's signed distance at `q(s)`.
`Swept::deepest` seeks the least distance and returns its instant and nearest feature in
the tool's frame. A point proved clear may give no witness. `Swept::buried` first asks
whether the least is below `−eps`. Both refine a minimum to a tenth of the tool box's
length tolerance. The cuts need only a witness below their threshold. A run that exceeds
the search budget or cannot be bounded reports an error.

Every interval between exact readings needs a lower bound, even if both rates have the
same sign. The speed bound always applies. With acceleration bounded by `A`
(`Trajectory::inverse_point_acceleration_bound`), the inverse point departs from the chord
of a stretch of width `w` by at most `A w²/8`. A supporting plane bounds the distance
to a convex tool. For a general feature, take a centre `c` along its outward normal and
measure the tool's signed distance `d(c)` there. The whole stretch satisfies
`φ ≥ d(c) − max(|q₀−c|, |q₁−c|) − A w²/8`. This supporting sphere accounts for local
curvature and stays valid across changes of nearest feature because signed distance
is 1-Lipschitz. A stretch the bounds cannot exclude is halved. The former sample count
only hints at the stack capacity.

A turn preserving every defining surface of a solid read as an intersection has constant
depth. In particular a cylinder turning around its own axis is read once. On the strip
road the contact at the sheet's own instant belongs to its carrier by construction.
An independent holding instant can still bury the point, even on the same face.
Neighbouring queries reuse the witness instant and the warm feet (`Located::nearest_warm`).
When halving a cut bracket, the next query starts with its buried end. Only a cold search
needs a mesh pre-pass.

**Helical bands** (`member::band`). Between axial caps and coaxial cylindrical or conical
walls, a radial line swept by a screw gives a plane `F = a r + b z + c θ + d` in unwrapped
cylindrical coordinates. The two flanks must enclose a positive width below one turn
over the entire section. Its four corners suffice because the width is affine.
With `a²+b² = 1`, an interior point can leave the band by moving at most `−F` in
the radial and axial plane. Bound each inequality over the roll using the acceleration
and the Hessian norms of radius and angle, at most `1/R` and `1/R²` where radius stays
above `R`. Minimise over all angle lifts by checking the two integers bracketing the
crossing of the angular inequalities. The bounds can prove clearance. Burial still
requires an exact feature and distance. Other tools use the general search.

For membership and clearance (`Swept::band_clearance`), test a ball of radius
`b` in tool units. At centre radius at least `R > b`, increase the midpoint
inequalities and decrease their interval lower bounds by
`b sqrt(1 + (c/(R−b))²)` using the orthogonal radial, axial and angular
gradients. Where the ball can touch the axis, only the section can exclude it.
A coaxial source turn subtracts its phase from the angle and its spin from the
angular rate, leaving the observer alone in the acceleration bound.

One midpoint can certify inclusion only if both flanks hold on the same
lift. A cell is clear if the section excludes it or the decreasing flank
fails at lift `j` and the increasing one fails at `j+1`. Both halves must
be clear to exclude the parent. An undecided ball stays near and an undecided
point goes to general membership. See `rust/cad-kernel/lean/Sweep.lean` for
the algebra and decision proofs and `swept_membership::band` for the tests.

The analytic gates are `burial::a_cylinder_sliding_on_itself_has_its_static_depth` and
`burial::a_box_tumbling_about_an_edge_finds_a_dip_between_equal_readings`. The slide
and concave-edge gates in `burial` cover the nearest witness. Run
`burial::the_threads_burial_queries_take_under_ten_core_seconds` alone for the 0.3 rad
budget. It sums the time across candidate faces for the depth brackets on the trims
in the raw carrier search, excluding sheet construction, continuation and curve fitting.

**A sheet's cuts, traced in the sweep's coordinates** (`swept::cuts::cuts`; docs/exact-sheets-plan.md,
N2–N3): where a candidate face's burial changes, the cut is given by its witness's equations in
the tool's frame, with `X = A(u, s₁)` the face's point and `Y(σ) = M(σ)⁻¹X` — a face swept at an
instant inside the roll (`S(a, b) = Y(σ)`, `N · Y′(σ) = 0`), a sharp edge swept (`C(t) = Y(σ)`),
a face posed at an end (`S(a, b) = Y(e)`). Search each pair of charts for roots on their sides and
for interior turns, where either partial of the first surface is perpendicular to the
second surface's normal. A BVH indexes the charts' enclosures. Test separated normal
projections and the interval scalar triple product before solving. In regular boxes
with proved enclosures, use `isolate::solve` on the three positional rows plus the
side or turn equation. A turn's Jacobian uses the second derivatives in `jets`.
Singular or measured boxes still have a local Newton search. Those boxes have no
completeness certificate. Depth changes on trims, including folds and rails, give
additional brackets. Where a wall returns across its fan, the root along
the rail can belong to the common rim. Refine the deepest competing foot on
the buried part of that rail and solve across the rail with one sheet coordinate
held. These events are found before any cell is classified.

On an affine section of a sliding ball the squared distance to each end and the
axis is quadratic. Use `isolate::roots` on each side and `isolate::solve` on the
quadratic and each partial in the interior. A tangent slide gives a `Touch` with
the section and tool images, available through `cuts::contours`. Only crossings
are returned by `cuts::cuts`. The resolution argument is retained for callers
and has no influence on component discovery.

Continue from each event along the Jacobian's null vector both ways, each step pulled back by the
least-norm Newton step. Its points are on the face exactly and on the partner to the solve; no
sheet's distance is read in space. A cut passes from witness to witness where it leaves one: a
face onto its smooth neighbour at once, across a sharp edge onto the edge's fan at their joint
root, an edge onto the next of its chain or another chain's at their vertex; and at the roll's
end onto the face posed there, or back from it where the posed face stops bounding (its point's
rate along the outward normal turning inward) — that junction the swept witness's equations held
at the end's instant, since a face's wall and the face posed at the end meet tangentially and
their joint equations have a double root there. A fan passes to a wall at the zero
of one adjacent face's normal velocity, solved with the edge equations. A deeper
witness can also take over inside a carrier. Solve both systems together on the
shared section parameters, then continue with the new foot. The actual boundary
uses the visible pieces. The wall coverage diagnostic (`strips::named`) reads the
raw pieces so it also checks walls that are later hidden. The partner is named by what carries it
(`Partner`: a smooth group's wall, a sharp chain's fan, a face posed at an end, as
`swept::smooth::Smooth` reads the tool), with the instants it holds each point at, so which of a
group's walls is read from them, not found. A sheet's trivial meeting with its own carrier (a
face posed at an end with any face of the tool posed there, since the tool's faces meet only on its
own edges; a wall or a fan with its carrier at its own instant, or with a sheet beside it at its
own instant — a wall with a fan of a chain bounding its group, two fans whose chains share a
vertex, `beside`: they meet on the rail or the corner built between them, and a cut traced there
carried a second copy of a wall's end rail on the fan beside it, leaving a family a hole in no
piece) is never landed on, never switched
onto, and ends a trace that reaches it (`End::Fold`). So is a wall's or a fan's meeting with a
face it is carried from posed at an end, near that end's instant (`carried_end`): there the sheet
lies on the posed face all along its rim, and a cut of it with that face leaves the rim only where
the face's normal is square to the sheet's rate. A trace running into that rim is landed there
exactly (`landed`: its instant held at the end and the rate held square), the junction the wall's
rail on the fan and its rim on the posed face reach by construction; traced on, it slid onto the
rim at the branches' crossing and passed the junction 1.4e-5 off, and the thread's whole turn left
the start pose's cone with two of its cuts crossing where no vertex was ("a cone's pieces do not
close"). Where the partner is a face of the group the sheet is carried from (a wall against its own
group's face posed at an end, or that posed face against a witness on its group's faces), the rate
is square to the face all along the rim, the landing is singular, and Newton slid along the rim
(the tapered worm's wall cutting its own start pose landed 0.2 mm off): there the cut is followed
on its own branch, its instant halved toward the end and each point pulled with the instant held,
then carried to the end along the line through its last two points, pulled with the instant held
at the end, and moved from there along the rim, by the secant, to where `F″`, the second rate of
its distance from the face, is nought (`landed_on_contact`, `second_rate`, #1121). A point `δ` of
the roll from its own instant stands `F″δ²/2 + F‴δ³/6` off the face posed at the end, so its cut
meets the rim where `F″ = 0`: at the end of the wall's fold, its rail's own vertex. Landed by the
line alone, the worm's stood up to 9e-5 of the rim off it, and fold and cut crossed at no vertex.
The cut is traced on the meeting itself all the way: a level a tolerance inside it runs along the
rim, or doubles back, and never reaches that vertex. At a landed end the cut is laid with the
tangent of its own points (`laid`): the equations' rates are dependent there, and their null
vector, read to rounding, is no way at all. A point a sheet is read at whose instant lies within
the tolerance past the roll's end is held at the end, not refused (`strips::on_sheet`: a cut
ending at the start pose at an instant of -5e-26 was left dangling). A junction landing on that
rim is the trivial branch's, not the cut's: the step that
passed the witness's end is taken again shorter, and only then is the cut landed on the rim. A
burial whose nearest feature is a face inside the roll names that face and its nearest sharp edge:
a point entering the tool past a sharp edge reads the face beside it as nearest, though what it
crosses is the edge's fan (the posed cone's strip beside its chain left open, its fan cuts never
seeded). Newton's steps, landing or at a junction, are halved while they do not lessen the
residual; each step of a trace is held to the hyperplane square to its way through its guess and
must advance along it, and the way is kept in the unknowns while the witness is the same — the
least step alone slid back along a meeting ill held in its own direction, and where the cut's
point turns back on the sheet (a cusp) its heading in space flipped every step, the fan of chain
0 crawling 24 thousand points to the step limit. A piece traced again from another seed is
dropped. Each candidate face's cuts are read apart, all at once. Each cut is laid as a curve
(`Cut::curve`): the C¹ cubic B-spline through its points with the meeting's own tangents there
(where the meeting gives none, two branches crossing, the parabola's through the point and its
nearest two, read again as a span is halved), each span halved where its middle, pulled onto the
meeting held square to the span in the sheet's parameters and the witness's instant (by the
parameters alone a span ending where the cut leaves a rim pulled its middles onto the rim),
stands off the cubic by more than a quarter of the tolerance and
the cubic's middle stands off the meeting by as much (`off_meeting`: its distance from the face
and from the partner, each a Gauss–Newton foot from the pulled point's parameters). A meeting
whose sheets graze — the worm's flank sliding along itself — pulls its middles up to a millionth
across the curve while each stays on both sheets to the solve; read against the pulled point alone
the thread's cuts were laid in three million points over seventy seconds, read against the meeting
in thirty-seven thousand in under one. A span's middle is guessed from its start's witness
parameters, a face's own running across its seam between the two, so the arrangement reads a given
cut with no sheet evaluated, where a trace projects every point it reads onto both family sheets,
each projection solving their contacts again (the tapered thread's cuts given as traces, its
arrangement past half an hour). A ball slid past a floor cuts it round its stadium, the sides on
the wall at the instant `x` and the half circles on the ball posed at either end, to `1e-8`, their
laid curves on it to the tolerance between their points.
(`cuts::a_ball_slid_past_a_floor_cuts_it_round_a_stadium`)

**What parts a face has an image on it, and what a cell reads near the boundary is counted last**
(`strips::images`, `laid_in`, `arranged::Read`, #1121). A wall's rim at an end is imaged on its
group's posed faces patch by patch, by its feet within the tolerance, each image ending at its
patch's edge, on it to half what the image's fit is held to (`arranged::FIT`; let run on until it
stood a tolerance off, no fit could hold it there, and the rim was left its chords, 2.9e-4 off): by
the surface's implicit a flank parted into patches reads the whole helicoid, and a rim crossing onto
the next patch was given no image there. A cut's point is given up as lying
along a meeting given already only where that meeting has an image on both of the cut's faces. A
point of a cell buried at another instant by less than the tolerance reads `Near`: the boundary
where another point of its cell reads on it and none off it, and it never makes a cell read both
ways — the sliver between a wall's fold and the cut beside it is buried ever less toward the corner
they share. A cell reading `Near` at every point is buried: the wall past its fold is off by the
sign of `F″`, however shallow, and its neighbours past the cuts, 2e-9 to 9e-8 deep, must be off
with it. A buried point's witness on a sharp edge is its foot on the turn the edge runs over
(`topo::nearest_on`): a circle's own reading, held to the edge a turn off, stood at its far end,
another edge was read nearest, and the cut of two fans was never seeded. Two
marks are one in a face's parameters by each parameter's own stretch, not the longer of the two
(`one_in_parameters`). With these the strip road closes the tapered thread turned 0.3 rad, 72
faces, 0.8 and 1 rad, 71 at a radian (and, run once, 0.5, 0.6, 1.2, 1.5 and 2 rad; 3.1 rad and the
whole turn it refuses by name), its volume on the fitted road's as that is refined.
(`swept_candidates::a_walls_rim_is_imaged_across_the_patches_it_crosses`,
`swept_folds::thread::the_strip_road_closes_a_short_roll`,
`the_strip_road_closes_where_a_cut_crosses_a_rim_beside_a_corner` and
`the_strip_road_closes_a_radian`, slow tier)

**A meeting's sampled image on a face is read as the pcurve fitted through it** (`arranged::sewn`,
`Image::Fitted`, #1121): each image given as samples on a face is fitted once (`fitted`), and the
face's lines are that curve's, a chord halved while its middle stands off the curve by more than
`SAG` tolerances. Where the image crosses a line the surface's rates jump over (`creases`: a
fan's or a wall's `u` where its chain passes from one edge to the next, `Chained`'s breaks) a sample
is put on the line and the pcurve turns there, its rate on each side that side's (`creased`): a cut
crossing a fan so was left its five samples, their chords 1.2e-2 off it, and a cell of the worm
turned from 0.3 to 1.3 rad read both ways
(`swept_folds::a_cut_crossing_a_fan_where_its_chain_turns_leaves_no_mixed_cell`, slow tier).
If a pcurve misses its tolerance after the permitted halvings, retain the original samples.
A BVH pairs the overlapping chords for crossing tests.
At a transverse crossing of meetings AB and AC, solve A(u) = B(v) = C(w).
Projection on each surface normal eliminates the two increments in that chart.
Recover them from the common displacement, then check both curves and their
shared images. Adjacent marks on each meeting are ordered by its parameter.
The sorted set of incident faces identifies a crossing across charts, with
position and local parameters distinguishing different roots on the same
features. Vertex matching uses at most 100 tolerances. The test for a trace
running along an existing curve has a separate allowance for interpolation error.

At a tangency the three normals can be dependent. If nearest approach leaves
the local branch, solve the crossing of the two images on the shared chart.
A sampled image may have the right point at the wrong arc length. Recover
both curve parameters by projection of the common point within the two
crossing spans, checking the other shared images too. On a fold construct
the pcurve from the tangent to F″ = 0, scaled to the speed of the space curve.
Both directions of the rail use that same image on the wall. End rails have
the wall and fan images supplied at construction. Preserve solved knot
endpoints including the exact roll limits.

Read as the samples joined straight, a vertex on two images interpolated at
their marks straddled a wall's rim 2.5e-4 apart in its parameters while 2.6e-7 apart in space, and
a buried band merged into the kept cell beside it. Two meetings are one point, where a crossing is
slid to a meeting or an image's end to another's curve, only where they are one in the parameters
of every face both lie on, the face the crossing was found on included (`agree`): a sheet folding
back through its own rim puts two points 0.049 apart in instant 3e-8 apart in space, and the
crossing slid to the wrong one. A cut is along a meeting already laid where it is one with it in
the parameters of its face and its partner's, the meeting's read where the face's foot of its point
from its image's puts them (an image of samples read straight between them drifts along the curve:
a fan's cut traced twice read 1.5e-5 of the roll apart, 1e-5 apart in space, and was laid twice,
its copies parting slivers no point read). A wall's own point must lie within the tolerance
of the tool at its own instant, read unsigned (`member::Solid::near`). A fan's point lies on its
chain by construction and is eligible where its outward signs differ. A cut landed at a rim keeps the solved endpoint even
when several consecutive samples lie in the same instant band. When two fans reach
a shared vertex, solve for the instant of zero normal velocity on the common
face. Continuing past the rail can lose the second image on the last span.

`strips::check_contour` runs the same arrangement as `strips::built` through cell
classification. Test the interior probes of each cell. A pair of contradictory
readings fails the contour with its face and both parameter points. There is no
second pass to add a cut after observing the cells. The solid builder subsequently
checks the incidence and orientation of the retained pieces. The analytic section
tests live in `tests/cuts.rs`. The worm checks in `tests/swept_folds.rs` run the same audit at 0.3 radians
and over a full turn.

**Sewing by identity** (#1121 §§5–6, `arranged::sew`). Each incidence
owns a vertex and each interval on a particular branch owns one edge. Each
walking face must name the same two vertices in the expected order. Check
that every ordinary edge has two opposite uses. A failed selection reports
the incident charts, the local parameters and the readings to left and
right. The exact strip arrangement can still refuse the worm here. On the
short roll one witness is the posed start edge 22 where only the flank keeps
the adjacent region. The crest and the fan both drop it.

**Automatic selection under two turns** (`swept::fitted::automatic`).
For a clipped thread or a whole torus, the usual `sweeps::closed`,
`sweep` when built, `cut_from`, `ring` and `ring_cut_from` can try
a section fit. The rack construction still takes precedence. For a periodic
thread cut eligible for a section fit, try the trimmed contact surfaces at
the blank's modelling tolerance first. On a construction refusal, try the
checked fit. A budget stop still propagates. The caller’s length tolerance
sets both the trial spacing and the maximum
sampled field residual. Recognition and sewing use the smaller working
tolerance of the input bodies. The trial needs at least four intervals
across the thread's radial range or two across the tube radius and
the hole radius. Skip a grid larger than 500,000 sites. If construction
fails on a thread, change the spacing by one cell over the longest
dimension and then allow the explicit fit’s four refinements, up to
one million grid sites in total. Each trial must sew one complete shell.

After the five samples per patch below, check all vertices, edge
midpoints and another interior point per face against a finer time
grid. The peak must fit the tolerance and the RMS a tenth of it.
Compare solid membership with the field at 512 reproducible stratified
points, skipping the tolerance band. These are sampled checks. They
cannot certify Hausdorff distance or the survival of every small detail.
A failed trial leaves the previous construction available. A caller's
work limit still stops the build. For a torus without a blank, where
the tube diameter is at least the hole radius and there is no isolated
whole-meridian touch, try the core circle's offset before arranging
contact sheets. It must pass its depth checks and the B-rep check.

**Fitted sweeps and cuts** (`sweeps::fitted` and `sweeps::fitted_cut`).
The caller gives a section spacing and a B-rep tolerance. A fitted
sweep takes the minimum of the tool field on the inverse trajectory.
A fitted cut takes the maximum of the blank field and the negative of
that minimum. This fits both the blank and the cut. Both operations
currently require one connected boundary. The usual `sweep`, `closed`
and `cut_from` keep their own accuracy requirements.

A sliding sphere minimises by projecting onto its centre segment. A
torus reads distance from its core circle. Other tools use the same
analytic inequalities or nearest-triangle query as membership. A
clipped thread under two turns uses the six inequalities below.
Collect inverse poses once for all spatial samples. Treat each piece
of a path separately, including each end. Refine local minima on the
original trajectory. Where the path cannot enclose its speed, even the
spacing of the poses relies on sampled velocities. The fit may miss
a narrow basin or round a sharp edge. The fitted surfaces are checked
against the field at five sites per patch before acceptance.

For a sphere or torus, a speed bound on the whole boundary also bounds
the rate of change of signed distance. At a station with distance D,
skip as many steps as D − k·speed·Δt stays above the current minimum.
Retain the neighbours of the next possible minimum for refinement.
Only positive distances beyond two grid edges are clipped. Use all
stations where speed is sampled or the field is a constraint violation.

See `tests/swept_fitted.rs` for the independent volume checks. The
`spiroid_face_gear` example cuts a ring over 30 turns. In a cut, the
blank field B gives the search an initial upper bound of −B because
max(B, −D) = −min(−B, D).

**Accelerating membership** (`swept::member`). A sampled spline with
no speed enclosure needs the same 4,097 poses and rates for each query.
Reuse them only on the same path and roll. A point's velocity is still
evaluated at every station. For twists with acceleration bounds, read
speed and acceleration together. A convex face with outward implicit
value F at the carried point q excludes a whole time interval of
half-width h when F − |∇F · q′| h − A h²/2 exceeds the sag. This follows
by the supporting plane inequality and the acceleration bound A.
Reversed curved faces and tori do not use that inequality.

**A fitted sweep of a clipped conical thread** (`strips::fitted_thread`).
This is a separate, explicit request for a resolution-dependent fit. The
ordinary `strips::built` keeps its exact-sheet checks. The fit takes the same
tool B-rep and relative motion. Recognise two coaxial cones (cylinders for
zero taper), two axial limits and two ruled screw flanks. In coordinates
about the source axis, each flank has angle `pitch x + slope h + phase`,
where `h = radius − taper x`. Recover these numbers from the two partials.
Undo the observer turn at each instant. The source changes only the angle.
The maximum of the six interval violations is negative in the tool. Minimise
it over time by bracketing local minima, including the ends. This search
samples the time axis and can miss an unresolved short interval.
For a long roll, a block of poses can be excluded by the axial and
radial inequalities alone. The observer arc length bounds the change
of axial height and radius. The turn of the tool about its own axis
changes neither.

Arrange the zero set on section boxes. A crossing is indexed by grid edge,
a seam by the two crossings it joins, and a corner by a connected cycle in a
box. The centre reading resolves alternating signs on a square. Fit a corner
to the tangent planes of its incident roots and fit one shared quadratic
curve per seam. The incident biquadratic B-spline charts interpolate that
curve with linear pcurves. Bound the chart Jacobian by testing all pairs of
partial control vectors against the common diagonal normal. Limit excessive
curvature on both uses together. Check one connected shell and `Brep::check`.
Sample the fitted faces against the field and refine the sections if the
residual is large or the topology is unresolved. The section spacing is
a resolution control. There is no certified Hausdorff bound, and narrow
features below that resolution can be rounded or lost.

Run `cargo run --release -p cad-kernel --example tapered_thread_turned_once_in_mesh -- worm.step`
from `rust/`. The example checks the STEP round trip before saving. The
gates in `tests/swept_folds/thread.rs` compare 0.3, 1 and 2π radians against
one million independent point queries of the defining inequalities. They
also vary axial span, pressure angle, pitch, depth, taper, offset, radius
and gear ratio, including reversed rotation. The example uses a 0.6 mm
section spacing. STEP writes the fitted surfaces directly.

**Analytical contact charts** (`sweeps::sweep_surface`, `swept::envelope`).
For a smooth source rectangle, a constant screw or two relative screws, and
a finite roll, form `F(u,v,t) = M(t) S(u,v)`. The candidate interior envelope
is the image of `g = det(F_u,F_v,F_t) = 0`. The body twist gives the same
determinant on the unposed source. Read g and its gradient on boxes by Taylor
models. Drop a box only where g excludes zero. With a regular source normal
and a partial g_k excluding zero, the remaining two coordinates determine
at most one root. The endpoint signs in coordinate k trim this graph.
Bisect where no coordinate is proved suitable. Every unprocessed box stays
in `SurfaceSweep::unresolved`, including singular contact that needs another
construction. Chart edges are shared and their points can have two readings.

Use cyclic order (i,j,k). At contact each tangent is `F_i − F_k g_i/g_k`
or its j counterpart. A time root can use the generating chart in closed
form. Other roots use their monotone bracket on the original equations.
On a rectangle with the signs proved opposite throughout, `ContactSheet::patch`
gives a native defined surface. Interval Newton contracts its dependent
coordinate for bounds. The signed area ratio `−H/(D g_k)` uses the strip
fold field below. A range excluding zero rules out a fold in the chart.
A strictly negative outward H on the whole chart implies local burial
for contacts interior to the face (`ContactSheet::locally_buried`). The
signed gap acceleration is `H/(D |N|)` along the source normal N.
The identities and their assumptions are in `rust/cad-kernel/lean/Envelope.lean`.
The gates in `swept_envelope` cover a rotating plane, multiple windings and
the one-turn worm under changed dimensions and rates.

Contact is a necessary condition in the interior. A trimmed face still needs
its source loops, its swept edges and the end poses. Global visibility and
sewing are operations on those candidates. A contact chart by itself makes
no assertion about the exterior of a solid.

**Global trimming of analytical contact charts** (`sweeps::GlobalTrim`).
Given a closed helical band or convex polyhedron, a chart from one of
its faces, and a roll containing the chart, test the point on the chart
against every pose of that same tool. The chart retains its trajectory.
The tool and motion must use the same units. Source loops remain a
separate trim. All decisions concern only roots on the specified face.

At the contact time the active outward constraint F on the inverse path
has F = F′ = 0. Bound F″ on an interval containing the contact time.
Strict positivity gives strict separation everywhere else in that
interval by Taylor's theorem. For a flank also require the upper bound
on F to be smaller than |c| times the least angular gap between turns.
This keeps the inverse point clear of every other lift. A coaxial
rotation adds only a linear term to the angle. For a polyhedron the
active plane needs only the normal component of acceleration.

Search both remaining time intervals breadth first. One strictly
containing pose gives `Buried` with its time. Only exclusion throughout
the remaining roll together with the own-time test gives `Exposed`.
A repeated contact can give `Unresolved`. So can a fold or a work
limit. Preserve these regions. The point test `at` requires no finite
normal displacement. The rectangle test `partition` applies the same
rules to a ball enclosing the chart image, retaining a common witness
for a whole buried cell. The image bound eliminates the dependent
displacement using averaged derivatives over a segment to the root,
including the residual at the segment's start. Fixing one chart
parameter isolates cut intervals. Cells include their shared sides.
They do not claim to trace a trim curve or close a shell.

The gates in `swept_envelope` and `swept_membership::band` compare
turning block walls, recurrent contact, independent rack equations on
three worms, and both sides of a remote cut on a thread flank.
See `rust/cad-kernel/lean/Trim.lean` for the conditional identities.

**A helical band as a swept solid in observer coordinates** (`sweeps::BandSweep`).
Two perpendicular turns admit a closed set representation by their circular
sections. Use the observer axis as Z, the source axis as X and their common
perpendicular as Y. Use the observer point level with the source as origin.
The band must lie in the positive X,Y quadrant after arbitrary source spin.
Its two cone radii have nonnegative slopes. The motion is a spin about the
band's own axis seen from the turning observer. The full observer window
including the quadrant must be shorter than a circle. Read the six supports
of the closed tool with `Band::of`. Decline unrecognised configurations.

At fixed observer radius ρ and height Z, take X = √(ρ² − Y²),
β = atan2(Y,X), δ = Y − d and r = √(δ² + Z²), with d the transverse
offset of the source. Axial clipping restricts Y to one interval.
The two functions r − kX are convex in Y for k ≥ 0. Split each at
its minimum and solve the cone crossings on monotone intervals. The
remaining components stay off the polar axis. On each the source
angle θ before undoing the spin has a continuous lift.

Measure the roll t in source radians and let λ be observer rate divided
by source rate. For every possible lift j, the admissible spin interval
at Y is [θ − upper + 2πj, θ − lower + 2πj] clipped to the roll. Each
flank angle is affine in radius and axial coordinate. Its time graph T
has derivative T′ in β. Split where T′ = 0 and where T′ = 1/λ,
enclosing the derivative and its rate on intervals. Both time graphs
and both projected angles β − λT are then monotone. The feasible Y
values on a piece form an interval, and the clipped strip above them
is connected. Its continuous image is a single closed angle interval.
The extrema occur at piece ends or intersections of a time graph with
a roll limit. Take the union over pieces and lifts for `section`.
No sample spacing enters the set. The extrema are numerical roots
of the analytical equations. Failed isolation returns an error.

**A complete cycle in the global trim** (`Swept::periodic_orbit`).
If 1/|λ| is integral and the observer completes a positive whole number
of revolutions, each source turn translates the observer angle by one
pitch 2π|λ|. The union of all lifts modulo this pitch is the image of
one uncut strip on each connected support. Either direction and any
initial phase cover the same set. This case allows the axial end X = 0.
The image extrema are at support ends or T′ = 1/λ on either flank.
Test the lift of the query angle nearest the interval centre. Use the
full motion search for unsupported sweeps, degenerate spans, uncertain
extrema and angles within 1e−9 radians of a boundary. Ball clearance
and final validation retain their independent motion searches.

For these complete cycles the choice of starting phase also leaves
the set of generator poses unchanged. If contact construction fails
(`Kind::Failed`), `smooth_built` retries once with the contact charts
started a quarter source turn later. This changes where the fitted
rims land relative to intersections. Keep the original roll for trim
and validation, share the original budget and propagate a budget stop.
The third seam in the whole spiroid test exercises this case.

Gate `swept_membership::band::complete_orbits_agree_with_full_roll_and_repeat_by_one_pitch`.

A regular longitude endpoint gives a surface over (ρ,Z). Its generator
is a face at a roll limit, a swept sharp edge or a smooth flank contact.
Compute its derivatives by orthogonality to its outward normal. An
orbit tangent to the solid can instead contain a whole boundary arc.
These walls project to an isolated radial support, either a corner at
an axial end or a minimum on the outer cone. At that minimum the radial
equation gives δ(X + kr) = −kdr. Parameterise the two height branches
by axial station and the corners by spun polar angle. Subtract the
images of all other transverse components to obtain `walls`. Point
location distinguishes isolated transverse support from an interior
one before combining components.

The gates in `swept_membership::band` compare the results with the
generating rack, the independently trimmed contact charts, analytic
normals and finite differences. `examples/worm_orbits.rs` integrates
the arc lengths by midpoint quadrature and optionally samples the
boundary to PLY. The procedural solid keeps its implicit trims.
A separate compiler builds explicit sewn topology.

**Compiling a family of analytical sections** (`compile_sections`).
A `RadialSolid` supplies an ordered family of disjoint, star-shaped
planar disks. The first and last disk each shrink to a single point.
The caller supplies those tips and stations resolving known events.
For an interior station a `RadialSection` gives an interior point, two
orthonormal axes and a distance to the boundary along each ray.
The axes turn continuously with the section. Their cross product
points along increasing station.

Trace each section adaptively, parameterise by length, and align
its phase by its first Fourier coefficient. Approximate each profile
by quadratic spans. Match its corners in order on adjacent profiles,
retaining each section's original parameter through a piecewise
linear map. The union of mapped knots puts three profiles into a
common basis by exact subdivision. Interpolate in the station and
compare both ways against two additional sections. At a change of
support try a chord and the unwarped parameter before bisecting.
On each rectangle the coefficients of the cross product of the two
partials must lie in an open half space. The only allowed zeros are
on the collapsed rows at the two tips.

Carry each knot across consecutive strips through their shared
section parameters. Between those transported knots the parameter
changes are affine. Subdivide the quadratics to that common basis
and join the strips at full-multiplicity knots. Limit a chart to
twelve strips to bound the control net growth, retaining a seam
earlier if the transported knots lose order. This preserves the
polynomial pieces and their creases. The resulting faces describe
charts of the boundary, and can span several generating features.

Split each chart into two faces. Each rail and each section edge
is made once, with opposite uses on its neighbours. Write the two
parameter maps explicitly for a change of speed. The result must
pass topology, curve consistency and positive volume checks. The
deflection is a sampled approximation target. The checks do not
establish a Hausdorff bound or prove global injectivity.

**One-turn tapered thread** (`BandSweep::brep`). Choose a line
parallel to the source axis inside the moving bore. Use a continuous
lift of the half-plane angle around that line as station. On a ray
in a half plane the observer orbit is known at each trial point.
Intersect the transverse supports with the allowed motion interval.
On each remaining interval the two flank inequalities are ordered.
If each holds somewhere, continuity gives a point where both hold.
Only when both endpoints fail the same flank inequality do we need
its stationary values. The derivative level is 1/ratio because the
spin on this ray is fixed by the observer angle.

Predict the next exit by continuing the previous feature in distance
and spin. Newton solves a pair of wall or pose equations, or a single
wall equation with zero normal velocity at a smooth contact. The
prediction selects a candidate leaf of the ordinary bisection tree.
Test both ends against the analytical solid. A single exit guarantees
that a bracketed leaf agrees with bisection down to the same rounded
midpoints. A failed prediction falls back to the full search. On
the concave root, a ray grazing an axial end can encounter a gap.
Keep the full search if an end is active or the ray segment at the
predicted spin leaves the axial slab. This precaution does not
establish star-shapedness.

The single lift keeps neighbouring turns separate. This adapter
requires one embedded thread with star-shaped sections and both
angular extrema at parameter-box corners. Branches, intersecting
turns and cavities need a different decomposition.

`examples/worm_step.rs` writes the spline solid with `Fit::Exact`
and checks the file before saving it. The original orbit equations
remain the source for membership. The automatic sweep selector is
unchanged. Gates are `analytical::ellipsoid_from_radial_sections`,
`swept_membership::band::ray_predictions_preserve_bisection`,
`swept_membership::band::thread_root_grazing_an_axial_end` and
`swept_membership::band::tapered_thread_step_round_trip`.

**No fold is proved, not read** (#1119 §2, `envelope::unfolded::folds`): where `F″` is above nought at
every contact of a group, its sheet is an immersion all over the stretch of the roll. Both it and
`n · v` are bounded over a box of the surface's `(u, v)` and the roll in Taylor models
(`envelope::contact_fold`), the box halved until each part holds no contact or no fold. It answers
no fold, a contact past one (its place and `F″` there), or the boxes it could not decide within its
budget, never the last as the first: a plane sliding in itself, `F″` nought all along its contact, is
undecided however many boxes it is given. A surface's whole patch is asked, not a trimmed face of it,
and no edge's fan, whose `F″` is unbounded above; no road asks it yet. Gate
`swept_envelope::a_sweep_is_proved_to_have_no_fold_or_shown_one`.

**A wall's fold is solved as a curve and is a side of its wall** (#1121 §1, `swept::fold`). A
contact wall's edge of regression is `{g = 0, F″ = 0}` over its `(u, s)`: at each point the contact
`a` on the line `t(u)` polished under the motion's own twist at `s` (not its stations' quintic), and
`F″` (`smooth::second_rate`) turned out of the tool and divided by the size of the terms it is made
of, so a fold is solved to the rounding whatever the tool's size or speed. **The folds are found
certified** (`fold::Field`, `zero_set::isolated`). In the strip's coordinates `(a, t)`, let
`D` be the Gram determinant and `(A, B)/D` the tangential velocity. On contact the velocity
is tangent, so the outward signed field `H = |n| D F″` follows directly from
`A g_a + B g_t − D g_s` with the strip's orientation. This reuses the contact's derivatives
and removes one power of `D`. The gradient follows by the chain rule through the contact
(`∂a/∂t = −g_t/g_a`). Over a cell in the wall's square `(u, z)`, `z` the scaled roll, `H` and its gradient are
enclosed in Taylor models (`util::model`, `Field::modelled`): `t` and `s` the cell's coordinates, the
contact the quadratic through the middle's root by Newton's step in floats (`g`'s series at the
middle read along the cell's map, `Tay::composed`, so a cell's side, no wider than a line, is
bounded as a cell is), its reach a third
coordinate `z` (never a radius: de Boor's rule divides a radius by each knot gap and forgets it at
every step, a coordinate cancels), and one contact per point of the cell proved by Newton's step on
`z` within `(−1, 1)`. The search isolates zeros on each rim by interval slopes (`util::isolate`).
A long edge without a bound is subdivided. A missing bound at the root tolerance fails the
search. A cell with a sign for `H` is empty. Where one partial derivative has a sign the
cell cannot contain an entire loop. It suffices to seed such cells along their edges where
`H_u` can vanish, since every interior loop has a roll extremum there. The enclosure boxes
are split according to actual roll width, independently of the finer continuation spacing.
An unresolved cell at tolerance fails the search. A wall without a series or with moving
ends across the strip uses the sampled search and reports `Folds::proved = false`.
Each point traced is polished onto `F″ = 0` by Newton's method — one on the
square's edge held to it — to `SOLVED` (1e-12 of its terms): the surface's second partials in
`F″` are each kind's own (`smooth::partials`), not differenced, and the thread's folds settle
within 8e-13. The fold is
laid as the C¹ cubic through its points posed, with the fold's own tangents carried onto the wall,
each span halved at the fold's point midway while the cubic stands off it by more than a quarter of
the tolerance. The strip road gives each fold as a meeting on its wall alone, its image the fold's
own `(u, s)`, and a **side** (`arranged::Meeting::side`): a piece of it is on its wall as a rim or a
rail is. The two cells share the wall chart. Their half-edges walk this image in opposite
directions, so the fold parts the wall without a duplicate use on the same face. A wall's
point past its fold, `F″ < 0` beyond `fold::BEYOND` (1e-9 of its terms), is off by construction:
the tool at its neighbouring instants holds it inside; within the band its burial says. Gate:
`swept_folds::a_walls_fold_is_solved_as_a_curve` — the tapered thread over 0.3 rad folds each of its
flank's four walls once, rim to rim, and every wall's search is proved whole; every fold point
solves the contact and `F″` within 1e-12 of their terms, lies on its wall, the laid curve passes through it, and the wall's map is singular there
(`W_u ∥ W_s`, read by the wall alone) within a thousandth of the angle a twentieth of its width
either side. Each interval between stations whose combined contact range reaches the strip
contributes to the wall span, including a crossing from one side to the other with both
stations outside (`strips::candidates`). Burial never removes a candidate wall.
Over 2π, `swept_folds::every_wall_a_cut_names_is_built_over_a_whole_turn` checks both
residuals on all six folds and requires a wall for each cut that names one. Every sample
on the witness group's trimmed faces must lie on a built wall of that group at its own
instant (`strips::named`). The tracer can continue beyond a face, where the group no longer
carries the witness. The full-turn candidate test also replays a point from each of the 14
historical cone-flank cuts, independently of the live tracer's segmentation.
Gate of the search's completeness:
`swept_folds::a_walls_fold_field_is_held_by_its_bound` — on every wall with a bound, cells of three
sizes along the roll's middle and along its fold are bounded, the least of them all, and `H` and its
gradient read in floats across each lie within the models.

**Candidate sheets have their boundary meetings before the first depth query** (#1121 §2,
`strips::candidate_sheets`). The two poses keep their own edges. On a fan each such edge uses
one unit of the chain's parameter, with its direction given by the chain. A shared vertex gives
one rail on the incident fans. The sides of a wall are given over its whole domain, including
the portions carried past the ends of a strip. Both sides of a fold have the same image in
the wall's chart, walked in opposite directions by the two cells.

The limit of a silhouette on a chain is a zero of either incident group's normal velocity.
`swept::silhouette` encloses the value and gradient in the edge parameter and instant using
the separate series for the edge and the motion. `zero_set::trace` searches the rectangle,
including for closed components, and a sampled or unresolved search is refused. A constant
twist reduces to one-dimensional isolation, with a planar conic solved as a sinusoid.
An edge in contact throughout has no isolated root. The fan carries the whole chain. Its
cells are eligible only where the two outward signs differ. Each root curve names a group
and meets its wall at the same instant. The wall of a plane carries the zero line of its
affine normal velocity across the tool's reach. A plane with no contact needs no wall.
If two groups share the same limit over a constant twist, both walls are candidates. Sewing
them needs a three-way meeting, so the strip road still declines that solid.
Gates in `swept_candidates` check a double root between samples, the cylinders of a rotating
block and the boundary meetings of the tapered thread in mesh. The thread over a whole turn
has two poses of 20 faces each, 25 walls, 12 fans and six folds.

**A tool leaning to a screw's axis is built (#777 M5).** Each leaning edge, and each leaning
face's contact line, screws into a patch of a ruled helicoid over the segment and the roll a
twentieth past each (`closed::Cutter::Patch`), its rim standing inside a cell; two sheets of one
screw meet in exact helices (`ssi::screwed_lines_meeting`: the line's points the screw carries onto
the other sheet, isolated by the Krawczyk operator, #814), never traced ones, whose ends leaning a few degrees off
once ordered the curves leaving a corner wrongly. The gate is a block leaning 0.35 rad, 3 out from
the axis, screwed a radian at 2 a turn, held to 1e-6 of its volume read in helical coordinates
apart from the kernel and to membership
(`swept_closed::a_block_leaning_to_a_screws_axis_closes_into_its_helical_sweep`, slow tier).

**A cone under a screw is built (#780 C2)**, about an axis along the screw's: an end mill's
chamfer, a countersink. Its normal `cos α ρ̂ − sin α z` is square to
the screw's velocity where `A cos u + B sin u = C`, whatever the height along the ruling: two
rulings turned off the plane through both axes by `asin(κ tan α / (ω |d|))`, or none (a cone about
the screw's own axis, or a climb too steep for its lean). Each leans to the axis and screws into
M5's patch (`Cutter::Patch`), which the cone at each end pose touches along that ruling; its rims'
discs screw into their ramps (`Cutter::ScrewedDisc`). Each pair meets in closed form: a rim's
sheet and the cone at an end pose where the two circles of each level meet, the cone's radius read
at the height the rim has climbed to, its branches ending at the coincidence on the roots of the
coefficients' rates there — on a cone the feet of its contact rulings, where the sheet touches it
(`ssi::screwed_circle_meeting`); a patch and a rim's sheet in the helices of the ruling's points
the screw carries onto the rim (`ssi::screwed_line_circle`); a patch and the cone where each ruling
meets it, a quadratic along the ruling, the ruling the cone holds returned whole and the cut ended
on it at its limit, the roots of the coefficients' first differences across it or, touching, their
second (`ssi::screwed_line_cone`, on the branches a screwed circle's meetings are read by). Each is held point by point on both surfaces
(`swept_closed::a_frustums_screwed_rim_and_ruling_meet_what_they_touch_in_closed_form`). The gate
is `build::cone`'s frustum, radii 1 and 0.4, 3 out from the axis, screwed a radian at 2 a roll,
held to 1e-6 of its volume read in helical coordinates by the leaning block's method, run by run
along `ψ` (`swept_closed::screwed_stadium_volume`, itself held to the frustum's own volume unscrewed
and to the drum's closed form), which a Monte Carlo of the definition read directly over the roll
holds in turn, and to membership; it builds in about seven seconds
(`swept_closed::a_frustum_screwed_beside_the_axis_closes_into_its_helical_sweep`). **Cut from a
blank whose planes pass through the axis**, a contact ruling turned only a little off such a plane
nearly lies in it, and the plane cuts its patch beside the cut's pole, a ten-thousandth of its
parameter wide on the patch: that cut is read on its patch and dropped as far only by proof
(brep.md, `SheetCut::on_patch`, `boolean`'s `far`; #880), so brep-bench's frustum screwed 280°
across a ring sector is cut on one arrangement to the bench's settled volume and area within 1e-8
(`swept_closed::a_frustum_screwed_across_a_ring_sector_mills_its_tapered_groove`), where its
groove's walls were left uncut by the sector's end and the build was judged wrong. Not built yet,
refused by name, never returned wrong (#780 C2, open): one of a patch's pieces in a plate is read
as having no inside, so no drawn example cuts a cone screwed from a blank yet; and a drafted prism
under a screw, its round ends cones and its flat sides leaning planes ("a plane's pieces do not
close").

**Which road a body takes (#699 D, decided):** where a class admits a sweep, its blank-scoped sheet
builds it (the fast path, a rule of the body's plan the drawing brings); where every class
refuses, the closed class cuts it from the blank as a node of the body's graph (#1068 G4, below: the
kernel's rules, the one arrangement first, each blank-scoped). The two agree
where both build — `punch.sv`'s drum, its class's sheet and the one arrangement, each 672 and the
same to 1e-9, the sheet the faster by about an order
(`closed_class::the_fast_path_and_the_one_arrangement_agree_where_both_build`).

**One solid graph, built by what its root needs** (#1068; `brep::recipe::plan`, `brep::graph`). A
sweep is a node of the recipe (`recipe::Node::Swept`: its tool's node, the trajectory unpaced in
millimetres, the roll, the membership bar, the tolerance), and a recipe is built from its root
(`Plan::built`), each node under a **request**: `Whole`, or `Within(R)` — the node's points in a
region `R` (a meet of boxes and solids, `plan::Region`), any solid `S` with `S ∩ R` the node's `∩ R`.
What each node is asked for is read off the graph before anything is built (`Plan::asks`, the hand-
down table): the root whole; a body's stock and what goes on it as the body is asked; what cuts or
bounds it **within the body so far** (met with the body's own region) — `A − B = A − (B ∩ R)` and
`A ∩ B = A ∩ (B ∩ R)` for `R ⊇ A`; its late terms (a round's fills and cuts) whole, and every reader
of a body with late terms asks it whole; a placement passes its request through, carried back by
its motion; a sweep's tool whole; any other node's operands whole. A node some reader asks whole is
built whole once (whole answers every request). Each request is answered by the first **rule** whose
precondition holds, in this order, or by the node's own road — a sweep's the door's (`graph::sweep`,
asked once):

* **Pieces** (at a body's step `A − S`, `S` a sweep or a chain of placements ending in one that no
  reader asks whole): a toolpath of slides and turns of a convex tool of revolution, cut from `A`
  move by move (`swept::pieces::cut`; its precondition the road's own, `None` elsewhere). Measured
  0.03 s against the plain plan's 74 s on a ball-end mill plunged, run 10 along a slot and drawn out.
* **Arrangement** (at the same step): `A` and the sweep's candidates split as one arrangement and
  its cells kept by membership (`closed::arranged_cut`; #735). Its precondition: the closed class
  reads the tool under the motion (no `Curved` or `Folded`, which it declines, recording the
  refusal; a path with a screw among its pieces is the union's, not this). Measured 0.47 s against
  1.29 s on brep-bench's `bar-end-turned-into-a-floor`.
* **Shadow** (a sweep within `R`): a slide carrying the tool from wholly before `R` to wholly past it
  is `R` less the prism over the tool's shadow (`swept::through::within`) — **not** where the tool's
  sheet folds, whose contact's image turns at cusps the shadow's pieces are not held to (a ring
  leaning 60° slid through a plate: 8.4e-3 too much). Measured 3.0 s against 33 s on
  `coil-spring-pushed-aslant-through-plate`.
* **Clip** (a sweep within `R`): a tool the closed class refuses as `Curved` or `Folded` under a
  constant twist, its sweep's contacts clipped to `R`'s reach (`closed::clipped_within`). Measured
  1.9 s against 29 s on `spheroid-wheel-screwed-through-rod`.
* **ReachTrim** (a sweep within `R`): such a tool by the contact's road over the roll's stretch
  within `R`'s reach (`closed::contacts_within`); its refusal is the node's own, the closed class's
  refusal said where the road refuses too. Measured 5.5 s against 5.9 s on
  `ring-pushed-in-past-its-fold`, 11.4 s against 17.1 s on `spline-bar-screwed-through-rod`.

A rule's answer is metered against the plan's budget (`closed::BUDGET`); one past it, or judged
wrong, refuses the node; any other refusal declines to the next. **An arrangement that read the
sweep with its blank and refused it by anything but what its tool is gives the node its refusal**
where the node's own road, asked without the blank, then refuses only as `Curved` or `Folded`
(`Plan::swept`, its `declined`): the smooth road's reason, not the tool's first curved face
(`swept_smooth::a_sweep_the_smooth_road_refused_is_refused_by_what_it_read`). **The plain plan** (`Mode::Plain`,
`SOLVENT_PLAN=plain`, `plan::in_mode`) applies no rule: every node is asked whole, a sweep built by
its door, then the Boolean. **Every rule is held to the plain plan as sets** — volume and area to
1e-9 and membership at sampled points
(`solid_graph::the_arrangement_and_the_reach_trim_are_held_to_the_plain_plan_as_sets`; the slow
tier's `the_shadow_and_the_pieces_…`, `the_clip_…` and `a_ring_past_its_fold_is_no_shadows`), and on each of brep-bench 4f4cd16's 49 sweep entries
([solid-graph.md](../solid-graph.md): every entry one set, 0 of 4000 points read apart, each
within 1.2× of `cut_from`'s time at the door's bar). A refusal is the value of the node it stopped
at (`plan::Refusal`: its id, what its writer called it, and why — the sweep's `Unbuilt` with its
witness, or the kernel's error; `solid_graph::a_refusal_names_its_node`); the plan is deterministic
(ordered maps only; `solid_graph::the_plan_is_deterministic`). `graph::cut_from` is the
graph `blank − sweep` built by its plan (`plan::cut_by_sweep`).

**The Rust frontend writes the graph** (#1068 G3, `brep::graph`): `graph::sweep` returns a handle
(`graph::Solid`) and builds nothing; `boolean::combined` takes a B-rep or a handle on either side
(`graph::Operand`), combining two B-reps at once as ever and planning the graph where a handle is
among them — so a program written as `sweep` then `combined` (brep-bench 4f4cd16's 49 entries,
unchanged) takes the plan. A B-rep enters as a leaf; a handle read twice is one node; a primitive's
handle is built as the graph is lowered (`Solid::recipe`). Gate:
`solid_graph::the_rust_frontend_writes_the_same_graph`; the board's times are solid-graph.md's.

**A drawing's sweeps are nodes of its recipe** (#1068 G4, #699 D). The lowering
(`solid::cad::recipe_static`) writes a body's cuts by sweeps into the body's own graph
(`StaticRecipe::graph`): each sweep a `Swept` node over its tool's node — its motion's trajectory
unpaced and read in millimetres, its roll, the closed class's membership bar and tolerance
(`cad::sweep_node`) — each placement a `Placed` node over it, and the body a body whose stock is
the body as its other terms make it (`cad::static_id`, no solid's id) cutting them. What a host that
builds sweeps another way reads (the native host, admission's blank, the field mesher) is that
stock's own graph numbered as the body (`StaticRecipe::recipe`) and the cuts listed as the drawing
places them (`sweeps`): read off the one walk, no second list. A sweep whose motion has no
trajectory the kernel reads leaves the graph unwritten, said (`graph`'s error), and the static
remainder read all the same. **The body is its graph built by its plan** (`brep::sweep::planned`):
each class `dispatch::sweep` admits a sweep to is a rule of that plan the drawing brings
(`plan::Rules`, `brep::sweep::rule`), its precondition the class's rows read where the sweep
reaches the blank — the **envelope** (`Rule::Envelope`, P1–P5, `planar::cut`), the **region**
(`Rule::Region`, P1, Q1–Q4, `subtraction::cut`) and the **sheet** (`Rule::Sheet`, M1–E4, T1–T3,
S1–S4: fitted only where the contacts pass through the blank, split and judged, by sector where the
drawing proves the turns). Asked at the root before anything of it is built, they answer its stock
— the blank as the drawing builds it, by its meridian where it is a solid of revolution — and every
cut they take, at once, never building the stock's node; the closed class (C1–C3) takes none, and
its sweeps go to the kernel's rules from what the others left (pieces, the arrangement, then a
sweep asked within the body: the shadow, the clip, the reach trim, or the door). A sweep whose rows
fail is no refusal yet: the next class is asked, the closed class last, and the first refusal
stands only where none takes it. Where the drawing's rules took every sweep, what they built is the
body (its sector and pattern kept); the export says each sweep's rule (`built as its graph by its
plan (`slot` by Arrangement)`). The generated gears stay on the sheet's rule: inside the blank their
sweep is one clean sheet, and whole it folds everywhere. The plan with no rule applied
(`SOLVENT_PLAN=plain`) builds a drawing's graph too — the stock from its nodes, each sweep by the
door, then the Boolean — the oracle the planned one is held to. Gates:
`solid_graph::a_drawings_sweeps_are_nodes_of_its_recipe`,
`solid_graph::a_drawings_closed_sweep_is_built_by_its_graphs_plan` (planned and plain one set),
`solid_graph::a_generated_gear_stays_on_the_sheets_rule`.

**A path of pieces** (#721 K1, `Trajectory::Pieces`) of slides and turns builds on the same one
arrangement: a sweep is its pieces' sweeps united, so every piece's candidates — read on the tool
where that piece takes it up (`Trajectory::Placed`, a constant twist after a placement: a turn
where a slide left the tool, its pose `twist(t) · at`, its speed bound its twist's, a rigid
placement moving nothing) over its stretch of the roll — split one box at once, and each cell is
read in the sweep of any piece (`swept::member`, piece by piece). Held to a toolpath: a unit cube
slid 4 then turned a quarter turn about the edge it stops beside, `5 + π/2` to 1e-9, agreeing with
membership along the whole path
(`swept_closed::a_toolpath_of_a_slide_and_a_turn_is_its_pieces_sweeps_united`;
`trajectories::a_twist_after_a_placement_is_the_placement_then_the_twist` holds `Placed`'s pose,
rate and speed bound by differences). No drawing lowers to pieces yet (a toolpath written as one
is the language's `path`), so the closed class's admission reads one constant twist.

**Radial finishing with a ball-end mill** (`swept::radial`, before the individual moves in
`pieces::cut`). When the ball centres follow equally spaced meridians of one sphere, full
parallels from their ends towards a pole and a plunge at the pole, the first ball on a ray
is the one whose centre makes the least angle with it. The tool, placements and entire roll
must establish those paths. The blank must have a circular base through the centre and its
other faces must lie outside the scallops, within reach of the shanks and clear of the retracted
tool. Otherwise the ordinary piecewise cut applies.

The starting balls meet in circles and each touches its meridian torus along a circle.
The meridians meet in bisecting planes. At longitude offset `a` from a meridian, its meeting
with the first parallel at latitude `B` is at latitude `l` where
`sin(B-l) = cos(l) |sin(a)|`. Both sides of this meeting and the edges between meridians
are fitted on the analytic surfaces. Adjacent parallels and the last parallel and pole meet
in circles. The finished solid is judged against membership along the original path, as for
individual moves. A turn preserves both height along its axis and distance to its origin,
so the membership search can exclude distant pieces by those bounds. The tool's meridian
projected along the turn axis also excludes turns clear of the blank, even where the corners
of its tilted box reach the blank. Gates in `swept_closed` are
`radial_ball_passes_leave_their_scallops` and `a_tilted_mill_turning_above_the_plate_clears_it`.

**A leaning tool turned about a line its axis meets is its section turned (#931,
`pieces::leans`)**: a five-axis tilt, or a leaning mill turned about an upright line. In the plane
of the two lines, on the side the axis leans to, a point of the tool turned there keeps its distance
from where they meet and its height along the line, so it stands no lower along the tool's axis and
no farther from it: a tool that only widens up to its flat top (every end mill and drill) holds it
still, until it passes the top. So within the top's distance of the meeting the sweep is the section
in that plane turned between the tool's halves at the two ends, or, a whole turn, the part of the
section on the leaning side turned alone (`pieces::beside`); and it joins a chain as an arc does.
Taken only where every point of the blank stands within that distance (by its mesh and the mesh's
sag), and, short of a whole turn, where the tool stands off the line with its two ends apart
(`pieces::apart_through`): past the top its rim sweeps a band no section carries, and the turn keeps
its refusal, `Curved`. Held to Pappus's volume for a flat mill, to a partial turn being its share of
the whole and the mill itself, and to membership
(`swept_closed::a_leaning_mill_turned_about_a_line_its_axis_meets_takes_its_section_turned`,
`a_mill_tilted_through_a_block_agrees_with_its_sweep`,
`a_leaning_mill_whose_top_turns_inside_the_blank_is_refused`).

**A tool of revolution's path of pieces cut from a blank is cut piece by piece**
(`swept::pieces`): the tool read as a convex solid of revolution (`patches::Revolved`, its cone's
apex a point of its meridian), each piece reaching the blank's box swept alone — slid along its
axis, its meridian drawn out where it reaches farthest and turned once; slid square to it, its half
behind, its axial section carried and its half ahead, sewn; turned about a line along its axis that
misses it, the section turned about that line between its halves (a whole turn the ring alone); a
ball-end mill at a slant as a run (below); any other piece by the closed class alone —
and cut in the path's order, then judged. **Its junctions are laid by construction where they are
smooth** (#931): the next move's sides touch what the last left round the section they share, a
touch the Boolean reads within the tolerance of three surfaces at once. So moves square to the axis,
each starting where the last ends with the axis moving on the same way, are **one chain**, their
sides sewn along their shared sections between the tool's half behind at the start and its half
ahead at the end — a chain closing on itself its sides alone, a ring; a slide along the axis into a
chain's start (a plunge) or out of its end (a lift), or into or out of a whole turn, is the column
its flat top sweeps alone (`lift`), the chain or the ring holding the tool there, its start then
taken with its half behind; and slides along one axis line one after another (a drill's pecks) are
one slide over every place they stand; and a ball-end mill's slides at a slant, one after another
in one plane holding its axis, are a run, its corners laid by construction. Elsewhere each piece after the first is shut where it starts
by its section, the piece before holding the tool there; and a chain ending where a sweep cut before
it holds the whole tool (a closed path come back to where it began) is shut there by its section
too. A section's arcs are drawn with their circle's seam opposite the arc's middle, so no
cylinder or torus a section's arc is carried or turned into has its seam along an edge; and
`build::prism` reads an arc facing against the profile's normal as the same arc facing it
(`Seg::facing`) — it wrote a mirrored arc's cylinder's parameters along the normal, and a
bull-nose's corner mirrored across the axis stood 80 off an edge it bounds. A ball's quarter in a half (its meridian's
arc from the axis to the equator) is the ball's part on that side of the section and of the equator,
its poles off both planes (`raster::lune`): turned about the axis, its pole stands on the section,
and at a corner the next move's side touches the half along a great circle through that pole — a
meeting through a pole, which the Booleans do not split ("a sphere has a hole in no piece"). A piece
the road cannot sweep or cut leaves
the whole path to the arrangement. Held to a flat end mill plunged, run round a square and lifted,
`2 (76 + π)` to 1e-9 (`swept_closed::a_flat_end_mill_run_round_a_square_takes_its_band`), a
bull-nose run round a triangle and back to its band at every height
(`swept_closed::a_bull_nose_mill_run_round_a_triangle_and_back_takes_its_band`), a ball-end mill
round a slot narrower than itself and back to the slot and its band
(`swept_closed::a_ball_end_mill_run_round_a_slot_narrower_than_itself_takes_the_slot_and_its_band`), a
bull-nose run along two smooth arcs to Pappus's volume
(`swept_closed::a_bull_nose_mill_run_along_two_smooth_arcs_takes_its_section_turned`), and a drill's
pecks to one hole (`swept_closed::a_drill_pecking_a_hole_takes_one_hole`); brep-bench's
`cnc/flat-end-mill-profile`, `cnc/bull-nose-profile` and `cnc/pocket-with-an-island` to their closed
forms within 2e-15, each in about two seconds. **A run of slides square to the axis turning at
sharp corners is one sweep too where it is laid** (`mitred`): each slide's two halves carried along
it, each cut square at the section where it starts and ends — or, on the side a corner turns
toward, slanted at the plane through the axis bisecting the corner, where the halves before and
after meet in one curve (a line on a plane, an ellipse on a cylinder) — and at each corner the
tool's wedge on the side it turns from, turned through the corner about the axis. A slide goes on
with the run before it only while each slide is longer than the mitres either side take back on
the side each turns toward (the tool's reach times the tangent of half the turn, past a thousandth
of the reach spare), and the run turns through a right angle at most: it then runs on along one
way, and no two of its slides but those that join come within reach of one another (a polygon's
inward offset whose every side keeps a length is simple). A curve a CAM program writes as a fine
polyline is a sweep a quarter turn, not one a side (a 36-gon's 27 sides: five sweeps; 135 sides of
a 180-gon in 1.4 s, not 15,
`swept_closed::a_bull_nose_mill_run_along_a_polygons_sides_takes_its_band_with_its_corners_mitred`).
Still met in the Boolean: a corner no run takes (a zigzag's turn back, its stepover shorter than
the mitres), or between two runs at a slant (a raster's passes are off the blank between) — whose
sweeps touch round the section at the corner, read there within the tolerance; a slide turning
back along the last within a tenth of a degree is refused there. Refused: a turn about a
line the axis meets where the blank reaches past the mill's top (the top rim's sphere, which no
section carries; the closed class refuses it as `Curved`).

**A ball-end mill's run at a slant** (`swept::raster`, the pieces' road's sweep of slides at a slant
one after another; brep-bench's `cnc/ball-end-surface-raster`, 944 moves whose one arrangement ran
past its membership budget after nine minutes). The mill is read off its
B-rep (`raster::Mill::read`: a half ball, a cylinder of its radius about the axis through its
centre, a flat top square to it, and the volume theirs to 1e-9). Its moves fall into runs, each a
polyline of the ball's centre in one plane holding the axis, every step forward along one way across
it (a step along the axis a run alone). A run's sweep is built from its surfaces: under the centre's
path each step's half cylinder, at a corner turning up (a valley) the ball's lune between the two
steps' great circles, at one turning down (a hill) the two half cylinders' meeting in the plane
bisecting the turn — two cylinders of one radius whose axes meet are each other's mirror there, so
each cuts the same ellipse — a corner turning by less than a tolerance's lune (`r δ²/8` under the
tolerance) a hill's, and steps along one line one step; at its ends the ball's quarters; above it the
two walls the shank's sides sweep, the shank's halves at its ends and the stadium its section sweeps
in the plane the sweep is cut off at, a hundredth of the blank's size beyond the blank and every
ball centre of a run reaching it along the axis — which takes nothing from the blank, every pose's
top standing past it (a run ends where it would turn at a hill so sharply that its half cylinders'
ends would cross, `raster::laid`; a pose whose top does not stand past it leaves the path to the
arrangement). So a corner is laid by
construction, never found by a Boolean where two moves' balls coincide and the next step's cylinder
touches the ball along a great circle (which ordered the faces round that edge wrongly and joined two
cells). A sphere's poles stand off every plane a run's piece is cut at. The runs are cut with the path's other pieces, in its
order. Held to the prism a run along a line takes, `2000 − 20 (2π + 8)`
to 1e-9 (`swept_closed::a_ball_end_mill_run_along_a_line_takes_its_sections_prism`), and to what the
lower envelope of a run over two valleys and a hill leaves, integrated slice by slice apart from the
build, to 1e-6
(`swept_closed::a_ball_end_mill_run_over_valleys_and_a_hill_takes_what_its_lower_envelope_leaves`).
The raster's 41 passes cut in about 7 s, judged, and agree with cadrs's solid to 1e-10. Membership
along a path of pieces reads only the pieces near the point: a slide's by the tool's box carried to its
two ends (`member::Swept`), so the judge reads a raster's 512 points against a few moves each, not
all 944.
A curved tool past these (`Unbuilt::Curved`: under a screw a round face about an axis leaning to it, a torus, or a sharp
circle leaning to it (#780 L2); under a turn a ball across its axis, a torus leaning to it or a free-form face; under a slide a
torus's face leaning to it that is no whole ring, or a free-form face; an edge no line or circle) are refused by
what they are, read before any build
(`closed::reads`); under a turn a cylinder or a cone about a leaning axis whose contact is no curve
over the face, or whose meridian folds back along the axis, at the build's first step. A sharp
circle through the axis, or whose normal lies in the plane through the axis and its centre (a pin
along a radius), turns into no ring (`Rim::simple`, #780 L2): refused as it is read (`Curved`), so
the sweep is admitted to the closed class only for the contact's road, where the class asked first
refused it by a row the road answers, and where the road refuses it too that first refusal stands
(#880 Q1b; the domed pin, refused so until #880 T1c, is built within the blank's reach,
`rings_all_round::a_turn_about_an_axis_the_tools_meets_builds_within_the_blanks_reach`).

**A round face about an axis leaning to a turn's (#780 C3, `brep::turned`).** On the ring at slant
`v` of a cylinder or a cone about the axis `a` through `o`, its normal `cos α ρ̂ − sin α a` is
square to the turn's velocity where `ρ̂ · W = C`, `W = cos α (Z × q) − R sin α (a × Z)` in the ring's
plane and `C = sin α a · (Z × q)`, `q = m(v) − c`: `A cos u + B sin u = C`, two roots, written without
an angle as `ρ̂ = (C W ± √(|W|² − C²) a × W)/|W|²`. Each sign is a curve along the face, and turned it
sweeps the surface of revolution of its meridian — where its points go in `(ρ, z)` — held as that
closed form in `v` with its derivatives, not fitted (`turned::Turned`, a `Curve::Defined`; its jets one
formula read in floats and in outward-rounded intervals, `turned::Num`). Its candidate (`Cutter::Turned`)
is that meridian a twentieth past the face's span each way, closed down the axis at both ends and
turned once (`ProfileEdge::Exact`, `build::revolve`); refused (`Curved`) unless the contact is a
curve all along — its discriminant held above nought and it off the axis, proved over the span by the
intervals (`Turned::defined`) — and its height climbs one way (`Turned::climbs`). The face at each end
pose (its own surface a fortieth past its span) touches that surface along its contact turned there,
`Turned::posed` (the contact itself, in the turn's frame turned by the pose), in closed form (`ssi`'s `own_contact`, held only where the face stands on one side of
the surface over its heights; traced, the touch came apart in two). A line meets the surface
certified (`query::line_turned`: `G = a N² + b D N + c D² − D² ρ(v)²` isolated with `G'` and `G''`
bounded by the interval jets — any meridian with bounded derivatives, not only a conic); two coaxial
such surfaces, or one and a plane, a cylinder, a cone or a torus about the axis, meet in circles where
their meridians cross (`ssi`'s `Meridian::Curve` reads a turned contact's meridian as a spline's). An
axis in one plane with the turn's touches along its two generators there, turned into hyperboloids,
and one crossing the turn's axis within the face is refused. A rim lying in a plane square to the
axis — an ellipse a level plane cuts from a leaning drum, or from a cone (a plane cutting every
generator of a cone meets it in an exact ellipse, `ssi`'s `plane_cone_ellipse`, nothing where that
is the other nappe) — turns within its plane; a coplanar circle and ellipse cross where the ellipse
meets the circle's cylinder, certified, so a touch on that plane is one vertex
(`query::curve_curve`). An edge where a round face runs on smoothly — a line into a plane (a rounded
key's flat into its end), a circle into a ball, however it leans — bounds nothing, and nor does a
concave edge (a stem entering a ball): neither is a candidate. **A whole turn takes no face at its end
poses**: its sweep is the tool's solid of revolution, bounded by its contacts, edges and rims turned
alone, which those faces only touch (a leaning stem at an end pose, touching its contact's surface,
crossed there by its ball's torus, was a triple touch). Gates (`tests/swept_turned.rs`), each against
a volume worked apart from the build and against membership and a Monte Carlo of the definition read
by turning points back over the roll: a drum and a frustum leaning 25° from the turn's axis and 1.2
beside the plane through it, cut by level planes, turned whole — `∫ π (ρ_max² − ρ_min²) dz` over
their slices' radial spans — and 100°, their own volume and `Θ/2π` of that (each slice is convex and
clear of the axis, so every circle about the axis meets it in one arc and the slice sweeps `∫ ρ (w + Θ)
dρ`), each to 1e-9
(`swept_turned::a_leaning_drum_turned_closes_into_its_sweep`, `…::a_leaning_frustum_turned_closes_into_its_sweep`);
a rounded key so (`…::a_rounded_key_leaning_to_the_axis_turned_whole_closes_into_its_solid_of_revolution`,
its part turn slow tier); a ball off the axis tilted on a thinner stem, turned whole, its slices'
spans two apart near the ball's top (`…::a_ball_tilted_on_a_stem_turned_whole_closes_into_its_solid_of_revolution`, to
1e-11) — turned 100° it is refused by name (`Unsettled`: a cell at its concave seam the mesh's sag
cannot settle), never built wrong. Not yet: a drawn example agreeing with the field, a torus about a
leaning axis under a turn (a sharp circle leaning to it: #780 L2, below).  The result is the selection's boundary with the candidates that bound nothing healed out of
its faces (`boolean::selection`): each face as whole as the candidate's it lies on.

**A whole turn of any tool is built by its shadow (#880 Q1, `brep::swept::shadow`).** Over a whole
turn the sweep holds each circle about the axis whole or not at all, so it is the solid of
revolution of the tool's shadow in a half-plane through the axis. `swept::closed::closed` asks this
road first whenever the roll covers a whole turn (no blank: #880 P1), and its arrangement only where
it is refused. The candidates are exact curves of the half-plane — each face's contact under the turn
(a plane's line, a hyperbola's arc; a cylinder's or a cone's along, beside or leaning to the axis,
`turned::Contact`; a ball's great circle through the axis, mirrored where it reaches across), a face
kept in itself its own meridian, each sharp edge's image (a line's hyperbola, a circle's
`turned::Rim`, a level curve's stretch of height), and the axis — each face's contact read over the
face alone, its ends held onto the edges it crosses by Gauss–Newton. They are split where they cross
and where one's end stands on another (a contact meets the edge it ends on tangentially there, given
by construction), each piece kept where membership a hair to each side differs (the hair under a
third of the way to the nearest other candidate; the tool meshed finer where the sag leaves a reading
unsettled), the kept pieces linked with the shadow on their left, each region revolved with those
curves as its meridians, and the solid judged by membership before it is returned (`closed::judge`).
What has no closed form is the image of a curve in space (`Meridian::Image`): an edge's own, or a
contact's found on its face and fitted closer than two candidates' ends are told apart; it is
revolved as a spline within the tolerance. So no face or edge is refused for what it
is, and a build is refused where it is judged wrong or past its budget. Two candidates that run along
one another (the halves of a rim that is its own mirror in a plane through the axis) are one. A convex polyhedral
tool keeps its closed form, asked first (its slices' radial spans, no mesh, about fifty times
faster). Every other whole turn the arrangement built builds so, to the same gates (the drum, the
frustum, the rounded key and the ball on its stem to 1e-9 or finer), and brep-bench's `swept/v-wheel-turned-once-round-rod`, which the arrangement
refused (a turned curve meeting a revolution "was not proved"), builds in a tenth of a second: gate
`swept_shadow::a_leaning_v_wheel_turned_whole_is_its_shadow_revolved` — the wheel's sweep to the
volume of its shadow worked apart from the build (each height's radii whose circle meets the wheel's
analytic margin, by adaptive Simpson) to 1e-6, to membership, to a closed STEP file, and the rod cut by
it to the same integral within the rod's radius.

**A ring slid at a lean to its axis (#805, #780 L1's X2 under a constant twist, `brep::slid`).** A
constant twist keeps each tool point in contact for the whole roll or never, so what X2 leaves under
one is a ring's two roots meeting on a face. On a torus slid along `D`, its normal `cos v ρ̂ + sin v z`
is square to `D` where `cos v g(u) + sin v D_z = 0`, `g = D_x cos u + D_y sin u`: in the height chart
two roots on each latitude that meet at the silhouette's top and bottom, the branch locus
`A² + B² = C²` lying on the face; in the angle chart two smooth closed curves, `n = ±(D_z ρ̂ − g z)/
√(D_z² + g²)`, the outer and the inner half of the tube. So the patch is read across the locus, not
cut: each curve rational in `s = tan(u/2)` but for that root, in two halves `s ∈ [−1, 1]`, its jets
one formula read in floats and in outward intervals (`turned::Num`; `slid::Slid`, a `Curve::Defined` —
the contact itself, or its apparent contour along `D` — its point, box, inverse and speed read off
its jets as a turned contact's are, `turned::Exact`). Each contact swept along `D` is the cylinder
over its contour (`Surface::Extrusion` of the contour, `ProfileEdge::Exact`), its candidate the
contour's region extruded from short of the ring at the start pose to past it at the end
(`Cutter::Contour`). The inner contour **folds** — cusps where the contact runs along `D`, an
asymptotic direction of the tube's saddle — from `tan² β = (R − r)/r` (`β` the lean, first at
`u = ±π/2`): the fold locus, refused by name (`Unbuilt::Folded` at a point of the inner contact,
read before any build, `closed::reads`, by the contour's tangent held off nought in intervals,
`Slid::folded`). Short of it every line along `D` through a contact point meets the ring there alone
— the quartic's other two roots `t² + a t + b`, discriminant `8 (2R² |D_xy|² − |p|² − R² + r²)`, held
below nought (`Slid::meets_again`) — so the ring at each end pose touches each cylinder along its
contact there and nowhere else, in closed form (`ssi`'s `slid_meeting`, `Slid::at`); a plane
square to `D` meets it in the contour carried onto it, one along `D` in lines through the
contour's crossings (`Exact::crossings`, isolated with the jets' interval bounds), one leaning to `D` in the contour
sheared along `D` onto it (`affine::MappedCurve`); the two contours' cylinders stand apart; and a
line meets it certified where it meets the contour in the plane square to `D` (`query::line_slid`).
A whole ring's face is admitted at a lean, and since #810 a band of one bounded by smooth seams
(below). Gates
(`tests/swept_slid.rs`), against a volume worked apart along lines parallel to the slide — every
such line meets the ring once or not at all short of the fold
(`a_line_along_the_slide_meets_the_leaning_ring_at_most_once`), so each line's chord lengthened by
`|D|` sums to `V + |D| A`, `A` the annulus between the contours, `½ ∮ (x y′ − y x′) du` of the
contact read here in angles (exact to rounding) — and against membership and a Monte Carlo of the
definition (each point's line back along the slide read against the ring): a ring of middle radius
3 and tube 1 leaning 35°, slid 6 and 2 (its end poses apart and overlapping), and at 20° slid aslant
its lean, each to 1e-9 (`a_ring_slid_at_a_lean_closes_into_its_sweep`,
`…_by_less_than_its_reach_closes_into_its_sweep`, `a_ring_slid_aslant_its_lean_closes_into_its_sweep`);
pushed into a block until wholly in it, drawn (`solid_sweeps/leaning_ring.sv`), the block less the
centre's depth times `A` and half the ring, `π² R r²` (the ring's symmetry about its centre,
`swept_slid::plunged_away`), to 1e-9 with its STL agreeing with the field
(`solid_sweeps_examples::the_ring_plunged_at_a_lean_bores_round_its_core`). The curve is held to the
contact read apart in angles, its jets to its points' differences and its contour to the contact
less its part along `D` (`the_slid_contact_is_where_the_ring_grazes_the_slide`), and the fold to
`tan² β = (R − r)/r` for three proportions, the contour's speed nought at its cusp
(`the_inner_contour_folds_where_the_slide_runs_along_an_asymptote`). Negative control: at 60°, past
the fold, refused as `Folded` by the build and the admission alike
(`a_ring_slid_past_its_fold_is_refused_by_name`); a ball's pipe that would fold is refused by the same
name (`swept_loci::a_ball_screwed_tighter_than_its_radius_is_refused_by_name`). Profiled
(`SOLVENT_SWEEP_PROFILE`): before, the ring slid 6 was refused as `Curved` in 47 µs; now it builds in
2.9 s (slid 2, 1.8 s), every meeting of a contour's cylinder in closed form (four with the other
contour, eight with a plane, eight with the posed ring) and every line read against it certified;
the ring's seam circles and the contacts' own curves are read against it by the general reading (#814), and
the ring at its two poses meets the planes and the other pose by the trace. Not yet: the fold, cut
where it lies.

**Touches given by construction, and a bull-nose slid at a lean (#810, #780 R5's first gate).** A
sweep knows where its candidates touch before any meeting is sought, and hands those touches to the
arrangement as given edges (`topo::Given`, `arrangement_given`; `meeting::Shared::give`): curves
that are two candidates' surfaces' whole meeting, laid as an edge of both with no search for that
pair, each counted in the profile beside the meetings found in closed form and traced
(`… / given`). Each touch names its two candidates, and is given between the faces of their solids
that hold its curves, where both are carried (`closed`'s `Touch`). The closed class gives:
- **a band's contact where it crosses a smooth seam** — the path along the slide of the point
  where a torus face's contact runs on into its neighbour's, on which the sheet over the contact's
  contour and the plane the neighbour's ruling sweeps touch;
- **the torus at each end pose against its contact's cylinder or sheet** (#805's slid touch, `Slid::at`);
- **a leaning round face at each end pose of a turn against its contact turned** (C3, the curve
  `ssi`'s `own_contact` writes, given where it certifies the face on one side of the surface);
- **a face holding a sharp circle at each end pose against the ring the circle turns into** (L2,
  `plane_holding_rim`, `side_holding_rim`);
- **the neighbour across a band's seam at each end pose against the band's sheet, at the seam
  points alone** (#942 F3, `slide`'s `touched_at_seams`; `Touch`'s points, `Given::touches`).
  - The neighbour's face posed is the tool's boundary there and the sheet is the sweep's, so the
    two meet only where the face's contact lies on the sheet: where the band's contact crosses the
    seam into it. So does every face of the solid the face's candidate bounds, which lies within
    the tool posed.
  - Each such face is given those points against the sheet, and nothing else.
  - The circle where the neighbour meets the band touches the sheet there: a double root, which no
    search proves by a change of sign. It is read off the given points as a touch, with no search
    (`boolean`'s `on_known`).
  - Gate: brep-bench's bull-nose pushed in at a lean, its mill turned from a meridian that puts
    the touches mid-span on its side's rim. It was refused ("a circle … meets a extrusion was not
    proved"), and is now cut from the block to `swept_slid::Mill::plunged_away`'s closed form to
    1e-9 (`swept_slid::a_bull_nose_whose_rim_touches_its_contacts_sheet_mid_span_is_cut_from_the_block`).

Each pair-by-pair recognition in `ssi::intersect` can be bypassed (`ssi::bypassing`, a row of
its table each, the touches given among them `Recognised::{OwnContact, SlidTouch, RimHeld}`, carried to `util::par`'s workers by `util::bypass`), and each gate
rebuilt through its given touches alone holds to the same closed form
(`swept_slid::the_slid_touches_build_through_their_given_touches`,
`swept_turned::a_leaning_drum_turned_builds_through_its_given_touches`, and in the slow tier
`…::a_flat_ended_drum_turned_builds_through_its_given_touches`); with nothing given and the
recognition bypassed each is refused ("a hole in no piece"). A failed build's dump carries its given
meetings, and its replay meets them (`swept::dump::dump`).

Under a slide at a lean a **band** of a torus's tube is admitted (`closed`'s `Band`): a face that is
no whole ring, bounded by two latitudes of the tube's outer half (`v ∈ [−π/2, π/2]`), each a smooth
seam into its neighbour, curving out (a bull-nose's round, a rounded drum's corners). Its contact is
the outer contact's part on the band, `tan v_lo ≤ −(D_x cos u + D_y sin u)/D_z ≤ tan v_hi`:
nowhere, the whole contact (the ring's cylinder, `Cutter::Contour`, outer side only), or one arc
about the least or greatest `w`, crossing one seam at its two ends, where the contact runs on into
the neighbour's — a cylinder's or a cone's ruling whose normal is square to the slide, swept into
its tangent plane. That arc swept is the **sheet over its contour** (`Cutter::Sheet`), cut at the
seams exactly and run along the slide past the domain both ways: its only rims within the domain
are the seam points' paths, which lie on those planes, given as the sheet's touch with each (a
sheet run past the seams, as a patch's rims are, left a strip inside the sweep whose meetings with
the side's cylinders at the end poses stopped partway across them, and the judge refused the build,
never returned, at four of the six ways it was slid). A solid of revolution among the candidates is turned about its own axis
so its seam stands in the widest gap between the angles where the touches pass (`seam_away`): a
slide across the tool's own seam meridian laid a touch along the cylinder's, the torus's and the
top rim's seams at once. Refused by name (`Unbuilt::Curved`, at a point of the rim): a band meeting
a neighbour in a sharp rim (its fan not entered here; the contact's road builds it, #880 Q1b S2), a contact crossing both seams (two arcs), and a
crossed seam's neighbour no cylinder or cone. Membership reads the stretches of the roll best
first, the deepest bound first (`member::Swept::member`): taken depth first, a point on the tool's top
at the middle pose spent its reads halving the stretch before it, where it stood within the mesh's
sag, and never read the one after, where it lay deep inside — the deepest points of the cell between
the mill's top at its two end poses, slid 1.5 up a leaning way (`membership_reads_the_deepest_pose_first`).
**Once a pose has left the point within the sag, a stretch that cannot put it inside by more is
read no further** (`member::Swept::member`): the mesh's signed distance (its side read at any depth)
at the stretch's middle, less the reach, bounds every pose over it, so a stretch where that is not
below the sag's depth can only leave the point unsettled again, which it already is — the same
answer, reached without halving the poses within the sag down to `FINEST` until `MOST_READS`. A
candidate's sites a hair off the boundary (`closed::carries`) stand within the sag over a stretch of
poses: each of the bull-nose's ten candidates swung partway into the ring sector spent 131 074 reads
on its first site, half its build.

Gates (`tests/swept_slid.rs`), against `V + |D| A` — the mill convex, so every line along the slide
meets it once — `A` its shadow along the slide read apart from the kernel as `½ ∮ (x y′ − y x′)`
over its outline (the bottom round's contact arc, the side's two rulings, the top rim's or the top
round's arc; Gauss–Legendre, exact to rounding, `swept_slid::Mill::shadow`), and against membership
and a Monte Carlo of the definition: a bull-nose of radius 2, its corner 0.5 and 3 tall, slid 5 down
a way leaning 29° (`a_bull_nose_slid_at_a_lean_closes_into_its_sweep`), 1.5 up aslant the other way
(`…_slid_up_aslant_by_less_than_its_reach_…`), across its seam meridian
(`…_slid_across_its_seam_meridian_…`), and a drum rounded at both corners, two sheets and four
touches (`a_drum_rounded_at_both_corners_slid_at_a_lean_closes_into_its_sweep`), each to 1e-9. Cut
from a block, the bull-nose leaning 30° pushed 8 straight down until wholly in it
(`a_bull_nose_pushed_at_a_lean_into_a_block_stops_inside_it`, and drawn,
`solid_sweeps/leaning_bullnose.sv`, its STL agreeing with the field,
`solid_sweeps_examples::the_bull_nose_plunged_at_a_lean_stops_inside_the_block`): every line down the
push meets the mill once, so the block loses `−∫ z_low dA` over its shadow, by the divergence theorem
`V − ∫ z n_z dS` over the faces turned up (`Mill::plunged_away`), to 1e-9. A round spanning only
the eighth of the tube above `v = −π/4`, so the flat end meets it in a sharp rim, is refused as
`Curved` at that rim by the admission, and built by the contact's road through its fan (#880 Q1b
S2), to the meridian's reading (`a_round_meeting_a_sharp_rim_at_a_lean_builds_through_its_fan`). Profiled (`SOLVENT_SWEEP_PROFILE`):
before, the bull-nose slid 5 at a lean was refused as `Curved` at its round in 53 µs; now it builds
in 3.4 s, its meetings 107 in closed form, 10 traced (the side's cylinders at the end poses against
the sheet, where they touch at the seam points; the end poses' tori against the planes and the top
rim's sheared cylinder) and 4 given (the sheet against each end pose's torus and against each seam's
plane); pushed into the block, 2.1 s, 139 / 6 / 3.

**A body built of sweeps cuts as any solid does (#818):** a cut operand that is a body built of
sweeps, or a chain of placements ending in one (`cad::swept_body`) — a gear rack-cut, cut from a
ring's blank so that the ring's teeth are the gear's spaces — is swept material
(`cad::swept_operands`), not a swept cut: built by its own road and subtracted by the kernel's
Boolean (`export::compose`), in the export and the page's stepped build alike.  Only a sweep, or
a chain of placements ending in one, is a swept cut a class reads.  A sweep cut directly from a
body so composed is still refused by name (`no_swept_cut`): the body it is cut from is named
apart.
Gates: `object_builder::a_body_cut_by_a_gear_whose_space_is_a_sweep_keeps_the_space`, the housing
and the same sweep cut from the ring they overlap summing to the housing's annulus to 1e-9;
`solid_sweeps_examples::the_ring_gear_keeps_the_gears_spaces_as_its_teeth`
(`solid_sweeps/ring_gear.sv`), a ring cut by a 20-tooth rack-cut gear, held to `rack_cut`'s
arithmetic for each tooth and to the page's stepped build.

**A sweep cut from a blank on the same arrangement (#699 C, #735 A4, `graph::cut_from`):**
the blank, not a box, is the domain the candidates split, and its cells are kept where they are no
member of the sweep — one arrangement and one classification, with no closed solid built and then
subtracted by a Boolean. **The blank is split within the sweep's reach alone** (#847): the box the
candidates are sized by holds the sweep, as `closed`'s does, and is the reach of
`boolean::arrangement_reached` — the blank parted by its boundary too, every candidate's piece
outside it left out, and a cell a face of it bounds from outside kept with nothing read (the box
holds the sweep, so nothing outside it is a member). A blank's earlier cuts outside the reach are
neither split into cells nor read, and what the candidates lay on the blank's faces there (each is
sized by the box, a plane's block four times as wide) is healed out of its faces and its edges
(`boolean::rejoined`), so turned copies of one sweep cost about the same each, a little more as the
blank near the box gains faces, and leave the blank's edges whole: the issue's tube, its slab
screwed through it and cut at three placements, 141 s (23, 42 and 76 s a cut), 26 faces and 2 446
edges, 30 under 10 µm, is now 8 s (2.1, 2.5 and 3.0 s), 26 faces and 72 edges, none under 10 µm;
twelve copies a thirtieth of a turn apart, overlapping, some 8 s each. Gates:
`screwed_copies::a_turned_copy_of_a_screwed_slot_is_cut_as_the_first` (two copies remove twice
what one does to 1e-9, adding their own edges alone) and
`one_screwed_slot_leaves_the_tubes_edges_whole`. A bar slid along a
block, sunk into its top, cuts a groove of `4 × 1 × 1` from `24`, its result's ten faces whole
(`a_bar_slid_along_a_block_cuts_a_groove_on_one_arrangement`); a bar beside the axis turned a quarter
turn through a disc takes its section's polar integral times the disc's thickness
(`a_bar_turned_through_a_disc_is_cut_from_it_on_one_arrangement`), each to 1e-9 and agreeing with the
definition (in the blank and no member).

**The closed class, dispatched from `admit_body` (#721 F2c5; `solid::closed_class`,
`brep::sweep::closed`):** a sweep every class it is asked refuses — the generating, constant-twist
or planar subtraction class, whichever its motion and tool asked first — is asked the closed
class's rows, and its refusal stands where they refuse too. C1 (every face of the tool a plane,
every edge a line; under a slide, a face a cylinder, a cone, a ball or a torus too and an edge a
circle; under a turn, a round face (a cylinder, a cone, a torus) about an axis along the turn's or
a ball clear of it — a torus touching round its meridians in the plane through both axes, turned
into tori about the turn's, and round its top and bottom rings, kept in their planes
(`swept_closed::a_ring_turned_about_an_axis_along_its_own_closes_into_its_sweep`,
`a_bull_nose_turned_about_an_axis_along_its_own_closes_into_its_sweep`, each to its sweep's
volume by levels and the membership test; `solid_sweeps_examples::the_bull_nose_turned_partway_stops_inside_the_ring`,
`solid_sweeps/stopped_bullnose.sv`); under a
screw, a cylinder or a cone about an axis along the screw's (a cone's contact rulings screwed into
patches, #780 C2) and a circle square to it, whose disc screwed is
its candidate — a round tool's rim under a screw, helical milling:
`swept_closed::a_drum_screwed_beside_the_axis_closes_into_its_helical_sweep`,
`a_drum_screwed_a_short_lead_through_most_of_a_turn_closes`,
`a_drum_screwed_across_a_ring_sector_bores_its_helical_groove`, each to its helical-coordinate
volume and the membership test; through the drawing,
`closed_characteristics::the_drum_screwed_bores_its_helical_groove`, its STL agreeing with the
field; or balls, alone or beside such a side (a ball-end mill), each touching round its great
circle square to its centre's velocity, screwed into the pipe about the centre's helix,
`Cutter::Pipe`: `swept_closed::a_ball_screwed_closes_into_the_pipe_about_its_centres_helix`,
Weyl's tube to 1e-9; `the_ball_end_mill_screwed_closes_into_its_helical_sweep`, its helical volume
to 1e-6, Weyl's tube and a Monte Carlo of the definition, slow tier; drawn, `solid_sweeps/ball_end_mill.sv`,
3 mm a turn, to `π/3 (40 + ∫ ρ M dρ)` within 1e-8, its STL agreeing with the field and the page's
stepped build held to the export, and at 2 and 4 mm a turn too
(`solid_sweeps_examples::the_ball_end_mill_screwed_mills_its_helical_groove`,
`…_at_other_leads_mills_its_groove`, slow tier; #791). There the pipe's meeting with the plane of
the side's screwed foot, the foot's rim and the touch helix touch at one point at the pipe's start,
and the cylinder's seam touches the pipe on that helix: read alike whatever the rounding — the
meeting ended at the vertex, the node's tangent ways read at a length along each, the seam met in
closed form — and held reduced at three leads, each cell to its closed form
(`swept_closed::the_drawn_ball_end_mills_pipe_beside_its_screwed_side_is_arranged_at_every_lead`). The pipe is inverted
off its spine, #780 C1: each foot of a point on the patch lies on the circle about a foot of it on
the centre's helix or on an end circle, those feet isolated by their enclosures (#814) and the nearest taken,
`blend::Blend::pipe`, `Pipe::feet`, no warm start and no search;
`swept_closed::a_balls_pipe_is_inverted_off_its_spine`. Only the spine's stretches that can hold
the nearest are searched (`Pipe::nearest_feet`, #798): the spine cut a sixteenth of a turn a
stretch, one is passed by where every circle about it stands farther from the point, by its ends'
reach and the spine's speed, than the circle about an end of some stretch — a coil of six turns was
searched whole at every inverse, every projection onto its traced meetings, and the same test holds
the nearest of these to the nearest of every foot. The two failures its gate met on the way,
a traced curve's inverse stepping off along the whole curve where its points crowd and a ball's
great circle tangent to its side's cylinder read as four helices, are kept reduced:
`swept_closed::the_ball_end_mills_pipe_beside_its_side_is_arranged`)
and C2 (one slide, turn or screw; under a screw a face or an edge leaning to its axis screws
into a patch of a ruled helicoid, `Cutter::Patch`, #777 M5) read the tool's B-rep and the lowered
trajectory in millimetres, before anything is built (`brep::swept::closed::reads`, its refusal
`Unbuilt::Curved {at}` with a point of the face or edge); C3 (each cell settled) is the build's.
Admitted, `Class::Closed` carries the tool and the screw, and the body is built by cutting each
sweep at each placement from the blank on one arrangement (`cut_from`, the tool and its screw placed
where the body cuts it, `Screw::moved`, the blank left where it stands), with no sheet, plan or
sector: the export's and the page's stepped build alike, through one dispatch (`sweep::whole`;
`object_builder::a_closed_sweep_builds_at_the_displays_samples`).
A body cutting sweeps of this class beside another's is built by the other's road first —
the body less its closed sweeps, whole or by sector and pattern — and each closed sweep then cut
from what that leaves on one arrangement (`sweep::whole`'s `mixed_cut`, `closed::cut_on`), on both
roads (`closed_class::a_closed_sweep_is_cut_from_what_another_classs_sweep_leaves`, `punch.sv`'s
drum and `plunge.sv`'s bar in one plate, to 1e-9; a union's members alike, each its own sweep). A fitted sheet's face lying in a plane a
closed sweep's candidate holds is one surface with it (#780 C4, A2's coincidence): `punch.sv`'s
slot's end wall, a strip of the plane x = 6 its drum's flat end sweeps, fitted, and `plunge.sv`'s
bar's end face at its start pose in that plane, which had been two faces coinciding round the
slot's corner edges (`complex`'s "coincide along it"), are one face naming both, and the plate
beside it is split by that plane over the sheet's patch alone (brep.md's A2; the reduced
Boolean, `closed_class::a_fitted_sheet_lying_in_a_candidates_plane_is_one_surface_with_it`, the
plate and one block, 240 and 432 to 1e-9; the case,
`a_closed_sweep_is_cut_from_what_another_classs_sweep_leaves`, its bar's end at x = 6).
Each gate is a negative control of another class, held to a volume apart from
the build and its STL to the field with no disagreement (`tests/closed_class.rs`: a bar pushed
aslant wholly through a plate, and `punch.sv`'s drum wholly through it and partway into it, its end
pose's cylinder in the plate touching its side's tangent planes along lines and its rims' oblique
cylinders at points, each to 1e-9; `solid_sweeps_examples::the_bar_plunged_aslant_stops_inside_the_plate`,
`the_drum_plunged_aslant_stops_inside_the_plate`,
`the_bar_turned_partway_stops_inside_the_ring`, each X1 to 1e-9; slow tier, a leaning bar turned
wholly through a ring sector and `the_bar_screwed_partway_stops_inside_the_rod`, each to 1e-9). Two
coaxial surfaces of revolution with spline meridians — two edges' hyperboloids — meet in circles
in closed form (`ssi::spline_spline`, brep.md), where tracing them made the leaning bar's cut 300 s
of crossing searches against 2400-point traces; it is 12 s.

**A sheet meeting itself (#780 L1, X5; docs/swept-solid-design.md step 6).** A ball's pipe under a
screw comes back onto itself where its roll passes a turn at a lead short of its diameter. In the
screw's helical coordinates the pipe is its circle's points' helices, so it meets itself exactly
where the circle holds two points at one distance from the axis whose `z − κψ` differ by a whole
number of turns' rise, each such pair a helix (`blend::Pipe::returns`, isolated by the Krawczyk operator, #814;
`swept_loci::a_pipe_comes_back_onto_itself_along_helices`). Such a pipe is entered in stretches of
the roll of at most half a turn, each meeting itself nowhere, no two joints, nor a joint and an
end, a return's turn apart (`closed::twist::pipe_stretches`); one that does not come back is
entered whole, as before. Two stretches of one pipe meet in closed form, round the circle where
they abut and along those helices, and a plane holding a circle of the pipe meets it in that circle
and its level-by-level cut (`ssi`'s `pipes_meeting`, `pipe_plane`;
`swept_loci::two_stretches_of_one_pipe_meet_round_their_circle_and_along_helices`). A ball reaching
its centre's helix's radius of curvature, where the pipe folds, or the axis, is refused by what it
is (`Unbuilt::Folded` where it folds, by name, `Curved` where it reaches the axis, each at its centre;
`a_ball_screwed_tighter_than_its_radius_is_refused_by_name`).
The gate, `swept_loci::a_ball_screwed_past_a_turn_meets_its_own_pipe_and_closes_into_its_sweep`
(slow tier): a ball of radius 1 three out from the axis screwed a turn and a half at 0.2 a radian and
two and a half turns at 0.12, each to 1e-9 of a volume worked apart in helical coordinates (each
circle's angles covered, `min(2π, σ_max − σ_min)`, integrated with its corners cut; held first to
Weyl's tube below a turn, `the_worked_volume_of_a_ball_screwed_short_of_a_turn_is_weyls_tube`), to a
Monte Carlo of the definition and to membership; before L1 the judge refused it (`Unbuilt::Wrong`).
The failure met on the way, kept reduced: a point past a patch's rim, on its surface's extension,
is in none of its face (`query::Located::face_place`, its foot off the patch read from the
parameters in hand and held to the surface's inverse; `a_point_past_a_patchs_rim_is_in_none_of_its_face`)
— beside the circle where two stretches abut, the one whose rim it was had read it in, and a ray
crossing there was counted twice.

**Fans and cones (#780 L2, G1; docs/swept-solid-design.md step 5).** A sharp edge's fan is the
arc of normals between its two faces', square to its tangent `T`; the normals in that plane square
to the velocity `v` are `±T × v`, so a point of the edge is on the fan's contact exactly where one of
them lies within the arc, and the fan's sheet is the edge's own points swept: it lies on the
surface the edge sweeps, entered whole as the candidate, and membership keeps what carries
boundary. Its rim, where the arc's end normal is square to `v`, is where a face's own contact
reaches the edge, and there the two sheets are tangent. A vertex's cone of normals sweeps no
sheet: whatever the normal, its image is the vertex's own path, a curve its edges' sheets meet in,
so no candidate is entered for it. **Under a turn, a sharp circle or arc of one leaning to the axis**
— convex, the faces meeting at an angle — **turns into its circle's ring**, whose meridian is read
exactly (`turned::Rim`, `Turned::rim`, `Cutter::Turned` with a `Source::Rim`), its sites the arc's
own points; two arcs of one circle enter one ring. Measured from a point of the axis, `ρ² + z²` and
`z` are affine in `(cos w, sin w)`, so in `(ρ² + z², z)` the meridian is an ellipse and in `(ρ, z)`
a simple closed curve, refused by name (`Curved` at the circle's centre) unless proved so — the
ellipse's axes parting and the circle clear of the axis over 64 interval pieces (`Rim::simple`).
Its candidate is that meridian turned once, a ring (`build::revolve` of one closed
`ProfileEdge::Turned`), periodic round its meridian as a torus is (`Turned::period`, one rule for
every turned curve read over a whole period of its source's angle: its
slant read round it in Newton, so a trace across the meridian's start does not stall there); a line
meets it certified as any turned meridian (`query::line_turned`, the circle's jets read through
`Num::sin_cos`, in floats and outward-rounded intervals), and coaxial surfaces meet it in circles
where meridians cross or touch. **At an end pose** of a part turn, every meeting where the tool's
faces hold the rim is exact (`ssi`): the end's plane meets the rim's ring in the rim and a second
circle of its radius (`plane_holding_rim`); the side's cylinder in the rim and the closed loop
crossing it where the two touch (`turned::Crossing`, read round `τ` with `σ(h) = −cos τ`,
`side_holding_rim`), the side's surface there reaching past each rim beyond its loop; and any
plane not level against a contact's surface of revolution (#780 C3) in its cut, read round `τ` with
`C(v) = −cos τ` where `C` runs one way over the span (`turned::Section`, `plane_contact_section`).
A circle and a plane's cut in its plane (`Turned::plane`) cross where the cut meets the circle's
cylinder (`query::curve_curve`), so their tangency where the side's contact reaches the rim is one
vertex; a turned loop over a whole turn has its period, so its edge is laid round from its start,
and it crosses the rim where it crosses the rim's plane, as two curves of one meeting are crossed.
Part of a turn, a rim beside a round face other than a cylinder (a cone, a ball) is refused by name
(`Curved` at its centre), that face's meeting with the ring not yet in closed form. A plane face
with an edge no line has its sites and its contact line's stretch read off its outline (each edge's
start, and 32 points along an edge no line, its grid as much finer as its fan has more triangles),
not off its corners, of which a drum's end has one. Gates
(`tests/swept_turned.rs`), each against a volume worked apart from the build, membership and a Monte
Carlo of the definition: a flat-ended drum (X4: a flat end whose corners dig past it), radius 1 and
3 long, leaning 25° and 1.2 beside the plane through the axis, turned whole, to 1e-9 of `∫ π (ρ_max²
− ρ_min²) dz` with each slice's radii in closed form (it agrees to about 3e-12;
`…::a_flat_ended_drum_leaning_to_the_axis_turned_whole_closes_into_its_solid_of_revolution`), and
turned 100°, its own volume and `Θ/2π` of that, to 1e-9 (`…_turned_part_of_a_turn_closes_into_its_sweep`,
slow tier, about 15 s); a half drum (its rims half circles) turned whole, its slices' spans an
ellipse cut by half-planes, the integrand cut where the point holding an end changes
(`…::a_half_drum_leaning_to_the_axis_turned_whole_closes_into_its_solid_of_revolution`; that
reading held to the drum's, `the_worked_volume_of_a_cut_drum_is_the_flat_ended_drums`); drawn,
`solid_sweeps/leaning_mill.sv`, the drum swung 100° inside a ring, to 1e-9 and its STL agreeing with
the field, the page's stepped build held to the export
(`solid_sweeps_examples::the_leaning_mill_turned_partway_bores_its_channel`, slow tier). The ring and
the closed forms are held apart (`…::a_sharp_circle_turned_is_a_ring_read_exactly`: jets, intervals,
simplicity, its volume `2π² r² |n · (c × z)|`, the dump, a line's crossings against the ring's
implicit form; `…::the_meetings_where_a_flat_end_at_an_end_pose_holds_its_rim_are_exact`), and the
two failures the part turn met kept reduced (`…::a_flat_ends_side_at_an_end_pose_and_its_rims_ring_are_arranged`,
the loop dropped as no edge; `…::a_plane_cutting_a_rims_ring_across_its_meridians_start_closes`, the
trace stalled at the meridian's start). The half drum turned part of a turn is built, to `Θ/2π` of
its whole turn's and its own volume within 1e-9 (`…_turned_part_of_a_turn_is_built_whole`), and
held to membership and a Monte Carlo of the definition (`…_is_cut_right_or_refused_by_name`, slow
tier; refused `Unsettled` where a cell is thinner than the mesh's sag, never built wrong). From
2026-11-08 (K2 step 6, `boolean`'s `ends_on_one_another`) until #880 it was built 1% short
(38.214 against 38.592), past the judge: an open spline of a given meeting — a level cap's meeting
with a contact's turned surface, ending where it leaves the faces — was taken as crossed at its own
end though it reaches none of its meeting's other curves, a piece of the end pose's flat end and of
its rim's ring were left unparted, one cell held each on both sides, and that cell, classified by its
first point, was outside whole with 0.38 of it within the sweep. A spline's end is a crossing now
only where it reaches another of its meeting's curves, and **a bounded cell holding a closed
candidate's face on both sides, membership differing a hair either side of it, is refused**
(`Unsettled` at the face, `closed`'s `arranged`): a closed solid's face parts its inside from its
outside, so such a face is a meeting the arrangement missed, the cell straddling the swept boundary,
and no one point's membership the cell's. (A sheet's piece run past what it bounds is held so
rightly, as the frustum screwed beside the axis holds one; and a closed candidate's piece with
membership one either side, as the drum and the frustum slid aslant hold: each is built right.)
Without the spline's end mended the half drum is refused so, at its ring, not built short. A sharp circle
leaning to a screw's axis the closed class refuses (`Curved` at the circle: its sheet meets the ball
at an end pose and the ball's pipe in curves not given in closed form), and the contact's road builds
it (`swept_closed::a_ball_with_a_flat_screwed_is_swept_through_the_contacts_road`, #880 Q1b).

**K2's chart, contacts read at each instant (#721 K2, `brep::swept::instant`):** under a motion no
constant twist takes, a face of revolution's contact on each ring is still `A cos θ + B sin θ + C = 0`
against the instant's twist read on the tool (`Twist::body`, `Surface::ring_contact`), so it sweeps a
chart over `(t, h, ±)` (`ring_chart`): each ring's two roots at each roll, told apart by the sign of
the contact's rate round the ring, each carried by the pose; and the branch locus where they meet,
`A² + B² = C²` (`branch_locus`), the curve in `(t, h)` the patch is cut at.  Held to what the chart
does not compute (`tests/swept_instant.rs`): every root grazes in the world, read by the world's twist
(`Twist::spatial`, `every_root_of_the_chart_grazes_in_the_world`); a screw's roots stand still on the
tool; the roots meet on the locus; and a ball's contacts under a tumble (a turn seen from a turn
across it) bound what it sweeps, a hair inside a member and a hair outside not, by the kernel's
membership (`a_balls_contacts_bound_what_it_sweeps`).  Sampled where it samples.

**The contact's road under any motion (#880 T1d, `brep::swept::general`):** the candidates
of a polyhedral tool under a motion no constant twist takes, read per tool at each instant against
its twist read on the tool (`Twist::body`). Each face's `n · v` is affine over its plane, so its
contact is a chord of its characteristic line from edge to edge; each sharp edge's contact is where
its two faces' `n · v` differ in sign, between their roots along it or a vertex. So an instant's
contact is closed polygons, and its shape changes only at instants where a root passes a vertex or
two meet, found by halving the roll between readings that differ (a shape over less than a
billionth of the roll dropped as the passing state between its neighbours), and each stretch cut
again to a quarter turn and the tool's size of travel. Each piece lies on a **bearer**, a face
family's wall (`family::Sheet`) moving with the roll: an edge's line carried over the whole roll, or
a face's characteristic line over each stretch it comes near the face; the pieces of one bearer are
the faces of one candidate, strip by strip, sharing the rims between them, their moving sides exact
walls in space and in the bearer's parameters (`Pcurve::Curve`). What is known is given: two edges'
bearers with a vertex in common its path; an edge's and a face's of it the path where the face's
chord reaches the edge, over each stretch holding that end, where the two touch; each bearer's whole
meeting with the tool at either end (`contacts::pose_meeting`, read on any `Rolled` sheet, its
branches ending on the strips' corners there). Held: every given rail lies on both its surfaces
(`swept_general`). A bearer whose every line stands on one cylinder is that cylinder
(`on_a_cylinder`, within a few times its sheet's fit; its faces' parameters its edges inverted onto
it), so two such are one surface to the trim. **`closed` asks it where K2 cannot read the tool**
(`closed::general_built`, its candidates trimmed by membership and judged; a tool it cannot read
either keeps K2's `Curved`). **Built**: brep-bench's rod threaded at a growing lead, cut from the rod
to the volume and area OCCT and cadrs agree on at 7.5e-11
(`a_rod_threaded_at_a_growing_lead_is_its_bench_volume`, slow tier), and a cube tumbling two degrees
(`a_cube_tumbling_two_degrees_is_built_by_the_general_road`), and five
(`a_cube_tumbling_five_degrees_is_built_by_the_general_road`), each held to membership; a branch of a
sheet's meeting with the tool at an end pose takes each end to its own nearest corner within two
cells (`pose_meeting`), where both ends of the bottom edge's strip's branch had gone to one. **A given
meeting is the whole of it**: the arrangement seeks nothing more of a pair it is given, so two edges'
fans sharing a vertex are given, beside its path, every other branch of their meeting
(`beside_rails`, seeded where an edge of either crosses the other, each edge met with the other's
surface only within the other's box — the tapered thread's whole turn spent 700 core-seconds
seeding its walls' and fans' crossings over their whole surfaces, finding none — and each seed
traced alone); where
the march in space refuses a branch (the two under a degree apart) it is marched in the two sheets'
own parameters (`marched`: the 3 × 4 Jacobian's null vector, minimum-norm Newton, landed on the
patch's edge, a cubic or, where it turns within a few points, a polyline within the tolerance).
**A fan that passes back through itself** (#942 T1d-cube, `general::crossed`): an edge's fan is one
wall over the whole roll, its strips its faces, and where the edge's line passes back through where
it stood a while before (the cube tumbling 15° and 75°: edge 5's strip over `[0.39, 0.50]`
crossing its strip over `[0.23, 0.29]`) two faces of one surface cross, which no given meeting
describes. Each two of a bearer's stretches are met as two surfaces, its wall restricted to each
(`Sheet::restricted`: its pieces over the stretch, the end ones cut short, each still the polynomial
through its own nodes), from where an edge of either crosses the other away from the rim they share
(`beside_rails`); a fan crossing itself nowhere stays one surface, as it was. One that does is cut
into the fewest runs of stretches that part every two crossing ones, each run its wall restricted to
it, its strips' surface and a candidate of its own (the trim meets no two faces of one candidate).
Each meeting given of the whole wall is given of each run, each curve as much of it as lies on the
run — a rail over the run's span, any other where its points stand within it — and each two runs
are given the rim they share and where they cross, met run against run, so a branch is one curve
across a run's stretches (traced a pair of stretches at a time, its pieces ended some tolerances
apart and closed nothing). The fan's double curve ends at the pinch where it is born, on the rim
two runs share. A seed lies on a branch traced already within the reach a point of two surfaces
meeting at their angle there has (`tolerant::on_meeting`): two fans meeting shallowly traced one
branch twice from two seeds, 4e-7 apart, laid side by side. A dump writes each wall with the number
it is shared by (`dump::shared`), so a trim read back shares its walls as it was built: a wall's
inverse starts from the last foot found on it, and walls read back apart moved a refusal's points in
their last digits.
**A branch beside a rail ends where the two fans touch** (#942 T1d-cube,
`general::ended_on_rails`): two edges' fans from one corner meet in the corner's path and in a
second branch beside it, and two branches of one meeting cross only where its surfaces are
tangent; the two fans are tangent on their path where the corner's velocity lies in the face
holding both edges, an instant that face turns, where the road cuts its stretches. There the trace,
its surfaces meeting ever more shallowly, stops short or runs on along the path (the cube tumbling
75°, edges 1 and 9: 3.95e-6 past the corner, two thousand tolerances, at a sine of 7e-7), and the
branch hung in the face as a slit, the piece holding both its sides. An end within its meeting's
reach of the path (`tolerant::on_meeting`) is carried to where the walls' normals turn past each
other along it (`(nₐ × n_b) · r′` changing sign), and to the corner of either wall there, the road's
own, where one stands nearer that root than the end did (the root, read through two numerical
feet, stood 5e-9 off it, past the pool's tolerance); the curve is cut there (`BSpline::segment`).
Not for one fan's runs meeting each other: their walls are one sheet across the rim they share, the
sine along it nought throughout.
**A fan's runs are found before the bearers are met** (#942 T1d-cube, `general::crossed` then
`given_to_runs`): the branches beside a rail two fans share are traced on each run's own wall,
run by run (`walls_of`), not on the whole wall a fan crossing itself folds over: there the trace's
feet fell on the fold its other run lays over it, and its branches ran 1e-5 off both walls, one out
and back along itself 3e-7 apart, a crossing 5.7e-6 off any of them left a piece unparted. A
meeting found run by run joins what its two runs are given. Any other curve given of the whole
wall is cut to the stretches of it that lie on a run's wall (`on_wall`: read at 64 places, on it
within what a patch is read to, `1e3 tol`, each change halved to the rounding), never given whole
where one point stood within the run (`shadow::stretches`). The cube tumbled 15° is built (`swept_general`'s gate, held to membership through its box: a
count of 40000 points gives 3.463 ± 0.018 against its 3.4739).
**A fan's crossing with itself is built from the pinch it is born at** (#942 T1d-cube,
`general::pinches`, `general::handle`): where two runs of a fan share a rim, the fan's sheet is
singular on it at each point its rate across the rim (`Sₛ` less its part along the rim) turns over
— a pinch, the instant the edge's two faces' contacts reach it together, where the road cuts its
stretches, so the runs' corner there. About it the sheet is a Whitney umbrella: with `Sₛ = λ Sᵤ`
there, the points `(u_p ± λt, at ∓ t)`, one on each run, meet to the third order, and the crossing
is the pairs `X(u₁, at − t) = X(u₂, s₂)`, each solved by Newton from the last, marched out in `t`
until a run's span or the edge ends, interpolated from the corner and refined until it lies within
half the tolerance of the pairs solved between. Traced toward the pinch instead, the runs meeting
ever more shallowly there, the crossing lost itself on the rim they share (the 15° cube: its edge
11's crossing wandered 2e-3 along the rim either way of its pinch); a branch traced to a pinch is
carried onto it (`ended_at_pinch`, an end lying on the rim carried to the nearest pinch along it)
and given no more where the pinch's crossing is built. **A wall's foot** (`family::Sheet::newton`,
`Sheet::inverse`): Levenberg–Marquardt over the wall's domain, each step taken only where it comes
nearer, one leaving the domain held at its bound and the other parameter stepped alone along it —
beside a pinch the wall's two derivatives all but parallel, a full Gauss–Newton step ran along the
way the wall barely moves, onto a run's rim, and stalled there 1.4e-6 off a point lying on the
wall. On a run of a fan that passes back through itself (`Sheet::layered`, set by `crossed`) the
last foot found is trusted only where it settles on the point itself, to the rounding, and
otherwise the nearest four of a grid are each settled and the nearest kept (the 75° cube's edge 5
fan passes within 5e-3 of itself, a foot from the last one settled on its other layer, and a face
was kept facing the wrong way); on any other wall the last foot is trusted where it settles within
a thousandth, and the search settles the grid's nearest point alone (asked of every wall, the care
doubled the hypoid gear's trim, 125 s to 269 s). A curve on a face read by its inverse takes the chord of its feet for
its rate where the face's two derivatives are parallel (`topo::inverse_derivative`: the volume
read NaN at a pinch). The bench's 75° cube is built (`swept_general`'s slow gate, held to
membership: a count of 40000 points gives 11.029 ± 0.072 against its 11.0993). **Not yet built**:
the cube tumbled 10° and 12° is refused in its trim, a piece the boundary at one point and off it at
another (candidate 6 near `(2.99, 0.77, 2.59)`), with no fan crossing itself. 
**A face's wall is read only past its fold** (#942 T1d-hypoid, `general::Tool::fold`, `candidates`'
`kept`): a plane face's wall is the envelope of its plane, and where the plane's second rate by the
roll at a point of its characteristic line, `F″ = −n · (v₀′ + ω′ × x) + n · (ω × v(x))`, is
negative the face at its own neighbouring instants holds the point inside — affine along the line,
its root the wall's fold, past which the sheet doubles back over itself. A chord wholly on that side
is left out of the contact, one holding the fold ends there (`End::Fold`), and each face's wall is
read over the runs of stretches holding a chord of it, from the fold to its reach's end on the side
kept (or its whole reach), its sheet parted where the fold enters or leaves that reach, a stretch
cut there. The body twist's rate is the bracket `[V, ξ]` for one turn seen from another, nought
for a constant twist, else Richardson's extrapolation. Read whole, the hypoid tooth's flank folded
inside its face, a crossing traced on it ran 3.8e-2 off both walls and the trim refused a piece
both the boundary and off it. **An edge's fan and the wall of a face of it are always given their
meeting**: their path where the face's chord holds that end (none where the chord is buried), and
their crossings beside it — none at all where they have none, the trim never searching the
pair (where the face's end on the edge is buried, the fan's side lies on the sheet folded away,
grazing the wall's fold, and that search read more boxes than any may). **A crossing of an edge's
fan and its face's wall is built from the corner it is born at** (#1039, `general::born`): the
fan's point `X(t, s)` stands on the wall where the face's plane at another instant `s + δ` holds it
and moves square to it, `d = d′ = 0`, `d(X, s + δ) = F′ δ + F″ δ²/2 + F‴ δ³/6 + …`. `δ = 0` is the
path the two touch along, a root of the walls' own equation everywhere on it; divided out,
`G₁ = d/δ`, `G₂ = (d′ − G₁)/δ`, the crossing is `G = 0`, `δ = −3F″/(2F‴)` and `F′ = 3F″²/(8F‴)` to
first order. It comes to the path only at a corner `F′ = F″ = 0`, where the face's fold passes the
edge, one smooth branch tangent to the path and of the order of `r²` off it, `G` regular there.
**The faces keep the half of it on which `F″ > 0` at the instant the wall holds the point**, `−½` what
it is at `s`: it changes sign at the corner. The branch is solved for the corner and marched
outward by minimum-norm Newton on `(t, s, δ)`, read on the motion and the tool (every face plane,
every edge straight) and not on the sheets fitted to them, to where it leaves either wall's
parameters or comes back to the path at another corner; it is then laid as a curve through its
points, refined to a quarter of the tolerance (`meeting::laid_through`), a stretch for each run of a
fan passing back through itself. **A corner that does not tell its branch refuses the sweep by
name**: `F‴`, `∇F′` or `F″`'s rate along the path nought to a billionth of its terms, a fold standing
at the edge with no corner of its own, or a march no step settles
(`swept_general::a_corner_whose_rates_do_not_tell_its_crossing_is_refused_by_name`). One the face's
plane holds over the whole roll — a point of the axis the plane turns about — bears a point and no
curve, `d` nought for every `δ` (`tumbling_prism_closes_at_fixed_endpoints_and_folds`). **Any other
crossing of the two is traced from its seeds** (`beside_seeds`), a seed within `on_meeting` of the
path, a corner or a branch built already being a point of that: the sine read off the motion
(`Pair::sine`: the face's normal posed at the wall's instant, the fan's `e × v`), for at a wall's
fold its sheet's rates run parallel and its normal is rounding's — seeds along the hypoid's fold
rail read a sine of 1 for 3e-3 and were traced as crossings of their own. Gates:
`a_flanks_wall_is_read_only_past_its_fold_and_its_crossing_is_given` (each crossing of two swept
walls within `ON_CURVE` tolerances of both),
`a_tilted_stars_part_roll_is_cut_where_its_fold_passes_an_edge` (held to membership). The pairs of bearers are
met across the cores, as are each fan's stretches for where it passes back through itself
(`crossed`), and gathered in order. **Cut from a blank, the sweep is trimmed within the blank's
reach first** (`closed::general_built`) — seen from a turn, a cylinder about the turn's axis
`HUGGED` past the blank's `radial_reach` (which reads a cone about the axis by its edges) and its
span along it, else the blank's box grown `REACH` — and the whole only where that refuses: the
hypoid's heel, past the blank, where the whole's trim refused, left unasked. **A trim's judge reads
its solid's sense off a coarse mesh** (`closed::inside_out`): the triangles' signed volume, off by
at most the sag across the area, settles the sign where it stands four times clear of that, a mesh
a third as coarse as the last tried three times, else the exact volume (23 of the hypoid's 104 s). **Membership's stretch** (`member::Swept::member`): a stretch of
half-width `h` about `m` reaches at most `min(L h, |v(m)| h + ½ A h²)`, `L` the trajectory's speed
bound, `v(m)` the carried point's own velocity and `A` its acceleration bound where there is one
(the hypoid's `L` 85 where the point moves at 30, and a quadratic dip a hair outside ran past
`MOST_READS`). Gates: `swept_general::a_flanks_wall_is_read_only_past_its_fold_and_its_crossing_is_given`,
`membership_settles_a_hair_outside_where_the_tool_passes_close_by`; brep-bench's
`hypoid-gear-cut-by-its-pinion` is built (`the_hypoid_gears_tooth_space_is_cut_by_its_pinion`, slow:
its volume and area cadrs's within 7e-10 and 2e-9, no trim refused on the way), in 25 s on four cores (156 before the trim within
the reach first, the judge's mesh and the pairs across the cores), within the bench's two minutes.
**A plane face sliding in its own plane at an instant** (#1040, `general::slides`, `Tool::first`,
`rate2`): any rigid motion may pass an instant where a plane face's normal lies along the twist's
axis and the face moves nowhere off its plane, `n × ω = 0` and `n · v₀ = 0` — the face's `n · v`,
`n · v₀ + x · (n × ω)`, nought all over it (the straight bevel's toe and heel, square to the pitch
line, the instantaneous axis as the tooth passes the middle of its mesh). Either side its
characteristic line pivots through the instant, its way `n × (n × ω)` turning over, and its fold
`F″` changes sides: at `s₀ + σε` the line is `F″`'s limit line `{F″ = 0}` moved by `O(ε)`, and `F″`
along it `½ σ ε F‴`. Found per face where its way, read at `LOOKS` places, turns past a right angle
between two, halved while one half still turns over, to neighbouring numbers or a reading at the
rounding (a way turning fast but not over is no slide), with `n · v₀` nought there to a trillionth of
its terms (else the face moves off its plane and touches nothing); refused by name where `n · v`
is nought at two neighbouring readings (sliding over a stretch, not at an instant) or the rate gives
no line. **The instant is read as its limits**: the roll's events found between each two slides,
each stretch's ends read from within it (`side_of`), the sliding face's `n · v` there its first
rate turned to the side read from, `σ (n · v₀′ + x · (n × ω′))` (so its roots, line and signs are
the limits of the instant's own), its fold `σ F‴`, `F‴ = −n · (v₀″ + ω″ × x) + 2 n · (ω′ × v(x))`
(`ω ∥ n` drops the rest), the twist's second rate `[[V, ξ], ξ]` for one turn seen from another, else
Richardson's; and the face's wall parted there, one bearer either side. **The face posed at the
slide is a candidate**: its plane stands still to first order, and where `F″ > 0` over it — the part
of the face beyond the line both walls come to — neither neighbouring instant holds it, a piece of
the boundary as the tool's faces at the roll's ends are; given its meeting with each bearer, its
walls either side touching it along their rims there, its edges' fans crossing it along theirs
(read either side of the instant), any other where they cross. **Its walls either side meet only at
the fold both come to there**, `P*`, tangent (each wall's fold rail runs into the other there, a
search the trim refused): given their crossings off both rims (`beside_rails`), none for the bevel.
**A stretch's end read wholly buried** where the stretch holds a chord of the face — a plane through
a fixed point of the motion, its wall a cone whose `F″` is homogeneous along each generator, the
whole line's fold passing at once (the bevel's flank at `t = 0.1219`), its end standing on the fold's
rounding — has its part kept read a grain within (`kept`, the same instant as the tolerance reads
it, #942 F6); whether its fold lies within its reach (`folded`, where a wall's sheet is parted) is
read at the instant itself, as before (read a grain within, the hypoid's fold scan parted its walls
elsewhere and its trim refused in the test profile, "a family's pieces do not close": a reading of
a stretch's end on the fold's rounding). Gate:
`swept_general::a_face_sliding_in_its_own_plane_is_found_at_its_instant` (the bevel's two caps at
`t = 0`, each line through the foot of O and the limit of the lines past it; the hypoid none; a
block turned about its top's normal refused).

**A bound on subdivision near a pinch.** Where the cubic fit fails,
`meeting::parametric` refines chords of the intersection in the parameters
of both surfaces. A single input chord can yield up to 2²⁴ output chords.
Check the 200,000-point limit as points are appended. The count can only
grow, so this refuses exactly the same oversized traces as checking after
each input chord. The hypoid's heel otherwise spends the benchmark's
entire time budget refining a trace that will be discarded.

The trim projects many points onto each boundary rail. `Sheet::rail_inverse`
keeps the starting grid of each end rail separately, in station order,
so ties and Newton starts stay the same. An interior rail samples its own
grid. A moved or restricted sheet starts with empty caches. The regression
`exact_runs::rails_keep_their_own_starts_and_read_only_the_rates_asked_for`
checks points, first derivatives and projections before and after a move.

The two slow tests cover the cut and its crossings.
`swept_general::the_hypoid_gears_tooth_space_is_cut_by_its_pinion` checks volume
and area within a hundred-millionth of cadrs's and a single shell with the
same volume after STEP export and import.
`swept_general::the_hypoids_crossings_beside_its_corners_lie_on_both_within_the_fans_face`
checks that every crossing given beside a corner over the whole roll lies
on both walls and within the fan's face. The shorter test
`swept_general::the_toes_crossing_is_told_from_the_rails_beside_it`
checks the crossing from the toe's corner over −27° to −19°, on both walls and in the fan's face.
**Beside the toe's corner the walls have one meeting besides their path** (#1039): on the sphere
1.66e-2 about it, every pair `(X(t, s), s′)` with `d = d′ = 0` counted round the fan's circle to 40
digits, there is one either side of the corner, `δ = ±4.71e-3`, and the kept one stands 4.9e-5 off
the path and 1.6e-5 off the flank's fold. (This file held that the meeting there "is not one
transversal curve", two of its pairs standing 1.3e-7 apart on that sphere. No second branch is
there: 1.3e-7 is a tolerance and a half, and the walls meet at a sine of 4.5e-3, along which a pair
solved to within the tolerance strays by hundreds of them — read as one point solved twice; the
two pairs themselves were not kept to be read again.) Before #1039 the branch was traced toward the
corner and ended on the rail it could not be told from (#1038), a tolerant merge that dropped the
sliver of the fan's face between. (Before `face_place` read a point by where it lies, moved by
−8 the trim refused, "the boundary is open along a rail edge".) The whole sweep of the bevel's tooth
(no blank) is not yet built: its trim refuses "a family has a hole in no piece" on a cap's wall just
past the slide — a cycle of its strip's end rim, a rail and the cap posed at the slide's crossing of
it, which runs from `P*` to a corner of the strip at the next event, `(19.2646, 0.5277, 9.6381)` —
and the fans' passes back through themselves (`crossed`) take most of the candidates' time.
**A sweep under a motion holding a point still is wanted within the shell about it** (#1040,
`closed::shell_reach`, `trim::Reach::Shell`, `general::candidates_within`): cut from a blank,
under two turns about axes meeting at a point (`Trajectory::fixed_point`, read off the motion's
structure: their meeting to a billionth of the axes' reach), the general road trims within the ball about it just past the blank's
greatest distance from it, less the ball just within its least (`HUGGED` either way, read off the
blank meshed: each triangle's nearest point and farthest corner, the sag either way), its spheres'
poles along the observer's axis and their seams on the side away from the tool at the roll's
middle. The motion keeps every point's distance from the fixed point, so it carries the shell onto
itself, and a face of the tool wholly nearer than its hole (every corner) or wholly past it (its
plane) never enters it, nor an edge wholly so: each is read as no part of the contact
(`Tool::away`) — no chord, no stretch, no slide, no wall — and what it would bound lies outside the
shell, where the trim builds nothing. Where any was left out the shell's trim is the build: where
it refuses (its trim dumped as any other's), the whole is not asked — its candidates, the dropped
faces' walls missing, close nothing outside the shell; where none was, the whole is asked as
before.
So the straight bevel's toe and heel, 21.5–21.7 and 35.5 and past from O where the blank lies
between 23.5 and 34.1, are never read: what is left is the flanks' walls and the fans of the edges
through O, every one a cone with apex O, the space between the tooth's ends a cone as the case
says. brep-bench's `straight-bevel-gear-cut-by-its-pinion`, which hung halving its caps' walls
toward the slide and then refused in its trim (some twenty minutes), is built in about 8 s on four
cores (its exact volume, read after, ten times that), its volume and area cadrs's within 2.2e-11 and 2.7e-11. Gates:
`swept_general::a_face_the_shell_about_the_fixed_point_never_holds_bears_no_wall` (the bevel's seven
walls, its caps' none, each a cone through O to a millionth; the pair's motion holding O still, the
hypoid's none; the shell's volume),
`the_straight_bevel_gears_tooth_space_is_cut_by_its_pinion` (slow: held to cadrs at 1e-8).
**A sweep under a motion keeping every point's height along the turn's axis is wanted between
the reach's ends** (`closed::keeps_heights`, `general::Within::Level`): cut from a blank seen from a
turn, where at 65 instants over the roll the twist moves no corner of the tool's box, posed there,
along the axis by more than a ten-billionth of the fastest's speed (its velocity affine in the
point, so neither does any point within) — a tooth in mesh with a rack's or a spur's — a face of the
tool wholly past either end of the reach's cylinder, read at the roll's start, never enters it and
is read as no part of the contact (`Tool::level`), as the shell's are. So a helical rack's leaned
straight tooth, carried along the rack as the blank turns under it, is the general road's: the
tooth's ends, whose contact is one line across each the whole roll, bear no wall, and its flanks'
and edges' walls are trimmed within the blank's reach. **A face of the reach is read by membership
alone where the trim looks for a meeting it is missing** (`trim::missing_across`): kept, facing out,
where the sweep holds it — read as the sweep's boundary, the reach's cylinder within the sweep is
its boundary nowhere and the witness fell on it, not on the meeting missing. Under fourteen teeth
the flank's wall folds back through itself within the blank (the rack's undercut), its fold a few
thousandths from the crease the tip's strip cuts it along; the reach's end planes meet it in closed
form through the cusp their section has there (`ssi::wall_plane`), a warm foot settled on the fold's
rail is not believed off it (`Sheet::inverse_from`), and each face's side is read on its own stretch
of the wall (`Located::outward`). Each tooth count's gear takes the volume the tooth's transverse
section, unleaned, takes — the slice of the leaned tooth across the blank is the transverse section
moved along the rack, the same gap turned by the roll — held to a ten-billionth (the straight
tooth's built by the planar road; 8, 14 and 20 teeth at a 15° lean within 1e-12 of it). Gates:
`swept_helical_rack::a_helical_rack_hobbing_twenty_teeth_takes_its_transverse_sections_volume`,
`…_fourteen_teeth_…` and `…_eight_teeth_…` (slow tier, 8–16 s each),
`swept_helical_rack::a_plane_meets_a_flanks_wall_from_rail_to_rail_through_its_fold`.
**A thread hobbing a wheel (`brep::swept::generated`, the rack's road):** a tool a screw carries onto
itself — every face a screw's sheet of one generator (`Blend` under `Carry::Screw`), on one line at
one rise, or a plane square to it, the generators one closed loop (`Thread::read`) — turned about
that line (or screwed) seen from a turn is the endless thread slid along it at `δ = α − kρ`, wherever
its ends play no part: the cylinder about its axis holding it meets the reach (a cylinder about the
observer's axis, square to the thread's — or the ring of it past the blank's hole, `trim::Reach::Turned`'s
`inner`, as near the axis as the blank comes less `HUGGED` of it, `closed::radial_least`; its ends
leaning, `lean`, to the cone through the blank's farthest points along the axis at its least and
greatest radius, raised past the blank's mesh by its sag and as far as the flat end stands past it,
where that cone stands nearer the blank over the ring than the flat end — a cone-faced blank's, a
spiroid's face gear — `closed::hugged_ends`, gated by
`swept_reach::a_rings_leaning_ends_bound_what_it_holds_and_its_solid`) in one
stretch along the thread's axis or two, each within its length or wholly past an end, one within,
read in closed form (`Thread::stretches`, `Thread::ends_clear`). A point of the endless thread is
the thread's only where the slide has carried it, at the instant it touches, between the ends
(`Rack::exists`); no other is read as reaching. So the helicon's worm, its end at the plane through
the face gear's axis (x = 0) within the cylinder the ring stands in but not within the ring, the
band's stretch in the ring beside it wholly past that end, is the road's. Under the slide seen from the turn `n · V_t(x)` is affine in the roll, so each
point of a face touches at one instant, read from the two twists at the roll's ends
(`Rack::contact`), and a face's sheet is that point carried there, `M(t(x)) x`, exact at every point,
nothing traced; a convex corner's fan is its point carried between the instants its two faces touch
there, tangent to each face's sheet along that face's rail. Asked only where the roll is whole turns
of the observer and whole leads of the slide (so the sweep is the endless motion's, no end pose
bounds it, and the turn a lead on, `O(L/δ)`, carries the sheets of one tooth of the rack onto the
next's) and the observer a turn. Each run of one tooth's elements that reach the reach, in the
section's order, over its own window of the screw's turn — the shortest arc of the period holding
every turn at which one of them reaches (`generated::window_of`; a point whose `n · V` is the same at
every instant is read as reaching nothing — where it vanishes throughout, the point sliding along
itself at every instant, only sound while the line it lies on stays out of the reach) — is one candidate, asked first that over
its window every point of each of its faces touches at an instant (the slope of `n · V` over the
roll of one sign across the face: where it crosses zero the point touches at no instant and the
sheet runs off along the endless roll) and each fan's two faces' slopes are of one sign (else the
fan lies on the two rays outside its faces' instants, not between them), refused by name at a
witness where not (`generated::touching`, read at `PREMISES` turns and points; the stations then
asked, below): fitted at degree 5 within a quarter of the tolerance on one grid along
them — each element's sites across it and the run's along it halved only where a point between two
misses, then graded so no span is more than twice a neighbour (`generated::refined`) — each two
sharing their rail as one curve. **Charted by the observer's slices** (`generated::Slices`, as
cadrs charts a cut by its mate): the observer's turn and the slide along the thread's axis, square
to the observer's, keep a point's height along the observer's axis, so a sheet's point at a height
is its thread point's there, and the turn at which a generator's point stands at a height is read
in closed form (on the side facing the observer's axis, in the window's period) — each element over
its fraction across and the height, over the reach's span a three-hundredth past it either way
(`SLAB`), each corner read at the turn it stands at that height. A face ending the run is charted
from its rail out to where each slice first crosses the cylinder about the observer's axis halfway
between the reach and the nearest any slice's far end comes (`generated::Joints`): past it a
flank's generator, down to the worm's root, touches far along the roll and is carried far round the
axis (99 mm out at the bottom slice); where some slice's far end stays within the reach the face is
charted whole. The slices are taken where they read every point of the run's sheets within the
reach, in closed form (`Slices::new`): the thread's axis farther from the observer's than the
reach's radius, so no point on its far side — at least that far off along the way between the
axes, which neither motion changes — is ever within it; and every generator of the run (a line,
its point nearest the axis in closed form) farther from the thread's axis than any slice, so each
slice has its turn. Else the sheets are charted over the screw's turn, as before. `fitted` reads
each row of its chart once (`generated::Chart`: a slice's corners each at its own turn and its
ending faces' joints, or a turn's corners) and each element's points from it. Over the turn a flank bends hardest at the
window's ends (65 × 257 poles doubled all over, 108 MB of STEP; 28 × 73 halved where it misses,
20 MB); over the slices it runs as its tooth's profile does from slice to slice, 23 × 45 (12.7 MB;
cadrs's 28 × 10, within 1e-8 of the tool's size, 4.6 MB) (laid by `build::sheets`; the trim meets no two
faces of one candidate); a concave corner in the reach, and a whole section reaching it, are
refused by name. **One copy, patterned:** where one copy's turns
about the observer's axis within the reach, read at its sheets' exact points, span a pitch less
`CLEAR` of it either way, the copy is trimmed within its sector (`trim::Reach::Sector`), cut from the
blank's sector (only where every face of the blank is one the turn keeps, `pattern::kept_by_turns`,
the pattern's own test) and patterned round (`closed::sector_cut`); otherwise every copy is trimmed
at once (by the stations, the copies reaching into one sector, below). The cylinder it reads within is the general road's (`closed::turned_reach`), less the blank's
hole where it has one (`closed::radial_least`: a lower bound, read off coaxial cylinders, coaxial
cones' and square planes' edges, a plane the axis pierces — its loops winding about the axis's foot —
and any other face reading zero). `closed::k2` asks it
before anything else (a tool no thread, a motion no rack to it, or ends in the reach, is not its:
`None`). Gates: `swept_generated::each_sheet_of_a_tooth_space_lies_on_the_worm_wheels_boundary`
(a point of each of one tooth space's five sheets within the wheel read by the sweep's own
membership a hair either side), `a_thread_whose_ends_reach_the_wheel_is_left_to_the_other_roads`,
`a_face_gears_worm_is_the_racks_within_its_ring_charted_by_its_stations` (the helicon's worm left
to the others within the whole cylinder, taken within the ring and charted by its stations there).
**A drawing reaches the rack's road through the closed class's admission** (`closed::reads_general`,
`generated::admits`): under a motion no constant twist, a tool that is a thread (`Thread::read`: its
faces a screw's sheets of one line and rise, its ends planes square to it) under a motion that is a
rack's to it over the roll (`Rack::read`: a turn or a screw about that line seen from a turn, the
roll whole turns of the observer and whole leads of the slide) is admitted before the convex tool of
revolution's contact is asked — as `k2` builds it before anything else — by the tool's B-rep and
the trajectory's structure alone, nothing sampled, whatever row the class asked first refused it by
(a thread's faces are T1's: no closed form of the walk reads a screwed sheet). What the road asks of
a blank, the thread's ends clear of its reach, is asked where it builds, and a thread it leaves to
the other roads is refused there in the closed class's words. A roll that is no whole turn of the
observer is no rack's, and the first refusal stands. The tool may itself be swept material: a
drawing's thread is a face carried up a screw (`solid::carried`, sets.md) kept between two planes,
a body built of a sweep, and the sweep that hobs with it reads the thread's field over the roll —
one-Lipschitz, as a sweep's source must be (sets.md, `carried::Reading`) — where its STL is held to
its material field. Gates: `swept_dispatch::a_thread_hobbing_its_wheel_is_admitted_by_its_structure`
(the kernel's, no drawing), `solid_sweeps_examples::the_worm_and_its_wheel_are_the_closed_classs_by_their_structure`
and `the_worm_hobs_its_wheel` (slow tier: `solid_sweeps/worm_wheel.sv`, brep-bench's worm wheel
from its document, to 34429.34924855 within 1e-8, built 1.4e-9 from it; its field agreement finds
no disagreement, and leaves undecided within its evaluations about a third of its probes, each a
tenth of a millimetre inside a flank, where the thread slides past for turns of the roll; the page's
stepped builder is held to the same build).
**Where the turn does not chart a run, the thread's stations do** (`generated::stations`): where
`touching` refuses it, or its sheets over the turn stray past `STRAY` of the reach's radii from its
axis (a run of the crest's corners alone, each fan running from one face's instant to the other's,
far along the roll: 440 000 triangles of one sheet to mesh for membership), and the reach is a ring
about an axis square to the thread's. A station is where along the thread's axis the contact
stands, `σ = a(x) + δ t`, which the reach bounds: read at a station `n · V` no longer depends on
where along the axis a point is, and the screw turns a point and its normal together, so over the
screw's turn at one place across a generator it is a wave `A cos φ + B sin φ + C` (read at four
turns a quarter apart, and refused where they are no wave), for any pair of axes. Its two roots in a
period are the generator's points touching at σ, one where `n · V` falls through nought and one
where it rises (a branch of the face's contact); a point whose `n · V` vanishes at every instant —
the helicon's crest along its lowest line — is a root like any other, its sheet the line slid along
itself, each tooth space's flat floor. A row is the contact at one station: each face's branch from
corner to corner (or back, `rev`) and each convex corner's fan from one root there, turned the way
its two faces' `n · V` differ in sign, to the first root ahead of either face's — the next face's,
or its own face's other branch, the contact turning back. A run is grown from each face's branch
that reaches (and each fan that reaches from a root no run's fan holds, a run of the crest's corner
alone) while a fan or the face past it reaches, its shape read at the band's middle station and held
at every station of its own band — those at which a piece of it reaches and a step past them, each
end's row read clear of the reach on 128 points across each piece (a point its contact has not
there clear too), refused by name where it changes. Its two outer ends are cut where they leave the
reach (`Joint`): read inward from the end, at the first point within one boundary of the reach
grown a little (its top or bottom, its cylinder or its hole's: the one every station's end stands
past, keeping least), all of the piece cut off past it and so outside the reach, wherever the rail
it runs from stands; a contact lost short of the end is no sheet there, the first point it has past
the boundary; where all it has stands past, a sliver of `KEEP` beside the rail is kept, so the cut
runs on as the piece leaves the reach; where no boundary does, the piece's own end, outside the
reach at every station. Every row stays within the thread's reach of its axis (σ fixed): no sheet
runs off. A tooth space spanning more than a pitch about the observer's axis, its turns read at its
sheets' points within the reach (the helicon's, 2.65 pitches, its teeth come to a point), is
trimmed within the sector a pitch wide about its middle with every copy whose turns, half its span
and the most any two neighbours of the grid they are read on turn apart past, come within the
sector (three for the helicon, the next a sixth of a pitch clear), cut from the blank's
sector and patterned round; every copy at once only where those would be all of them. The worm
wheel, whose crest touches at the one station x = 0 over its whole face (its throat), is charted by
the turn (its slices): neither chart is the other's special case. **The helicon is built**
(`the_helicon_face_gear_is_hobbed_whole_by_its_worm`, 4.5 s in the test profile: its volume
18610.42247, cadrs's within 8e-9, 333 faces, thirty tooth spaces of eleven), and its family across
module, pitch radius, addendum, dedendum, pressure angle, hand, teeth, the worm's offset, height and
ends and the ring's radii and heights, each held to its definition read point by point
(`swept_helicon::the_helicon_family_is_hobbed_across_its_parameters`, slow tier); a drawing whose
contact changes shape across its stations within the reach — a corner's fan closing and opening the
other way as the worm's tip undercuts the flank, a fan's first root ahead another's, a face's
contact folding at a corner — is refused by name, never built wrong. The helicon's volume made apart
from the build: cadrs's
18610.42262365402, and a Monte Carlo of the definition (each point's search over the roll marched
by steps its violation over a bound on its rate allows), 18610.72 ± 0.46 over nine million jittered
points, 1.6e-5 from cadrs's; the definition is in the test tree (`swept_generated::helicon_removed`,
`the_helicons_volume_by_its_definition_is_cadrss`, slow tier). brep-bench's
`worm-wheel-hobbed-by-its-worm` is built (`the_worm_wheel_is_hobbed_whole_by_its_worm`, 9 s in the
test profile: its volume and area cadrs's within 1.8e-9 and 3.1e-9, its 182 faces), built and
written as STEP in 1.6 s on four cores, 12.7 MB (29 s and 108 MB before membership read a point's
side by its nearest feature and the sheets were charted by slices on sites halved where they miss;
278 s trimming the thirty copies at once, nearly all of it membership over the thirty-turn roll);
`a_tooth_spaces_sheets_are_charted_by_slices_on_sites_halved_where_they_miss` holds its tooth
space's five sheets to some 3 000 poles.
**A smooth tool cutting a blank under a motion that comes back to itself turned
(`brep::swept::smooth`, the smooth road, #1068):** asked by `closed::k2` where every other road
refuses a curved tool (`Unbuilt::Curved`): a tool with a face no plane, a motion periodic up to a
turn about the observer's axis (`smooth::periodic`), and a blank seen from that turn. The tool is
read as smooth groups of faces and the chains of its sharp edges between them (`Smooth::read`); its
contact at an instant is curves on the groups and stretches of the chains, each root of a group's
`n · v` on a chain the end of one curve and one stretch; tracked over the roll (`Lives`), a period
on each piece is the one a turn along the tool. **A life runs on through a period's end in the
order it was held** (`Lives::turned`, `Lives::walked`): a piece carried onto one held from the other
end — a curve the reading held the other way, a stretch whose two roots passed through each other
on the way — is that one walked back, not let go. **A root is sought no farther than half way to
its group's neighbours on its chain** (`Smooth::root_between`): one run off the chain or met another
is lost, not taken for its neighbour; two of one group closed on one root lose the one that jumped,
and a sign change of one group's `n · v` that no held root accounts for loses that group's roots
near it, never the other group's. **A root run off its chain's end goes over the vertex there**
(`Smooth::passed`, #1104): the contact of a group is a curve on its faces, and where its end comes to
a corner of the group's boundary it goes on along the group's next edge there — a flank's off its
crest's edge onto the one the worm's end face cuts it by — so the root is held on that chain from
there, the stretch it ended ending at its chain's tip; at the instant it stands on the vertex, to
the rounding, it is the vertex. **The pieces of a period are linked from both its ends** (`Lives`): one
the tracking ahead lost is what the tracking behind carries there. **A run is chosen at the turn that
follows the most of it within the reach** (`chosen`): along a tapered tool the contact's paths come
apart and join the other way, so a piece stands in other company at one turn than at another; a
piece whose life ends beyond the reach has no wall there (`Folding::Gone`), one whose life ends within
it is refused. **A piece is near the reach where any point of it is** (`Smooth::reaching`), read no
farther apart than half the margin read past the reach: a corner of a stretch within the ring
between two points read ended its walls open in the blank. **A curve's point lost from where it
stood is sought from its neighbour** (`Smooth::threaded`): the seven points a contact curve is held
by are each sought from where the station had them, then by a walk from the curve's end, then from
the nearest of them found; only a curve no way runs along is refused (a worm offset 29 mm, one
point of seven lost at an instant between two stations). Gates:
`swept_smooth::a_contact_curve_is_followed_at_any_instant_between_two_stations`,
`…::a_root_goes_over_a_vertex_of_the_tool_onto_its_groups_next_edge`,
`…::a_piece_is_followed_through_the_instant_its_root_is_on_a_vertex`,
`…::a_piece_with_any_point_within_the_reach_is_read_as_reaching_it`, and whole, against the
definition, `…::spiroids_off_the_nominal_are_hobbed_as_they_are_defined` (slow tier).
**A stretch is walked by its length along its chain**
(`Smooth::arc`), smooth across the chain's vertices where the speed of the edges' own fractions
jumps. Gates: `swept_smooth::a_life_runs_on_through_a_periods_end_walked_back_where_it_comes_back_turned`,
`…::a_root_is_sought_no_farther_than_half_way_to_its_neighbours`,
`…::a_stretch_is_walked_by_its_length_smooth_across_its_chains_vertices`. Each run of pieces is cut where the contact changes
shape — a fold entering a curve, or the pieces' adjacency changing (`Shape {fold, joined}`) — into
bands, a curve's wall clipped at its fold and the band past it left out where it is buried
(`Folding`), and each piece's wall fitted alone. **The fold on a curve is sought between the two
points of it either side**, not by the fraction of the way between the curve's ends (#1119,
`Smooth::clipped`, `across_chord`): false position on the chord between the two, each point the
curve's in the plane across that chord. The fraction is met twice beside an end, the curve run on
past it, and there a fold leaving the curve was lost (the spiroid's worm on 2.5° of taper, from a
fraction of 0.994 on). Gate: `swept_smooth::a_fold_is_followed_to_where_it_leaves_its_curve`. Two walls that share an edge or a corner are given
their rail, their touches, and their crossing beside the rail (`smooth::apart`, through `general`'s
`beside_rails`). Observer turns preserve radius and height. Before looking
for additional crossings, test each wall's Bézier span boxes against
the enlarged annular reach, including its slanted ends (`reaches_ring`).
If either wall misses entirely, only the given rails and corners matter.
Otherwise search both whole walls. A crossing entering the reach can be
seeded beyond it, as on the spiroid. **A branch runs on to the corner both walls share where it is born there**
(`general::ended_at_corners`): the swallowtail's crossing is born at the corner where a fold enters
a curve beside its neighbour's root, and the march stops short of it by its last step, not by the
tolerance. An end within its meeting's reach of a shared corner is that corner; one within a
sixty-fourth of the branch of it is marched on to it over both walls (`marched`, `carried`) — each
pair settled as far as Newton brings it, not stopped at the first within the tolerance, which where
the walls meet at a sine of 1e-5 stands thousands of tolerances off their meeting; a chord halved
`HALVED` times and still off its middle joins no two points of one curve
(`swept_general::a_branch_carried_where_two_walls_barely_cross_is_their_meeting`) — and where the
march finds no way — the walls tangent there only to their fit, their meeting turned back short of
the corner while they stand within the tolerance of each other all the way on — run on straight in
one wall's parameters, held at every point to both (`laid`). The way the trace runs at its end says
nothing of where the branch goes: at 0.03° its last step falls forward or straight back by a
rounding (#1104, a worm of 3.5° taper, 0.114 short). **The instant a fold enters a curve is read to
`F″`'s own rounding** (`FOLD_ROUNDING`, 1e-12 of its terms): read to 1e-9, the wall past it began
5.5e-6 from the root it shares with its neighbour, 55 tolerances. **The latent plug** (`closed::plug_cut`):
the walls of five neighbouring copies (`PLUGGED` either side) are trimmed within the ring as a plug
(`trim::Trim::plug`: the reach's own pieces held only where the sweep holds them at every point
read), the shells their kept pieces close kept (`closed_shells`), one of them (`first_shell`) turned
into the turn's `count` copies, and those cut from the blank at once and judged against the whole
sweep's membership: a shell two copies, or less than one, is refused there. **Where the copies
overlap within the ring no shell is one copy's** (#1104: a face gear's teeth cut to points, one
space's flank crossing the next's, the plug's trim left with no closed shell): the sweep is cut from
one sector of the blank instead, a pitch wide from the middle of a copy's turns, the walls of every
copy that comes into it trimmed together (`generated::Across`, `closed::sector_cut`) and that
patterned round — only where the turn keeps the blank, and the plug's refusal said where the sector
does not build either; gate `swept_smooth::spiroids_off_the_nominal_are_hobbed_as_they_are_defined`
(27 teeth, and an offset of 32). **A piece proved off the
boundary at a point of it, nearer the boundary than a witness stands, is off it** (`trim::trim`'s
`sided`): the proof (`Swept::beyond`, or inside an end pose) is sound at any bar, a hair's reading
is not where another wall stands nearer than the hair (the spiroid's flank wall past its crossing
with its neighbour's, 0.006 from it, read as the boundary a hair of 0.04 to either side at every
point but the one proved inside the sweep); where the proved point stands clear of the boundary by
`CLEAR` hairs the piece is a witness, as before, and its missing meeting completed. **A side inside
the tool posed at an end of the roll is in the sweep, read exactly** (`trim::trim`'s `sides`): each
side's point, a hair off, is classified against the end poses first, and where the sampled reading
does not settle there it is read again nearer by quarters, down to a hundred tolerances, in the end
poses alone. The tool may be thinner than the hair: the tapered thread's crest by its end plane is
6e-3 across, so a hair behind a piece of its cone at the start of the roll passes through it and out,
and the sampled reading, within its sag of the tool there, never settles (the thread's half radian,
refused there before, now reads every piece). **A side stuck near the tool at an instant is read exactly in the tool
posed there**: membership that does not settle says the instant it stood within its sag of the tool
at, and the side's point is classified in the tool posed at that instant and at instants beside it,
a thousandth of the roll either way; inside at one, it is in the sweep (the thread's whole turn: a
sliver of a fan by its chain's end vertex, within 0.01 of the tool's corner at the instant the chain
passed, three of the tool's faces within the mesh's sag a hair ahead of it). **Membership within its sag of the tool is read exactly** (`member::Solid::near_exact`): where the
reading by the mesh does not settle, it is read again, and where it comes within twice the mesh's
sag of the tool at an instant, the point (taken into the tool's frame at that instant) is measured
against the tool's exact B-rep (`Located::signed_near`), the stretch's bar four tolerances of it in
place of the sag. The mesh settles only where it stands clear of the boundary by its sag, where
the exact reading agrees, so the B-rep is read only where it says more (every stretch near the tool
read exactly cost the thread's whole turn 1 850 core-seconds of membership, 8 by the mesh alone). **A side is read within half the gap to the nearest
other sheet** (`trim::trim`'s `within_gap`): a piece's hair is the trim's, unless another candidate's
face (not of the piece's own surface) stands nearer a point than that, its foot in its face: then
half that distance; and a point another sheet stands within two hundred tolerances of is read only
where no other point of its piece stands clear of every sheet (a ring's wall lying on the torus
posed at an end over the whole of a piece is read there as before). A hair wider than the gap reads
the side of the sheet beyond, not the piece's: the thread's whole turn has a wall 4–6e-3 from the
start pose's flank, and a hair of 0.023 behind the flank read past the wall, the flank called
boundary where it lies inside the sweep and the boundary left open along its line edge; and the
wall of the flank's group touches the end pose's flank along its rim there, 1.5e-8 from it a
thousandth of the roll before, where any hair reads past it. **The strip road's candidates are given
every meeting of theirs, even where it is none** (`strips::given`): a wall's rails on its sides'
fans where they lie on them (a strip's contact followed past its faces' reach has its rail run off
the chain's end: the thread's whole turn had a rail 0.63 off its fan laid on the fan as an edge,
cutting off a buried piece the trim kept), its rails on its ends' chains, two fans' corner and a sheet's rim on the faces posed where it is carried from, by
construction; every other meeting of a sheet with another candidate's face is its cuts
(`cuts::cuts`), the longer traced of the two sides of a pair; every pair of faces of two candidates
with no cut and no rail between them is given no curve, which the arrangement takes as their whole
meeting and does not search (the thread's whole turn searched 22 pairs of its end poses' flanks and
its sheets for 160 core-seconds, finding nothing). Every wall within reach of the tool is built: which
of its stretches bound is the cuts' and the trim's to say, not a reading of its rate ahead of them.
**A strip-road piece is kept where its points are not buried** (`trim::Trim::by_burial`, #880 N4):
its cuts given, a piece lies wholly on one side of each, so it is read at up to three of its points
by the sweep's adaptive depth search — off the boundary where the tool comes no nearer it than `ON_CURVE` tolerances (an
instant holds it inside by more, or none reaches it: each point of the sweep's boundary lies on the
tool at some instant), else the boundary, facing the way the tool's own distance falls `CUT_DEPTH` tolerances
either way along the piece's normal, carried into the tool's frame at the instant that holds it
nearest — and held to one reading at all of them, or refused with the two that part it (a meeting
the trim was not given). No membership is read: a hair either side of a wall's piece read the sweep
over the whole roll where the wall slides along itself, up to 62 s a piece and 520 core-seconds of
the thread's whole turn, where its burial reads 2.7.

**Time seams in the finished cut** (`swept::bands`). After cutting the repeated
plug from the blank, judge membership on the original, tightly bounded
patches. Two consecutive bands of the same contact can form one face.
Only the cutter's polynomial sheets qualify.
Their single loops must share one rim, traversed in opposite directions,
with matching linear parameter traces at the end and start of the two
bands. Check agreement of their normals at 17 sites on that rim to 1e−5.
Insert knots along u so both boundary rows have the same basis. Require
every corresponding pair of poles to agree within the working tolerance.
Average those pairs and concatenate the two nets in v at a knot of
multiplicity dv (`Net::joined_v`). Nonnegative basis functions summing to
one bound each surface's movement by half the tolerance. Keep the other
space curves and translate the second band's parameter traces. Retain the
ordinary cut if the joined shell fails its checks.

On brep-bench's `spiroid-face-gear-hobbed-by-its-worm` (a tapered single-start
worm hobbing a cone-faced gear of 30 teeth), four walls per tooth absorb
six time seams, reducing 365 faces to 185. The wall cut by a genuine
intersection remains split. The slow gate
`swept_fitted::automatic_gear_cut_agrees_with_polar_integration` checks the
internal knots and the generating faces, then repeats the membership test
on the joined gear. The three placements of the worm's own seams must
give volumes agreeing within 1e−10 relative in
`swept_smooth::the_spiroids_face_gear_is_hobbed_whole_however_its_worms_faces_are_parted`
(slow tier). The contact is read and tracked in
`swept_smooth::a_smooth_tools_contact_at_an_instant_is_curves_and_stretches_root_to_root` and
`…_comes_back_a_turn_along_after_a_period`. **A
ring's fold pair born partway**
(`brep::swept::rings`): a pair narrower than its band read by its least `s''` along the band, on the
curve's own branch; the roll cut where the contact changes shape (`rings::changes`), each stretch
fitted alone, its tubes sewn across the cuts and trimmed; a sheet refused as folding only where it
turns over. The stretches are sewn row by row (`sew::sewn_open`): a vertex merged only with other
stretches' vertices on its own row, a row's rim cut only at that row's vertices — beside a
swallowtail's point a stretch two-hundredths of a radian wide has its two rows within the tolerance
of one another. A row is the cut it sews (#942 F3, by construction): `across` names which cut's row
a face's parameters lie on, and the two stretches either side of a cut, fitted half the roll's grain
clear of it (`closed::grain`; a billionth of the roll before #942 F6), have one row there — told apart by their parameters' values, 6.3e-9 of the roll
apart beside the half turn's cut, no vertex of one was merged with the other's, nothing was sewn,
and each stretch's row, lying along the next stretch's sheet, was searched for where it met it
and not proved (gated with no sweep by
`brep::two_stretches_of_a_sheet_fitted_either_side_of_a_cut_are_sewn_along_it_as_one_row`, and on
the half turn's own sheets by
`swept_rings::the_half_turns_stretches_are_sewn_across_its_cut_into_one_tube_a_contact_curve`).
A double curve's preimage on a tube is unwrapped along it before the swallowtail's tail above it is
read (#942 F6), as it already was where it is cut at the seams between faces. One crossing the seam
where the tube's faces close round, read in `[0, pieces)`, ran from one end of the tube to the other:
all but a sliver of the thin torus's middle stretch was dropped as tail, and its tube was sewn into
two candidates where it is one
(`swept_rings::a_double_curve_crossing_its_tubes_seam_bounds_a_tail_beside_it_not_the_whole_tube`,
slow tier). `closed::ring_entered` is what the road enters before it trims: the tool posed at either
end, the sheets sewn, their meetings given.
**A double curve's end inside a face is the tube's own vertex** (#942 T1d-tori,
`rings::split_chords`, by construction): where a double curve's preimage reaches the roll's end on
one leaf, at the rim touching the tool, its other preimage ends where the leaf it passes through
crosses the tool — a chord ending on another inside the face's square. That end stays where it is
and the crossing is cut at it; a trace's end, placed only to its step, is put on the chord it ends
on, as before. Put on the crossing's polyline instead, the thin torus's double curve ended 1e-6
(3.5 tolerances) from the rim's corner it is, two vertices of the tube on the tool, and the
touching rim lay in the tool's face as a slit, its piece read as the boundary on one side and
buried on the other (`swept_rings::a_double_curve_ending_on_a_tubes_crossing_with_the_tool_is_one_vertex_with_it`,
slow tier). **A grid seed is a root** (`boolean::grid_seeds`): each grid line's change of sign in
the other surface's signed distance is halved until it stands within the tolerance of nought, and
seeds nothing where it does not come to it — a jump, the other's nearest foot leaping across (the
thin torus's "two tubes meet at 0.00°" was seeded 0.03, the tube's diameter, off the other tube,
its distance read across a net's seam where its inverse fell on a far corner of the net).
**A double curve traced from a row's seed is joined to its swallowtail point** (#942 T1d-tori,
`rings::joined`, `Fitted::ends`): beside the point the curve's two leaves stand within the
tolerance of one another over a band (the thin torus's tail covered less than the tolerance deep
some 2e-3 of the roll about its points), so the curve is fixed there to the tolerance alone; marched
toward the pair, the thin torus's preimages slid onto a fold's inner leaf 2e-3 short of its points
(read by `depth::cover`: `s''` below nought, then covered by nothing) and the roll was cut at false
apexes 1.3e-3 short. The swallowtail points are sought in every stretch, and a pair of the march
within its parting of one is joined to it along the swallowtail's normal form — along the kernel
linearly, across it quadratically — where every point of the join stands within the tolerance of
its partner and on an outer leaf. Every point of both thin curves then agrees with the far cover
to 1.7e-8 (tolerance 3e-7), and the roll is cut at the true points, 0.8371692 and 1.1404747. Built
outward from the point instead and stepped by arclength (the pairs `(θ₁, t₁, θ₂, t₂)` continued),
the march settled among pairs mirrored across the fold, missing one another by the cube of their
parting, within any residual the tolerance allows. **A tube's tail is read from the depth**: a place
is tail where an instant other than its own covers it deeper than its fit (`depth::cover`), not above
the curve over its first preimage's angle, which the joined curve turns back over.
**`tumbling-torus-thin`, not yet built** (after the join): refused on the row sewn at its first
pair's birth (near `(3.9578, 1.5333, 1.6132)`, face `(2, 6)` of the dump), beside where the second
preimage, dipping below the row into the stretch before, comes back across it. Before the join:
past both, its trim is refused beside the swallowtail
point where its fold pair is born (near `(3.961, 1.480, 1.663)`). The roll is cut there twice,
where `changes` sees the pair (0.8356864) and at the double curve's swallowtail point (0.8358228),
and the double curve's preimage on the tube dips between them to 0.835783, so a stretch 1.4e-4 of
the roll wide holds a chord of it; the tail it bounds stands within the tolerance of the boundary
(the sweep's depth there 2.5e-8 to 2.5e-7, the tolerance 3e-7), so membership reads the pieces
there, a ten-thousandth wide, both ways. Which of the three is the swallowtail point is the
question left: the fold pair's birth, its double curve's lowest point and the meeting of its
preimages are one point of the sheet.
A curve a tube is cut along where it crosses the tool at an end pose carries, as its pcurve, the
places on the face it was traced through and the meeting's own point settled between each two, each
at the curve's own parameter there — the coarsest cubic through every so many whose image holds the
curve's bar, a quarter of the tolerance, at each and at 64 places along it — and is inverted onto
the face only where none holds (#942 F3, by construction: beside a fold pair's birth the leaf folds
back on itself within 2e-4, and the half turn's cut, inverted from the line between its ends,
landed on the other fold; gated in
`swept_rings::the_half_turns_stretches_are_sewn_across_its_cut_into_one_tube_a_contact_curve`).
A trace of a face's meeting with the tool of no length — its points all at one place on the
face's square, within `ON_SIDE` — bounds nothing and is no chord; one along a side is kept, a rim
lying on the tool (#942 F6: the near-orthogonal tori's, two points 2.4e-13 apart on the rim where a
crossing ends, put two chords' ends at one place; `swept_rings::a_trace_of_no_length_bounds_nothing`),
nor is one its ends' places put at one place when they are snapped to the seams.
**A given curve a face holds as several edges is laid as each** (#942 T1d-tori, `boolean`'s
`edges_that_are`): F3's class B rule lays a given curve that is a face's own edge as that edge, and
a face may hold one curve as several, cut where another meeting reaches it — the full turn's tube
held its row at the start, the rim it touches the start torus along, as two edges, the end pose's
chord between them where the tool posed at the end holds the tube beside it. The first alone laid,
the start torus was parted along half its rim, and a piece of it reached round the other half from
the side the tool trails to the side it leads, refused as read both ways (gated with no sweep by
`arrangement::a_given_curve_a_face_holds_as_two_edges_is_laid_as_both`). **A place above a double curve that lies below the stretch there is tail only where a pose
holds it** (#942 T1d-tori, `Ring::held`, read with the tail over the angle below): a curve that dips
into the stretch before and comes back across the tube's seam has every place of the stretch at the
angles between above it, and a tail ends where its curve meets the tool at an end pose — so such a
place is tail where a pose holds it more than the tolerance deep (read off the ring's exact signed
distance, best first over the roll as membership reads; a sheet on the boundary stands within its
fit, a tenth of the tolerance, of it). The full turn's last stretch kept a face between its double
curve and the seam, 3e-3 inside the sweep, its crossing of the tool at the end hung open on the
seam; taken whole, the column dropped the corners above the end pose's chord, which stand on the
boundary to 1e-8; and a probe proved inside taken alone, with no curve below it, dropped a region of
the tumbling torus's tube that another tube's sweep covers over part of it only, its solid then
wrong at a point.
**A double curve's end stays where it is**
(`rings::split_chords`): it ends where one leaf reaches the end of the roll, on the tool posed
there, so on the other leaf's meeting with that tool, which is cut there; put on that trace's
polyline, the full turn's stood 2.4e-6 inside the end torus, two tolerances from the same point on
the leaf whose rim it is, and the two never met.
**A fold pair's double curve is built from its swallowtail point** (#942 T1d-tori,
`rings::swallowtails`, `rings::double_curve_from_apex`): where a pair is born at an instant its two
folds are the branches of one curve of `(θ, t)`, `s'' = 0`, tangent at the birth to the instant's own
contact, whose rate `Σ_θ` is no kernel of the sheet's — so the birth is an ordinary point of a
cuspidal edge, and no double curve begins there. One begins where a fold runs along the kernel of the
sheet's rates, `k = (−Σ_θ · Σ_t / |Σ_θ|², 1)` read where `Σ_θ` and `Σ_t` are one way: the swallowtail
point, where `∇s'' · k` passes nought along a branch (the half turn's left fold 0.0072 of the roll
after its birth at 1.4766, the kernel's `dθ/dt` −2.06; a coverage of the leaf — each point's least
signed distance from the ring over the roll — put the double curve's bottom there, and its other
preimage running back across the cut into the stretch before, to 1.463). The rows' search finds no
pair there: one preimage lies in the stretch before the cut, which the stretch's net does not reach,
and beside the point both lie within the bridge. So each branch is read at the stretch's ends and
halved to the rounding, and the curve built outward from the point: its first pair from the
swallowtail's normal form — the preimages `(x, ±τ)` along the kernel with `x = −2τ²`, the folds at
`x = −6τ²` — settled by Newton's method at `θ ∓ s`, `s` halved from half the double curve's greatest
step until the chord from the point sags within the tolerance; then marched out, the point itself
on the curve between its preimages. Away from a pair, a pair whose preimages have met or crossed
within the least step is none (beside the point the march slid onto the pair of no distance every
point of the sheet is, and ran along the sheet), nor, on a curve built from its swallowtail point,
one whose second preimage comes back over the angle (beside the half turn's point, where the two
sheets cross at an angle of the pair's width, the pair settled within its residual 1e-6 of the
angle back; a curve traced from a row's seed is not yet held so, the turned torus's coming back
over its angle); and where the last pair alone does not settle the next it is sought from the line
through the last two, the point the first of them. Not yet in place
of the rows' seeds, which are traced toward the point as before: beside the thin torus's second
pair, born 1.2e-3 of the roll before its swallowtail point, the first preimage's angle turns back
within 2e-4 of it, and the curve, stepped by that angle, is no graph over it there. **The tail is
above the curve over the angle round the axis**, the place's angle read round the tool's axis where
it stands at its roll, against the whole curve: it is traced a graph over its first preimage's angle,
not over `u`, which the faces' seams shear as the pieces they share move (the half turn's curve
between its birth and its swallowtail point ran back over `u`, and the tail beside it was kept), nor
over the stretch's part of it alone, past whose ends it runs on (a piece of the tail beyond the part
in the stretch between the cut and the point was kept). *Found, not yet fixed:* a tube's seam edge
is shared by the faces either side keyed by its lower place alone, so where one face walks the seam
to a place the other does not have — the half turn's end pose meets its sheet along a seam 3.3e-5 of
the roll from its corner, a trace of a face's lying along the seam — the two are given one edge for
two stretches of it, and the stretch's tube enters with a loop broken there. Laid instead as edges
between each two places, the trace along the seam the seam's own, the ring along a spline's end-pose
meetings, given as curves of their own, lay along the seam's edges twice and its arrangement did not
close: the fix gives a trace along a seam as the seam's own curve.
**Every threshold the roads under any motion read is the tolerance's, a feature size's, or the
rounding's** (#942 F6), none a number of its own:
- *the rounding* — a value read by cancellation is nought where half its digits are its rounding's,
  `HALF_READ = √ε` of its scale: a meridian's normal velocity (a meridian touched whole, read in
  closed form), a narrow pair's least `s''`, a root's jump at a piece's end, a fit row's area
  element; `G` is carried, not divided, within `ε^(1/(order+2))` of a rim it touches to `order`,
  where what its division leaves to the rounding is what carrying it on straight leaves of its
  curvature;
- *the tolerance* — the roll's grain, over which no corner of the tool moves it (`closed::grain`):
  two shape changes nearer than it are one instant, and a ring's stretches are fitted half of it
  clear of a cut, their rows so within the tolerance and sewn as one, a row read within twice that; a
  double curve stepped so its own chord sags within it at its middle, halved from at most the angle
  over which the meridian's chord sags it (`√(8 tol / r)`) down to the angle over which the meridian
  moves it (`tol / r`, nearer two points are one) — at `√(8 tol / r)` alone the turned and the thin
  tori's double curves were traced too coarsely and their trims refused an edge against a face — a
  far apex within the step it stopped at either side, a seed on a traced curve where its point
  stands within twice it of the curve's polyline; a tube's own branch within it of its net; seeds off a rail and on a traced
  branch, within twice it; two corners at an instant one within the fit's exactness;
- *the normal form and the trace's step* — a narrow pair's crossing sought from the bridge's ends,
  its preimages within `√3 − 1` of the bridge's half-width past them (`θ³ − 3h²θ` crosses at
  `±√3 h`); a double curve's first pair from its swallowtail point either way along the kernel, at
  half its greatest step and halved by its own chord's sag; a pair whose preimages stand within
  its least step one point; a swallowtail point's rates read by central differences at `ε^(1/3)` of
  the angle and of the roll, where their rounding and their truncation balance; a chord's end within a trace's step (`MET_STEP`) of another chord ends on it, and two
  traces whose ends stand that near are one chord;
- *the structure* — a side of a face's square is straight, its way its own; a halving stops where
  its middle stands between its ends; a face's characteristic line read as far as the face's reach;
  feet within the slack of a line make no circle; the end pose a stuck instant is nearer is the one
  that holds it, and the way the tool's point moves there is the motion's own velocity (no step);
  every trim's hair is #880 Q1b's one rule (`closed::road_trim`), which the roads under any motion had
  copied. (The screw's domain's room, a twentieth of its extent, and the trim's grown box's, a
  tenth, are #806's and E1's, older than these roads, and stand. The domain's room decides how long
  a screwed sweep takes — the fine thread with sharp crests 24 s at a twentieth, 70 s at the tool's
  size, 118 s at the box's own extent — and no longer whether its solid is right: the drum screwed a
  short lead through most of a turn, wrong at a tenth, the tool's size or the extent while the
  complex read tied faces a thousandth of the box in, is right at a twentieth, a tenth and half the
  extent since it reads them nearest first, `brep.md`'s A1.)
**The tool at the roll's two ends is met where both bound the sweep** (#942 T1d-tori,
`depth::ends_met`): over a full turn the end pose's tool stands beside the start's and meets it.
Most of that meeting is buried, one tool or both covered by the instants between (where their tubes
touch: no cut is needed there). Along two arcs, each some 0.02 long, both are uncovered except by
one another, and no edge crosses those arcs, so the trim's search missed them. Read under the depth
(`cover`), an arc on the boundary ends where its cover changes hands, at a corner on a seam the road
gives on one pose (a tube's trace with it, its rim) where the other pose's signed distance changes
sign. So the corners are found along the given seams by a certified march (steps no longer than
the larger of that distance and the tolerance) and kept where neither pose is covered there by more
than the tolerance. The meeting is traced through each corner (`meeting::through`, within a box about it grown until
the branch through it reaches another corner on each side where it is uncovered), each point
settled on both surfaces by alternating feet; a corner whose branch is not read gives nothing (the
torus turned across a block: a zero-set search there asked four million cells for 30 s). It is cut at the corners, and each
stretch whose middle neither pose covers is given (gated in
`swept_rings::the_full_turns_end_poses_meet_uncovered_along_two_short_arcs_given`). A witness's
missing meeting is completed at no crossing that membership proves the sweep holds or leaves
(`trim::completed`): there it is buried and bounds nothing. Before this, the full turn's tori were
given a meeting traced through where their tubes touch, and its trim was refused across the instants
after the start.
**The torus turned whole** (#942, built below; the history of its refusals kept): the tumbling tori
fit, are cut and sewn into one tube a contact curve, and were refused past the meetings their sewing
settles — where its two end poses' tori meet (#942 T1d-tori: past its start and end tori's pieces,
above, the boundary left open along the start torus's seam circle beside a piece the end torus
crosses): over a full turn the end pose is
the start turned 0.75π about a line parallel to the torus's axis, two congruent tori in one plane
whose tubes touch at two points beside each place their core circles cross. Their meeting is given
where it bounds the sweep (above). The start torus's uncovered island at angles (2.745, −0.887)
lies between the two strands, 0.13–0.16 deep, that the tube near the end (`t` 3.03–3.13) covers,
bounded by that tube's trace with the start pose, the arc above, and the start pose's rim. That
trace crosses the rim at `(2.5497, 3.1166, −0.1932)`, both curves edges of the one tube; the
arrangement now cuts them there (`boolean`'s `given_crossings`, brep.md), where the island's piece
reached round the rim's end to the start torus's seam. The trim is refused next along the rim
past that crossing, `(2.5295, 3.0460, −0.1999)`, buried (membership the same 0.05 either way along
each axis): the tube's piece beside it is kept, mixed — the boundary beyond and what the tube late
in the roll covers — since the tube's crossing with itself over a whole turn, no fold pair's double
curve, is not cut into it; it leaves the rim at that crossing, and a seam read from the depth
(`depth::seams` over the tube's early sheet, seeded there) is what would cut it. That crossing is
read (`depth::passed_back`): each end row where its far cover changes sign, the cover's boundary
traced through there with no search (`depth::seams_through`), the runs an instant inside the roll
covers kept and ended at their corners where the covering instant reaches the roll's end
(`depth::corner`), each with its partner on the covering sheet, as a double curve is laid
(`swept_rings::the_full_turns_tube_passing_back_over_its_start_is_read_from_the_start_row`; 29 s,
nearly all of it one long run). It is entered (`closed::ring_entered`), cut into the stretches
with the double curves: the start torus closes, and the run on the end tube's row at θ 0.48–1.17
(covered by the tube at τ ≈ −1.94…−2.09) has its partner end on the end torus's trace across the
mid-roll tube, a closed curve inside a face. **A closed trace inside a face is read through a place
the caller knows** (`rings::traces`' seeds): where a curve cut into the face ends inside it on the
tool, settled onto the zero set and traced round until it closes on it. **A component of a face's
chords touching no side is a hole** (`rings::with_holes`, `loops_of_square`): the planar graph's
walks go round each piece with it on their left, so such a component is walked once clockwise
round its outside, and that walk is given as an inner loop to the least counter-clockwise piece
holding it; a piece touching no side is judged just left of its longest chord's middle (gated in
`swept_rings::a_closed_chord_inside_a_faces_square_is_a_hole_in_the_piece_about_it` and
`the_full_turns_tube_is_holed_where_the_end_torus_crosses_it`: the end torus's loop and the
partner's chord bound the hole, the loop's inside and what the late tube covers beside it dropped).
**The full turn is then built** (`swept_rings::the_full_turn_is_built_closed`: 35 faces, volume
23.6738854, cadrs's 23.6739, held to membership), past two last refusals at the double curve that
begins at the swallowtail point where the road parts the roll (2.2318). Its join to the point
(`rings::joined`) is laid in chords doubled until each leaf's chord straight in its own `(θ, t)` —
what a tube's face draws between two of the curve's points — stands at its middle within the
tolerance of the curve's own middle: across the kernel each preimage is the parabola `x = −2τ²`
and the leaves bend opposite ways, so their drawings parted by 3.8e-4 beside the point (3 chords
then, 24 now). And the stretch below the cut's drawing, merged by the arrangement into the face
above it, keeps that face's own pcurve carried onto it (`brep.md`, `carried_pcurve`): inverted,
it landed on the leaf past the fold, 1.3e-5 off at 5/8 of it. It is built wherever either end
pose's seam stands (`swept_rings::the_full_turn_is_built_wherever_its_end_poses_seams_stand`: each
torus turned to eight seams, each built, checked and its volume the one within the tolerance's
worth), and with its observer's origin moved by an ulp (the volume within 3e-9) or by 1e-6
(`ring_profile full-at`); each face's deepest inner place is covered by no other instant beyond the
tolerance (`the_full_turn_is_built_closed`). (The refusal named the start torus's piece, the tube tangent to it along the rim: a point a hair
across on the torus read as on the kept tube. A point read across an open edge is now on a kept face
where a face of the solid on its own candidate's surface holds it, `trim`'s `missing_across`; the
refusal names the early tube's mixed piece.) The island's read point is uncovered, 0.122 clear
of the end pose; the thin one beside the swallowtail point where its fold pair is born
(above: its two tubes' meeting at under a hundredth of a degree was a seed off the other tube, no
root). (The half turn, refused here where the trim found the boundary open 8e-4 from its
swallowtail point, is built: its pair parted at the point, below.) A double curve's
points are placed on a stretch by the seams' angles of the stretch's own net (`rings::cut_along`),
not by an instant read for each (#942 F4: the turned torus refused in 32 s where it took 106, 74 of
them reading instants; the thin one in 58 s where it took over forty minutes); what is left is the
shape changes found (6.6 s) and, in the trim's Boolean, its fitted tubes' edges read against their
faces (693 searches, 81 s of the cores' time). **A ring along a spline** (the whole meridian touched at every instant, `rings::root`
in closed form there) closes its sheets — a bridge holding the join its label turns over at, a
trace leaving beside a corner ending at a nearer crossing, a cap both faces of a seam trace into one
corner dropped, a chord refined by the meeting's own points where its cubic strays — and its tubes
are arranged with the torus at both ends (#942 T1d-ring, at the bench's tolerance:
`swept_rings::a_rings_tubes_beside_its_whole_touched_meridians_are_arranged_with_it_at_both_ends`).
**A boundary read from the depth enters as a seam** (#942, `swept::depth::{Covered,seams,Seam}`):
`depth::Covered` is the far cover's depth over a ring's sheet in its `(θ, t)` on one contact — not
defined where the sheet folds away, its neighbours hold it or nothing else covers it — with its
gradient by the envelope theorem (the tool's normal at the covering instant against the sheet's
rates; differences at `zero_set`'s half digits read the sheet's root's noise), and `depth::seams`
traces its zero set over a box with `zero_set::trace` from the caller's seeds (events it knows),
each piece's chords held to the tolerance in space by pulling every chord's middle onto it (beside a
swallowtail point the sheet's rates are nearly one way, and a first-order distance through the
inverse metric took a chord 3.6e-5 off as near), a piece traced twice from a seed dropped, a cell
left unresolved refused. Each `Seam` carries its sheet's points `(θ, t, σ)` and the covering
instant's preimages `(θ′, τ, σ′)` where `τ` is inside the roll — `Seam::curves` in the form
`rings::cut_along` lays a double curve's, so a caller pushes them among the curves cut into the
stretches. On the half turn it traces the double curve from the cut where the pair is born to where
the end pose covers it, one piece rim to rim, each partner point covered at its own point's instant
(`swept_depth::the_cover_s_boundary_traced_from_the_depth_is_the_half_turn_s_double_curve`, 4 s).
The half turn's refusal was no missing seam: the cut is where the pair's least `s''` passes nought,
to 3e-7 of the roll; the band its far cover holds deeper than the tolerance before the cut is
bounded by the double curve; and from its swallowtail point to where it crosses the cut the double
curve stood 0.2e-6 to 3.03e-6 from the cut's contact in space (the tolerance 3.2e-6), so the
arrangement cut the cut's edge at the swallowtail point and left edges used four to six times.
**A fold pair born partway is parted at its swallowtail point, not its birth** (#942 T1d-tori,
`closed::ring_fitted`, `rings::fitted_unborn`): the birth's row is a construction line, the double
curve geometry, and the line is moved off it. Where the stretch holding a swallowtail point begins at
the cut where its pair is born (the stretch before has fewer bridges), the two are fitted as one up to
the point, the pair read as not yet born — the stretch's pieces those at its start, and an instant
whose shape is not theirs read with no narrow pair put in, one touching piece across the bridge,
the folds check passing over the newborn pair's bridge as over any bridge — and the rest as one from
the point; the row there crosses the double curve only where it ends. The sheet over the bridge is
the sheet itself, folded back between the folds as a bridge's is, and that sliver lies wholly in the
tail above the double curve, which the trim drops: at eight rolls between the half turn's birth and
its point and 64 places across each bridge, every place between the folds (360) is held by a later
instant (to 2.3e-4 deep) and every place the tail rule keeps is held no deeper than the rounding
(`swept_depth::the_half_turns_fold_pair_bounds_nothing_the_trim_keeps_before_its_swallowtail_point`).
The fold itself, held by the instants beside its own, is 4.9e-7 to 1.6e-6 thick there (`depth_probe
sliver`), under the tolerance. Read unborn is the newborn pair alone: each curve's pair whose least
`s''` stands nearest the swallowtail point's angle (`Fitted::unborn` carries it). Every pair read so
dropped both of the thin and the full turn's second pairs' stretches, which begin past the first's
point with the first already born, and their curves no longer turned onto the start's ("T|T against
FT|T"). brep-bench's
`tumbling-torus-half-turn` is built, checked and judged as the bench calls it: 20 faces, volume
12.2377154 (cadrs 12.2377), held to membership, 8 s in the test profile
(`swept_rings::the_half_turn_is_built_closed`). A Monte Carlo count of the definition read 12.198 ±
0.021, 1.9 of its deviations below; read point by point instead (`ring_profile half-turn 90 agree`),
the solid and the definition (`Swept::member`) differ at 6 of 200 000 points of its box, none
unsettled, each within 4.7e-5 of the boundary by the ring's own depth, inside the 1e-4 sag of the
mesh the solid was read by, and both ways. **A double curve's point past a stretch's end ends its
line** (`rings::cut_along`), though the point before stood on the end: a swallowtail point stands on
its row, and a preimage leaving the stretch there and coming back across the row further on was
laid as one line with it, joined along the row — the thin torus's second preimage dips below its
point's row by up to 4.5e-3 of the roll and crosses it again 0.0316 of an angle along, standing up
to 2.3e-5 off the row's contact in space between, a lens of the sheet, and the double curve was laid
on the row's own edge. **A far cover is read from the top of its own contact's climb**
(`depth::cover`): the own contact ends where the point's distance from the tool first falls a
rounding below the greatest sample so far. Read against the sample before, a climb barely past the
rounding followed by a slow fall had no two neighbours a rounding apart, and the point was read
`Alone`: the lens the thin torus's second double curve's dip cuts off below its swallowtail point's
row climbed to 3.1e-8 against the fit's 3e-8 and is held 2.2e-6 deep 0.018 of the roll on, and was
kept as boundary where the tail above the row was dropped — the trim then refused with the dip's
edge used by one face (`swept_depth::a_far_cover_past_an_own_contact_that_barely_climbs_is_read_from_its_climbs_top`).
So read, the lens is wholly tail, bounded by the dip and the row, as the swallowtail's normal form
puts it (the double curve's parabola, `x = −2τ²`, dips three times as far below the point as the
folds', `x = −6τ²`, whose lowest is the birth: 3.46e-3 of the roll against the 1.15e-3 from birth to
point, the dip read to 1.1370). The thin's folds are thicker than the tolerance, unlike the half
turn's — held by the instants beside their own 6.3e-7 to 1.4e-6 deep at the first pair, 2.5e-7 to
8.1e-7 at the second, from an eighth of the way from birth to point up to it (`depth_probe
sliver`), against 3e-7 — but lie wholly in that tail, held by the neighbours (`Near`) or by a later
instant, so a pair read unborn still bounds nothing kept.

**A bridge's end gives way to a double curve within the arrangement's band of it** (#942 T1d-tori,
`rings::give_way`): the end is a construction line — where the contact's `s''` leaves the band a
fold is read in, at the depth of the pair's least — and the double curve is geometry, so where a
preimage comes within the arrangement's band of an end (`tolerant::ON_CURVE` tolerances, within
which it takes two curves for one), the end is not put there: over the stretch it is the preimage
itself, the face before the bridge ending on the double curve and the bridge beginning there, one
seam by construction, laid as no chord (`cut_along`). A preimage beside its swallowtail point starts
on the fold (`s''` nought) and crosses the end as `s''` climbs past the least's depth — the thin
torus's first curve's first preimage reads `s''` at 0.08 of that depth by its point, crosses it 0.036
of the roll above (at (3.96004, 1.50408, 1.64131)) and stands at three times it where the roll ends,
the normal form's 2 between; where it crosses, the sheet's rates all but one way, it ran within
8.8e-7 of the end in space (three tolerances) over 9.9e-4 of its length, its row vertex (3.96007,
1.50335, 1.64197) inside the band of that seam, and the arrangement laid the strip of the bridge's
face between the two as one edge on both faces, a pcurve 8.47e-7 off it. Each branch of each curve
(its points between swallowtail points) is read over each stretch: its points there one run that
only climbs or only falls in the roll, beside the bridge's end nearest its middle point, its
nearness each point's distance from that end's polyline. A branch within the band that spans the
stretch is the end over it, and over every other stretch it spans, so the rows the stretches are
sewn along meet; one not spanning the stretch gives no way. The end is read on the branch as a cubic
spline of its angle over the roll through the traced points (settled row by row beside the
swallowtail point the pair is ill posed — two families 1.5e-6 of an angle apart 6e-4 of the roll
above the thin's first point, the end zig-zagging 2e-6 in space, which no fit closes — and read
straight between points 5e-4 of the roll apart, the angle's second derivative 130 there, it misses
by 4e-6). On the thin the first curve's branch gives the first pair's bridge's start way over both
stretches above its point, and the second's rising branch (crossing the end 0.03 above its point)
the second pair's bridge's end over the last; the branches clear of every end (3.6 to 18 times the
depth) give none, nor does the half turn's
(`swept_rings::a_bridges_end_gives_way_to_a_double_curve_within_the_arrangements_band_of_it`). The
half turn's birth row and the thin's site A (a preimage laid along a row) are the rule's other form
— the construction line moved clear rather than put on the curve — applied to rows by hand: a row is
where a stretch's fit begins, not a seam a face's end can be moved along, so the half turn's is moved
to the swallowtail point, where it meets the curve only at its end, and a line leaving a stretch at
its row ends there. `give_way` reads bridges' ends alone; the rows keep those handlings.
`tumbling-torus-thin` is built: 28 faces, checked at the call's tolerance and judged, held to
membership, the solid and the sweep's definition agreeing at all 20 000 points of its box
(`ring_profile thin 75 agree 20000 2e-5`), its mesh within 1e-5 enclosing 0.6962961 (cadrs 0.69630;
`swept_rings::the_thin_tumbling_torus_is_built_closed` holds its mesh within 1e-4 at 0.6962402),
about two minutes in release, 19.5 s of it the Boolean (18.3 s its grid seeds). **A sheet enters with
its seams first** (`rings::seams_first`): where the arrangement takes two of a sheet's edges for one
it keeps the first (`boolean::merged`) and reads every other use as the surface's inverse of it, and
the face given way ends on the fold at the swallowtail point, where that inverse is ill posed. With
the chord on the other leaf kept, the bench's input passed the check by luck (its seam's rate in `v`
read −0.997 against its feet's −5e-6) and with the observer's origin one ulp off, or 1e-6 either way,
it was refused, a pcurve 1.2e-5 off its edge beside the second swallowtail point, its foot found on
the leaf folded back. Kept so, the seam is the face's own line and the chord's leaf, clear of the
fold, takes the inverse; all four build and check, their meshes' volumes within 1.2e-6 of one
another. With `boolean::carried_pcurve` (the full turn's: a piece merged into another edge carries
its own pcurve, not the surface's inverse) every input builds without the seams first too, but the
face given way then carries the far leaf's chord as its seam on its folded corner and
`props::volume` reads 0.054; the two together read 0.6963028 (cadrs 0.69630), the same to 1e-9 one
ulp off and in every run (three builds alike to the last digit). The check at the tolerance passed all
of these: it holds each pcurve's points on the surface, not on which leaf of a fold — a seam carried
on the far side of the fold is on the surface to the tolerance, and only the face's region in its
parameters, which the flux reads, is wrong; `agrees_over` and `ring_profile agree` read the mesh,
which follows the edges in space, and could not see it either. To refuse it the check would have to
read each loop's chart consistent along it — the area factor's sign on the face's side of each
pcurve the same as at the loop's other uses. The Boolean's 19.5 s is its grid seeds over the two
tubes' face pairs: the ring road's trim resolution is the tool's size over 32, 0.063, coarser than the tube (0.03), so
every near-boundary ball of one tube reaches the other's.

**A seam's crossing within the tolerance band of the rim is the tube's vertex** (`rings::traces`):
where a touching piece's rim meets a dipped one's the relative curvature across the rim is nought
at the vertex, and beside it the tube and the tool stand within the fit's error of one another all
along the seam between them; where along it `G` changes sign is the fit's slope across the rim
(2.7e-5 there), not the meeting's. A crossing of a seam whose seam down to the rim the tool stands
on stays within the tolerance of the tool (read at the bracketing grid's points, `F` itself, which
both faces of the seam read alike) is no crossing: the trace reaching it runs into the tube's own
vertex, as it does where the face's corner is nearer. Found 4e-4 of the roll up the seam, the
chord traced from it zigzagged 1.1e-5 off both surfaces round a sliver face laid over its
neighbour ("faces … coincide along it"). Two chords run into one vertex so (the ring's end pose,
two crossings of the torus converging on its corner) part the face as the planar graph of its
chords does (`pieces_among`), not round its square alone. **A grid's seed is a root on the other
face's patch** (`boolean::grid_seeds`, `off_patch`, `kept`'s reading): a sheet's distance along the
normal at a foot clamped to its patch has zeros of its own past the patch, and a seed laid 1.0 off
the other tube there was traced from and refused as the two meeting at 0.19°. **Refused by name**:
along a path in a plane the ring's axis lies in, its top and bottom meridians are touched whole at
every instant (`Ring::touched_whole`, `root`'s closed form: `A` and `B` nought at one angle), and
the sweep of each is a sheet of its own — the groove's floor, 1.5 below the path, where the deeper
contact curve's tube reaches 1.098 — which no contact curve's tube holds: arranged from the tubes
alone the groove and the block beside it were one cell, and the block came back whole with two
sheets in it. A meridian touched whole at two of the closed class's poses (`K2_POSES`) or more is
`Curved` at its farthest point (`ring_entered`, before anything is fitted;
`swept_rings::a_ring_carried_along_a_spline_touching_its_meridians_whole_is_refused_by_name`); an
instant alone touching one whole (an end pose) is no sheet. **What builds it, measured**: along this path the contact
is exact — the two parallels `ψ₀(t)`, `ψ₀ + π` (`s cos ψ + ωR sin ψ = 0`) and the two meridians
`θ* = ±π/2` — and on a meridian `s''` changes sign exactly where a parallel crosses it, as it does on
the parallel there, without its sheet folding: the parallel is touching on one side of the crossing
right up to the meridian (`A`), and on the other a buried sliver runs out to a true fold `d_F` past it
(0.0017 to 0.012 of a turn over the roll), past which the far leaf `B'` lies over the meridian's
canal, crossing it at 0.03° and standing up to 5.8e-8 above it until `2 d_F` (`d_c = 2 d_F` to three
digits: the section is a parabola through the crossing). So the bridge's old ends lay on the canal
only to 1e-10 – 1e-8 and parted from it near the roll's ends; the crossing itself lies on it to the
rounding. **The touching side is the sheet** (`rings`' reader, #942 T1d-ring): of a bridge holding
the join where the label turns over, the piece on the side clear of the sliver's least is touching,
its rim on the meridian the crossing, and the sliver's piece alone is dipped (`narrow` now asks a
narrow pair's bridge to share its neighbours' branch). **The meridian's touching half is a sheet of
its own** (`rings::Strip`, `fitted`'s `strips`): the arc between the two tubes' crossings on the
side where its `s''` stands above nought, read at each roll (`Ring::touched_near`, the arc's roots a
hair off the meridian, as the tubes read their seams), fitted as a tube is, its sides the tubes'
seams within the fits
(`swept_rings::a_whole_touched_meridians_touching_half_is_a_sheet_between_the_tubes_seams`). Entered
(`rings::strip_entered`), its sides are the tubes' very seam curves, and what it meets is given by
construction: the ring at either end in its rim, each tube's touching face in the seam, its dipped
face in the seam and its far seam (the sliver's far side, on the strip within 2e-9), the leaf beyond
in the far seam, every other face of the tube nothing; a far seam leaving the strip across its rim is
cut there, and where it ends on the strip the dipped face's rim on the ring closes the strip's
corner. **Not yet**: arranged so, the bench's case fits in 11 s and arranges in 41 s, and the
groove and the block are still one cell, at 1e-5 as at 5.3e-8: at the end poses the ring where it
stops lies on both sides of a tube's rim beside the strip's corner (its face's loop walking the
touching rim, the dipped one and the leaf's out and back), where the ring, the strip, the tube's
touching side and its dipped one all touch one another, and a far seam's crossing of the strip's rim
3e-5 off the corner is taken for the corner by the reach of a meeting so shallow. The refusal stands
before anything is fitted. **A ring is the ring road's under any motion
K2 and the general road refuse it** (#942 T1d-ring, `closed::k2`): a tool of revolution clear of its
axis whose contact the road reads at the instants `rings::admits` asks is built on the ring road
from `closed`/`cut_from`, judged as every road is, its own refusal standing where it cannot build
it — the bench's ring along a spline, built by its runner through `cut_from`, ended at K2's
`Curved` at the torus's rim, and was refused by name at its top meridian until the depth trim
entered it (below); any other tool keeps K2's
refusal (`swept_patches::a_tool_no_convex_revolution_under_any_motion_is_refused_by_name`'s ring,
its two meridians square to the motion touched whole, is `Curved` so).

**A meridian touched whole for an instant, refused by name** (#880 T1f, `Ring::touched_once`):
on an arc the contact's two branches are `ψ = atan2(∓A, ±B)`, each one continuous function of the
angle round the axis and the roll wherever `A` and `B` are not both nought. Where they are, at one
angle `θ*` and one roll `t*`, the instant touches that meridian all round; on the contact surface
`A cos ψ + B sin ψ = 0` in `(θ, ψ, t)` the roll has two saddles at once, on that meridian half a
turn apart (forced: the surface is odd under `ψ → ψ + π`), and the two branches meet there and
exchange the meridian's halves — before it one tube's contact runs along one half and the other's
along the other, after it the other way about — no curve's kinds changing, so `changes` does not
see it. Over the angle and the roll each tube's sheet blows its point up into the whole meridian,
and no net over `(u, t)` holds it: brep-bench's crossed tumbling tori (`swept/tumbling-torus-crossed-
forward` at `t*` 1.3264280599, `θ*` 5.97116466; `-reverse` at 0.9003349192, 2.10298891) refined
the fit toward the instant without end. Found exactly — `A` vanishes at two angles, each followed
along the roll by continuity, and `B` there, as a part of the terms' scale, read at `SHAPE_LOOKS`
rolls and halved to the rounding where it changes sign clearly beyond `HALF_READ` (a meridian
touched whole at every instant reads `B` nought throughout and has none) — and refused before
anything is fitted, `Curved` at the meridian's outer point (`closed::ring`'s road and `admits`).
The meridian's touching half is the sweep's boundary (`depth::cover` reads it `Alone`), each branch
arriving on it touching on one side of `θ*` and leaving buried on the other (`s''` ±0.611 forward,
±0.470 reverse), a fold through the instant on each tube
(`swept_rings::a_meridian_touched_whole_for_an_instant_is_found_exactly_and_refused_by_name`).
**Not yet**: the instant built — the roll cut there, the cut's row four arcs (each tube's curve
and the meridian's two halves) meeting at the two saddles, the tubes' faces beside it read over a
chart the saddle does not blow up, and the fold and the double curve that run through it. **A
contact is followed from angle to angle by its label first** (`Ring::instant`): on an arc each
label holds one root at an angle, continuous where `A` and `B` are not both nought, so a contact
keeping its label is the same one, and its place round the meridian decides only where the label
changes. Followed by its place alone, the crossed tori's contact beside such a meridian — `ψ`
turning half a turn within a 256th of a turn of the angle — was taken for the other branch and the
instant refused (forward at 1.32689, reverse at 0.47042: the bench's `Curved` before the road
began), or read as one curve round twice; the reverse's near miss (`B` within 7e-4 of the scale
over 0.44–0.52, never through nought) reads the same changes with the observer's origin moved by an
ulp or a millionth (`swept_rings::the_crossed_tori_are_read_at_every_roll_by_their_contacts_labels`,
slow tier). The cases already built read alike: none touches a meridian whole for an instant. **Not
built either side of the instant yet**: the forward is built over the roll up to 72° (40 faces,
checked at the call's tolerance) and refused `Folded` at 74.5°, its rows 0.026 short of the instant
already bending too sharply; the reverse is refused before its near miss and before its first fold
pair is born (`Wrong` at a roll's end of 5°, a face's boundary through its own point at 6.5°,
`Folded` from 24°), refusals of the trim and the arrangement of their own: the meridian touched
whole (0.9003) lies outside those rolls. At 5° (one stretch, each tube in four faces, 12 s) the
arrangement finds three cells and keeps only the start pose's torus (a cell of 5 faces); the cell of
37 faces the tubes bound is classified out, and the judge's witness (2.4408, −1.0338, 2.1265) lies
0.058 deep in the sweep (the tool at roll −0.0707 holds it) and 2.95 from the solid kept.
**The collar about a meridian touched whole for an instant** (#880 T1f, `rings::Collar`): where the
Jacobian of `(A, B)` by `(θ, t)` is regular at the instant (forward det −1.06, reverse 0.37),
`(A, B)(θ, t) = ρ (−sin ψ, cos ψ)` is solved for `(θ, t)` by Newton's method given `(ψ, ρ)` and the
contact there is the arc's point at `ψ`: one smooth annulus holding both tubes and the meridian about
the instant (`ρ > 0` the branch `atan2(−A, B)`, `ρ < 0` the other, `ρ = 0` the meridian at `t*`, each
place `(θ, t)` met once from either branch, its `ψ` turning once round as the place goes round the
instant). It is cadrs's pinch chart (`pinch_at`). S, the surface the ring's core circle sweeps, is
singular there (`S_t = μ S_θ`, μ 1.929 and 1.122) and a Whitney umbrella (`det(S_θ, g_uv, g_vv)` over
its norms −0.278 and 0.412, its double line leaving the pinch toward a saddle's `ψ`). **Measured on it
(`ring_profile collar`, and independently by the least over the roll of the core circle's
closed-form distance), the boundary is one strip across the meridian**: on the meridian the arc
between `ψ` 257.127° and 72.883° forward (175.333° to 337.210° reverse) where the far cover passes the
tolerance below nought; each end a double curve's preimage crossing the meridian square-on, its `ψ`
within a degree over `|ρ| ≤ 0.4`, covered beyond by an instant 0.06–0.4 of the roll away, the fold
following it 2e-3 to 4e-3 further on and buried. Each double curve's two preimages are both on the
collar, one curve through a swallowtail point off the meridian, where its partner's instant passes
its own (forward `ρ` ≈ +0.07 and +0.09, the roll ≈ t* ± 0.03; reverse ≈ −0.22 and −0.135), the fold
tangent to it there alone. So nothing of the boundary's structure stands at the event: the
meridian's touching half, the two saddles and the instant lie inside one smooth piece of the collar,
and the "fold and double curve through `(θ*, t*)`" a tube's `(θ, t)` shows are these two curves
crossing the meridian, which that chart blows down to the point
(`swept_rings::the_collar_about_a_meridian_touched_whole_charts_both_tubes_and_holds_one_strip_of_boundary`).
**The face structure it asks** (not yet built): the collar a candidate sheet over
`(ψ, ρ) ∈ [0, 2π) × [−ρ₀, ρ₀]`, `ρ₀` clear of the swallowtail points, its rims `ρ = ±ρ₀` closed
curves inside one stretch's tubes, holes in them; the strip cut from it by its two double curves,
each laid as a swallowtail's is and running out across the rims into the tubes' own; vertices at
those crossings and at the swallowtail points; the meridian no edge.
**The tubes fitted through the instant with a hole** (#880 T1f, `rings::Hole`,
`closed::ring_fitted_holed`; not yet the road's, which refuses the instant by name until the collar
fills the hole): the roll is cut at `t*` — the pieces' kinds do not change there, but the bridges'
ends, read from the sign of `s''` along the curve, which the branches exchange, jump across it (tube
`−`'s bridge [5.4478, 6.3607] → [5.6925, 5.9700], tube `+`'s touching end 5.9723 → 5.5436, forward)
— and each tube's net over `(u, t)` is fitted over its whole rectangle, read inside the hole
`|(A, B)| < ρ₀` about the instant (its reach the rim's box doubled, so a near miss elsewhere is no
hole) as its stand-in `c + r (B, −A)/h(ρ)`, `h² = ρ² + (ρ₀/2)² β(2ρ/ρ₀)`, `β(s) = e^(1 − 1/(1 − s²))`:
smooth through the instant, the contact itself from `ρ₀/2` out, so the net fits the very sheet
across the rim the trim is to cut it along; its folds are not read in the hole. **A pair's end
through the swing**: at the instant `s''` is odd about the meridian (±0.611 forward), and tube
`+`'s pair has its least 0.044 of a turn past the meridian at a depth (0.614) all but that `s''`
beside it, so its end, where `s''` climbs back to the depth, was found from roll to roll at the
swing (5.9719) or along the flat stretch beside it (5.9282, 5.9025), and the fit refined to 1e-11
of the roll there. Within the hole an end is pulled onto the swing — the row's least `|(A, B)|`
(`Hole::least`), one smooth line through the instant — by the smooth step's weight: wholly over the
hole's inner half and nothing at its rim, wholly where it stands beyond the swing from the least and
nothing from halfway to the least on, and only where the least stands clear of the swing by twice
its width (tube `−`'s least lies in the swing, and its ends are its own); no decision on a
threshold, each weight `C^∞`. **A pair born or vanishing at a cut is read unborn up to its
swallowtail point before the stretch is fitted** (`rings::pairs_over`, on a road with a hole): at
the cut the pair has no width and the sheet goes as the square root of the roll from it, so the
stretch beside the cut fits only by luck — the forward's `Folded` at a roll's end of 74.5° was tube
`+`'s pair born at 1.2240, its rows refined to a millionth of the roll and flipped there, not the
instant. Its point is the earliest (latest) on the curve whose pairs change in number, matched by
the curve's labels, the pair dropped by its label (`Apex::label`): forward tube `+`'s at (6.0508,
1.28159), `ρ` 0.087, and (5.9103, 1.35616), `ρ` 0.071 — the predecessor's two. In a stretch with a
hole the gauge is read at the fit's first rows and not at a fold in the hole: tube `−`'s fold runs
into the instant, and its change of sign 2.3e-4 short of it hid tube `+`'s point between the
stretch's ends. **Measured, ρ₀ = 0.03 forward**: fitted from −100° through 1.28159 to `t*` (the
stretch holding tube `+`'s pair from its swallowtail point 219 rows); refused `Folded` in
[`t*`, 1.38326] at its last rows: tube `−`'s pair vanishing at 1.3833 has no swallowtail point
outside the hole in that stretch — its fold is the one through the instant — so nothing yet reads it
unborn toward the cut. Not yet: that, `ρ₀`'s rule, the rim as a chord and the hole's piece dropped
by construction, the collar's net and its trim.

**The tube road: a torus's sweep as the offset of its core circle's sweep** (#880 T1f,
`swept::tube`; it builds every ring case the old road builds, not yet called by `closed::ring`): a
torus is the set of points within its tube `r` of its core circle, so its sweep's boundary lies on
the offset at `r` of the surface `S(θ, t)` the circle sweeps, its two sheets `X± = S ± r N`
(`Tube::point`, `S`'s rates in closed form but `S_tt`, one central difference) each one map over
the whole rectangle wherever `S` is regular, plus the end poses' tori (`Chart::End`, over `(θ,
ψ)`). A sheet's fold is a cuspidal edge of the map, the zero set of its Jacobian against the
spine's `J = 1 − 2rH + r²K`
(`tube::edges`, its metric the spine's), and `J`'s sign is the far cover's: `J ≤ 0` is `Near`
(the half turn, every point of a 32 × 15 grid on both sheets,
`swept_tube::the_half_turns_sheets_are_maps_with_one_cuspidal_edge_and_the_ring_roads_swallowtail_point`).
An end pose's own edge is its contact circles, where `n · v` passes nought (`Tube::side`). The
swallowtail points are where the sheet's kernel runs along its cuspidal edge (`tube::swallowtails`,
Newton on `(J, ∇J · k)`): the half turn's one, on the sheet `−`, is the ring road's apex to 1e-6.
**Measured on the half turn** (`tube_profile half-turn`): each sheet fitted as a map by
`nurbs::fit_net` (quintic, no fold check) to 6.3e-8 against a bar of 3.2e-7, 257 × 65 poles, in
0.15 s; the sheet `+` has no cuspidal edge, the sheet `−` one, a sliver from the roll's end across
`θ ≡ 0` (from `θ` 6.2518 to 0.1386 at `t = b`, down to 1.4839 at the swallowtail point
(0.0656162, 1.4839292)); each end pose's contact circles traced in 0.3 s. The far cover's depth
over a chart (`tube::Depth`, `tube::seams`) is traced by `zero_set::trace` over the rectangle cut in
two across each whole turn (`tube::round`: the search halves a cell across its longer way read
between its sides' ends, and over a whole turn those are one point, so it halved one way only and
never settled; `zero_set` now halves such a cell across the turn, below). Its bound reads the cell's
middle alone: each instant's depth is 1-Lipschitz in space, so where the same basins of the roll
cover the cell the far cover's depth lies within the cell's reach of its middle's — one certified
cover a cell where nine were read, the half turn's sheet `−` traced in 13.6 s, not 32.7, and the
half turn built in 19 s, not 39. Where nothing else covers the middle (`Alone`) the nine are read
and a cell whose nine are all `Alone` is read clear: sampled evidence, not proof. **What the
trim's completeness is:** a curve through a point found exactly — a swallowtail point (its disc's
rim), a crossing of a rim or a cut, a corner, an end pose's contact circle — is certain; a closed
double curve touching none of them is found where the search does not clear its cell, so one born
and dying in a region nothing else covers, between a cell's nine points, is missed, and one in a
covered region is found wherever its basins hold over the cell. What remains of the time is the
march: `zero_set` reads the certified least at each step and chord's quarters (a third instant
undercutting the branch, a triple point), and `depth::cover`'s certified march creeps where the far
depth is near nought — all along a seam — its steps the larger of the depth and the tolerance over
the point's speed (some 2.7 ms a cover on the sheet `−`, 0.36 ms on the sheet `+`). Not yet: the
least read only at checkpoints with a switch bisected where one is found, or a second-order step
(the depth's rate in the roll bounded) in the cover's march. **`zero_set`'s whole turn** (#880 T1f):
a cell's longer way is read along its path through its middle (both half-chords), so a cell spanning
a whole turn, whose sides' ends are one point, is halved across it
(`zero_set::a_cell_spanning_a_whole_turn_is_halved_across_it`, a loop on a cylinder: without it
the search never settles); `tube::round`'s halves stay, for its seeds across the cuts. `Depth::along`, continuing a cover held at an end of the
roll, reads that end too: past the point's own contact `d` is no single basin over the stretch, and
the golden section settled on the climb, 7e-6 off. A piece leaving one part across a cut seeds
the part beside it (`round`): beside a seam the far cover may be read on one side only, so the cut's
own sign changes missed both curves' continuations across `θ ≡ 0`. **About a swallowtail point a
disc** (`tube::disc`, `Disc`) is cut from the depth's domain, its rim an inner edge, its radius (in
the spine's metric) halved from the feature until every far cover read on its rim is within the
tolerance: there the far cover is all but invisible (points read `Alone`, the few `Far` covered
1e-9 deep), the double curve ends tangent to the cuspidal edge where the sheet's metric is singular,
and the march stalled 5e-4 from the point. Measured (`tube_profile half-turn … trace`, gated in the
slow tier by `swept_tube::the_half_turns_seams_are_traced_from_the_depth_on_every_chart`): no seam
on the sheet `+` nor on the start pose; on the sheet `−` a disc of 0.01 and the double curve's two
preimages, one from the disc's rim across `θ ≡ 0` (at `t` 1.52384) to the roll's end at `θ`
6.22418, covered at τ 1.4626–1.4726, the other from the disc's rim to (0.13929, 1.56981), its cover
passing to the end pose; on the end pose one seam from its contact circle at `θ` 6.22420 across
`θ ≡ 0` to its contact circle at 0.13633. The two charts' crossings of their shared rim are one
crossing read twice, 1.64e-5 apart (five tolerances: the end pose touches the sheet along that rim,
so a crossing of it is ill-conditioned along it) — such a vertex is to be found once, on the rim.
**The faces sewn** (`tube::faces::solid`): each sheet's zero set is read as runs by what covers
it — a double curve of the sheets is traced on both its preimages and kept on the later one (its
own instant past its cover's), its partner read off the cover and settled on the sheet; a double
curve with an end pose is traced on the sheet alone, the end pose's seam its image — and every end
of a run is an event found once, one vertex of everything meeting there: a **rim crossing**,
solved on the rim as the root along it of the far cover's depth (one curve read in two charts:
`Tube::on_end` gives the end pose's place in closed form), its partner on the covering instant the
**switch** where the partner preimage's cover passes to the end pose; a **swallowtail point**, the
run joined to it from its disc's rim along the normal form by the ring road's rule
(`rings::joined_by_normal_form`, lifted out of `rings::joined`, which calls it); a **corner**, where
the cuspidal edge reaches the roll's end (`Tube::corner`, `J`'s root along the rim, (0.1386336,
`b`) on the half turn), the run joined to it straight in the sheet's parameters, every point of the
join within the tolerance of the end pose (about it every far cover is within the rounding, and the
trace stops short). Each run and join is fitted as a curve with both pcurves on one parameter, a
traced run's points settled on the double curve (`X₁(u₁) = X₂(u₂)`), the joins held to the
tolerance alone on their partner. The charts are cut across their angle at two angles clear of
every trim (the windows) and from each swallowtail point to the rim it opens away from (so no face
meets itself along its double curve); each window is walked as a planar graph whose nodes are a
vertex at each of its places on the chart (a double curve's point has two on one sheet), and each
part kept where its inner point bounds the sweep; a sheet's face lies on a net fitted over its
window, an end pose's on its torus; sewn by `sew::sewn`. **The half turn builds**: 9 faces, `check`
at the call's tolerance, volume 12.2377154879 against the old road's 12.2377154283 (4.9e-9 of
itself), its mesh's volume within its bar, and 19 119 of 20 000 seeded points read clear of the
boundary each a member of the solid exactly where the depth is below nought, in some 40 s, nearly
all of it the sheet `−`'s trace (`swept_tube::the_half_turn_builds_by_the_tube_road`, slow tier).
**Each edge's bar:** a traced run, a rim and a cut are fitted to a tenth of the tolerance on both
their charts (their curve within it of each chart's point through its pcurve); a join's partner
pcurve is held to the tolerance itself. That is sound because the join is what the two charts agree
to only to the tolerance: inside a swallowtail point's disc every far cover is within the tolerance
(the disc's own definition), so the double curve's two leaves stand within it of one another and
no reading places the curve closer; the corner's join is checked within the tolerance of the end
pose at every chord's point and middle. The sewing measures each edge's gap as its tolerance, and
`check` allows it. On the half turn the normal-form join reads 2.29e-6 (of 3.2e-6), the corner's
straight join 7.0e-9, the windows' cuts 1.06e-7 (the nets' fit), every other edge under 6.1e-8;
`Brep::misfits` lists nothing at the call's tolerance nor at the size's (`geom::tolerance`, 7.9e-9
over its diagonal): each edge's own measured tolerance is what `check` holds it to.
**The two end poses' meeting** is the depth's zero set on the start pose where the cover is
the end pose, as every other seam — `seams` on `Chart::End(0)` reads it, the certified cover
marching the whole roll to its far end — read as trims between the poses (below, `faces::met`).
`closed::ring` calls the old road, and the tube road where the old refuses a meridian touched whole for an instant (below, the crossed pair). **The next cases, as checks:** the crossed reverse
member with its roll's end at 5° (no pinch; the old road misclassifies a cell and refuses `Wrong`)
builds in 0.4 s — 8 faces, `check`, volume 1.5608532821, no volume known apart, held to its mesh and
to membership by the depth at 18 988 of 20 000 points
(`swept_tube::the_crossed_reverse_member_at_five_degrees_builds_by_the_tube_road`). The 80° torus,
the thin and the full turn are not yet built in a time worth a road: the 80° torus's sheet `−` has
fold pairs running the whole roll and no swallowtail point, and its depth's trace had not ended in
twenty minutes; the full turn's sheet `+` alone asked 57 000 sampled cells of its edges' search
(8 s) before its depth's; the thin's edges had not ended — each the cover's creeping march
and the march's least at every step (above).
**The tube's own cover** (#880 T1f, `swept::tube::cover`, `Tube::cover`): at the roll `τ` a
point stands at `q(τ) = M(τ)⁻¹ x` in the tool's frame and the torus's depth there is
`d = g(q) − r`, `g` the distance from the core circle, so `d'' = ∇g · q'' + q'ᵀ H q'` and, `H`'s
eigenvalues in the ring's cylindrical frame being `0`, `1/g` and `g_ρ/ρ`,
`|d''| ≤ A + V² max(1/g, 1/ρ)` — `V` and `A` the motion's bounds on `q`'s speed and acceleration
(`Trajectory::point_jet_bound_over`: a constant twist's `|ratio|ᵏ ρ`, a relative motion's by
Leibniz's rule through its second node's spin, `spin_bound`; gated by
`swept_tube::the_motions_rate_bounds_hold`), `g` and `ρ` their least over the stretch read, the
speed local (`|q'| + A w`). The point's own contact is marched to its top by steps over which the
bound keeps `d` above the greatest read less the tolerance (the steps no feature size caps), the
least past each top found best-first over halved stretches, each floored by
`d(m) − |d'(m)| w − M w²/2` or the Lipschitz floor, until every floor stands within the tolerance
of the least read, then settled by the secant (Illinois) on `d'` in closed form. It reads as
`depth::cover` does to the tolerance (`swept_tube::the_tubes_cover_reads_as_the_depths`), but where
the sampled march stepped over a fall past the own contact's top it reads the far cover (above
nought) the march read `Alone`; some 80 reads and 40 µs a cover against 0.5 ms (2.7 ms along a
seam). Where the motion gives no bound (a pace, a path evaluated) `depth::cover` is read.
**The charts' sides proved over cells** (`Tube::jacobian_bound`, `Tube::contact_bound`, the bounds
of `tube::edges`'s search, gated by `swept_tube::the_charts_sides_are_bounded_over_cells`): on a
sheet `J = det Q / w⁴`, `Q = w I − s r II'` (`n = S_θ × S_t`, `w = |n|`, `II'` read against `n`),
read at the cell's middle in the parameters scaled by `diag(1/R, 1/|S_t|)`; each entry's move over
the cell is bounded by its rates from the circle's (`Tube::rates`: `|S_θ…| = R`, `|S_θt| ≤ ΩR`,
`|S_θtt| ≤ Ω²R`, `|S_t|, |S_tt|, |S_ttt|` the circle's speed, acceleration and jerk, each from the
middle's own), and `Q`'s eigenvalues by that move's Frobenius norm (Weyl): definite proves `J > 0`,
indefinite `J < 0`; or, where the tube is thin beside the spine's bending, `λ_min(I) ≥ W/(E + G)`
standing above `r |II'|/w`. The middle's `S_tt`, a central difference, is off by its truncation
`h² J₄/6` and its rounding, both counted. An end pose's side `± n · v` moves by at most
`(|v| + Ω(R + r)) Δθ + (|v| + Ω r) Δψ`. What no bound proves is sampled as before. **Measured**
(`tube_profile … build`): the half turn builds in 3.9 s where it took 28 s (on this machine; 19 s
on the last), 9 faces, volume 12.2377154879 to the digit, its edges' search 0.7 and 1.9 s where it
sampled 29 000 cells a sheet for 3 and 4.5 s; the 80° torus (`tumbling(80)`) builds in 2.2 s,
8 faces, volume 10.9393141712 against the old road's 10.9393141414 (2.7e-9 of itself).
**Read beyond the half turn** (each change keeping it at 12.2377154879): the depth's bound has a
top where the middle is covered deeper than the reach (its covering instant holds the whole cell,
so it lies past each point's own contact), so a rim covered for a stretch is cleared, where the
full turn's rim at its start was halved to the tolerance and every leaf of it touched (some
32 000 leaves, 64 covers each); a swallowtail point every far cover about whose feature's disc is
covered deeper than the tolerance is held inside by another instant and given no disc; a disc's
rim counts a cover clear above nought only from an instant inside the disc's span of the roll (an
end pose's, far off, is another basin's: the full turn's second swallowtail point, read 0.85 above
by the start pose, had no disc); and two runs' ends on one cut are one point where they stand within
the tolerance in space (each the root along the cut its own part's trace read: 2e-6 apart in `t` on
the full turn). **Every ring case the old road builds, built** (#880 T1f; each change keeping the half turn at
12.2377154879 to 1e-10, the 80° torus at 10.9393141712, and the half turn's time):
* **A far cover continued into the point's own contact ends** (`Depth::along`; gated by
  `swept_tube::a_far_cover_continued_into_the_points_own_contact_ends`): its stretch is cut half
  the way toward the point's own instant, and a least found at that cut, to the rounding of the
  roll, is the own contact's slope — `d` falling there toward the own instant — no basin of another
  instant: the double curve's two instants have met (its end, beside a swallowtail point), and the
  cover ends. Read on, each corrector's pass halved the way again and the cover slid into the own
  contact, nought everywhere on the sheet: on the full turn's sheet `−` a phantom branch ran along
  `t` 2.24599 to the cut `θ = π`, where the depth is 1.28. It costs nothing: the half turn's ordinary
  branches never settle at that cut (reading the climb between the instants instead slowed it
  fivefold).
* **A point is traced where it is so in the chart** (`zero_set`'s near test; gated by
  `zero_set::a_loop_whose_image_crosses_a_traced_curve_is_found`): a seed, or a search cell's
  middle, is answered as on a traced curve where a traced chord stands within the radius of it in
  space *and*, by the metric at the point, in the parameters. A sheet meets itself along its double
  curve, so another place of the chart comes to the same point: on the full turn the preimage
  seeded across the cut `θ ≡ 0` stood in space on its other preimage, traced already in that part,
  and was never traced.
* **A switch solved where it falls** (`faces::switched`): where a run's cover passes from the sheet
  `B`'s point at an instant inside the roll to the end pose `k`, the event is where `B`'s preimage
  reaches its rim at `k` — a rim crossing on `B`. Where the run covered by `B` is the one kept (its
  own instant the later), `B`'s run is not, and the crossing is solved there, on `B`'s rim, from
  `B`'s point covered at the run's own instant; else it is `B`'s own run's rim crossing, read once
  every run's ends are (the half turn's). Both runs beside a switch end at its one vertex.
* **The two end poses' meeting** (`faces::met`, the old road's `depth::ends_met`): the start
  pose's seams (`seams` on `Chart::End(0)`, its contact circles inner edges) where the end pose
  covers it are trims of the start pose against the end pose, the partner of each point the end
  pose's place in closed form (`Tube::on_end`). Each end of such a run is an event already found, a
  vertex standing on both poses: on the start pose's contact circle the sheet's rim crossing at
  the start covered by the end pose; where the start pose's cover passes to the end pose from the
  instants before it, the sheet's rim crossing at the end covered by the start pose — the nearest
  such vertex, held within the trace's longest step of the run's end, its parameters put there.
  The full turn's are two short arcs, as the old road's; tracing the start pose costs the half turn
  some 0.4 s (it builds in 4.3 s, the old road in 6.6; the 80° torus in 2.3 against 6.2).
* **The cut from a swallowtail point ends at the first trim it meets** (`faces::met_by_cut`): it
  runs at the point's angle toward the rim the swallowtail opens away from, and a trim's polyline
  crossed before the rim (its own or its partner's on the chart) is met there — the point settled
  on the double curve with its angle held, a vertex of both its charts, and the trim split there
  into two. On the full turn's sheet `−` the cut from the second swallowtail point ran to the start
  and crossed a double curve with the end pose with no vertex there, and one face used a trim on
  both its sides.
* **A window's island is a hole** (`faces::faces`): a loop of a window's graph turning clockwise is
  the outside of its part of the graph — the window's own, or, where it meets no node of a loop
  turning counter-clockwise and stands inside it, an island in that part, a hole of the least
  such; a face is its outer loop and its holes, its inner point read clear of them (the full turn's
  sheet `+` holds a lens bounded by a double curve with the sheet `−` and one with the end pose).
* **Each chart its own windows** (`faces::windows`): the cuts split the largest gap of angle the
  trims' uses *on that chart* leave free, in order within the turn; a sheet's rim is split at its
  own cuts and its end pose's (one vertex where they coincide). On the bench's tumbling torus the
  sheet `−`'s double curves with the end pose run near its rim over 2.5 of a turn's angle, their
  partners on the end pose over the rest: no angle was free on every chart at once.
* **A shallow crossing of a side read twice is no piece** (`zero_set`; gated by
  `zero_set::a_rim_crossed_at_two_readings_of_one_place_is_no_piece`): a piece every point of which
  lies on the one side it started on (on an inner edge, of two points) is that side's crossing read
  twice. The far cover's depth is read to the cover's tolerance, and where the zero set crosses a
  rim shallowly that changes sign twice about the one root: on the thin's sheet `−` two rim seeds
  2.5 tolerances apart, the march from one arriving at the other, a piece along the rim the run
  joined and doubled back on past its crossing (the misfit of 3.3e-7 against 3e-8 at its start).
  Neither settling the trace's first point with the crossing nor holding that end to the tolerance
  is true to it: the curve meets the rim once, at the crossing, which replaces the trace's own
  reading of it.
* **A curve run to the edge of its field's domain ends there** (`zero_set::End::Undefined`; gated
  by `zero_set::a_curve_running_to_where_its_field_is_undefined_ends_there`): a march that can
  step no farther — its step halved under the rounding — and finds the field undefined within a
  tolerance of where it stands (ahead, or across its curve either way) ends there, where it was
  refused as stalled. On the bench's tumbling torus the sheet `−`'s double curve with the end pose
  runs into a corner of the cuspidal edge and the roll's end where the two stand within 1e-12 of
  one another: there its zero set is the very edge of where the end pose is a cover past the point's
  own contact (beyond, its basin has merged into the own contact and nothing covers the point), so
  no chord keeps inside the field; the run ends there and is joined straight to the corner, every
  point of the join within the tolerance of the end pose (`cornered`, the half turn's).

**Measured** (`tube_profile … build` against `… old`, on a quiet machine): the full turn builds in
25.8 s where the old road takes 36.6 (14 faces, volume 23.6738858153 against the old road's
23.6738852805, 2.3e-8 of itself), the thin in 63.0 s against 45.7 (10 faces, 0.6963027945 against
0.6963027896, 6.5e-9; the sheet `−`'s seams 33 s of it, its edges' search most of the rest, where
`jacobian_bound` is weak with `S_θ` and `S_t` near parallel), the bench's tumbling torus in 9.5 s
against 5.9 (8 faces, 25.2750727786 against the volume made apart, 25.2750727653 —
`swept_rings::the_tumbling_torus_as_the_bench_spells_it_is_built_closed` — 5e-10; the old road at
this spelling of the motion reads 25.2750392926, 1.3e-6 below, and its solid's faces carry surface
covered by other instants: nine points of its mesh at 0.003 covered 1e-5 to 3.4e-3 deep, on three
faces, the tube road's none: gated in `swept_tube::the_tumbling_torus_builds_by_the_tube_road`). Each passes `check` at the call's tolerance with no misfit at the
size's tolerance, and each is held to its mesh and to membership by the depth in the slow tier
(`swept_tube::the_full_turn_builds_by_the_tube_road`, `…the_thin_…` at 160 000 points, a tube of
0.015 filling a part in a hundred of its box, `…the_tumbling_torus_…`). **Read again at moved inputs**
(the observer's origin moved by an ulp and by 1e-6): every case builds by both roads with the same
faces; at the ulp the tube road's volumes are the same to the digit, at 1e-6 both roads' move
alike (the tumbling torus by 1.07e-5 each), and the tube road's misfits stay none where the old
road's are 10 to 43 at the size's tolerance. **Not yet answered:** on the half turn and the thin
both roads' faces reach past a double curve beside a swallowtail point — mesh points 1.5e-5 to
7e-5 past an edge whose own points stand on the depth's zero set (to 6e-11), covered 0.6e-6 to
1.4e-5 deep (the tube road's one on the half turn at 1.35e-5, seven on the thin; the old road's six
and eight, to 1.2e-4), where the sheet's map is near singular — and on the thin's end pose one
point 3.7e-4 inside its contact circle held 2.5e-6 deep by the instants beside its own; the full turn, the 80° torus and
the tumbling torus have none on the tube road. **What `closed::ring`
would need to call it first** (not switched): the tool a torus (`Tube::new`, else the old road);
no meridian touched whole over the roll until the collar chart is built (`Ring::touched_once`; the
tube road has no pinch); the motion's rate bounds given (`Tube::rates`, else every cover is
`depth::cover`'s and every edge's cell sampled, at a time unmeasured); any refusal by name read as
a fall back to the old road, never a wrong solid; and its time no worse — today the thin (63 s
against 45.7) and the tumbling torus (9.5 against 5.9) are slower, the sheet `−`'s seams and the
edges' search where `S_θ` and `S_t` near parallel weaken `jacobian_bound`. Gates pinned to the old
road's digits through `closed::ring` move with it: the tumbling torus by 1.3e-6, toward the volume
made apart. **The old march's step
over a shallow fall** (asked of the tube's cover, `swept_tube::the_tubes_cover_reads_as_the_depths`):
on the half turn's sheet `+` at (θ = 2.5π/12, t = −0.9163) the own contact climbs to 2.2120598518 at τ
1.568359 and falls 2.96e-6 — under the tolerance, over the rounding — to the end pose's
2.2120568897: `depth::cover` steps from below the top to the roll's end and reads `Alone`, the
tube's cover the far cover at the end. Within `depth::cover`'s contract (no stretch held deeper
than the tolerance is stepped over, so the sign of a cover is never misread), not #998's fall
(which read a covered point `Alone`); the old road's `covered`, `ends_met` and `passed_back` decide
on that sign alone.
**The collar as the tube road's third chart** (#880 T1f, `Tube::pinched`, `Chart::Collar`,
`tube::Pinch`; gated by `swept_tube::the_collar_charts_the_crossed_members_pinch`): where an
instant inside the roll touches a meridian whole (`Ring::touched_once`) the spine is singular —
`n = S_θ × S_t = R (B e_r − A e_z)`, so the sheets' normal is `(B e_r − A e_z)/|(A, B)|` and both
sheets turn half round the meridian across `(θ*, t*)` — and the collar `(ψ, ρ)`,
`(A, B)(θ, t) = ρ (−sin ψ, cos ψ)`, charts them as one annulus: `ρ > 0` the sheet `+`, `ρ < 0` the
sheet `−` (each collar point the sheet's point at its place to 1e-15), `ρ = 0` the meridian. Its
point is the tool's `c + r (cos ψ, sin ψ)` at the place posed, its rates by the chain rule through
the place's (`D ∂(θ, t)/∂ψ = ρ (−cos ψ, −sin ψ)`, `D ∂(θ, t)/∂ρ = (−sin ψ, cos ψ)`, `D` the
Jacobian of `(A, B)`); its side `−sgn(D) (X_ψ × X_ρ) · n` over the rates' lengths has the sheets'
`J`'s sign at every place and is smooth through the meridian, where `J` is not read; its cuspidal
edges are traced on a regular metric (the tool's own way round its tube posed and the rate in `ρ`:
the collar's own rates are parallel on its edges, and the march stalled there).
**`ρ₀` by its rule**: the collar's reach is the terms' scale halved until its rim is read whole
(beyond it `(A, B)` folds over the roll: the reverse's rim is not read all round past 0.135);
within it the collar's cuspidal edges are traced and their swallowtail points read
(`swallowtails_on`), and `ρ₀` is half the least `|ρ|` of those and of the reach, so the collar
holds no swallowtail point and its rim stands at most halfway out to each. Forward: the reach
0.1742 holds the two at `ρ` 0.0710 and 0.087, so `ρ₀` 0.0355; reverse: the reach 0.1091 holds
none (its nearest, −0.135, lies past it), so 0.0545. **The hole**: the sheets' points with
`|(A, B)| < ρ₀` about the instant (within the rim's box doubled) are the collar's; its rim is one
curve read in three charts (the collar's `ρ = ±ρ₀`, each sheet's `place(ψ, ±ρ₀)`), an inner edge of
the sheets' edges and depth, which read on across it to `ρ₀/2` (`Pinch::deep`) so the tracer's
exit settles on the field; inside, the sheet is filled by a smooth stand-in, `S + s r (B e_r −
A e_z)/h`, `h² = ρ² + (ρ₀/2)² β(2ρ/ρ₀)` (`Tube::net_point`, the old road's `Hole::stand_in` on the
tube), which is also the depth's metric there: the sheet's own map is a cone point at the pinch,
and a cell holding it kept a reach of the tube's size however halved (the forward's search asked
four million cells). **The sheets' nets about the hole**: a uniform net over a window's whole
roll holds its bar outside the hole only from `ρ₀` 0.14 forward and 0.12 reverse (at 1024 × 512 and
3.5 s a sheet) — past the forward's swallowtail points and at the reverse's reach — so a window
holding the hole is fitted with its parameters graded toward where it misses (`faces::sheet_net`,
each interval over the bar halved, neighbours within a factor two), read against the sheet
outside the hole: forward 241 × 230 poles in 1.3 s. **Measured on the collar**: the reverse's
depth gives two trims rim to rim at `ψ` 175.5° and 337.9° (the meridian's 175.333° and
337.210°), the sheet `+`'s runs ending on the hole's rim at the same own instants (0.867, 0.970);
the forward's gives its trim at 72.83°, its other (257.1°) and the sheets' runs into the hole not
yet found: there each double curve runs within 0.6° of the cuspidal edge it folds beside (a
covered sliver 2.3e-3 across, at most 6.5e-5 deep), between the rim's samples; the collar's rim is
read beside each edge's end (`beside_edges`, evidence). **The faces' side** (`faces::solid`, in place, not yet
building either member): the collar is traced first and its runs' ends on the rim seed the sheets';
every run's end on the rim, kept or not, is one vertex in three charts (`faces::rim_vertex`,
solved on the rim as the root in `ψ` of the far cover's depth on the collar, `hole_crossing`), so a
kept trim whose partner passes into the collar switches there; a cover whose place lies in the hole
is the collar's (`Tube::in_collar`, `ψ` in closed form from the tool's point, `ρ` square to
`(A, B)`, settled); the collar's windows are cut in `ψ` clear of its trims and the sheets' clear of
the hole too (`chart_cuts`); the rim is an edge on each sign between its vertices (`Kind::Hole`,
the collar's use and the sheet's). **The reverse's next refusal**: a run of the sheet `+` ends at
the cut `θ = 2π` (t 1.4597, covered at −0.072) with no piece across it: at `θ = 0` its seed lies
within the tolerance in space of the run from (0, 0.6988) (covered at 1.4613, own 0.699), a triple
point of the sheet with itself, and `zero_set`'s duplicate test (`near_traced`) read in space alone,
so it dropped a second preimage there (`zero_set::through` from the same seed traces it to the
roll's end at (0.9046, b)); it now reads the parameters too, by the metric (the tube road's sibling's
change, merged), and the sheet `+` traces 7 pieces. The build
then stops at the sheet `−`'s stall below. **Not yet**: three readings off the pinch — the reverse's near miss of a second whole-touch
(`|(A, B)|` 6.3e-4, 3.6e-4 of the terms' scale, at (1.0764, 0.4611), no root, where the sheets fold
through within a few ten-thousandths and a graded net asks 866 × 855 poles), and the sheet `−`'s
stalls of each member (forward at (2.9903, 0.6355), 0.02 from its swallowtail point (2.9730,
0.6227), where the far cover is born within the tolerance of nought; reverse at (1.4390, 0.1605)
on a cuspidal edge with nothing covering either side).

**The crossed pair built, and `closed::ring` dispatching to it** (#880 T1f; gated by
`swept_tube::the_crossed_forward_member_builds_by_the_tube_road` and
`swept_tube::the_crossed_reverse_member_builds_by_the_tube_road`, both slow): where the old road
refuses `Curved` at a meridian touched whole for an instant (`Ring::touched_once`) and no two
instants touch one, `closed::ring` builds the tube road's solid (`Tube::pinched`,
`tube::faces::solid`); nowhere else, and cut from a blank (`ring_cut_from`) it stays refused. The
forward: 14 faces, volume 16.6109998153 against cadrs's 16.6109997999, about 15 s; the reverse: 15
faces, 13.7898471844 against 13.7898472784 (13.7898471917 before `props::crossings` crossed a knot a step
lands on exactly), about a minute, most of it the two graded nets about
its near miss of a second whole-touch. Each is held to `check`, no misfit at the size's tolerance,
membership by the depth at 20 000 points, none of its mesh's points covered deeper than the
tolerance, its boundary audited by the depth (`audited`: each point of its mesh at 1e-3 stepped
`δ` out along its face's normal stands outside by the depth, stepped in, inside, at `δ` 2e-5 and
twice the tolerance, none apart), and built again with the observer's origin one ulp and 1e-6 off
to the same volume (forward 16.6109998154 and 16.6110018019; reverse 13.7898471715 and
13.7898510440). **The forward's 3.8e-5 was the volume's reading, not the solid**: no point of its
boundary stood under another instant, and its mesh's volume, extrapolated to no sag, read
16.6109994 — but the face holding the pinch's hole read its flux 6.6e-4 off at any bar. `G`, read
along a use by Green's theorem, is smooth only between the use's crossings of its net's knot lines,
and the graded net crowds hundreds of them across one stretch of a trim: each use on a net is now cut
at its crossings too (`props::crossings`). An audit by a mesh's membership (`member::Solid`, its
sag the bar's) cannot read a step below its bar: at 2e-5 against a mesh at 1e-4 it read points
apart both ways where the solid was right. **The reverse one ulp off**: its trim against the end
pose had stopped at the cuspidal edge 6.9e-4 short of the corner and been joined straight; one ulp
off it ran on to the rim 2.2e-5 beside the corner and fitted only to 1.2e-5. Beside the rim the end
pose stands from the sheet's point by half its depth's second rate in the instant times the square
of the instant's way to the end, nought only on the cuspidal edge: a run against the end pose `k`
reaches the rim at `k` at the corner alone, and about it the two touch, so its points there stand on
the double curve to the rounding only. Such a run's tail is the straight join to the corner
(`cornered`, `join_holds`), from the farthest of its points the join holds the end pose from.
**The forward one ulp off**: the collar's trim began with the tracer's seed on the pinch's rim and
its exit settled on the rim 7e-15 from it, one crossing read twice; the walk read the way out of the
vertex from that segment, lost the collar's face and was not sewn. A trim does not run along the
rim: of a run's points on the rim at an end only the end is kept. **The pair's Booleans** (union,
difference and intersection of the two members, the ordinary `boolean::boolean`; probe:
`tube_profile crossed-forward pair`) **are not yet built**: each refuses after about 13 minutes,
"a bspline has a hole in no piece" (`boolean.rs`, a face's hole held by no outer cycle once split
— most likely the pinch's hole, an island on a sheet's graded net). **Read**: the union refuses
after 941 s on the forward member's face 1 (its net graded about the pinch), where the split leaves
slivers near (3.16, 0.909, 1.744) and an edge of a meeting walked out and back, its end on the
window's edge 6.7e-5 off the surface (within the march's landing, 16 tolerances); the arrangement's
reads are 41 s, the rest marches held at the least step (a ten-thousandth of the first): the forward
sheet's meeting with the reverse's end pose made 149 986 points and its fit 2.2 million, 239 s
alone, stalled at a seed where its step lands back 6e-6 from where it began. There, within 2.5e-3,
the net has two feet with opposite normals: **each face's surface is its window's whole net**,
fitted as a map over `(θ, t)`, so it runs on past the face's cuspidal edges and folds back (and
inside the pinch's rim carries the stand-in), and the Boolean reads a B-spline face's surface as its
whole net — implicit and gradient by the nearest foot — so beside a fold its projections leap
between the layers. Either the road fits each face on a net that does not fold (over its kept part,
cut at its cuspidal edges: a reparametrisation, since the fold is a curve in `(θ, t)`), or the
Boolean reads a trimmed net as its face (T4, the meetings); neither is built. **The reverse's near
miss** (`|(A, B)|` 6.3e-4 at (1.0764, 0.4611), most of its build's minute in two nets graded to
944 × 849 poles) is not buried: the sheet `−` reads there with nothing but its own instant on it
(`Alone`, `J` ≈ 4e5), the sheet `+` held by its neighbours (`Near`), so the sheet `−` is the solid's
own boundary and no window may stop short of it; and `|(A, B)|` runs low along a valley, not to a
point — `(A, B)` folds over `(θ, t)` there — so no collar `(ψ, ρ)` offset from its least is regular
either: a chart regular across that fold is what it asks.
**The band about a near miss, in place** (#880 T1f, `tube::band`, `Tube::bands`; gated by
`swept_tube::the_band_charts_the_crossed_reverse_members_near_miss`; not yet read by
`faces::solid`): along each angle `A` vanishes at, followed over the roll as `touched_once` follows
it (`Ring::a_vanishes`, its reading), each least of `|B|` keeping its sign is settled as the least
of `|(A, B)|` over the scale in `(θ, t)` (the floor across the line, then along it), and banded where
the turn of the sheets' normal there — the least over the rate across, `w` — is under a hundredth
of the roll: the reverse's at (1.0725, 0.4627), least 3.05e-4, `w` 5.4e-4; the forward has none.
The line's floor is followed each way to where its turn is a hundredth of the roll wide (η −0.351
and 0.470: the turn widens faster one way), the bend across fitted by Chebyshev polynomials and held
to the floor within a twentieth of its turn; refused by name where the floor falls again, the chart
would leave the roll or hold the pinch. **The chart** is `(θ, t) = c + (mid(η) + w sinh τ) e_x +
η e_y`, one `w`: a wider turn `W` reads `atan(w sinh τ / W)`, turning at most one in `τ`, so the
sheet over `(τ, η)` is smooth on the chart's scale — each sheet over the whole chart fitted quintic
to a tenth of the tolerance in 257 × 129 poles, where the window's net graded in `(θ, t)` asks
944 × 849; it turns as `(θ, t)` does (`w cosh τ e_x × e_y`), reads back (`chart_of`, in closed
form), and its point and rates are the sheet's at the place by the chain rule (`Tube::band_at`), its
side the sheet's `J`.
**The seam, the sheets' hole** (`Tube::banded`, gated by `swept_tube::the_bands_seam_is_the_sheets_hole`;
`closed::ring` still calls `Tube::pinched`, which has no band): a box with its corners rounded,
`|x/X|⁴ + |(η − m)/h|⁴ = 1` in how far across the line (`x = w sinh τ`) and along it — not in `τ`,
where it is a spindle in `(θ, t)` hugging the line and the stand-in's blend falls within a sliver
(1689 × 1732 poles, then 776 × 907) — across at eight times the turn's width at its ends: the sheet
beside the seam bends as the tube over how far it stands from the line (measured: at twice 776 ×
907, four times 476 × 429, eight 340 × 283, sixteen 351 × 217). It is each sheet's inner edge
(`Tube::hole`, after the pinch's rim; `Tube::hole_side`), the sheet unread deeper than an eighth of
its measure inside (`Band::deep`: a thin layer, where the pinch's is half its hole — inside the seam
the line runs on toward its ends with its turn narrow, and the depth's search halved its cells over
it without end), and filled for the nets by the pinch's rule, `S + s r (B e_r − A e_z)/h`, `h² =
|(A, B)|² + δ² e^(1 − 1/(1 − S))` over the terms' scale (`Tube::net_point`): `S` the seam's measure,
so the blend is smooth through the line (one of the seam's radius has a cone point there, and kinked
the stand-in along the line), flat on the seam, the very sheet there and beyond (to 1e-13); `δ` the
floor's least where the seam leaves the line, so the stand-in turns no faster than the sheets beyond
(`Band::delta`, 2.7e-2). A window holding a band is graded as one holding the pinch's hole, its
stand-in held to the bar inside the seam as the sheet outside — no net strays where a Boolean reads
it: the reverse's two in 340 × 283 and 345 × 284 poles (2.2 s each, against 944 × 849 and 942 × 853).
Both sheets' cuspidal edges and depth trace up to the seam, nothing deep inside (sheet `+` 7 seams in
3.9 s; sheet `−` 5 in 3.3 s, 3 of their ends on the seam: the boundary runs on into the band).
The windows' nets about the pinch miss the sheet by up to 8.8e-6 between the rows and columns their
bar is read along (sampled on a 600 × 600 grid), banded or not: their check reads the middles of
intervals only.
**The band's chart traced** (`Chart::Band(k, side)`, the sheet on `side` over band `k`'s `(τ, η)`;
gated by `swept_tube::the_bands_chart_is_traced`; not yet the road's): a chart as the tracers read
any — its point and rates the sheet's through the place (`Tube::band_at`), its own instant the
place's, its side the sheet's `J`, its metric for cuspidal edges and swallowtail discs the spine's
through the place (`Tube::spine_on`), its differences a cube root of the rounding of its rectangle
each way, running round neither way (`Tube::periodic`) — **read inside its seam alone**
(`Band::beyond`, past the half digits of its measure, so a sheet's crossing left on the seam is the
band's too), the seam its inner edge from inside (`Tube::hole`, `hole_side`), as the collar's chart
ends at its rim. Read a layer past the seam, the search met the sheets' own seams running on into
the layer, which the traces, stopped at the seam, never reached, and halved its cells beside them to
2⁻¹⁷ without end (233 409 unsettled, 250 s; an edge of the layer's own stopped nothing the seam had
not); read over its whole rectangle, it stalled at the rectangle's far side, and the depth's bound,
its reach read at nine points, cleared the whole chart at once, the sheet swinging half round the
tube across the line between them — a band's cell wider than one of `τ` is not bounded
(`BAND_BOUNDED`). And beyond the seam a fold's side is the seam's to say (+1, not the fold's −1, which
took every exit there and settled it 1e-5 of the seam's measure short). **Measured on the reverse**:
the sheet `+` has two folds over the band and no seam; the sheet `−` two folds, swallowtail points at
`(τ, η)` (−6.140, 0.004) and (6.608, 0.027) and four seams, two from each point's disc to the seam,
every cell settled, in a second; and the sheet `−`'s three crossings of the seam are the band's own
ends to 1e-12 in space — the tracer exits settle on the seam from both charts alike. A swallowtail
point's disc is half as wide again on a band's chart (`disc`): the double curve's normal form holds to
the tolerance only nearer the point there (the point at (6.61, 0.027) joined with its leaves 4.6e-6
apart from the rim the depth alone asks), and on the smaller disc the seam that runs along the band's
seam just inside it, grazing it at (6.92, 0.27) (the band's depth −2e-4 a hundredth of `τ` in, +3e-5
between the curve and the seam), is reached from that point — the wider disc swallowed it, and the
band's trace left nothing there. **Not yet**: a band end at the seam's tip (η −0.35, on the line), where on
the sheet just outside the double curve meets a cuspidal edge at once (the sheet folds back there:
the point stands 1.2e-3 in space from another preimage's trim) and no run long enough to keep
reaches the seam. **The band's faces, built but not yet closed** (`faces::solid` over `Tube::banded`;
`closed::ring` still calls `Tube::pinched`): the band's charts are traced after the sheets, seeded
where the sheets' runs ended on the seam; a run or trim ending on the seam ends at a seam vertex
(`seam_vertex`: its band, sheet and partner places, the crossing settled along the seam by Newton on
the far chart's depth), the seam laid as arcs per band and side between them (`Kind::Seam`, the seam
read in a smooth polar form, `Band::seam_at`, its fraction `Band::fraction`), a band's trim polyline
refined where its middles stand off its chords (`refined`), a band's charts one window each, its
face the sheet's fitted over the chart's rectangle (`fit_net`), a cover placed in a band read as the
band's (`Tube::band_holding`, the seam's ends read before its measure, `Band::holding`). The reverse
member reaches the sewing and is refused there: the band's tip crossing (η −0.35) has its arc of the
seam on the band's face and none on the sheet's, the sheet's run leaving the cuspidal edge's meeting
at once, as above; a band ended a hundredth of the turn further out holds the swallowtail point and
refuses its turn, and other widths each fit a curve short of the tolerance. **Measured**: the reverse
member reaches the sewing banded in 7.5 s against 8.0 s built pinched, and the crossed Boolean of
operands with nets of a quarter the poles took 18 s against 20 s — the time is the Boolean's reading
and the members' traces, not the nets' size; the band is for the sheets' fit, not the bench's clock.
**Next**: the tip's crossing joined on the sheet as a corner is (or the seam's tip placed clear of
the cuspidal edge), and `closed::ring` calling `Tube::banded`, `Tube::pinched` where it refuses.
**Why the tip will not close** (measured, `closed::ring` switched to `Tube::banded` by hand): the
sheet `−` holds a swallowtail point just past the tip, S at (1.4383, 0.1616), `(τ, η)` (−6.379,
−0.454), its cuspidal edge crossing the seam twice — at the tip, (1.360, 0.245), and beside the seam
vertex at (1.214, 0.137) — and its double curve running through the band to the band's own
swallowtail point at (−6.140, 0.004): a swallowtail pair astride the seam. The double curve's
preimage B is traced on the sheet from the seam to the fold beside S; preimage A leaves the band at
the tip and no run of the sheet carries it on to S, so B's end on the sheet is a vertex one trim
reaches (the trim used thrice, the seam's arc there once); and past S's fold the sheet has a third
layer, onto which `partner` settles B as A nears the tip. Ended short (η −0.30 to −0.37) the tip
still cuts the pair; a band too narrow to hold any swallowtail point (2.5 to 3.5 turns across) is
refused at other events, its nets 512 × 645 to 611 × 638. **The band holding S** (ended past it,
η −0.47 to −0.5025; past −0.505 the floor falls again inside the chart's room) took four repairs,
each of a defect any band meets: a swallowtail point's probe on a band's chart kept on the chart
(half the way to the seam where nearer than a fiftieth of the band); a double curve's point settled
while its gap shrinks too (`settle`: beside a fold the second step is the longer, and stopped there a
band trim's point stood 4.8e-8 off the curve, its trim's length along its polyline jumping — a
curve fitted through it 1e-5 off), a band trim's stray points settled and its middles put in only
on the curve (`refined`); a caller's seed on an inner edge read just past it traced from that edge
(`zero_set`: the sheet's crossing of the seam at the band's far end, rounded past the seam, dropped,
and the band's run from it never traced); and a seam's arc fitted paced (`paced`: where it crosses
the line `τ` swings through nought in a sliver of its turn). The pinched road's files change at the
rounding only (the crossed forward member's volume 8e-15 of itself), the rest byte for byte.
**Then the reverse member builds banded** — ended at η −0.50 with the seam ten turns across (or
−0.5025; or −0.49 with the seam's power 6): its volume 13.7898472007 against the pinched road's
13.7898471844 (1.2e-9 of itself), its area to 1.6e-10, valid, its sheets' nets 318 × 231 and
319 × 235 and the band's 257 × 129 (against 944 × 849 and 942 × 853), the bench's measuring of it
16.7 s against 54 s. **But no rule is found that lands there**: beside each working end its
neighbours are refused — η −0.48 to −0.495, where preimage B runs from S's disc to the seam within
the tolerance of the seam's rounded corner (three faces along it), and where a vertex of the seam
near (2.83, 0.79, 1.79) leaves an edge bounding one face; a seam eight turns across puts B on the
corner at −0.50 too, nine fits its arcs short of the bar without the pacing. So `closed::ring` still
builds pinched: the band wants an end chosen against the sheets' swallowtail pairs (traced before it
is placed) and a crossing of its seam by a double curve that grazes it.
**The sheets' nets stretched across the line instead** (`Tube::stretched`, `Band::stretch`; gated
by `swept_tube::a_bands_stretch_is_a_smooth_map_of_the_plane_onto_itself`; not yet the road's): no
band chart, no seam — the pinched tube's charts, traces and faces, only each sheet's window's net
read in stretched parameters, the place moved across the line from `x′` to `x′ + β (w sinh(x′/λ) − x′)`
(`w sinh(X/λ) = X` at the seam's reach `X`; `β` a smooth bump, one about the line, nought beyond the
reach and past the band's ends by `ROOM_ALONG`), a smooth map of the plane onto itself, the
identity outside the band; the sheet's uses' pcurves fitted in the nets' parameters
(`Band::unstretch`, its inverse by bisection across), and a stretch read on a sheet only where its
outline lies whole in one of the sheet's windows, inside the roll (`faces`). **Measured**: the
crossed reverse member builds stretched with nothing chosen for it, volume to 1.3e-8 of the pinched
road's and area to 3.5e-10, valid, its sheets' windows' nets 518 × 367 and 530 × 371 (against
944 × 849 and 942 × 853: a single tensor grid carries the band's knots across the window, the
sheet's and the band's each way, where the band's own patch carried them apart — a reach of 1.5
or 2 seams only adds knots), the bench's measuring of it 19.8 s against 54 s; every tumbling torus
builds as before. **But the crossed members' Boolean is refused** (their union, intersection and
difference: "a bspline's pieces do not close"): on a stretched sheet's face two of the Boolean's
meetings leave a node of its walk tangent to 8e-6 however far along they are read (`TANGENT_TIE`),
a sliver between them — the meetings of operands within 1e-7 of the pinched ones, read in other
parameters. Measured further: the forward member's faces A1, A2 and A3 meet where they cross the
reverse member's face B8 — each pair traced from the same six seeds by [3.157, 0.913, 1.746] — and
B8's arrangement takes 15 cut edges stretched where it took 9 pinched (its meetings with A1–A3 in
18, 27 and 35 curves, against 20, 22 and 24), two of them one curve split twice. A milder stretch,
`a sinh(x′/λ)` with `a` ten or thirty times `w` (its parameters' speed across the line ten and a
hundred times evener), changes the nets little (534 × 402, 584 × 467) and the union's refusal
only in kind: a shell kept on one side of a sheet's face and dropped on another, then a face with
a hole in no piece. So the Boolean of the crossed members is held by the pinched nets' own
parameters, not by the geometry: a reading of B8 in any other parameters meets a refusal there,
and the stretch waits on a Boolean whose arrangement stands where three faces of one operand cross
a face of the other.

**What the tube road refuses, each as plain as it refuses** (`swept_tumbles`): brep-bench's
crossed members fuzzed — their ten numbers jittered by a seed, each sweep built by `closed::ring` as
the runner builds it and, where built, held against the exact sweep at random points (a point is in
it where some pose of the roll holds it within the tube) — built only one time in four, and never
wrong: 52 sweeps, 12 built, each checked and placing every point it was asked as the exact sweep
does; 40 refused, none panicking. Within 5 % of the ranges three of eight built: the forward member
moved 0.015 off its plane is refused when its faces are sewn (three faces along an edge), 0.02 for
a curve fitted to 1.6e-4, 0.025 for a rim crossing not settled — 0.021 builds. Each refusal's class
(its words, its numbers dropped) shrunk to the fewest numbers moved off the member, those rounded
while it holds, is a gate of what is **not yet** built: a trim not joined to its corner or ending
beside one, a double curve not joined to its swallowtail point, a swallowtail point's depth within
the tolerance on no disc, no angle free for the windows' cuts, a switch's crossing off its partner
or its rim crossing not settled, three instants touching a meridian whole (refused at once); and
past the road, slow, a ring's contact's sheet fitted short along the roll, the boundary open along a
sheet's edge or a torus's piece facing behind, a sheet's pieces ending nowhere. The day one builds,
its test fails and becomes its build's. Three have: the ring road's refusals of a whole torus
(a contact sheet fitted short along the roll, the boundary left open, a sheet's pieces ending
nowhere) are now the tube road's to build (`closed::ring` tries it wherever the ring road refuses a
whole torus, not past a budget nor cut from a blank, the ring road's refusal standing where it
refuses too), each its volume cadrs's to 1e-6.

**The tube road's membership, and its charts in patches** (`tube::membership`, step 2 of
`docs/tube-trims-by-membership.md`; beside the present road, which reads none of it yet): a chart's
point is *kept* (nothing else covers it, or the far cover stands above nought), *covered* (another
instant holds it below nought: that far cover), *held* (the instants beside its own hold it) or
*unread* (past a fold, in a swallowtail point's disc, inside a hole's rim — the pinch's, a band's
seam — another chart's), `membership` over `Depth::reading`. Each chart is cut into **fixed patches**
(`patches`): a sheet into quarters of `θ` by stretches of the roll each turning the motion at most a
quarter turn (the rotation between poses summed over 512 steps, then cut evenly), an end pose into
quarters each way, the collar and a band one patch; their edges are **lines each patch beside them
shares** (`Patches::edges`, `sides`; a whole turn's last line its first,
`swept_membership::a_charts_patches_share_their_edges`), and what crosses an edge is **read once on
it** (`crossings`): the line read at a quarter of the feature in space; a sign change of the depth
between two readings halved to the tolerance in space, each end on its side, the far cover on the
covered side kept (the instant across, and so the face); a stretch of one sign halved where the
depth, 1-Lipschitz, could reach nought between its ends; a stretch with one end held or unread halved
toward it to the tolerance — a double curve beside the crossed reverse member's fold, a sliver 0.011
across between a reading nothing else covers and the fold, lay between a quarter feature's readings.
**Gated** by `swept_membership::the_half_turns_patch_edges_are_crossed_where_its_trims_cross_them` and
(slow) `…the_crossed_members_patch_edges_…`: every crossing of a patch edge by the present road's
traced pieces is one membership reads within four tolerances in space, and every one it reads a
piece's — or, where the zero set grazes the edge (a piece running along `θ = π` crossing it nine
times where membership reads its one touch; a double curve beside a fold whose depth changes by 4e-3 a
unit across it, the two crossings 5.4e-5 apart), the other within the feature with its depth within
four tolerances of nought. **A trim's end on a corner is no crossing**: where a trim by the roll's
end pose and a fold run out together on the roll's end (the crossed reverse member's sheet `−`), the
covered strip between them narrows to nothing, no place of the end is covered, and membership reads
the trim on every line short of the end and none on it (gate
`…a_trim_closing_on_a_fold_at_the_rolls_end_is_read_up_to_the_corner`). The crossed members' four
sheets: 28 crossings, the worst 1.3e-5 off (the tolerance 4.4e-6), each sheet's edges read in about
a second.

**The tube road's trims as stretches, patch by patch** (`tube::membership::stretches`, step 3 of
`docs/tube-trims-by-membership.md`; beside the present road, which builds from none of it yet): over
each patch the depth's zero set is traced by the road's own certified search and march (`round`, the
patch its rectangle) from the crossings its four edges were read to have, its inner edges the chart's
folds, discs and holes' rims; each piece is cut where the face across changes (`Tube::partner`'s
chart: a sheet, an end pose, the collar, a band) and where its covering instant passes the point's own
(the double curve turning back on its sheet), each cut halved toward its place along the chord, and
each end named — a patch edge, an inner edge, a change of the face across, a turn, closed
(`Ending`). **Gated** by `swept_membership::the_full_turns_stretches_are_its_trims` and
`…the_crossed_forward_members_stretches_are_its_trims` (the reverse's slow): the stretches and the
present road's traced pieces each within four tolerances of the other in space — each chord read
straight in the chart's parameters and mapped, not straight in space, which cuts through the tube (a
chord 8.8e-3 long stands 3e-5 off the sheet) — or within the feature along a graze with the depth
within four tolerances of nought between; and the changes of the face across within the feature of
each other; the corners (a fold's end on the roll's rim, where the sheet and the end pose touch and a
trace stops at the fold or runs to the rim as a rounding's) left out, both reaching them. The full
turn: 33 stretches, some 8 500 places, 12 changes of the face across; the crossed forward member: 27
stretches, 3 475 places, 8 changes. Traced patch by patch the sheets take about half the present
road's time (the full turn's 4 s against 8 s, the forward's sheet `−` 3.4 s against 4.8 s).

**A chart's windows cut across its trims where they leave no angle free** (`faces::crossing_windows`,
`cut_across`, `chained`; part of step 4 of `docs/tube-trims-by-membership.md`): a chart whose trims
leave no angle free (`windows`) is cut at two angles clear of its points alone — its swallowtail
points, the pinch's hole, every vertex on it — and each trim a cut crosses is split there, the
crossing settled on the double curve with the angle held (`settle`, as `met_by_cut` settles a
swallowtail point's cut), a vertex of both its charts; the cut is then arcs between its vertices in
order along it. A join crossed is refused by name. A chart whose trims leave an angle free is cut as
before, so every solid built so is the same to the byte (the crossed members and their
intersection). The forward member seen from 0.6 off its axis passes the windows so; a double curve crossing its
sheet's half turn, fitted short where its points held square to its polyline's segments jumped along
it, is fitted again held on a line turning smoothly (`Trim::at_held`); and over the stretched nets
(#1027) it builds, 15 faces, its volume cadrs's to 1e-6
(`swept_tumbles::the_trims_leaving_no_angle_free_is_built`, slow; the forward member moved 0.015,
refused at the sewing before, builds too: `moved_a_hair_is_built`).

**The tube road's solid is held to the sweep's boundary before it is returned**
(`tube::faces::held`, gated by
`swept_tumbles::a_tube_road_build_keeping_a_sheet_inside_is_caught_and_built_again`): each face read
at the points of a 4 × 4 grid over its parameters that lie in it, and at each the tool's least depth
over the roll (sampled 512 times, each least refined by golden sections) within a hair of nought —
`1e-4` of the solid's size, or 64 tolerances — else the build is refused there (`Unbuilt::Wrong`).
The tumble seen from its own axis was built with its folded sheet 0.15 inside the solid, every check
of its own passed and its volume 7e-4 off cadrs's: its sheet `+` folds from the roll's end back to
it, and the pocket beside the fold (covered by the end pose on one side, by an instant near its own
on the other) lay inside cells the depth's bound clears by nine readings where nothing else covers
the middle (`Depth::bound`, `Reading::Alone` — evidence, as it says, not proof), so the search traced
nothing on the sheet. A build so refused is **built again with each chart's depth held to the grid at
the feature** (`Tube::completed`, `seams`'s `unexplained`): the chart read on a grid of about the
feature in space (256 a side at most), and each grid edge between a place a far cover holds below
nought and one clear of it whose zero (halved to it) no traced piece crosses or stands within a
hundredth of a cell of seeds the trace again. Only so: a crossing no piece of the chart crosses may
be bounded all the same — a sliver beside a fold whose double curve is traced on its other preimage
and bounds this one as its partner (the crossed reverse member's sheet `−` has two, 3.3e-4 deep and
0.014 across, its solid right without them) — and halving the cells such evidence clears to the
feature everywhere instead fragmented the crossed members' traces (the forward refused, the reverse
9.8 s to 15.7 s). Built so it is 18.0818507296 against cadrs's 18.081851, every mesh vertex of it
within 1.5e-7 of the sweep's boundary; the crossed members, held, are their files to the byte.

**The near-orthogonal tumbles, built by the tube road** (brep-bench's
`swept/tumbling-torus-near-orthogonal` and `…-thick`, tubes 0.08 and 0.16; gated by
`swept_tumbles::the_near_orthogonal_tumble_is_built_by_the_tube_road` and
`…the_thick_near_orthogonal_…`, the slow tier): the torus turned 1.01 of the roll about a line 0.02
from its own axis, seen from a frame turning back the whole roll a degree from square, so its end
poses stand 1.26e-3 apart, each end torus all but on the other, and the sweep is a shell about the
surface the core circle sweeps. The ring road refuses both in its arrangement; the tube road builds
both, 12 faces each, every face held to the boundary, their volumes cadrs's to 1.2e-8 (13.5124801990
against 13.512480187) and 4.2e-7 (27.0249150120 against 27.0249145939). Four rules it took, each
general:
* **A far cover's least is settled in its basin where the reading's error would move its zero**
  (`tube::Depth::least`, gated by `swept_tumbles::a_far_covers_least_is_settled_in_its_basin`):
  `depth::cover` reads the least past a point's own contact only to its `within`, its instant
  anywhere the depth is within that of the least, and the zero set is read in space, `f` over its
  slope. Where the cover meets the chart at a grazing angle the slope is small, and a value off by
  `e` stands the zero `e` over the slope off: the end torus meets the sheet `+` at the roll's start
  8.8e-4 a unit from parallel, the least lies 3.9e-5 short of the roll's end and 1.7e-8 deeper than
  the cover's reading there, and the rim's zero stood 1.9e-5 off the branch the march follows — no
  step left it ("the zero set's march stalled"). So where the reading less the basin's least,
  settled as `along` settles a branch, exceeds `within` times the depth's slope in space, the
  settled least is the field's; elsewhere the reading stands. Settled everywhere, a least within the
  rounding of the roll's end read as an instant just inside it moved the cover from the end pose to
  a sheet there: the half turn's and the crossed reverse member's switches beside their rims were
  refused ("its rim crossing not settled").
* **A curve fitted short evenly is fitted again where it misses** (`faces::fitted_graded`, after
  `fitted`'s 4096 even points): each interval whose quarters miss halved, and its neighbours where
  they would stand more than twice as wide (`graded`, as a net's rows are). The double curve of the
  sheet beside the roll's end with the other end's torus turns on a radius of 8e-5 within a run a
  unit long, and 4096 even points fitted it only to 1.6e-5. A curve that fits evenly is fitted as
  before, to the bit.
* **The end poses' meeting ends at the vertex its end's role names** (`faces::met`): on the contact
  circle a sheet's rim where the roll starts, at a switch to the end pose a sheet's rim where it
  stops — the arc between the two is 2.9e-5 long, its switch and its end within one step of the
  trace, and both its ends were read as the vertex nearest its one point.
* **A window's cuts stand clear of every trim's chords** (`faces::windows`), not of its points
  alone: the thick one's trim beside the roll's end ran 0.07 of a radian in one chord, and its
  sheet's cuts stood inside it, across the trim, and the faces did not close.
**Its time: the depth's bound from its second order** (`tube::Depth::second_order`, beside
`Depth::bound`'s Lipschitz floor; gated by
`swept_tumbles::the_depths_bound_holds_its_cells_beside_a_near_miss`). Along every rim, over the
half of it the other end's torus does not cover, that torus stands inside the sheet by under 1e-3 —
a near miss the length of the rim — and the Lipschitz floor `d(m) − within − reach` clears a cell
only once its reach is under that gap: 5.2 and 6.2 million certified covers, 0.36 to 0.74 million
cleared cells a half sheet. On a sheet or an end pose (no pinch, band or swallowtail disc), where
the Lipschitz floor does not clear a cell, its depth is bounded from the second order: at each
instant the tool's depth `D(y, τ) = g(M(τ)⁻¹ y) − r` has a unit gradient `n_τ` and a Hessian at most
`K = max(1/g, 1/ρ)` (`g` the distance from the core circle, at least `r + min(0, d − within)` at
every instant, less the reach; `ρ` from the axis, at least `R − g`, held above `R/2` over a window
of the roll about the covering instant `τ_c`), so `D(x(u), τ) ≥ D(x(m), τ) + n_c · Δ − |n_τ − n_c| ϱ
− K ϱ²/2`; `n_c · Δ` is bounded over the cell by the chart's rates (`Over::lambda`: the spine's or
the end torus's first order at the middle, its bend — `|S_θθ| = R`, `|S_θt| ≤ Ω R`, `|S_tt|` from
the middle's by its rates — and the tube's normal's turn); and the gradient turns over `δ` of the
roll at most `(Ω + V/ρ) δ + (V_m δ + (A + V²/ρ) δ²/2)/g` — the point's motion across the meridian
half-plane (`V_m`, its speed there at `τ_c`) at `1/g`, round the axis at `1/ρ`, the frame's spin
`Ω`. Outside the window an instant loses at most the reach (1-Lipschitz). The far cover's least less
that loss is proved over the middle's far stretches by the cover's own floors (`Tube::far_floor`),
and the covering instant's own depth plus `λ + K ϱ²/2` is a ceiling. The cell's reach is no less
than the chart's rates bound it (the nine points' chords fall short of its arcs), and the Lipschitz
floor subtracts the cover's `within` (it did not: the reading is the least only to it). As the
Lipschitz floor, both read the far cover of the middle's far stretches. Counts, the tube road alone
(`tube_profile … build`, covers read and cleared cells by chart; the near-orthogonal pair on a
loaded machine):

| case | covers before → after | sheets' cleared cells before → after | volume (unchanged) | time before → after |
|---|---|---|---|---|
| near-orthogonal | 5 187 780 → 142 287 | 357 508 / 523 441 → 9 653 / 10 031 | 13.5124801990 | 352 s → 12.7 s |
| near-orthogonal-thick | 6 184 367 → 154 163 | 361 626 / 735 112 → 12 140 / 12 652 | 27.0249150120 | 561 s → 15.6 s |
| tumbling torus | 18 515 → 22 085 | 216 / 323 → 508 / 1 126 | 25.2750727787 | 3.4 s → 3.8 s |
| half turn | 25 442 → 26 775 | 31 / 67 → 33 / 67 | 12.2377154878 | 4.3 s → 5.4 s |
| eighty | 6 207 → 6 222 | 29 / 39 → 29 / 40 | 10.9393141712 | 1.6 s → 1.2 s |
| full turn | 80 237 → 85 476 | 856 / 1 370 → 1 539 / 1 370 | 23.6738858153 | 15.3 s → 13.2 s |
| thin | 152 488 → 153 076 | 574 / 8 821 → 750 / 8 787 | 0.6963027945 | 51.5 s → 47.5 s |
| crossed forward | 60 395 → 73 942 | 278 / 1 208 → 278 / 1 209 | 16.6109998153 | 8.1 s → 11.2 s |
| crossed reverse | 62 056 → 63 606 | 785 / 735 → 786 / 735 | 13.7898471844 → …845 | 16.8 s → 22.7 s |

The crossed members are pinched (the second order is not read there): theirs is the Lipschitz floor's
`within` alone. Where a reach proved over the cell is longer than the nine points' chords (the tumbling
torus, the full turn) the cheap floor clears fewer cells, and the second order clears most of them.

**A ring's sweep read for depth by sampling** (#942, the depth trim, `swept::depth::Sampled`:
the reading for a path that encloses nothing, no proof; where the path encloses its motion,
`depth::cover`'s certified march is the reading): the sweep is the union of
the tool's poses, so a point lies in it by the least over the roll of the tool's signed distance at
it (`Ring::signed` at `pose(t)⁻¹ x`), each basin the samples show settled by golden section, and a
candidate sheet is on the boundary exactly where no instant but the point's own holds it
(`depth::Sampled::cover`: the own basin taken out — the own instant a sample, with samples halving in toward
it until the roll reads no difference, so a partner closing on it is parted from it; a least at
nought to the depth's rounding is the own touch read again). The instant holding a point names the
tool's point there, so a seam — the edge of what is kept (`Sampled::edge_on`, halved to a quarter of
the tolerance; its kept end may be held by under the tolerance, on the boundary to it), traced as a
graph over one parameter with its chord sagging within the tolerance (`Sampled::seam_over`) — carries
both faces' parameters by construction. On the ring along a spline it reads each tube kept on one
side of the bottom meridian only (tube 0 in front of θ*, tube 1 behind), the stretch beside θ*
held by under 1e-7 (the sliver, its fold and B′ within that of one another), the strip's touching
half held by no other basin at all, and the start pose keeping, besides the quadrant behind θ*
below the rim, a wedge in front of θ* beside the rim, held from beyond by tube 0 at an instant 0.12
of its angle on, its width falling to nought at the corner — the corner one point all five pieces
meet at (`swept_depth::a_rings_kept_pieces_bound_its_sweep_by_depth`,
`swept_depth::the_start_wedges_seam_is_traced_into_its_corner_with_its_partner`).

**A ring touching a meridian whole, entered by depth** (#942, the depth trim, `swept::touched`):
cut from a blank its other whole-touched meridian sweeps clear of (`closed::ring_cut_from`, and so
`cut_from`), a torus whose meridian the instants touch whole is entered over exactly what bounds
its sweep, and never through the road's fitted tubes. There the contact off the meridian is one
parallel each side, `n · v = 0` solved round the tube at each angle (divided by `sin(α − θ)`, its
rate by `α` on the meridian itself), and each parallel's sheet folds exactly at the meridian — the
road's reader labels a stretch 0.008 round it a fold by its `s''` threshold, `s''` being cubic
there, which put one tube's touching faces on the wrong leaf and its kept leaf's edge 0.0114 off
the strip's corner. Read for depth (`depth::Sampled::cover`, the roll sampled at the bar's grain — a cover
whose basin is narrower than that can be missed, where a certified march along the roll could not):
of each parallel's sheet one leaf is kept whole and taken from the meridian (its seam 6.9e-8 off
the true edge of what is kept, against the bar); the meridian's half between the parallels that
nothing beyond holds is the strip; and at each end of the roll the other leaf, where it stands
outside every instant from its rim on the end pose's tool, is kept up to where it crosses that tool
again (read as a graph over the angle: the crossing's partner is the end pose itself, measured at
t = 0.01 – 0.05, so that curve is also the edge of the wedge the end pose keeps). Each is its own
sheet over its closed form, fitted quintic to `K2_FIT` of the tolerance: a leaf over the angle from the
meridian to its equator and the roll, the strip over the fraction round the half and the roll —
the leaves and the strip on one set of instants, so the strip's sides are the leaves' seams — and
an end piece over the fraction from its rim to its crossing and the angle, its corner one point.
Toward the corner the piece stands within the rounding of the tool all across and no sign places
the crossing; below the angle where it stands within the fit of the tool all across, the crossing
is taken on a quadratic in the angle through nought, each place of it held to the tool within the
fit — where the seam lies there is the bar's question, its points on both faces the tolerance's.
Every meeting is given: each sheet with the tool at either end in its rim, the strip with each leaf
in its seam, an end piece with its tool in its rim and its crossing, and touching its leaf and the
strip at its corner; so the arrangement seeks none between two sheets. **Of the tool at either end
only what depth keeps is entered** (#942, the ring's ends kept): the quadrant on the side of the
meridian the roll does not go — between the strip's rim on the meridian, the two branches' rims on
that side (a kept leaf's, or where the leaf kept is the other one, its end piece's) and the
meridian at the equator — and beside it, for each end piece, the wedge between its own leaf's rim
and its crossing, closed by a meridian where the farther of the two reaches the other, clear of
the blank; the torus's own frame turned so the meridian stands at `u = π`, its seam round the axis
at the far meridian, and the quadrant parted at the outer equator, the seam round the tube, so no
face crosses one. The part beyond the meridian beside the strip is not entered: the strip leaves
its rim tangent to the tool there, and a whole torus put the two on one side of the edge to
second order, standing 1.3e-9 rad apart at the edge and 6.5e-6 a full step in — ordered only by
the fitted tie's step to its farthest depth, where they stood 1.3e-8 the other way (with the tie at
1e-12 the build was `Wrong`). Kept alone, the quadrant leaves the edge on the far side from the
strip, half a turn apart, and no order rests on a rounding. A branch whose kept leaf ends on the
side beyond the meridian with no end piece there, or an end piece on the quadrant's side, is
refused by name. The cells are classified by membership as before; the candidates no longer close
on themselves, but every place of the sweep's boundary in the blank lies in one of them, so no
cell straddles it (the judge would refuse one that did). Moved by an ulp or a millionth — a control
point, the radii, the centre's height, the block's top, the roll's ends within the curve's domain
— it builds the same seventeen faces, each volume within what the move sweeps
(`swept_rings::the_ring_along_a_spline_builds_at_its_inputs_moved_by_an_ulp_and_a_millionth`, slow
tier). **The symmetric limit.** A meridian is touched whole where its normal velocity reads nought
within the rounding (`Ring::touched_whole`, `HALF_READ` of its scale), not the tolerance: the ring
moved along the path's tangent by 1e-6 touches none and the road refuses at its outer equator; by
1e-9 or 1e-10 it is still read touched whole, and the residual `n · v` on the meridian, divided by
`sin(α − θ)`, is a pole no fit holds — refused by name at the meridian (`Curved`), not `Failed`;
by 1e-12 or an ulp it builds. A build there would read the residual as the rounding it is (the
sweep stands within 1e-9 of the symmetric one, under the tolerance): not done. Refused by name, `Curved`
where it reads so, wherever this is not what depth says (the tool no torus, the far meridian or a
leaf's equator in the blank, the contact not two parallels, a leaf kept on both sides or neither,
any kept sheet's place held from beyond by more than the tolerance); with no blank, the road's
refusal at a meridian touched whole stands. **To serve `closed::ring`** (no blank, the box its
domain) the same construction needs the far meridian too: its strip, entered as the near one's
(which half nothing beyond holds read there on its own); each leaf over the whole half turn from
one meridian to the other rather than to its equator, which leaf is kept read near each meridian
— the leaf kept beside one may be held beside the other, and the seam where it changes is then a
cover's edge across the leaf, which no leaf is cut along yet; and the end pieces bounded where
they reach either meridian. Not entered: `ring` keeps its refusal
(`swept_rings::a_ring_carried_along_a_spline_touching_its_meridians_whole_is_cut_from_a_block`
asserts it). The bench's ring along a spline, its runner's frame,
a bar of 0.005 and the tolerance of its size: built in 2.8 s (entered in 1.2 s, arranged and
judged in 1.5 s; its sheets quintic, so a reading span by span — its area, 2.8 s — has a few
spans to read where the cubic fit gave hundreds), closed, volume 10696.461766 (the peer kernel's 10696.4618), five B-spline faces and the
block's six planes, membership (sampled, above) agreeing at seeded points over the groove and its volume counted
by forty thousand of them within three standard errors (56.49 ± 1.28 against 55.54)
(`swept_rings::a_ring_carried_along_a_spline_touching_its_meridians_whole_is_cut_from_a_block`,
`swept_rings::the_rings_groove_counted_is_the_blocks_volume_less_the_cuts`). **Membership along a
path that encloses nothing** (`Trajectory::General` whose `Path` gives no `stretch`, as the bench's
runner's does — it gives poses alone, and nothing bounds their rates) stays `Unbounded` for every
reader of `member::Swept`, and is read at the carried point's greatest sampled speed,
`|v(M(t)⁻¹ x)|` over 4096 equal steps, only where it is asked for by name (`Swept::sampled`, set
by this entry alone for its cells and its judge): no proof, as the depth trim's own reading is
none, and the gate's membership agreement is read so. The end pose's kept quadrant comes out as
two faces either side of the torus's own seam parallel (`ψ = 0`, its outer equator, which runs
through the quadrant and which turning the seam round the axis cannot move): six torus faces where
the peer kernel has four.

**K2's patches: the closed class under any rigid motion (#780 L3, `brep::swept::patches`):** a
sweep under a motion no constant twist takes, nor a path of pieces (`Trajectory::General`, a frame
along a path #398; a `Relative`), is built on the closed class's one arrangement
(`swept::closed::closed`, `cut_from`) from three candidates: the tool where it starts and where it
stops, whole, and the sheet its contact sweeps over the roll. The tool must be a **convex solid of
revolution** (`Revolved::read`: every face a plane square to one axis, a cylinder, a cone or a torus
about it, or a ball centred on it, its meridian one chain from the axis round to the axis turning one
way); anything else is refused by name before anything is built (`Unbuilt::Curved` at a point of the
face, `swept_patches::a_tool_no_convex_revolution_under_any_motion_is_refused_by_name`: a box, a
whole ring). **The contact is read per tool, at each instant, in a pencil of half-planes** about the
line through the tool's centre along its velocity: each half-plane cuts the convex tool in an arc
along which `n · v` changes sign once, its root the contact there (on a sharp edge where the edge's
fan holds it). A half-plane holding no one root, a contact crossing a sharp edge straight from one
face onto the other (a fan of no width, between a fan's piece and none), or a contact whose pieces
(each on one face or one sharp edge, joined where it crosses a seam or reaches an edge) change over
the roll, is refused by name (`Curved`). The chart is transverse to the branch locus, so the patch is not cut there; a
piece on an edge is read along the edge's circle, where the pencil's angle runs as a square root.
The sheet is a quintic net over (the fraction round the loop, the roll) fitted until halfway
points stand within a tenth of the arrangement's tolerance (`K2_FIT`), cut into a tube of faces at
the pieces' joins, its rims the contact at the end rolls. **Every meeting of the tool at an end
pose with the sheet is given** (`topo::Given`, R5): the piece's iso-curve at that roll on the
faces holding it (an edge's piece on both its faces), nothing on the others — the sheet stands
nowhere inside the tool at an end pose — so nothing is sought between them (a bull-nose slid at a
lean, its end poses' touches sought, took 20 s; given, 0.8 s). The tool at an end pose is turned
about its own axis so its seams stand clear of its contact there (#810's `seam_away`), and a ball
laid anew with its poles along its centre's velocity, so its touch circle passes no pole
(`patches::posed`). The
sheet stops at its rims: carried on past them, its flap's section on a blank's face the tool stands
across where it starts was tangent to the tool's section there, and the cell between them misread
(refused by the judge, never returned wrong); stopping there, the sheet's section ends on the
tool's. Held (`tests/swept_patches.rs`): **a ball along a
spline frame is its fitted tube** — `path.sv`'s ball, to 1.2e-9 of the canal class's own fitted
tube built apart (`canal::tube`) and of `π r² L + 4/3 π r³`, to a Monte Carlo of the definition
and to membership (`a_ball_along_a_spline_frame_is_its_fitted_tube`); a bull-nose slid at a lean
read instant by instant is the constant twist's build to 1e-8
(`a_bull_nose_slid_at_a_lean_instant_by_instant_is_the_slides_sweep`); a bull-nose screwed beside
the axis, which the constant twist's road refuses (`Curved`), to 1e-6 of a volume worked apart
(`a_bull_nose_screwed_instant_by_instant_closes_into_its_sweep`); and **a bull-nose along a spline
frame** leaning 30° toward where it goes, to 1e-6
(`a_bull_nose_along_a_spline_frame_closes_into_the_volume_its_faces_advance_through`). The volume
worked apart (`swept_patches::advanced`) holds where the tool enters each point once and leaves it
once: what the tool holds where it starts and `∫ ∫ (n · v)⁺ dA dt` over its faces, each ring's angle
cut where `n · v` or a clipping height changes sign and the meridian where either first reaches a
ring, read in a cosine substitution that takes the square root out; each such volume is itself held
to a Monte Carlo of the definition (the tool's poses over the roll carrying each point back).
**Dispatch** (the kernel's, `brep::swept::dispatch`, #721 F1c; `Closed::general`): a sweep every other class refuses,
whose motion is no constant twist and which `closed::reads_general` takes — the tool a convex solid
of revolution, its contact read round the pencil at 65 rolls with the same pieces at each, its
centre's path coming back nowhere (`patches::admits`) — is the closed class's ("any rigid motion");
**a path of slides and turns is taken where each piece's own reading of the tool takes it** (`legs`, as
the build reads it, #880), asked before the pencil, which reads no pin standing square to its path
(`swept_dispatch::a_pin_along_a_path_of_pieces_is_admitted_to_the_closed_builder`);
otherwise the first class's refusal stands (a lens rolled with its pole in contact at every time,
its contact crossing its sharp rim with no fan, keeps `Stationary`; a drafted disc whose path loops
three times keeps the planar subtraction's `Slabs`); the build carries the blank back into the tool's placing, cuts it there and
carries it out (`brep::sweep::closed::cut_on`); a model unit other than the millimetre is the
trajectory scaled, part by part (`Trajectory::scaled`). Drawn: `solid_sweeps/spline_mill.sv`, the bull-nose riding
`path.sv`'s spline with its round sunk in a block, the block less what the mill holds below its top
where it starts and `∫ ∫ (n · v)⁺ dA dt` over its faces below the top, to 1e-8, its STL agreeing with
the field and the page's stepped build held to the export
(`solid_sweeps_examples::the_bull_nose_along_a_spline_cuts_what_its_faces_advance_through`). A sheet
that folds (its area factor `|Σ_u × Σ_t|` below a thousandth of its rates', or its normal turning
against the way out from the tool's centre: `Folded`) or comes back onto itself (the tool's centre
back within twice its reach after running half a turn of a circle of it, the canal's B2 for any
convex tool: `Returns`) is refused by name at the fitted points, sampled, the judge seeing what falls
between (`a_sheet_folding_or_coming_back_under_any_motion_is_refused_by_name`). **Left open**: a tool
no convex solid of revolution; a contact whose pieces change over the roll (a contact reaching an
edge or a seam partway: the patch cut there, step 6); a fold cut where it lies and a returning sheet
entered in stretches (L1's, under such a motion); and the sheet carried past its rims.

**A prism under a motion that keeps a plane, swept closed (#880 Q2, `brep::swept::planar_solid`):**
a sweep with no blank (`swept::closed::closed`) whose motion is no constant twist nor a path of
pieces, but every pose of which turns one plane in itself, the same face up (`region::keeps`, at 17
rolls and then on the region's own grid), of a tool standing along that plane's normal — every face
a cap square to it or a side along it, read from the B-rep (`subtraction::Prismatic`), no side
leaning — is asked this before K2's road: the swept solid is, slab by slab between the tool's caps
(`Prismatic::slabs`), the region its section sweeps in the plane carried through the slab. The
region is the planar classes' (`region::SweptRegion`): each side's contact, each corner's path,
each edge at an end pose where the roll is no whole period (`Setting::alike`), kept where it stands
outside the section at every pose and linked into loops. **It reads no blank**: its box holds every
pose of the section (sampled four a degree) with a quarter of the section's size and the farthest a
point moved between two samples to spare, and a loop that runs along the box is refused (`Failed`),
never built. Each stretch is a cubic B-spline from corner to corner fitted within a tenth of the
tolerance (`region::profiles`), each loop's prism extruded through its slab (`build::prism`), the
slabs and pieces united, and the solid judged by membership before it is returned
(`closed::judge`). A region whose boundary folds is `Folded` with its point; any other refusal of the
region's is `Failed` saying what it saw and where. Two stretches crossing at a grazing angle — two
corners' traces at a lobe's apex, each kept past their crossing as far as the keeping test's
tolerance reaches along so shallow a meeting — are paired where their ends lie within `grazing` of
each other and their crossing is found (`region::joined`), where before only `loose` was. Held
(`tests/swept_planar_solid.rs`) on brep-bench's three cases of the kind: **the square on a planet
carrier** (a whole turn, 39 faces) and **the plus in mesh with a wheel** (a whole period of 540°, an
annulus whose hole is the wheel left standing, 47 faces) each to 1e-6 of the area the definition
gives in the plane, read line by line on the exact section — the polygon at 9000 poses and each
edge's quadrilateral between two, so each corner's trace is filled to the square of the step — the
square's surface also to 1e-7 of twice its region's area and its boundary's length through the
height, both read ray by ray from the axis (`ring_by_rays`: on each ray the poses' intervals run
together into one, each extreme refined at every local extreme of a grid; #880 E4, where cadrs's
surface is 0.0705 larger with the same volume) — and
**the rack's tooth space**, its swept solid cut from the blank by the ordinary Boolean, to 1e-6 of
the volume next.BREP and cadrs agree on, at a billionth (4e-11 off); each written as a closed STEP B-rep.
**Cut from a blank too** (`cut_from`): the same road, its solid cut from the blank by the Boolean —
**the key carried along a spline** (`swept/key-carried-along-a-spline`, a frame along a cubic
Bézier, `trajectory::Along`), once K2's `Curved` at the key's corner, its swept solid held to the
definition's area in the plane and the grooved block to the volume OCCT and cadrs agree on and
their area, at a billionth (2e-12 off; `a_key_carried_along_a_spline_grooves_a_block`).  The
keeping test reads a stretch of the roll at its ends alone below `KEEP_STEP` of the roll, or, for a
point moving faster than the tool's reach a unit (a roll that is no angle: a curve's parameter),
below as far as `KEEP_STEP` of a turn at that reach moves it — at a roll's floor the key's corner
sliver, covered for 5e-4 of it, was kept and the region left open.  The drawing's sweeps still
reach these cases by the blank-scoped planar classes (`reads_general` does not ask this, #699). **Left open**: a drafted tool (its stations lofted, as the
subtraction class lofts them); a tool standing along the plane's normal under a constant twist,
which the arrangement builds exactly. **A box along a spline frame** (#880 T1d, once `Folded`):
`path.sv`'s frame keeps the box's instant centre on the line of its side through the frame's
origin, a corner, so three rules hold of the region's candidates. A side's contact within a
billionth of its length of an end is no point of the side's (`Kind::Line`) but the corner's, which
carries it — read with the rounding of the side's parameter, it stood either side of the end and its
walk turned about. A corner's side whose `n · v` is nought there — the corner moving along it — is
read by its rate along the side away from the corner, which says which way the side turns off the
corner's path (`Kind::Corner`), its normals the sides' own where the fan reads one of them (a part in
1e11 off, a speed of 40 reads as motion across it). And where the turn changes sense within the roll
(`region::turning_back`, the spline's inflection) every edge is held at that pose as at an end pose:
there the motion is a slide for an instant, a side along it in contact all along, and the corners
carrying the boundary before and after stand that side apart. Held
(`swept_patches::a_box_along_a_spline_frame_is_its_sections_planar_sweep`) to membership and to
1e-7 of the area the definition sweeps in the plane, read on lines turned 0.3 rad off every end
pose's side (1.3e-9 off).

**An upright tool of revolution under a motion that keeps its plane, swept closed (#880 T1f,
`brep::swept::upright`):** a convex tool of revolution with flat ends (`patches::Revolved`) whose axis
stands along the normal of a plane every pose keeps (`region::keeps`) has, at each height, a disc
for its section, which a turn about the axis leaves where it is: the section at height `h` sweeps the
points within `ρ(h)` of the path `c` its axis's foot runs, and the swept solid is `{(p, h) : d(p) ≤
ρ(h)}` — no contact read under the motion's twist, so a face touched whole is no trouble (under a
translation the flat bottom has `n · v ≡ 0`, and K2's pencil, one sign change a half-plane, read the
bull nose's contact to 1.92 and no closer: brep-bench's `bull-nose-along-a-looping-spline`, refused
`Failed` before; K2 now refuses such a face by name before any fit, `patches::touched_whole`: a flat
end square to the tool's axis whose `n · v` is nought all over it, the twist turning about nothing
but the axis and the face's middle moving in its plane, each read within half the rounding's digits
of the instant's speeds — `Curved` at the face, gated on the mill and a flat-ended cylinder,
`swept_upright::k2_refuses_by_name_a_flat_end_its_translation_touches_whole`). Asked before K2
wherever `planar_solid` reads no prism; K2 is asked where it
refuses, its refusal standing where K2 refuses too. **The sheets**: each piece of the meridian a slab
over `σ ∈ [0, 1]`; at each `σ` the region (`region::SweptRegion`, the disc its section) runs along the
path's offsets `c(t) ± ρ N(t)` (the **sides**, by the roll) and the discs at the end poses (the
**ends**, by the angle, each over the half its sweep leaves behind it, between its two **joins** where
a side meets it); a sheet is boundary where no other instant comes nearer than `ρ` less the
tolerance (the **cover**: the path's nearest point, its feet sampled and every stretch whose bound —
the nearer foot less half the farthest the path moves between two — does not clear the best read by
a golden section). **Double curves**: the region's corners at the stations (16 over a curved slab)
lifted through the slab by continuation in `(p₁, p₂, σ)` (a step settled on the plane square to the
way, halved past a tenth of a radian's turn), a seed on a curve traced already skipped; a pair on one
side is read in its chart `(m, h, σ)`, the residual divided by `2h` — every place of a sheet is its
own double point at `h = 0`, a plane of roots Newton's method fell onto beside a birth. A curve ends on
a rim, on a join, where a third instant covers it — **the triple point**, its pair and the third foot
settled together (`|q − c(t₃)| = ρ`, `(q − c(t₃)) · c'(t₃) = 0`), its third foot read where the cover is
plain (at the bracket's end the three tie to the rounding), each other curve reaching it snapped to
its feet — or where its two instants on a side merge: **a swallowtail's birth**, its stretch into the
birth read in its normal form, `m` and `σ` quadratics in `h²` by least squares through the divided
form settled at halvings of the parting while its part along the normal reads to half its digits
(`h³` past `√ε` of the roll's: that part is `O(h²)`, read with the rounding's `ε|P|/h`, and at a
smaller parting `m` was noise, its interpolant through 0.42 reading 3.8), the birth its limit, and
held where its points are the double points they stand for within the fit. A curve turning back in
`σ` (an island's apex) is traced through its turn. **The parts**: on each sheet the curves, its rims
and joins, and from each birth a cut straight across to the rim the swallowtail opens away from (so
no face meets itself along its double curve) are walked as a planar graph; a curve ending meeting
nothing, a curve closing inside the domain, or a curve whose two sides are not one kept and one
dropped (a cut's both kept) is refused by name. A side's part is a net fitted over its box grown by a
trace's step (the apex lies between traced points: read off them, the box stopped short of it, an
edge 2.1e-6 off), each edge on it with its own pcurve — a double curve's place on it fitted on the
same parameter, any other edge a line in `(p, σ)` — since an inverse seeded across a swallowtail's
folded tongue landed on its inner leaf (6.5e-6 off); an end's part the tool's own face posed, its
frame turned about its axis so its seam stands opposite the half's middle, its loop unwrapped in
every parameter the surface repeats in through each edge's middle (its rims span half a turn; the
torus's `v` read its bottom rim at 3π/2 and the join's middle at −π/4, and the mesher, asked such a
loop, refused at a coarse sag and ran on past fifteen minutes at a fine one) and turned by its
places' area. A net grows each way by its own misses (a wall, linear along `σ`, keeps 8 rows). A double curve is laid in pieces, each where one coordinate of `(p₁, p₂, σ)` the curve leans
at least 30° off its plane, read with that coordinate its parameter — settled on the plane where it
has its value, the implicit function's own smooth chart; projected across a polyline's chords the
curve's rate jumped at each, and across a spline the read was only as smooth as the spline. A
piece is fitted whole where 64 spans hold it, else halved at its middle traced point: a piece whose
coordinate's chart turns just past its end (the island's apex) took 2048 spans whole, and each face it
bounds read its area in 6.9 s (`props::area`; 0.55 s halved — brep-bench's runner, its build, area,
volume, check, mesh and STEP, 17.3 s then and 4.9 s now). Every curve and sheet is fitted within a
tenth of the tolerance, as K2's and `planar_solid`'s are: a shared edge then stands within a fifth of
it of both faces it bounds. Caps
are the regions at their height; the faces sewn (`sew::sewn`), the solid judged (`closed::judge`)
and cut from the blank. **Built**: brep-bench's bull nose along a looping spline through the bench's
own call (`swept_upright::the_bull_nose_along_a_looping_spline_is_its_bench_volume`: 24 faces,
10956.986456, 2.5 s, most of it the corner slab's curves and the judge; its corner slab's six double curves, one
triple point at `σ` 0.47039, births at `t` 0.42333 and 0.57667, `σ` 0.39746, where the path's radius
of curvature passes the corner's), its volume within 2e-6 of the regions' areas integrated apart
over the corner (`bull_probe`) and 4.0e-6 of cadrs's 10956.9424 (whose reading is that much low),
its mesh's volume within a tenth of its sag over its area (+0.036 at a sag of 1e-3, +0.003 at
1e-4), its points agreeing with the definition read with no kernel and its groove counted to it
(`…_agrees_with_its_definition`: 20 000 points), its closed sweep with membership
(`the_bull_nose_s_closed_sweep_agrees_with_membership`), and built again with a pole moved by an
ulp (the same volume to the digit) and by 1e-6 (within 3e-9), the births then parted
(`the_bull_nose_builds_with_its_poles_moved`, slow tier). **Its edges, under the same path**: a
motion turning about the plane's normal is read (the mill carried by `trajectory::Along`, the frame
along a cubic turning with its tangent: 10 faces, 1036.41 for the closed sweep), but a path that
encloses nothing — read only by evaluating, as brep-bench's runner frame is — is refused by the
region's reading itself (`region::Keep::outside`: a point is kept outside the section between two
grid poses by the point's speed bound, `Trajectory::inverse_point_speed_bound`, which only a path's
own enclosure, `Path::stretch`, gives; with none, no stretch is kept and the loop is the box's, "reaches
past the box held about it", as `planar_solid` refuses a disc prism under the same frame). A meridian
meeting its axis other than in a flat end (a ball end, a pointed taper) is not read: the region of a
disc of no radius is the path, no region, and the end's sheet closes to a point. Under the looping
path the ball end then goes to K2 and is refused `Curved` at its flat top (touched whole); the pointed
taper is read by `planar_solid` and refused by its own judge (`Wrong`, nothing returned); a concave
meridian is refused `Curved` by K2's reading of the tool; a flat step is a prism's slabs, built by
`planar_solid`.

**The generating class's reading is the kernel's (#721 F2c):** a tool point's contact chart under
the trajectory, its form read once of the trajectory's structure (`brep::swept::generating::Form`:
a turn, or a turn seen from a turn, a sinusoid in the roll; a slide seen from a turn, a rack, a
line in it — `Form::normal_velocity`, a `NormalVelocity`, its roots `ContactTime`) and its
contact times over the roll (`Chart::new`, the lowered trajectory, its form and the roll:
`Chart::at_point_normal` for a point carrying a normal, `Chart::at_surface` for a surface's point,
each a `TimedContact`), the cutter sectioned at its stations (`brep::swept::cutter`) and its
stations' contact curves traced into the candidate sheet (`brep::swept::trace`) are in
`cad-kernel`; `contact_trace::…` and `cutter::…` below name `brep::swept::trace` and
`brep::swept::cutter`.  The chart reads each screw's axis as the unit axis the trajectory holds.
A trajectory with no chart the kernel refuses by what it is (`Uncharted`: a motion that is no turn
and no turn or slide seen from one, one at a pace, one evaluated), and `Family::normal_velocity` and
`SweepContacts::chart` say that as the drawing's steps say it (`Family::uncharted`), the words
unchanged; a point's own failures (no normal, coefficients that overflow) are its
`PointContactError`.  The chart is held on trajectories built by hand, seeded, to the
contact function of the trajectory's own pose and rate, each contact time it finds to being in
contact, and each refusal to its kind (`tests/surface_contact.rs`,
`a_generating_sweeps_chart_is_read_off_the_trajectory`; sampled).  A turn of no ratio is the
slide it is, so seen from a turn it is read as a rack, and an observer of no ratio is a frame at
rest.  `SweepContacts::at_point_normal_over` and `at_source_over` read the kernel's `Chart`
(`SweepContacts::chart`), and the tracer is handed it (`Tracer::chart`).  The
move was held as F2b's was: a temporary hook wrote down, at full precision, every traced sheet the
core suite makes (50 distinct), every surface point's contact times (37,570,280 distinct readings)
and every chart and point's contact times read through the solver, before the move and after —
every sheet and every surface point's times the same to the bit, and every chart and point read
after the same as one read before, none new.

**A traced sheet is laid in its cut's own scale (#904 A3):** the reach (`Cutter::reach`) asks every
piece of a section loop at the same number of places (`REACH_SAMPLES`, and each convex corner's fan
at its middle), however long, and its walk is the complement of the longest stretch of faces missed
between two hit, by their length — at a fixed 0.3 mm the pair at 0.625 missed the crown tooth's
0.24 mm tip, and a tie of face counts turned the walk the wrong way round the tooth. A cutter of
revolutions' cut has a unit (`Tracer::unit`): the length of the faces that walk runs over at the
band's middle station (`Loop::walked`) over `REFERENCE_WALK`, 13.7855 mm, the configured pinion's
crown tooth's at the mill its balance of profile radii found, where the construction's lengths
were set (at the mill its balance finds since #904 it walks 13.702 mm, a unit of 0.994). The rows' and columns'
spacings and the trace's step, how far a curve first runs out of the blank, a fan's walk
(`Loop::scaled`, `TURN_SCALE`), and the gross fit's distance, its local trust and how near the
blank a withheld contact is held, are each that many times their constant. A stated tolerance stays
a physical length (`Tolerance`), as the sector's side clearance (`sector::MARGIN`) does; a screw's
sheet keeps its own spacings, and a prism's cut stays at unit one (open): its stations are
millimetres along it and a drafted prism's crease fan is laid when the cutter is read
(`CREASE_SCALE`). Moving the bar's cap off unit one moves `prism_caps`' and `bar_end.sv`'s volumes
by up to 5e-6 either way (from 0.5 to 2 of it), past the 1e-6 and 2e-6 they are held to, so its
scale waits on the fit's own scatter there. So the hypoid
pair with every length scaled (the cutter stated with the rest, the shift its balance finds the
same) is traced as the pair is, and built with the same faces
(`brep_export::the_pinion_scaled_is_built_as_the_pinion_is`, at 0.625;
`each_member_of_the_pair_is_built_alike_at_every_scale`, slow;
`hypoid_machine::the_face_mill_scaled_is_found_scaled`). What scaling no longer moves, resolution
still does, and the configured pinion's cut holds only near its own unit (open): traced at 0.97 or
1.02 of it a station beside the blank finds no contact near its neighbour's, and at 0.95 or 1.05
neither row placement fits within the gross bars — by walk length the fit turns 21° from contacts
a quarter millimetre outside the blank by its first rows, and by length in space a column whose
curve is short in space crowds its rows and the fit's normal turns 90°. The gear's cut and both
reliefs hold over 0.85 to 1.2.

**A sheet is laid over every contact in the blank, or refused (#699):** the reach's grid (`STATIONS`
by `REACH_SAMPLES` a piece) finds the band one sheet is laid over, but an envelope can pass a blank
twice, and a second patch narrower than the grid's cells shows in none of its samples: the blank was
then split by the first patch alone, and the piece the second would have parted went whole to one
side, its volume wrong and nothing said. So the contacts are sought over the cutter and the roll
together (`Cutter::held`), in cells a station's step by a place's by a step of the roll: a contact
stands on each edge of a cell along which the outward speed changes sign, and a cell the envelope
may pass within its own reach of the blank is halved each way, to `HALVINGS`; one with a contact in
the blank in it or beside it, which the first patch crosses, only to `BESIDE`, as far as tells
another patch in the same cell. The grid's own places are asked for their contacts besides, two near
in time crossing no edge. Sought by its times alone, a place of the cutter at a time, a patch was
passed by whose contacts run through the whole roll within a hair of the cutter, since the grid's
places there are in contact far from the blank or never, and there was nothing to halve toward; at
one instant such a patch is as wide as any. The fitted sheet must run through every contact found:
its foot within four times the error the sheet was measured to have at its own withheld contacts
(the contacts found are far the denser, and read up to 2.8 of it on a sheet they are all on), never
past the tolerance the file is held to, and not the gross fit's bar, which can pass a small blank
whole; and its normal within half a right angle (`sheet::first_off`). Where one is off it and the
sheet's own edge dips into the blank between two nodes of its grid, the sheet is laid wider
(`trace::WIDER`) and asked again: its contacts run on past that edge
(`union_tools::the_rolled_union_cuts_what_its_members_cut_in_turn`, the edge 5.6 µm in). Otherwise
one it does not run through refuses the cut by name, at the contact ("an envelope passing the blank
in two patches"). A patch that passes between every edge of the cells so halved is not seen, and a
sheet over each patch is open.
(`contact_trace::a_patch_whose_contacts_run_through_the_roll_is_refused`: posts ended 4 µm to 0.1
past where the envelope comes back, which were exported without the piece it leaves, up to 0.07
deep, and the same ended 10 µm under it, built to the closed form;
`contact_trace::a_plain_post_past_a_second_patch_is_not_exported_short`, two of round numbers;
`contact_trace::a_patch_sharing_a_cell_with_the_first_is_refused_or_held`.)
(`contact_trace::a_second_patch_of_contacts_is_refused_rather_than_left_out`: a post the rolled
torus cuts through once is built to its closed form; run on up to where the envelope comes back, it
is refused. `contact_trace::a_family_of_posts_is_cut_right_or_refused`: a fixed random family of such
posts, each held to the closed form or refused, 60 of them, and 420 in the slow tier.)

**The reach is read finer where it finds nothing, and its walk is the short way round (#699):** a
blank small beside the cutter can stand between the grid's contacts, so where none is in it the grid is
read again twice as fine each way, to `FINEST` times, before the cutter is said not to reach it; where
the grid finds any, it is as it was. The walk is the complement of the longest stretch of the section's
loop between one contact and the next round, by its length, whatever face either is on: the loop's
start may lie among the contacts, and a ring's section is one face, whose first and last contacts then
span all of it.
(`contact_trace::a_post_between_the_grids_contacts_is_reached`,
`contact_trace::a_band_across_the_sections_start_is_walked_the_short_way`.)

**What the split of a blank by its sheets guarantees (#699 E).** The body a blank-scoped sheet leaves
is right where each of these holds, and each is asked, its failure a refusal by name:

| asked | by | a failure it stops |
|---|---|---|
| every contact the cutter's grid finds in the blank is on the sheet | `Cutter::held`, `sheet::first_off` | a patch no sheet parts: `contact_trace::a_second_patch_of_contacts_is_refused_rather_than_left_out` |
| the sheet's edges stand clear of the blank | the reach's margins, widened | a sheet ending inside: `brep_export::a_sheet_ending_in_the_blank_is_carried_out_of_it`, `hypoid_machine::the_gears_sheet_is_traced_at_every_phase_of_its_stations` (slow) |
| no sheet passes through a cell of its own split | `sector::split_by`, at `READS` places each way of a sheet's face | a sheet touching the blank between two passes, split along one: the kernel's `brep::a_sheet_left_inside_a_cell_of_its_split_is_refused` |
| each cell is a valid solid | `Brep::check` | a flank inverted onto another across a fan's turn, a split with no cell (#690): the sheet cut into faces, `vthread.sv` in `solid_sweeps_examples` |
| every sample inside a cell reads one way in the material field | `sector::judge` | a sheet that did not separate it |
| one removed cell a placement, alike, none a sliver | `solid::contracts::cells` | a meeting missed or traced twice (#695): `object_builder::a_sharp_rims_fan_builds_at_the_displays_samples`, the kernel's `brep::a_trace_keeps_a_sharp_turn_at_its_end` |

The field is asked at a few points a cell, so it cannot find a small part of a cell that should have
been parted from it: only the first row does, to the cells' halvings.

**A traced sheet does not depend on where its cut stands (#904 A4):** a cutter of revolutions'
reach (`Cutter::reach`) reads its `STATIONS` stations a step apart from the half-plane
`Cutter::of_boundary` counts from, which a world axis picks, and then again from where its
contacts first reach the blank — the station before the band's first and the first bisected to it,
to `START` (1e-12 rad) — so the band, the walk and the cut's unit, and the columns laid across the
band, stand where the cutter and the blank stand, turned together. The sheet's rows are as many as
keep them `ROW_SPACING` apart, and where its curves end on the trace's grid of walk lengths its
span is a whole number of spacings: one to rounding (`WHOLE`) is counted so, not one more as a
placement's rounding falls. Counted from the world's half-plane, a turn of the pair moved the grid
against the cutter, and the gear at 0.625 was built in its own frame and refused in `drive.sv`'s,
"the candidate sheet cannot be widened out of the blank"
(`hypoid_machine::the_gear_builds_alike_in_a_frame_turned_to_the_pair`, slow: the same faces, the
volume to 1e-9; `the_gears_sheet_is_traced_alike_in_a_frame_turned_to_the_pair`, slow: the cut's
sheet, each point the other's carried, to 1e-6 mm). That refusal was the chart's, at four of eleven phases of the grid within one
step, in either frame: a margin column's curve leaps a turn round into a far corner's fan a row
nearer the blank with each column further out, and with the rows trimmed back to before any
column's leap (`charted`), wherever a column leapt on the row past the blank's last every column's
rows stopped in the blank, however far the margins grew. Outside the columns holding the blank
(their stations reached it, or a contact of theirs lies in it) a column leaping anywhere from the
blank's first row to the row past its last now goes, with those beyond it, where one holding none
is left at that side; the rows are then trimmed at the kept columns' leaps as before
(`contact_trace::a_margin_column_leaping_beside_the_blank_is_dropped_rather_than_the_rows`;
`hypoid_machine::the_gears_sheet_is_traced_at_every_phase_of_its_stations`, slow, the grid turned
past the band's start by `Cutter::turned`, `sweep::traced_turned`). So are the configured pair's
gear cut with a 90.37 mm cutter and both members of the 25-tooth pair built, where that refusal
was seen too.

**A sheet's rows lean where a leap pins them in the blank (#904):** a column holding the blank
leaps where its contact curve runs into a convex corner's fan of the cutter (the neighbour's flank
meeting the crown's floor, `Space`), a fixed walk past where it leaves the blank. Where the blank's
edge crosses the stations obliquely (a bevel gear's face 0.3 R wide, on a drive), the corner does
too, and rows at one walk length in every column cannot be past the blank in one column and before
the corner in another: trimmed at the first leap (`charted`) the kept rows stopped in the blank
(`pinned`), and no margin moved the corner, "the candidate sheet cannot be widened out of the
blank". The rows are then leaned (`Shear`: row `x` at station angle `a` is walk length
`x + slope·(a − at)`, `at` the band's middle) by the slope among `SLOPES` each side of none that
keeps the nearest leap furthest outside the rows the blank holds once leaned, where that is further
than none keeps it and at least a row and a half (`sheared`), up to `SHEARS` times; the columns are
traced again over the leaned span, and every station a finer grid or a withheld contact asks for
is read leaned alike (`Layout::station`, `Layout::at`, `Anchors` in row coordinates). Rows never
pinned are not leaned, and their sheet is traced as it was; rows a widened margin once carried past
their pin (the drive's gear relief, at its fourth margin) are leaned at the first instead. A leaned
sheet is said so (`its rows leaned … to leave the blank before a leap`). A leap within the rows a
column itself holds in the blank is no lean's to clear, and stays the chart contract's
(`contact_trace::rows_pinned_by_an_oblique_corner_are_leaned_clear_of_it`;
`hypoid_machine::a_gear_whose_blanks_edge_crosses_the_stations_obliquely_is_built`, slow: the
18/54 pair at no offset on 0.3 R faces, the same solid with the crown's floor 2 and 3 normal
modules down, to the fit). Left open: the 24/48 hypoid of `hypoid_machine::scaled_pair` on 0.3 R
faces is leaned out of the blank, but its fitted sheet then folds in the blank under either row
placement (by walk length it folds there on its own 0.2 R faces too, and by length in space holds).

**A fold's gap outside the blank is crossed, not turned at (#904 A1/A2):** where a station's root
meets the other in a fold of the time chart outside the blank and comes back further along the walk
(within what is left of the curve's extent, the chord across the gap outside the blank), the walk
crosses the gap and runs on along its own root (`Tracer::trace`), and a row in the gap is the chord's
point (`Tracer::along`); a fold in the blank, or one past which the root does not come back, is
turned at as before. Where the fold's locus ends in a cusp among the stations, a station before it
folds and the one after does not; turned onto the other root, the folding station's rows ran on in
that root's part of the envelope while its neighbour's stayed on the root they share, and the sheet
tore between them. At the face mill the configured pair's balance finds (8.8549°, the cutter
75.6122 mm) the inner flank's fold near its round ends so at the start of the pinion's band, whose
last station before the cusp holds the blank on both sides of its gap: turned there, its rows ran a
turn round the pinion, and the fit left its contacts by 0.155 mm and turned 89.7° from them. Its
cut is now one chart, 69 × 39 (`hypoid_mill_sheet::the_pinions_cut_at_the_found_mill_is_one_chart`),
and the pinion is built by sectors with 243 faces, 14664.2385 mm³
(`the_pinion_at_the_found_mill_is_built_by_sectors`); the tip relief its inner flank keeps there, a
hundredth of a millimetre thick, is sampled as `query::interior` says below.

**Screws, the constant-twist class (#64):** a sweep under a screw (`f screws(a) l`) is admitted by
rows S1–S4 (`solid::constant_twist`, docs/generating-sweeps.md): the tool's characteristic (each
ring's `A cos + B sin + C` roots under the screw's twist, fixed on the tool) walked through the blank,
a coarse pass then `rows` across the reach; S3 is read at each node from the piece it stands on,
never from the nodes beside it (`Piece::edgewise`, #1119): on a face the sine between the contact's
own tangent (`smooth::contact_tangent`) and the velocity, signed by `F″`, and along an edge the edge's
own way, unsigned; gate `swept_partway::a_nodes_angle_to_the_motion_is_its_faces_own`. Its sheet is exact, S(s, t) = M(t)·σ(s), rows
along its section square to the axis (`Characteristic::on_section`: the characteristic has corners
where the profile's curvature jumps, the section does not), fitted by the shared `sheet::settle`
(`brep::sweep::helical`). A body built from swept material (`drill := solid(fluted)`, `shank union
drill`) is built by the body rule over exact operands (`brep::export::compose`; the page's `Builder`
too) and measured by it over operand meters (`accuracy::Meter`). A drawing reads a swept object's
exact B-rep (`brep::export::supply_exact`, `Sketch::supply_exact_solid`); one built with no faces is
a body with no material, read as a static solid's empty Boolean is (`overlap.volume = 0`), never as a
solid that failed to build, whose name would read nothing (#618,
`planar_subtraction::a_swept_bodys_empty_boolean_reads_volume_zero`). Kernel rules it found: every
vertex cuts the edges it lies inside (`boolean`, after the faces' meetings), a traced fit is laid and
graded by length and never crowds a vertex it must pass, a cone at its apex writes radius 0.
`rust/examples/twist_drill/`, `fixtures::drill`, `tests/twist_drill.rs`.

**A finite screw's roll need not carry its section past the blank (#721 F4):** a point of
the section stands for the characteristic's at its own delay, so the section's columns end
where the roll has carried the latest of them. Where an end of the columns the roll cut short
stands in the blank, read at the characteristic's nodes, or no column is left,
`helical_sheet` carries the original characteristic through the actual poses instead:
`S(s,t) = M(t)·c(s)`, rows by its length and normal turn, columns over exactly that roll,
whose ends E1 holds clear of the blank.
E1 and S1–S4, the sheet's edge-clearance check and the fit's withheld-position and normal
bars still hold. No pose outside the roll is added. The gate is
`prism_twists::a_screws_section_can_span_more_than_its_roll`: a bar leaning 40° screwed
±3 mm per turn through 280°, its section's delays spanning over 315°, and 3 mm per turn
through 400°, where the columns left are 77° of the 240° that pass the block's heights, each
cut said to be laid over the stated roll and held to
an independent half-space volume within 3e-5 relative and zero STL/field disagreement at
0.01 mm. `solid_sweeps_examples::the_short_screw_carries_its_characteristic_over_the_stated_roll`
holds `short_screw.sv` and its stepped build. A genuine crossing stays refused at S4
(`swept_vertex::a_short_screw_whose_section_crosses_still_fails_s4`). A stretch of the
characteristic whose two nodes are one point, a closed face's seam, is that point at every `s`
between (`Characteristic::at`), not the rings between its last station and its first:
`turns_and_slides::a_torus_screwed_at_a_short_lead_is_carried_across_its_seam`. This does not
settle F4's crossed sections, rim fits or inverted triangles at other leads.

**Turns and slides, the constant twist's two limits (#684):** a sweep under one turn with no
advance (`f turns(r) l`) or one slide (`f slides(a) l`) is asked the screw's rows, S1–S4
(`Family::twist`, which reads a slide as a screw of no ratio about the line along it through the
origin). Its sheet is built by `brep::sweep::helical` along its section (`Screw::station`): a
slide's square to it, extruded across the blank's heights; a turn's a half-plane through its axis,
its points carried round at their own heights and radii (`Screw::time_to_station`, each node's
delay the one nearest the one before), revolved over the roll, its S4 read by radius and height;
the stretch of the roll each reader asks is `Screw::passing`. A turn of a whole turn or more is
read as one whole turn (below), and S1 also refuses
a ring in contact all round between two walked stations whose path enters the blank
(`constant_twist::stationary`: the amplitude turning right round, its three coefficients' least
sought by `roots::brent`) — a slide square to the tool's axis or a turn about one parallel to it,
its ring along it, or a turn about an axis the tool's meets whose ring `rounds` missed — where the
boundary leaves the walked branch with no root moving (a slide along the tool's axis is read whole,
and a turn about an axis the tool's meets walked onto its ring, #684 X below). A turn or a slide of one
ball is still its tube. The accuracy meter reads a turn's characteristic over the whole roll.
`tests/turns_and_slides.rs` and `tests/solid_sweeps_examples.rs` are the gate (volumes computed
apart: the lens, a circular segment, Pappus, and a tilted torus's shadow from its centre circle;
the STL held to the field), with
`rust/examples/twist_drill/straight_flute.sv` and `rust/examples/solid_sweeps/`'s `slide.sv` and `turn.sv`.

**A whole turn (#684 N):** a sweep is its path's, so a turn carried round a whole turn or more
sweeps what one whole turn does, a solid of revolution. Its contacts are read once round from the
roll's start where they are read (`SweepContacts::read`, by `constant_twist::once_round`), so every
reader of them — the walk, admission, the accuracy meter — asks one turn (`domain`), and
`SweepContacts::whole` and `Characteristic::whole` say so; the declared roll (`roll::interval`, which
the material field reads) is left as stated. E1 is not asked of it (`admission::ends`): the tool at
either end lies within what it sweeps, so the roll may start and end inside the blank. Its
sheet (`brep::sweep::helical`) runs its columns once round, the last column's pose the first's to
the bit; only its rows' ends must leave the blank. Fitted as any, it is cut into faces both ways
(`Fitted::named`'s `around`, `AROUND` faces round the turn, and a band each side of a convex
corner's fan) by `brep::build::grid_sheet`, neighbours sharing edges and the last round closing on
the first's edges: one closed face would carry a seam across the blank, which a split does not
finish. The gate is
`turns_and_slides::a_whole_turn_grooves_the_whole_ring` (`turn.sv`'s torus round the whole ring,
Pappus over its shadow; two turns read as the one from their start) and `solid_sweeps_examples::
the_wheel_turned_once_leaves_its_shadow_all_round` (`solid_sweeps/whole_turn.sv`, a V wheel leaning
across a rod turned once round it: twelve faces, three bands each four round; Pappus over its
shadow read by the signed distance from the nearer flank), each STL agreeing with the field,
`object_builder::a_whole_turn_builds_at_the_displays_samples`, and for the ring alone
`brep::a_net_closed_round_an_axis_is_a_ring_of_faces` (a cylinder's net cut in two along and four
round, its edges shared and closed, splitting a block into its core, π r² h).

**A joint driven by a law is its joint's sweep over the law's reach (#684 L, `solid::paced`):** a
sweep is its path's, not its pace's, so a sweep whose motion is one joint driven by a law
(`MotionDef::Driven`, read where the drive is the sweep's own motion and not one seen from another)
is the sweep of the joint it drives (`of`) over the least to the greatest value the law takes over
the sweep's roll (`roll::interval`): the law is continuous where its enclosure is carried, so it
takes every value between. The reach is `motion::Law::range`, `interval::minimum::enclose` each way
over the law's enclosure (`Law::enclose`) narrowed by the mean value form, each end a value the law
takes at the search's witness, within `law::RANGE` (1e-12 rad, or of the values at the roll's ends
past a radian) of the true one; a law with no enclosure or left unsettled, or a reach under
`paced::STILL`, is not read so. `paced::restated` is remembered against the sweep's reads
(`Caches::paced`), a law left unread too. A body reaching such a sweep is built from
`paced::lowered`, a copy of the drawing with each such sweep's motion and roll rewritten in place,
keeping its name, as the joint's over a roll stated; `solid::lowered` applies it before
`distributed::lowered` (over its copy, so a union under a drive is its members' sweeps under the
joint), and is what `admission::admit_body`, `accuracy::Meter::read`, `brep::export`'s `own` and
the page's stepped `Build` read; the build is held to the drawing's own field of the driven
sweep. A ball's tube
under a drive is the canal's closed form so. M1's refusal of a drive seen from another motion says
so (`NormalVelocity`).
`tests/paced_sweeps.rs` (`Law::range` against closed forms, 1e-12; a slide risen, dwelt and
returned, the lens; a ball rocked out and back, Pappus; a drive seen from a turn refused at M1),
`solid_sweeps_examples::the_rocked_cutter_leaves_the_turns_groove` (`solid_sweeps/rocked.sv`, held
to `turn.sv`'s figure) and `object_builder::a_rocked_turn_builds_at_the_displays_samples` are the
gate, each STL agreeing with the driven sweep's field.

**A screw with sharp edges: a convex corner's fan (#684 E):** a convex corner of a revolved tool's
profile — two faces whose outward normals there turn more than `LEAST_TURN` apart, the chord just
inside them in the material (`constant_twist::corners`, by the probe T2 reads too,
`SweepContacts::corner`) — is a piece of the walk of its own
(`Piece::Corner`): its one ring the circle the corner turns to (`RevolvedSurface::ring`), its
stations the fan of normals turned from the first face's to the second's, each station's roots
those of the same `A cos θ + B sin θ + C = 0` with the fan normal's coefficients
(`RingFrame::coefficients`, which a face's ring is read by too), solved as a face's ring is
(`RingFrame::roots`, `sinusoid_roots`). Under any constant twist (a screw,
a turn or a slide) the walk, at a face's end where the next face's ring has no root at the same
point, runs onto the fan and round it to the next face (`Walker::step`); the rows S1–S4 are asked of the
fan's nodes as of any. Where each piece meets the next is read once from the pieces, before any
pass (`constant_twist::Junctions`, #721 F3): at each end of each piece the pieces it may go on
onto and the end of each (`Junction`: the next face across an edge with the fan between, a rim's
side or a cap's line, a flat's line, the arms of a ring in contact all round, or why the walk ends),
and along each piece the rings in contact all round of it and the rims its side's root crosses
onto (`Along`). `Walker::step` goes on along its piece or across a junction, a pass's rings saying
only which root beyond is the point it stands at. A ring with no roots says why by its kind
(`Unrooted`: in contact all round, an apex, a pole, a double point, …), which the walk reads (a
smooth join to a flat, #684 O) and words only where it ends. This changes no admission: the whole
suite holds it. Where both faces' characteristics meet a convex corner at one point, every
fan normal is in contact there and the sweep has a sharp edge along that point's path: the walk
steps straight across and the sheet is creased there (#684 V, below); S1 refuses a concave
corner's jump. The sheet's rows are laid by length along the
section plus each turn of its normal counted as the section's length over a half turn, so a fan
(the rim of a 60° V under a thread's screw: 0.06 mm turning 100°) is as many rows as its turn asks;
the rows where the walk runs onto and off a fan are exact rows of the grid (`Characteristic::fan_ends`,
kept by refinement), and the fitted sheet is cut there into faces (`Fitted::named`, the bands
unnamed: a fan is no face of the tool) where the fan turns more than a tenth of a radian (a
drafted crease's few degrees stay in their neighbours' faces, #684 AG). Kernel rule it found: a near-crease in one fitted net lets
a point of one flank be inverted onto the other, a pcurve off its edge by a tenth of a millimetre
and a split with no cell; cut into faces, each inverts on its own. And a second: a plane meets the
fan in a curve shorter than a march's step (0.09 mm against `h0`'s 0.22), which a trace keeps
round the rim's tip and traces once ([brep.md](brep.md);
`object_builder::a_sharp_rims_fan_builds_at_the_displays_samples`). `Characteristic::fans` names
the corners walked. `solid_sweeps_examples.rs` (`vthread.sv`, a V wheel ground along a helix, its
section computed apart from the core) and `turns_and_slides.rs` (a V wheel slid tilted, its shadow)
are the gate, each STL held to the field.

**Prisms under a constant twist (#684 M):** a prism tool (drafted too) under a screw, a turn or a
slide is walked along its rulings (`constant_twist::prism`). A screw moves a ruling's points as one
affine field and its normal is one, so its contact is linear along it: a side is a piece whose
stations run along its edge, its ring the ruling and its one root read from the contact at the
ruling's two ends, none where that lies past a cap (`Piece::Ruled`, `Ruling::Side`); a convex
corner — normals more than `LEAST_TURN` apart, the chord of `SweepContacts::corner`'s probe in the
material — is a piece whose stations are its fan's normals and whose ring is the ruling the sides
share (`Ruling::Rib`), crossed onto and off as a revolution's corner is (`step`, by the piece's
`patch` and `fan`, never by its index). A piece's stations are spread by the characteristic's length
(`Ruled::lengths`), so a root running out along the rulings toward a cap is sampled as finely as
anywhere; a contact within `NOUGHT` of the tool's speed reads nought, one bar for every reading.
Where the motion moves each ruling's points alike (a slide, a screw along the extrusion) the
rulings in contact are whole: each root of `n·v` across a side or a fan is a piece of its own,
its stations along the ruling (`Piece::Line`). S1 also refuses a ruling in contact all along it
whose path enters the blank (`constant_twist::rulings`, both ends' contacts changing sign between
two coarse stations and their least sought by `roots::brent`; under a slide, a piece in contact at
every parameter read) — under a slide, a side the motion keeps in its own plane, along the slide
— but a lined side's, which is walked (#684 AF, below), and a plane side a turn keeps in its own
plane, walked across its line (#684 O, below).
A cap reaching the blank under a constant twist is walked where the tool is a prism standing alone
(#684 AE, below), any other tool's refused at T1 (`admission::ends`), and a drafted prism running
both ways from its parting plane is walked across its crease (#684 AG, below); a twist
that keeps the plane of the tool's prisms is dispatched to the planar subtraction class
(`planar_subtraction::asks`, `Asked::Subtraction`), which reads it as it did. The corner's probe
(`SweepContacts::corner`, which T2 reads too) stands halfway along a prism's sides: at a cap its
chord lies on the tool's boundary, where the material reads nought, and a convex corner read
concave. `solid_sweeps_examples::the_square_tool_leaves_a_groove_widening_outward`
(`solid_sweeps/square_thread.sv`, a bar screwed across a rod, the groove in closed form) and
`tests/prism_twists.rs` (a bar leaning across a turn and the same drafted, each groove its corner's
line turned; a bar slid aslant, its silhouette's plane; each STL agreeing with the field; the
refusals and the upright bar still planar subtraction's) are the gate, with
`object_builder::a_square_thread_builds_at_the_displays_samples`. The accuracy meter reads no
prism tool's cut, in any class.

**A prism's cap under a constant twist (#684 AE):** where the tool is a prism standing alone or
placed, undrafted, its profile one loop (`admission::Lone`, which `check_screw` hands `ends`, so
T1 lets its caps reach the blank, and the walk as `Ask::caps`), `constant_twist::prism` adds a
piece for each plane side's rim on each cap (`Ruling::Rim`, `Across::Cap`: the side's edge at its
`v` 0 or 1, its stations the fan's normals turned from the side's to the cap's, one root a station
as a corner's) and each cap's contact line (`cap_lines`: `n·v` is linear across the cap, nought
along a line; each stretch of it within the profile, between its crossings of the sides' edges
there, in order along it and paired where the middle lies on the tool, a `Piece::Line` with its
`cap`). A side's stations take in those where the contact at a ruling's capped end is nought
(`Ruled::crossing`, `crossed`), so the walk steps from a side's root onto its rim's fan partway
along the side (`step`, `Piece::rim_of`), off the fan's far end onto the cap's line and off the
line's end onto the next rim, and off a rim's first end onto its side at the station whose root
it is (`side_at`). S1 refuses where a corner's, a rim's or a crease's root runs off its line at a
vertex some edge of which is no fan the walk reads (`VERTEX`; at any other it goes round the
vertex, G1 below), where a side's root
runs over a cap with no rim to cross (`OVER_CAP`: a round side's), where a cap's line leaves it
onto none (`OFF_CAP`), each within the walk's margin of the blank. Whole silhouette ribs under
a slide or a screw along the extrusion join straight cap rims through their vertices (G1b,
below). The sheet
is `brep::sweep::helical`'s, cut into faces at each fan's ends. The gate is
`solid_sweeps_examples::the_flat_end_cuts_a_floor` (`solid_sweeps/flat_end.sv`, a bar's flat end
facing down toward the axis turned across `turn.sv`'s block: the end's line turned is the floor, the
inner side's the wall, the rim's fan between; held to the bar's shadow read apart, each height's
slice of its half-spaces bounding what the turn removes there, within 1e-6) and `prism_twists::a_bars_flat_end_screwed_cuts_a_floor` (the bar screwed
8 mm a turn, held to arithmetic over `z − kθ`, which the screw keeps, within 1e-6), each
STL agreeing with the field; with the refusals
`solid_sweeps_examples::the_capped_thread_goes_round_its_bars_vertices` (S1, `VERTEX`, before G1),
`a_cap_in_the_blank_under_a_slide_turns_round_its_vertices` (G1b) and
`a_cap_of_a_tool_no_lone_prism_turned_is_the_closed_classs` (T1 here; the closed class's), and
`object_builder::a_flat_end_turned_builds_at_the_displays_samples`.

**A drafted prism running both ways under a constant twist (#684 AG):** each plane side's crease
at the parting plane (`SweepContacts::creases`) is a piece read as a rim is (`Ruling::Rim`,
`Across::Half`: the half below's edge at its `v = 1`, its fan turned from that half's normal to the
half above's), stepped onto from the half below where its root reaches the plane and onto the half
above at the station whose root leaves it, both by `Ruled::crossing`; `constant_twist::prism` no
longer refuses it. Its few degrees' fan stays in the faces of the halves either side
(`helical::SHALLOW_FAN`, a tenth of a radian, `Characteristic::fan_turn`; its ends still exact
rows): cut out, a band 0.08 mm wide met the block's side plane in the split with a pcurve 3e-5 off
its edge (first seen at the display's samples, then at a 15° lean in the export). Under a slide, or
a screw along the extrusion, the silhouette is read by the whole-edge reading of G1b below. A corner of a half meeting the plane is a vertex, and a
round side's crease is still not walked (S1, `OVER_CREASE`). The gate is
`solid_sweeps_examples::the_creased_bar_crosses_its_crease` (`solid_sweeps/creased.sv`, a bar
leaning across the turn drafted 2° both ways, its inner side's halves joined round the crease;
its shadow from its ten half-spaces within 1e-6) and
`prism_twists::a_bar_drafted_both_ways_screwed_crosses_its_crease` (screwed 6 mm a turn, by `z − kθ`,
within 2e-5), each STL agreeing with the field, with the refusal
`prism_twists::a_corner_meeting_its_crease_goes_round_the_vertex` (S1 before G1) and
`object_builder::a_creased_bar_turned_builds_at_the_displays_samples`.

**A ruling in contact all along it under a constant twist (#684 AF):** a plane side each of whose
rulings the motion moves square to its normal alike (`n·(ω × e)` nought: each ruling's two ends'
contacts within `NOUGHT` of the tool's speed of each other at all 256 parameters read, and not
nought all over, which is a flat face, #684 O) is lined (`Ruled::lined`): no ruling of it has one root
(`Ruled::root` gives none), and each ruling where its contact is nought (`noughts`) is a
`Piece::Line` from cap to cap with its `side`, the section reading a silhouette gets.
`constant_twist::prism` builds them; `step` steps off a line's end onto the fan of the rim its side
meets there (`Piece::rim_of`, the fan's first station, the side's normal) and off a rim's first end
onto the lined side's line (`lined`), and a walk whose reach lies within a line starts and ends
on it. S1 `rulings` skips a lined side and still refuses any other ruling in contact all along it
whose path enters the blank, saying whether the characteristic branches there (a ruling `BESIDE`
either side with a root on the tool, as at a corner whose fan holds a turn's axis) or runs along
it. A fan the walk runs round whose nodes, from the one it runs onto it at, all stand within 1e-7
of the tool's size of one point (under a turn a lined side's ruling lies in a plane through the
axis, and its rim at a cap runs along the turn's velocity there) was refused at S1; it is a crease
since #684 V (below). `Characteristic::lined` names the lined sides walked. The gate is
`solid_sweeps_examples::the_facing_side_cuts_a_cone` (`solid_sweeps/facing.sv`, a bar leaning
out in a plane through the axis, its inner side facing it squarely, turned: the wall that side's
ruling turned, a cone, in closed form within 1e-6) and
`prism_twists::a_side_facing_the_axis_screwed_runs_along_its_ruling` (`flat_end.sv`'s bar at 45°
with its section square, screwed 8 mm a turn, from the end's line round the rim onto the ruling;
by `z − kθ` within 1e-6), each STL agreeing with the field, both refused at S1 before;
with the refusal of `prism_twists::a_corner_holding_the_turns_axis_is_the_closed_classs` (S1, a
branch; the closed class builds it), and
`object_builder::a_ruling_in_contact_all_along_it_turned_builds_at_the_displays_samples`.

**Flat faces a turn or a slide keeps in their own planes (#684 O):** a face whose contact `n·v`
is nought at three of its points against `NOUGHT` of the tool's speed (`constant_twist::kept`) — a
revolution's face whose meridian is a line square to its axis (`RevolvedSurface::flat`), or under a
turn or a screw about any line but the extrusion a prism's plane side (`prism`) — is a
`Piece::Flat`, every point of it in contact. Its stations run along the straight line `Flat::line`
from where it stands least across the motion's sections to where it stands most (`across`: its
distance from a turn's axis, its offset square to a slide): a disc's diameter square to the slide
or along the line from the turn's axis through its centre (`revolved_flat`), a side from its
point nearest the turn's axis to its corner farthest (`side_line`). No fan beside a flat is a
piece (`corners`, `prism`'s ribs, rims and creases): it is in contact at one point all round or
nowhere. `step` steps from a face's root at its end onto the flat's line where the root is one of
its ends (`onto_flat`; elsewhere, or onto a flat with no line, it ends), and off the line's other
end onto a face beside it whose root there is the point, or another flat's line (`OFF_FLAT`
otherwise). A revolution's face joined smoothly to a flat disc has its ring at the join, in contact
all round, replaced by the flat's line's two ends with the flat's normal (`Walker::pass`). S1
refuses a kept face with no line — a ring, a partial revolution, a face a turn's axis passes
through (`THROUGH`) — where any of a 17 × 17 net of its points enters the blank (`unread_clear`),
and under a slide (`silhouette`) a prism's side kept in its plane, saying the class reads one only
under a turn; S2 lets two roots of one ring reach the blank only where both are on the walk with a
flat's line between them; S3 is not read at a crease's node. `Characteristic::creases` gives each
node where the walk runs onto or off a flat, and `Characteristic::flats` names the flats walked.
`helical_sheet` lays a row at each crease (each stretch between creases at least four rows), counts
no turn of the normal across one, withholds no side contact on one, and cuts the sheet into faces
there; `Sheet::creases` carries the rows, and `sheet::fit` interpolates by
`nurbs::interpolate_creased` (the rows along the columns, then each stretch along the rows at its
own `net_parameters`, joined by a knot three times over: continuous across a crease, each side its
stretch's fit, a flat strip its plane to rounding), and `judged`'s fold check compares no readings
across a knot standing that often. The gate is `solid_sweeps_examples::the_end_mill_cuts_a_slot`
(`solid_sweeps/slot.sv`, an end mill slid across a block, the slot `4 × 3 × 20` exactly) and
`tests/flat_faces.rs` (the mill along the block's edge, a step, exactly; a bull-nose mill, within
1e-6; the mill turned across `turn.sv`'s block, Pappus over the annulus, and turned a
whole turn, each within 1e-5; a tapered mill turned, its walls cones, within 1e-5), with
`prism_twists::a_side_square_to_the_turn_cuts_a_floor` (a bar lying along the turn, its underside
the floor, within 1e-5, an S1 refusal before), each STL agreeing with the field; what this class refuses that the closed class builds,
`flat_faces::a_mill_turned_whole_about_an_axis_through_its_bottom_bores_a_disc` (S1, a flat bottom
the turn's axis passes through, G6's `THROUGH`),
`flat_faces::a_hollow_mill_slid_across_the_block_cuts_a_whole_slot` (a ring bottom kept in its
plane, G6) and the side along a slide
(`prism_twists::a_side_along_the_slide_is_planar_subtractions`) — each of these, and the end mill,
the step, the turned and tapered mills and the bar lying along the turn, standing along the normal
of a plane the motion keeps read from its B-rep, is the planar subtraction class's since #721 F1c,
asked before these rows, to the same closed forms; the bull-nose mill, its round a torus, keeps the
walk gated; the creased fit's
`brep::a_grid_creased_along_a_row_is_its_stretches_fits_joined_there` (through every point, each
side its plane to 1e-12); and `object_builder::a_flat_face_kept_in_its_plane_builds_at_the_displays_samples`.

**The fitted sheet's own bias, and the grid it is laid on (#880 R1):** a withheld contact's bar is
micrometres, and a cubic through a circle's points an angle `h` apart stands `h⁴/720` of the radius
inside it on average, so a sheet well within its bar still took a turned bar's volume 4e-6 to 1e-4
off its closed form, the same at every export tolerance the first grid met. The grid's nodes are closed
forms, so `helical_sheet` lays it by that error and not only by its bar: columns every five degrees of
the screw's turn and 48 rows. And the fit is parted (`nurbs::interpolate_creased`) wherever the
sheet is cut into faces: at its creases, and at the ends of the fans cut out of it, where the
section passes from a face's curve onto a corner's and its curvature steps, so that a cubic laid across
converges no faster than the step lets it and its rings carry into the rows beside (a fluted
drill's wall read 2e-5 off at 24 rows). The turned bars, wheels and cutters stand within 1e-6 of
their closed forms at the default 0.01 mm, the bars of their gates; a drafted bar screwed across its
crease is still 4.4e-6 off. (A thread several turns long has its sheet's box centred all but on the axis, so
where a blank's own seam stands opposite it, `sector::whole`, is any angle, and a finer grid's another: the
wall's faces are parted elsewhere, its area and edges with the thread the same.)

**A sharp edge along one point's path in a constant-twist sheet (#684 V):** where both faces'
characteristics meet a convex corner at one point (a face's root at its end within 1e-7 of the
tool's size of the next face's there, the corner's fan a piece: `corners`, `prism`'s ribs), every
fan normal, a positive mix of the faces', is in contact there, and `Walker::step` steps straight onto the
next face (`Step::Sharp`, naming the fan) rather than round the fan, and the nodes read that step as
the fan standing at the point in no steps; a fan the walk runs round whose nodes all stand within
1e-7 of the tool's size of the point it runs onto it at (a rim's, a crease's, a corner's) is dropped
between the faces' nodes either side, by the one rule for both. Each is a crease at the node at that
point, a mark on the node naming the fan that moves with it wherever nodes are dropped or begun
again (`Node::sharp`; `Characteristic::sharp`, which names the fans; `Characteristic::creases`, with
#684 O's), built as O's is: `helical_sheet`'s exact row, no turn counted, no withheld side contact, the
creased fit (`nurbs::interpolate_creased`), no fold read across its knot, the sheet cut into faces
there. S2 counts a reaching root of a fan stepped across at the crease's point as on the walk; S3
is not read at the crease's node. A standing fan among the walk's last `MARGIN` rings is where the
walk ends, one node at its point (S1 refuses one there that reaches the blank, which the margin
leaves none). An apex on the tool's axis is walked by its own junction (G5, below), and so is a
vertex of a prism every edge of which is a fan (G1, below). The gate is
`solid_sweeps_examples::the_v_wheel_slid_square_cuts_a_v_groove` (`solid_sweeps/vgroove.sv`, a V
wheel slid across a block square to its axis, the groove `2² tan 30° × 20` exactly) and
`turns_and_slides::a_v_wheel_slid_square_leaves_its_profile_creased_at_the_rim` (up the rod, the
wedge its profile cuts from the rod's circle in closed form, within 1e-6),
`an_upright_v_wheel_turned_once_leaves_its_v_turned` (`whole_turn.sv` upright, Pappus, within
1e-6), `prism_twists::a_bar_lying_across_the_turn_creases_at_its_corner` (its section turned in
closed form, which `Bar::removed` matches to 1e-9, within 1e-6) and
`a_side_facing_the_axis_turned_onto_its_rim_creases_there` (`Bar::removed`, within
1e-6; S1 before, #684 AF), each STL agreeing with the field; the refusal in
`turns_and_slides::an_engraving_bit_slid_square_to_its_axis_grooves_its_shadow` (an engraving bit
slid square, stood along the normal of the planes its slide keeps: the planar subtraction class
asked first, the closed class building it); and `object_builder::a_sharp_edge_along_one_points_path_builds_at_the_displays_samples`.

**An apex on the tool's axis (#721 G5):** where a face of revolution's meridian ends on its axis
with no face beyond and its normal there off the axis (`constant_twist::apex`: a cone to a point,
an ogive; a smooth pole is none), `Junctions::new` reads `Junction::Apex` at that end, and `step`
crosses it to the apex's ring's other root at the same point, going back the way it came. The
apex's ring is a ring of no radius read as any ring is (`apex_roots`: `RingFrame::coefficients`
with the face's normal there `nr e + nz a`, `nr = −α` and `nz = β` off the meridian's tangent
`α a + β e` at the apex, and `Sinusoid::roots`), its two roots the normals the walk turns between,
each turned outward as the face's a thousandth along the meridian is (`outward`); none where the
apex is in contact nowhere, `DoublePoint` where its roots meet, `AllRound` where it stands still.
A step takes the next ring's nearest root and, of roots as near as each other (within 1e-7 of the
tool's size), the one whose normal is nearest the one it stands on: onto or off an apex every root
there is the one point, or as far from it. The nodes hold the apex once, `Crease::Apex` on it, and
the next node's step starts at its station (`turns`, one ring's two roots in a row); it is a crease
(`creases`, `Characteristic::apexes`), built as V's is. S2's ring rule lets a ring's two roots
stand either side of an apex the walk turns at between them; `stationary` reads no pair at one
station. `APEX` is said where the walk meets an apex it does not turn at (short of a face's end, at
an end another face meets, or whose ring has no two roots). The
gate is `swept_apex` (the walk in the kernel under a screw, a turn and a slide, cones of
30° and 60° and an ogive, each meridian either way: every node in contact within 1e-9 of `|v|`,
its normal outward, the apex once, the blank reached either side, the sheet creased there alone)
and `solid_sweeps_examples::the_pointed_tool_chases_a_thread_its_root_the_apexs_helix`
(`chased_point.sv`, the rod's loss in helical coordinates within 1e-6, the page's stepped build
held to the export's), `the_pointed_tool_engraves_an_arc_its_root_the_apexs_circle`
(`engraved_arc.sv`, the cone's shadow turned within 1e-6) and
`the_raked_pointed_tool_cuts_a_vee_its_root_the_apexs_path` (`raked_vee.sv`, exactly), each STL
agreeing with the field. Its point read right is the kernel's and the field's (`brep.md`'s
inverse across the axis and point location near a pole, `fields.md`'s convex arc at the axis), held
by `swept_apex::behind_a_point_is_outside_the_tool` and
`the_drawings_field_reads_behind_an_ogives_point_as_outside`.

**A vertex of a prism (#721 G1):** a corner's, a rim's or a crease's fan (`Ruling::Rib`,
`Ruling::Rim`) takes among its stations those where its root reaches either end of its ruling
(`Ruled::crossing` at both ends, as a side's at its rims), each end a vertex of the prism. For each
such end `Junctions::new` reads the vertex's fans (`Junction::Vertex` in `Along::off`).
The vertex is keyed by each side's profile corner and ruling end (`PrismVertices`, #721 G1b):
adjacent sides are joined by `Tool::edges`, drafted halves by `Tool::creases`. No points are
matched and no faces counted. Every incident rib and rim must have a read fan, and at least
three fans must meet; a missing concave rib or round rim still refuses the junction. Where a
fan's next ring has no root, `step` crosses the junction at the ruling's end its root stands
nearer. It enters the other fan whose root is there in the direction its roots continue.
`Step::Vertex` records the crossing and its topology key; `Crossed::Vertex` marks the node as
`Crease::Vertex` instead of inferring a vertex from coincident fan points. Other incident fan
roots at that vertex are covered by the same normal-cone crossing (S2), not a second stretch.

**Whole edges and cap-line vertices (#721 G1b, with G4):** a side, rib or rim whose endpoint
contacts agree all along its parameter is read as whole rulings at the contact's roots
(`silhouette`, `Line::of`). Rims are constructed before this reading, including under a slide
or a screw along the extrusion. A whole rib or rim retains its topology and joins the vertex
at each end; a whole side ruling joins its rims. A fixed edge whose endpoint contact functions
are positive multiples is read the same way (`Ruling::isolated`): it has no ordinary root on
the edge, only whole-edge contacts where both functions vanish. Opposite multiples have a
root inside the edge and branch there, so S1 still refuses them. A cap line ending at a profile
vertex retains the side-chart endpoint and crosses its vertex junction too (`Line::vertices`).
Consecutive crossings at the same vertex keep one node and the last piece's starting station;
a repeated endpoint must not create a zero-length section edge that S4 reads as an intersection.
The gates are `swept_vertex` (slides at three inclinations and two paces, a screw along the
extrusion, and a cap contact line ending at a vertex; every node in contact, outward and on the
tool, every vertex crossing creased; the cap-line cut also held to the bar's half-spaces and its
STL to the field) and
`prism_twists::a_cap_in_the_blank_under_a_slide_turns_round_its_vertices` (the exact cut to
`capped_slide_removed`, the exported STL agreeing with the field).

**A flat's line leaving at a vertex (#721 G1b):** a prism side kept in its own plane
retains the side-chart corners at the endpoints of its contact line (`Flat::vertices`,
`side_line`). These join the same `PrismVertices` classes as ribs and rims, without
matching positions. At a vertex, an edge beside a flat can replace a read fan only
when its corner's chord is in the tool's material; its cap rim can do so only where
the lone prism's caps are walked. An unread parting crease still refuses. The
junction enters the other incident fan or flat line, records `Crossed::Vertex`,
and creases the sheet along the vertex's path. A line endpoint inside an edge
keeps the existing `Beside` junction. `swept_vertex::a_flats_line_leaves_through_a_vertex`
holds the walk to contact within 1e-9 of speed, outward normals and exactly the
vertex creases, with the profile drawn either way and the turn at two paces and
either direction. It holds the cut to its annular band's closed form within
1e-5 relative volume, with zero STL/field disagreement. A concave corner beside
a flat stays refused (`swept_vertex::a_flat_at_a_concave_vertex_still_ends_the_walk`).

G1b remains open for concave vertices, round rims and creases, caps of tools no lone prism,
flat lines ending at unread parting creases, and the generating class's corner in a cap band (T3). A plane
no lone prism's cap whose contact reaches the blank remains T1 (G9).
The gate is `swept_vertex` (in the kernel, `flat_end`'s bar with its section
turned 30°, 45°, 60° and −30° so its corner runs to its far end, and a bar drafted both ways whose
corner runs to its crease, each turned and screwed: every node in contact within 1e-9 of `|v|`, its
normal outward, the sheet creased at a vertex of the prism and nowhere else, the blank reached
either side of one; a bar whose inner side bulges to an arc still refused, `VERTEX` turned and
`OVER_CAP` screwed; and drawn, the bar turned ±30° and screwed to `Bar::lost` within 2e-5, its STL
agreeing with the field, `a_bars_corner_running_to_its_end_screwed_cuts_as_the_bar`),
`prism_twists::a_corner_meeting_its_crease_goes_round_the_vertex` (turned and screwed, within 1e-6)
and `solid_sweeps_examples::the_square_ended_bar_goes_round_its_vertex` (`square_end.sv`, within
1e-6) and `the_capped_thread_goes_round_its_bars_vertices` (`capped_thread.sv`, within 1e-6 of
`closed_class::screwed_partway_away`), each STL agreeing with the field and the page's stepped
build held to the export's. The fitted sheets come out a few millionths low, as every turned or
screwed bar's do (F4).

**A characteristic that closes on itself (#684 W):** where the walk comes round to the root it
began at (`next == seed`, the walk back taken first as before), or the walk ahead comes round onto
a root the walk back took (`met`, the loop leaving the blank for fewer rings than two `MARGIN`s),
the characteristic closes on itself within the blank's reach, a tool passed wholly through it:
`Pass::order` is the loop, its last root its first, and `Characteristic::closed` says so. The loop
is begun at a root within one piece's stretch on no fan, so the nodes neither start on a crossing
nor at a fan they drop, and the nodes are then begun again at their first crease (`creases`), the
last node that node again, each node's crease mark moving with it (the first's carried on the first
alone); `reach` is every node. S1 refuses a
loop with no crease (`SMOOTH_LOOP`: its sheet would close where it is smooth; no case reaches it)
and one under a whole turn (`WHOLE_LOOP`: a sheet closed both ways, no edge). S2's ring rule and
every-root rule, S1's spread and S3 are asked as of any stretch (S3 not at the crease node 0);
S4's section is read as a closed polygon (`crossing_of`, its first and last segments neighbours);
`fans`, `lined` and `flats` read the nodes after the first (`walked`). `helical_sheet` lays twice
`FIRST_ROWS`, forces its last row to its first, withholds no side contact on either, asks only the
columns' ends clear of the blank, adds a cut at its middle row where the loop has no crease but
the first, and cuts the sheet by `Fitted::named`'s `closed` into bands that close on each other
(`brep::build::grid_sheet` with `closed: [true, _]`; N's ring is `[_, true]`).
The gate is `closed_characteristics::a_bull_nosed_drum_punches_its_shadow_rounded`
(within 2e-6), its STL agreeing with the field; a plain drum — `solid_sweeps/punch.sv`'s
pushed edge first through a plate (`solid_sweeps_examples::the_drum_punches_its_shadow_through_a_plate`,
`8 × 4 × 4` exactly) and one turned through a ring sector
(`closed_characteristics::a_drum_turned_through_a_ring_sector_bores_a_tunnel`, Pappus within 1e-5) —
stands along its axis read from its B-rep and is the planar subtraction class's since #721 F1c,
asked before these rows; `brep::a_net_closed_along_its_rows_is_a_tube_of_faces` (a cylinder's net closed along
its rows cut four round and two along, its core π r² h); the refusals
`closed_characteristics::a_square_bar_pushed_square_to_its_length_is_planar_subtractions` (the
drum screwed, S2, is now the closed class's: `the_drum_screwed_bores_its_helical_groove`; a prism
aslant wholly through, S1 over a cap, and a prism turned wholly within, S1 a rim's ruling, are the
closed class's too, `closed_class`); what it refuses that the contact's road builds, the leaning
torus turned to a stop in the ring (E1,
`turns_and_slides::a_leaning_torus_turned_to_a_stop_inside_the_ring_is_built_by_the_contacts_road`,
#880 Q1b); what it refuses that the closed class builds, `turns_and_slides::a_torus_slid_through_the_rods_middle_grooves_its_shadow` (its rings at the
tube's top and bottom in contact all round, S1); and
`object_builder::a_closed_characteristic_builds_at_the_displays_samples`.

**A ring in contact all round (#684 X):** under a slide along the tool's own axis, or a screw about
it, where every face of the tool is a revolution about that one line (`constant_twist::along_axis`,
asked before the walk, which would find no root: each ring touches nowhere or all round), the
characteristic is the ring of greatest radius R alone, a `Piece::Round` read round it, closed
(`closed`, `reach` every node, no crease, `Characteristic::rounds` names it). R is the greatest of
each face's points on the tool at `ROUND_READS` stations, refined by `roots::brent` between the
stations either side. S2 refuses a shadow along the slide that is no whole disc (the radii of
consecutive points on one face, each stretch covering at least its ends', leaving a gap between the
axis and R: a torus's inner wall); E1 refuses a tool not passing wholly through the blank's heights
(`Screw::passing` of every point within the roll). S3 and S4 are asked of the ring. Then the sweep
within the blank is the blank within the cylinder, and `helical_sheet` writes it exactly
(`Characteristic::cylinder`; `brep::build::tube`, four faces of one `Surface::Cylinder` from the
first column's height to the last), no fit. The gate is `solid_sweeps_examples::the_drill_bores_its_radius_through_a_plate`
(`solid_sweeps/drill.sv`, `π 2² 4` within 1e-12) and `tests/rings_all_round.rs` (a drill fed as it
turns, a screw; a lemon whose greatest radius lies within its arc; each within 1e-9), each STL
agreeing with the field; what it refuses that the closed class builds,
`rings_all_round::a_torus_slid_along_its_axis_bores_an_annulus` (a torus, S2) and
`a_drill_beside_a_post_bores_its_hole` (beside a taller post, E1; the closed
class builds it); and
`object_builder::a_ring_in_contact_all_round_builds_at_the_displays_samples`. Under a turn about an
axis a revolved face's own meets at P, `constant_twist::rounds` reads each face and convex corner
at `ROUND_READS` stations for a ring with its three coefficients nought (the amplitude turning
right round, the least sought by `roots::brent`) whose normals meet the tool's axis at a point of
the turn's, each a `Piece::Round` walked half round from its highest point about the turn's axis
to its lowest (both in the plane of the two axes, where every other ring's two roots lie), with
`support` (the tool within the sphere about P there, without, or neither: a face read 1e-3 along
it either side, a corner's fan by its normal). `Walker::sides` reads, in the coarse pass, which way
from each end the boundary goes on (`arm`, `moved`, `Round::lean`: the branch leaving the arc's
angles from the turn's axis about P), the fine pass taking it again; `Walker::arms` gives the root
that way and walks each branch the other way, which the ring trims, and the walk is not begun on
those. `step` turns onto a ring between two stations of its piece at the end it is at (S1 refuses
`CROSSED`, a ring with no support; `TRIMMED`, coming along the trimmed branch; `UNREAD_ARMS`), off
its far end by `arms`, and walks a fan holding one rather than stepping across it (dropped as V's
standing fan, a crease). S2's ring rule is deferred where the axes meet (`Walker::meets`) and lets
two roots stand either side of a ring in contact all round or on a trimmed branch; its every-root
rule passes trimmed roots; `Walker::under` asks each trimmed root in the blank to lie within the
zone of a ring trimming it, its normal facing it and the line to the zone crossing nothing of the
section. S3 is not read at a ring's ends. A ring of no radius is a pole (`POLE`) or an apex
(`at_axis`), never `ALL_ROUND`. The
gate is `solid_sweeps_examples::the_spoke_swings_a_slot_ended_by_a_zone_of_a_sphere`
(`solid_sweeps/spoke.sv`, `π/6 (57.25 − 1/12)` within 1e-6) and
`rings_all_round::a_torus_leaning_toward_the_turns_axis_grooves_its_shadow` (Pappus over the shadow,
2e-5, over a sector and a whole turn), each STL agreeing with the field; the refusals of a domed
pin (S1 `POLE`, which the contact's road builds within the blank's reach since #880 T1c,
`rings_all_round::a_turn_about_an_axis_the_tools_meets_builds_within_the_blanks_reach`) and the pin wholly within (S1 `POLE`) and small leaning torus
wholly within (S1 `SMOOTH_LOOP`) the road builds since
(`rings_all_round::what_a_turn_about_an_axis_the_tools_meets_is_built_by_the_contacts_road`, #880
Q1b); and
`object_builder::a_ring_in_contact_all_round_turned_builds_at_the_displays_samples`. A slide square
to the tool's axis, or a turn about an axis parallel to it, stays refused at S1.

**A drafted prism tool (#684 G):** a drafted prism is in the generating class where each corner
joins two lines or goes on tangent: then each side (each half of it, either side of the parting
plane, where the prism runs both ways from it: below) is
the ruled surface between its edge's two end sections, a plane or a cone (`ExtrudedSurface::drafted`,
from the field's `Sections`; `Sections::linear`), its points' normals their own, so its contacts are
read as an undrafted side's and every row is asked of it. The rest is refused by name: a prism
drafted outward both ways from its plane (its sides meet there in a concave crease, T2 since #721
F1b), an arc meeting a side at an angle (T1, G8: the kernel builds its corner as a conic, #962, which
the class pairs no corner of), a side no
line, arc or circle (T1). The cutter sections it at a station as the blend of its two end sections
(`cutter::Half::ends`, from `build::offset`), walked by the profile's lengths so a walk length
is a ruling at every station (by its own, a shrinking section moved where contacts leave the roll's
window and ended the chart in the blank); the sheet is traced, never the planar envelope extruded
(`Cutter::prism_profile` is undrafted only). A drafted tool the generating rows refuse under a
motion keeping its plane is still the planar subtraction class's. `tests/drafted_tools.rs` and
`solid_sweeps_examples.rs` (`helical.sv`, a rack tooth leaned 15° across the blank and drafted 2°,
which no planar class reads) are the gate: the drafted rack's and the helical rack's spaces within
2e-4 of arithmetic made apart (each section of the blank cut by the tooth's quadrilateral there,
swept by `rack_cut`'s arithmetic), each STL agreeing with the field; a drafted slot's planes and
cones on the tool's field; both T1 refusals.

**A drafted prism running both ways from its parting plane (#684 P):** its sides fold at the plane,
each side's two halves meeting in a convex crease across it at the profile itself, where every
normal between theirs is the tool's: a fan, as a convex corner's is, that runs along the parting
section. `ExtrudedSurface::drafted` reads it half by half (each half its section at the plane and
at its own end), and `SweepContacts::creases`
pairs each side's halves. Admission asks each half as a side; a half's end at the plane is no rim
(T1 asks caps by their rims, and a half's end in `creases` is none); and the crease is asked as a rim is, by one
pass over both (`admission::Fan`): each
half's envelope stepped onto it and its fan stepped off running the same way (E3; a fan whose
normals all touch at the half's instant, as under a motion keeping the profile's plane, carries
the contact nowhere and steps no way), every fan normal touching the blank once (E2), the fans'
contacts joining E4's. The cutter's stations cross the crease between the halves
(`cutter::Drafted`, `Ordinate`): a station is the ordinate below the plane, its fan's turning laid
as `CREASE_SCALE` (a millimetre a radian) of stations, and the ordinate above it that much
further, so the sheet's columns are laid through the fan as through the extrusion; a fan laid much
longer than the contacts it carries move in space (20 mm a radian) left columns on one curve and
folded the fit. Drafted outward both ways, the crease is concave and T2 refuses it (#721 F1b), as
the cutter refuses to section it. `drafted_tools.rs` and `solid_sweeps_examples.rs` (`parted.sv`, the helical tooth drafted
2° both ways from the blank's mid-plane) are the gate: each space within 2e-4 of arithmetic made
apart (each section of the blank cut by the tooth's eight half-planes, the material below the plane
and above it of each side, swept by `rack_cut`'s arithmetic over pieces of the blank split where the
crease passes the profile's corners), the rack's unleaned tooth too (a motion keeping its plane,
the fan sweeping nothing, the halves' envelopes meeting in a ridge), each STL agreeing with the
field; `object_builder::a_tooth_drafted_both_ways_builds_at_the_displays_samples` builds it in the
page.

**A union tool is its members (#684 C, #586):** a body cutting the sweep of a union — its tool a
body that only puts solids on its stock, a union within one, or a placement of one — is admitted
(`admit_body`), built (`brep::export::own`, the page's `Builder`) and metered (`accuracy::Meter`)
from a copy of the drawing with that cut written as each member's (`solid::distributed::lowered`):
one sweep a member, minted once however many placements cut the union's, under its motion, the
placements between minted again over each, every minted solid keeping the one it copies' name.
`Sketch::distributed` sends each member's sweep back to the union's, so its roll is the union's
(`roll::interval`) and its cut faces are named by their routes in the union
(`sheet::SweptCut::read`); a refusal says the member (``its tool's member `bead2`: …``), and a
union whose every member is a ball's tube admits nothing and builds as static material, held to
the union's field as a swept body is. **A ball's tube beside a sweep of another class** (#699 B),
two cuts of a body or two members of a union tool, is a term of the blank that sweep is asked on:
the static remainder is a `MaterialField` (`MaterialField::of_terms`), one static field where no
term is swept, read as ever, and with a tube the tube's own sweep a term of it — any ball's, along a
closed path or a fitted one. So placements alike but for a tube on one side are not read alike, and
a sweep whose sheet the tube's bore opens into is asked its rows where the bore has been taken.
Gate: `union_tools::a_balls_tube_beside_another_sweep_is_cut_with_it`,
`a_balls_tube_on_one_side_parts_placements_alike_without_it` and
`a_balls_fitted_tube_is_cut_beside_a_generating_sweep`. **A union within an intersection or a cut** (#699 A)
distributes first: `(A ∪ B) ∩ C` is `(A ∩ C) ∪ (B ∩ C)` and `(A ∪ B) − C` is `(A − C) ∪ (B − C)`, each
member minted as the body cut and bounded as the drawing cuts and bounds the union, under its name
(`distributed::Tree::Within`; a union that bounds a body parts it alike, a member nothing is left of
sweeps nothing). It is read whole by its B-rep first, and by its members only where the class it is
asked whole refuses it and every member's sweep is admitted (`distributed::parts`, remembered in
`Caches::parts`): a member alone shows the corners its fellows cover, so it may be refused where the
whole is not, and where neither is admitted the refusal is the whole's, in the drawing's own names.
Gate: `union_tools::a_union_within_an_intersection_or_a_cut_is_swept_by_its_members` (two rolled tori
trimmed and bored by a drum, whose crease T2 refuses whole, against the long form and the field) and
`a_member_a_bound_empties_is_left_out`; read whole,
`union_tools::a_union_within_an_intersection_is_the_constant_twists`, the constant twist crossing
the concave corner where both faces' points meet it, creased there (#721 F1d). Members falling to the
closed class and another are each built by its road, where the union is distributed
(`union_tools::a_member_its_class_refuses_is_the_closed_classs`). Not distributed: a union of prisms under a motion
keeping their plane, which `planar_subtraction::asks` reads whole; and a union that is one solid
under a constant twist, swept whole as its set (`distributed::whole`, #721 F1d).
`tests/union_tools.rs` and `solid_sweeps_examples.rs` (`union.sv`) are the gate: the beads' groove
against rows across the rod computed apart, placed and turned, against the long form, two balls'
tubes by Pappus, two tori rolled in the generating class, and the refusals.

**A prism's cap in the blank (#684 F):** a prism standing alone as the tool (its B-rep one undrafted
prism, its profile one loop of lines and arcs, however it was drawn: `admission::Lone::read`, #721
F1b; the prism itself, placed, #684 AC, or what a Boolean leaves of it) whose cap passes through the
blank is no longer refused at T1; any other tool's cap is, saying so. A placed prism is read through its placements: its faces carried by their pose
(`SweepContacts::read`), its cutter the prism's with its profile moved by them (`Cutter::prism`
follows the recipe's `placed` nodes to the prism). The same reading builds a placed prism whose
caps are clear, which was admitted but whose cutter went unread, so its export was refused
(`rack_cut::a_placed_tooth_cuts_as_the_tooth_does`: the rack's tooth placed along the rack cuts as
the tooth does, to 1e-5). Its caps are faces of the
tool (`ToolSurface::Cap`, read over the box its profile lies in, a point off the profile passed
over as the field says), asked M2–E4 and E1 with its sides only where one reaches the blank; M2
refuses only a point in contact at every time (a constant nonzero condition touches nothing — a
side square to a rack's line of centres). At each point of a reaching cap's rim, where a face's
contact in the blank meets the rim, the face's envelope stepped onto the rim and the rim's fan
stepped off it must point the same way, or E3 refuses the fold (a flat end swung so its corners
dig past it), each fan normal touches the blank once (E2), and the fans' contacts join E4's. **T3** then chooses the direction across the
profile, of 36, whose sections through the extrusion keep the band the sampled contacts in the
blank reach farthest from the profile's ends (where a section closes to a ruling) and its corners
(where a section's side leaps from one face's normal to the next's, a crease of the sheet), and
refuses where that is less than a quarter of the band and two of the reach's 96 stations either
side (`Cutter::spread`, `Lone::sections`); the evidence is `Class::Capped` (`Capped`: the
direction, the band, the clearance). The sheet (`sheet::capped_sheet`) is traced at those
sections (`Cutter::across`, `Kind::Across`): each the profile's chord carried along the extrusion
— the low cap's chord, the far ruling, the high cap's chord, the near ruling — its four corners
the caps' rims, convex, a radian of their fan walked as a millimetre (`RIM_SCALE`, so the rows
step through a rim a radian of the motion at a time and `charted` keeps them), every chord
walked as long as the band's middle one so a tapering profile's stations start each piece at the
same walk length. The rest is the generating class's: fit, split, cells, agreement. The native
path refuses a capped sweep by name. `tests/prism_caps.rs` and `solid_sweeps_examples.rs`
(`bar_end.sv`, a tapered bar's flat end cutting a tooth space's floor under a rack's roll, each
height's space read apart from the core by `rack_cut`'s arithmetic and held to 1e-6 of the part,
2e-6 of the space at 0.002 mm) are the gate, with E3's, T3's and T1's refusals;
`object_builder::a_bars_end_builds_at_the_displays_samples` builds it in the page. A placed prism's
gate is `next_tooth.sv` (`solid_sweeps_examples::the_next_tooth_leaves_the_bars_space_turned`): the
bar placed a quarter turn of the roll along the rack and rolled a quarter turn earlier, cutting
the bar's space turned round the disc, within 1e-6 of its volume, its STL agreeing with the field;
`object_builder::a_placed_bars_end_builds_at_the_displays_samples` builds it in the page.

**Every class has its simplest case in `rust/examples/solid_sweeps/`** (#684): one short document
a class — the canal (turned, and along a spline), a slide, a turn, a screw, a screw with sharp edges, the generating class's rack, its
drafted helical rack, a tooth drafted both ways (`parted.sv`) a prism's cap (`bar_end.sv`) and a placed one's (`next_tooth.sv`), a prism's cap under a turn (`flat_end.sv`) and a prism drafted both ways under one (`creased.sv`), a sharp edge along one point's path slid (`vgroove.sv`), the planar subtraction class's conjugate wheel, a union's members — its README row naming the class, and `tests/solid_sweeps_examples.rs`
holding it to its class, to an exact build whose STL agrees with the field and to a volume made
apart from the code under test. A class admitted later adds its file, its row and its test there;
`every_example_is_held_and_named` fails a file the README does not name or no test reads. The
planar generating class's simplest case is the Wankel (`rust/examples/wankel/`).

**A swept body placed is the body moved (#619):** a chain of placements (`shown := wheel in held`,
`x at(under: f) τ`) ending in a body with swept cuts is that body built once and its boundary carried
by the chain's pose (`cad::placed_swept`): `brep::export::exact` moves the B-rep, its pattern
(`pattern::Built::moved`) and the turn its field agreement folds by, the page's `Builder` moves its
build (`sweep::Built::moved`) before the body rule takes it as the operand it stands for, and
`admit_body` admits the body placed. Its volume is the body's to rounding, and a body made from it
(`copy := solid(shown)`) is composed over it. A report asked of a swept solid supplies its exact
B-rep whether or not it is an object (`supply_exact_where`; a drawing's `supply_exact` keeps to
objects), so the body and its placements read one B-rep and no field: a placement's is the body's
own supplied B-rep moved (`brep::export::supply_one`), never a build of its own, so a claim that
places a wheel at thirteen poses builds it once (the radiator bot's full check, 156 s to 55 s).
`tests/planar_subtraction.rs` (`a_wheel_a_frame_stands_is_the_wheel_moved`,
`a_placed_wheel_is_supplied_as_the_wheel_moved`).

**The Wankel, the planar class (#65):** a point's planar envelope is its path (`bore :=
envelope(apex, under: rotor_turn, …)`); `generate::chosen` skips a stationary root. A generated
curve over whole turns of its motion is closed (`Sketch::curve_closed`), a face's lone loop, split
at its middle for the recipe. The rotor is a cut: its blank less the housing's wall swept over the
period (`common` with a sweep keeps the union's, another set). A pocketed prism under a planar motion
is admitted by rows P1–P5 (`solid::planar_class`): the pocket's inner envelope over a whole period
(`envelope::planar::InnerEnvelope`, the kernel's `brep::swept::planar`, #721 F2c, its curve a
`Section` and its material a `Region` the kernel reads off the tool's B-rep, #721 F1d, its refusals typed
`Seen`/`Row` and said by `envelope::planar`; over a formula or generated source: contact roots per sample,
kept where inside every pose, corners where an image recurs), built as the blank in common with
its prism (`brep::sweep::planar`), metered as envelope × slab (`accuracy::Planar`). `claim over
MOTION` advances the placements under it (`Sweep::motion`). A profile field's walls are boxed
(`Boxes`); `ssi` cuts an extrusion square in closed form and `boolean` gives its iso edges straight
pcurves. `rust/examples/wankel/`, `fixtures::wankel`, `tests/{bore,planar_envelope,wankel}.rs`.

**Planar subtraction (#606, #607, #590):** a sweep of a tool standing along the normal of a plane
its motion turns in itself is the blank less the region its section sweeps, slab by slab (the
kernel's `brep::swept::subtraction`, #721 F1c; `solid::planar_subtraction` the drawing's reading;
rows P1, Q1–Q4 in [docs/generating-sweeps.md](../generating-sweeps.md)).  **The tool is read from its
B-rep** (`Subtraction::read`, `Prismatic::along`): the plane is square to the first of its plane
faces' normals the motion keeps at five rolls (P1), and every face is a cap (a plane square to it),
a side (a plane or a cylinder along it) or a leaning side (a plane, or a cone about a line along
it), the sides across any one height leaning alike — by one draft, or none (Q1, refused naming the
face and a point of it: a slanted cut, a side of a prism lying across the plane, a torus).  The
plane is read about the tool's own middle, never the world's origin (#668): the region's tolerances
are taken from how far the section reaches from it, so a cut is one cut wherever it stands
(`swept_dispatch::a_racks_region_is_the_same_wherever_the_gear_stands`).  Its
section at a height is the face the B-rep, cut there by a half-space (`build::kept`), leaves on the
plane, read from the slab's side of a cap at a cap's own height; each loop's lines and arcs walked
with the material on the left from the step on the tool's first face (each face told apart by its
surface and its box, so a plus's opposite arms' coplanar sides are two), each corner one point, so
a drafted slab's stations are matched piece for piece; its material is its loops' signed distance
(`subtraction::Loops`).  The kernel's dispatch asks it outright under a constant twist, and of a
tool the generating rows refuse — a concave corner, a roll never clear of the blank, a second
contact — in their place, so a rack
is still built by its sheet (`extruded`), and a rack tooth with a cap in the blank, or united with
itself, by its region (`rack_cut::a_rack_with_a_cap_in_the_blank_cuts_the_slab_it_spans`,
`the_tooth_united_with_itself_cuts_as_the_tooth_does`: the two classes agree to 1e-5). The slabs are the blank cut at every cap within
it; a union's faces a Boolean merges leave no cap between bands of one section. In each the
kernel's `brep::swept::region` reads the region (its refusals typed, their words
`region::Refusal::words`; two kept stretches walking one curve,
two corners at one distance from a turn's centre, one piece of its boundary) `R = ∪ₜ
poseₜ(section)` within a box about the blank's shadow at every placement: its candidates are
each line's contact (the foot of the perpendicular from the instant centre, `ν·(ωJx + b) = 0` in the
tool's frame), each side of an arc's (`e ∥ ωc − Jb`), each corner's path while the line from the
instant centre lies within its fan of normals (its sides read off the section, so a corner where
members meet is the section's), and — over a roll that is no whole period — every edge held at each
end pose; a point is a candidate only where it lies on the section's boundary at its own pose
(`Kind::at`), and kept only where it lies outside the section at every pose (`Keep::outside`,
`envelope::planar`'s test turned round). Kept stretches are found on a grid of a quarter degree,
their ends bisected, and one of no length (a sample kept where its candidate's domain ends, its
ends and middle one point) dropped (#612); walked with `R` on the left they join where they cross (solved together,
`meet`), run on into each other at the same roll, meet at an end pose (the contact on the held
edge, exactly: tangent there, so the keeping test finds the edge's end up to `√(2 tol ρ)` off it,
`ρ` the envelope's radius, and the two join within that for `ρ` up to eight times the section's
reach) or leave the box, which carries the loop round to the next stretch entering. Where
several meet at one point (an end pose's corner: the held edge, the corner's path, and a hair of the
next edge the keeping test's tolerance keeps), the union's boundary takes the rightmost turn, and a
hair joined at neither end, or only to itself, is dropped (#613: a placement turned 30° boxes the
blank past a rack tooth's tip, which no quarter turn does), an edge held at an end pose as long as
the join's reach there (a flank whose contact left it at its corner just before the roll ended, kept
from the corner as far as the tangency lets the keeping test). A
whole period is where the motion takes the section onto itself (`Setting::alike`: the tool's
symmetry counted, the star's 540° at 4:6), and a roll that is neither one nor clear of the blank at
both ends is refused naming the period. `brep::sweep::subtraction` builds each
counter-clockwise loop and the clockwise ones within it as a profile (each stretch a cubic B-spline
fitted through its exact points within `FIT_MM` or the tolerance's fit, a ring split at its middle)
carried through its slab, a hair past the blank where the slab ends at its face, and cuts it from
the blank at every placement; a drafted slab (#607) is read at `STATIONS` heights and lofted
(`build::lofted`, a B-spline surface a stretch, cubic along it and across the stations) through
every other one, held to the ones between within the fit's bar, its loops matched station for
station (`SweptRegion::matching`). Admission reads its stations within the box grown by each of
`GROWN` in turn until they are alike (#612): the box's sides lie outside the blank, so a change of
shape only where they cut the region is the box's — the measured handle's hub ring, narrowing
with the draft, crosses them 48 mm about the wheel's centre. A change in every box is the blank's
own, refused at Q2 naming the height to step the tool at, found between the two stations that
differ. `accuracy::Subtracted` meters it, reading each sweep by the class's own
`planar_subtraction::found`; a whole roll never clear of its body is refused saying the period
to state. Every period is found by one search (`roll::first_alike`: a degree at a time, none for a
tool the motion does not move) and said in one form (`roll::advice`). `tests/planar_subtraction.rs` is the gate
(the #585 wheel against arithmetic made apart, the long form, two bands as one, a stepped tool,
one arm through, Q3, the drafted wheel at 10 µm, the measured drafted handle above six bands
stepped down it and the square arms, a drafted disc whose islands change refused at their depth,
#613's pinion cut at a copy turned 30° and whole, and at module 1.5 over a roll ending as its flank
grazes the held one or its contact leaves it at its corner just before, stated and whole).

**Export tolerance ([plan](../native-hypoid-plan.md)):** `solventc --tolerance [LENGTH]` (default
0.01 mm; bare number in document units); `solid::export::Tolerance` states every bar once. Sheets
pass within half of it of withheld contacts (`contact_trace::Withheld::Sides`), normals within
`Tolerance::turn`, refined where they miss (`marked`, `Grid::refined`, ≤4 times, 480×400). The STL's measured sag is
within half, float32 rounding counted with it (`mesh::stl_rounding`,
`brep::export::written_within`: far from the origin refused, #60); the mesh contract counts clusters
(`TinyTriangles::clustered`); the field is probed at max(2 tol, 2 µm).
`--measure FILE` checks an export (`solid::accuracy`) and exits 1 over tolerance.
**A STEP's fitted curves follow a stated tolerance and only a stated one** (#961,
`brep::export::step_accuracy`): with `--tolerance` the file states a twentieth of it as its
uncertainty and holds every curve it fits (a traced intersection, a pcurve) within half that of the
exact meeting **on each face it trims**, measured along the face (`step::Fit::stated`) — at a
grazing meeting nearer in space by the angle's sine — so a coarser tolerance writes a smaller file.
Without it the file states the gross 1e-4 mm and its curves are held to `step::Fit::Exact`, 1e-9
mm: a document exported with no tolerance asked reads as exactly as the kernel builds
it (brep.md, "A traced intersection is written as a cubic").
**A file of a body with swept cuts is held to 10 µm where no tolerance is stated** (#699,
`brep::export::held_to`): its sheets are fitted, and at the gross bars one could stand 0.25 mm off
its surface with nothing said. `Tolerance::FABRICATION` is the number and `held_to` the one place it is
chosen, for the terminal, the page and an assembly's parts alike (`exported`); a stated tolerance wins,
finer or coarser. The STL is meshed within what its solid was held to (`Exact::held`). It is no
licence for the STEP's fitted curves, which stay `Fit::Exact`. A static body's surfaces are exact: it
is held to none, its files as they were. A build that writes no file, a claim's or a picture's, keeps
the gross bars (`export::exact` given none).
(`native_sweeps::a_file_of_a_swept_body_is_held_to_ten_micrometres_unasked`,
`native_sweeps::the_pinion_written_unasked_is_within_ten_micrometres`: 16.9 µm off its crown's inner
round at the gross bars, where it now measures within 10.)
**An empty body is refused as one** (#617): a body built with no face is what the document drew,
not a limit of the encoding, so `brep::export::exact` refuses it, whatever path built it, saying
which solid is empty and which statement emptied it (`` `shared` is empty: `b common shared` leaves
no material, so there is nothing to write ``, or its stock holding none) — `combine` checks after
each Boolean and builds the body empty with the statement that emptied it (`Exact::emptied`), and a
static body found empty is combined again a statement at a time to name it (`emptied`) — never a
float32 rounding read off its infinite bounds, nor a STEP file of no faces.  The refusal is the
file's alone: a drawing given the same build (`supply_exact`) reads a body with no material, its
volume 0 (#618).
`an_empty_body_is_refused_naming_the_statement_that_emptied_it` (`tests/brep_export.rs`).

**One sector, sewn round ([plan](../native-speed-plan.md)):** a body whose swept cuts are turns
of one placement about one axis (`solid::sector::indexing`), from a blank alike under the turn, is
built as one sector (`brep::sweep::sector`): its side runs midway across the gaps
between neighbours' contacts (`sector::Boundary`, sliced by spheres about the blank's centres or
planes square to the axis — a spiral tooth space turns most of a pitch, so no flat half-plane
clears it; a contact on the border of two slices is read in both, so that a body gives the same side
wherever it stands, #668: the kernel's `swept_sector::contacts_on_the_borders_of_slices_are_read_wherever_the_body_stands`),
is read back against gaps and field, and with its pitch turn splits the blank (remade
about the axis). Its material is turned and sewn (`brep::pattern`, no
face intersected); a ring's pieces are moved into one period and split at the seam so rings close
on an iso line. A failed premise builds whole and says why. Faces and volume are the whole
construction's; bytes are not.

**Speed:** admission proves placements alike from the solid graph when every
blank operand is a full revolution about the indexing line or a ball on it
(`admission::Equivalence::Revolved`, 1e-12 of the blank; else `Sampled`); such a blank is its
meridian section turned once (`Recipe::meridian`); field agreement probes one sector, reading cuts
not proved positive (`agreement::Sector`, `MaterialField::without_cuts`). Admission, sections,
probes and agreement run on every core (`gcs_core::par`, serial on wasm, answers in order).

**Speed of the Rust kernel's swept cuts:** every shortcut reads what the long way read. A placement
is compared with the first by `SpatialField::below` (`value(p) < t`, a Boolean's second operand
unread where its first decides, a loop's nearest edge sought only within the level, the parity of
its ray first). A body built whole is split by its placed sheets a batch at a time, each sheet in
the first batch whose boxes stand clear of its own (`sector::apart`): sheets that meet none of each
other split as one. A cell's interior points (`query::interior`) are the deepest first by a
hierarchy of its mesh's triangles, the winding number asked only of the points the choice reaches,
and one read settling every candidate in the ball about it no triangle enters (a closed mesh's
winding is constant off it): the deepest candidates of a thin cell, its box's grid, lie mostly
outside it, and two thousand windings of every triangle were read a cell for its four points. A
cell thinner than its first mesh's sag (5e-4 of its box's diagonal) everywhere has no point that
mesh vouches for, and is read again on one ten times finer (`query::SAGS`, #904 A1/A2:
`brep::a_cell_thinner_than_its_first_mesh_is_sampled_on_a_finer_one`).
Under these, the class's Booleans are seeded and traced as any are (brep.md), a cone's step read at
its radius in the pair's box (`Surface::feature_within`, not at its frame's origin, which may be
its apex), and a spline's foot found as `brep.md` says. A blank's prism of whole circles about the
line, along it, is turned as its section (`Recipe::meridian`), so a chamfered gear's blank is made
again about the axis and built as one sector; a side running in to its bore is clear of the cuts
by its gap's angle times its radius, or by how far nearer the axis than every contact of its slice
it runs where that is more (`Boundary::clearance_of`). `tests/swept_speed.rs` and
`sector::a_side_reaching_its_bore_is_clear_by_its_radial_gap` are the gates.

## Rules of the kernel's sweeps that stood in brep.md (#1077)

They were sentences of the kernel's contract when it was one file; it is split along the kernel's
layers now (`rust/cad-kernel/contract/`), and what is only a sweep's is this file's. Each is a rule
under the next two headings, with its gate named as the kernel's files name theirs.

### A screw's pose is read in closed form, the same numbers and the same file to the bit

**Gate:** in the kernel's suite `brep::a_screws_pose_in_closed_form_is_its_composition`.

A screw's pose is read in closed form, one twist seen from another with no level between
(`Screw::at`, `brep::a_screws_pose_in_closed_form_is_its_composition`), and a STEP file's points
written where they go: each reading the same numbers, and the same file, to the bit.

### The tube road traces its two sheets side by side once the collar is traced

**Gate:** none yet.

The tube road traces its two sheets side by side once the collar is traced (`faces::solid`): a
sheet's runs leave seeds on the pinch's rim of its own side alone, so neither seeds the other, and
what each leaves is read after in order, as before — the crossed reverse member 15.4 s to 10.0 s,
its file the same.

### A motion that ends where it began is swept with time as a circle, and has no caps

**Gate:** in the kernel's suite `swept_shell::a_block_goes_a_whole_turn_about_an_axis`,
`swept_shell::a_ball_that_never_leaves_the_middle_leaves_no_hole_there` and
`swept_shell::a_motion_that_closes_with_a_corner_is_refused_by_name`.

`swept::shell::sweep` takes a motion as closed where its poses at 0 and 1 are one to the kernel's
tolerance for the tool's size (`degree::closes`). The number of stretches of time a point is covered
in then changes at contacts alone, and the first pose is no more a boundary than any other: there is
no `Start` and no `End`. Its trims are traced on a circle of times, and two instants of it are never
subtracted but compared by `closed::lag`, the short way round; the times of an open motion are
compared as they always were, to the bit. A point the tool never leaves has no stretch of time, as
one it never reaches has none, and a pose tells the two apart (`never_left`): it is no hole.

Every sheet is parted once afterwards, at one instant, along the contacts there (`cut.rs`), so that
the shell is built of sheets over [0, 1], each side of the cut stating its own end of it. Which
instant is of no account to the solid; a second is tried where the first lies too near an event. A
motion that closes in direction but not in pace is cut first where its pace changes. One that comes
back to its first pose another way than it left has a corner there, and is refused by that name.

### Two faces that share a trim can cross beside it

**Gate:** in the kernel's suite `swept_shell::a_smooth_trim_goes_over_into_a_crossing_of_its_faces`.

Along a smooth edge of the tool the contacts of its two faces run on into one another, and the trim
between their sheets is that edge's. Where one of the two sheets goes under at the edge, the trim ends
and the two sheets cross from there on, at an angle of a few thousandths. A search that holds any trim
of a pair of faces for all of them passes that crossing over. About ends left open the crossings of a
pair are looked for apart from the trim it shares (`degree/tracing.rs`, `follow`), and the two visits
are brought within a micrometre of one another before they are solved for (`close_on_crossing`): about
the trim they come together in the tool as well, about a crossing they stay apart in it.

### A contact is there once

**Gate:** in the kernel's suite `swept_shell::a_circle_with_a_notch_is_one_trim`,
`a_closed_contact_is_there_once`.

A contact that winds is closed by its steps, which can go over a notch shorter than they are, and it is
there again from one corner of the notch round to the other. Nothing is left open, and the sheet is taken
twice. So two traces are one trim where each lies on the other, told along the traces themselves and not
along a chord (`repair.rs`, `overlap_on_trace`), and a copy is dropped or gives the other its notch
(`copies.rs`). A crossing whose two visits are one place of the tool at one instant is none at all
(`Envelope::one_visit`): a face meets its own edge so all along it.

### A face's own seam is no edge of a sweep

**Gate:** in the kernel's suite `swept_shell::a_rim_goes_over_a_faces_own_seam` (slow tier).

Where a face closes on itself the seam's two sides are one smooth surface, and the seam has no sheet
(`join.rs`, `closes_smoothly`). They lie a period apart in the face's chart: a rim cut in two at the
seam ends in the chart at both, and the corner there is solved on the lift nearest the iterate.

### A trim that goes round is missed without a loose end, and is looked for from the cut

**Gate:** in the kernel's suite `swept_shell::a_circle_that_was_not_found_is_looked_for_from_the_cut`.

The trims of a closed motion can all be circles, and a network without one of them is as closed as the
network with it. The cut that parts every sheet at one instant follows each contact from the trim that
passes there. Where the contact goes out of sight, or off its face, and no trim passes (`degree/cut.rs`,
`Lost`), the tracing is run again from beside that place, `AGAIN` times at the most.

### Which stretch of a closed edge is seen at the cut is read on a normal carried there

**Gate:** in the kernel's suite `swept_shell::the_half_of_a_closed_edge_that_is_seen_is_joined_at_the_cut`.

Two contacts part a closed edge into two stretches at the cut, and one of them is seen. The middle of a
stretch says which, on the side the contact at its end faces. Along a stretch of a flat edge the normal
can turn half round, and at the middle it is square to what it was. So it is carried there station by
station (`degree/cut.rs`, `edge_cut`), and not told by the one at the end.

### A closed motion is traced once, and again only where that can add a trim

**Gate:** in the kernel's suite `swept_cuts::a_closed_motion_traced_once_is_cut_at_any_instant` and
`swept_cuts::a_tracing_adds_only_trims_that_were_not_there`.

The trims of a closed motion are the same wherever it is cut. They are traced for the first instant
that is tried, and for the next the same tracing is taken with its times counted from there
(`degree/tracing.rs`, `Circuits`). Where a cut or the finished sheets show places that a trim was
missed beside, the tracing is run again from those too. If that brings no trim that was not there
(`adds`: known by its two sheets and its two corners, and by the count of those alike, not by how it
was stepped along), the sheets would be what they were, and that way of dividing the tool is given up
for the next. So it is for a motion that does not close.

### A sheet that no trim ends is walked to where the motion covers it

**Gate:** in the kernel's suite `swept_shell::a_sheet_that_no_trim_ends_is_walked_to_where_it_goes_under`.

A region that lacks a trim cannot be divided, and has no finished sheet for the audit to read. Its
sheet is walked from its rings (`shell/piece.rs`, `ways`), to either side, as far as the next ring;
where the motion covers it with no ring on the way (`shell/audit.rs`, `astray`), the tracing is run
again from beside that place, as it is for a covered sheet. The refusal stands where none is found.

A tracing that is run again goes on from the arcs the first search had (`degree/tracing.rs`, `Known`).
Only the starts at the missed places are followed, and the arcs between the same two sheets are
followed again after them: such an arc may be what kept the missing one from being found.

### Trims do not meet at a corner the motion covers

**Gate:** in the kernel's suite `swept_shell::trims_do_not_meet_at_a_corner_the_tool_is_over`.

Three sheets meet at places that a fourth covers, and nothing in the three equations says so. A corner
proposed further from the end of a trim than a finished sheet may be covered by is asked of the tool's
own distance, as a loose end is (`degree/surfaced.rs`, `held_under`), and is not taken where an instant
holds it. The arc that goes on under a sheet standing out of it is cut at the two corners it has there
(`degree/occlusion.rs`), also where the arc is one edge's sheet crossing itself.

### A crossing of two edges ends at the corner they share only where it leads there

**Gate:** in the kernel's suite
`swept_shell::a_crossing_of_two_edges_does_not_leap_to_the_corner_they_share`.

Two edges of the tool that share a vertex meet all along the way of it, so every place there solves
their crossing. A trace is joined to one (`degree/network.rs`, `on_shared_vertex`, `leads`) only where
it goes on that way from its end, or is followed there; that it is within the reach of the search does
not say so. What it ends at instead is another corner, and the trim between the two is found from it.

### A sweep is read in a unit its tool is of ordinary size in

**Gate:** in the kernel's suite `swept_shell::a_small_tool_is_swept_as_one_of_ordinary_size` and
`swept_shell::a_large_tool_is_swept_as_one_of_ordinary_size`.

The search for the trims of `swept::shell::sweep` steps, reaches and looks about it by lengths, and
its lines lie one apart. They suit a tool some tens across. A tool from 8 to 100 across is read as
it is, to the bit; another is mapped with its motion and its allowance by a power of two that brings
it near 20, and its solid is mapped back (`shell/unit.rs`). A power of two rounds nothing, so
neither map costs the answer anything, and no length in the search is asked what size its tool is.

* How near a sheet is held to the boundary is the model's length and not the unit's: a large tool's
  sheets are held to the same 3e-4 mm as any other's, and a small tool's to that much of its unit.
* A large tool of many small faces is large to the search too. It is made no smaller than leaves
  three quarters of its edges one long.
* A small tool that goes a long way is made larger only while the whole sweep stays within 400, for
  the lines cost the square of that.

### A traced sweep is fitted to the tolerance it is asked for

**Gate:** in the kernel's suite `swept_shell::a_sweep_is_fitted_to_the_tolerance_it_is_asked_for`,
and in the slow tier `swept_shell::a_sheet_held_nearer_for_its_size_is_given_more_controls`.

The tolerance is passed in (`swept::shell::sweep_to`), and the front door passes the caller's on. Its
sheets are fitted to 0.3 of it, and the solid is checked against, and states, the whole.
`swept::shell::sweep` asks for `STATED`, 1e-3, whatever the tool's size: a large tool is not fitted
looser for being large, but only where its caller says so. A tolerance under `STATED` is refused.
One far looser is held to all the same, but the sheets are fitted no looser than 3e-3 in the unit
the tool is read in, for the trims are parted by lengths of that unit, and sheets as far off as those
do not meet.

A large tool read small is fitted nearer in that unit, and a cubic net needs controls as the inverse
root of its tolerance. The controls a region may take before it is divided instead go with it
(`charted` in `shell/solve.rs`), or it is halved for its tolerance alone, and again at every depth.

### A slight motion is searched on the scale of the skin it adds

**Gate:** in the kernel's suite
`swept_shell::a_crossing_is_joined_to_its_fold_by_the_heights_of_its_sheets`,
`swept_shell::a_crossing_under_a_brief_visit_ends_where_it_goes_under`,
`swept_shell::a_crossing_is_followed_from_a_fold_it_does_not_come_back_to`, and in the slow tier
`swept_shell::a_tool_that_hardly_moves_is_traced_on_the_scale_of_its_skin`,
`swept_shell::a_rim_goes_on_where_the_whole_motion_shows_it`,
`swept_shell::the_first_corner_of_a_tool_can_be_an_island`,
`swept_shell::wires_are_held_to_one_way_round_only_once_they_are_closed` and
`swept_shell::a_step_does_not_leap_from_one_visit_to_another`.

A sweep that goes no further than a fraction of its tool is the tool with a skin on it, and no one
unit is of ordinary size in it: its trims run along the tool, and bend and end across the skin.
`Envelope::grain` (`degree/slight.rs`) is how thin the skin is, of 7 in the unit the sweep is read
in, and is 1 for every motion that goes further.

* **The least steps of the search go with the grain, and how far about an end it looks with its
  root**, for a skin h thick on a tool curved at R shows what is h across and √(hR) along. The long
  steps stay as they are.
* **A step asks when, and not only where.** All the visits of a sheet are at nearly one place, and a
  step that comes down on another of them is as near as it should be. Where its instants leap by
  more than a fiftieth of the motion, the step has to go there by halves too (`Envelope::advance`).
  This holds for every motion.
* **What a line says of a station is held to the tool's distance over the whole motion**
  (`Envelope::told`), for one visit of many can be missed among the roots on a line, and then a
  station is shown that is covered, or the line does not balance and says nothing. Only a slight
  motion is asked, and what the distance does not tell is as the line has it.
* **A crossing is followed from the fold of a contact that has none** (`Envelope::fold_starts`),
  where it goes under another sheet before it comes out at a fold again. This holds for every
  motion, once nothing else is left to follow.
* **An island at a corner of the tool's first or last pose is looked for from beside the corner**
  (`beside` in `degree/tracing.rs`), and to 2 µm of its trim: it can be a hundredth of a millimetre
  across, and a line that comes to an edge of the tool tells nothing. This holds for every motion.
* **Wires are held to one way round only once all are closed** (`orient` in `degree/network.rs`).
  Two open ones can go against each other for what is not yet traced between them.
* **The end of a crossing agrees with its fold by its height over the two sheets**, and not by how
  far along them it is: beside a fold that is known no better than rounding over the angle between
  them (`towards_fold` in `degree/dip.rs`). This too holds for every motion.

### A trim that ends is run on to why it ends, and one that another sheet covers is parted there

**Gate:** in the kernel's suite `swept_shell::a_crossing_over_a_contact_is_followed_from_its_fold`,
`swept_shell::a_crossing_ends_at_the_fold_its_contact_goes_under_at`,
`swept_shell::a_crossing_that_runs_far_as_its_instants_part_is_followed`,
`swept_shell::a_point_beside_a_bent_trim_is_not_a_covered_sheet`,
`swept_shell::a_crossing_with_an_edge_is_followed_by_the_edges_own_time`,
`swept_shell::a_contact_is_followed_the_short_way_round_a_closed_edge`, and in the slow tier
`swept_shell::a_rim_of_an_end_pose_is_parted_at_a_pinch`,
`swept_shell::a_hollow_that_closes_between_two_stations_is_parted`,
`swept_shell::the_rim_of_a_slit_that_closes_is_found` and
`swept_shell::an_arc_of_less_than_a_micron_can_bend`.

The trims of `swept::shell::sweep` are traced from seeds, and nothing in a closed network says that
one is missing or that one runs where another sheet covers it. Six places are therefore looked at
by what holds there, and no trim is moved to hide them:

* **A contact that goes under its own face** (`degree/dip.rs`). Its height over the face, held to
  the point, has a root at its own instant, which is divided out; the double root of what is left is
  the crossing, walked from the fold it starts at to the one it closes at. Where two stations of the
  contact step over the whole stretch, the crossing says where its fold is and the contact is parted
  there. The part beyond is under its own face right up to the fold, however little covers it.
* **A contact that comes out between two folds** (the same file, `risen_contacts`). It can be shorter
  than the lines are apart. The crossings over what is under on either side end at its folds, so a
  loose one that comes to a fold with no contact there starts it, on the side where it shows. Gate:
  `swept_shell::a_rim_that_shows_between_two_folds_is_found_from_the_crossings_there`.
* **A crossing of a face with itself that ends on a knot** (`degree/coupled.rs`, `pinch_on_knot`). At the
  end the fold and its rate along the inverse orbit are nought. Where the face is a spline, or one
  turned or drawn along, that rate jumps at a knot and can go over nought there: the end is solved for
  on the knot from both sides, and the fold has to grow away from it both ways. Gate:
  `swept_shell::a_crossing_of_a_turned_face_with_itself_ends_on_a_knot`.
* **A crossing with the sheet of an edge that moves nearly along itself** (`degree/edge_walk.rs`).
  The sheet turns half round within microns of the point where it moves exactly so, and no section
  across it solves. The crossing is a regular curve in the edge's own time, and is walked by that.
* **A strip between two trims that closes between two of their stations** (`degree/overlap.rs`). How
  far each trim is under the other's sheet is solved for, both trims are parted where that is
  nought, and the crossing of the two other sheets joins the corners. One of the two can be a contact
  that the sheet goes over into the next along, which is parted the same way. Where to solve is asked
  of the chords, and no more closely than those can say: a chord of a trim that bends within a step is
  off it by a good part of its length. Gates: in `swept_shell`,
  `a_contact_that_goes_under_a_sheet_between_two_stations_is_parted` and
  `two_bent_trims_that_pass_each_other_within_a_step_are_parted`.
* **Where a cubic guesses a new station badly the chord is asked as well** (`shell/refine.rs`,
  `TRUSTED`), and the one that was nearer to what is solved from it is kept. Over one long step and
  two very short ones the cubic can go past the end of the trim, and where that turns back beside
  itself the station solved from there is not between its neighbours. Gate:
  `swept_shell::a_trim_is_not_refined_to_beyond_its_own_end`.
* **A crossing whose visits change order is parted there before it is refined** (`shell/refine.rs`,
  `swapped`). An edge can end at a vertex on a face. Where that face's contact passes the vertex, the
  crossing of the two goes through the vertex's path, on which its visits are one, and one comes to
  be after the other that was before. A new station is held to the order of both its neighbours, so
  as not to fall on that path, and over such a step there is none. Gate:
  `swept_shell::a_crossing_whose_visits_change_order_at_a_vertex_is_refined`.
* **A ring in a cap's other ring votes for the side of a hole** (`shell/solve.rs`, `orient`), if with
  next to no weight. A closed edge that comes out of a hole is one shell with it and has no other
  vote. Gate: `swept_shell::a_closed_edge_that_leaves_a_hole_of_a_cap_has_the_side_the_hole_says`.
* **Corners of a face at one place are one vertex** (`shell/assemble.rs`, `ONE`). A hole can touch
  the ring round it in a point, and nothing but the face itself joins the two there. Gate:
  `swept_shell::rings_of_a_face_that_touch_do_so_in_one_vertex`.
* **Where the chart that seemed simplest does not fit, those that seemed as simple are tried**
  (`shell/solve.rs`, `charted`). A strip a few microns wide is one cubic to the trial in every chart,
  and in one that lies askew to it the fit needs a net all over, while no cut can divide it. Gate:
  `swept_shell::a_strip_too_narrow_to_divide_is_fitted_in_another_chart`.
* **A sheet that turns over between its two contacts** (`degree/turned.rs`). Where an edge goes along
  itself for an instant, neither of its faces goes forward, so its contact with each passes through
  the point, and past it the edge sweeps with its faces exchanged. Its sheet shows where one of them
  goes forward and the other back, which is two opposite quarters about the point: two regions that
  touch, and not one whose loop crosses itself. Both contacts are parted there and joined about the
  point by those signs. Gate: `swept_shell::a_sheet_that_turns_over_between_two_contacts_is_parted`.
* **A trim followed on under the tool** (`degree/surfaced.rs`). A station shows where the crossings
  of a line through it say so, and a line that misses two of them, one in and one out, balances. So
  an end that nothing meets is asked of the tool's own distance at every pose of the search, and down
  each dip between them, and one that the tool holds at some instant is cut back to where the trim
  goes under. An instant that holds it is a witness; that none was found shows nothing, and the end is
  left. Only the open ends are asked: every step, or every end, would cost too much. Gate:
  `swept_shell::a_trim_followed_under_the_tool_is_cut_back`.
* **A trim that stops while it still shows** (the same file). A line that misses one crossing says of a
  station that shows that it does not; the normal of a round tool's rim comes out through the rim
  across, where two sheets begin at one point. So an open end that the tool does not hold is followed
  on by its own equations for as long as the tool's distance has nothing over it, and not past its
  fold or along a trim that is known. This is a try of its own, the first grid again, where the first
  and the local ones have left something open: some of those take an end past a corner less than a
  micron wide. Gate: `swept_shell::a_rim_is_followed_to_its_corner`.

**Each edge of the tool is allowed what it stands off its faces** (`Envelope::allowed`). A cut with no closed
form, as a plane's of a cone, is an edge fitted to the tolerance of what was cut. What is left can be
much smaller, and its edges stand off by several times what its own size allows, with nothing stated.
A smooth join is a point of the edge and one of the face, and was refused wherever the two are further
apart than that: a trim in pieces, broken at the same places of the edge at every instant. So the
tool's edges are measured before it is swept (`Brep::standing`), and a join, a corner or a cap's outline
is held to the edges it is on (`Envelope::threshold`). Everything else is held to what the caller allows
of the whole tool: the worst edge of the Tumbling Benchy stands off by eleven times that, and allowing
it everywhere joins trims elsewhere that are not one. Gate:
`swept_shell::a_cut_edge_stands_off_its_faces`.

**Where a contact goes over from one edge to another at their vertex, their sheets cross from there in
a direction of closed form** (`Envelope::parting`). The face's sheet and both edges' have one normal at
that corner, so that the cross product of two of them is rounding. Each edge's sheet falls away from
the face's by the square of how far it is from its contact, `a` or `b`; the two meet along two lines,
the vertex's path `x a + y b` and the crossing, `x a - y b`. Gate:
`swept_shell::a_contact_goes_over_from_edge_to_edge_at_a_notch`.

Two rules of the trims are kept from asking more of such an edge than it holds:

* **A corner says one thing once** (`junction_on`). Where a contact leaves a face at a corner and the
  two edges' sheets cross from there, the face's contact and the edges' two tangents say the same. Of
  fitted edges they say it differently by the angle of the fit, and no corner answers to both.
* **What goes under at a pinch is covered by as much as is known there** (`sunken`, `off_faces`): its
  loose end by four times what that edge is off at that place, the rest at all, as the cover thins out
  to nothing at the pinch.

**Two visits are told apart by their instants, and where that leaves three ends about one corner open
by how far the tool carries the point between them** (`Envelope::parted`, `close_triples`). Next to
what the tool turns about it hardly moves, and the instants of one visit run apart within a micron.
There every visit is as near to every other by that measure, so that it is never asked first.
Gate: `swept_shell::a_corner_beside_the_pivot_joins_visits_of_different_instants`.
* **A sheet that the motion covers where no trim was found** (`shell/audit.rs`). The audit walks out
  on the sheet from the covered point to where it comes clear, and the tracing is run again from
  there, `ROUNDS` times at the most. What it still finds then is refused by its place.
* **One line is asked before the whole motion** (`Envelope::runs_on`). A pose that holds a point by
  more than a distance has a ball of that radius about it in the sweep, so where a line through the
  point comes out of the sweep nearer than that, no pose does. That is read in under a millisecond.
  The search it saves takes longest for a point of the boundary, as nearly all are. A line that runs
  on proves nothing, and the search is made; so it is where the line cannot be read.

Next to a fold the two instants of a crossing are nearly one, and rounding in the height between its
sheets hides how far apart they are. There a station is told from its place and not from its instants,
and below `dip::FINE` of the motion no station is solved for at all: the crossing goes straight to the
fold, which is well placed. Gate: `swept_shell::a_crossing_of_nearly_one_instant_comes_to_its_fold`.

The other way about, a crossing of a face with itself stops short of the pinch it ends at, and there
its instants may be far apart, for they part as the root of the way. So the pinch is solved for from
as far apart as `FAR_VISITS` of the motion (`degree/junction.rs`), and is taken by what is solved: it
is between the two instants, within reach, and on the way the crossing runs. Gate:
`swept_shell::a_crossing_comes_to_its_pinch_however_far_its_instants_are`.

### Trims that end about one corner of the tool may end at two of the solid

**Gate:** in the kernel's suite `swept_shell::five_ends_about_two_corners_are_told_apart`,
`swept_shell::a_trim_that_steps_over_two_corners_is_parted_at_both`,
`swept_shell::two_edges_that_cross_between_near_corners_are_joined`,
`swept_shell::a_crossing_that_turns_back_within_a_step_is_followed_round`,
`swept_shell::four_trims_about_two_corners_that_are_one_meet_at_it`,
`swept_shell::a_second_copy_of_part_of_a_trim_is_dropped` and
`swept_shell::a_contact_that_goes_round_its_edge_at_another_time_is_not_closed`; and on two
pieces cut out of the Tumbling Benchy, whose whole sweep is too long for the suite,
`swept_cuts::a_start_that_was_tried_does_not_stand_for_one_beside_it`,
`swept_cuts::a_returning_crossing_closes_where_parts_of_it_were_traced`,
`swept_cuts::an_arc_traced_from_its_pinch_is_not_added_again`,
`swept_cuts::four_trims_about_a_fold_at_the_cap_are_not_brought_to_one_corner` and
`swept_cuts::a_join_that_is_hardly_under_a_crossing_shows_without_a_gap`.

The contacts of two faces can pass a vertex of the tool a hair apart in time, and leave two corners
nearer to one another than any step of a trim. The ends there are not welded for being near:

* **Free ends that close one fan** (`bridge_short_trims`) are parted in every way that leaves two or
  more at each corner, and the one way is taken whose corners solve and have an arc between them.
  That arc is a boundary or a crossing. Where nothing stands far enough over it for its visibility to
  be measured, it is taken if neither side is inactive and no pose covers it.
* **Four trims whose two corners are nearer than an arc can be** (`shortest_arc`, sixteen times what
  a solve is good to) and leave no way of parting them end at one corner of four.
  Not so a rim of two caps, a cut of each and the smooth join of their faces, where the join has
  turned back at its fold before cap time (`sunk_at_cap`) or the caps overlap beside it
  (`caps_part`): its corners are a real distance apart, and `cap_regions` finds them. Made one, they
  left two edges that crossed next to it. Whether a side of the join is inside the sweep at the
  corner of four is read there, and does not go by where the four trims stopped.
* **A trim that steps over both corners** (`degree/skipped.rs`) is parted at each. So is the crossing
  of two sheets that a notch of a third face or edge stands through, whatever it has between the two
  corners. What lies past a corner is outside the third sheet, or, where that is an edge one face's
  contact ends at and so has its normal, on that face. Gate:
  `swept_shell::a_contact_goes_over_from_edge_to_edge_at_a_notch`.
* **Two arcs between the same two faces meet at a vertex** (`degree/bend.rs`) where the line between
  the faces bends: a Boolean leaves a ring's own two seams so. They say of the corner only that it is
  on a line, so it is taken from the vertex, at the instant the contact goes over it. Gate:
  `swept_shell::a_contact_goes_over_where_the_line_between_two_faces_bends`.
* **A crossing goes by the end of its edge** (`degree/chart.rs`, `past_the_end`). It can touch the path
  of a vertex and turn back into the sheet, and what a step along it is guessed from is past the
  edge's end. The guess is read from the sheet at the end, and what is solved for is on the edge.
  Such a guess never ends a search: along the path of a vertex the edges that share it always meet,
  and a crossing of two edges solved for on that path (`on_shared_vertex`) is none. Gate:
  `swept_shell::a_crossing_goes_by_the_end_of_its_edge`.
* **The tip of a sheet's crossing with itself is offered beside what else ends near**
  (`degree/network.rs`, `regular_fans`), wherever the arc runs on to it. On a short one the arc's own
  beginning ends near. Gate: `swept_shell::a_short_crossing_of_a_sheet_with_itself_ends_at_its_tip`.
* **A sheet that leaves a hollow edge over a cap is looked for from the edge** (`degree/network.rs`,
  `off_edge`). The two cross all but along the edge, and a step along the way they leave in is off the
  cap where the edge turns from it. Gate:
  `swept_shell::a_sheet_leaves_a_hollow_edge_of_the_first_pose`.
* **Two corners with the crossing of two edges' sheets between them** (`degree/corner_strip.rs`) are
  joined by it, started from the faces' speeds at the vertex.

What was traced from elsewhere is part of the same corners, and does not stand in their way:

* **A start that was tried does not stand for one that was not** (`Tried`). Of starts beside one
  another only one is walked from, and that is chosen among those still to be tried.
* **A crossing that returns to a vertex by way of corners** (`continue_returns`) can have parts that
  were traced already. Where the corners do not close as they are, those parts are taken out, their
  corners are solved again with all that meets there, and the result is kept only if it leaves fewer
  ends open.
* **What one tracing has loose the next can have whole**: where a local search is exchanged for part of
  the first (`tracing.rs`, `exchange`), the arcs that repeat one held at both ends go.
* **The ends near a corner are tried nearest first, and the small fans before the large**
  (`degree/network.rs`, `FanSearch::search`). What is given up at the budget is then the large ones.
  An arc has both its ends at one corner only where it is a loop (`is_loop`): one shorter than the
  reach has both near each of the two corners it joins. The first step from a start may be shorter
  than the least step (`tracing.rs`, `SHORT`), so such an arc is traced. What can be no part of a
  trim goes where fewer ends are loose without it (`without_scraps`): a piece that short with a loose
  end, and pieces that hang together, shorter than the reach, with no other loose end near. Gate:
  `swept_shell::trims_shorter_than_the_reach_of_their_ends_are_sewn`.
* **A smooth trim that steps over a notch is parted like a crossing** (`degree/skipped.rs`, `passes`),
  where the two trims with the notch that come to it are sewn to its two sheets. Gate:
  `swept_shell::a_smooth_trim_is_parted_where_a_notch_stands_through_it`.
* **An edge is on its own face in the first pose and the last** (`degree/chart.rs`,
  `untrimmed_crossing`). A crossing of the two solved for at one instant, to what an instant is solved
  to (`at_once`), is the boundary they have there and none.
* **A vertex's path shows where the contact beside it does** (`degree/boundary.rs`, `strip_shows`).
  Where a contact comes to a vertex, the edge's sheet between the two is thinner than any offset, and
  a line beside the path is on the face. On the other side the sheet can turn within the least
  offset, and is told there by where it is (`TURNED`).
* **A step along a vertex's path keeps each edge's faces in their places** (`degree/chart.rs`,
  `turned_over`). Where the leading face and the following one have changed places the edge had no sheet
  in between, however short that was, and the path ends before it.
* **A crossing is at a corner it goes by where its two sheets are one all the way there**
  (`degree/network.rs`, `undivided`), to what the source is known to. Two sheets tangent to one another
  cross along two lines, and edges that miss their vertex by e part those lines by the root of e.
* **An edge's crossing with itself that was traced twice** from its pinch is there once
  (`third_traced`, asked by `bridge_pinches` as by `swallowtails`).

A smooth join of two faces can have a crossing of the same two beside it that stands over it by less
than the source is known to (`source_threshold`). The join is shown there: the side that is hardly
under is solved for on its own line (`hardly_under`). Else it is shown or not by which roots a line
happens to find, and the trim has a gap with nothing at its ends.

A crossing that turns back within a step is walked round to the loose end it comes to
(`degree/hairpin.rs`). A trim is closed on its own start only from a station within a chord of it: a
solve can find the start from any distance, and a contact may go round its edge at another time.
A loose trim every station of which lies on one that is sewn is a second copy of it, and is dropped.

### A motion that is one twist at any pace is swept as the even twist over what it covers

**Gate:** in the kernel's suite `swept_shell::a_motion_that_goes_back_the_way_it_came_is_swept_once`,
and in its library `swept::degree::twisted::tests`.

A tool carried by `exp(f(t) S)` is at the same poses, whatever the pace `f`, as one carried evenly by
the twist `S` from the least of `f` to the greatest, and sweeps the same. A motion that turns back
goes over every pose twice, and each of its trims would be under itself. So `swept::shell::sweep`
reads the body's twist all along the motion (`degree/twisted.rs`), and where it is one twist but for
its pace, turn, slide or screw alike, takes the even one. A turn of a whole circle or more is once
round, and closed. Every station's pose is held to the even twist's to 1e-10 of the tool's size: a
motion that is only nearly one twist is left as it is.

### A tool under one twist, at any pace, is swept exactly, and traced only where that refuses

**Gate:** in the kernel's suite, for a turn once round
`swept_shell::a_drum_turned_once_about_a_line_in_its_middle_plane_is_swept`,
`a_ring_turned_once_about_a_line_in_its_middle_plane_is_swept`,
`a_cone_turned_once_about_a_line_that_meets_its_axis_is_swept`,
`a_hammer_turned_once_about_an_oblique_line_is_swept`,
`an_egg_turned_once_about_an_oblique_line_is_swept` and, in the slow tier,
`an_angle_turned_once_round_square_to_its_ends_is_swept` and
`a_flower_turned_once_about_an_oblique_line_is_swept`; for a part of a turn
`a_block_swung_on_a_hinge_is_swept`, `a_hull_swung_on_a_hinge_is_swept`,
`an_ell_swung_on_a_hinge_is_swept`, `a_block_swayed_square_to_its_ends_is_swept` and, in the slow
tier, `a_pair_swung_on_a_hinge_is_swept`, `an_ell_swayed_square_to_its_ends_is_swept`,
`a_hammer_swayed_square_to_its_ends_is_swept` and `a_drum_swayed_square_to_its_ends_is_swept`; for a
slide `swept_shell::a_drum_pushed_along_its_axis_is_swept`,
`swept_shell::a_ring_pushed_in_its_plane_is_swept`,
`swept_shell::an_ell_pushed_along_an_edge_is_swept`,
`swept_shell::a_bored_block_pushed_along_an_edge_is_swept` and
`swept_shell::a_hammer_pushed_along_a_diagonal_is_swept`.

A constant twist moves along itself, and so does every surface a curve of the tool draws: the prisms
of a slide, the surfaces of revolution of a turn, the helicoids of a screw. Along a line every plane,
cylinder and prism of the tool that has the line's way slides in itself, in any number of surfaces
at once; an edge along it sweeps no sheet; and a ring has contacts that are one circle at every
instant. About an axis every plane across it and every surface of revolution about it does, and two
edges that are mirror images in a plane through the axis draw one surface between them, each at its
own instants. A tracing has nothing to follow there. The arrangement (`swept::closed`) asks for no
contact: its candidates are the tool where it starts and where it ends, and the surfaces its edges
and contours draw, each once and in closed form. So where a motion is one twist at some pace (above),
`swept::shell::sweep` asks the arrangement first (`shell/constant.rs`), and for a turn that goes
once round or more its shadow alone, in the unit the tool is read in and to the tolerance a traced
sweep states, and what it gives passes the same check of the solid. Its faces are exact: the seeds
mostly stand off the oracle by 1e-7 or less, where fitted sheets stand off by 1e-5. A tool the arrangement
refuses (a free-form or an oblique wall, a hull whose planes' pieces do not close) is traced as
before, and so is one whose edges are known to stand off its faces.

The tolerance it is given is its own, a part in 10⁸ of the tool, however loose the sweep's is: it is
how near two points are one, and no more, for nothing there is fitted to it. At the thousandth a
traced sweep states, a lens's rim was one point with the pole of its ball. **Gates:**
`swept_shell::a_lens_goes_along_a_line`, `swept_shell::a_grooved_wheel_goes_along_a_line`,
`swept_shell::a_bend_goes_along_a_line_in_its_plane` and
`swept_shell::a_rounded_block_goes_along_an_edge`.

**A turned tool is under a constant twist where some spin about its own axis makes one of its
motion** (`shell/spun.rs`). Spun before each pose it is the same solid, so what it sweeps is the same
set. Where its axis keeps its direction and a point of it runs on a circle square to that, a helix or
a line, the spin is the angle gone round, and an orbit is a turn about the middle of its circle. A
ball is turned about every line through its middle, and is read so on a circle or a line. The tool is read as turned from its faces and
edges: every surface is one about the axis, and every edge a circle about it or one that its faces run
on into each other along. A cone wider than its orbit has a hollow in the middle whose apex every
pose's sheet goes through: a trim of no length, which no tracing comes to. Gates:
`swept_shell::a_turned_tool_on_an_orbit_is_swept_as_a_turn_whatever_its_own_spin` and
`swept_shell::a_cone_wider_than_its_orbit_leaves_a_hollow_with_an_apex`.

### A candidate left out by its sites is asked for again where the solid is wrong for it

**Gate:** in the kernel's suite
`swept_shell::a_cone_swayed_across_its_axis_keeps_the_groove_in_its_end`, and in its slow tier
`swept_shell::a_block_rocked_about_a_line_is_whole`.

The arrangement takes only the candidates that carry some of the boundary, and each is read for that
at some hundreds of its points. One that carries a scrap between them was left out, two cells were
one, and the solid was wrong by the scrap: a hundredth of a millimetre at a corner of a rocked block,
and by 0.07 where a swayed cone's end leaves a groove, an island within one face. A touch between two
candidates that is missed makes two cells one as well. So the solid is read beside its own boundary
(`closed::wrong_beside`): a hair either side of every face at points a hundredth of the solid's size
apart, and on a ring about points of every edge. Where that or its judge finds it wrong and a
candidate was left out, every candidate is arranged. One still wrong is refused.

### A face with a hole is touched from one of its edges to the other

**Gate:** `swept_shell::a_hammer_swayed_about_a_line_below_its_head_is_swept`.

The stretch of its line a plane face touches along is what its outline cuts from that line, each loop of
the outline closed on itself (`closed::twist`'s `contact_stretch`). Read as one loop, the last side of the
outer edge ran to the hole instead, the cut it has was lost, and the sheet began at the hole.

### A circle in a plane through the turn's axis turns into one surface, whichever side of it it reaches

**Gates:** in the kernel's suite `swept_shell::a_drum_swung_across_its_axis_is_swept`,
`swept_shell::half_a_wheel_turned_in_its_middle_plane_is_swept`,
`swept_shell::a_ball_turned_across_the_axis_is_swept`,
`swept_shell::a_hole_beside_the_axis_and_square_to_it_is_swept` and
`swept_shell::a_hole_swayed_beside_the_axis_is_swept`.

- A circle whose own axis meets the turn's lies on every ball about a point of its axis, so it turns
  within the ball about the point where the two meet (`Rim::ball`). Its two halves turn into one
  surface, which is no ring. A cone's or a cylinder's face whose axis meets the turn's touches the ball
  about that point it is tangent to along a whole ring.
- A circle in a plane through the axis — a ball's great circle, a torus's meridian, a rim there —
  turns into a torus. Where it reaches across the axis that torus is two closed sheets that share their
  tips on it, each a candidate of its own (`Cutter::Spindle`).
- A cylinder square to the axis and off it touches along its two generators farthest along the axis,
  which turn into planes, and along the whole ring nearest it, a circle in a plane through it. That ring
  at each end pose, and the loop in which the cylinder crosses the sheet beside it, are known in closed
  form and given (`square_touches`): they meet where the cylinder, the sheet and the plane all touch, and
  traced they came apart there.

### A flat-faced tool under a turn is read in closed form

**Gate:** in the kernel's suite
`swept_member::an_ell_turned_square_to_its_ends_is_read_a_hair_off_them`.

Whether a turn carries a tool over a point is whether the point's circle, carried back, starts inside
it or goes through a face. A flat-faced tool is its own mesh, so that is one root for each triangle
(`Swept::round`). Read a stretch of the motion at a time, a point a hair off a side that slides in
itself takes a reading for every hair of the way round. The circle that only touches a face, or that
passes through an edge alone, is not told so, and is read as before.

### A cell of the index is small beside a place that all but stands still

A line's crossings are read from one start in each cell it goes through, and are taken for all of them
where they balance. Two missed together, one in and one out, balance as well. Near the axis of a turn
the velocity goes round within a short way of the face, the contacts with it, and a cell as wide as
the face's own bend allows had two crossings that no start came to: an edge far inside was then seen
from outside. So a cell is parted until the velocity at its corners is within two fifths of that at
its middle, or it is four thousandths of the tool (`Builder::face`).

Two things are read so that they do not depend on the way to them. A turn is cut at an instant.
Every place of a step is read in the one plane across that step (`Envelope::passing`): in the plane
across the last station found, the bracket closed where there was nothing. And a point where an edge
moves along itself, which lies by a station, is one point though the steps on both sides of the
station come to it (`shell::bow`).
**Gates:** `swept_shell::a_line_by_the_axis_of_a_turn_meets_all_there_is` and
`swept_shell::an_edge_goes_along_itself_beside_a_station`.

### A shell of edges' sheets alone is turned out by its contacts

A shell is turned the right way round by where two sheets cross on it, or by the caps it meets, or by
the sheets of faces in it. A part of the tool that stands apart and goes round an axis can sweep a ring
that only its edges bound, with none of these. Each contact on an edge has the outward normal of the
tool there, and the region of a ring is to its right about that (`solve::ridden`). It is asked only
where nothing else says. **Gate:** `swept_shell::a_part_that_stands_apart_sweeps_a_ring_of_its_own`.

### Where the axis of a turn comes out of the tool, the sheet has the tip of a cone

**Gate:** in the kernel's suite
`swept_shell::the_trims_that_end_where_a_part_turn_leaves_a_point_still_are_joined`,
`swept_shell::a_scrap_of_a_trim_beside_a_still_point_is_not_its_end`,
`swept_shell::the_cut_of_a_whole_turn_ends_where_a_point_stands_still` and
`swept_shell::a_sheet_is_parted_at_the_tip_of_a_cone_at_the_instant_asked_for`.

A point of a face on the axis of a turn is where it is at every instant. In the face's arguments it
is a stretch of all the times at one place, in space one point. No solve for the instants of a corner
comes to it, so these points are found from the axis (`degree/still.rs`). The boundary has the nappe
of the cone on the outer side of the face.

* **Part of the way round** three trims end there: the contacts at the first and the last pose, and
  the crossing of the face at the one with the face at the other. Each is walked to the point by
  halves. Where two pieces of one trim end near it, the one that comes from further is the trim.
* **Once round** no trim comes there. The contact at the cut (`degree/cut.rs`) ends at the point, or
  starts from it if no trim is met at either end. A point that another part of the tool covers is no
  end of anything.
* **A sheet parted at a level of time** (`shell/piece.rs`) is cut from the point at that time, though
  no trim has a station there then. A part with such a point in its ring is seen from outside, and
  never drawn over its arguments, where one point would be a side.

### An edge's crossing with itself can start where the edge does not move

**Gate:** in the kernel's suite
`swept_shell::a_crossing_starts_where_an_edge_meets_the_axis_of_an_instant`.

The two visits of an edge that crosses its own sheet come together where the edge moves along
itself. About a fixed point two visits at one place are the same point of the edge, and they come
together where it does not move at all: on the axis of that instant. `pinch` solves the one equation
for both, that the edge's tangent and its velocity have no cross product. It is held to the speeds the
velocity is a sum of, as the velocity itself is nought there, and the two visits are told apart by
their times and not by their places on the edge, which are equal.

### Where a sheet touches itself about a fixed point, its crossing has four arms

**Gates:** in the kernel's suite `swept_shell::a_sheet_that_touches_itself_is_crossed_along_four_arms`
and `swept_shell::the_highest_point_of_a_tool_crosses_its_own_way`.

A tool that turns about a fixed point keeps every point of it on a sphere. Where an edge or a face is
nearest to the fixed point, or farthest, its sheet is tangent to that sphere, so where the way of that
point crosses itself two visits of the sheet touch. Each is bent across its own way alone. They cross
along two curves through the point, and a trace along any of the four arms stops there, as the
crossing has no one direction. `degree/touching.rs` solves for the point from the end of a trace: the
height of the one visit over the other has no slope there, and is a saddle. The tracing starts again
on each arm that no known station is on, and the four ends are joined at the point in their order
round the normal.

A motion in a plane does the same: the highest point of the tool keeps its height, and its way crosses
itself in the plane. The arms can leave close by one another, 17° apart where one visit is bent far
more than the other, so a trace is on the arm it runs nearest and on no other. And a visit can go over
from an edge to a face near the point. An arm whose station would be past that is started nearer.

### What slides in its own surface is one sheet, that surface, and its outline is found in it

**Gate:** in the kernel's suite `swept_shell::a_block_turned_and_moved_in_a_plane_is_swept`,
`swept_shell::a_drum_turned_and_moved_in_a_plane_is_swept`,
`swept_shell::a_cone_turned_and_moved_in_a_plane_is_swept`,
`swept_shell::a_hammer_turned_and_moved_in_a_plane_is_swept`,
`swept_shell::a_block_turned_about_the_way_it_moves_is_swept`,
`swept_shell::a_drum_turned_about_the_way_it_moves_is_swept`,
`swept_shell::a_bored_block_turned_about_the_way_it_moves_is_swept`,
`swept_shell::a_cone_turned_about_the_way_it_moves_is_swept`,
`swept_shell::a_hammer_turned_about_the_way_it_moves_is_swept`,
`swept_shell::a_ring_turned_about_the_way_it_moves_is_swept`,
`swept_shell::a_rim_no_two_lines_come_to_both_sides_of_is_found` and
`swept_shell::a_flat_face_with_one_free_edge_is_swept_in_its_plane`.

A motion that turns about a direction and moves only across it keeps every plane square to that
direction. One that turns about an axis and moves only along it keeps every cylinder about the axis.
A face of the tool in such a surface slides in it: every point of it is a contact at every instant,
the contact equation is nought all over it, and no contact curve bounds what it sweeps. The sheets
of the edges in that surface, and the caps of the faces in it, lie in it too and over one another,
and which of them is outside is only rounding. So (`degree/slid.rs`, `degree/slid_outline.rs`):

* **The surface is a sheet of its own**, `Generator::Slid`, and nothing of the tool in it is asked
  for a contact, a crossing or a cap. The sheet that `sweep` builds of it (`shell/kept.rs`) is the
  plane or the cylinder itself, not a fit.
* **What covers it is counted in it.** Just under and just over the surface the tool is a flat
  figure each, carried about in the surface. A point is of the boundary where one of the two came
  over it and the other never did, and the boundary faces the side that did not.
* **Its outline is solved in two dimensions.** It runs on contacts of the figures' edges, on the
  paths of their corners, and on the edges at the first and the last pose. Those are parted where
  they cross or turn back, and a part is taken where the boundary is on one side of it only. Each
  trim keeps the sheet across it, and at a corner of the outline the crossing of the two sheets
  across is a seed for the rest of the tracing.
* **A face that crosses the surface in a circle** bounds the two figures as an edge there does.
* **A curve inside a face can bound them as well** (`degree/slid_section.rs`). A *section* is one in
  which the face goes through the surface, and bounds both figures. A *ridge* is one along which it
  only touches it: a drum's line, a torus's top circle. A ridge has no area to be a figure, but it
  sweeps some, and what the tool does beside the surface it does on the one side. Both run between the
  edges of the face. A surface that the tool goes through at an edge drawn on one smooth face, and at
  nothing else, is given no sheet: nothing slides there.
* **On a ridge the contact is the kept surface's.** A face touches it there at every instant, so its
  contact has no slope there and says nothing: a hit on one is not the face's (`solve.rs`, `accept`),
  the way off it is where the contact does not bend (`cut.rs`, `off_ridge`), and a station there has
  no say in which way a ring runs or what chart holds it (`shell/chart.rs`, `slopes`).
* **An edge that moves along itself on a ridge parts its trims with the surface**, as it does those
  with its faces (`shell/bow.rs`).
* **Rings that go round a sheet bound it by turns** (`shell/solve.rs`, `begins`): the lowest begins a
  region and the next ends it. That says which way each is taken, and the area of a line that does
  not close says nothing.
* **No vertex of a divided face is on its equator** (`degree/divide.rs`, `arc`): a torus or a ball
  turned about its axis touches a cylinder all along that, and a contact that runs through a vertex
  at every instant is on neither of the edges there.
* **On a face closed both ways the rings that go round it bound the band to their right**
  (`shell/piece.rs`, `shifts`, `side`): two of them part a torus into two bands, and which is nearer
  says nothing. Such a ring has no area, so its side is read from the normal its trace carries. A shell
  with no crossing is turned by its caps (`shell/solve.rs`, `capped`): what a face sweeps is after the
  start and before the end. No ring that goes round is a hole, and what its region reaches is of that
  region; of more than two each is grouped with those it reaches until their turns cancel. Gates:
  `a_ring_round_a_face_closed_both_ways_is_turned_by_its_cap`,
  `the_cap_between_two_rings_round_a_torus_is_the_band_to_their_right`.
* **A vertex is on a cut where the cut's side is nothing there** (`degree/divide.rs`, `cut`), and on
  the nearest of its curves. An edge a Boolean leaves is fitted, and what it is cut at stands off the
  ball by as much, so it is not on the circle to a rounding: read by its distance the face was left
  whole, with its poles in it, and no level divided its regions. Gate:
  `swept_shell::a_ball_a_boolean_leaves_is_cut_into_patches`.
* **A face that goes round one way only is whole at first** (`degree/divide.rs`, `wound`): one chart
  holds a rim's round or a ball's belt, as it holds a cylinder. It is cut, as a whole ring or a pole is,
  where the sweep is not closed without. A cut runs across whatever the sweep does there, and four of
  the Tumbling Benchy's fillets, cut, left it open. Gate: `swept_degree::a_rounded_rim_is_cut_only_at_need`.
* **A closed edge at the first or the last pose is a start of its own** (`closed_rims`), whether or
  not two lines come to both sides of it: a whole circle that is missed leaves no end loose.

A motion given by its poses alone is held to keep a surface where the whole of its twist does, to
rounding, at every one of the instants it is read at. A motion that keeps one for a part of its span
only is not parted there. A surface whose curves in a face cannot be followed from edge to edge is not
given a sheet, and the sweep is then traced as before.

**Gate:** in the kernel's suite `swept_shell::a_drum_on_its_side_carried_round_a_circle_is_swept`,
`an_ell_carried_round_a_circle_is_swept`, `a_hammer_carried_round_a_circle_is_swept` and
`a_ring_carried_round_a_circle_less_than_itself_is_swept`.

### What touches a kept plane all along a curve has an edge there

**Gate:** in the kernel's suite `swept_shell::a_ring_turned_and_moved_in_a_plane_is_swept`,
`swept_shell::a_ring_turned_the_other_way_in_a_plane_is_swept`,
`swept_shell::a_drum_rolled_along_a_plane_is_swept`,
`swept_shell::a_drum_lying_in_the_plane_it_turns_in_is_swept`,
`swept_shell::a_bored_block_turned_across_its_bore_is_swept`,
`swept_shell::a_bored_block_rolled_along_a_plane_is_swept`,
`swept_shell::a_hammer_turned_across_its_shaft_is_swept` and
`swept_shell::a_hammer_rolled_along_a_plane_is_swept`.

A cylinder that lies along the planes a motion keeps touches one of them along a line, and a ring
that lies flat touches one along a circle. The face's normal there is the plane's, across every
velocity, so the curve is a contact at every instant though the face is not in the plane.

A motion that ends where it began reads such a ridge, and the section of a face that goes through,
off the tool as it is (`degree/slid_section.rs`, above). One that has a first and a last pose is
traced with the tool parted there, as follows. `slid.rs`, `shuts`, tells the two.

* **The face is parted along that curve** (`degree/divide.rs`, `part_touching`). The solid is the
  same one. The curve is then an edge of the tool in the plane, and the plane is a sheet of its own
  with that edge among the rims of its figure. The face's own contacts on it are not asked for. A
  curve in a plane that can have no sheet is left as it was.
* **A plane that goes through flat faces is read from a tool parted there** (`part_through`, and
  `Slid::tool`): its two figures end on the lines those faces cross it in. Those edges are for the
  figures only. The faces themselves are traced whole, for a trim that runs through the plane from
  one part of a face to the other has no corner there.
* **The face's contact equation is a product there**, of what its normal has in the plane, which is
  nought along the curve, and of the way that points by the velocity. Its sheet is fitted to the
  second (`shell/source.rs`, `Touching`), which goes on through the curve.
* **The sheets that meet there are tangent to the plane and to one another.** No crossing of two of
  them is square enough to be solved for at the curve, so a trim is started a little way in from the
  corner of the plane's outline and ends short of it, and the corner is the outline's. Each sheet is
  then read at the corner itself (`degree/junction.rs`, `on_kept_corner`), not where its trim
  stopped.
* **A corner of a rim that goes the way an edge there runs is known by its instant**
  (`Slid::turnings`). The two edges that meet at it change over there, which of their sheets is
  outside. It is a corner of the trims whether or not the plane is of the boundary beside it, and so
  is the end of such a rim at either pose (`Envelope::known`).
* **A contact along an edge the tool is hollow at is no trim** (`degree/leaves.rs`, `in_hollow`),
  however near under the boundary it runs.

### A face that touches a kept plane at a corner is what stands on it

**Gate:** in the kernel's suite `swept_shell::a_block_rounded_all_round_and_moved_in_a_plane_is_swept`.

The ball at a rounded corner of a block touches the plane of the flat face in one point, the
corner of that face. Where the plane's outline follows such a corner, what goes on beyond it is
that face's own contact, which comes to the corner at every instant. The edges that end there are
smooth and have no sheet to name. So the corner's sheet is the face that touches the plane there and
has the way out of the cover between its two edges (`degree/slid_outline.rs`, `rounded`), and one of
the edges only where there is none.

### A closed curve turned about an axis is divided as a ring is

**Gate:** in the kernel's suite `swept_shell::a_turned_spline_is_cut_into_patches`.

A `Surface::Revolution` whose curve closes wraps round both ways, and no chart of it holds what its
contact bounds. `degree/divide.rs` (`turned_cuts`) cuts it by two planes through the axis and by the
circles of two of its points half the curve apart, off the angles a drawing uses, as it does a ring.

### A line carries the image of a tool to the image of its sweep

**Gates:** in the kernel's suite `swept_shell::an_elliptic_drum_goes_along_a_line_as_a_round_one`,
`swept_shell::a_leaning_bore_goes_along_a_line` and `swept_shell::a_splined_prism_goes_along_itself`.

An affine map takes a line to a line, so a tool with a face that is an image (`Surface::Affine`) is
swept along one as what it is the image of, where its faces are of the arrangement's own kinds, and the
solid mapped back (`shell/constant.rs`, `image`). A wall over any other closed curve, and an edge along
one, is a candidate of the arrangement itself (`closed.rs`, `Cutter::Prism`): it needs no closed form to
be met, only a solid with a face on it.

### Every way of dividing a tool has its first search before any has the others

**Gate:** in the kernel's suite `swept_shell::a_ball_with_a_bore_is_not_searched_to_the_end_at_the_first_way`.

Where a ball or a ring is cut into patches is of no account to the sweep, and of much to the trace: a
seam in a bad place can leave ends open that no search closes, and the searches after the first
(`degree/tracing.rs`, `RETRIES`) take twenty times as long. So `sweep_counted` (`shell.rs`) goes over
the ways twice (`Effort`): with the first search alone, and then with all of them, for the ways that
the first left open. A way whose trims closed and whose solid failed is not tried again.
The searches about the loose ends alone go with the first where they are short, which is where the arcs
about those ends are less than a quarter of all the trims (`Region::share`): each then takes a tenth
of it, and the Tumbling Benchy, which one of them closes, would be searched whole again for every
other way. Of a small tool those arcs are most of the sweep, and the search of them alone took
thirty-three seconds for the ball with a bore, whose first takes two.

### A sheet that comes twice to one corner is parted there

**Gate:** in the kernel's suite `swept_shell::a_drum_whose_sheet_is_pinched_at_a_corner_is_swept`
and `swept_shell::a_hull_whose_sheet_is_pinched_at_a_corner_is_swept`.

Where an edge moves along itself for an instant its sheet narrows to a point and goes on beyond.
The ring round both goes through that point twice, and a face has no neighbourhood there: it could
not be meshed. The ring is parted at it (`shell.rs`, `parted_at_corners`), into two faces, or a face
and a hole that touches its rim.

### A trim of a closed motion that is a whole circle is looked for from the tool

**Gate:** in the kernel's suite `swept_shell::the_circle_of_a_ridge_that_no_line_came_to_is_found`.

A trace that stops leaves a loose end that says something is missing, and a circle that was not found
leaves none. The lines of the first search miss a sharp ridge one side of which lies along them. So a
closed motion's trims are also started where a sheet can end on the tool at a few instants
(`degree/circles.rs`): two edges that sweep a sheet at one vertex, and the contact of a face at each
of its edges. These come last and only fill what the lines left. Where the sheets are cut, an edge
that is seen right to a vertex with no trim there, or all along with none at all, is reported as a
place to look from again.

### The cut of a closed motion goes over the line a face is parametrised from

**Gate:** in the kernel's suite `swept_shell::the_cut_goes_over_where_a_face_closes_on_itself`.

The contact at the cut is walked with steps predicted in the face's own parameters. Over the line
where the face closes on itself a step ends a period away from the face, and is begun again from the
same place on its other side (`cap_station`). A place the cut names twice is not looked for a third
time: what was traced from it once is traced from it again.

### Two rings that meet where an edge moves along itself are turned by where the edge bounds

**Gate:** in the kernel's suite `swept_shell::rings_that_meet_go_over_as_the_edge_bounds_beside_the_point`
(slow tier: `an_edge_that_moves_along_itself_twice_in_a_step_is_parted_at_both`).

Such rings go over to one another at the point (`shell/bow.rs`), and may have been traced either way
round. Which way each should run is not read from the ring: before it is parted it may cross itself,
and what it encloses says nothing. It is read beside the point. The edge bounds the sweep where one
of its faces comes forward and the other goes back, which is two opposite parts of the four about the
point, and a ring that comes in along one side of a part goes out along its other.

### What a line meets of a face is completed in time, and a line that leaves out what a pose holds is not whole

**Gate:** in the kernel's suite `instants::tests::a_face_that_turns_back_twice_on_a_line_is_met_at_both`
(slow tier: `swept_shell::a_line_that_misses_an_entry_and_an_exit_is_not_whole`).

A line's crossings are found from starts spread in space, and an entry and an exit a hair apart can
both be missed. What is left still balances. Where a pose's face stands on the line is a function of
the instant alone: its greatest values are exits, its least are entries, and the poses at the ends of
the motion close the count. So the crossings of a face already found are followed in time from one to
the next (`degree/instants.rs`). A face that stands still on the line has no sign to its speed but
rounding, and gives none. A line that balances beside a trim is refused all the same if it leaves out
a point just under the trim, which the tool holds at the trim's own instant.

A line of the first search that cannot be read is left out. It is only where a trace may start.

### A turn about one fixed line keeps the planes across it

**Gate:** in the kernel's suite `swept_shell::an_angle_turned_once_round_square_to_its_ends_is_swept`
and `a_drum_swayed_square_to_its_ends_is_swept` (slow tier), and
`a_block_swayed_square_to_its_ends_is_swept`.

A face square to the axis of a turn slides in its own plane, and every edge of it sweeps the same
plane. So the plane is one sheet (`degree/slid.rs`), as it is under a motion that turns and also moves
across its axis. Such a turn keeps every other surface of revolution about its axis too, and those
have no sheet of their own: they are the arrangement's (above), which is asked first.
