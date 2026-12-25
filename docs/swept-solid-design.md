# The swept solid, closed (#721 X0–X6): a design for review

`sweep(S, M)` is the set `∪_{t∈[a,b]} M(t)·S` and nothing more (design bible, principle 2). This
note designs **X0**, the one pipeline that builds that set as a closed B-rep in `cad-kernel`, so
that X1–X5 are its cases rather than rows of their own and X6 is its output. It is written against
the kernel as it stands after F2: the trajectory (`trajectory::Trajectory`), each face's contact
under a twist (`contact`), the tool read as faces (`swept::tool`), the classes' sheets
(`swept::{constant_twist, helical, trace, extruded, planar, region, canal}`) and the kernel's
split (`boolean::split`). Nothing below is built yet; it is the plan the boxes are built to.

## 1. What the boundary is made of

For a tool `S` with boundary faces `f(u, v)`, outward normal `n`, carried by `M(t)` over
`[a, b]`, every boundary point of the sweep is one of (Abdel-Malek & Yeh 1997; Blackmore, Leu &
Wang 1997 — the sweep-envelope differential equation; for free-form tools, Machchhar, Plakhotnik & Elber
2017, and Sellán, Aigerman & Jacobson 2021, as the epic's G10 cites):

1. **An envelope point**: `M(t)·f(u, v)` where the face is grazing, `n · v = 0` (`v` the velocity
   of the material point under `M` at `t`). The contact set `Z_f = {(u, v, t) : n·v = 0}` is a
   surface in the face's parameter–time space; its image is the face's **envelope sheet**.
2. **A fan point**: on a convex edge `e(w)` every normal between its two faces' is carried; the
   contact set is `{(w, θ, t) : n(θ)·v = 0}`, θ across the fan — the edge's **fan sheet** (the
   walks' `Fan`, a cap's rim, a drafted prism's crease). A vertex carries a cone of normals: its
   contact set is a curve family over the cone (G1), a **cone sheet** — in the normals; its image in
   space is the vertex's path alone, a curve (step 5).
3. **An end point**: `M(a)·∂S` where the tool is entering (`n·v ≤ 0`) or `M(b)·∂S` where it is
   leaving (`n·v ≥ 0`): the **end faces** (X1). A whole turn has none (#684 N).

The sweep's boundary is a subset of the union of all these. Which subset is the global question,
and it is answered by membership, not by local rules (§4).

## 2. Sheets over explicit domains

Each candidate is a **sheet over a domain**: a map `Σ: D → ℝ³` with `D ⊂ ℝ²` bounded by known
curves. The kernel already builds every kind the classes need; X0 names them one type:

| source | domain `D` | the map | built today by |
|---|---|---|---|
| a face under a constant twist | (station along the characteristic, roll) | the characteristic carried by the screw | `constant_twist`, `helical` |
| a face under a relative rotation | (walk length, station) | each tool point at its contact time | `trace::traced_sheet` |
| a face under a slide or turn of its plane | (curve parameter, extrusion) | the planar cut extruded | `extruded::sheet` |
| a leaned prism's side under a rack's roll (#826) | (curve parameter, height) | the transverse planar cut carried up its helix | `extruded::screwed` |
| a face under any other motion (K2) | (roll, ring height, ±) | the ring root `A cos θ + B sin θ + C = 0` at each instant | — (K2) |
| a fan | (edge parameter, fan angle) | the fan normal's contact time | the walks' fans |
| an end pose | the face's own `(u, v)` | `M(a)` or `M(b)` applied | `geom::Rigid` |

`D`'s boundary is made of: the face's own boundary (where it meets a neighbour, so where a fan
takes over), `t = a` and `t = b` (where an end face takes over), and the **singular loci** (§3).
A sheet whose domain is cut by a singular locus is split there into **regular patches**, each an
immersion of its piece of `D`.

## 3. Singular loci, computed in the domain

These are zero sets of functions the contact chart already has, so they are curves in `D` found
by the same root machinery, not detected afterwards in space:

- **The branch locus**: where two roots of the contact equation meet. For a ring it is
  `A² + B² = C²` (`contact::RingRoots::Double`); for a generating chart, the double root the
  admission counts (`near_double_roots`). Across it a sheet turns from one root's branch onto
  the other's (#684 lesson 4).
- **The fold locus**: where `Σ` is singular, its area factor zero (E3's `area_factor`,
  read as `−F″/f_t`, #1119; a constant twist's S3). Beyond it the sheet folds back, and the part beyond is interior.
- **The cusp points**: where the fold locus is tangent to the kernel of `dΣ`, on the fold locus.
- **The degenerate sets** the walk already names: a ring in contact all round (X), a whole ruling
  (AF), a flat kept in its plane (O), an apex or pole. Each is a curve or patch of `D` the chart
  reports by its root kind (`RingRoots::All`, `RulingRoot::All`), and each becomes a patch
  boundary with a named junction, as in the walk (F3).

Splitting at these loci gives patches that are each locally embedded and regular. That is the
precondition for the arrangement: two regular patches meet in curves the kernel's surface–surface
intersection traces (`ssi`), and a patch meets itself only across a fold or a crossing far along
it (X5), both of which §4 handles uniformly.

## 4. The arrangement, classified by membership

1. **A bounding solid** `B`: a box holding the sweep, from the tool's box carried by the
   trajectory (the speed bound `Trajectory::inverse_point_speed_bound_over` gives the reach), a
   margin past it.
2. **Every candidate patch fitted** (`sheet::settle`, held to the tolerance, `Fitted`), end faces
   moved exactly, fan and cone patches fitted the same way.
3. **`B` split by all of them** (`boolean::split`, the batching `swept::sector::split_by` already
   does): the cells of the arrangement. Each cell is a connected closed shell.
4. **Each cell classified** at deep interior samples (`query::interior`) by **membership**:
   `x ∈ sweep(S, M)` exactly when `M(t)⁻¹ x ∈ S` for some `t ∈ [a, b]`. The kernel owns this
   test (`swept::member`, to be built): the tool's own B-rep point classification (as the Booleans
   classify a piece; a public reader of it is part of this step) of the point carried back,
   minimised over the roll by branch and bound with the trajectory's speed bound — the inner
   envelope's `Keep::inside`, turned round. The solver's `MaterialField` stays the reference the
   gates hold the result to; the kernel's test is how the kernel decides without the drawing.
5. **The kept cells united**: the closed swept solid, **X6**. A face of the arrangement lies on the
   sweep's boundary exactly where the cells on its two sides classify differently. Faces with
   material on both sides (a buried sheet, the far side of a fold, a trimmed branch) drop out by
   construction.

Classification is sampled, so a cell read at more than one deep sample must agree. A cell that
reads both ways was not separated by a sheet, and the build is refused there with the two points
as witness: the sector's `judge` rule, as it is today.

## 5. X1–X5 as cases of the pipeline

- **X1 (end poses)**: end faces enter the arrangement as patches, so plunge cuts and cuts that stop
  partway need nothing else. Cutting such a solid from a body is #699 C, the ordinary Boolean.
- **X2 (several contacts per tool point)**: each root branch of `Z_f` is its own patch (the branch
  locus separates them), so a point with two contacts contributes two patches, each classified.
- **X3 (undercut, concave corners and creases)**: the two faces' sheets at a concave edge cross.
  The arrangement splits them where they cross, and membership drops the parts that are inside.
  This includes a prism drafted outward both ways.
- **X4 (a flat end whose corners dig past it)**: the corners' fan or cone sheets and the cap's
  envelope intersect. The cap's buried part is classified interior.
- **X5 (a tube meeting itself)**: a patch split at its fold locus is regular, and its pieces are
  intersected pairwise like any two patches. A ball's tube that comes back on itself (B2's refusal
  today) becomes a case the arrangement resolves.

## 6. Tolerance and robustness

- Fitted patches stand within the fit tolerance of the exact sheets (`Tolerance`, 0.01 mm
  default). The split works to the kernel's own tolerance (`SPLIT_TOL`). A cell thinner than the
  fit tolerance cannot be told from the fit's error, so it is refused naming where. This is F4's
  ground: the thin bands `SHALLOW_FAN` dodges today are such cells.
- Deep samples are taken farther from a cell's boundary than the fit error (the `judge` margin).
- Tangential contacts between patches (E4's near-tangent pairs) are where `ssi` is
  ill-conditioned. They are detected in the domain where two patches' normals agree, and refused
  until the arrangement handles a tangency as one edge.

## 7. The kernel's operation and its refusals

```
swept::sweep(tool: &Brep, path: &Trajectory, roll: [f64; 2], tolerance: Tolerance, say: &Say)
    -> Result<Brep, Refused>
```

It runs in stages, each with typed refusals carrying a witness:
1. **Read**: the tool's faces, edges and vertices (F1).
2. **Contacts**: each face's chart, chosen from the trajectory's structure.
3. **Patches**: the domains, singular loci and fits.
4. **Arrangement**: the split.
5. **Membership**: the classification.
6. **Assembly**: the union and `Brep::check`.

The solver reads the drawing, lowers it to these and says the refusals. The blank-scoped sheet of
today's classes (#699) is this operation with `B` the blank's box and only the patches that reach
it. It stays as the fast path where #699 D says so.

## 8. The order to build it in, each step gated

1. **`swept::member`**, the kernel's membership test, held to `MaterialField` at sampled points of
   every example sweep (agreement, zero disagreement away from the boundary). *Built*: the tool's
   mesh read by its generalised winding number and nearest triangle, the roll by branch and bound
   (`tests/swept_member.rs`, `a_swept_solids_membership_is_the_material_fields`).
2. **The patch type** `Patch { domain, map, loci }`, wrapping the sheets the kernel builds today:
   the constant twist's characteristic sheet, the traced sheet and the extruded sheet. No
   behaviour change; each class's sheet becomes one patch.
3. **End faces** with entry and exit trimming (X1).
4. **X6 for a constant twist**: a box slid (a known prism), turned (a known solid of revolution)
   and screwed. Each is held to its closed form's volume and to `member`. *Built for a slide*
   (`swept::closed::slid`): a polyhedral tool's candidate planes, extended to the whole plane so
   the kernel's split takes them, cut a box half-space by half-space (`build::kept`); each cell
   kept by membership; a box slid aslant is its zonotope to 1e-9, an L-shaped prism's sweep its
   blocks' united, its concave edges resolved by the arrangement as X3 says
   (`tests/swept_closed.rs`). *Built for a turn* where the tool's edges run along the axis or
   square to it: its candidates are planes and coaxial cylinders (a cell split by a solid cylinder,
   in common and cut away). Two rules the turn taught, now the pipeline's: only candidates that
   carry some of the boundary are kept (membership differing on their two sides, sampled), since a
   superset candidate touching another along a line leaves cells that topology cannot hold; and a
   face along the axis touches its own contact cylinder at each end pose, so the plane through the
   axis and that line is added as a separator, parting the two sides of the touch into two cells.
   A bar turned a quarter turn beside the axis is its polar integral to 2e-15. Edges leaning to the
   axis (hyperboloids), screws, curved tools and K2 are the steps after (a curved tool under a
   slide is built, below).

   *Tried and set aside, for the next step:* a block leaning to the axis. Two findings. A face's
   contact line under a turn always meets the axis (it lies in the plane through the axis and the
   face's normal), so a leaning face turns into a double cone, and only a skew edge into a
   hyperboloid. A hyperboloid's solid is exact as a rational quadratic meridian turned, and a cone's
   two nappes as triangles turned. But a face at an end pose touches its own contact cone along a
   line, and the kernel's Booleans refuse a plane and a cone meeting at that angle ("nearly
   touching: their meeting is ill-conditioned there, not built yet"). The cells' unions near such
   touches come out not closed or not a manifold, even on a rounding-level change in how a
   separator is written. **So the arrangement past planes and cylinders waits on the Booleans
   meeting tangent and near-tangent surfaces robustly**: F4's kernel side, #699 E. It is that
   work, not more candidates, that the leaning tool, the screw and the curved tool all need next.
   *Begun*: a plane tangent to a cone along a generator is met in closed form, the tangent line
   (`ssi::intersect`; `brep::surfaces_meet_in_curves_on_both`), where it was traced and refused.
   With it a leaning block's whole turn builds past the refusal. Three rules then made its
   arrangement split and classify: candidates are read where they can carry boundary, at their
   source's points carried over the roll (a box-wide grid missed a narrow band near the tool's top
   and bottom), inside the source and the roll (a site at a source's own edge reads its neighbour's
   boundary); each surface of revolution is built over the heights its source spans, which the turn
   keeps (extended through a touch, a cylinder and a hyperboloid leave cusp-shaped cells between
   them); and the plane square to the axis at a hyperboloid's throat parts it from the cylinder of
   its throat's radius. What is left is the cells' union: a vertex lands off its curve where a
   hyperboloid's traced meeting with a leaning plane ends — the Booleans' robustness.
   *Built for a whole turn of a convex tool, by another road*: no arrangement at all. Turned
   whole, a tool sweeps the solid of revolution of the radii its slices hold; a convex tool's slice
   is convex, so those radii are one span `[ρ_min(z), ρ_max(z)]`. The farthest is reached at a
   slice's corner (an edge's meridian, a hyperbola), the nearest on the axis, on a side (a face's
   contact line, a line) or at a corner; which one reaches is fixed between the heights where two
   reach as far (their `ρ²`, quadratics in `z`, equal or touching — a corner passing the foot of a
   side's perpendicular is a touch) or the axis crosses a face. The profile is cut there, each
   stretch read at its middle, and turned once (`build::revolve`): exact, and with no Boolean, so
   none of the touches above arise. A leaning block, and a block straddling the axis tipped two
   ways, are each the integral of their slices' spans (`tests/swept_closed.rs`).
   *Built for a whole turn of any tool, by its shadow* (#880 Q1, `swept::shadow`): the convex road
   above generalised. The candidates are the tool's contacts, edges and kept faces laid exactly in
   the half-plane `(ρ, z)` (lines, hyperbolas, circles, turned contacts and rims), arranged there —
   split where they cross and where one's end stands on another — each piece kept where membership
   differs a hair to each side, the kept pieces linked into loops and each region revolved: a 2D
   arrangement in place of the 3D one, so no surface is met in space, and every whole turn the
   arrangement built builds so. A V wheel leaning across the turn, which the 3D arrangement refused,
   is its shadow's solid of revolution to 1e-7 of a volume worked apart.
   *Built for a part turn of a leaning tool*, by the arrangement, once three of its touches were
   met. A face at an end pose holds the edge whose hyperboloid is a candidate, so it meets that
   hyperboloid in two rulings; traced, the meeting would not close. A plane meets a quadric of
   revolution in a conic, now in closed form (`ssi`), held to the meridian's heights. A cell lying
   inside a hyperboloid and touching it along its own edge leaves the Boolean a piece of the
   hyperboloid with no inside; such a piece bounds nothing and is dropped. And a cusp cell between
   two surfaces of revolution touching along a circle, united before its neighbour, makes a union
   that is no manifold for a moment; it waits a pass. One rule tried and set aside: extending each
   surface of revolution a little past its source's heights, so its disks stand clear of the
   vertices' heights, leaves a thin cusp around each vertex's circle that is no member, a few
   parts in a million of the volume, which only an independent volume (the slices' arcs carried
   and united, to 1e-8) found. X1–X5 then come as §5 says, cases and not rows: a bar turned
   through all but its width meets itself and is trimmed (X5, X1), an L-shaped prism's concave
   edge is trimmed under a turn as under a slide (X3), each held to its slices' arcs carried and
   united.

   *Tried and set aside, for the screw*: a bar beside the axis under a screw. Its edges along the
   axis and its side faces' contact lines still turn into cylinders, but its level edges screw into
   helicoidal sheets, which close into no solid as a line turned does. A level triangle on the line
   screwed is a valid tube (a level plane crosses a screw's velocity everywhere, by its advance, and
   a helix crosses each level once), and the kernel builds it exactly (`ruled`'s `Blend`s). But a
   small tube is a thin twisted layer, and inside or outside it is not the sheet's two sides: a cell
   reaches round its ends and is classified whole. A triangle and a roll reaching far past the box
   make the tube's boundary within the box the sheet alone, but a sheet of several turns meets
   each plane of the arrangement in a dozen pieces, and the Booleans lost one. Met in closed form
   along the way: two coaxial screwed lines' sheets meet along helices (`Curve::Iso`), a screwed
   line's sheet and a coaxial cylinder likewise, a level line's sheet and a level plane in one
   ruling, and any plane explicitly (`u(v)` along each ruling). And an independent volume: in
   helical coordinates `(ρ, ψ, ζ = z − kψ)` the screw is a shift in `ψ`, the volume element
   `ρ dρ dψ dζ`, so the sweep's volume is each helix's intervals of the tool, lengthened by the turn
   and united, integrated over `ρ` and one period of `ζ` (for that bar, `1 + Θ (3 + k)`). So the
   screw's next step is a closed piece of sheet the arrangement can cut by, as the turn's
   solids of revolution are. A box tight along the axis (a square prism as tall as the sweep) lets
   the far-reaching tube leave it within a turn, so each plane meets each sheet once; the cut then
   failed where a fitted plane–sheet meeting crosses an edge of a cell on the box's face. What the
   screw waits on is the Booleans meeting a fitted curve at a cell's edge exactly (F4).
   *The one arrangement (#735)*: `closed` is `boolean::arrangement_within` — the box split by every
   candidate at once, touches laid as edges — and `Complex::select` taking the members' boundary:
   no separators, no cut order, no per-cell Booleans, no deferred unions. The leaning block's part
   turn builds so, its slices' volume to 1e-6 and agreeing with membership, once A3 held its
   touches: crossings read to a shallow meeting's own reach; a triple point where two of its three
   surfaces touch placed by the third's root along their curve (where all three touch, at the
   vertex already there); an edge touching a surface its own face touches, at their touch curve;
   two rulings of one meeting cut where they cross; and the faces round an edge ordered away from
   a touch. It is slower than the separators' road (about 85 s against 26), all 17 candidate solids
   met pairwise in one arrangement. *And at a tolerance of 1e-7*, once a face holding a
   hyperboloid's ruling was met in its two rulings at any tolerance: the closed form had read the
   plane's constant at the hyperbola's centre (rounding, some 1e-14) as a hyperbola whose semi-axis
   (its square root, some 1e-7) parted it from the lines at any tolerance finer, so the meeting came
   out as branches running along the rulings the other candidates hold, never recognised as them.
   The hyperboloid itself was never off: every edge lies on its own to 1e-15.
   *Built for the screw* (#735's gate): a bar beside the axis under a screw, on the one arrangement,
   its volume `1 + Θ (3 + k)` to 1e-9 at 1e-6 and at 1e-7 and agreeing with membership. What it
   took, against the attempt set aside above. Each level edge's sheet is entered as an **open
   sheet**, not a tube: a level triangle's face on the line screwed past a box square to the axis
   and as tall as the sweep, its rims and ends outside it, so no cell reaches round it and no inside
   is asked of it. Every meeting a sheet has with what the screw keeps is in closed form: a coaxial
   cylinder in helices (the sheet touching the cylinder of its foot's radius along the foot's
   helix), another sheet of the screw in a helix, a level plane in a ruling, any other plane in its
   cut `S(−α/β, v)`, a new curve kind. The configuration that defeated the traced meetings is a
   triple touch: the bar's inner face at the end pose holds a ruling of its inner level edge's
   sheet and is tangent to the sheet at the edge's foot, where the cylinder of the foot's radius
   touches both. Traced, the plane's meeting with the sheet drifted some 8e-4 near the touch and
   the foot's helix was cut at two vertices; with the cut read about the held ruling by
   differences, all three curves pass through one vertex exactly. Then speed: crossings of two
   curves on one sheet are roots of their rules' difference in `v`, the two planes' cuts of two
   sheets on one plane cross on the sheets' helix, and a sheet's foot starts from the ruling level
   with the point (no grid search): the build went from minutes to some 20 s a tolerance.
   *Cut from a blank, the same way* (#699 C on #735's arrangement, `swept::closed::cut_from`): the
   blank is the domain the candidates split, and its cells are kept where they are no member — the
   classifier inverted, nothing else changed. The candidates that bound nothing are healed out of
   the result's faces (`boolean::selection`), so a groove slid into a block leaves the block's faces
   whole. Whether this or the blank-scoped sheet is the road for a given sweep is #699 D's question.
   *Dispatched from `admit_body`* (#721 F2c5, the closed class, rows C1–C3 in
   docs/generating-sweeps.md): a sweep the other classes refuse whose tool and motion `closed::reads`
   takes — every face a plane and every edge a line, one slide, turn or screw, under a screw nothing
   leaning — is admitted by that structure alone and cut from its blank on one arrangement, the
   tool and its screw placed where each placement stands. So the X1 cases (a bar plunged aslant partway into a
   plate, turned partway into a ring sector, screwed partway up a rod: `solid_sweeps/plunge.sv`,
   `stopped_turn.sv`, `stopped_screw.sv`) and the vertex and ruling refusals (a bar pushed aslant
   wholly through, a leaning bar turned wholly within a ring) are built, each to 1e-9 of a volume
   made apart and its STL agreeing with the field. Cut from a ring whose walls are surfaces of
   revolution, a leaning bar's hyperboloids met each other and the walls in traced curves of
   thousands of points, and crossing them took 300 s; two spline meridians about one axis now
   cross in closed form (`ssi::spline_spline`), and the cut takes 12 s.
   *Built for a curved tool under a slide* (`closed`'s slide, admitted as C1 allows): a tool whose
   faces are planes, cylinders, cones and balls and whose edges are lines and circles. Under a slide every
   candidate is a quadric the kernel meets in closed form, so nothing new is traced: a round face at
   each end pose is its own surface (the tool's cylinder or frustum over the stretch the face spans);
   its rulings whose normal is square to the slide (two on a cylinder across the slide; on a cone the
   roots of the ring equation `A cos u + B sin u = C`, the one `contact` writes) sweep the planes
   tangent along them, and a cylinder along the slide sweeps itself; a ball's great circle square
   to the slide sweeps the cylinder of its radius along its centre's path; a circle edge's fan
   (where its faces meet at an angle: a smooth one fans one normal, the faces' own) sweeps an
   oblique cylinder, entered as its disc's right cylinder sheared along the slide (`Brep::mapped`), so
   a plane, a coaxial cylinder or another such shear meets it in the preimage's closed forms. A drum
   slid aslant, a frustum slid aslant, a capsule slid aslant and a drum slid along its axis are each
   `V + |D| A` to 1e-9,
   `A` the shadow along the slide in closed form (for the frustum, two ellipses' hull, a stretch of two
   circles'), and agree with membership; cut from a blank, `punch.sv`'s drum pushed aslant wholly
   through its plate and partway in (`stopped_punch.sv`) are each their sections' swept hexagons
   clipped to the plate, to 1e-9. Where the drum stops in the plate, the plate keeps its end pose's
   cylinder, which its side's tangent planes touch along lines and its rims' oblique cylinders at the
   rims' silhouette points, the arrangement's touches as the turn's were. A candidate whose solid
   stands clear of the domain's box is left out of the arrangement: an end pose clear of the blank
   is never met. A torus slid along its axis or square to it has whole circles of contact (its
   equators; or its top and bottom rings and its meridians square to the slide), swept into
   cylinders and level planes, each meridian's cylinder touching the torus round it at the end poses
   (`ssi`'s `tube_along_torus`): a bull-nose mill slid to a stop inside a block builds to 1e-9. A
   torus slid at a lean to its axis touches along a curve no plane holds. The constant-twist class's
   curved refusals under a slide that this covers are its
   cases now: a hollow mill's ring bottom (G6), an engraving bit's apex (G5) and a drill beside a
   post. A torus's face (its contact under a slide a curve no plane holds, its sweep no quadric) and
   any curved face under a turn or a screw are the steps after.
   *Built for a curved tool under a turn* where its round faces stand about axes along the turn's,
   or are balls: a cylinder's or a cone's normal passes through the turn's axis along its two
   generators in the plane through both axes, so they turn into a cylinder or a cone about it; a
   ball's along its great circle in the plane through the axis and its centre, which turns into a
   torus; a circle square to the axis turns within its own plane. Each touches the tool at its end
   poses along a whole line or circle: parallel cylinders and cones whose sections' circles touch
   at every height meet along that line, and a ball centred on a torus's middle circle with its
   tube's radius touches it round that meridian (`ssi`, in closed form). Where those touches meet a
   plane square to the axis, two of its arcs leave one point tangent, and a face's pieces were
   ordered by their ways a ten-thousandth along each half's own length, where an arc of five times
   another's radius and length reads alike; ways tied within a thousandth of a radian are now read
   again at one length along each, by their curvature (`boolean`'s `pieces_of_face`). A drum, a
   frustum and a ball turned 100° are each their sections' Pappus volume to 1e-9; the drum turned
   whole bores its annulus, and turned to a stop partway into a ring sector the covered angles of
   each circle, each to 1e-9. A cylinder or a cone about an axis leaning to the turn's (its contact
   a curve on it, turned into a surface of revolution with no closed-form meridian) and a ball
   reaching across the axis (a spindle torus) are the steps after.
   *Tried and set aside, for a leaning edge under a screw* (#721 F2c5): three ways to enter the
   ruled helicoid a line leaning to the axis screws into, none of which the arrangement holds yet.
   (1) **A sheet across the box**, as a level edge's is: a leaning line's two points either side of
   its foot stand at one radius and climb apart, so one helix holds both wherever their heights
   differ by the pitch times the angle between them, a whole number of turns over — the whole sheet
   meets itself, and for a steep edge (0.35 rad off the axis, two a turn) within the box's reach,
   about a lead out along the line. (2) **A patch** over the line's own stretch and the sweep's
   roll, a little past each (where no point of it can come round onto another's helix: their
   heights differ by more than the roll climbs), its rim just past the candidates that seal it:
   where a rim stands inside another candidate's face, their meeting stops partway across that
   face, a slit no face's pieces close round (`boolean`'s "pieces do not close"), and the level bar
   built so failed where its sheets across the box had built. (3) **The triangle on the segment
   screwed whole**, a closed solid, so every meeting ends on an edge: its sheet's face then holds
   pairs of helices a few hundredths of its run apart (its own and its neighbours' vertices'), and
   its pieces would not close either. Met along the way, and set aside with them: two sheets of one
   screw meet in the helices of the points of the one's line lying on the other's sheet, found as
   roots of `exp(i Δz/k) e^{−iΔψ} − 1` (the angles' wrap no jump); a leaning face's contact line
   under a screw is moved off the plane through the axis by `n·v(c)`; and an independent volume for
   a tool less tall than a lead, its own and `θ ∫ ρ L(ρ) dρ`, `L` the range of `z − k ψ` over its
   slice by each cylinder (within 2e-5 of the bar's closed form) — a membership Monte Carlo of the
   leaning block (7.73 ± 0.07) agreed with it to two standard deviations, and the patches' build
   (6.08) with neither. So the leaning screw waits on the arrangement holding a face with a slit,
   or a sheet bounded inside the domain (F5's A1, non-manifold topology), and was refused
   (`Unbuilt::Leaning`, since removed).
   *Built (#777 M5)*: way (2) is the road. Under a screw a leaning edge, and a leaning face's
   contact line (its points where `n · v(x) = 0`, a line of its plane), each screw into a patch of
   the ruled helicoid over the segment and the roll a twentieth past each (`closed::Cutter::Patch`,
   `closed::patch`), its rim inside the domain; `reads` no longer refuses them. The arrangement
   holds the patches — no piece fails to close — its cells classified across the cores and the
   sheet search pruned by Krawczyk's preconditioned exclusion. Two sheets of one screw (a patch and
   its neighbour's sheet, two patches) meet in helices, the rails of the points of the one's line
   the screw carries onto the other's sheet: three equations in the line's parameter, the other
   line's and the turn, isolated with a bound (`ssi::screwed_lines_meeting`, M1's `isolate::solve`),
   each meeting exact (`Curve::Iso`). Traced and fitted instead, the corner's helix left the start
   pose's corner a few degrees off, among curves leaving it nearly tangent (the start plane's cut,
   the level edge's ruling, the cylinder of radius 3's helix 0.0075 away); the face walk ordered
   them wrongly, a sheet's piece walked the helix both ways, and the judge refused the build at a
   point it held outside the sweep. The gate,
   `swept_closed::a_block_leaning_to_a_screws_axis_closes_into_its_helical_sweep` (slow tier, about
   two minutes), holds the build to 1e-6 of a volume found apart from it: in helical coordinates
   the sweep's slice by each cylinder is the block's stretched along `ψ`, its area read along lines
   of constant `ψ` — the union, over the window `[ψ − Θ, ψ]`, of where each vertical line meets the
   block, clipped exactly. The earlier `Θ ∫ ρ L(ρ) dρ` held only where every helix meets the tool
   once; this block's slice by a cylinder near its far face falls in two runs (a circle crossing a
   rectangle's corners), so a helix meets it twice and that form overstates the sweep by 0.8%.
   *Built for a path of pieces* (K1): a sweep distributes over its path's pieces, so the arrangement
   takes every piece's candidates at once and membership reads the pieces one by one. A piece after
   another does not start at the identity: it takes the tool up where the one before left it, a
   constant twist after a placement, `twist(t) · at` (`Trajectory::Placed`; its speed bound its
   twist's), read on the tool placed so. A cube slid then turned about the edge it stops beside is
   its pieces' sweeps united, `5 + π/2`, to 1e-9. Screws among the pieces wait on the screw's box,
   which is a lone screw's.
5. **Fans and cones** (G1) as patches. X3 and X4 follow, held by field agreement and an
   independent volume. *Designed (#780 L2).* §1's fan and cone, read where their contact lands:
   - **A fan's sheet lies on the surface its edge sweeps.** At a point `e(w)` of a sharp edge, tangent
     `T`, the fan is the arc of unit normals from one face's `n₁` to the other's `n₂`, all square to
     `T`. The normals square to both `T` and the velocity `v` are `±T × v`, so `(w, θ, t)` is in the
     contact set exactly where one of them is in the arc, and then `θ` is fixed by `(w, t)`: the
     contact set is the set of `(w, t)` where `n₁ · v` and `n₂ · v` differ in sign (the slide's
     silhouette-edge rule, read under any motion), and its image is the edge's own points carried.
     So the fan's patch is a patch of the edge's sweep `∪ₜ M(t) e`, over the domain `(w, t)` that
     rule bounds. Its rim inside the domain is where `n₁ · v = 0` or `n₂ · v = 0`: where a face's own
     contact reaches the edge, and there the fan's sheet and that face's envelope sheet share their
     normal — they are **tangent along the curve that point sweeps**.
     The arrangement must hold that touch as one edge, as it holds a face at an end pose touching its
     own contact's surface (C3's `own_contact`). Under a constant twist the domain is fixed on the
     tool (each point's velocity is), so the patch is the edge's sweep over arcs of the edge, and
     the candidate is entered whole or a little past those arcs, as M5's patches are, with
     membership dropping what bounds nothing: a line's sweep (a plane under a slide; a cylinder, a
     cone or a hyperboloid under a turn; a helicoid's sheet or patch under a screw, all built), and
     a circle's (an oblique cylinder under a slide, a plane under a turn where it is level, a screwed
     disc's side under a screw where it is level, all built; **a ring under a turn where it leans**,
     built here).
   - **A vertex's cone sweeps no sheet.** Its contact set `{(n, t) : n in the cone, n · v(p, t) = 0}`
     is two-dimensional in the normals, but every point of it maps to `M(t) p`: its image is the
     vertex's path, one curve. That curve is where the sweeps of the vertex's edges (and of its faces'
     contacts) meet, and the arrangement already lays it there, each of those candidates reaching a
     little past the vertex. So nothing is entered for a vertex, and §1's "cone sheet" is a sheet in
     the normals, not in space.
   - **X3, a concave edge.** Its faces' material wraps round it more than half a turn, so its fan is
     empty: it carries no boundary, and `reads` enters nothing for it (a stem entering a ball, C3).
     What bounds the sweep near it is its two faces' sheets, which cross; the arrangement splits them
     where they cross and membership drops the buried parts (an L-shaped prism under a slide and a
     turn, built at step 4).
   - **X4, a flat end whose corners dig past it.** A flat end's own contact (a line of its plane)
     misses the face, or reaches only part of it, and its rim's fan carries the boundary beyond.
     *Built under a turn* (`tests/swept_turned.rs`): a sharp circle leaning to the turn's axis
     sweeps a ring. Measured from a point `p` of the axis, `ρ² + z² = |x − p|²` and `z` are affine in
     the circle's own coordinates `q` about its centre `c` (`|q| = r`): `(|x − p|², z) = m + L q`
     on it, `L = [[2 (c − p)·e₁, 2 (c − p)·e₂], [e₁_z, e₂_z]]`, so in `(ρ² + z², z)` its meridian is
     the ellipse `m + L (circle)`, and in `(ρ, z)` a simple closed curve wherever `L` is invertible
     (the circle's normal off the plane through the axis and its centre, where its two halves would
     turn into one surface) and the circle stands clear of the axis (`turned::Rim`, C3's `Turned`
     with a circle for its source, its jets through `sin_cos` in floats and intervals). A flat-ended
     drum leaning 25° and turned whole closes into its solid of revolution, to 1e-9 of its slices'
     radial spans read in closed form (it agrees to about 3e-12). **Turned part of a turn it is
     built too**, once every meeting at its end poses was given in closed form. At each end pose the
     end's plane and the side both hold the circle the ring holds. On the end's plane, at `c + q`,
     `(|x − p|², z) = m + L q + (D, 0)`, `D = |q|² − r²` the power of the circle, so the ring is where
     `|q + D k|² = r²`, `k = L⁻¹ (1, 0)`: `D (1 + 2 q·k + D |k|²) = 0`, the circle and
     `|q + k/|k|²|² = r²` — **a second circle of the same radius** (`ssi`'s `plane_holding_rim`). On
     the side's cylinder at the pose, at `c + h a + r (cos φ e₁ + sin φ e₂)`, `(|x − p|², z) = m +
     r L (cos φ, sin φ) + (δ(h), h a_z)`, `δ` quadratic in `h`; with `u(h) = h v(h)`, `v = M₀ + h k`,
     the ring is where `|r (cos φ, sin φ) + u|² = r²`: the circle (`h = 0`), and `cos(φ − arg v(h))
     = −σ(h)`, `σ = h |v| / 2r` — **one closed loop**, read round an angle `τ` with `σ(h) = −cos τ`
     and `ρ = cos τ v̂ + sin τ v̂⊥` wherever `σ` climbs from −1 to 1 (its rate's sign that of the
     quadratic `2|M₀|² + 6h M₀·k + 4h²|k|²`, held above nought over the stretch), crossing the circle
     at `τ = π/2, 3π/2` where the side touches the ring, where the side's contact reaches the rim
     (`turned::Crossing`, `ssi`'s `side_holding_rim`). And at the point the side's contact reaches the
     rim three surfaces meet — the end's plane, the side's contact turned (tangent there to the ring)
     and the ring — so the plane's cut of the contact's surface is given exactly too: at the
     meridian's height `z(v)` the plane meets the circle of radius `ρ(v)` where `cos(ψ − ψₙ) = C(v) =
     (d − n_z z) / (|n_h| ρ)`, read round `τ` with `C(v) = −cos τ` wherever `C` runs one way over the
     span (`turned::Section`). Two readings the part turn needed beside them: a circle and a turned
     curve in its plane cross where the curve meets the circle's cylinder, so their tangency is one
     vertex (`query::curve_curve`); and a closed loop and a closed meridian are periodic, one rule
     for both (`Turned::period`: a whole period of its source's angle, read round it in Newton) — an
     edge from a loop's
     start round to its end had been dropped as no edge, and a trace across a ring's meridian's start
     stalled where its slant was held to the span. The side's surface at an end pose reaches past
     each rim beyond its loop, so its ends stand clear of where the side and the ring all but touch.
     A rim beside a cone or a ball is refused by name part of a turn, that face's meeting with the
     ring the next closed form to give.
     The flat-ended drum turned 100° is its own volume and `Θ/2π` of its whole turn's, to 1e-9; drawn
     (`solid_sweeps/leaning_mill.sv`), swung inside a ring, its STL agrees with the field.
   - **An arc of a circle**, under a turn: its points sweep part of its circle's ring, so the whole
     ring is its candidate, read at the arc's own points; membership keeps what bounds the sweep, and
     two arcs of one circle (a rim a Boolean split) enter one ring. A half drum (a drum cut along its
     axis) turned whole closes into its solid of revolution, to its slices' spans worked in closed form
     — an ellipse cut by half-planes, its extremes at its arcs' critical points, its corners, its
     lines' crossings and feet, the integrand cut wherever the kind of point holding an end changes.
     Turned part of a turn it is refused by name (`Unsettled`): at an end pose, where its arcs end at
     its cut's edges, the end's plane, the cut's, a ring and the cut's lines' surfaces all pass, and
     a cell there is thinner than the mesh's sag can settle — the vertex's path, which the cone above
     says enters nothing, laid where five candidates meet.
   - **A leaning circle under a screw** is refused by name (`Curved`, at the circle): its sweep is a
     screwed circle's sheet, its disc screwed (the pipe's candidate, for any lean, where `v · n` keeps
     one sign over the disc: `|v(c) · n| > r |ω| |n × axis|`, `v · n` being affine). Tried on a ball
     with a flat, two meetings were traced and did not close, and want closed forms first: the ball
     at an end pose holds the circle and meets the sheet in it and a curve read over the roll — at
     each turn `s`, `A(s) cos w + B(s) sin w = C(s)` round the circle; and the ball's pipe meets the
     sheet in helices, the points of one circle the screw carries onto the other, isolated in
     `(θ₁, θ₂, t)` as two screwed lines' are (`screwed_lines_meeting`).
   - Left after it: a free-form edge; and under K2, where each instant's velocity moves on the tool,
     the fan's domain `(w, t)` bounded by the two signs' zero sets, L3's chart read at the edge.
6. **Fold and branch loci** in the domain, then X2 and X5. *Designed (#780 L1).* A patch's contact
   is the zero set of `g = n · v` over its domain: the face's own `(θ, h)` (a ring's angle and its
   height) under a constant twist, which fixes the contact on the tool, or `(θ, h, t)` at each
   instant under K2. Both loci are zero sets of what that chart already computes, so they are
   found in the domain, by the same root machinery, and never detected afterwards in space:
   - **The branch locus**, `g = 0 = ∂g/∂θ` (on a ring `A² + B² = C²`, its two roots one) is a fold
     of the *chart* over its base, not of the sheet: the `+` and `−` roots are one curve through it,
     which the height chart reads with a square root's infinite slope. So the patch is read there
     in the chart transverse to it — `θ` the parameter, the height solved from `g = 0` — and is not
     cut. Wherever `g` is affine in the height (a cylinder's or a cone's rings under any twist,
     `g = α(θ) + h β(θ)` with `α, β` sinusoids in `θ`; a torus's latitudes under a slide, where
     `tan v` is the ratio) that chart is a closed form, `h(θ) = −α/β`, smooth through the locus and
     singular only where `β = 0` (a ruling in contact all along, AF). Written rationally,
     `ρ̂ = ((1 − s²) x + 2s y)/(1 + s²)` with `s = tan(θ/2)` about the branch's middle, its jets stay
     in `turned`'s `Num` (floats and outward intervals), so a meridian read across the locus keeps
     C3's exact reading. Where no such chart closes, the two roots' patches are cut at the locus
     and share it as their rim.
   - **The fold locus**, where `Σ` is singular: the kernel of `dΣ` (the tool's body velocity `w`
     against the roll) tangent to the contact, `g = 0 = ∂g/∂t − ∇g · w`. Under a constant twist
     `∂g/∂t = 0`, so it is where the contact curve runs along the motion's flow — a helix's tangent
     under a screw (a ball reaching its centre's helix's radius of curvature, `(ρ² + κ²)/ρ`), the
     circle about the axis under a turn (a cusp of the meridian), the slide's direction under a
     slide (a cusp of the apparent contour). Beyond it the sheet doubles back. The patch is cut
     there, each side a regular immersion, both entered, and membership drops the side that is
     buried; a cusp-thin cell between them is `Unsettled`, never kept by guess.
   - **A sheet meeting itself far along it** (X5's other half) is read in the motion's orbit
     space, where the patch is its source curve's orbits. Under a screw, in helical coordinates
     `(ρ, ψ, ζ = z − κψ)`, the screw is a shift in `ψ` and an orbit is `(ρ, ζ mod 2πκ)`: the sheet
     a curve `c(θ)` screws into meets itself exactly where `c` holds two points at one `ρ` whose
     `ζ` differ by a whole number of turns' rise, `t = ψ₁ − ψ₂ − 2πm` of the roll apart — each such
     pair a helix, isolated as the roots of `c(θ₁) = S(t) c(θ₂)` with a bound (#777 M1). So the
     patch's roll is cut into stretches each shorter than the least such return (`2π − 2w`, `w`
     the curve's reach round the axis), each embedded, and the stretches are met pairwise like any
     two candidates: along those helices, and round the curve where two abut. Where the stretches
     are joined is the build's choice, not the sweep's, and is placed so that no two joints, nor a
     joint and an end, stand a return's turn `t` apart (their curves would cross one return's
     helix at one point, a cell too thin to settle); where no spacing does, refused. Under a turn every candidate is a whole surface
     of revolution, so a return is its meridian crossing itself; under a slide nothing returns.
   - **X2, several contacts per tool point.** A constant twist keeps each tool point in contact for
     the whole roll or never, so a point has several contacts only in an instant's chart (K2),
     where the branch locus is a curve in `(t, h)` (`swept::instant::branch_locus`) and the two
     roots' patches over `(t, h, ±)` are read across it, or cut at it, as above: L3's patches. Under
     a constant twist what X2 leaves is a ring's two roots meeting on the face. C3's cones do not
     reach it: in a scan over leans, half-angles and offsets, every cone that level planes can
     bound (`β + |α| < 90°`, every generator climbing) kept its branch locus off the face, its
     contact turning back only where a generator lies near level. The case is a torus slid at a lean
     to its axis (refused `Curved` today): its latitudes' roots meet at its silhouette's top and
     bottom, and in the angle chart its contact is two smooth closed curves, `tan v(u) = −(D_x cos u +
     D_y sin u)/D_z` and that turned by `π`, each swept along the slide into a cylinder over its
     apparent contour — a curve kind of its own, exact as C3's meridian is, whose own fold (the
     inner contour's cusps where the contact runs along the slide) is the fold locus above. Moved to
     its own issue with this design.

   *X2 under a constant twist built* (#805, `tests/swept_slid.rs`): a whole ring slid at a lean, its
   two contacts read in the angle chart (`slid::Slid`, rational in `tan(u/2)` but for one root, its
   jets in floats and outward intervals), each swept into the cylinder over its apparent contour,
   which the ring at each end pose touches along its contact in closed form. The fold comes first at
   `tan² β = (R − r)/r`, where the slide runs along an asymptotic direction of the tube's saddle at
   `u = ±π/2`; short of it the contour is regular and every line along the slide through a contact
   point meets the ring there alone — so no line along the slide meets the ring twice, and the sweep
   is `V + |D| A` exactly, `A` the annulus between the contours. A line meeting the ring twice (and a
   cylinder crossing the ring beside its touch) comes only past the fold, which is refused by name
   (`Unbuilt::Folded`) until the patch is cut there. A ring slid 6 and 2 at 35° and aslant at 20° are
   each `V + |D| A` to 1e-9; pushed into a block, it removes the centre's depth times `A` and half the
   ring (`solid_sweeps/leaning_ring.sv`, its STL agreeing with the field).

   *Touches given by construction, the first gate a bull-nose slid at a lean* (#810, #780 R5): a
   torus face with rims (a bull-nose's round) has its contact meet the neighbour's at a smooth seam,
   where the sheet over its contour and the plane the neighbour's ruling sweeps touch along the path
   of the point where the contact crosses the seam. The sweep knows that line before anything is
   met, and hands it to the arrangement as a given edge (`topo::Given`), as it now hands every
   touch it knows by construction — the torus at each end pose against its contact's sheet (#805),
   a leaning round face against its contact turned (C3), a face holding a sharp circle against its
   ring (L2) — each of which `ssi` had recognised pair by pair, and can now be bypassed while the
   gates still hold. Three things it took besides. The contour's sheet is cut at the seams exactly
   and run along the slide past the domain, its rims within the domain lying on the given lines: run
   a little past the seams, as a patch's are, it left a strip inside the sweep whose meetings with
   the side at the end poses stopped partway across it, a slit the judge caught at most leans. A
   candidate's seam is turned away from the touches (`seam_away`): a slide across the tool's own
   seam meridian laid each touch along a candidate's seam. And membership reads the roll best
   first: a point on the tool's top at the middle pose had spent its reads halving the stretch
   before it. A bull-nose slid at three leans and a drum rounded at both corners are `V + |D| A` to
   1e-9, and pushed at a lean into a block until wholly in it, `solid_sweeps/leaning_bullnose.sv`,
   the block less `V − ∫ z n_z dS` over the mill's faces turned up, to 1e-9; a round meeting a
   neighbour in a sharp rim at a lean is refused by name until its fan is entered.

   *A ring under any rigid motion, built* (`swept::rings`,
   `tests/swept_rings.rs`): the tumbling torus (`swept_tumble.sv`) and every tool of revolution whose
   meridian is a loop clear of its axis. Such a tool has no pole, so its contact is read meridian by
   meridian in closed form — on an arc `n · v = A cos ψ + B sin ψ`, two roots half a turn apart,
   since the arc's radius is its normal; on a segment one, affine; a convex corner's fan between
   them — each instant's contact a set of closed curves, graphs over the angle about the axis. The
   fold is read on the tool before anything is fitted, as `s''`, how the tool's distance from the
   point it touches bends over the roll there: `κ_m (v · t_m)² + κ_p (v · e_θ)² + n · (ω × v) − n · v̇`.
   Where it is negative the tool holds the point at the instants beside, and the sheet there is
   buried; where it changes sign, the fold. Under the tumble the contact is two curves at every
   instant, the outer touching all round, the inner folding four times, and each contact is held or
   not beside its instant as its `s''` says. Three lessons of the build. A sheet cut open at its folds
   leaves rims inside the sweep that cross the torus where it starts in curves ending inside its
   face, which no arrangement parts space by: each curve is entered whole, a closed tube, its buried
   pieces too, and across each fold a bridge dipped into the tool (inside the sweep, and regular
   where the cuspidal sheet is not). And a search for the tube's meeting with the tool at an end
   pose starts beside the touch along the rim: it is read instead in the tube's own domain, the
   zero set of the tool's signed distance with the touch divided out. The third lesson closed it. A
   tube entered from its rim lay over its own rim beside each fold corner at the end poses — near a
   fold the contact slides along itself, and a fold piece's sheet just past its rim stood over the
   rim, inside the torus — a meeting of the tube with itself that no arrangement seeks: the
   torus's face was left a slit along the touching rim beside it, and the sweep's inside one cell
   with its outside. So a tube that folds is entered only where it stands outside the tool at both
   end poses (`rings::trimmed`): each face cut along those meetings, the pieces inside dropped (inside
   the sweep, they part nothing of it), every free edge of the tube on the tool where it starts or
   stops and given as its whole meeting. The tumbling torus is built closed and judged in some
   fifteen seconds (the slow tier): 25.27504, where its volume made apart is 25.2750727653 (#880
   E2, by the divergence theorem over the core circle's ribbon offset by the tube's radius and
   the end poses, each kept where membership says; cadrs's agrees to 1.1e-8). *The build is
   3.3e-5 low (1.3e-6) and its area 5.6e-4 high (9.5e-6), and that is no fit's error* — 0.6.3's
   solid is the
   same at every fit tolerance from 1e-5 to 1e-7 and at either membership bar. Its fitted tubes
   stand on the sweep's boundary to 8e-9, but four small faces of the inner tube's dipped
   stretches (`dip`), 0.0105 of area together, two beside each end pose where a stretch meets the
   torus there, stand wholly inside the sweep, up to 3.6e-3 deep, with patches of the torus at the
   end poses beside them inside it too: they bound thin pockets of the sweep the solid leaves out.
   The dipped stretch is inside the sweep, as `dip` says, but near an end pose nothing kept
   buries it: which meeting the arrangement lacks there, or which cell it misreads, is not yet
   read. R1's to mend. Built from the drawing after 0.6.3 it is 25.2750184, 5.4e-5 low. Once
   the fitted sheets were read through restricted enclosures (0ee5f30, #873), brep-bench's
   spelling of the same motion was refused ("a bspline's pieces do not close", cad-kernel 0.7.0):
   a circle of the torus at the start pose meets the inner tube's sheet flatly where the sheet
   touches the torus along its rim, the tighter search proved the fit's own crossing 2.7e-4 off
   the touch, and the rim's crossing of the circle was a second vertex. A root met flatly now goes
   onto a crossing found beside its edge (`flat_roots`, brep.md's A3), and the bench's spelling
   builds 0.6.3's solid again (`the_tumbling_torus_as_the_bench_spells_it_is_built_closed`).
   The judge has refused that solid since it reads a hair either side of each face (#1062), at one
   pocket's point whatever the seams
   (`the_tumbling_torus_comes_to_one_solid_wherever_its_start_poses_seam_stands`), and
   `closed::ring` builds the sweep by the tube road, held within 1e-6 of the volume made apart. (The Monte
   Carlo of the definition this paragraph cited, 25.260 ± 0.005, was three of its deviations low;
   the 100 000 points read one by one met no pocket, each too thin.) The road is not yet a class the dispatch admits;
   `closed::ring` builds it alone, and `closed::ring_cut_from` cut from a blank (a ring pushed into a
   block at a lean, a torus turned across one, each within the Monte Carlo of its definition); a
   ring of several faces whose tube crosses the tool at an end pose across two of them is refused
   until that crossing is cut where it passes between them.

   *R1: the tube road first for a whole ring, by measurement* (#777's rule: a road stays ahead only
   where it is measured faster *and* held to the general method's answer). Every whole tumble the
   bench and the gates hold, each road alone (`tube_profile <case> roads`: the ring road by
   `ring_entered`/`ring_from`, the tube road pinched, its faces held; one run each on a shared,
   loaded machine), its volume, area and time, and how many points of its mesh at 0.003 another
   instant holds deeper than the tolerance (at 0.001 where marked), against the best value made
   apart from both:

   | case | ring road: volume, area, s, covered | tube road: volume, area, s, covered | apart |
   |---|---|---|---|
   | tumbling torus | 25.2750392926, 59.1801682113, 8.1, 9 of 8 870 (3.4e-3 deep) | 25.2750727787, 59.1796088071, 4.7, 0 of 8 226 | made apart 25.2750727653; cadrs 25.2750727387, 59.1796086441 |
   | half turn | 12.2377154289, 79.6439922084, 8.9, 6 (1.7e-5); 0 of 28 901 at 0.001 | 12.2377154878, 79.6439923334, 5.5, 1 (1.35e-5); 0 of 28 649 at 0.001 | bench 12.2377154547, 79.6439922584 |
   | eighty degrees | 10.9393141418, 71.5289868196, 8.3, 0 | 10.9393141712, 71.5289869092, 1.3, 0 | none |
   | full turn | 23.6738852531, 149.3881826277, 45.3, 0; 1 of 48 061 at 0.001 (3.2e-6) | 23.6738858153, 149.3881807315, 14.5, 0; 0 of 45 021 at 0.001 | cadrs 23.6738854158, 149.3881786355 |
   | thin | 0.6963027896, 46.7141529248, 42.0, 8 (1.2e-4) | 0.6963027945, 46.7141529380, 44.1, 6 (1.4e-5) | bench 0.6963027967, 46.7141529699 |
   | crossed forward | refused (`Curved`), 2 ms | 16.6109998153, 79.3318963886, 12.5, 0 | bench 16.6109997905, 79.3318962453 |
   | crossed reverse | refused (`Curved`), 2 ms | 13.7898471845, 66.7483902326, 26.4, 1 (1e-5) | cadrs 13.7898476377, 66.7483901359 |
   | near-orthogonal | refused, 10.1 s | 13.5124801990, 168.9055193400, 19.2, 0 | cadrs 13.5124801870, 168.9055172428 |
   | near-orthogonal, thick | refused, 12.3 s | 27.0249150120, 168.9053755364, 20.4, 0 | cadrs 27.0249145939, 168.9053740992 |

   The tube road is no slower on any (the thin a tie), and right on all: within 5e-10 of the
   tumbling torus's made-apart volume, within 3.3e-8 of every other reference (the thin within
   2.2e-9, where the ring road is 7.1e-9 off). The ring road is wrong on the tumbling torus — 3.3e-5
   low, its faces carrying surface other instants cover 3.4e-3 deep, the pockets beside the end
   poses — and where both build otherwise the two differ by at most 5.6e-7 (the full turn): 3.8e-9
   of a mean offset over its 149 of area, a thousandth of the tolerance (3.2e-6), and neither's
   boundary is off the sweep's definition at 0.001 by more than the tolerance (the ring road's one
   point at 3.2e-6 is the tolerance itself). No Monte Carlo of the definition resolves a 2.4e-8
   difference of the volume; the boundary read point by point against the definition does, and
   finds both right to their tolerance. *So by the solids the tube road should go first — but it is
   not switched*: built so (`closed::ring` the tube road first), brep-bench's `swept/` run graded
   `tumbling-torus-thin` **wrong**, where the ring road passes it: the runner's solid reads
   0.6963027945 itself, but the bench measures its STEP file at 0.697343259608 (area 46.7182), 1.5e-3
   off — the tube road's thin solid is written to STEP in a way the bench's measurer reads short of
   it, which is not yet read (the near-orthogonal pair built in 19 s and 24 s in the same run, the
   tumbling torus in 4.7 s). Until the tube road's thin file reads as its solid, the ring road stays
   ahead; what decides it is that file.

   *X5 built* (`tests/swept_loci.rs`): a ball screwed through more than a turn at a lead short of
   its diameter, whose pipe, entered whole, crossed itself and was refused by the judge. Its pipe is
   entered in stretches of at most half a turn (`closed::twist::pipe_stretches`); two stretches of one pipe
   meet round the circle they share and along the returns' helices (`ssi`'s `pipes_meeting`), and a
   plane holding a circle of the pipe — a joint's — meets it in that circle and its level-by-level
   cut (`pipe_plane`, as a level circle's sheet meets any plane). A turn and a half at 0.2 a radian
   and two and a half turns at 0.12 (a point of the circle on the helices of two others) are each
   their volume worked apart in helical coordinates to 1e-11 — at each `(ρ, z)` the angles swept are
   one interval, the image of the ball's convex slice by `σ = ψ − z/κ` over a strip of heights, and
   round the circle they cover `min(2π, σ_max − σ_min)` — and agree with a Monte Carlo of the
   definition and with membership. One reading had to change: a point past a patch's rim, on its
   surface's extension, had been read as in the face where the inverse clamps it onto the rim, so a
   ray crossing beside the circle where two stretches abut was counted on both; it is in none of the
   face (`query::Located::face_place`, the C4 rule read where the face is read).
7. **The generating and canal classes' sheets as patches**, then **K2's** chart over
   `(t, h, ±)`. *K2's chart built* (`swept::instant`): each ring's roots against the instant's
   twist, carried by the pose, told apart by the contact's rate round the ring, and the branch
   locus `A² + B² = C²` found in `(t, h)`; a ball's contacts under a tumble bound its sweep by
   membership (`tests/swept_instant.rs`). Its patches in the arrangement follow the patch type.
   *K2's patches built* (#780 L3, `swept::patches`): under any rigid motion no constant twist takes
   (a frame along a path, a motion seen from another), a convex tool of revolution's contact is read
   **per tool, at each instant, in a pencil of half-planes** about the line through its centre along
   its velocity. Each half-plane cuts the convex tool in an arc from back to front along which the
   arc's normal turns monotonely and the surface's leans out of the half-plane by a positive factor,
   so `n · v` changes sign once there: its one root is the contact, landing on a sharp edge where
   the edge's fan holds it (step 5's rule, read under any motion). The instant's contact is then one
   closed curve `x(t, φ)` over the pencil's angle, smooth through the branch locus, which this chart
   is transverse to — the ring chart's `(t, h, ±)` turns back there, the pencil's does not (step
   6's rule: read the patch in the chart transverse to the locus). It runs in pieces, each on one
   face or one edge, joined where it crosses a seam or reaches an edge; a face's piece is read at
   even fractions of its stretch of `φ`, an edge's along the edge's own circle (the pencil's angle
   runs as a square root along an edge where the edge runs along the velocity, where a face's
   contact reaches it). The sheet `M(t) · x` is a quintic net over (the fraction round the loop,
   the roll), fitted within a tenth of the arrangement's tolerance, its rims the contact at the end
   rolls. With the tool at each end pose, whole, it is all the arrangement takes, and every meeting
   of the two is given (R5): each piece's iso-curve at that roll on the faces holding it, nothing
   on the others — the sheet stands inside neither end pose, every point of it on the boundary of
   the sweep over a roll holding that pose. Carried past its rims (as M5's patches are), its flap's
   section on a blank's face the tool stood across was tangent to the tool's section there and the
   cell between misread, so the sheet stops at its rims. A sheet that folds or comes back onto
   itself is refused by name (`Folded`, `Returns`); one whose pieces change over the roll
   (`Curved`), as is a tool no convex solid of revolution. A ball along `path.sv`'s spline frame is
   the canal class's fitted tube to 1.2e-9, a bull-nose slid at a lean read instant by instant the
   constant twist's build to 1e-8, and a bull-nose screwed (the constant twist's road refuses a
   torus screwed) and one along a spline frame are each the volume their faces advance through,
   `V + ∫ ∫ (n · v)⁺ dA dt`, to 1e-6 (`tests/swept_patches.rs`); drawn, `solid_sweeps/spline_mill.sv`.
8. **The blank-scoped path** as the optimisation of X6 (#699 D). *Decided*: the closed solid cut
   from a blank is itself blank-scoped — `cut_from` takes the blank as the arrangement's domain and
   keeps its cells that are no member, no closed solid built and subtracted — so X6 has two roads
   to a body and one definition. Where a class admits a sweep, its blank-scoped sheet (the walk,
   the fitted or closed-form sheet, the sector split) stays the road: measured on a sweep both
   build, `punch.sv`'s drum, it is the faster by about an order (0.09 s against 0.8 s) and the two
   agree to 1e-9 (`closed_class::the_fast_path_and_the_one_arrangement_agree_where_both_build`, two
   builds made apart cross-checking each other). Where every class refuses, the one arrangement is
   the road (`solid::closed_class`, asked after the class the sweep was first asked). `closed`, over
   a box, is the kernel's `sweep(S, M)` proper, for a sweep with no blank.

**Where it stands (F2c5).** Built on the one arrangement: polyhedral tools under a slide, a turn,
or a screw with nothing leaning to its axis; under a slide, tools of planes, cylinders, cones, balls
and tori (a torus's axis along the slide or square to it, or a whole ring at any lean short of its
fold, #805, or a band of one between smooth seams — a bull-nose's round — its seams' touches given,
#810); under a turn, round faces about axes
along the turn's (cylinders, cones, tori) and balls clear of its axis; under a screw, cylinders and cones about axes along it and
level circles (a drum, helical milling; a frustum, a chamfer mill, its contact rulings screwed into
patches, #780 C2); paths of slides and turns (K1); a body mixing the
closed class with another; the blank-scoped decision. What is left meets one of three gaps, each
recorded above with what was tried:
- **a candidate bounded inside the domain** — a leaning edge under a screw (whose whole sheet
  crosses itself) — waits on the arrangement holding a face with a slit, or a sheet whose rim
  stands inside a cell (F5's A1);
- **a meeting with no closed form near a touch** — K2's patches (each instant's contact swept,
  fitted), *since #780 L3 built for a convex tool of revolution, its touches with the tool at the
  end poses given whole* — is refused as nearly touching: each needs its closed form (as the parallel cones', the
  ball's in a torus, the meridian's cylinder were), or the tracer holding a near-tangent meeting
  (F4, #699 E). *A fitted sheet lying in a candidate's plane is built* (#780 C4): it is the plane
  (`ssi::same`, every pole within the tolerance of it, the sheet in its poles' hull), a coincidence
  in A2's classification and not a touch to trace, and the plane is the sheet over its patch alone
  (`query::Located::face_holds`) — met where `plunge.sv`'s bar, cut beside `punch.sv`'s drum,
  stands its end face at its start pose in the plane of the slot's end wall, which had been two
  faces coinciding round the slot's corners, and then, the plane's piece beside the slot read on
  the wall where the sheet's foot clamps to its edge, one cell where the plane splits two. *A round face about an axis leaning to a
  turn's is built* (#780 C3): its contact, on each ring `A cos u + B sin u = C`, is two curves along
  the face, each turned into the surface of revolution of its meridian read exactly — a closed form
  in the face's slant with its derivatives, read in floats and in outward-rounded intervals
  (`turned::Turned`), not fitted — which a line meets certified (`query::line_turned`), coaxial
  surfaces meet in circles where the meridians cross, and the face at each end pose touches along
  its contact turned there in closed form (`ssi`'s `own_contact`). A whole turn takes no face at its
  end poses (its sweep is the tool's solid of revolution, which they only touch). A leaning drum, a
  leaning frustum and a rounded key are built turned whole and 100°, and a ball on a leaning stem
  turned whole, each to a volume worked apart to 1e-9 (`tests/swept_turned.rs`); the ball on its
  stem turned 100° is refused by name at its concave seam (`Unsettled`). *A circle screwed is built* (a round tool's
  rim under a screw: helical milling): its sheet's
  meetings with a level plane, a cylinder about the axis, a round tool's own side at an end pose and
  a plane through the axis are closed forms (`ssi::screwed_circle_meeting`), a line meets it exactly
  (`query::line_screwed_circle`) and its inverse starts level with the point. A drum screwed beside
  the axis (helical milling: its side's generators screwed into coaxial cylinders, each rim's disc
  screwed into a solid) is its helical volume `π + Θ (6 + k π)` to 1e-15, a drum screwed half a
  millimetre a turn through 280° `π + Θ (20 + k π)` to 1e-15, and the same drum through a ring
  sector the sector less `π/3 (20 + k π)` to 1e-9, each held to membership. What had left a cell
  holding both sides of the sweep's boundary was not a missing separation but four readings: a
  branch's end on its coincidence circle laid on neither (`boolean`'s `ends_on_one_another`), that
  end read one-sidedly so that its first chord bent and was projected onto the circle, two stretches
  of one circle's sheet two leads apart read as one surface and each other's edges laid on the
  other, and a sampled search for a ray's crossings missing one of the two a ramp a hundredth of a
  millimetre thick makes — a solid's point location wrong at seven of 400 points about it, and a
  cell kept or dropped so. Where the rim's farthest and nearest points run along the screw the ramp
  folds against the wall its side sweeps over a radius of about a tenth of a micrometre, and a chord
  of the wall's helix a mesh takes at the bar sags across the fold, so the triangles beside it
  faced against the sheet: the mesher now halves the chords such triangles stand on and meshes
  again, and the drawn drum's STL agrees with the field (`solid_sweeps/helical_groove.sv`). A cone
  about an axis along the screw's touches where `ω cos β (n·(k × d)) = τ sin β` on each ring — the
  same angle on every ring, so along two of its rulings, turned off the plane through both axes by
  `asin(τ tan β / (ω |d|))`: lines leaning to the screw's axis, whose sheets are the leaning edge's
  (the first gap). *A ball screwed is built*: it touches round its great circle square to its
  centre's velocity, which leans to the axis wherever the screw climbs; that circle screwed is the
  pipe about its centre's helix (`Cutter::Pipe`), touching the ball at either end pose round that
  circle (`ssi`'s `pipe_end`), and a ball screwed 1.5 rad is Weyl's tube and a ball to 1e-15 — once
  an edge's flux settles (`props`'s `settled`: the great circle passing beside the ball's pole had
  left its piece 0.2% off). A ball-end mill screwed (a ball under a cylinder) is the step after: its
  pipe touches the cylinders the side's lines screw into along the helices of the ball's equator,
  in closed form (`screwed_circle_round`), but each such helix starts on the rim of the cylinder's
  candidate — a crossing at 0.06 rad a sampled edge–sheet search placed 0.01 off — and a candidate
  run past the rim leaves a cusp-thin cell between pipe and cylinder whose reading went wrong
  through a ring sector (14.4 removed against 12.0, though a box built it to 1e-14). It waits on
  an exact meeting of an edge with the pipe, and on cells along a touch read right. *Since #777*
  cells along a touch are read right (M4) and touches found generally (M3), and the mill is
  admitted; screwed through the sector it is refused by its budget, naming the inverse stage at
  the pipe's sheet (whose inverse map is a general search on every ray and outline), in about two
  minutes where it had stalled for hours — the case #721 resumes with. *Built since #780 C1*: the
  pipe is inverted off its spine (each foot of a point on it the circle about a foot on the centre's
  helix, isolated with a bound, or an end circle), but the profile showed the inverse map's calls,
  not their cost, running away — a short arc beside a traced meeting polished from each of 26,000
  pairs of near chords to the same place, by global inverses through the pipe (`meeting::crossings`
  now polishes from the pairs no neighbour stands closer than). Two failures met on the way were
  reduced (`swept::dump`) and fixed where they lay: a traced curve's inverse stepping off along the
  whole curve from points crowded where its trace set out, and the circle's tangency to the side's
  cylinder read as four helices. Through the sector it removes its helical-coordinate volume to
  1e-11, in ten seconds; the mill screwed alone, its own to rounding
  (`swept_closed::the_ball_end_mill_screwed_closes_into_its_helical_sweep`). *Drawn since #791*
  (`solid_sweeps/ball_end_mill.sv`, 3 mm a turn, and at 2 and 4): where the pipe's meeting with the
  plane of the side's screwed foot, the foot's rim and the touch helix all touch, at the pipe's
  start, the foot's pieces did not close. The meeting set out a tolerance past the pipe's start and
  is now ended at the vertex, but that was not the defect: tangent there to the rim, it was read
  leaving the node 80 radians off, its way extrapolated from two probes of its parameter, which
  counts its points and so stood within a millionth of the node where they crowd; each tied way is
  now read at a length along its half. At 4 mm a turn a second rounding-sensitive point showed: the
  seam of the cylinder the side screws into touches the pipe on that helix, a double root the search
  found at one lead and missed at another, and the helix, crossing the seam uncut, split nothing, so
  the cusp-thin corner below it merged with the cell above and was cut away (refused by the judge,
  not returned wrong); a line along the screw's axis now meets the sheet along the same helices the
  cylinder's meeting reads, in closed form. *Built, a torus about an axis along a turn's* (a bull-nose's corner turned): it touches
  round its two meridians in the plane through both axes, turned into tori about the turn's, and
  round its top and bottom rings, kept in their planes. The torus at an end pose and a meridian's
  torus touch round that meridian and cross beside it — in each level both are two circles about
  their own axes, two pairs touching and one crossing where `A cos θ + B sin θ = C(h)`, a closed
  form as the rim's branches are. All three meet at one point: the meridian's top is where the
  ring's top circle touches the plane it turns in and the meridian's torus touches that plane too.
  The branches reach that point tangent to the ring's top circle, parting from it as the square of
  the way along, and a chord between their last two points sagged across that circle — read there,
  the branch left on the wrong side, the walk round the ring's face joined two pieces through a
  there-and-back along the circle, and the meridian's torus outside the ring came out empty. Read on
  a parabola through three points (`Traced::between`), the branch leaves on its own side: a ring
  turned 1.5 rad is its sweep by levels to 1e-11, a bull-nose mill to 1e-15, and the bull-nose turned
  partway into the ring sector (`solid_sweeps/stopped_bullnose.sv`) to 1e-9 through the drawing, its
  STL agreeing with the field;
- **fold and branch loci in a patch's domain (X2)**: designed (step 6, #780 L1). A constant twist's
  contacts are fixed on the tool, so several contacts per tool point are K2's (L3); what X2 leaves
  under a constant twist is a ring's two roots meeting on a face, a torus slid at a lean: *built for a
  whole ring* (#805), read across the branch locus in the angle chart, its inner contour's fold
  refused by name; a bull-nose's round, its seams' touches given by construction (#810). *A sheet meeting itself far along it (X5) is built*: a ball screwed past a turn at
  a lead short of its diameter, its pipe in stretches met along the helices where it returns
  (`tests/swept_loci.rs`). A pipe that folds (a ball reaching its helix's radius of curvature) is
  refused by name.

Every step meets the epic's bar: rows in `docs/contract/generating.md` naming the gate test, field
agreement and an independent volume at the default tolerance, negative controls kept, an example
per motion family.

## 12. Trimming by certified membership (#880 E1): the experiment

#880 proposes building the whole swept solid by trimming its candidates by membership, face by
face (P2), the membership certified rather than sampled (P3), and only the meetings that lie on the
boundary computed (P4). E1 tries it before anything in T is built, on three refusals of three
kinds, each built as its closed swept solid alone over the case's whole roll with its candidates
entered by hand. This section is what was built, what it measured, and what it says about P2–P4.

### What was built

`swept::trim::trimmed(tool, path, roll, candidates, given, bar, tol, Trim {resolution, hair})`. It
takes no blank. Its candidates are solids or open sheets whose faces may hold the swept boundary:
the tool at its end poses, and the sheets its contacts and edges sweep. `given` holds the meetings
known by construction (`topo::Given`).

1. **Zones (P3).** Each candidate is meshed until its sag is under a quarter of the resolution. Each
   triangle becomes a ball about its middle, its radius the triangle's circumradius plus the sag.
   Each ball is read against the sweep's depth `m(x)`, the least signed distance from the tool of
   `x` carried back over the roll (`member::Swept::beyond`). Where `m < −r` at the ball's middle the
   ball is proved interior; where `m > r` it is proved exterior. Both proofs cover every point of
   the ball, because `m` is 1-Lipschitz. A ball proved neither is halved across its triangle's
   longest edge; one no wider than the resolution is left **near** the boundary. `beyond` reads as
   `member` does (the mesh's sag, the trajectory's speed bound over each stretch). It halves a
   stretch no further than `L h ≤ r/4` and reads no more than 256 stretches. Past either limit it
   answers `None`, which is always safe: it only meets more pairs. The side of a pose is read off
   the nearest triangle's normal where the nearest point lies inside that triangle, else off the
   winding number (`member::Solid::signed_near`).
2. **Pairs (P4).** Two faces of two candidates are met only where a near ball of each stands within
   reach of the other (read through a grid of the resolution's size).
3. **The trim** (`boolean::trimmed`). This is the arrangement's own phases, with a filter on which
   faces are met (`boolean::Meet`): an edge is met with a face only where a face it bounds is paired
   with it, and two faces only where they are paired. No cell is built. Each piece is kept where
   membership a hair to one side of it differs from a hair to the other, turned so its member side
   is behind it. The hair is at least four times the membership mesh's sag, inside which a side does
   not settle. Pieces lying on another operand's face over one region are stood for by the lowest
   operand's piece. The kept pieces are assembled on their shared edges, and the meetings that part
   nothing are healed out, as a selection's are.
4. **Judged**: `Brep::check`, then `closed::judge`, before anything is returned.

`closed::trimmed` runs the same trim on `closed`'s own candidates and touches, to set the trim
beside the arrangement case by case. `tests/swept_trim.rs` is the gate.

### What it measured

The three refusals, each over the case's whole roll:

| case | `closed` (the arrangement) | the trim, candidates by hand |
|---|---|---|
| the bar of `square-bar-screwed-through-rod` (four turns) | refused after 6.6 s: "a cylinder's pieces do not close" | **built**: 24 faces, volume 8814.5409785942 against the helical integral's 8814.540978594141; judged; its STEP file reads back as the solid. 5.4 s at resolution 1, seeking 146 meetings (all closed form) and meeting 189 of the 226 pairs of faces whose boxes meet. Cut from the rod by the ordinary Boolean, it gives the bench's settled measures, 1300.5502131829 and 821.1671555639 |
| the ring of `ring-pushed-in-past-its-fold` | `Folded`, before anything is built | **stops at the cusps**: zoned in 8 s, 27 of 40 pairs met, the swallowtail's sheets met; then refused by a face split at a cusp ("an extrusion's pieces do not close"). Never built wrong |
| `cone-spun-about-a-line-through-it` | `Curved`, before anything is built | **no candidates to enter** (below) |

The trim beside the arrangement, on `closed`'s own candidates; both build the same solid wherever
both build:

| case | arrangement: meetings / pairs met / time | trim: meetings / pairs met / time |
|---|---|---|
| a box slid aslant | 472 / 1038 / 0.10 s | 36 / 36 / 0.09 s |
| a block turned a quarter turn | 158 / 329 / 0.08 s | 21 / 39 / 0.62 s |
| the bar screwed two turns | 288 / 512 / 9.7 s | 76 / 104 / 11.9 s |
| a ring slid at 35° (short of its fold) | 24 / 26 / 0.95 s | refused: not closed (an edge at the end pose used by one face; not examined further) |

The bar screwed two turns, its candidates entered by hand: the same solid (4550.1433221825) in
2.8 s at resolution 1 and 6.5 s at 0.5, against the arrangement's 9.7–15 s.

### What it says

1. **The bar's refusal was its candidates', not its method's.** The arrangement needs every
   candidate to cross its box, so it enters each face of an end pose as a half-space block. Those
   blocks lay full-height rulings across the outer cylinder, and the face split fails there. The
   trim fails the same way on `closed`'s candidates. A trim needs no candidate to cross anything,
   so with each end-pose face entered as a sheet a margin past its edges (`trim::planes_past`),
   the four turns build.
2. **An end pose cannot be entered as the tool itself, yet.** An edge of the tool at an end pose
   lies in the sheet it sweeps: it is that sheet's last ruling. The face's cut by that sheet
   crosses the edge, and the arrangement never looks for that crossing, because an edge lying in a
   surface is split only where it crosses that surface's own edges. The cut is laid ending at the
   face's corner instead of at the edge's foot (the bar's end pose, at `(0, −12, 11.5)`). Entered
   as sheets past their edges, the faces have no such edge. Filed as #885 and since fixed for a
   screwed line's sheet (`SheetCut::held_along`, the cut crossed with the ruling it holds in closed
   form); E1's candidates still enter the end poses as sheets, as measured here.
3. **P4 holds in count.** On the same candidates the trim seeks 4 to 13 times fewer meetings of
   surfaces than the arrangement. Every meeting in these cases has a closed form, so this barely
   shows in time; it will where meetings are traced.
4. **The cost moved to membership.** Zoning is most of a trim's time (8 of 12 s for the ring; 70–80%
   for the bar). The resolution trades membership reads against pairs: at resolution 2 the
   four-turn bar meets 216 of 226 pairs in 4.4 s, at 0.5 it meets 175 in 12.3 s. On small cases
   with closed forms the trim is slower than the arrangement (0.6 s against 0.08 s). On the bar it
   is faster, mostly because it enters no blocks and no sheets reaching across the box. R2's
   profile should start from the zones.
5. **Pairing is per face, and a pair's meeting is computed whole.** A face that crosses the
   boundary transversally is paired with the faces there even though its meeting bounds nothing on
   it (the folded ring's middle arc's sheet, piercing both end poses). Its buried part is met
   along with the rest. Restricting a meeting to the near zones is the next step of P4, not taken
   here.
6. **The fold (X8): the swallowtail is dropped as designed, and two meetings were missing.**
   - **Second meetings past the fold.** A line along the slide through an inner contact point
     meets the torus a second time. So each inner sheet crosses each end pose along a second
     curve, and that curve lies on the boundary: it is where the ring's own far side shades its
     leading face. Neither a touch given by construction nor `ssi::slid_meeting` (correct only
     short of the fold) holds it. It has a closed form: on the line `p + t D` the torus's quartic
     is `t² (t² + 4q t + b)`, so `t = −2q ± √(2 (2R²|D_xy|² − |p|² − R² + r²))`. E1 fits it within
     1e-10 and gives it.
   - **The cusp.** The trim then stops there. At a cusp the contact, its second meeting and the
     line along the slide are mutually tangent (the line has three-point contact), and at the
     start pose that point lies on the boundary. The arrangement places tangent meetings only to
     the square root of the tolerance (1.2e-4 here), and lays no vertex where three tangent curves
     meet. **T1's fold cut must give the cusp's vertex, and the second meetings, by construction.**
7. **The cone has no candidates to enter.**
   - **Its base rim.** The rim's normal lies in the plane through the turn's axis and its centre,
     where `turned::Rim` reads no meridian (#780 L2).
   - **Its contact.** The contact crosses the turn's axis within the face, so the surface it turns
     into has a pole, where `turned::Turned` refuses (#780 C3).
   - Both are T1's: candidates from any face under any trajectory, poles included.
8. **What is still sampled.** A piece's side is read at up to eight of its inner points, the first
   that settles taken, and the judge checks the result. The meshes' sags are measured, not proved,
   as membership's own are.

**E1's reading for the owner.** P2 holds where the candidates exist: the general method built what
the arrangement refused, with no blank, judged and to the bench's settled solid. P3's zones work as
designed, and their cost is the trim's cost. P4 holds in count but needs more than touches given by
construction: a fold's second meetings and its cusp's vertex (T1), and an edge lying in a candidate
cut where the candidate's meetings cross it (T4; #885 for a screwed line's sheet). Nothing here asks for P2–P4 to be withdrawn.

## 13. Q1b: a slide, a turn or a screw over part of its orbit (#880 Q1b)

Q1b is the closed solid a tool sweeps under a constant twist over a roll that is not a whole turn.
Under such a motion every point of the tool moves the same way relative to the tool at every
instant, so the points in contact (`n·v = 0`) form a set fixed on the tool. The swept boundary lies
in that set carried over the roll, together with the tool at the roll's two ends.

### What was measured

**The 21 cases.** Of cad-kernel 0.7.0's 38 swept failures, 21 are under a slide, a turn or a screw.
Each case's tool was swept alone over its own roll, with no blank, by the closed class's arrangement
(`closed::closed`) and by the trim of the same candidates (`closed::trimmed`), and cut from its
body, where it has one, by the ordinary Boolean:

| what stops it | cases | where |
|---|---|---|
| no candidate for a face or an edge (`Curved`) | 14 | `closed::read`, before anything is built, for both methods |
| the contact folds (`Folded`) | 2 | `closed::read`, for both |
| a face's pieces do not close | 2 | the meetings, for both |
| a search not proved | 2 | the meetings, for both |
| the subtraction | 1 | `frustum-screwed-across-ring-sector`: the swept solid builds alone, the same by both (142.9417233425), and the ordinary Boolean then refuses it |

The trim changes nothing on these 21: it is handed the same candidates. Where both build, it is
3 to 25 times slower (its zones, §12).

**The walk read whole.** The constant-twist class's walk finds the characteristic on a tool read
as a profile, revolved or extruded: closed-form roots on rings and rulings, junctions, apexes, fans.
Asked with a blank that holds everything (`inside` always true, no heights, no radius), and its
sheet (`helical::helical_sheet`) and the end poses trimmed:

| what stops it | cases |
|---|---|
| the tool unread: a blend, an affine sphere, a B-spline extrusion (`Tool::read`, F1e) | 3 |
| the contact reaches the tool's axis at a pole, or a ring is in contact all round | 7 |
| the contact runs off a face's rings at a corner | 7 |
| a double point on a ring | 1 |
| the contact folds | 2 |
| the characteristic and its sheet built; the trim's search not proved where a sheet's rim meets an end pose | 1 |

### What it says

1. **Q1b's gap is candidates.** Fourteen of the 21 are refused before anything is built, for want of
   a closed-form sheet for some face or edge under the motion. Meetings come second.
2. **The contact set of a whole tool is a graph, not a curve.** The walk follows one regular curve
   and refuses wherever it branches. Its blank kept most of a tool's singular points out of reach:
   poles, double points, rings in contact all round, the places where contact leaves a face for an
   edge's fan. A whole tool meets all of them.
3. **The trim lets candidates be more than the boundary.** The arrangement needed each candidate's
   meetings complete, so its candidates had to be exact pieces of the boundary. The trim keeps a
   piece only where membership differs on its two sides. So a candidate may run past where the
   boundary turns, through the solid, or out of it. The contact set does not need to be ordered
   into one curve; each regular piece of it is a candidate of its own.

### The design

The candidates of a sweep under a constant twist over a roll `[a, b]`, short of a whole turn:

- **A face's contact, in pieces.** On each face, the zero set of `g(u, v) = n · v` over the face's
  domain, cut into regular pieces at the face's boundary and where `∇g = 0` (a double point, a pole,
  a ring in contact all round). Read in closed form where the surface has one (`contact::Form`: a
  ring's two roots, a ruling's one, a plane's line) and numerically elsewhere: sign changes of `g`
  on a grid over the domain, linked cell by cell, each point settled by Newton on `g` across the
  curve. Each piece is fitted as a curve within a tenth of the tolerance, with its points in the face.
- **An edge's fan.** On each convex edge, the stretches where its two faces' `n · v` differ in sign:
  the fan holds a normal square to the motion there. The stretch itself is the piece.
- **Each piece carried exactly.** Under a slide, the extrusion along the slide (`Surface::Extrusion`,
  over the piece's shadow on the plane square to it). Under a turn, the revolution of its meridian
  (`Surface::Revolution`), a pole where the meridian meets the axis. Under a screw, the piece's blend
  carried by the screw (`Surface::Blend`, `Carry::Screw`). Each is carried over the roll, its rims
  the piece at `a` and at `b` and its ends' paths.
- **The end poses.** The tool placed at `a` and at `b`.
- **The meetings given by construction (P4).** Each piece at `a` lies on the tool at `a`, as the
  sheet's rim, and likewise at `b`. Two pieces that meet at a point meet along that point's path.
  Both are given (`topo::Given`), never searched for. The one walk sheet that built above was
  refused where such a rim meets an end pose, a meeting searched for and not proved.
- **Trimmed by membership** (E1's trim), checked, and judged before it is returned.

It is asked by `closed::closed` where `closed::read` refuses a face or an edge, after the shadow and
the planar classes and before K2's road; T6 later decides by measurement where it replaces the
arrangement.

### The order to build it in, each step gated

| step | what | gate | first bench cases |
|---|---|---|---|
| S1 | a face's contact in pieces, any surface | every point within the tolerance of `g = 0` and inside the face; on revolved faces, the pieces' points agree with the rings' closed-form roots; each piece ends on the face's boundary or at a point where `∇g = 0` | none alone |
| S2 | an edge's fan stretches | each stretch's ends where `n · v` of one of the two faces is nought | none alone |
| S3 | each piece carried exactly over the roll | every point of a sheet is a tool point of a piece carried, its normal square to its velocity | none alone |
| S4 | the candidates, the end poses and the given meetings, trimmed | the swept solid held to a volume made apart from the build (helical coordinates, as #721's), to the judge and to a closed STEP file | `torus-screwed-through-rod`, `v-wheel-screwed-through-rod`, `drum-leaning-to-a-screw` (faces of revolution leaning to a screw; no pole, no fold) |
| S5 | poles: a piece meeting the turn's or screw's axis, a ring in contact all round | as S4 | `cone-point-screwed-through-rod`, `drum-end-screwed-through-rod`, `pin-swung-through-ring-sector`, `ball-swung-across-its-own-center-line`, `coin-turned-about-a-line-through-its-rim`, `cone-spun-about-a-line-through-it`, `rod-spun-about-a-line-through-it` |
| S6 | free-form faces in S1 (a B-spline, an affine surface, a blend) | as S4 | `spline-bar-screwed-through-rod`, `spheroid-wheel-screwed-through-rod`, `coil-spring-pushed-aslant-through-plate`, `drafted-slot-screwed-through-rod` |

What Q1b leaves to other boxes: the two folds (`ring-pushed-in-past-its-fold`,
`ball-screwed-round-a-tight-helix`) are T1's fold cut, with E1's second meetings and cusp. The four
whose meetings do not close or are not proved (`ball-end-mill-screwed-across-ring-sector`,
`drill-swung-partway-into-ring-sector`, the two bull-noses) are T4's. The frustum's subtraction is
#699's and #735's.

**Status (S1–S6 built).** Every step is built and gated (`swept_contacts`), and the fourteen cases
the table names all build through the front door, each held to a volume made apart from the build
and to a STEP file that reads back as the solid: S4's three at 1e-5 and at the kernel's tolerance,
S5's seven (the turned five at 1e-5 and the kernel's tolerance, the two screwed at the kernel's), and
S6's four at the kernel's tolerance (the slow tier holds those at it). Run through brep-bench's own
case programs on the kernel as it stands, no swept case that built before builds differently, and
the seven left above are refused as they were (the folds `Folded`; the ball-end mill, the drill and
the two bull-noses with their meetings not closed; the frustum's subtraction `Wrong`). The road
reaches past the table too: the screwed bull-nose of `swept_patches` and the screwed ball with a
flat build through it to their volumes worked apart.

**Drawings.** A drawing's sweep reaches the road through the closed class's admission: a tool the
class reads no candidate for is admitted where the class asked first refused it by a row the road
answers (the tool unread, a contact no regular curve, an end of the roll in the blank), its first
refusal kept and said where the road refuses too (docs/generating-sweeps.md, "The contact's road").
The solid sweeps series holds three drawings of it, one a motion — `arched_bar.sv`, `coin.sv`,
`drum_end.sv` — and four negative controls the walk refused are built by it, held to their
definitions. Q2's `planar_solid` is asked only without a blank, which a drawing's cut never is: its
drawing waits on T6, where a drawing's cut becomes the sweep and the ordinary Boolean.

## 14. T6: the bench by the front door, measured (2026-12-01)

**What was asked.** Every brep-bench entry that cuts a sweep from a body by `closed::cut_from` (or
`ring_cut_from`) — 66 of them: 59 of the 96 in `swept/`, five in `cnc/`, two in `scale/` — was built
a second way: the closed swept solid alone over the case's own roll, by the blank-free roads
(`closed::closed`, which is what the front door `swept::sweep` asks; `closed::ring` for the ring's
entry), and then the ordinary Boolean difference from its body (`boolean::combined`, `Op::Cut`, at
the case's tolerance). The sweep and the Boolean were timed apart. Each case was run through the
bench's own harness, one at a time, the cut by `cut_from` and the sweep then the Boolean side by
side (two at once), each with 300 s; the machine was shared and loaded (a load of 12 to 19 on four
cores), so every time here is about three times a quiet machine's (the baseline's quiet times are
in `/home/user/logs/baseline-0.29.1.tsv`). The first runs read membership at each entry's own bar;
the entries moved were then run again through `swept::sweep` itself, at the door's own bar
(`door::bar`), the column "by the door's own bar".

**What it says.**
- **50 of the 66 hold**: the same outcome, and the same volume and area to at most 2.8e-9 relative
  (most to the bit). 49 move to the door and the Boolean (brep-bench, branch `agent/door`); the
  fine thread stays on `cut_from` by the time rule (its sweep alone 227 s against 95 s cut, about
  68 s on a quiet machine).
- **The whole sweep costs more where a blank's reach was cheap**: the coil spring 0.6 s → about
  20 s quiet (it is a long free-form sheet over a long slide, built whole where the plate holds a
  little of it), the drafted slot 3.6 → 16, the growing-lead thread 7.9 → 28, the spheroid wheel
  1.3 → 6, the square bar through the rod 6 → 13. Others are faster (the torus through the tilted
  rod 4.9 → 2.5, the leaning bull nose 4.9 → 2.9). The Boolean is never the cost: under 2.2 s on
  every case.
- **A toolpath of many pieces is not built whole** (the five `cnc/` cases: four past 300 s, the
  pocket `Budget` at membership after 267 s): `closed` arranges every piece's candidates at once,
  where `pieces::cut` cuts piece by piece through the blank. A blank-free road for long paths — each
  piece's sweep by its own road and their union — is K1's, open.
- **A sweep that builds only within the blank's reach** is refused whole: the ball-end mill screwed
  across the sector (`Wrong`, judged: `clipped_road` cut it within the reach), the hypoid (the
  general road's trim within the blank's reach, T1d-hypoid; whole, `Failed`, the boundary open along
  a rail), the ring along a spline (`Curved`: the ring entered by depth is `touched::entered`, asked
  only with a blank), the worm wheel (`Curved`: the rack's road, `generated_built`, reads a blank),
  the torus turned across the block (`Wrong`), the two beads (`Failed`, a cylinder and a torus
  coincide along an edge) and the cone's point (past 300 s). These are T1's and T4's: a whole sweep
  the road does not yet close.
- **One Boolean the arrangement refuses**: the cube spun on its diagonal (`a cone's pieces end
  nowhere`), #699's and #735's.
- **One built wrong, now built** (#880 K1): the bull nose along a line, an arc and a line. Its
  sweep through `closed` was 1524.1757 against `∫ (2 ρ L + π ρ²) dz` = 1523.4744 (the mill's radius
  over its height, the path's length 40 + 5π; the arc's radius 10 past the mill's 2, so nothing
  overlaps), and the judge passed it. Two meetings were read short. At each join the slide's
  corner cylinder touches the turn's ring torus round their shared meridian and crosses it beside
  it; `ssi::tube_along_torus` gave the meridian alone, so the cell inside the slide's corner ran
  on into the gap beside it, 0.35 too much at each join. And the turn alone, from the pose its
  path places it at (turned 2 rad), had its end pose's torus touching the torus its meridian turns
  into four ulps off the touch: `ssi::tori_touching` closed the crossing beside the meridian into
  a loop short of the tube's bottom, and the cell inside the turned torus ran on round the whole
  turn (refused `Wrong` by the judge at some starting angles, built at others). Both meetings are
  closed forms now (brep.md), the path is built to its closed form to 1e-9, and the judge reads a
  hair either side of every face, refusing the solid built wrong, kept whole
  (`swept_door::the_judge_refuses_the_bull_nose_built_wrong`). The entry calls the door.
- **The door's bar.** The entries chose their bars by hand, from a thousandth to a hundredth of a
  round's radius (0.002 for a radius 2, 0.01 for the wheels, the tool's size for a flat tool). At a
  thousandth of the least radius the tool's round faces and circles hold, or of its size, 47 of the
  49 hold; the spline bar (and its tenfold twin) is refused `Curved` by the contact's road at a
  thousandth of its size, 0.0184. Read at a thousandth of its section's least radius of curvature
  too (6.6e-4), it builds the solid the bench's 0.01 did: the bar is `BAR_SHARE` of the least radius
  the round faces and every curved edge hold (`door::bar`), and all 49 hold at it.

| case | `cut_from`: outcome, volume, area, s | sweep, then Boolean: outcome, volume, area | sweep s | Boolean s | by the door's own bar | what refuses / whose |
|---|---|---|---|---|---|---|
| cnc/ball-end-surface-raster | pass, 119999.943822, 21722.691183, 22.97 | timeout, –, – | – | – | – | over 300 s — toolpath of many pieces: blank-free pieces (T6 rest, K1) |
| cnc/bull-nose-profile | pass, 208489.648629, 41667.558572, 0.75 | timeout, –, – | – | – | – | over 300 s — toolpath of many pieces (K1) |
| cnc/five-axis-dome | refused, –, –, 1.05 | timeout, –, – | – | – | – | over 300 s — toolpath of many pieces (K1); refused by both |
| cnc/flat-end-mill-profile | pass, 147468.743881, 32743.752040, 0.24 | timeout, –, – | – | – | – | over 300 s — toolpath of many pieces (K1) |
| cnc/pocket-with-an-island | pass, 257360.112158, 52871.636273, 7.09 | refused, –, – | 267.22 | 0.00 | – | SWEEP_FAIL: Budget { stage: Membership, at: [138.0234240016788, 31.087712900847407, -4.000927518863248], what: "membership — toolpath of many pieces (K1) |
| scale/box-screwed-inside-a-rod-a-hundred-times-larger | pass, 1522316218.905281, 9611374.881239, 23.76 | pass, 1522316218.905282, 9611374.881239 | 21.41 | 0.03 | pass, 19.5 s | moved |
| scale/spline-bar-screwed-through-rod-ten-times-larger | pass, 1335319.591718, 81056.823159, 40.59 | pass, 1335319.591718, 81056.823159 | 34.65 | 0.85 | pass, 39.0 s | moved |
| swept/ball-end-mill-screwed-across-ring-sector | pass, 109.195626, 242.286539, 7.73 | refused, –, – | 7.35 | 0.00 | – | SWEEP_FAIL: Wrong { at: [7.024172023935636, -7.854246644896122, -0.033045371998961404], held: false } — built only within the blank's reach (`clipped_road`): T1/T4 |
| swept/ball-on-a-leaning-stem-swung-partway | pass, 71.033249, 164.172954, 5.88 | pass, 71.033249, 164.172954 | 9.68 | 0.18 | pass, 5.4 s | moved |
| swept/bar-end-turned-into-a-floor | pass, 53.564553, 131.121295, 4.89 | pass, 53.564553, 131.121295 | 9.56 | 0.07 | pass, 6.1 s | moved |
| swept/bar-plunged-aslant-into-plate | pass, 764.869608, 681.245049, 0.41 | pass, 764.869608, 681.245049 | 0.41 | 0.00 | pass, 0.4 s | moved |
| swept/bar-swung-partway-into-ring-sector | pass, 76.495376, 168.186155, 0.25 | pass, 76.495376, 168.186155 | 0.30 | 0.01 | pass, 0.3 s | moved |
| swept/bar-turned-facing-the-axis | pass, 37.745354, 84.881087, 0.59 | pass, 37.745354, 84.881087 | 1.56 | 0.01 | pass, 1.1 s | moved |
| swept/box-screwed-inside-a-rod | pass, 1522.316219, 961.137487, 19.19 | pass, 1522.316219, 961.137487 | 20.41 | 0.03 | pass, 13.4 s | moved |
| swept/box-screwed-inside-a-tilted-rod | pass, 1522.316219, 961.137486, 46.75 | pass, 1522.316219, 961.137486 | 38.89 | 0.04 | pass, 33.8 s | moved |
| swept/bull-nose-along-a-looping-spline | built, 10956.986456, 4101.937169, 5.49 | built, 10956.986456, 4101.937169 | 5.83 | 0.07 | built, 3.8 s | moved |
| swept/bull-nose-along-line-arc-line | pass, 24653.516723, 7159.255410, 0.09 | wrong, 24652.815383, 7162.760008 | 18.66 | 0.01 | – | was **built wrong** by the pieces' one arrangement, the judge passing it; built since #880 K1 (the meetings at its joins), the entry moved: see the bullet above |
| swept/bull-nose-carried-along-a-spline | pass, 10507.586415, 3968.625734, 6.01 | pass, 10507.586415, 3968.625734 | 4.51 | 0.33 | pass, 4.6 s | moved |
| swept/bull-nose-pushed-in-at-a-lean | pass, 1986.590224, 1075.288225, 9.54 | pass, 1986.590224, 1075.288225 | 5.64 | 0.02 | pass, 4.8 s | moved |
| swept/bull-nose-swung-partway-into-ring-sector | pass, 71.991901, 175.628531, 4.94 | pass, 71.991901, 175.628531 | 4.19 | 0.01 | pass, 4.0 s | moved |
| swept/coil-spring-pushed-aslant-through-plate | pass, 3541.937970, 2353.692720, 2.35 | pass, 3541.937970, 2353.692721 | 76.53 | 0.50 | pass, 97.5 s | moved |
| swept/cone-point-screwed-through-rod | pass, 1513.245593, 878.883032, 13.54 | timeout, –, – | – | – | – | over 300 s — the whole sweep past 300 s: R2/T4 |
| swept/core-drill-pushed-aslant-through-plate | pass, 1541.958420, 1207.062369, 0.70 | pass, 1541.958420, 1207.062369 | 0.36 | 0.00 | pass, 0.2 s | moved |
| swept/creased-bar-turned-through-ring-sector | pass, 38.028355, 84.178254, 15.73 | pass, 38.028355, 84.178254 | 20.65 | 0.06 | pass, 15.2 s | moved |
| swept/cube-spun-on-its-diagonal-inside-a-block | pass, 201.489605, 248.297617, 0.18 | refused, –, – | 0.00 | 0.00 | – | BOOL_FAIL: a cone's pieces end nowhere — the Boolean: #699/#735 |
| swept/domed-mill-swung-partway-into-ring-sector | pass, 63.212952, 159.700968, 1.13 | pass, 63.212952, 159.700968 | 1.43 | 0.00 | pass, 1.2 s | moved |
| swept/drafted-slot-screwed-through-rod | pass, 1401.313954, 896.760886, 14.66 | pass, 1401.313956, 896.760886 | 66.76 | 0.73 | pass, 62.4 s | moved |
| swept/drill-pushed-through-plate | pass, 749.734518, 665.132741, 1.49 | pass, 749.734518, 665.132741 | 0.95 | 0.01 | pass, 0.6 s | moved |
| swept/drill-swung-partway-into-ring-sector | pass, 65.874133, 156.995860, 11.73 | pass, 65.874133, 156.995860 | 16.84 | 0.03 | pass, 10.2 s | moved |
| swept/drum-end-screwed-through-rod | pass, 1339.548890, 904.797485, 8.02 | pass, 1339.548893, 904.797485 | 15.25 | 0.65 | pass, 11.3 s | moved |
| swept/drum-leaning-across-a-turn | pass, 798.142043, 806.412077, 12.14 | pass, 798.142043, 806.412077 | 10.82 | 0.05 | pass, 6.4 s | moved |
| swept/drum-leaning-to-a-screw | pass, 50.250019, 143.614545, 5.00 | pass, 50.250019, 143.614545 | 3.49 | 0.57 | pass, 2.6 s | moved |
| swept/drum-plunged-aslant-into-plate | pass, 665.412934, 680.677720, 0.98 | pass, 665.412934, 680.677720 | 0.73 | 0.01 | pass, 0.5 s | moved |
| swept/drum-pushed-through-plate | pass, 672.000000, 672.000000, 0.10 | pass, 672.000000, 672.000000 | 0.16 | 0.01 | pass, 0.1 s | moved |
| swept/drum-screwed-across-ring-sector | pass, 62.570054, 200.454408, 6.99 | pass, 62.570053, 200.454409 | 5.95 | 0.27 | pass, 3.9 s | moved |
| swept/drum-swung-partway-into-ring-sector | pass, 71.733032, 177.362818, 0.22 | pass, 71.733032, 177.362818 | 0.14 | 0.00 | pass, 0.1 s | moved |
| swept/end-mill-slid-across-block | pass, 1760.000000, 1096.000000, 0.15 | pass, 1760.000000, 1096.000000 | 0.11 | 0.01 | pass, 0.1 s | moved |
| swept/end-mill-turned-about-a-line-through-its-end | pass, 1906.751339, 1249.356286, 0.18 | pass, 1906.751339, 1249.356286 | 0.19 | 0.01 | pass, 0.1 s | moved |
| swept/fine-thread-with-sharp-crests | pass, 1276.702999, 916.120396, 95.25 | pass, 1276.702999, 916.120396 | 227.20 | 0.31 | – | holds, ~2.4x slower (est. 68 s quiet): left on `cut_from` by the time rule |
| swept/flat-ring-swung-partway-into-ring-sector | pass, 70.586082, 181.759219, 2.05 | pass, 70.586082, 181.759219 | 2.05 | 0.01 | pass, 1.8 s | moved |
| swept/frustum-screwed-across-ring-sector | pass, 65.200004, 160.463768, 6.89 | pass, 65.200004, 160.463768 | 4.51 | 0.93 | pass, 4.2 s | moved |
| swept/half-drum-swung-partway-into-ring-sector | pass, 73.303829, 173.079633, 0.21 | pass, 73.303829, 173.079633 | 0.14 | 0.00 | pass, 0.1 s | moved |
| swept/helicon-face-gear-hobbed-by-its-worm | refused, –, –, 0.15 | refused, –, – | 0.02 | 0.00 | – | SWEEP_FAIL: Curved { at: [-2.818851427516084e-16, 24.079064504830807, 14.603533736386161] } — refused by both (open: #880 failures) |
| swept/hypoid-gear-cut-by-its-pinion | pass, 11792.246465, 5510.284258, 290.88 | refused, –, – | 222.49 | 0.00 | – | SWEEP_FAIL: Failed("the boundary is open along a rail edge through [30.077273276101412, 10.302789356297833, 15.54200269072 — general road within the blank's reach (T1d-hypoid): T1/T4 |
| swept/key-carried-along-a-spline | pass, 10652.879989, 3996.725031, 1.51 | pass, 10652.879989, 3996.725031 | 1.17 | 0.01 | pass, 0.6 s | moved |
| swept/pin-swung-through-ring-sector | pass, 53.843407, 198.492308, 1.45 | pass, 53.843407, 198.492308 | 1.47 | 0.01 | pass, 0.8 s | moved |
| swept/ring-carried-along-a-spline | built, 10696.461769, 3974.438601, 8.47 | refused, –, – | 0.50 | 0.00 | – | SWEEP_FAIL: Curved { at: [-3.6739403974420594e-16, 0.0, 2.5] } — ring entered by depth within the blank (`touched::entered`): T1/T4 (rings) |
| swept/ring-pushed-in-past-its-fold | pass, 1907.002115, 1164.568666, 21.60 | pass, 1907.002115, 1164.568666 | 25.33 | 0.83 | pass, 7.0 s | moved |
| swept/short-bar-screwed-through-rod | pass, 1326.863558, 882.290970, 27.14 | pass, 1326.863558, 882.290970 | 34.38 | 0.25 | pass, 16.2 s | moved |
| swept/spheroid-wheel-screwed-through-rod | pass, 1559.464104, 794.460009, 5.02 | pass, 1559.464104, 794.460009 | 21.95 | 0.69 | pass, 50.1 s | moved |
| swept/spline-bar-screwed-through-rod | pass, 1335.319582, 810.568225, 54.38 | pass, 1335.319582, 810.568225 | 47.75 | 1.21 | pass, 21.7 s | moved |
| swept/square-bar-screwed-partway-up-rod | pass, 1431.585739, 806.935173, 20.48 | pass, 1431.585739, 806.935173 | 34.99 | 0.13 | pass, 14.1 s | moved |
| swept/square-bar-screwed-through-rod | pass, 1300.550211, 821.167152, 28.33 | pass, 1300.550211, 821.167152 | 58.79 | 0.23 | pass, 25.4 s | moved |
| swept/square-thread-at-a-growing-lead | pass, 1324.478271, 808.437626, 29.89 | pass, 1324.478271, 808.437626 | 103.04 | 2.20 | pass, 53.9 s | moved |
| swept/square-thread-with-a-run-out | pass, 1364.024204, 822.633564, 35.27 | pass, 1364.024206, 822.633565 | 59.92 | 0.44 | pass, 30.8 s | moved; since #880 K1 one `swept::sweep` over the whole path (its pieces' sweeps united) and one cut, its workaround gone |
| swept/straight-bevel-gear-cut-by-its-pinion | timeout, –, –, 301.02 | timeout, –, – | – | – | – | over 300 s — timeout by both (#1040) |
| swept/tilted-box-pushed-aslant-through-plate | pass, 3546.370370, 2309.917226, 0.93 | pass, 3546.370370, 2309.917226 | 0.80 | 0.00 | pass, 0.5 s | moved |
| swept/torus-screwed-through-a-tilted-rod | pass, 1460.630002, 791.563222, 18.25 | pass, 1460.630002, 791.563222 | 8.74 | 0.63 | pass, 5.9 s | moved |
| swept/torus-screwed-through-rod | pass, 1460.630002, 791.563222, 5.62 | pass, 1460.630002, 791.563222 | 8.31 | 0.70 | pass, 5.6 s | moved |
| swept/torus-slid-through-rod | pass, 1493.754573, 794.360899, 0.24 | pass, 1493.754573, 794.360899 | 0.51 | 0.01 | pass, 0.5 s | moved |
| swept/torus-turned-across-block | pass, 57.571905, 115.836633, 27.86 | refused, –, – | 20.49 | 0.00 | – | SWEEP_FAIL: Wrong { at: [-2.1140427403615494, -8.419512638189888, -1.0560929666603958], held: false } — the whole sweep judged `Wrong`: T1/T4 |
| swept/two-beads-slid-through-rod | pass, 1486.449867, 787.234904, 1.41 | refused, –, – | 1.13 | 0.00 | – | SWEEP_FAIL: Failed("edge 38 near [17.5, 2.0, 31.0]: faces 54 and 41 (a cylinder and a torus) coincide along it") — the whole sweep refused (`Failed`, two faces coincide): T4 |
| swept/v-bit-engraving-stopped | pass, 5931.622420, 2230.057975, 2.46 | pass, 5931.622420, 2230.057975 | 1.68 | 0.00 | pass, 1.4 s | moved |
| swept/v-wheel-screwed-through-rod | pass, 1554.380962, 812.521503, 7.80 | pass, 1554.380964, 812.521504 | 10.59 | 0.57 | pass, 8.1 s | moved |
| swept/v-wheel-slid-across-block | pass, 1953.811978, 1041.569219, 0.23 | pass, 1953.811978, 1041.569219 | 0.27 | 0.01 | pass, 0.3 s | moved |
| swept/worm-wheel-hobbed-by-its-worm | pass, 34429.349276, 10356.511097, 5.39 | refused, –, – | 0.00 | 0.00 | – | SWEEP_FAIL: Curved { at: [-20.000000000000007, 41.7865466964654, 7.2841094789513265] } — rack's road reads a blank only (`generated_built`): T1/T4 |

