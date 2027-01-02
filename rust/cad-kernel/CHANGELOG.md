# Changelog

What changes in each release of `cad-kernel`. Versions follow [semver](https://semver.org/):
until 1.0 a minor release may break the public API and a patch release never does.

Write each change under **Unreleased** as it lands. `scripts/release-cad-kernel.sh prepare X.Y.Z`
(in geomsolver) turns that section into the release's, and the release's notes are that section.

## Unreleased

- `flat_chord_along`: the piece of a chamfer whose legs are straight lines of the lengths given, from the edge
  to each face, in the section square to the edge, and whose flat is straight between them. `flat_along` gives
  each leg as the distance from the other face. A chamfer wider than its faces hold is refused (#1939).
- A chamfer along a curved face cut off at a plane meets it within the tolerance asked. The edge between the
  two stood up to 1.7 times the body's tolerance off both faces, and `Brep::check` refused the piece (#1940).
- STEP: the curves of a solid grown, shrunk or thickened are fitted within half the tolerance asked where that is
  under 1e-6 mm, its edges' and its turned and swept faces' profiles alike. The file stated 1e-6 or 2e-6
  mm, whatever finer was asked; where no spline is as near, it states what it holds (#2017).
- A round or a chamfer along a spline face runs on over the next only where the two faces are tangent along the
  edge between them. Two meeting at a shallow crease, of less than some 25°, were run over as one (#1941).
- `fillet::hands_on` says where along a straight run a ball leaves the run's own faces for those its crease
  goes on along: where a run's prism and the crease's canal are cut and glued. Unioned, the two were met
  along the circle they are tangent in, and refused or not by where the solid stood (#1980).

## [0.46.1] - 2027-01-02

**Booleans beside a traced edge as quick as in 0.45.2, and more near misses decided.** 0.46.0 took up to eight
times as long over a face cut beside a loose edge. Solids cut a hair beside a pole are measured right, and
surfaces a hair from one another, or from an edge, meet where they were refused.

- A Boolean that cuts a face beside a loose edge checks its pieces' areas only as near as the check needs
  where their edges are traced, as it did along every other edge. 0.46.0 read those as near as a measure, and
  took up to eight times as long over such a Boolean. What is built is the same (#1864).
- A solid cut by a plane that passes a hair beside a pole of a ball, a cone, a horn torus or an ellipsoid
  measures what it holds. Its volume, its faces' areas and their moments could be out by as much as twice,
  with nothing said: half a ball of radius 8 cut 1e-8 off its axis read a whole ball's volume (#1977).
- A ball sunk aslant into its own hollow by 16 to 90 tolerances has its seam and its pole: an edge that
  crosses a surface beside an end where nothing else takes a vertex is cut at the crossing, however near. A
  Boolean closes a loop ending within its tolerance of a pole along it. `Brep::check` refuses an edge whose
  pcurve leaps a period of its surface, so a face closed round a pole its loop does not reach (#1978).
- Two cylinders, two cones or two toruses a hair off one axis, leaning, moved, or of radii or angles a hair
  apart, meet in branches read off what parts them and proved, in a time that does not grow as they near,
  down to where they are one surface. They were traced for up to twenty seconds and more, or refused (#1973).
- What a sweep cuts answers to every name of the tool's face that cuts it, in whichever order the tool's
  members were combined, and a tool of members flush over a part of a side is read as the one prism it is,
  its sheet parted where one of them ends. The first member's name alone was kept, and some orders were
  cut without names (#1979).
- A wall swept straight to several lengths is met wherever one of them is. A sheet parted along its sweep
  left the part a plane crossed whole, where the plane stood past the first length's end, and the split was
  refused (#1979).
- A tool written as a stock cut by a pocket whose boundary has none, a prism cut short, is asked of every
  class of sweep and no longer refused as no pocketed stock (#1979).
- A rolled run or a flat cut down to nothing is refused by name, and no longer handed back as an empty
  piece (#1979).
- A flat along a fitted sheet is fitted in a quarter of the time or less: each of its points is read
  once (#1979).
- A touch of two surfaces a hair past the edge one of them ends at is read over the one whose edge it is. A
  body with a boss leaning 1.9e-4 off square to the edge it crosses was refused when grown, "two of its
  cells joined round an edge" (#1972).
- A meeting whose end is carried to a vertex beside a touch is fitted by a cubic eased onto that vertex. It
  was kept as its trace, and a body it bounds took a minute to build, its neighbours a second (#1972).
- A fill whose own edge runs out while the edge its wall ends at still holds the ball goes on over the face
  beyond that edge, until nothing of it stands in front of the wall: a rib's end whose top's rounds come down to
  the floor, a wall sloping down to a low toe. Refused before, or cut off short. A chamfer's fill refused by a
  face too low for it says the longest leg that face holds (#1969).

## [0.46.0] - 2027-01-01

**Bodies shelled where their bores cross, fills held by the edge of a low wall, and lighter meshes.** The
five of brep-bench's cases 0.45.2 refused, all shells, are built, and the meshes of its cases have 29% fewer
triangles to the same sag.

- `recipe::Use::reach`: a box that ends a `through`, a `half` or an `endless` node beside the nodes it
  names, for a tool closed by what no node has an end for: a prism between two half-spaces.
  **Breaking**: a `Use` has one more field, `None` for what it said before (#1953).
- Two spheres of one radius or nearly, their centres a hair apart, meet in their circle, and what they share
  is read down to where they are one surface. Two of one centre were searched for a meeting to the search's
  limit and refused, and a strip thinner than the tolerance beside the circle was refused as touching along
  no face. `boolean::common`: what two solids share, asked finer where it is refused (#1956).
- `bearing::bearing` measures what two faces share on a torus, on a wall a curve sweeps and on a spline's
  sheet, and proves two such faces apart where they are. Two not known to be one surface nor shown apart
  are refused, and why is said (#1956).
- Two spline sheets swept straight along one way are one surface where they sweep one curve, however
  long each is: a splined shaft and the shorter hub cut by its profile, refused before as coinciding,
  are met, united and cut (#1936). Two curves whose knots differ by a rounding alone are one curve.
- `boolean::SHARED`: how deep, in tolerances, two solids whose common holds nothing may yet share
  material. What a verdict that two solids are disjoint may state (#1936).
- A face on the boundary of two of a body's operands answers to both their names (`FaceOrigin::others`),
  whichever comes first. It had the first's alone, so what was rounded between two members with flush sides
  changed with the order they were written in. Where only a part of a face is flush with the other
  operand's, that part is a face of its own. `Brep::rename_faces` rewrites every name of a face.
  **Breaking**: a `FaceOrigin` is made by `face` or `under`, no longer field by field (#1930).
- `Recipe::meridian`, which combines a solid of revolution's sections in the plane, names a face two
  operands share by both, and parts one shared over a part, as `recipe::build` does. It kept the first
  operand's name alone (#1958).
- `recipe::Endless::ConeGrown`: a cone grown by a length, the points within it of the cone, bounded by
  the material it is kept with: a cone further back, rounded by the ball about the first apex, one
  section turned once (#1896).
- Whether a face of one solid bears on a face of another (`bearing::bearing`): the area they share on
  a plane, a cylinder, a cone or a sphere, and to what, or how they stand instead, how far apart and
  where. A pair not read is refused by what it is (#1895).
- A recipe's body applies its unions, and its cuts, that stand clear of one another and of the body's
  edges in one Boolean, and not in one for each: a plate with a row of 1024 holes is built in 1 s where
  it took 38. What is built is the same, bit for bit. Holes that touch, overlap or cross an edge are cut
  one after another, as they were. Where a solid pinches, and where a loose edge lies on a flat face, is
  asked of the faces at a vertex or an edge and not of every face (#1916).
- A fill where its face is lower than the ball touches it is rolled against the edge the face ends at,
  over as much of the run as that is so, or all of it: a cylinder where the edge runs straight along the
  other face, a torus where it is a rim about the faces' axis, a canal elsewhere. It was refused as larger
  than the face can hold; and along a wall whose top slopes down to a short end it was built, cut off at
  the plane of that top. A ball so held that would stand in another wall behind the edge is refused, that
  wall named. `fillet::beyond_end` takes whether the section is a ball's (#1931).
- A ball such an edge holds may leave it past the run's end and go back onto the face, which is as high
  there as the ball touches it; and the edge of a leaning face holds a ball that would touch that face
  more than its own radius farther up. Both were refused as larger than the face can hold (#1957).
- A ball may be held by two edges at once, one of either face: a low wall's top and the edge of the narrow
  ledge it stands on, straight, round an axis, or over part of a run. It was refused (#1957).

- `Brep::proved_bounds`: a box the whole boundary is proved to lie in, or none where that is not
  proved (a trace along which two surfaces all but touch, whose box is a measured one). What a
  verdict may rest on, where `bounds` is what a cull may (#1888).

- A face bent both ways (a round, a ball, a torus, a spline sheet) is meshed into fewer triangles, to
  the same sag: a disc's round into two fifths as many, a ball into three quarters. Its triangles are
  drawn out along its lesser curvature, and laid at the size the sag allows before any is refined. The
  surface stands no further off the mesh than it did, and beside a ball's pole less far. How a face bends
  is read where it is, so that a spring of many turns is meshed so too (#1907).
- A facet facing against its surface is refined until it is gone. One could be left, and the mesh refused by
  what counts them, where the point put beside it changed nothing of it.

- The mesh of a face that folds back on itself for a few micrometres is no longer refined into the fold
  far below the sag it is made to. The points crowded there, and written as an STL, in single precision,
  the mesh of brep-bench's tumbling Benchy was not closed.
- A face's area and a solid's volume no longer miss a sharp turn an edge makes on a pinched face
  between two of the points it was traced through (up to 2e-3 of the face seen).
- A generated cut whose sheet all but folds is no longer refused for a second patch that is not there.
- A ball whose touch runs off its face across a tangent seam, on to an end where another face cuts the
  run off, rolls on the face beyond to that end and past it: the foot of a rib with a rounded top, where
  the rib comes down lower than the ball's touch. It was refused as larger than the face can hold, or,
  its touch past the seam from end to end, rolled on the face's plane run on past its edge, and took
  what no ball reaches.
- A round whose run goes round from one side of what crosses it to the other (a boss's foot with a rib
  across it) stops at both sides. It was cut to nothing, with no error, or lost the stretch beside each
  end.
- An edge that lies along a face but for a stretch a few tolerances off it is read as lying along it,
  proved in intervals; it was refused with "its search read more boxes than any search may". So the two
  pieces of a foot rolled along a drum and on along the fillet beside it are united (#1872).
- A foot whose run ends on a face too low for its ball, a rib ending all but flush on a barrel with its
  top rounded, is refused by that face and how far it stands off the barrel, where the ball turns back
  over it. It was refused for "no one section joins the run to the piece going on" (#1886).
- A foot whose run ends on a face too low for its ball is never built over that face and back, a piece no
  union takes or one that adds what no ball reaches: it is refused by the face. A run whose contact the
  body does not bear, or of which its ends leave nothing, is refused too; that was `Ok` with a wrong
  piece, or one of no faces (#1906).
- A concave edge's chamfer whose flat reaches past an edge one of its faces ends at is refused by that
  face, the face across the edge and how low the edge stands. It was built, the flat standing in the air
  past the edge (#1915).
- A boss leaning square to an edge of the block it crosses is grown and shrunk. Where the wall its foot
  sweeps touches the boss, at the boss's own seam, their meeting stopped short of the touch and the
  boss was left uncut: it was refused for two cells of the arrangement joined round an edge (#1933).
- A boss leaning a hair off square to the edge it crosses is grown. Its seam leaves the wall its foot
  sweeps by a few tolerances and comes back, and the two crossings were taken for one; it was refused,
  "two of its cells joined round an edge" (#1950).
- A body grown where a plane passes the corner of a blend, the corner already cut off the blend's face,
  is built. It was refused, "a blend and a plane meet … in a curve that could not be traced" (#1950).
- An edge that runs along the side a written wall closes on is written with its pcurve, which says
  which side it is at: the file of a plate's leaning hole, grown, was refused by its own check, a loop
  read a whole turn out (#1933).
- A file's edge along the side a closed spline sheet closes on is no longer read as winding round the
  sheet with no seam (#1933).
- A recipe's `Node::Endless`: a cylinder, a cone or all of space, ended past the box of the nodes it
  is kept with, as `Node::Half` ends a half-space.
- `Node::Half` and `Node::Endless` say what they are ended by as `Node::Through` does, `uses` in place
  of `sources`: nodes, and a motion that puts the set among them, so one may be ended by a node's copy
  that is not itself built before it.
- A solid shelled inward (or shrunk) where bores cross: the bores' broken walls are swept as the bands
  they were cut from. It was refused as walls that could not be traced or do not close, or as a face
  that borders an opening. And with `Join::Sharp`, pipes joined in a cross or a tee, the moved walls
  extended until they meet; one joined with `Join::Round`, open at its ends, is still refused.
  brep-bench's five new cases of these are built.
- A face's thinness and an edge's length (`sliver::slivers`) are read off the curves, not off sixteen
  chords of each: a face 0.19 mm wide beside a 10 mm rim is no longer said to be 640 nm, and one 5 µm
  wide is found wherever round the rim it stands (#1885).
- A recipe a node of which is built from itself is refused by the name of that node's solid. It ran out
  of stack.
- Two faces that meet at a corner of one of them alone are united: a block with a boss leaning across
  one of its edges is grown. It was refused for a meeting "where no edge crosses, in a curve that could
  not be traced" (#1914).

## [0.45.2] - 2026-12-30

**Rounds and chamfers on turned splines, and some speed.** On a GitHub runner the tumbling Benchy takes
103 s where 0.45.1 takes 111, and 3DBenchy 23.7 for 26.3. Some cases use more memory: a spiroid gear
1.0 GB for 0.8.

- A ball or a chamfer rolls on a face turned from a spline or an ellipse, and past its profile's ends;
  it was refused with "has no offset read yet". One larger than the face can hold is refused by name.
  brep-bench's two cases of a fin on a revolved wall, refused before, are built. 3DBenchy's file is not
  the one 0.45.1 writes, byte for byte: the same faces and edges, some points moved by a billionth of a
  millimetre.
- A foot on a spline sheet is told the nearest there is by bounds the sheet keeps of its spans, most
  often with no patch of it read.
- A traced edge's point, and a sheet's foot from a hint, asked again are not read again.
- A sweep's check that a point stays clear over a whole motion reads the body itself only at the poses
  its mesh does not settle.
- A sweep's sheets are fitted four fibres at a time.

## [0.45.1] - 2026-12-29

**Speed.** 3DBenchy takes a fifth less time than on 0.45.0 (20.5 s for 25.2 on one machine, where
0.44.0 takes 15.4) and the tumbling Benchy a tenth less, about what it took on 0.44.0. What is built
is the same: brep-bench's cases write the same STEP files, byte for byte.

- A foot on a spline is told the nearest there is with no search where every part near it stands off;
  what a sheet's feet are proved by is worked out once a sheet.
- A round about a hole or a rim is no longer rolled whole where its contact goes round on another face
  than its crease: it was walked from each of the rim's edges and refused each time.
- A tumbling motion is read faster, and a sweep's check that a point stays clear asks a face's nearest
  point only where its boxes do not tell.

## [0.45.0] - 2026-12-29

**What earlier releases could get wrong without an error**, the main ones. Look again at what was
made with them where one of these fits; each has its entry below.

- 0.44.0: a torus swept by two turns could hold a small flap folded inside it.
- 0.43.0 and 0.44.0: a Boolean on a body read from a file could lose a sliver beside a loose edge.
- 0.23.2 to 0.44.0: `defeature::deleted` could return another valid solid than the one asked for.
- 0.22.0 to 0.44.0: a STEP file written of a solid that was read from STEP could be read by other
  CAD as another solid. Write such files again.
- 0.5.0 to 0.44.0: a chamfered or drafted tool swung or rolled in a plane could cut its leaning
  side straight.
- 0.44.0 and before: an edge that waves evenly could be read, meshed or written as a straight one.
- 0.44.0: a part of an assembly read from STEP could stand in the wrong place, or be dropped; a very
  thin part of a blank could be left whole by a sweep that passes through it; and the volume of a
  solid with a very sharp turn in a face's section could be measured wrong.

**Breaking:** `Kind` and `KernelError` are `#[non_exhaustive]`, `Kind` has a new variant
`Impossible`, and `region::Chart` a new field `near`.

**Speed.** A nearest point is now proved the nearest, which costs time. brep-bench's 705 cases take
477 s where 0.44.0 takes 409 s on the same machine, the typical case 4% longer: 3DBenchy 19 s for 12,
the tumbling Benchy 81 s for 65, tori tumbling through a block about 16 s for 10. A slant-cut or an
elliptic cylinder is grown four to six times faster.

**Everything that changed:**

- The nearest point of a spline curve, and of a swept face's rail, is the
  nearest there is, to 1e-10 of its size: beside a needle in a spline, or near
  the axis of a rail of several turns, another could be given.
- The nearest point of an edge a plane cuts of a thread's flank (a sheet cut's,
  `Curve::inverse` and `query::Located::nearest`) is the nearest there is, to
  1e-10 of its size: near one a point could be read as inside a solid it stands
  outside, by the wrong edge.
- The nearest point of a contact patch a rolled polyhedron leaves, its edges
  rounded or sharp (`Surface::inverse`), is the nearest there is, to 1e-10 of
  its size: one point in five was given another, by up to a ninth of its
  size.
- How deep a sweep buries a point (`swept::member::Swept::deepest`, `buried`)
  is read at the tool's nearest point throughout. It was read on from the part
  of a curved tool the point was last beside: a point a coil passes over was
  read 0.30 deep in a wire 0.2 through.
- The nearest point of a swept section's surface (`blend::Blend::inverse`,
  `Surface::inverse` of one) is the nearest there is, to 1e-10 of its size:
  a third of the points off such a surface were given another, by up to four
  fifths of its size. Such a point takes longer to read, up to some
  milliseconds; one on the surface takes what it did.
- A sweep's cut that runs into the edge of a face posed at an end of the motion
  ends where it leaves that edge. It could end beside there, or on another
  branch of the meeting by the last digit of where it came from, and the sweep
  was then refused.
- Two spline edges crossing on a face away from the origin always cross. The
  crossing was left out now and then, by the last digit of its coordinates,
  and a Boolean of two rounds meeting on one wall was refused.
- An assembly's component carries the uses it is within, one by one
  (`Component::uses`, each an `Occurrence`: its entity and its own name), and
  one its writer named only by its place in a tree (Open CASCADE's
  `=>[0:1:1:2]`) is called by its product.
- A ball wider than the hollow of a face it would touch is refused as
  `Kind::Impossible`: no ball of that radius touches the face.
- A STEP file's curve in a spline face's parameters stays on the sheet beside
  a corner the sheet is collapsed at. Where an edge stood a little off the
  sheet there, the curve ran up to thousands of the sheet's widths off it:
  this kernel read the file as the solid, and Open CASCADE as another one
  (one part of 297,163 mm³ as 644,553, called valid), or as an invalid one.
  Solids read from a STEP file and written again are what it was found on.
  `step_check::verify` now reads every such curve as another reader does,
  against its edge, and refuses a file where one leaves its sheet or its
  edge. Since 0.22.0, the first release that reads STEP: write such files
  again.
- A STEP file states what its curves in its faces' parameters hold where they
  are a read file's own, or joined by chords: some stood up to 1.5e-4 mm off
  their edges in a file stating 2e-6.
- A tapered worm's thread swept over a whole turn is built on its exact
  sheets: where a wall touches the path of a vertex, the touch was cut into
  slivers no face filled, and the sweep was refused.
- A corner of one solid on a plane it shares with the other is one corner
  with the other's there, and the edge between two such is one edge, however
  far within the plane's own reach they were measured apart: a groove's wall
  along the flat a pocket was cut by was refused where the pocket's corner
  stood a micrometre and a half off it.
- An arc starting a hair before its circle's own start is written with its
  curves in the faces' parameters over the span a reader reads the arc by:
  they were a whole turn on, and other CAD read the faces invalid.
- `Brep::reflected` reflects a section carried along a line or a screw (a
  loft, a thread, an elbow) and a face family of lines, arcs or splines: they
  were refused as "a swept section's edge is not reflected yet". A wall a
  tool's own curve or surface sweeps is still refused.
- Two surfaces a hair off touching at a saddle meet in two branches that
  turn away from each other there: each was carried across onto the other,
  and a cube and a torus 20 to 100 tolerances off its sides were refused.
- A thread swept under two turns whose boundary is refused as left open is
  read once more by finer chords along its faces' edges: a slight worm was
  refused that is built so.
- An ellipsoid's face cut aslant is thickened to a sound solid: an edge of its moved face could
  stand well off its corner. What `normal_sweep` returns, and a sheet thickened as one piece,
  are held to `Brep::check` and refused where they fail it.
- A point's foot on a rational sheet beside a pole is on the sheet: it could be
  given past the sheet's far edge, or, on an offset, across the pole on the
  other side, as the points asked before it fell.
- A sweep's coverage takes hits of one height in the order of its steps, however
  many threads share them. No sweep is known to have come out otherwise.
- The search for a second pass of a sweep's envelope through a thin patch of
  the blank reads the one face of the tool it asks about where it can, not
  the tool's whole section: a gear cut by a mill built in half the time.
- The nearest point of an edge (`Located::nearest`, `nearest_feature`) is
  sought within the edge: where its whole curve comes nearest past the edge's
  end, an end was answered even where the edge passes nearer between them.
- A solid whose faces do not quite meet, as a file's do not, measures one
  volume wherever it stands and however it is read: the gaps between its
  faces and their shared edges are closed. One file's part read 4537, 4568
  or 4558 mm³ along x, y or z, and reads 4559 now; moved a metre, a part
  read up to 2.5% off. `props::moments_within` gives beside each moment how
  much of it the gaps can hide.
- A point's foot on a B-spline sheet is proved the nearest, to a billionth
  of the sheet's size: on a sheet folded back over itself, or beside an edge
  shut to a point, a foot on another part of it was given, up to a fifth of
  the sheet's size too far off, and a point lying on its sheet up to a
  thousandth.
- A round and the wall it touches are ordered round their contact though a
  vertex parts it: the next piece was taken for a curve the two cross
  along, and a rim leaning 1e-10 refused.
- The nearest point of a cone's or a torus's face
  (`Located::nearest_feature`, and the signed distance) is sought on both
  sides of the axis: a face trimmed away from its surface's nearest point
  (a spindle torus's lemon) was read at its edges, too far.
- The proved bound on how far a mesh stands from its solid is found for a
  circular edge about a cylinder standing aslant,
  which was left with none: the box such an edge is held in is widened only
  in the parameter it does not yet hold.
- An edge starting a hair outside the sheet it bounds is measured along the
  sheet's border until its foot moves: two pieces of a face cut there
  measured more than the face, and a cut body's parts more than the body.
- A face with a corner on a spline sheet's row collapsed to a point is measured
  across that row, collapsed whole or nearly: its area read up to 1.8% off, the
  feet of its edges leaping along the row.
- A part of the blank thinner than the spacing of the rings a tool's contact
  is read at is cut by a sweep too, or the sweep is refused by name: a lintel
  0.03 mm thick over the block a wheel grooved was left whole.
- A chamfered or drafted tool whose leaning side runs into a straight one
  with no cap between them, swung or rolled in a plane, cuts as it leans:
  its section was read once for both, so the chamfer was cut straight, a
  wrong solid. A tool whose point ended in its blank under a cap was cut
  as if it had no point; it is refused now. In every release from 0.5.0 to
  0.44.0.
- A ball along a path of pieces (`Trajectory::Pieces` of slides, turns and
  screws, each heading off as the last arrives) sweeps the pieces' own
  walls, cylinders, tori and screwed sheets, sewn in the circles they
  share (`Spine::Chain`): it was fitted with one spline sheet over them all.
- A prism or an upright turned tool standing in the blank at both ends of a
  frame's path is admitted to the closed builder: a pin along a spline was
  refused for lying in the blank where it starts.
- A prism's swept region is read where its corners' paths cross at a few
  ten-thousandths of a radian, where a held side meets a contact all but
  straight, and where the motion stops turning for an instant: a bar along
  a spline was refused.
- A wall closed round, a loft's or a face family's, is written to STEP over
  the period its face lies on: a spring's wire had its seam's far side
  written a whole width off its sheet, and `step_check::verify` refuses
  such a file.
- `defeature::deleted` gives the solid asked for or refuses by name. Since
  0.23.2 it could return another, valid, with no error: a small part of the
  solid where the file left an edge off its faces (two faces of 617, 0.3 %
  of the volume), or the solid less a lump bounded by the deleted faces and
  their neighbours alone. A face not asked for that would go whole is now
  refused, and so is an arrangement that does not tell a face's two sides
  apart.
- **0.43.0 and 0.44.0 could silently lose a sliver of a body.** Two of a body's
  own edges side by side between the same two vertices, each bounding other
  faces and nearer one another than either was measured off its faces, were
  taken for one. Any Boolean on such a body, by a tool that touches nothing
  too, was refused or gave back a body that passed `Brep::check` without what
  lay between the two: at most a sliver as wide as the file left the looser
  edge off its faces, along the edge (0.002 of 2 mm³ at 0.01 mm off, 0.044 at
  0.2 mm). They are two now.
- A tool carried a hair off a wall is proven clear of it along its whole path
  at once, however long and near the wall is.
- A body whose edges a file left off their faces is cut across them: the
  cut's lines end where the edge itself crosses, from as far as the edge was
  measured off, and the pieces of a face cut there are held to add up to it.
  A cut nearly along such an edge (a sine under 0.1) is refused by name.
- A traced sheet whose envelope passes the blank in more than one patch
  is given a sheet over each (`Fitted::patches`), laid by station and
  instant, where the cut was refused: a ring rolled past a post cuts its
  groove by one, and leaves the piece above it by another.
- A plane touching a cylinder and leaning a hair off its axis touches it
  along one line: their ellipse, some 1e11 long, was kept as a cut edge
  beside the real one, and the cut refused.
- A plane a hair off square to a cylinder's axis meets it in a circle, not
  an ellipse of two equal half axes: such a rim's round is a torus again.
- The nearest point of a cone, torus, revolution, extrusion or blend under
  an affine map that is no similarity, and of such a map's image of an edge
  with no closed form, is the nearest there is, to 1e-10 of its size: one
  point in seven was given another, up to three times the solid's size
  farther. A point off such a surface takes longer to read, tenths of a
  millisecond where it took hundredths; one on it takes what it did.
- An assembly read from STEP (`step_read::assembly`) stands every component
  where the file does: a placement whose two axes are written the other way
  round stood its part at the inverse place, one with no transformation
  stood it twice, and a component of no solid was dropped without a word.
  A placement written from the assembly to the part, and a shape mapped
  more than once, are read; a component whose product has no shape in the
  file, or that is stated by its quantity, is refused by name.
- A tapered worm's thread swept part of a turn is built where a cut leaves
  the face it meets between two of its points, and where a sliver of a wall
  is buried by less than the tolerance: 3.1 radians, and the radian from 0.3,
  were refused.
- An edge on a plane two solids share crosses a face ending on that plane at
  the face's rim, however far off the plane the edge was itself measured: a
  groove's floor passed a pocket's upright edge by where that stood a
  micrometre off the wall both were drawn on, and the cut was refused.
- An edge whose ball touches past the end of a seam the edge crosses (a wall
  and its corner's round, cut flat just short of the round of their rim) is
  rounded, the ball rolled along the whole smooth edge on the faces it
  touches: it was refused as larger than the wall can hold.
- `Kind::Impossible`: a refusal that shows no such shape exists, said today of
  a round whose ball is wider than its wall; one this kernel could not finish
  is `Failed` still. **Breaking:** `Kind` and `KernelError` are
  `#[non_exhaustive]`: a match on a kind needs an arm for the rest, a pattern
  over an error's fields a `..`, and an error is made by `KernelError::new`.
- `fillet::sheet_run` answers of a side in pieces of one surface too (a drum of
  two flush lengths), not only of a sheet cut into faces: a caller that names
  one piece is told the run built goes on along the others.
- `taken_out` takes rounds out of a solid and closes the hole by the faces
  round them alone, each run on until it meets the next: what `deleted`,
  which meets every face run on with the round it is tangent to, mostly
  refuses. Nets are run on too, rational ones among them. What does not
  close is refused by name, and so is a result that crosses itself, leaves
  a face no area, meets something of the solid on the way, or is the round
  again.
- A section carried along lines and arcs that meet tangent, a bent pipe, is
  built on the plane, cylinder or torus each link is: it was one fitted sheet
  over all of them, so a pipe of five links wrote a STEP file of 26,163
  points, now 35, and no ball rolled at its ends. A wall one plane over the
  whole path is one face; a link along a spline is the only one still fitted.
- An edge closing round a loop that touches one seam of a wall and crosses
  another (a pin's foot, or a hole's mouth, just reaching a wall's rounded
  corner and running over its rounded rim) is rounded: it was refused as larger
  than the faces round it can hold.
- **0.44.0 and before could silently cut a wrong body, or mesh or write one, where an edge comes
  round with an even step along it.** An edge of 16 or 32 waves, its every sixteenth on one line, was
  read as that line: a tool in the open beside a wave came back as material and passed
  `Brep::check`, or the Boolean was refused. A curve its feature defines (`CurveDefinition`) was
  meshed as one chord from four whole waves on; a pcurve of 16 whole waves was written to STEP as a
  straight line. Each is held to its curve's own spans, points and turns now, and so is every place a
  Boolean asks whether an edge lies on a face or along a meeting all the way.
- `CurveDefinition::turning` (0 by default): how far a curve turns as its parameter runs one unit on.
  A definition that comes round on itself answers it, or is read at even steps alone.
- A tool of revolution swept with a tilt is built on `wasm32-unknown-unknown`
  too: a timing line read the system's clock, which that target has none of,
  and trapped the module.
- A net's box across a knot several times over is measured by the spans it
  covers, not by its knots: a box a hair wide across a quintic's joint was
  bounded by both whole patches, and an edge's meeting with a wall halved
  on one was refused ("its search could not settle a box").
- `Distances`: how far a point stands from a solid, and where, proved to
  within a slack whatever surfaces its walls lie on. A wall whose nearest
  point is no closed form was read at the foot a walk ended at, not always
  the nearest. `Feature` and `Nearest`, what it gives, are named at the root.
- A body whose rim a file leaves open by a hair, and closes with an edge that
  long, can be cut. The hair and the rim were taken for one edge, and every
  Boolean of the body was refused, with a tool that touched nothing too (one
  part, its rim 43 mm round and open by 1.6 nm).
- A corner two solids place a micrometre or two apart on the same three
  walls is one corner where the walls cross steeply, whether or not one is a
  plane both share, and two edges between joined corners that run no farther
  apart than those were are one: a groove's round end drawn tangent to a
  pocket's side was refused at some turns.
- A tapered worm whose flank's contact touches its crest edge within the
  ring cuts its face gear: the contact is carried whole past the instant it
  parts there, and handed over to its two halves where they stand apart. The
  spiroid of 33 teeth was refused ("a piece of the contact within the blank's
  reach is not followed over its life"), and so was one with a contact
  closed on itself within the ring.
- A line read against a B-spline sheet two of whose knots stand a rounding
  apart is read: `Located`'s rays ran for ever on one.
- A round beside a seam crossing its edge's footprint, on an edge that ends a
  little short of that seam (a rib's foot by a wall's rounded corner), is built:
  its piece was carried on past the seam to be cut off, and refused.
- A Boolean no longer splits a body's edge at a corner of the same body that
  stands clear of it, where a file left that corner loose by more than the
  gap. The body was left touching itself along a line, and refused at export
  after any Boolean, with a tool that touched nothing too.
- A sector leaned across the line its blank's own wall starts at is patterned: its sides met that line
  at two heights, and it was refused ("a vertex of the far side is … from every near one turned"). A
  wall so parted inside a sector is one face of the whole, not a piece to each copy.
- A point on the offset of a B-spline sheet is read there where another part of
  the sheet is nearer it: its foot was found from the sheet's nearest, whose
  own offset the point is off, for 395 of 960 points by crumpled sheets.
- A face of an ellipse swept along a line, or of a spline or an ellipse
  turned about an axis, is moved along its normal, whole or cut aslant:
  thickened, grown, shrunk and shelled, where all but a whole elliptic
  cylinder was refused.
- A cutter of revolutions with a hole or a groove beside its axis is
  sectioned whole by each half-plane (`Sectioned::of_boundary`): the
  hole's wall was read where the half-plane comes out of it and not
  where it goes in, and a cutter solid at its axis was left open along
  it. One face left alone was a panic, "index out of bounds"; a section
  that does not close is now refused by name.
  `region::Chart` has a new field, `near`: the side of its line it reads.
- A contact of a swept cutter that the cutter itself removes at another
  instant is passed over, where it was taken for a patch of the envelope
  needing a sheet: a ring with a hole bored through it, rolled past a
  post, is cut.
- An upright mill's smooth toolpath that comes back over itself is cut: an
  arc whose end stands over its start (radius 4 by 270° under a mill of
  radius 3), a path crossing its own way in, a loop run on past where it
  began. They were refused as `Wrong`, or left to a slower road that ran out
  of its budget, though the same moves cut one at a time.
- A pattern's sector is meshed as any solid is where a facet beside one of its
  edges faces against its surface, or an edge's chord sags across a face: the
  chord is halved, on both the sector's sides where it is on one. It was left
  as first sampled, and `Mesh::turned` counted the facets, once a copy.
- A swept cut's sheet held to a tolerance is refined past the fourth time while
  each round at least halves the contacts it misses: one a contact and 0.13 µm
  from its bar was refused.
- A swept cut's sheet whose own edge dips into the blank is laid wider whether
  or not a contact is found past the dip. It was left as a slit in the blank,
  and the next sheet refused for two faces coinciding along an edge.
- A swept cut's sheet whose margin leaps to another contact right beside the
  blank is laid with its rows leaned clear of the leap, as one whose rows a
  leap stops in the blank is: the fit ran through the leap and was refused as
  folded.
- An edge closing round a loop is rounded where the ball passes on and off a
  round that closes on itself (a plate's rim beside the filled foot of a post
  standing on it): it was refused as running into a sharp edge. A ball rolled
  on a sheet that closes on itself reads it round itself, where it read it run
  on along its tangents from the line it is joined along.
- A lowered round or chamfer whose rolled pieces do not join its others says
  which it is, by its radius and where it stands, and that it is not built yet,
  before "two pieces joined at a section share no face there".
- A face family whose last section is its first is a ring with no caps. Its
  caps were built lying on each other, a cut of no thickness through the
  solid. One whose section comes back turned is refused, saying so.
- Where a file's loose edges come together, a cut is walked round their corner
  in order, and a side ending short of the point its face narrows to is joined
  to its own end of it.
- A loose edge says a gap `Brep::check` never reads past: measured from other
  seeds, it was refused by 7e-12 of 5.4e-3 on a body a Boolean built right.
- A thread is cut by a plane through its axis however many turns it has: of
  sixteen or more, started on the plane, it was refused, one of its edges read
  at even places that all stood on the plane and taken to lie in it. Whether an
  edge lies on a surface is read at places its own degree says are enough.
- `swept::subtraction::Found::cutters` builds a planar sweep's cutters, and two
  slabs' cutters meet in one curve: each fitted the rim they share for itself,
  and the two stood up to the fit's bar (1e-4 mm) off each other.
- A drafted tool's side that is a cone is cut as the cone where the blank's
  edge trims it too, not only where it goes all the way round: fitted there,
  it crossed a rim of the blank it ran along, and the cut was refused.
- A body is cut through its own seam where a file left that off the faces either
  side of it, a mirrored part in its plane of symmetry: the seam is the cut's
  line there, and edges ending off a vertex on the cut meet it at the vertex.
  They were refused.
- An edge where an offset spline sheet meets another surface stays on both
  where it crosses a knot of the sheet: it was left up to a thousand
  tolerances off (1.1e-5 mm at a tolerance of 1e-8), and said nothing of it.
- A ball or a cone's tip a few tolerances through a flat face is united, cut
  and kept in common (#711). It was refused, "two of its cells joined round an
  edge": the ring it leaves the face in was read past its far side, missed
  where the ball's seam crosses it, or taken the wrong way round. The
  inner side of a torus as far through a face, or past an edge, is cut as well:
  it was refused, "a torus's pieces do not close", its seam read crossing the
  face to either side of where the two touch.
- The side of a drafted ellipse, or of any smooth closed curve drafted, is
  moved along its normal too, whole or cut aslant, and an extruded one's wall
  is drafted (`draft::drafted`): both were refused. A plane leaning across
  such a side cuts it in an exact curve.
- A curve's wall moved past a bend too short for 512 samples to see is
  refused, drafted or straight: it was built folded, and called valid.
- A ball swept along a path that ends where it set out, heading as it set
  out, is a ring with no ends (`canal::tube`, `Node::Canal`): it was refused
  as a path that comes back within the ball's diameter of itself. A chain of
  slides and turns that closes in a plane is one too.
- A ring's wall says how sharply it turns. It read its size off its four
  corners, which are one point on a ring, so whatever cut it was traced at
  the finest step there is: a groove milled round a closed curve took 11 s
  to cut from its plate, and takes 1.
- A solid with an edge that is one point in space and a bent curve in its face's
  parameters is measured right: `props::volume`, and the area and moments,
  left that curve out.
- A solid on fitted faces is swept along a line, where each of its faces looks
  along the slide, against it or square to it all over: its boundary is taken
  apart at its silhouette and closed by walls along the slide, with nothing
  intersected. It was refused, or left to a road that did not build it. A face
  the silhouette crosses, and a gap the slide would close, are refused by name.
- Two solids sharing a plane and a wall are joined where an edge a file left
  loose, in that plane, ends just past the wall or beside its corner. They
  were refused: "a plane's pieces do not close".
- A cone turned about a line square to its own axis is built: its contact folds
  back twice inside the face, and one fold was missed and the other cut a
  little off it. One with a point, in contact by its point, is built too. A
  turned cone or cylinder that is refused names a point on it, where the point
  was not a number.
- `props::volume` and `props::area` are right where a face's section runs or
  turns nearly all at once. Such a section was read by a set rule that stepped
  over it: a prism 20 mm tall over a rational conic was measured 8e-6 off at
  weight 30, 0.4% at 100 and 30% at 1,000, and a ring of one too, the solids
  themselves right. A solid of sharp rational splines measured before is worth
  measuring again.
- A rational spline sheet's face as sharp between its knots, and a sheet
  standing off one, are measured right too: a prism's side given so was 30% off
  at weight 1,000, 9e-4 at 100 and 1.1e-5 at 30.
- A flat end mill plunged and then fed down a ramp cuts what it passes over:
  at 1° the cut was refused after a long search, or not answered at all, and
  at 5° it took half a minute. The round wall of the plunge and the oblique
  one of the ramp meet in two plane sections, now given in closed form, as
  any two cylinders between the same two parallel planes are.
- A plane touching a cylinder sheared far along its axis, as the side of a
  bull-nose mill's plunge touches the wall of its ramp down 0.001°, touches it
  in one line; the Boolean panicked, a vertex laid at 1e17.
- Two moves of a mill a tenth of a degree apart are cut one after the other: a
  ball-end mill turning that little between two level slides, and a flat end
  mill fed that gently down and up again, were refused at 0.12° and under
  ("pieces do not close").
- An edge of one solid laid along a face of another states how far it stands
  off that face. Where that was more than the tolerance the solid was built
  and failed `Brep::check`.
- `boolean::combined_written` refused is asked once more, to a quarter of the
  tolerance, unless an operand is a loose one: two walls
  from under one to a few micrometres apart, nearer than one step told apart and
  farther than another, were refused as "a plane's pieces do not close". What
  builds at the first asking is as it was; a refusal takes longer to say.
- A bull-nose or ball mill's arc no wider than the tool is cut: any upright
  arc of a radius up to the mill's own, by any angle. It was refused as
  `Curved`, alone or in a path. A flat mill's is built in hundredths of a
  second by the same closed form.
- Every sine, power, `hypot` and other elementary function is the crate's own,
  as the README says: some two hundred calls were still the platform's, whose
  last digit is the processor's. Last digits of what is built may move.
- Two sheets a screw sweeps that share a path at their ends are given it on the
  ends: at one roll in six or so it was laid up to 6e-11 beside them.
- `query::thickest`: how thick a solid is where it is thickest, the diameter of
  the largest ball found in it.
- A sheet's meeting with a wall of no closed form, posed at an end of the
  motion, runs on to the sheet's edge: its last point, on the edge, was taken
  for a jump and dropped, so the meeting stopped short and cut nothing. A
  twisted duct turned about an axis is built in more of its places.
- A tool turned about an axis has each sheet cut exactly where its contact runs
  along the motion. Such a point midway between two samples was missed, and one
  found was cut at the sample beside it, so a sheet ran on through its cusp.
- The meeting of the sheet an edge sweeps with a wall that ends on that edge
  starts on the edge: it could start 3e-4 mm off it, with the tool placed
  square to the axes, and the sweep was refused.
- A curve that waves about another, or across a surface, and stands on it at
  every even step it is asked at, is read where it leaves it: a wall waving
  across a block's edge, a rim waving about a bore and a sheet's side rippling
  across a plane were refused, and of two crossings of a line by a curve dipping
  to it between them (`query::crossings_in`) one was lost.
- A meeting of two surfaces no cubic follows is carried as its own trace, on
  both surfaces wherever it is read. The nearest fit was given instead, off
  them by up to millimetres, and nothing said so. Where the two all but touch
  the trace is on both too: it was left up to 2e-7 off.
  A trace of an offset sheet that folds over itself is read on the layer it
  runs on, not from the sheet's nearest foot.
- A twisted duct turned a little about an axis is built, a turn of 5 degrees
  as one of 40: a sheet's meeting with the wall it leaves missed the corner it
  starts at and swung a tenth of a millimetre aside.
- A torus swept by two turns is no longer returned with part of a face folded
  inside the solid. Of 119 random such sweeps 56 were built, and five of them
  held such a flap, 2.6e-4 to 4.9e-3 deep where the tolerance is about 1e-5
  (0.44.0 builds the same five): `check` passed them, and their volumes were
  right to 2e-6. Two are now built rightly, and the other three refused, with
  one more whose flap was four tolerances deep. Such a sweep's faces are read
  against the moving torus along their folds before it is returned.
- A whole torus swept by two turns is built in more places: where two or more
  instants touch one of its meridians whole, and where its boundary folds
  through a swallowtail point beside one or inside the solid. Of 119 random
  such sweeps 68 build; the rest are refused by name.
- Two faces handed the same spline edge are sewn along it as given, however
  short it is beside another edge.
- A ball rolls past the end of a rational sheet on the sheet run on along its
  tangents, as past any other's, and such a sheet cuts a piece off: past an
  arc's end the piece was laid up to 0.2 mm off the wall.
- A ball rolls on a face family's wall over an arc (a loft of arcs, a turbine
  blade's airfoil): the wall is put on its own exact rational net, as one over a
  line or a spline was.
- A ball rolls, and a flat is cut, round a face family's wall closed on itself (a
  loft of whole circles: its rim, its foot on a plate or a drum) and round any
  B-spline sheet that closes on itself with no crease: the sheet goes round as a
  cylinder does, cut along the line it is joined to itself. A round crossing that
  line without going round the sheet is refused by name.
- A flat against a sheet is cut on the sheet run on along its tangents wherever
  a leg stands past its edge, not only at the run's ends: a rim whose wall leans
  in and bends along it had a flat 1e-6 off its fit, and was refused.
- A tapered worm's thread is built over more of its rolls: where a wall's
  fold crosses its rail the two and the cut that leaves there have one
  corner, where each was solved by itself and they stood up to 1e-5 apart.
  2.5 and 3.5 radians, and 2 to 6, were refused. And over more again: a cut
  whose next point no solve settles on is taken by a shorter step, where it
  was ended or passed onto another of the wall's curves, and one that holds
  to the wall's own face at the end of the roll is run to its rim. 4, 5, 5.6
  and 6.2 radians, and 0.1 to 0.7, 1.7 to 4.4 and 3.3 to 6.2, were refused;
  1.51 to 3.81 still is.
- The lemon of a torus whose tube is wider than its middle circle does not
  meet a cylinder, or another torus, touching it round a meridian anywhere
  beside that: it was given its outer sheet's crossing, points up to twice
  the middle circle's radius off it.

## [0.44.0] - 2026-12-26

- A point's foot on a face family's wall is walked on with the wall's
  curvature where sixty steps do not settle it: near the wall's centre of
  curvature the walk stopped 5e-4 of the radius short, nine tenths of the
  way there.
- Two parallel edges a hair apart that leave one merged vertex are ordered
  round it by the side each stands on: read each from its own end they tied,
  and "a plane's pieces do not close".
- A vertex cuts an edge standing as near it as the vertex's own edges were
  measured off their faces: a pocket's corner a micrometre and a half off a
  groove's line was passed by, and their cut refused.
- A traced meeting with a sheet on either side (an extrusion, a
  revolution, a blend, a family's wall, a net, an offset) is enclosed with
  a proof, as one of two analytic surfaces is: a search through it was
  read by the trace's own error bound, measured. So is a piece of any
  trace a rounding or two long.
- A rational spline, curve or net, is enclosed as closely across a knot
  as many times over as its degree as beside it, where it is smooth there
  (an ellipse's quarters): its rate held values no point near it has.
- The proved bound on how far a mesh stands from its solid covers the
  strips between a face's edges and the chords they are sampled by, and a
  gap no two solids' faces are nearer than is proved from it
  (`apart::faces_gap`, not yet on the public surface).
- A STEP file's edge along a closed spline whose vertices stand either side
  of the point the spline closes at, or both a hair before it, is read as
  the stretch through that point: it was refused as running against its
  curve.
- A chamfer along a fitted sheet's edge, a helical tooth's end, is made in
  seconds where it took minutes, and ends where its face does: it ran on
  over the faces cut from the same sheet.
- A face gear hobbed by a tapered worm is cut where one point of a contact
  curve was lost between two instants tracked: a worm offset 29 mm was
  refused ("a contact curve's points lost between two stations").
- A tool swept in its own plane cuts the same region wherever it stands: a
  gear with slight undercut, 40 mm from the world's origin, was refused as
  folding back on itself, where at the origin it was built.
- `swept::shell::sweep` (hidden) builds a general solid's tumble whichever
  way the last digits of its source fall: a library's sine was enough to
  leave trims open, or a trim of no length standing as a face. A search
  that starts a rounding past the end of its range starts on the end, one
  at the rounding of what it reads is done, and a sheet that creases on
  the edge of its face is swept as the face has it.
- Exact faces tangent beside an edge that lies off one of them by the
  tolerance are ordered round it by where they stand: a ball-end mill's
  pass crossing the last one beside a joint of its moves was refused.
- An edge crossing a surface a hair from its own end, where the end is not
  on both of its faces' meetings with it, is cut at the crossing: a ball-end
  mill's slide refused where it crossed the last one's wall beside a corner.
- A Boolean of many small cuts takes about half the time: 270 poses of one
  tool cut from a blank in 3.3 s, where it took 6.0.
- A point on a B-spline sheet beside a corner it all but folds at is read
  there: Newton's method came to it and never settled, and a foot elsewhere
  on the sheet was given, one 10.7 mm off. A face gear hobbed by a worm of
  25° flanks is cut, where it was refused.
- The meter counts a curve's crossings of a surface as measured where the
  surface's enclosure was measured (the wall a tool leaves where it touches
  its own motion): they were counted proved, by the curve's alone.
- A Boolean whose faces' meetings are traced gives the same bits on one core,
  and in WebAssembly, as on several.
- A rack's sheet is laid as far up its flank as the blank reaches, however thin
  the blank is there: a flange between the heights the blank was asked at was
  refused, and a hoop standing off a gear's rim was left whole where the rack
  should have cut it, with nothing said.
- A tool slid, turned or screwed through a blank is cut wherever the blank
  reaches it, however thin the blank is along the tool's path: a wall thinner
  than a 360th of a slide, or a degree of a turn, was left whole.
- A point near an edge that bends one way and then the other is placed on
  its right side: a bar sawn aslant read points up to 0.03 of its radius
  inside it as outside, and a ball smaller than that, standing there, was
  left out of a cut or counted over in a union, with no refusal. So in every
  release before this one.
- `Brep::placed` moves a solid by a rigid motion, or reflects it where the
  motion does; `Rigid::reflects` says which.
- A solid with a wall that runs more than a turn about its axis (what a bar
  screwed round a rod leaves of its side) is read inside and outside on every
  turn of it. One turn alone was read, so `solid_place`, `face_place` and the
  signed distance took points of the solid for points outside it, and a later
  Boolean could leave a pocket uncut or a union with material twice, with no
  error, or refuse the cut. So in every release before this one.
- A sweep whose envelope passes the blank a second time in a thin patch is
  refused, however fast the patch's contacts run through the roll: it was
  built without what lies past the patch. Where those contacts are the first
  patch's, run on past an edge of the sheet that dips into the blank, the
  sheet is laid wider and holds them.
- A ball rolled along a whole crease reads a side in pieces of one plane as one
  face: a boss's foot, or a hole's mouth, over the line between two flush blocks
  beside a rounded edge is built, where it was refused.
- A convex round whose ball is wider than the wall behind its edge is refused
  by that wall, with its place and thickness, where it was said to "roll off
  its offsets' meeting".
- A round is the same wherever its solid stands: how near a run's end is
  taken to stand in its ball's section was read by its distance from the
  origin, and a rim rounded to its corner's own radius, its top a degree
  off level, was refused ten metres off.
- A file's sliver of a face, two loose edges between the same two vertices, keeps its two sides
  through a cut of the body: they were merged as one edge, and every cut refused.
- A STEP file whose spline sheet collapses to a pole only within its own
  tolerance (1e-5) can be cut, joined and written again: it was read, then
  refused as soon as a body was made of it ("off it, at 1/8 of its
  degenerate"). One standing farther off than the file's stated uncertainty
  is refused as it is read.
- A point lying on a wall that folds back beside itself has its foot there:
  it could be up to 0.05 mm off, on the other layer, its normal turned
  about, and the check of a built sweep refused a solid that was right.
- A STEP file whose edge runs the wrong way round its curve, over the edges it
  should close a face's boundary with, is refused: half a ball was read as
  the whole ball so, a frustum as its whole cone and a torus as a solid of
  no volume.

## [0.43.0] - 2026-12-25

- A STEP file's part carries curves beside its solid, a score or a bend
  line: named, trimmed, and checked in the file as it is written.
- The sheet a turned or screwed tool cuts is laid on a finer grid, and fitted
  apart either side of a corner's fan: the volumes of turned bars, wheels and
  cutters stand within 1e-6 of their closed forms at the default tolerance,
  where they were 4e-6 to 1e-4 off (a drafted bar screwed across its crease
  4.4e-6, where it was 1.7e-5).
- A plane a hair off a cylinder's axis (1e-11 to 1e-9) meets it in two lines
  leaning as it does: read as an ellipse thousands of kilometres long and more, the cut
  was refused, or beside a touch a few millionths of its volume out.
- A face family's flat wall that narrows to a point closes at that point,
  with no edge of no length: a pyramid, a roof or a square blended into a
  circle is cut, joined and met by other solids, where it was refused
  ("a plane has a hole of no curve").
- A face family whose section closes on a line (a roof, along its ridge)
  ends in one edge there: it was given an end face of no area, and written
  to STEP so. A section closed in a way that is no one edge is refused by
  name.
- Two walls that cross in two lines, an operand's own edge beside each,
  meet on both edges: only the first was taken for their meeting, and "a
  shell of the arrangement is kept on one side of a plane and dropped on
  another".
- An edge measured off its own faces and crossed steeply a micrometre
  from its end is crossed there, as every edge beside it is, and not at
  the end: "a plane's pieces do not close".
- An edge bounding a face taken for one surface with its own says how far
  off that face it stands: the solid failed its own check.
- A point's foot on a sheet's offset is a foot: Newton's method that ran
  out of steps gave where it stood, and a round's spine through such a
  point folded back on itself.
- Two rounds whose rims end at one corner, each leaving it along the
  other's wall, meet there at any radius: a root read a hair along one
  rim was taken to the corner on that rim alone.
- The mitre of two rounds tangent to one ledge ends at the corner where
  their feet cross: it stopped short of it, and their union was refused.
- Two faces' pieces round the same edges, apart by less than those were
  merged at, are one piece: a face lapping by a micrometre the line a
  round leaves it along was refused.
- A piece every point of which lies within the tolerance of a face it is
  no part of is placed by the side of it it stands on.
- A refused Boolean's operands are written (`swept::dump`) where a face
  is a sheet's offset.
- A solid walled by spline sheets that meet along sharp edges is shrunk,
  hollowed and shelled, each wall swept as a slab run on past its edges:
  a hull's inside was refused.
- A round that ends on a sheet's offset is cut off at it, and two offsets
  of one sheet as far off it are one surface.
- A round between two faces with no names is no longer taken to end on
  one of its own sides.
- The round of a smooth crease gives the Booleans where its canal crosses
  a side's surface again past the face: the transom's plane beyond a
  hull's corner was searched, and refused.
- A body grown, shrunk or hollowed by a recipe's node is made once however
  many bodies are built on it.
- A solid with a vertex standing off its curve by the gap its edge records is
  still valid once moved: the gap, read again after its coordinates rounded,
  was refused where it came out a rounding more.
- Two rounds that meet beside a curve they touch along are refused in half the
  time or less: where a branch crosses the touch is sought once a point, not
  once each way from it, and a union refused before it read its operation is
  not made again as a common. No result changes.
- `step::write_coloured`: one solid's STEP file in a colour, styled as a
  coloured part of an assembly is; with no colour, `write_stating`'s file.
- A meeting many edges are read against is sampled once in an arrangement,
  not once an edge, and a ruled wall's point and rates are read quicker: a
  hypoid gear's tooth space is cut in about an eighth less time, the same
  solid to the last digit.
- A meeting that comes to a sheet's fold ends at the vertex an edge has
  there, not up to a step short of it: a hypoid gear's tooth space is cut
  in one arrangement again, not three.
- An edge on a face that comes to a fold of its sheet is written to STEP with
  its pcurves in both its faces: OCCT read a member swept by a tumbling torus
  0.1% too large, taking the sheet's other leaf for its edges.
- A round along a concave crease that runs on across seams is refused where a
  face of its side ends under the ball between the crease's ends (a pocket in
  the wall beside a boss's foot). It was built as if the face were whole.
- A round along a crease that closes on itself is built where the ball touches
  other faces than the crease runs along (a pin's foot beside a housing's
  corner), and one whose ball runs off the body there is refused. Both were
  built up to 4% off in volume, with nothing said. A convex rim whose ball
  passes over a hole in its side is still built, as the rim rounded and then
  bored.
- A lowered region's two runs either side of one shorter than they are deep are
  unioned where they cross, not glued twice over.
- A traced meeting's end is not moved to a point a search laid beside it: a
  block touching a saddle at its pass was refused at a tolerance of 1e-4.
- A hypoid gear's tooth space is cut again, and faster: a foot on a face
  family's wall is no longer left at a corner of its domain while the wall
  comes nearer along an edge, and a face read at many points near its edges
  has its outline drawn once to each fineness, not once a point.
- A blank turned about an axis with a seam given all but along it is read
  in one half-plane: a gear turned about x was refused, its profile's
  edge of no length.
- A branch of two walls' crossing carried on to its corner is solved to
  their meeting where they barely cross, and left as it was traced where
  they do not carry it: a tumbling prism's was laid through 94 million
  points and asked for 38 GB.
- A contact curve's fold is followed to where it leaves the curve, where
  the curve runs nearly along its own instant: a spiroid worm of a small
  taper was refused there ("the fold of a contact curve not followed").
- A tapered worm cuts a face gear at more numbers than one worm's: a
  contact that runs over the worm's end within the ring is followed on over
  the corner of its tooth, a stretch of its edge is read against the ring all
  along, and a wall begun where a fold enters it begins there to the
  rounding. Tapers of 2.5 and 6.5 degrees, a ring of 42 to 50 and a thread
  angle of 25 were each refused. So were teeth cut to points, neighbouring
  spaces running into one another: they are cut a sector at a time.
- A generating sweep's fold (row E3) is read in closed form at each
  contact, not by differences of its neighbours' contacts: the same
  admissions, and a contact whose neighbour could not be read is asked too.
- A constant twist's fold (row S3) and the folds a contact's stretches are
  cut clear of are read in closed form too, at the point, not off the
  polyline either side of it.
- A groove tangent to a clipped pocket's round end, or coaxial with it, is
  cut at nearly every rounding of its drawing: a plane or a parallel
  cylinder within eight tolerances of tangent to a wall touches it, as the
  wall's rim reads it, and an edge off its own face by its tolerance is
  read off it as far where faces meet and where edges are one.
- A trace ends at a spindle torus's pole, a lemon's tip, as it does at a
  cone's apex: a lemon with its axis on a rod's wall was refused.
- Two lemons tip to tip whose sheets cross within a degree of a touch are
  read as crossing: they were read as touching there alone, and their
  common part lost. Tips off a touch by more than about 1e-9 of an angle
  may be refused as nearly touching, where they were read as a touch.
- A meeting marched from beside a touch goes on past it: its first step
  could land behind its start, and the branch was called closed and
  ended short. A half turn of a band in common with a rolled round was
  refused, "kept on one side of a plane and dropped on another".
- The round of a smooth crease gives the Booleans its contact with each
  sheet it runs along, as it did with each plane and quadric: a rim round
  a hull's walls was refused.
- `Located::patch_gap`: how far a face is at least, read tile by tile: a
  wall bending round a hull is within no box of the size of the hull.
- A round whose ball touches other faces of a smooth side than its crease
  runs along is built: a boss's foot beside a housing's rounded corner,
  under its rounded rim, was refused, or rolled on the wall's plane past
  its edge and 0.8% too large.
- A round whose crease runs up a tangent seam to a corner of four faces
  meeting tangent, and on along another of them, is built: a boss's foot in
  line with the edge of a housing's wall was refused.
- A copy of a boundary shares what is kept of it (its nets, the balls
  rolled along its creases) until either is changed, and a ball is rolled
  along a whole smooth crease once however many runs of it are asked.
- A boundary written (`swept::dump::write`) keeps the meetings it gives,
  that its shell is certified, and the parameters of a trace carried from
  another, which was refused.
- A plane leaning a few 1e-12 off a cylinder's axis meets it in two
  lines, not in an ellipse 1e13 long.
- A crease between two rounds that comes to nothing where they turn
  tangent is rolled its whole length: it was refused at that point.
- A lowered chain whose runs cross with no corner's ball between them is
  unioned where they cross, not glued twice over what they share.
- A corner's ball on a sheet no closed form is of is read off the body
  the runs are rolled along (`recipe::Corner` with no `faces`).
- A point's foot on a net or a family's wall asked again bit for bit is
  the one found, with no search.
- A face's box is its edges' and its surface's enclosures and nothing
  sampled, so a flat face is boxed exactly and pairs with no face it
  comes nowhere near.
- `recipe::plan::reads` lists what a lowered region reads: its pieces'
  nodes and the terms of the body it rolls a ball against.
- A run's stretch of a whole smooth crease (`recipe::Whole`) is cut
  about its own ends where a cut's plane, run on, passes through the run
  elsewhere: a boss's root over a tangent seam, each side's run nearly
  half the circle, lost the round beside its other end.
- A round's piece gives the Booleans its contact with a sheet too, where
  the contact lies on the sheet all along: the search for places a canal
  touches the sheet it rolls on ran for minutes.
- A solid standing on a face whose neighbours are tangent to it only to the
  rounding of what they are drawn through (a boss on a lobe of a blended
  outline kept to five decimals) is combined: it was refused.
- A traced meeting one smooth cubic is left off is fitted piece by piece
  between the knots where either surface's curvature jumps.
- A flat root beside its edge's own end is that end, where a face of the
  edge's solid on the surface met has it for a corner.
- A face put on its own net is not measured where its boundary runs in
  the net's parameters just where it did (five seconds a wall of a hull),
  and a ray reads a rational net of many spans span by span.
- `query::Located::last_crossed`: where a ray last crosses a solid's
  boundary within a reach, in one reading.
- A sheet whose two sides leave a corner along one another, crossed within
  the tolerance of both, is split: "a bspline's pieces do not close". The
  spiroid's worm parted at one turn of its phase was refused for it.
- A refused Boolean's operands, the meetings they give among them, are
  written where `Context::dumping_to` says a failed build is, and made
  again alone by the example `boolean_replay`.
- A face family's wall over a B-spline is read on the poles its span
  holds, to the same bits, and the grid a foot is sought from is kept in
  the wall: a wall of 172 poles made a spline of them all at each point.
- A curve or a sheet cut a rounding off a knot is cut at that knot: it
  was left a span of no length at its end, where the search for a
  point's foot stood still, and a Boolean missed an edge ending on a
  round's contact ("a plane's pieces do not close").
- A root an edge meets a face at flatly is left at a crossing found
  beside the edge there, not moved onto another of the edge's cuts: two
  rounds crossing 1.6e-5 from the corner their walls make were refused.
- A corner of one operand standing on an edge of the other, its own edges
  each touching one of the two faces there, is where that edge is cut: a
  crossing read 1.8e-5 beside it was kept too, and the Boolean refused.
- A meeting traced again from a seed a shallow angle leaves off it is
  dropped where it lies on the curve already found.
- `fillet::rolls_cut`: a run a face cuts off at both its ends is one
  canal carried on past each and cut off about it, where the run's own
  construction is refused (a face meeting it at a few degrees).
- A round's run ending on a spline wall or a sheet is cut off by that
  sheet, where a convex one was cut off by a plane past it.
- A ball rolls past a sheet's patch on the sheet run on along its
  tangents, and a face family's wall is read past its patch on its own
  net run on so, as each is cut there.
- A smooth crease cut off by a face at an end rolls its ball on past the
  end against each side's smooth surface: where a contact crosses a
  tangent seam of its face into another, the ball goes on against that
  face, each such stretch a strip of its own and the crease carried on in
  pieces to the cap. A band's ramp cut off by a cylinder at a few degrees,
  1.2 short of its knuckle into the bow, was rounded with the ball on the
  ramp's plane run on past the knuckle.
- Rolled on past a cut end, a smooth crease's ball stops where its whole
  section lies past the cut, as a plain run's does, no farther than `4 r`
  over the sine: rolled that far always, it overshot a crease turning back
  across the cut, taking the next run's round off, or ended on a carrier's
  cylinder curving back across it, the cut refused.
- A recipe's run along a whole smooth crease (`Whole`) that ends where a
  face cuts the crease off keeps the canal on past the vertex to its cap:
  its box, grown by the piece's reach alone, left out the round a cut at a
  few degrees leaves standing tens of radii on.
- `fit::on_nets` is read once of a B-rep and kept in it (forgotten when the
  B-rep is changed in place, empty in a clone): a body rounded run by run
  asked it of every run, each time measuring its family walls' areas. The
  Boolean asks whether what it was handed is the solid itself, not whether
  it came back borrowed. `fit::on_nets` is public.
- A face family's wall whose edge is a line, or a spline over its whole
  span, is written to STEP on its own net: the edge's knots and poles
  along it, each piece's quintic in Bernstein form across, exact where it
  was fitted. A hull lofted through waterline splines was refused, its
  net fitted no nearer than 3e-6 mm across the rails' knots.
  `step::family_net` is public.
- A face family's wall over a line or a whole spline is rounded: a ball
  rolls on it as on its own net (exactly the wall), and a Boolean puts
  the wall on that net beside an operand with a B-spline face, so the
  round's piece and the wall are one surface. A boat lofted as a family
  was refused at `roll` (no offset read on the family) and then at the
  cut (the piece touching the family along no face of either); rounded
  at its stem and transom's corner it is now the boat sewn from those
  nets rounded so, to 1e-9.
- A recipe's rolled node can be `whole` (`recipe::Whole`): the ball
  rolled along the whole smooth crease of its run — cut off by a face at
  an end, or closing round a loop — and of that one canal the run's
  stretch, kept within the box its edges stand in and cut at the
  `Whole`'s cuts. `fillet::rolls_on` now answers the crease's ends and
  whether it is whole (it answered nothing for such a crease). A slanted
  block's rim rounded in Solvent was refused, every run's ball reaching
  past its seams.
- A ball rolled on across seams along a smooth crease whose side comes
  back onto a face it left builds a strip of that face for each stretch
  (it was refused as going back onto a face it left), and what cuts the
  crease off at an end is cut within a cube about that end (it was cut
  by the face's whole solid, taking the canal away wherever else it
  passed outside: the stern of Benchy's band outside a carrier's
  cylinder).
- A net's face reaching the net's fold is measured from
  the fold's own line, where its edges' feet are ill read: a face of a file,
  its edges 1e-7 off, was measured up to 1e-3 of its flux wrong.
- `linalg::null_by_qr` reads a null space by a QR short of full row rank
  too, where its rank is plain; it was `null_full_row_rank`.
- What a boundary keeps of itself is made from no search's warm start: a
  solid with rounds sharing one smooth crease is the same bits on any run.
- A line or a circle leaning a rounding (1e-11) off a circle's plane
  crosses the circle as one in the plane: the two were read as crossing
  nowhere, or beside their touch, and a union there was refused.
- A sheet, a swept section's patch or a family's wall made where another
  was dropped answers with its own foot: the last feet a thread found were
  kept by address, so it could be given the dropped one's.
- `Located` boxes each face and edge the first time it is asked of it:
  a round's meeting on a large body boxed every face to read two.
- `recipe::creases_rolled` rolls the whole creases several lowered regions
  are stretches of, each once, before they are built together.
- A Boolean proves its pairs of nets apart, and reads the crossings of an
  edge lying along a face, on every core; a net's point alone is read
  with no rates (`Net::point`), to the same bits.
- A cone and a cone or a cylinder tangent along a generator meet in
  that line and a conic, in closed form (`ssi::Recognised::
  AlongAGenerator`): whole cones so, the line no edge of either, were
  refused as nearly touching.
- A touch along a line is read as one by the touch itself, by the
  gradients a short way along it, whether or not the line is an edge.
- Faces left in one plane by thousands of tools are read for one surface
  once each, not each against every other, and cones and tori are swept
  by a key as planes, cylinders and spheres are.
- A ball rolls on against a lip to the end that cuts the run off, and a face
  over that end the body goes on past (a boss over the end of a wall's foot)
  ends the run no more: a round there took a sliver of itself, in silence.
- A trace running on past the end of one it otherwise lies on is kept:
  two sheets touching inside both lost the branch that reached the touch,
  and their union did not close.
- A march whose tangent turns about at a sheet's crease goes on, where
  the two surfaces stand well apart there; it was refused as a touch.
- A thin part whose two faces draw the same diagonals, a lens thinner
  than the bar, is meshed closed: sides of it were split on one side only.
- A B-rep read from JSON may carry a surface of revolution (`"revolution"`, its
  `meridian` a curve) or of extrusion (`"extrusion"`, its `section`), and a
  pole's degenerate edge handed over as a line in the face's parameters is
  weighed in the face's measures: a ball read so measured nought.
- Whether a surface's contact folds over a stretch of a motion can be
  proved: no fold, a contact past one, or undecided
  (`swept::envelope::unfolded::folds`).
- How far a mesh stands from its solid is bounded by proof, beside the sag
  measured, facet by facet (`facets::strays`, not yet on the public surface).
- A point's foot on a spline curve beside a corner of it is on the arm it is
  nearest: it was read down one arm alone.
- A meeting that turns a corner on a creased B-spline sheet, a plane cutting
  a vee across a roof's ridge, ends its arms in one point there: each ran
  past the ridge on its own, and the cut was refused.
- Two cylinders of one radius whose axes cross meet in their two ellipses at
  any lean: under a degree they were refused as nearly touching.
- A march along two surfaces' meeting reads a sheet's detail finer than its
  step at the sheet's knots: two touches within a step between places the
  surfaces meet level at were run through as one curve.
- A touch sought along a saddle's branch is no longer read where the two
  surfaces cross, short of it.
- An edge two solids share where its faces cross at a shallow angle, held by each as its own fit, is
  one edge as far as those faces can tell: past eight tolerances along them it was laid twice, and
  the Boolean refused.
- Faces of exact surfaces running side by side from an edge, a ball inside the cylinder it touches, are
  ordered round it by where they stand: a ball-end mill's pass beside another was refused.
- An edge touching a surface is read against the face at the touch's foot on it: a cube cut by a ball a
  tolerance or a few off the one through its edges' middles was refused.
- An edge ending where another edge touches a surface has for its tolerance how far the touch stands off:
  a cube's sides cut by a torus touching its edges were built, and failed `Brep::check`.
- A crease that closes on one face beside a tangent seam, a boss's foot or a
  hole's mouth by a plate's rounded edge, is rounded where the ball reaches
  over the seam and where the crease touches it: both were refused. So is a
  drum's rim over a hole in its top, as if it were rounded and then bored.
- A run most of the way round a closed crease, its two ends nearer one another
  than a cut reaches, is cut between them: either end's cut took the other's.
- A trace does not step over a place two surfaces touch along a curve: a step
  past one knot of a sheet reads the sheet there, as one past two did.
- The box of a wall swept by a moving contact is little larger than the
  wall: over a long roll it stood metres past it, and a built sweep was
  checked too coarsely by it.
- `swept::shell::sweep` (hidden, not dispatched to by itself) gives the
  boundary of a general solid under a tumble along a cubic Bézier as one
  B-rep: its trims are traced on the source and its motion, and each
  sheet between them is fitted once. It refuses where a trim is left open.
- A ball rolls against a lip's line past the lip's end only from there to the
  end of the run: elsewhere the line crossed a run far from the edge, and the
  round there was built up to a quarter too small, in silence, or refused.

## [0.42.2] - 2026-12-22

- `rounds::rounded`: a face the ball cannot stand on is found exactly
  between planes, and swallowed: a box's corner cut off aslant, every
  edge rounded to or past what the cut holds, is the rounded box; a
  taper's top narrower than the ball is rounded away, its sides' rounds
  meeting along a ridge. The first face with two rounded edges at a
  corner was taken for it, and both were refused. An edge left sharp
  that runs on where a face is swallowed is no longer rounded with it.
- `offset::shrunk` and `grown`: a rounded corner's patch of sphere is
  swept to its ball's centre, and to any radius short of it, so a block
  rounded on every edge is shrunk past its rounds in one step, and a
  hollow so rounded grown shut to a sharp one. Both were refused. So
  were `hollow` and `shelled` with a wall as thick as the round.
- `offset::shelled` and `hollow`: a round beside an open face stops at
  its edge, the wall past there the tube about it, where its moved face
  was carried round to a whole pipe standing in the cavity: a block with
  every edge rounded, open at its top, was built with too thick a wall
  and no refusal. So was any cylinder or torus with an opening on one
  side of its turn, and a flat face beside an open round lacked the
  tube.
- `defeature::deleted` and `draft::drafted`: a straight edge run on past
  a deleted face, or out to a drafted one, is one edge, where it was
  two parted at a vertex of no other edge.

## [0.42.1] - 2026-12-19

- Two surfaces touching along an edge and crossing beside it past a
  lune (their gap rising between by more than the tolerance) cross
  there of their own: a seed, a point near a touch branch and a vertex
  taken onto a meeting's curve at the touch's sine are the touch only
  where no lune lies between. A slab's floor tangent to a block's top
  and crossing it a millimetre in was refused united and cut; a ridge's
  crossings are searched for over the face's box alone, where they took
  13 s reading a clamped spline's nought past its side.
- `Brep::check` allows an edge's gap, read again, to stand past its
  measured tolerance by the rounding of its feet (the point's
  coordinates and a billionth of the gap). Benchy's well floor ring was
  refused or not by 7e-16, as the warm starts before it left the feet.
- A round whose ball's touch reaches past a sharp edge beside the run,
  where the face beyond turns back over the edge (a lip), rolls on
  against the edge itself: its centre on the other side's offset, the
  ball's radius from the lip. It was refused as larger than the face
  could hold, and benchy's hawse pipes' mouths' lips were rounded 0.003
  for the ball to roll on.
- A sheet's distance and gradient at a crease (a knot of multiplicity
  at least the degree whose two sides turn there) are the point's from
  the crease, whichever side's foot was found, and a foot's search stops
  on a crease instead of stepping over it and back. Benchy's well wall,
  creased 0.7° at such a knot, read a ball's centre 8.4e-5 off the
  round's offset from a warm start, and its canal missed its fit by 0.24.
- A point past a sheet's edge whose foot Newton's method held a
  rounding inside that edge reads its distance along the normal there,
  not its distance from the foot as at a crease. Benchy's rim round,
  started cold, projected a march's step back onto its start, and the
  cap's curve fitted through the repeated points stood 4e-5 off the
  plane that cut it: the body's next Boolean refused, "a plane's pieces
  do not close".
- A sheet's foot found by Newton's method from the thread's last foot,
  where it stops on a crease, is weighed against the feet of the
  nearest spans: the sheet may come back past the crease. Benchy's bow
  round's canal, pieced with a span 5.5e-8 wide between two triple
  knots, read a point on its edge 1.07e-6 off it from a warm start, and
  the round was refused as nearly touching the wall it rolls on.
- Where two faces' meeting is read from its ridges, a branch read as a
  crossing that lies along an edge the two touch along is that touch,
  and is not laid. Benchy's gunwale's inner rim, its round's canal read
  1.8e-5 beside its contact on the well's wall, cut a sliver off the
  canal and was refused as touching the wall "along no face of either".

## [0.42.0] - 2026-12-19

- `hull_of_circles`: the convex hull of two circles that each cross the
  other's plane, as a solid. Its boundary is the developable ruled
  between them, traced on the sphere of normals where both circles'
  support values agree; each face is a B-spline ruled between the
  circles, of degree 7 along them, and its edges are the circles' arcs
  and rulings. The oloid's volume and area are their closed forms to
  1e-9.

- A Boolean of a solid with thousands of faces is no longer quadratic in
  them: a plate cut by ten thousand drills in one Boolean builds in 14 s
  where it took 145. A point is placed against the faces near it, a hole
  is offered only to the outer cycles whose boxes it is in, and two
  faces are read for one surface only where their boxes meet or their
  planes, cylinders or spheres lie at one distance from the origin.

- The Meissner bodies, and the Meissner body grown, build at any size,
  turn and placing, where about one placing in six was refused. Each
  case below was found by building them at random sizes, turns and
  placings and holding each to its closed form:
  - Two cones with one apex that touch along a generator meet along it
    as well, where the whole meeting was left to a trace that refused
    it.
  - A spindle torus's poles are read as a cone's apex: a lemon's tip on
    a plane, or two lemons tip to tip whose tangent cones share no
    generator but where two sheets touch, meet there alone.
  - A touch on an edge two faces touch along is not marched along that
    edge: two cones tangent along a generator both faces end on.
  - A line along a generator of a cone's other sheet meets the cone
    nowhere, where its search gave up on the quadratic, which is
    nought all along it.

## [0.41.0] - 2026-12-18

- Booleans whose surfaces meet through a point where their meeting is
  not a simple curve are built: a sphere's pole, a cone's apex, or a
  point where two surfaces touch. Where they were refused or answered
  with an empty solid, they now hold to closed forms or quadratures:
  - Viviani's window through two balls' poles. A face split at a pole
    orders its ways out by each way's chord, since the angle in the chart
    reads them all as one there.
  - A cone along a rod's wall, or inside it with its apex on the wall.
    A march through an apex on the other surface ends there, and its
    two ways out are two curves.
  - A ball's pole on a frustum's rim.
  - Two equal tori side by side. The touch between them is searched
    until Newton's method stops converging, where the curves through it
    ended 2e-4 apart.
  - A cone's apex on a torus's top circle. An open traced curve whose
    ends meet is split as a closed loop, and a loop of one use through
    a pole gets its pole edge.

- A crease rolled across tangent seams round a loop, one side of it one
  face of a periodic surface (a post standing through a leaning wall,
  benchy's rod holder), seams its ring on that face along the surface's
  own line through a vertex of the crease, the contact split where it
  crosses that line: joined to the contact's start in the ball's section,
  the seam was a chord off the surface and the Booleans refused the piece
  ("a cylinder's pieces end nowhere"). Each stretch of such a crease is
  traced within reach of its faces, not of the whole body, where their
  offsets read on far past them met shallow and the roll was refused.
- A round whose ball's contact runs across a tangent seam onto the face
  beyond is built where the stretch runs to an end of its run that goes on
  tangent into the next (benchy's roof: the underside between the back and
  the eaves' round narrower than the rim's ball the whole run), the cap
  there crossing the seam; a seam closed on its curve's ends is broken
  there, and a face beyond on a closed sheet that is not periodic is laid
  in two where the sheet joins. Such a stretch was refused as the ball
  larger than its face could hold. Such an end is cut in the plane of the
  arc of the ball standing on the face beyond, which the next run's piece
  ends on too; cut in the plane of the ball the side's own face would
  hold, the two pieces ended on two curves and left a lens between them.
- A crease rolled on across tangent seams finds the seam it goes on across
  from a face it reads as one surface with the face before between the
  faces it really lies on ("goes on … along no seam").
- A crease rolled on across tangent seams reads a side's faces of one
  surface as one face: a face split by a Boolean along an edge running on
  from the crease tangent to it (a concave round's cap beside the face it
  was cut off by) refused the round as running along a seam it goes on
  across.
- A curve running within the tolerance of a surface over a stretch inside
  its span and leaving it at a tangent either side is met once there — a
  crossing where it leaves on opposite sides, a touch where it leaves on
  one — and the rest read as before; only a stretch at an end was read so,
  and the search ran out of boxes ("read more boxes than any search may"),
  refusing the difference of two solids drawn apart from the same lines.
- An edge read against an extrusion whose shadow on the profile's plane
  stands still over most of a stretch and turns at its end (a round's
  contact run along the extrusion's way, then turning the corner across
  it) is found where it crosses; the search halved only the profile's
  side and gave up ("read more boxes than any search may"), refusing
  the Boolean.

- A point on a sheet's offset is read on that offset (its distance 0)
  where a second layer of the sheet passes a hair farther on its other
  side: the foot is kept only where the point stands off it on the
  offset's side, and searched cold otherwise. Before, a point beside
  such a layer read twice the offset off, and a meeting of two offsets
  (a ball's centre rolled between two walls each run on past the
  other) stepped onto another branch. An offset's foot sought from a
  hint is no longer held at a knot where the sheet stands still.

- Where two surfaces touch, a half-branch of their meeting that leaves
  the faces while the two still touch along it (a sheet run on past
  its edge, or out of the box) traces nothing; the meeting is no longer
  refused as shallow for it, and no longer takes a point far along it
  for its curve's next. A touch is read at a vertex within the reach of
  the meeting's own tolerance of it, so the curves leaving it end where
  the faces' edges do. On #3DBenchy's well the rounds at its aft corner
  now cut.

- A point's foot on a spline sheet found from a hint is no longer held
  at a knot where the sheet stands still: a run-on started from the last
  row of poles again has no rate there, and Newton's method came to rest
  on the knot short of the foot. It now steps across to the side where
  the sheet comes nearer and goes on. On #3DBenchy's well wall the knot
  was given as a foot 0.024 off, and the wall's meeting with the
  gunwale's top was fitted through it folded back on itself.

- A smooth crease's contact changes face where the fitted contact
  crosses the seam, read again on the canal's own contact: read on the
  exact ball's, the contact on #3DBenchy's well wall ran 7e-7 on past
  the seam, a sliver the Boolean adding the round refused.

- A concave round that ends on a face no closed form bounds (a spline
  extrusion, a sheet) is cut off by that face's own surface: the piece
  split by the sheet's exact net laid past it, the cells on the run's
  side kept (`Cut::Sheet`). It was refused ("cuts nothing off yet").
  A smooth crease cut off at an end builds the faces there on their
  sheets run on past their edges, as `roll` does: on the face's own
  net, the crease carried on past the edge had no foot, and whether
  #3DBenchy's well's bow round built depended on what was asked before.

- A round whose contact runs off its face across a tangent seam beside
  the run rolls on the face beyond there: its centre on that face's
  offset, the canal broken where the contact crosses the seam, the
  strip cut along the seam and laid on the face beyond between the seam
  and the contact. Along #3DBenchy's gunwale, under the band, the ball
  grazed 0.0008 past the band's underside and the Boolean adding the
  round refused it.

- A round rolled along a sheet breaks its canal where a contact crosses
  a knot line the sheet's curvature jumps across (a cubic's knot of
  multiplicity two or more), each stretch fitted on its own: across
  #3DBenchy's well nets, their knots doubled, the canal missed its fit
  by 3e-4 after 4096 stretches.

- A round turning at a shallow crease that slants across the face
  across is one run: the crease leaves the ball's cell through one
  run's section, that run's piece is kept within the other wall, and
  the cell between the sections is built (`pivot_cell`). Rolled from
  either edge, a box bent 4.5° under a top tilted 25° loses the same
  volume to 1e-9. A face going on tangent at a run's end is a seam,
  never a shallow crease: #3DBenchy's roof, whose rim's walls meet
  tangent there, was refused (no ball touches the three).

- A round turning at a shallow crease goes on as one run up to ten
  degrees (it was five): #3DBenchy's gunwale turns at its bow by 2.6°
  to 7.6°, and a run ended there rolled on past the vertex through the
  faces beyond. Where the crease turns toward the ball, each run is cut
  off at its own section through the ball touching both walls and the
  face across, and the ball's corner between the two sections is glued
  to both, as three runs' corner is: the two canals carried on to a
  mitre met at the crease's few degrees, tangent to each other and to
  both walls at one point, and could not be joined. A box bent 4.5°
  toward the body has 4e-5 mm³ less taken off than the mitre took, the
  ball's facet against the sharp crease `r θ² / 8` deep.

- A round turning at a shallow crease (`roll` across a crease of under
  five degrees) cuts each run off at the mitre, the plane through the
  crease and the ball touching the three faces, and joins the two
  pieces there. Each run was cut off by the next run's face, which
  crossed it lengthwise: a crease bent away from the ball (concave
  along a convex rim) left a wedge of the corner unrounded, and a box
  bent 3° that way had 11.05 mm³ taken off where its round takes
  12.88.

- A round along a sheet that must roll on past the sheet's edge to be
  cut off rolls on the sheet run on along its tangents there, as far
  as the ball goes. Carried on by its own polynomials, a sheet whose
  last span is short folded within a tenth of a millimetre and the
  round was refused ("cannot roll on past where … cut it off").
  `Net::run_on` writes a sheet so continued, the sheet's version of
  `BSpline::run_on`. A round that rolls past a sheet's edge now reads
  that extension there, where it read the polynomials before: the
  Bézier dome's round moves by 3e-5 mm³.

## [0.40.0] - 2026-12-18

- A solid swept under a compound tumble (a pivot carried along a cubic
  Bézier while the body turns at constant rates about three axes,
  `Trajectory::bezier_tumble`) is traced and trimmed analytically: its
  exposed faces, edges and end contacts are found by signed degree, the
  junctions recovered, a trim that returns split at its singular points,
  and the wires assembled by which side holds material. A ruled face's
  contacts along a ruling are solved in closed form
  (`Surface::ruling_contacts`, `sweeps::RulingContacts`). `Path` gains
  `body_velocity_rate` and `point_rates`, provided methods that a path
  without them answers with none and with an error. A face pinch that fails is tried again
  with a wider stencil and a bounded further budget, under the same
  checks.

- Whole sweeps of complete spheres and rings can now use analytical caps,
  cylindrical walls and shared circular edges automatically. This covers
  strictly monotone axial cubic translations over the full unit interval
  in coordinate-aligned frames, including some multi-component tools.
  The kernel checks the native solid and tolerance before accepting it.
  An inconclusive trial falls through to the existing solvers. A proved
  point or circle pinch returns a nonmanifold error with a witness.

- Sweep dispatch admits a thread hobbing a blank to the closed class by
  its structure: a tool whose faces are one screw's sheets between end
  planes square to its axis, under a turn or a screw about that axis
  seen from a turn, over a roll after which both stand as they began.
  It is the motion `cut_from` already builds by the rack's road; a
  caller that asks `dispatch::sweep` first is no longer refused at T1.

- A convex round that ends on a face no closed form bounds (a spline
  wall, a sheet) is cut off past it: the run is carried on by the
  face's own continuation until its section is past the face, and the
  Boolean cuts it at the face. A concave one is still refused by name.

- A round that ends at a shallow crease (a wall going on out of its
  line by a few degrees) is carried on past the vertex as far as its
  section takes to clear the wall, up to 128 radii; a run that cannot
  clear it within its spine is refused, never searched for ever. Where
  the crease turns less than five degrees, `roll` rounds the edge on
  past it too, as one run mitred at the crease.

- A spline swept along a line runs on past its curve's ends along its
  tangents: its point, its parameters and its offset sheet there, as
  its signed distance always did. `BSpline::run_on` writes a spline so
  continued, and one so continued is the same surface as the one it
  came from. A rim on an open spline wall with plane ends now rounds.

- A spline wall is one surface however either operand of a Boolean
  writes it: as an extrusion of its curve, of the curve with knots put
  in or its degree raised, or as a sheet swept straight up it. A round
  whose contact lies on the wall unites with a solid cut by it.

- Where a meeting's march is refused as shallow, a side of either
  face's box lying in the other surface (a round's canal touching its
  wall along its contact) is read as a branch first, and the ridges
  only where it does not hold the refusal.

- A curve read against a sheet joined from nets whose parameters run
  at unlike rates (a narrow nose between long sides) is read piece by
  piece, and span by span where a piece is still more than a search
  may read: such a sheet is no longer refused as past any search's
  boxes.

- A curve starting on a surface keeps every crossing past its start:
  only the run beside an end is taken for the end's. Evenly spaced
  crossings could be read as the end's run and lost.

- A band of spline extrusions (a sheer's section met with a hull's
  plan, the plan interpolated or periodic) is shrunk: a moved edge of
  a spline extrusion is enclosed run by run along its profile, and a
  traced branch ending on an edge that lies in the other surface (or
  beside a touch along one) is cut into it there. A profile that is
  one spline closing at a corner is built as two faces meeting at an
  edge there. Opening such a band (shrunk, then grown) is not built
  yet.

- A round whose ball goes on across tangent seams (its contact crossing
  them away from the crease's vertices: walls going on into corners
  whose axes lean) is rolled along the whole crease where a face cuts
  the crease off at an end, and where the crease closes round a loop:
  one canal, cut off past the face as `roll` cuts a run off, or closed
  on itself (by `roll`; the lowering's runs not yet).

- A curve that ends on a surface tangent to it there is met at its end:
  a search that gave up beside such an end reads the curve again past the
  stretch within the tolerance of the surface, the end a touch. A round
  turning at a shallow crease on a spline wall was refused once the seam
  of its mitre was fitted by a cubic.

- `corner_at` closes a corner where three rolled runs meet, between
  faces of any surfaces: the ball touching all three faces, its piece
  the corner's cell less the ball, tangent to each run's canal; each
  run is cut off at the corner's section by `Corner::trimmed`.

- A Boolean of two solids whose faces stand parallel a few tolerances apart
  reads them as one surface, as it already lays their edges as one: a block
  united with a copy of itself whose faces each stand 10⁻⁸ to 10⁻⁵ off its own
  is built, where it was refused ("faces … coincide along it").

- Two rods of one radius crossed square with their axes a hair apart are
  combined: the loop their walls meet in, marched in both surfaces'
  parameters past a shallow refusal, is fitted by a cubic refined while it
  converges, and a closed spline's foot near its end is read from both ends
  whatever its slopes there. Each was refused as "nearly touching".

- `sweeps::cut_from` supports radial ball-end finishing on round stock
  with equally spaced meridians, full parallels and a plunge at the
  pole. It preserves the scallops between passes on spherical and
  toroidal faces. A tilted cutter turning clear of the stock can now
  skip that move even when its bounding box overlaps the stock.

- `offset::shrunk` no longer refuses an extruded face (an ellipse
  or spline swept along a line) whose offset folds where its curve
  turns tighter than the distance. The fold's
  swallowtail is trimmed where the offset crosses itself: the
  rectangles swept either side meet in a sharp edge, and the prism
  of a checked fan covers the fold (brep-bench's
  offset/elliptic-cylinder-shrunk-past-its-curvature). A sweep in
  its own right (`normal_sweep`, `thickened`) is still refused there.

- `sweeps::sweep` now selects an analytical B-rep automatically for
  convex polyhedra, sharp or uniformly rounded, under two relative
  rotations when a clearance bound excludes competing contacts.
  Rounded boxes also support selected self-contacts, including the
  150° tumble with two-pose contacts, cusps and a triple contact. The solver checks exposure and shell closure. If it cannot
  resolve the trims, the existing solvers handle the request at the
  caller's tolerance. See `examples/rounded_box_trims.rs`.

- STEP export fits the moving contact surfaces at interchange and
  separates the two uses of a cusp edge on nonperiodic surfaces.
  The native model retains its analytical surfaces and shared edges.
  A surface definition can now supply its own parameter-preserving
  fit through the optional `SurfaceDefinition::spline_net` method.

- `sweeps::RoundedEnvelope` exposes analytical sections, panel adjacency,
  global distance queries and paired contacts for inspecting trims.
  See `examples/rounded_box_contacts.rs`.

- For uniformly rounded boxes the checked spline fallback can retain
  exposed end planes, cylinders, spherical corners and oblique trims.
  See `examples/rounded_box_tumble.rs`.

## [0.39.1] - 2026-12-15

- Sweep dispatch can now admit a polyhedral tool under a general
  rigid motion when the generating method cannot read the tool or
  chart the motion, or an end pose enters the blank. It preserves
  undercut and concave crease diagnostics. Both `sweeps::sweep` and
  `sweeps::closed` use the improvements below by default.

- Boolean arrangement can skip edge–face searches when the Bézier
  controls of a swept straight edge and a rim or rail prove a gap
  beyond tolerance. The sweep also reuses edge bounds, curve enclosures
  and the straight rulings used to start nearest-point searches.

- Swept straight edges can use compact cubic curves for regular
  self-crossings across multiple quintic pieces. Interval bounds check
  the fit on both sides of each station boundary and include the
  displacement of the shared corner. Ambiguous crossings keep the
  existing interpolation path.

- A swept straight edge can prove a self-crossing on one quintic
  piece using a scalar polynomial of degree at most 13. This saves
  tracing a curve just to decide where to split the sheet. The
  solver also reuses crossings traced outward from a fold.

- Sweeps skip self-intersection searches on ruled sheets when the
  motion of both endpoints rules out a crossing away from a fixed
  vertex. Curve intersections reuse interval bounds across the
  same time span. Intersection tracing skips midpoint solves once a
  chord has reached the subdivision limit.

- Polyhedral sweeps can close trims at fixed contact points and
  recover intersections that stop short of an end plane or a shared
  vertex. Moving edges that cross themselves can split at a shared
  fold while preserving the separation of detected crossings. Near
  folds, the solver can refine a point on a moving line by solving
  for time after projecting onto the line.

- Polyhedral sweeps handle isolated instants of contact along an
  entire straight edge. If a shallow intersection fails to close,
  the solver can retry on contiguous strips of the same regular
  sheet using the existing intersection curves. Near a shared
  vertex, the solver can also replace a dense polyline with a
  checked cubic spline using the two moving lines directly.

- Sweeps of straight edges sharing a vertex can now recover a trim
  curve that runs onto the vertex path or stops short of a junction
  with a third sheet, even when the gap exceeds the traced length.
  They also check for short self-intersections at shared corners
  of consecutive strips. Small models also use a tighter fit for sheets
  and rails when needed to stay within the model tolerance.

- Sweep trimming now uses shared edges to resolve tangent junctions,
  remove excess sheets and orient the surviving faces from fixed
  supports. On failure, an unclipped polyhedral sweep driven by relative
  constant twists can retry the same motion in reverse. The existing
  topology, membership and budget checks still apply.

- `Located::face_place` now checks whether a nearby edge lies across
  a fold before using its tangent to classify a point on a sheet.
  This restores the tumbling cube sweep at ±75° and ±22° with the
  usual solid and membership checks enabled.

## [0.39.0] - 2026-12-14

- `sweeps::ring` automatically aligns spline rows near narrow contact
  minima under relative rotations. The two large windows of the crossed
  reverse torus use 86% fewer control points. The builder checks sampled
  positions, topology and boundary depth before accepting the fit. On
  failure it retries the original grid. `Context::aligning_sweep_rows(false)`
  selects that grid directly.

- Intersections with large polynomial spline sheets automatically try
  local continuation when the other surface is supported. Regular
  steps can now carry a certified root enclosure forward. On straight runs the tracer uses
  the remaining certificate margin to try steps up to four times the
  nominal length. Failed trials shorten before projection can take over.
  `Counts::continuation()` reports attempts, accepted steps and handoffs.
  `Counts::continuation_work()` reports longer trials, longer steps and
  fallback projections. A failed automatic Boolean can retry with
  projection alone. `Context::certifying_intersections(false)` requests
  projection directly and `true` allows trials on small sheets too.

- Fixed a 0.38.3 regression in the intersection, union and difference of
  crossed tumbling tori. The intersection tracer now shortens a step when
  projection jumps to a distant part of a folded sheet. A sheet meeting
  its own end pose at a corner no longer creates a spurious trim switch.
  Mesh refinement also checks chord deviation along the sheet normal,
  catching errors hidden by nearly edge-on triangles.

## [0.38.3] - 2026-12-14

- Automatic selection tries `BandSweep::brep`'s spline strips for an uncut thread under relative
  turns (#1146), its trial bounded by the tooth depth and the requested tolerance, and keeps them
  only where they agree with a separately refined grid of the moving thread: 8 × 8 samples a face,
  its vertices and edge midpoints, and 512 stratified membership probes. On refusal or disagreement
  the checked grid fit stands, as before; periodic cuts such as the spiroid gear keep their
  solver. brep-bench's tapered thread turned once in mesh is 48 faces in 2.7 s, where the grid fit
  gave 12,968; the checks are sampled, not a bound on the error.

- Torus sweeps now evaluate regular contact sheets and narrow folds
  directly from the core circle velocity. Adaptive fitting reduces
  the size of the exported spline surfaces. Relative turns that
  preserve the source axis can also use the distance derivative to
  locate covering poses on convex intervals.

## [0.38.2] - 2026-12-13

- Finite screw cuts now track multiple angular gaps as they open,
  close or cross cutter corners. Uncut stock at the travel stops
  joins pieces that are separate in the middle of the cut.

- Screw cuts can now follow a prismatic cutter into and out of
  cylindrical stock, including a moving sharp crest. Through cuts
  retain separate solids when angular gaps split or reopen, and
  partial turns can form holes.

- Partial turns of convex prisms and through screw cuts in coaxial
  cylinders can now build trim boundaries and shared edges directly
  from angular intervals. A sharp thread crest needs one shared helix.

- Constant-twist membership and global trimming now clip convex
  polyhedra along a single orbit. Screw queries can eliminate whole
  ranges of turns together. Ambiguous cases retain the distance and
  trim searches.

## [0.38.1] - 2026-12-13

- Convex polyhedra translated along a segment now build directly from
  their support faces and silhouette edges. Screw sweeps use radius and
  height bounds to skip unreachable patches and turns, and can classify
  cells from face interiors without tessellating their boundaries.

## [0.38.0] - 2026-12-13

- Added `compile_sections` and `RadialSolid` for solids with star-shaped
  disk sections that shrink to a point at each end. `BandSweep::brep`
  uses this compiler to approximate a swept helical band with shared
  spline patches at a sampled deflection target. STEP export preserves
  those splines with `Fit::Exact`.

- Fixed a timeout cutting a hypoid gear with its pinion. The intersection
  solver now checks its polyline limit during subdivision, including
  within a single segment. Swept walls reuse starting points for repeated
  projections onto their boundary rails.

- Added `sweeps::BandSweep`, a procedural solid for a clipped helical band
  under perpendicular relative turns. It evaluates occupied circular arcs,
  tangent walls, generating poses, normals, derivatives and point location
  directly from the tool and motion. The existing B-rep APIs are unchanged.

- Added `sweeps::GlobalTrim` to classify analytical contacts of helical
  bands and convex polyhedra over the full motion. It returns witness
  times for burial and can partition a chart into exposed, buried and
  unresolved regions.

- Added `sweeps::sweep_surface` for analytic contact between a smooth
  parametric surface and a screw motion or two relative screw motions.
  It returns local graphs with position, derivatives and fold bounds,
  preserves unresolved regions and can construct native surface patches.

- Sweep trimming can classify points and balls directly against the
  unwrapped equations of a clipped helical band. Coaxial turns need
  only the observer's acceleration bound. Unresolved points keep the
  existing membership search.
- Automatic selection tries trimmed contact surfaces before a checked
  section fit on periodic thread cuts. This preserves the blank's
  original surfaces on the spiroid face gear at a loose tolerance.
- Periodic cuts join compatible contact patches across artificial time
  seams after trimming. This removes six seams per tooth on the spiroid
  face gear and reduces its B-rep from 365 faces to 185.

## [0.37.1] - 2026-12-12

- The usual sweep and cut operations can now select checked section
  fits for clipped conical threads and tori under two turns. They keep
  the previous solver when the requested tolerance is too fine or the
  fit fails its boundary or membership checks. Thick tumbling tori can
  also take the checked core-circle offset directly at tight tolerances.

## [0.37.0] - 2026-12-12

- **A solid swept is built from its contact sheets, and a caller may ask for a fit** (#1131, the
  sweep work of #1121). The strip road sweeps a tool of strips whole under any motion: its walls'
  contacts and folds traced (a wall's fold found certified by Taylor models, solved to 1e-12), the
  candidate sheets bounded, each point's burial over the roll certified with its witness, the
  contours parting exposed regions from buried ones traced from the carrier's events, and the
  sheets arranged, selected and sewn by the identity of the boundaries they share. Every one of
  brep-bench's 107 `solid-sweep` grades is what it was, and 101 of its 102 STEP files are the
  same bytes. Added `sweeps::fitted` and `sweeps::fitted_cut`, a sweep and a cut fitted at a
  section spacing the caller chooses: opt-in, needing a connected boundary, and free to round a
  sharp edge, miss a thin feature or (a cut) approximate the blank — the spiroid gear exported in
  18 s where the exact road times out at 60, the tumbling torus in 1.7 s from 8.2 s
  (`docs/sweep-benchmark.md` in geomsolver gives every case and the two fits that miss their
  targets). Added `Located::signed_near` and `Located::nearest_feature` (a point's distance from a
  solid, signed by the face, edge or corner it is nearest); `CurveDefinition::jet`/`jet_at` and
  `SurfaceDefinition::jet`/`jet_at`/`side` (a definition read as a series over a box, and a
  section's side, each refused by default); `Run::at1` and `Run::hold`. **Breaking:** `Run` gains
  `Carried` (a curve of the tool posed) and `Contact` (the contact across a strip of its surface),
  so code matching `Run` exhaustively adds them.

## [0.36.1] - 2026-12-11

- **A thread countersunk at both ends is cut in a third of a second** (brep-bench's
  `parts/threaded-nut-countersunk`, which timed out at two minutes). A line screwed meets a cone
  with its two roots told apart by the sign of `√D`, not by size: a flank along the cone's
  generators makes the quadratic's leading term nought, one root stands at infinity on the side
  rounding picks, and the meeting came out in 36,000 pieces. Its points and the rulings it holds
  whole are kept on the cone's own nappe, the points within a margin of the sheet's sides, the run's
  ends bisected, and a chord's turn is measured at the cone's radius where it stands, not the
  frame's, nought at an apex (one trace of 2.4 million points). A line along a screw's axis meets a
  straight edge's sheet in closed form (`query::screwed_line_helices`), where it was searched at
  0.45 s an edge.

## [0.36.0] - 2026-12-10

- **Faster across brep-bench, every answer unchanged** (#1114): all 595 STEP files the bench
  writes are byte-identical before and after. Parallel maps run on a pool of threads started once,
  not threads spawned per map, and the machine's parallelism is read once; the `Counts` meter is
  sharded per thread, off one contended cache line, and membership charges it 32 reads at a time.
  A cylinder's loops ask only whether a discriminant turns, the search stopped at its first root
  (a rim chain deleted: 7.7 s to 0.08 s); a constrained triangulation's rim is linked by a sorted
  lookup, not a scan per insertion (the forty-turn helical pipe meshed: 22 s to 5 s); a traced
  curve's chord sags and a swept patch's cold search grid are kept, its samples read without
  their rates (a threaded shank: 4.7 s to 3.2 s). A span's Bézier points are blossomed together,
  a sheet's interval coefficients kept per piece, and a ring's arc terms read once an instant.

- **A curve one feature makes is a definition behind a trait, and `geom` names none** (#1083, the
  spike). Added `CurveDefinition`, `Defined` and `Same` (`geom::defined`): `Curve::Defined` holds a
  definition every reader reads through what it answers — its kind and whose it is, its point and
  two derivatives, its enclosure, span, period, breaks, box, speed and foot, its images under a
  rigid motion, a reflection and an affine map — and through what it may answer, each refused by
  default: a foot refined from a hint, the plane it lies in. Equality is the definition's own
  (`Same`), and `Defined::of` reads one back as its type. Breaking: `Curve::Trochoid` is gone; a
  point's path under turns and slides is `Trochoid::curve()`, a `Curve::Defined`, its kind still
  "trochoid", and `trochoid` stands in the features layer. A plane's cut of an extrusion of a
  definition lying in a plane is that curve carried onto the plane only where its plane is square
  to the sweep (it was assumed square), and the carried frame's origin is its own plus the lift,
  an ulp from the lifted origin it was.
- **A turned and a slid contact, a face's moved edge, and a face family's rail and rim are
  definitions** (#1083). Breaking: `Curve::Turned`, `Curve::Slid`, `Curve::Parallel`,
  `Curve::Rail` and `Curve::Rim` are gone; each is a `Curve::Defined` made by its feature
  (`Turned::curve`, `Slid::curve`, `Parallel::curve`, `family::Rail::curve`,
  `family::Rim::curve`), its kind the same, and read back as its type by `Curve::defined`.
  `CurveDefinition::span` answers only a span read exactly (`Curve::exact_span`); the domain every
  definition answers is `CurveDefinition::domain`.
- **A swept section's patch and what is read of it in closed form stand in `blend`** (#1083):
  `Blend`, `Pipe`, `SheetCut` and the screwed line move out of `geom`, and a patch's rail and a
  plane's cut of a screwed sheet are definitions. Breaking: `geom::Blend`, `geom::Pipe` and
  `geom::SheetCut` are `blend::Blend`, `blend::Pipe` and `blend::SheetCut`; `Curve::Iso` and
  `Curve::SheetCut` are gone, each a `Curve::Defined` (`blend::Iso::curve`, `SheetCut::curve`),
  its kind the same.
- **A surface one feature makes is a definition behind a trait** (#1083). Added
  `SurfaceDefinition` and `DefinedSurface`: `Surface::Defined` holds its frame and a definition
  read through what it answers — its kind, point and partials, enclosure, domain, periods, breaks,
  box, feature, reach, foot and images — and through what it may answer, each refused by default.
  Breaking: `Surface::Blend` and `Surface::Family` are gone; each is a `Surface::Defined`, its kind
  the same ("blend", "family"), read back by `Surface::defined` and `Surface::defined_shared`.
- **Where two surfaces meet in closed form is a table of rows** (#1083, `ssi::FORMS`): each row
  the kinds it reads on either side, which way round, its form, and the name `ssi::bypassing`
  turns it off by. Every meeting is what it was. Breaking: `ssi::Recognised` names every row (its
  four names kept), its discriminants indices rather than bits.

- **A face deleted beside a cone that ends in its apex is closed** (brep-bench's
  `edit/flat-cone-foot-round-deleted`). `defeature::deleted` runs the cone's side on to its apex
  where the face reaches it, and its sheet closes there in a degenerate edge, as a ball's does at a
  pole: the parallel at the apex has no radius, and was laid a hair over nothing (a flat cone's
  foot round deleted, refused as "a cone's pieces end nowhere") or under it (a tall cone's, refused
  as "a cone's parallel … has no radius"). A drafted face's neighbours run on by the same sheets.

## [0.35.0] - 2026-12-08

- **A helicon face gear is hobbed whole by its worm** (#1109; brep-bench's
  `swept/helicon-face-gear-hobbed-by-its-worm`): where the chart over the screw's turn cannot be
  read — a face of the thread touching at no instant of the window, or a line of it sliding along
  itself at every instant — the rack's road charts the same sheets by **the station**, how far along
  the thread's axis the contact stands, at which `n · V` is a wave in the screw's turn whose two
  roots are closed forms (`swept::generated`'s stations). 333 faces, the volume cadrs's within 1e-6.
  Along the way:
  - **a face's box holds every point of it** (`query::face_box`, widened to `Brep::face_bounds`, its
    edges' bounds grown by their tolerances and its surface's over the parameters its loops reach):
    a thread's flank screwed 18 turns was boxed short of its sides, so a ray missed it and a point
    inside read out;
  - **a pattern keeps a side edge two faces meet across** where they are no pieces of one surface the
    turn keeps (`pattern`'s `split`): the pattern refused a side a tooth space curved across.

- **A spheroid hollowed is read on its cavity's surface beside its poles, and meshes closed**
  (brep-bench's `shell/prolate-spheroid-hollowed` and `shell/oblate-spheroid-hollowed`). An offset
  of a net reads the net's rates about the point where a rate is small beside the point's distance
  from the origin (`Net::d2_about`, crate-private): beside a pole `S_u` was a cancellation of the
  pole's coordinates, and the prolate's cavity stood half a millimetre off its surface 1e-12 in its
  parameters from the pole, a micrometre off at 1e-10. The mesher takes a corner one of whose
  rates is under a billionth of the other for a pole's, whose normal it does not refine toward: the
  cavities' meshes folded at their poles, 24 and 28 sides unmatched at the bench's sag.

- **An arrangement's tolerance is one value passed in, and every reach of it is named** (#1082).
  Added `Tol` (`tolerant::Tol`: `Tol::new`, `Tol::of_size`, `length`, `max`) and its reaches as methods —
  `on_curve`, `flat`, `on_meeting`, `both`, `pad`, `clear`, `near`, `landed`, `checked`, `fit`,
  `half`, `bracket`, `root`, `converged` — with their numbers as constants beside `ON_CURVE` and
  `FLAT`; and `util::part`, the dimensionless numbers a reading is held to (`NOUGHT`, `ROUNDED`,
  `SETTLED`, `BRACKETED`, `PART`, `FINE`, `NUDGE`, `PARALLEL`, `ALIGNED`) and the few still absolute,
  named so. Breaking: the operations layer's functions that are not public, the arrangement, the
  pool, `Complex::tol` and `Located::tol` take and hold a `Tol` (a public reading of `ssi`, `query`, `meeting`,
  `boolean`, `complex`, `sew` and `flush` still takes a bare length and makes its `Tol` at the
  door); `query::Reader::read` takes a `Tol`. No result changes: every reach is the product it
  names, every bar the literal it was.
- **What a caller sets is one context passed in, and nothing is kept beside what it is read of**
  (#1082). Added `Context`, `Counts` and `Say` (`util::context`): what the kernel narrates, the
  plan's mode, a trim meeting every pair, where a failed build is written and the counts a meter
  reads, set for the process (`Context::set_default`) or run under (`Context::run`, handed to every
  worker of the parallel map). Breaking: the kernel reads no environment — `SOLVENT_BREP_DEBUG`,
  `SOLVENT_PLAN` and the rest are read by the caller, `Context::from_vars(|k| std::env::var_os(k))`;
  `Mode::asked` reads the context; `boolean::combined_so_far`, `props::reads` and the tube's and
  ring's counters are `Counts`'. Breaking: `BSpline`, `Net` and `Blend` keep what is read once of
  them in themselves (`util::kept`), so each has a private field and is built by `of` (and changed
  by `with_knots`, `with_poles`, `with_weights`, `with_periodic`), as are `Turned`, `Slid` and
  `Trochoid`, which keep their size; one changed in place after it is read is to `forget()`.  An
  arrangement's joins are its `Complex`'s and its inverted feet its tolerant pool's, so two
  Booleans on two threads, or one after the other in either order, are the same bits.

- **A knife edge is rounded** (brep-bench's fillet/half-round-groove-knife-edges). `fillet::roll`
  rolls a ball into an edge whose faces meet tangent, their normals opposed — a wall going on
  tangent into a groove — reading which way the corner turns and how fast the faces part a step in
  from the edge, and seeding the ball where they stand `2r` apart; it was refused as meeting "too
  nearly flat or too sharply". Along a straight spine between planes and cylinders parallel to it
  the round is the prism on its section, exact, as between two planes. `fillet::flat_along` refuses
  a knife edge by name rather than searching. `corners::round` and `corners::chamfer` cut a section's
  cusp on the side its steps bend apart to (the sign of a vanishing cross product before), and a
  ball there stands at the offsets' crossing whose feet lie on the steps (a tie before).

- **A block with a blind bore grows at every number its case draws** (brep-bench's
  offset/blind-bored-block-grown, its secret draws a hair off its boundaries): `offset::grown`
  unites the tubes about curved creases before the faces' sweeps, then the straight creases' tubes
  and the corners' balls; leaves out a face's sweep that lies within `CLOSED` tolerances of one of
  its own edges' tubes; and closes a feature narrower than `CLOSED` tolerances (a torus all but a
  horn is one, a section all but on its axis is on it). The Booleans lay no edge for a closed
  meeting lying within a vertex's reach all round, and `Located::face_place` reads a seam by its
  sides only where the point is beside it in the face's parameters (a hole 2e-5 across cut).

## [0.34.0] - 2026-12-06

- **A B-rep keeps its own invariants** (#1081). Breaking: `Brep`'s fields (`vertices`, `edges`,
  `faces`, `given`) are private, read through `vertices()`, `edges()`, `faces()`, `given()` and
  indexing by id (`b[v]`, `b[e]`, `b[f]`, `b[s]`); everything that writes one goes through
  `Editor` (`Brep::editor`, `Brep::edit`, `Editor::finish`, `Editor::finish_checked`), which keeps
  each edge's uses counted along and against (`edge_use_count`, `check_topology`, `is_closed`).
  `Vertex::tol` and `Edge::tol` are private and only ever measured (`tol()` reads them).
  Breaking: topology links are typed ids — `Edge::v` is `[VertexId; 2]`, `Coedge::edge` an
  `EdgeId`, and `Brep::uses()` answers `&[Vec<EdgeUse>]` (cached, dropped on edit) with
  `EdgeUse {face: FaceId, lp, at}`. Added `VertexId`, `EdgeId`, `FaceId`, `ShellId`, `Shell`,
  `Lump`, `Brep::shells()`, `Brep::lumps()` and `Editor::set_shells` (a closed solid of one shell
  certified as it is built; several nested where asked, `step::lumps`). Breaking: `Face::name` is a
  `FaceOrigin {solid, face}` (a string compares equal only to an unattributed name), and
  `topo::named_parts`, `topo::name_under` and `topo::joined` are removed (`FaceOrigin::parts`,
  `FaceOrigin::under`, `FaceOrigin::joined`). Added `FaceSource` and `Brep::history()`, a face's
  source through a Boolean, a round or an offset. `step` no longer names `step_read`: shell nesting
  is `query::nesting`.

- **A smooth tool cutting a blank under a motion that comes back to itself turned is built**
  (`swept::smooth`, the smooth road, asked by `closed::k2` where every other road refuses a curved
  tool): brep-bench's spiroid — a tapered worm (`build::tapered`) hobbing a cone-faced face gear of
  30 teeth through `sweeps::cut_from` — 365 faces, its volume cadrs's within 1.7e-8, in 37 s with its
  STEP on four cores. Its walls are trimmed as a latent plug of five neighbouring tooth spaces, one
  closed shell of it turned into the 30 copies and those cut from the blank at once. Along the way:
  - **a branch runs on to the corner both walls share where it is born there**, read along the line
    its end runs on (`general::ended_at_corners`): a march stops short of the corner by its last step,
    not by the tolerance, and the same worm cut at its ends a rounding apart closed no shell;
  - **a piece of a trim proved off the sweep's boundary at a point of it nearer than a witness stands
    is off it** (`trim::trim`): a hair's reading misreads a wall where another stands nearer than
    the hair;
  - **a metered arrangement traces its meetings on every core** (`boolean`'s `meetings`), in order
    only where its budget stops it: under `cut_from`'s budget they were traced on one core;
  - **a vertex farther from a meeting's box than any reach is not on it** (`boolean`'s `points_on`):
    a blank cut by thirty copies at once inverted every copy's crossings onto each meeting.
  - **the contact's tracking lets a piece go only where its own roots are lost**, found by fuzzing
    the spiroid's neighbourhood (taper, pressure angle, teeth, the worm's place and extent, the
    blank, the parting, a turn of the whole): a period's end carries a piece onto one held from the
    other end (`smooth::Lives::turned`, `Lives::walked`; `Smooth::shift` now says which); a root is
    sought no farther than half way to its group's neighbours (`Smooth::root_between`), two of one
    group closed on one root losing only the one that jumped; a sign change of one group's `n · v`
    no held root accounts for loses that group's roots near it, not the other's;
  - **a sweep the arrangement read with its blank and refused is refused by what it read**
    (`recipe::plan`): every refusal on the smooth road was said as `Curved`, the node's own road
    asked without the blank, at the tool's first curved face;
  - **a stretch of a chain is walked by its length** (`Smooth::arc`, `Smooth::at_arc`), so its wall
    runs smooth as the chain's vertices pass along it: a worm parted from another turn was refused,
    its crest's sheet never fitted across.

- **A helical rack's tooth hobbing a gear is built by the general road** (brep-bench's minimal case
  of the spiroid's: a leaned straight tooth carried along the rack as the blank turns under it). Cut
  from a blank seen from a turn under a motion keeping every point's height along its axis
  (`closed::keeps_heights`), a face of the tool wholly past either end of the reach's cylinder bears
  no wall (`swept::general::Within::Level`; `candidates_within` now takes a `Within`, the shell's
  `(o, [inner, r])` its `Within::Shell`). 8, 14 and 20 teeth at a 15° lean take the volume the
  unleaned transverse section's gear does within 1e-12. Two faces' walls whose roots on their shared
  edge meet at a cut instant are given touching there. Under fourteen teeth the flank's wall folds
  back through itself within the blank, and:
  - **a plane meets a face family's wall of lines in closed form** (`ssi::intersect`, a line-run
    wall neither a ring nor closed): each chord's crossing, `u = α / (α − γ)`, over the stretches
    where the rails stand either side, fitted at the wall's own parameter — through the cusp the
    section has on the fold, where the march stopped 1.3e-3 short of the rail;
  - **a wall's warm foot held at the edge of its domain is believed only on its point**
    (`Sheet::inverse_from`): one settled on a fold's rail read a point beside it 1.3e-3 off the wall;
  - **a face's normal is read on its own stretch of a wall** (`Located::outward`, new; the trim's
    verdict and the judge's reading of a face's side): read on the whole wall, a flank's face was
    judged turned against its solid; `Located::read_surface` cuts a face family's wall to the face's
    grown stretch, as it cut a net;
  - **the trim reads the reach's own faces by membership alone** where it looks for a meeting it is
    missing: read as the sweep's boundary, the reach's cylinder within the sweep was the witness.
- **A ring's ends may lean** (`swept::trim::Reach::Turned` and `Sector` carry `lean`, each end the
  cone through its height on the axis rising `lean` per unit out; `heights` and `holds` read it):
  the thread road's ring hugs a cone-faced blank (a spiroid's face gear) as near as a flat one.
  **Breaking** for code building or matching those variants, which names `lean` (or `..`).
- **A section screwed along a cone** (`build::tapered`, the spiroid's worm) is built exact
  throughout, its corners conical helices (a `Curve::Trochoid` lifted along its
  frame's normal, its new `lift`). **Breaking** for code building a `Trochoid` field by field,
  which gives `lift: [0., 0.]`.

## [0.33.0] - 2026-12-04

- **A ball rolls onto a drafted curve's face** (#1097): `fillet::roll`, and so `rounds::rounded`,
  round an edge on the side `build::drafted` makes of a curve closing with no corner (an ellipse,
  a spline round on itself), which was refused for a `Blend` with no offset. The offset of a draft
  is a draft: `Surface::parallel` answers such a blend with the blend of the curve's parallels
  moved on, exactly (`has_parallel` says so), and none where it would fold past the curve's
  sharpest bend. `ssi::intersect` meets a draft with a plane square to its pull in its section
  there, the curve's exact `Curve::Parallel`, closed — so a pad's foot on its plate is that curve
  where it was a trace with two ends, and a round's spine round it is one closed curve. The
  drafted side is periodic along the curve (`Blend::closed`), a foot read across its seam as
  anywhere else. A `Curve::Parallel` of a curve closed on itself is read, and enclosed, on the turn
  its foot is written over, whatever turn it is asked on (it read off its sheet's domain a turn on,
  and its enclosure there settled no search). `ssi::same` knows two blends made alike for one
  surface. `rounds::rounded` rolls a lone edge closed on itself (it was sent to the surgery and
  refused as no line). A ball touching a face's surface past the face's own end is refused naming
  that face, where it read "rolls nowhere". No public item is added or removed.
- **A plane's cut of a screwed sheet is read off its patch beside a double root at once**
  (`SheetCut::on_patch`; brep-bench's swept/tetrahedron-screwed, 48 s to 1.9 s on four cores, the
  same solid to the byte): where the sheet's rulings turn parallel to the plane and back, `β`
  vanishing to second order, the halving that finds where the cut stands on its patch read `β` by
  its natural interval enclosure, which held nought over a stretch as wide as the square root of
  its own width and, within rounding of the root, over every stretch, so it kept twice as many
  stretches every second level down to its finest: 2.4 million, nine seconds for one plane's cut,
  forty-six of the build's forty-eight. A stretch's `α` and `β` are now the tighter of that and
  their Taylor forms about its middle, `u` the tighter of the quotient and its mean value, and a
  stretch whose `β` may still vanish is past the patch where the least `|α|` over the most `|β|`
  is past its bounds — the cut there either beyond them or run off to infinity.
- **An edge crosses a plane's cut of a screwed sheet in closed form** (`boolean`'s `cut_crossings`,
  read against a known meeting; the same bench case, 1.85 s to 1.55 s, the same solid to the byte):
  a line lying in the cut's plane as two curves on that plane cross (`query::crossings_in`), any other
  line where it meets the plane if that point lies on the cut, a helix or a cut of a sheet of the
  screw where their rules agree (`query::screwed_crossings`) — where each was sampled and polished,
  every polish inverting the cut, more than half the arrangement's edges' time. The search for where
  the edge meets the surface is still read beside them, its roots taken onto the crossings.
- **One error, from the innermost refusal to the door** (#1080). **Breaking:** every fallible function of the
  crate answers in `KernelError` — no signature returns `Result<_, String>`, and `From<String>` and
  `From<&str>` for it are gone, so the compiler refuses a bare string as an error (build one by its
  kind: `KernelError::failed`, `refused`, `new`). It carries, beside its kind and words, a
  `witness` (`Witness`: a point, a parameter, a point of a surface's parameters, a box), what it is
  `about` (`About`: a face, an edge, a vertex, a file's entity, a recipe's node) and the `phase` it
  stopped in (a Boolean's `"arrangement"`, `"selection"`, `"check"`; a sweep's stage); `at`, `of`
  and `during` add them, keeping an inner refusal's, and `saying` (now public) rewords it, keeping
  the rest. Two kinds are new: `Unproved` (a search proved nothing: `query::Refusal`,
  `util::isolate::GaveUp`, `ssi::Shallow`) and `Stopped` (a build past its budget). The typed
  refusals stay where a caller matches on them, and each converts into the one error keeping its
  witness (`query::Refusal`, `ssi::Shallow`, `util::meter::Stopped`, `util::isolate::GaveUp`,
  `swept::closed::Unbuilt`, `recipe::plan::Refusal`, `step_read::Refusal`, `step_read::sound::Unsound`,
  `step_file::Error`, `swept::sheet::Refused`, `swept::trace::TraceError`, `canal::Why`,
  `PointContactError`); so a refusal raised in `ssi` or `query` arrives at `combined`'s caller with
  its kind and witness, where it arrived as `Kind::Failed` and words. `Unbuilt::Failed` carries a
  `KernelError` (its `Debug` is the words alone, as before) and `From<String> for Unbuilt` is gone;
  `TraceError::Failed` likewise. Said, an error is its words alone, and its `Debug` its kind and
  words as before, so no message changes. `Complex::cell_at` answers `Result<Option<usize>, _>`:
  `None` on the complex's faces, the cells' refusal where they could not be found. The crate's other
  public `Option`s were read once (`docs/kernel-option-review.md`); those whose `None` refuses are
  converted where their callers' words are meant to change.

## [0.32.0] - 2026-12-03

- **Layers the suite holds** (#1079): each module stands in one layer — numerics, geometry,
  topology, operations, features, exchange, sweeps, the graph — and names only its own and those
  below it, which `tests/layers.rs` reads from the source. The surface is unchanged; behind the
  door, items moved to the layer they belong to: `topo::solved`/`second` and `query::curve_domain`
  to `geom`, `query::net_index`/`net_poles` to `nurbs`, `query::nearest_on`, `boolean::Given` and
  `give_all`, `Brep::mapped` and a face's name halves (`recipe::named_parts`, `joined`,
  `name_under`) to `topo`, `ssi::curvature_bound` to `enclose`, `offset::flat` and `step::written`
  to `geom`, `constant_twist::twist_of` to `trajectory`, the solid a face family bounds
  (`family::family`) to `build::family` with the recipe's `Family`, `FamilyWall` and `Spine`, a
  profile as written (`recipe::Section`, `Edge`, `Stroke`, `Writer`, `cubic::bspline_edge`) to
  `build::written`, `swept::canal` to `canal`, and a face's net (`step::face_net`, `OnNet`,
  `blend_net`, `tube_net`, `FIT`, and `EXACT`, the bar a fitted curve is held to) to `fit`; the
  recipe and `step` still name what moved out of them. `boolean::combined` takes two B-reps; the
  root's `combined`, a handle on either side, is `graph::combined`.  The sweeps' front doors that
  write or plan a node, `swept::sweep` and `swept::closed::cut_from`/`cut_from_within`, are
  `graph::sweep` and `graph::cut_from`/`cut_from_within` (the root's `sweeps` namespace names them
  as before), and the sector's readings of a recipe, `swept::sector::sphere_centres` and
  `blank_from`, are `recipe`'s. `section::Sectioned` reads a B-rep alone (`of_boundary`, the
  cutter's) and stands with the features; reading a recipe of revolutions, `Sectioned::of`, is the
  recipe's. No module names a higher layer, and the suite lists no exception.

- **A point is read in or out of a face by where it lies, whatever was read before**
  (`Located::face_place`, #1038): its foot on the face's surface is Newton's from the parameters
  in hand where that lies on the point, else the nearest of it, the surface's foot read cold
  (`Surface::inverse_cold`, crate-private) and Newton's from a grid over the face's parameters, so
  no warm start of a search reaches a place. Beside a wall's fold a point of its face 24 tolerances
  inside the fold rail was read out of it — Newton from the rail's point stalls there — and a
  point of the hypoid's flank read in or out by what the thread had read before.
  `Surface::foot_from` takes a swept section's foot by Newton from the hint alone, as a sheet's
  and a wall's.
- **A loft face whose rails are splines is written on the rails' own poles** (`step::blend_net`):
  a blend of lines and B-splines is `Σ Nᵢ(u) carry_v((1 − v) Pᵢ + v Qᵢ)`, so its STEP net is the
  rails' knots and poles along `u`, exactly, and each pole's path along `v` — two rows for a slide,
  exact; for a screw, its waves interpolated at degree nine on uniform knots widened past the ends
  and cut back, scaled to stand either side of the face, the least spans whose miss, bounded in
  closed form rather than sampled, is within `step::EXACT` (1e-9 mm), where the fitted net was held
  within `FIT` (1e-6 mm). Fitted on uniform samples, each pole count doubled until both directions
  held, brep-bench's spline bar screwed four turns through a rod ten times larger
  (`scale/spline-bar-screwed-through-rod-ten-times-larger`) was written on 197 890 poles (513 × 257
  and 257 × 257, 20.3 MB, its nets 1.8 s); on its rails it is 21 357 (168 × 63 and 171 × 63,
  3.2 MB, some 20 ms), the bar at its own size (`swept/spline-bar-screwed-through-rod`) 17 576 where
  it was 263 682, and the thread crest across a runout (`boolean/thread-crest-on-the-shank-across-its-runout`)
  642 where it was 16 443. The harness's reader reads the larger bar and the thread as it read
  them (5.6e-10 and 2.8e-10 off in volume and area, and 2.8e-9 and 8.5e-9), and the smaller bar
  1.7e-8 and 1.9e-8 off (7.8e-9 and 8.2e-9), the difference its edges' trim, not its net, which
  stands within 1e-9 mm of the face.
- **A public surface decided** (#1078). **Breaking:** what a stranger builds on is re-exported
  from the crate's root — the B-rep (`Brep`, `Face`, `Edge`, …), geometry (`Surface`, `Curve`,
  `Frame`, `BSpline`, `Net`, `Affine`, …), the builders (`prism`, `revolve`, `sphere`, …), the
  Booleans (`combined`, `Op`), sewing, rounds, offsets, measures, the mesh, trajectories and the
  solid graph (`Solid`) — and from the root's namespaces `region` (`planar` and `corners`),
  `sweeps` (`swept`'s sweeps and canals), `exchange` (`step::write`, `step_read::read`), `space`
  and `plane` (vectors); `build::offset` is `offset_profile` there. Every module is
  `#[doc(hidden)]`: its paths still compile, but they are not the surface, semver does not hold
  them, and any release may move them. Some 550 functions no caller outside the crate names are
  `pub(crate)` now, and the few that no one named at all are gone (`UvMap::is_identity`,
  `Complex::solids`, `Surface::axis`, `Pipe::spine`, `Screwed::rate`, `rings::fitted_unborn` and
  `stretch_point`, the swept tool's `placed`, `depth`, `patches`, `edges` and `creases`,
  `Tube::stretched`, `Screw::moved`, `Json::num`, `space::stable_normal` and four of `Grid`'s and
  `PackedGrid`'s methods). The surface is listed item by item in `api.txt`, which CI holds equal
  to the crate (`scripts/cad-kernel-api.py`, in geomsolver), and a release that changes no line
  of it is a patch release.
- **A sweep under a motion holding a point still is cut within the shell about it**
  (`swept::closed::cut_from` on the general road, `swept::trim::Reach::Shell`,
  `swept::general::candidates_within`, `Trajectory::fixed_point`): under two turns about axes that
  meet, the sweep is trimmed within the ball about their meeting just past the blank less the ball just within it, which the
  motion carries onto itself, and a face or edge of the tool that never enters it is no part of the
  contact. brep-bench's straight bevel gear cut by its pinion, whose toe and heel slide in their own
  planes as the tooth passes the middle of its mesh and which was refused in its trim after some
  twenty minutes, is built in about 8 s, its volume and area within 3e-11 of cadrs's: its caps never
  come within the blank's distance from O. **Breaking** for code matching `Reach` exhaustively.
- **`util::space::nearest_on_lines`**: the nearest points of two lines, conditioned where they lie
  near parallel, as `query`'s meeting of two line edges read them.
- **A writer's rules in the plan** (#1068 G4, `recipe::plan::Rules`, `Plan::rules`): a graph's
  writer brings rules that read what the kernel is not handed, asked of a planned body with nothing
  put on it and no late term before the kernel's own: they answer its stock and the cuts they take
  at once (`plan::Brought`), never building the stock's node, and every step they leave goes to the
  kernel's rules from what they built. **Breaking:** `plan::Rule` gains `Envelope`, `Region` and
  `Sheet` (the rules a drawing's classes of sweep are), asked first and ordered first.
- **`rounds::rounded` runs chains of straight rounds on over sharp corners beside curved faces**
  (#1075): a round may lie beside a cylinder along its ruling (its spine where the faces moved by
  `r` meet in its section), a corner's third face may be a cylinder, cone, sphere or torus, and the
  sharp edge it keeps any curve. Two rounds meet in the plane bisecting their axes; where one's arc
  turns further than the other's (faces at different angles to the one they share, or one of them
  curved) the ellipse ends at the shorter's far touch and the longer runs on past it, out on that
  face, to where its contact meets the sharp edge. A lone round runs out on a curved face along the
  curve its cylinder meets it in, traced through its rulings' points on it. A half cylinder's flat
  rounded along its side and ends, and two rounds meeting their shared face at 116.6° and 90°, are
  built (they were refused: "on a cylinder", "no mitre"). Rounds along curved edges (tori, canals)
  are still not built by the surgery.
- **`rounds::rounded` mitres two rounds whose corner's third edge stays sharp** (#1065, item 7): the
  two runs go on past the corner and meet in the plane bisecting the faces beside them, along the
  ellipse their cylinders cross in, the sharp edge shortened to where their contacts meet it. A
  box's top rim alone, a hexagonal boss's foot round its sharp uprights and a pocket's floor into
  its sharp corners are built (they were refused: "not every one is rounded"). Two faces meeting
  the shared one at different angles are refused ("no mitre").
- **`rounds::rounded` runs a round out on the plane of a corner's third face** where it is the only
  edge rounded there: its contacts end on the two sharp edges there, each shortened, and its end is
  the cylinder's section by the plane (a circle, or an ellipse aslant), taken into that face.
- **`rounds::rounded` closes a corner where one round meets two of the other convexity** (#1065,
  item 9) when the lone round's faces stand square to the face the pair share: the pair's ball
  rolls round the lone round on a torus of radii `2r` and `r`, the shared face keeping its foot. A
  boss's uprights and foot, or a pocket's uprights and rim, rounded in one call.
- **`Surface::Tube(frame, curve, r)`, the pipe of radius `r` about a plane curve** (#1076): `C(u) +
  r (cos v n(u) + sin v z)`, exact — point, partials, normal, foot (`inverse`) and signed distance
  in closed form, an offset a tube, moved, scaled and reflected as one, enclosed over intervals
  about a conic, meshed and cut like any surface, and written to STEP as a net fitted over its own
  parameters (`step::tube_net`). `Surface::tube` gives the torus about a circle. **Breaking** for
  code matching `Surface` exhaustively.
- **`rounds::rounded` closes that corner where the lone round's faces lean** (#1076, a drafted boss
  or pocket): the pair's ball rolls on the pipe about the ellipse its centre runs on, `r` off the
  shared face and `2r` from the leaning axis; the lone round ends on the plane halving that
  ellipse onto its cylinder, and the shared face keeps the pipe's foot ellipse. A lean of 60° or
  more, where the pipe would fold on itself, is refused by name. NIST CTC-02's drafted shell is
  rounded in one call.
- **`build::drafted` drafts a profile that is one curve closing with no corner** (#1065, item 10):
  an ellipse, or a spline round on itself. Its section at each ordinate is the curve's exact
  parallel (`Curve::Parallel`) and its side the ruled `Blend` between two sections — the drafted
  surface itself, not an ellipse with its semi-axes grown. It was refused, the curve "not
  drafted".
- **Two surfaces meeting in a small loop no edge crosses, at under a degree, are built**: the point
  where the march along both normals was refused as nearly touching is marched in both surfaces'
  parameters, as an edge's seed is. Two cylinders crossed square and sunk 1e-6 to 3e-4 into each
  other (radii 2 and 5.5, a loop 0.015 across met at 0.08°) were refused ("their meeting is
  ill-conditioned there").
- **A crossing of a general sweep's walls beside a rail it cannot be told from ends on the rail,
  where that holds** (`swept::general`, #1038): toward the corner it is born at, the walls meet so
  shallowly that a point within the tolerance of both stands anywhere within `tol / sine` of their
  meeting, and an edge of either wall lying on the other there is that meeting again. The crossing
  is kept to a point standing in both walls' faces, ended by a chord on the point where that edge
  leaves the other wall, and run on to the corner along the edge, so both faces part at a vertex
  they share — taken only where the chord, the edge's stretch and that point read on both walls
  and in both walls' faces as the trim reads them, each wall read on its faces' own sheet; else
  the crossing is carried on to the corner as before. What it gives is a tolerant merge, not the
  exact topology: at the hypoid's toe the last 1.46e-2 before the corner is handed to the fan's
  rail, and a sliver of the fan's face up to about 430 tolerances across, between that rail and
  the walls' exact meeting, is dropped (the exact topology is #1039). The hypoid gear's tooth space
  cut by its pinion was refused in the test profile ("the boundary is open along a rim edge") and
  in release with a fold root's arithmetic reordered ("a family's pieces do not close"); without
  the rule it is still refused with the fold root moved by 0, +1 or −8 ulps of its reach.
- **A meeting marched in both surfaces' parameters keeps to a few degrees' turn a step**: a loop
  smaller than its longest step was marched round twice and its hole cut twice from each face's
  area.
- **The kernel's tests are in the crate** (`tests/`, one test binary, with the fixtures they
  read): `cargo test` runs the kernel's own suite where the crate stands alone, and a release runs
  it from the package. They were in geomsolver's suite, reached through the solver, and the crate
  shipped a smoke test of five. `nalgebra` is a dev-dependency, the dense linear algebra's
  reference; nothing of it links into the library. A new feature, `slow`, turns on the tests of
  ten seconds to minutes and changes nothing in the library.
- **The kernel's contract is in the crate** (`contract/`, a file a layer): each rule under a
  heading that states it, with the tests that hold it named beneath. It was one file of 3,500
  lines in geomsolver's `docs/contract`; no rule changed in the move, and what a case read before
  its rule held is `contract/history.md`'s.

## [0.31.0] - 2026-12-02

- **An offset's faces keep the names of the faces they were moved from** (`offset::grown`,
  `shrunk`, `shelled`): each face's sweep is called what the face is, and a join (a tube about an
  edge, a ball about a corner) nothing. Every moved face of a block shrunk was called `far`, the
  name its sweep's prism gave its cap, and every moved face of a block grown `near`.
- **`offset::hollow`**: the hollow a wall `t` thick within a solid leaves, open at the faces given
  — the solid less the wall `shelled` keeps inside it; with no face open, the solid shrunk; with a
  wall as deep as the solid, a B-rep with no faces (it was an error, "no hollow").
- **A shell inward and rounded keeps what lies past a wall's edge**: a kept face meeting an open
  one at a convex edge whose faces lean over each other (a wall leaning over its opening, a boss
  standing on an open top) gets the tube about that edge and a ball at each end of it. It left a
  wedge of the wall out, so a plinth open at its top was hollowed past its wall.
- **`query::face_points` and `query::faces_through`**: a point well inside each of the faces of a
  B-rep asked for (`face_points(b, faces)`, meshing only those), on its surface, and the face of a
  B-rep through each of some points — so a face is named again in another build of the same solid,
  whatever order its faces stand in.
- **The recipe's `offset` node** (`recipe::Node::Offset`, `recipe::Offset`): a node built in place
  grown (`Offset::Grown`) or hollowed (`Offset::Hollow`, its open faces given by points) by the
  kernel's own offsets, the joins round, its faces named as its `recipe::Names` says (every one
  alike, or each for the face it was moved from and its joins as given). **Breaking:** a new
  variant of `Node`, so a match over it must take it.
- **`recipe::Node::unmoved`**: a source placed where it stands, the identity placement; a `Placed`
  node at the identity builds as its source, unmoved.
- **`ssi::cone_apex_of` is public**: a cone's frame, half-angle and finite apex; none for any
  other surface.
- **One solid graph, built by what its root needs** (#1068, `recipe::plan`, `graph`). **Breaking:**
  `swept::sweep` returns a node of a graph (`graph::Solid`) and builds nothing; `boolean::combined`
  is generic over a B-rep or a handle on either side (`graph::Operand`), so `sweep` then `combined`
  is planned: the sweep built only where the blank reaches, by the first rule whose precondition
  holds (a toolpath's pieces, the one arrangement, the shadow, the clip, the reach trim) or by the
  door — 4f4cd16's 49 sweep entries unchanged, each the same set as the sweep then the Boolean and
  within 1.2× of `cut_from`'s time (the coil spring 3.0 s for 36). The old `sweep` is
  `swept::door::whole`. `recipe::Node::Swept` is a sweep in a recipe; `recipe::plan::Plan` builds
  a recipe from its root, `Mode::Plain` (`SOLVENT_PLAN=plain`) with no rule; `cut_from` is the graph
  `blank − sweep` planned. A node's identity is what it is made of (`recipe::identities`,
  `Node::relabeled`): `StratumKey`, `Strata` and `Offered` are keyed by it, `recipe::made_of` is
  gone. The shadow declines a tool whose sheet folds, which it cut 8.4e-3 too much of a leaning
  ring's shadow by.
- **A ball rolled on across its faces' tangent seams** (#1065's second item, `fillet::roll_on`,
  `fillet::rolls_on`): where a rolled run's faces both go on tangent into other faces and the ball's
  contact crosses a seam in another section than the crease's vertex, the ball rolls on across
  every such vertex to where the crease comes to nothing, one canal changing face where each
  contact crosses its seam. Refused before (`seam_aligned`); brep-bench's drafted cross rounded all
  over, its inside corners rounded, is built — each canal within 1e-8 of the fill, the closing of
  the cross by the ball — and walked from the same end whichever run asks, so the pieces of one
  crease lie on one surface.
- **A varying round runs into a tangent seam, and creases** (#1065 item 3, `fillet::roll_varying`,
  `roll_varying_creased`, new): a run that ends where a face goes on tangent from one of its two is
  cut off in the section of the ball over the seam, as `roll` cuts one, instead of being refused as a
  tangent chain; and `roll_varying_creased` takes the points of the edge where the radius's rate
  jumps, the canal fitted between them and joined there, a crease of its net. brep-bench's
  `fillet/pocket-floor-round-eased-through-tighter-corners` — each side rolled 6 at its middle eased
  to 4 at the seams, each corner `roll`ed at 4 standing, the eight glued into a ring and filled in
  at once — is its closed forms to 1e-10 (it was refused). `fillet::joined` (new) glues rolled
  pieces into one chain at the sections they share, at the bar the recipe joins them at.
- **A pocket's floor rolled round an obtuse corner as tight as its ball** (#1065,
  `fillet::holds_ball_by`): a point a run's end has cut away — past the section through a tangent
  seam, within that cut's reach — is none of the ball's band. The floor's edge with the wall past a
  150° corner rounded to the ball's radius was taken into the band, where the canal runs on beyond
  its trim, and the floor refused; the tray is now its closed form.
- **A Common with a rolled round finishes** (#1065, `meeting::ridge_branches`, `ridges_from`): the
  hand's bounds along a ridge read their bend off a grid of an eighth of the reach and the slope
  from the foot's gradient, not differences at `1e-6` of the reach over a spline's numerical foot
  (whose noise read a bend near 300 for 0.3, and took up to 65 536 stretches per ridge point), and
  the ridge's Newton stops at the foot's noise floor. CTC-02's band in common with its hub's rolled
  round, which did not finish, is built in 3.6 s (a whole turn in 15).
- **A seed off a face is no point its meeting is stuck on** (#1065, `meeting::marched`): a seed must
  lie within both faces' boxes of parameters as well as on both surfaces. Two bands in common with a
  rolled round at once were refused as "a torus and a bspline meet at 0.40°", a seed from the other
  sector's touch lying on the round's surface past its face; they are now the two apart.
- **A straight crease's tube is seamed into the material** (#1065, `offset::tube`): along the
  faces' normals' sum turned inward, not where `Frame::about` laid it, 1.2e-3 rad off a drafted
  face and so within tolerance of where the face moved touches the tube. A drafted box grown (CTC-02's
  cavity opening), refused as "a piece of a cylinder touches `near` … along no face of either", is
  Steiner's polytope formula to 1e-9.

## [0.30.0] - 2026-12-01

- **The rack's road reads a face gear's worm within the ring it cuts, and says why it cannot build
  it** (#880, `swept::generated`). **API:** `swept::trim::Reach::Turned` and `Reach::Sector` gain
  `inner`, the radius of a hole about the axis (zero for none): the reach a ring, its solid the
  ring's prism, a box within the hole not reaching it. **Breaking** for code building or matching
  those variants, which names `inner` (or `..`). The road reads within the blank's ring
  (`closed::radial_least`, a lower bound on how near the blank comes to the observer's axis), takes a
  thread whose band meets it in stretches each within the thread's length or wholly past an end
  (`Thread::stretches`), reads a point of the endless thread as the thread's only where the slide
  has carried it between the ends at its instant (`Rack::exists`), gives each run of elements its
  own window of turns (`window_of`), and asks over each window that every face point touch at an
  instant and every fan lie between its faces' instants (`touching`), refusing by name where not.
  brep-bench's `swept/helicon-face-gear-hobbed-by-its-worm`, refused before by the general road as
  curved at a corner of the worm's end (which no point of the ring ever meets), is now taken by the
  rack's road and refused there: a flank of its worm has points whose normal is square to the
  motion's change over the roll, touching at no instant, across which the crest corner's fan lies
  on the two rays outside its faces' instants. The worm wheel is built as before, to the bit.
- **The tube road's depth bounded from its second order** (`tube::Depth::second_order`,
  `Tube::far_floor`): where the Lipschitz floor does not clear a cell of a sheet or an end pose, its
  depth is floored by the tool's depth's second order along the chart — the chart's rates over the
  cell, the gradient's turn over the roll by the motion across the meridian, the far cover's least
  less that loss proved over the cover's own stretches — and ceilinged by the covering instant's own
  depth. Beside a near miss the length of a rim (the near-orthogonal tumbles) the search clears
  cells at the band's width, not the gap's: 5.2 and 6.2 million certified covers fall to 142 000 and
  154 000, the tube road 352 s and 561 s to 13 s and 16 s, their solids the same to the bit. The
  Lipschitz floor now subtracts the cover's `within`, and its reach is no less than the chart's
  rates prove.
- **A path of pieces with a screw among them is swept** (#880 K1): `swept::sweep` (and
  `closed::closed`, `closed::cut_from`) took a path of pieces only where every piece was a slide or
  a turn, and sent one with a screw among them to the road for any other motion, which refused a
  bar. Where every piece is a constant twist, placed or not, and one is a screw, each piece is now
  swept alone by the road that takes it, the sweeps united by the ordinary Boolean in the path's
  order, and the union judged against the whole path. brep-bench's
  `swept/square-thread-with-a-run-out` is one sweep and one cut, its workaround gone.

- **The judge reads a hair either side of every face** (#880 K1): `swept::closed::judge` read a
  built solid at a jittered 8³ grid over its domain and at its cells' own points, so it read a
  wrong part only by its volume; it now also reads, at a 2 × 2 grid of each face's own points, a
  point a hair either side along the face's outward normal against the sweep's membership, and a
  face off the swept boundary is refused `Wrong` wherever it stands. The bull nose along a line,
  an arc and a line, built 0.70 over its sweep of 1523.47 and passed, is refused so. A point read
  outside the domain's box is held by nothing: a hair beside a face a trim's reach box cut the
  sweep at is no member's. `swept::dump` writes and reads a trace by its two surfaces and its
  points.
- **A cylinder touching a torus round a meridian meets it beside it too, and two tori touching so
  are read with the gap their touch says** (#880 K1): `ssi`'s cylinder along a torus's middle
  circle at the tube's radius gave the meridian alone, leaving out the two curves where the tube
  bends away from it (`c + (R − q) w ± 2√(Rq) a + h z`, now in closed form); and two tori touching
  round a meridian read their crossing from the centres' last bits, which four ulps off the touch
  closed it into a loop short of the meridian. brep-bench's `swept/bull-nose-along-line-arc-line`
  builds through `swept::sweep` to its closed form to 1e-9 (it came out 0.70 too large, a join's
  slide corner parted from the turn's torus nowhere), and a bull nose turned from any starting
  angle builds its sweep.

- **A face's mesh never folds on itself, and a boundary chord that sags across its face is halved**
  (#880): the mesher put a refining point at a triangle's middle even where the triangle was a few
  ulps thick, so the point rounded onto its side and the flips about the triangle of no area left
  turned over it folded the face's triangulation; it now puts a point only strictly inside its
  triangle. And a side of a face's loops whose image across the face — read at its middle and
  quarter points in the face's parameters — stands off the chord in space by more than the bar,
  which no point inside can mend, asks its edge's chord halved, as a facet turned against its
  surface does. brep-bench's `swept/tumbling-torus-crossed-union`, graded wrong for its triangles
  (70 edges unmatched: one face on the reverse member's sheet drew 1124 triangles twice), meshes
  closed and within the bar.
- **New: `swept::sweep(tool, path, roll, tolerance)`, the front door** (#880 T6): the closed solid
  `tool` fills under `path` over `roll`, with no blank among its arguments, its rows or its
  refusals; a cut from a body is that solid subtracted by the ordinary Boolean
  (`boolean::combined`, `Op::Cut`). It asks the blank-free roads `closed::closed` asks — the
  quotient's closed forms and shadow for a whole turn, the closed class's arrangement, the
  contact's road, `planar_solid` and `upright` for a motion keeping a plane, and K2's sheet, the
  general road and the ring and tube roads for any other motion — each build judged as before, and
  refuses by `closed::Unbuilt` with its witness. Membership's bar is its own (`swept::door::bar`: a
  thousandth of the least radius the tool's round faces and curved edges hold, or of its size);
  a caller with a bar of its own calls `closed::closed`. Of the 66 brep-bench entries that called
  `closed::cut_from`, 49 build through it and the Boolean to the same outcome, volume and area
  (docs/swept-solid-design.md §14); `cut_from` and `dispatch::sweep` are unchanged.
- **A cell of a sweep's arrangement straddling the swept boundary is refused, and a given spline's
  end is a crossing only where it reaches another curve** (#880, `swept::closed`'s `arranged`,
  `boolean`'s `ends_on_one_another`): a bounded cell holding a closed candidate's face on both
  sides, membership differing a hair either side of it, is a meeting the arrangement missed; classifying it by its
  first point built the half drum leaning to a turn's axis turned 100° 1% short (38.214 against
  38.592) past the judge's grid — now `Unbuilt::Unsettled` at the face. The cause: from 0.6.0 an open spline among a given meeting's curves was taken as crossed at its own
  ends even where they reach no other (a level cap's meeting with a contact's turned surface,
  ending where it leaves the faces), leaving a piece of the end pose's flat end and of its rim's
  ring unparted. The half drum is built again, to its worked volume within 1e-9.
- **The generating class reads a drafted corner by its conic** (`swept::read`'s `Tool::read`): a
  spline edge between a plane and a cone, or two cones, is refused as a drafted corner only where
  it is one quadratic span; a hypoid's crown space, whose cones about parallel axes meet in a
  fitted spline, is admitted again.
- **A plane's cut of a screwed sheet beside its pole is read on its patch, and a meeting's curve is
  dropped as far only by proof** (#880): where a plane through a screw's axis cuts the sheet a
  nearly radial line screws into, the cut's whole stretch on the patch can be a ten-thousandth of
  its parameter wide beside the pole where the ruling runs parallel to the plane. Its speed is now
  read over the stretches where its `u` enclosed may lie on the patch (`SheetCut::on_patch`), not
  at even samples only, which missed it and read nought (its span then dropped as shorter than the
  tolerance); and the Boolean leaves a curve out as far from both faces only where its enclosures,
  halved where one reaches their box, are each proved clear of it, not where samples taken over
  `[0, 2π]` of a curve whose parameter runs over `[0, 1]` missed the box. brep-bench's
  `swept/frustum-screwed-across-ring-sector`, refused as built wrong (`Unbuilt::Wrong`) with its
  groove's walls uncut by the sector's end at polar angle 0, is built, to its settled volume and
  area within 1e-8.
- **A crossing of a known meeting the search left is a root still** (`boolean`'s `on_known`,
  `with_crossings`): where an edge's crossings with a meeting given or found are only sampled, the
  search's roots are taken onto them as before, and each crossing no root was taken onto or
  stands near is kept too — the edge passes through a curve lying on both surfaces there. A touch
  is a double root, which the search reads by no change of sign: the seam of the cylinder a box's
  inner face sweeps under a screw, crossed by the helix the sheet of its lower edge touches that
  cylinder along, kept one crossing of three, the helix ran across the seam with no vertex, and
  the face either side was spliced into one with two outer loops. brep-bench's
  `swept/box-screwed-inside-a-tilted-rod`, refused ("loop 1 turns the wrong way"), is built, its
  volume and area within 2e-11 and 4e-11 of the untilted tunnel's.
- **A plane face sliding in its own plane at an instant, on the general road** (#1040,
  `swept::general::sliding`): where a face's normal lies along the motion's axis and the face moves
  nowhere off its plane, its `n · v` nought all over it, the instant is found per face (its line's
  way turning over there), the roll cut there, each side's reading at the instant taken as its limit
  — the face's `n · v` its first rate, its fold its third — its wall parted there, and the face posed
  there a candidate of its own, given its meetings; refused by name where a face slides over a
  stretch of the roll. A stretch's end whose whole line's fold passes at once (a plane through a
  fixed point of the motion) has its kept part read a grain within. brep-bench's straight bevel gear
  cut by its pinion, which hung halving its caps' walls toward the instant until its memory ran out,
  now reads its candidates and is refused in its trim ("a family has a hole in no piece"); not yet
  built.
- **The near-orthogonal tumbling tori are built by the tube road** (brep-bench's
  `swept/tumbling-torus-near-orthogonal` and `…-thick`, both refused before): a torus whose end
  poses stand 1.26e-3 apart, each end torus all but on the other. A far cover's least is settled in
  the basin `depth::cover` names (`tube::Depth::least`) where the cover's reading, good only to its
  `within`, would stand the depth's zero past it: where the cover meets the sheet at a grazing
  angle, 8.8e-4 a unit from parallel, that reading stood the zero 1.9e-5 off the branch the march
  follows, and the march stalled. A curve that fits short read evenly is fitted again where it
  misses, its spacing graded (a trim turning on a radius of 8e-5 in a run a unit long). The end
  poses' meeting ends at the vertex its end's role names, and a window's cuts stand clear of every
  trim's chords, not its points alone. Both 12 faces, their volumes cadrs's to 1.5e-8 of themselves.
- **Faces drafted** (`draft::drafted`, a `Draft` of a pull, a neutral plane and an angle): faces of
  a solid turned about where they cross the neutral plane until they lean from the pull by the
  angle — a plane about its neutral line, a cylinder about an axis along the pull into the cone
  through its neutral circle — the faces round them run on or trimmed to meet them. Built as
  `defeature::deleted` is, on the arrangement of the solid, each drafted surface and each face
  round a drafted one run on: the wedge each face sweeps is the cells between its surface and its
  drafted one reached from its pieces across nothing that bounds its sides, given up where it
  leans in and taken in where it leans out. A draft about a plane crossing a face leans it out
  below and in above, or, `parted`, each side away from the plane, creased at it. Sides drafted
  until they close over a top and meet in a ridge (a hip roof, an L's and a T's arms) need nothing
  of their own. Every one of brep-bench's 15 `draft/` cases is built so, to its closed form, where
  each was a workaround before (a profile drafted as it was extruded, or a solid kept inside each
  turned plane). The stages faces deleted and faces drafted share — classes of faces on one surface, the
  reach, the sheets run on, the healed selection — are one each in `defeature`, and a complex an
  arrangement builds keeps the point inside each piece it placed the piece by (`Complex::inner`).
- **A line or a conic crosses a traced curve of two algebraic surfaces where it meets both**
  (#1054, `query::crossings_in`): its roots on each surface in closed form, kept where they stand
  within the reach of the trace, and an end of the trace within the reach of the carrier a
  crossing there — no search along the trace. It is read on the carrier's plane or cylinder only
  where it lies in both surfaces. The bull-nose swung partway into a ring sector (brep-bench's
  `swept/bull-nose-swung-partway-into-ring-sector`), whose floor's circle met a trace ending where
  both tori touch the floor, builds the same 15 faces, volume and area in 4.2 s for 6.5.
- **A stretch is off where the function's own enclosure excludes nought** (#1054,
  `util::isolate::Function::over`, new, `Iv::ANY` by default; `Slope` reads it besides the interval
  slope): a conic's form along it is enclosed by its Taylor model, which proves a stretch beside a
  touch of the fourth order off where the slope's form read twelve thousand stretches round it.
  A swept member stops halving a stretch that cannot put a point inside by more than the sag.
- **An ellipsoid grown, shrunk and hollowed on its exact net's offset** (#1061, `offset::on_nets`):
  a face on an affine image is put on the image's exact net (`step::face_net`, the net a file
  writes it as), whose offset is read exactly by `Surface::Offset`; a seam it alone uses is laid on
  the net's own row. brep-bench's oblate spheroid grown, oblate and prolate spheroids hollowed, and
  a box with a spheroidal cavity grown and shrunk, refused before ("a affine has no offset in
  closed form"), are Steiner's polynomials to 1e-9. `step::face_net` ends a sphere's meridian at a
  pole on the axis exactly, so the net's pole row is one point.
- **A sheet's offset is enclosed** (#1061, `enclose`): its point and unit normal from the sheet's
  partials, by Weingarten's equations from the net's second partials, and beside a row collapsed
  to a pole from the net divided by its collapse (it enclosed nothing), so a ray's crossing of an
  offset is certified as any surface's — a hollowed spheroid read back in 1.4 s, where it took
  48 s. A box against a sheet's offset is excluded where `|C − S|²` misses `d²`
  (`isolate::System::excluded`).

## [0.29.1] - 2026-11-30

- **An edge running along a known meeting for a stretch is read there by construction**
  (`boolean`'s `on_known`, #990's rule): where a curve of the meeting lies along the edge all its
  length, longer than a touch could stand within reach of the surface, the stretch between its
  ends' feet is a run, its ends the edge's roots and its curve no crossing, and the search reads
  only the rest (where every other crossing is a closed form, nothing). A closed edge whose seam
  the meeting misses was read whole by the search, which proves a run only piece by piece:
  brep-bench's bull-nose carried along a spline, its mill's top rim along its sheet's start rim
  for half a turn, took 38 s, and now takes about 1.1 s, its file the same to the byte.
- **A net's box reaching past its domain is enclosed by its restricted Bézier forms** over the part
  within (`enclose`'s `Net`), its partial across each edge it passes held with nought — the net
  read there as it is, clamped, as a curve's box already was. A search's box rounded outward a hair
  past a sheet's rim fell back to de Boor in intervals, looser and many times slower.
- **Less held, less read again**: a polynomial net's flux table (`props`'s `Prefix`) keeps each
  column's basis rather than every row of the net at each of its nodes (70 MB of a fitted sheet's
  flux), reading the rows a span at a time as a column is filled, and reads the basis in `u`
  across a span once for every node of every column; a
  bounding-volume hierarchy (`util::bvh::Bvh`) holds no more than it needs, its items no longer
  grown by doubling and its nodes not one an item, which a net's kept indexes held for as long as
  the net; a STEP file is written in place behind its header rather than copied behind it; a
  swept sheet's fit reads each point of the contact once over all its rounds
  (`swept::patches::fitted`); and a tool of revolution's ray stops at the first element it leaves
  through. Every file brep-bench's cases write is the same to the byte.
- **A meeting that leaves a seam and comes back to it from the same side is laid as edges within
  half a period of their chords** (`boolean::unstrayed`). An edge's curve is read on a periodic
  face on the branch nearest the line between its ends' parameters (`Pcurve::Inverse`); a stretch
  of a meeting whose walk over either surface strays more than three eighths of a period from that
  line is cut at its middle, at a vertex of its own, until none does. Two cylinders crossing
  askew, a plate cross-drilled through its holes, and a coil united with a rod through it (brep-
  bench's boolean/skew-cylinders-united, boolean/plate-cross-drilled-through-its-holes,
  sweep/coil-united-with-a-leaning-rod) were refused with "a cylinder has a hole in no piece": a
  stretch two hundred degrees round from the seam and back read a period off past its middle.
- **An edge's walk over a face halves any step that turns a periodic parameter by more than an
  eighth of its period** (`FaceCut::internal`): a circle passing 9e-5 from a ball's pole, walked in
  32 steps, read as no turn round the pole (brep-bench's
  singular/ball-dimpled-a-hair-from-its-cutters-pole, "a sphere's pieces do not close").
- **A section carried by a slide or a screw is searched for meetings no edge crosses**
  (`ssi::derivative_bounds`, now public, bounds a `Blend` of lines, circles, ellipses or polynomial
  splines in closed form; `ssi::searched_over`). Walked over its own patch against an analytic
  surface's signed distance, a coil's tube is met by a rod passing through it in every loop, where
  only the loop crossing the tube's seam was found and the union was built 1.5e-3 off.
- **A cone's apex another surface touches there alone traces nothing** (`ssi::apex_alone`): where
  the other's tangent plane at the apex leaves every generator of the nappe to one side by more
  than `SHALLOW`, the apex is a point met, known to the search for unseen meetings. A cone stood
  on its apex, leaning, on a block's top or a ball (brep-bench's
  tangent/wide-cone-tip-on-a-block-aslant, tangent/cone-tip-on-a-ball-aslant) was refused: the
  trace from the apex marched along a cross of gradients the apex does not have.
- **A trace's end gives way in its fit only to a seed at its own place** (`ssi::fitted`): a grid
  seed a quarter of a step inside a touch took the touch's place, and two branches of a saddle's
  meeting with its tangent plane ended 0.013 short of it (brep-bench's
  singular/saddle-drum-cut-level-through-its-saddle).
- **A sheet lying on another surface is that surface** (`ssi::same`): two flat nets in one plane
  however parameterised; a net on a cylinder or a ball, `W² F(S)` bounded over each span from its
  Chebyshev points; a line along a cylinder's axis at its radius screwed about it (a thread's
  crest on its shank). brep-bench's nurbs/flat-bspline-slabs-united,
  nurbs/drum-in-a-nurbs-sleeve and boolean/thread-crest-on-the-shank-across-its-runout were
  refused as two surfaces meeting at no angle.
- **A sheet that is a cylinder meets as its cylinder does** (`ssi::sheet_cylinder`): a line
  along a screw's axis screwed about it is read as the cylinder by `same` and for its meetings, exact — a
  thread's root and a point's cone in a circle (brep-bench's parts/threaded-shank-run-out-and-pointed,
  where a trace of the root ended past the band's rails and the cone's cut did not close).

## [0.29.0] - 2026-11-30

- **A spline closed on itself with no corner is periodic** (`BSpline::periodic`, a new field:
  **breaking** for a caller that writes a `BSpline` out field by field, who adds
  `periodic: false`). `BSpline::looped` reads a spline whose ends are one point with one tangent
  (`BSpline::closes`) round its domain: clamped, its parameter taken modulo the domain's width in
  every evaluation, `Curve::period` its width; `segment` of a stretch across its seam and
  `unrolled` (turns laid end to end) are splines not read round with the same points at the same
  parameters. A profile's loop that is one such spline is read round (`build::walks`), so a prism
  or a revolution of it is closed round it, as of an ellipse, and a chamfer or a ball runs whole
  round its rim: brep-bench's chamfer/spline-boss-rim is built to its closed form, where "the
  meeting … does not close" refused it, and an ellipse written as a rational spline chamfers and
  rounds as the exact one does. A foot on a sheet closed along `u` (`Net::closes_u`) is taken
  round it, not onto its end spans' polynomials (its tangent across its closing line one way, a
  crease no period), and what is read off a periodic spline's knots and poles over a stretch past
  its seam (`poles_over`, `enclose`, a plane's crossings, `query::samples`) is read on that
  stretch's own points, not the domain's end clamped. A chamfer's flat that doubling every stretch
  does not fit is halved further only where it still misses (`nurbs::fit_net_refined`): along a
  cubic it is once continuous at each knot. A flat doubling fits is fitted as it was. An edge
  running round a periodic spline's seam is written to STEP on its own stretch.
- **A fillet's canal is its ball's arc across, exactly, and fitted along only where it misses**
  (`fillet::canal_fitted`, for `roll`, `roll_varying` and a canal beyond a seam): each section one
  rational quadratic span (two past 120°), three poles across; along, its rows the cubics through
  sites halved only where the net misses the canal (`nurbs::fit_refined`), a run going on tangent
  into another face fitted piece by piece, joined at that section. The round of brep-bench's
  fillet/bezier-dome-one-edge is 143 × 3 poles, where it was 257 × 65; the rounding cases of
  brep-bench write 10.2 MB of STEP, where they wrote 112.4, in two thirds of the time. Fitted to
  a tenth of the boundary's own tolerance however loosely the caller reads it. A contact is a
  polynomial curve, an end's arc a rational one. fillet/vane-on-a-spherical-crown is refused
  where it was built: a trace of its end's canal cut at a section ends 1.2e-6 short of the vertex
  where the canal's contact crosses that section.
- **A B-rep carries the meetings of its surfaces known by construction** (`Brep::given`, a new
  field): a round's piece gives each contact as its canal's whole meeting with the face it rounds
  (`fillet::canal_given`, analytic faces), every arrangement lays its operands' with no search,
  and a Boolean's result, a trim, a split's cells, `glued` and `Brep::join` hand them on while a
  face still lies on the canal; `Brep::moved` and `Brep::reflected` carry them. A tangency the
  march refused as ill-conditioned is laid as given. **Breaking** for a caller that writes a
  `Brep` out field by field, who adds `given: Vec::new()`.
- `nurbs::fit_refined_from` (a refinement from given sites) and `BSpline::joined` (two clamped
  curves meeting end to end, as one).
- **A rational net is boxed and enclosed as tightly as a polynomial one** (`query::net_index`,
  `enclose`): its spans' Bézier forms in homogeneous coordinates; a point's foot on it searched
  from its nearest spans, by Newton's method not stopped by its seam or its poles.
- **A plane is not taken to coincide with a sheet past the sheet's edge** (`meeting::ridges`):
  the #717 refusal asks that the point lie on the sheet itself (`Surface::off_patch`).

## [0.28.1] - 2026-11-28

- **A worm's sheets are charted by the observer's slices, on sites halved where they miss**
  (#1045, `swept::generated`): the observer's turn and the slide along the thread's axis keep a
  point's height along the observer's axis, so each sheet is charted over its fraction across and
  the height, the turn at which a generator's point stands at a height read in closed form; a face
  ending the run is charted out to a cylinder halfway between the reach and where the slices end.
  Each element's sites are halved only where a point between two misses the quarter tolerance,
  not doubled all over. A worm wheel's flank: 23 × 45 poles, where over the turn it was 65 × 257.
  Sheets the slices cannot read are charted over the screw's turn, as before.
- **A point's side to a swept tool is read off its nearest feature** (#1045, `swept::member`), the
  winding number only where the mesh is no closed manifold there; a mesh's sag is measured in runs
  of neighbours, each search started warm. Together with the slices, the worm wheel is hobbed and
  written as STEP in 1.6 s on four cores (29 s before), its volume and area as they were.
- **STEP writes a pcurve only where the curve in space does not say it** (#1045, `step`): a seam's
  two, one a reader would not read off the edge's curve walked onto its face, and the kernel's own
  spline in a face's parameters where the curve in space was fitted to it. Every other edge is
  written as its curve alone, no `SURFACE_CURVE`. Every pcurve is planned on every core before any
  is written, so the file is the same byte for byte. A fit stops at a spline's knots only where the
  spline is no more than once differentiable, and every real is written as the shortest that reads
  back to it. The worm wheel's STEP: 10.2 MB, from 108 MB.
- **`topo::Feet`** (new): a use's pcurve read at many parameters of its edge, each inverse foot
  found once.

## [0.28.0] - 2026-11-28

- **A worm wheel hobbed by its worm** (`swept::generated`, new; brep-bench's
  `worm-wheel-hobbed-by-its-worm`, refused before). A tool a screw carries onto itself — every
  face a screw's sheet of one generator, its ends planes square to the axis (`Thread::read`) —
  turned about its axis seen from a turn is the endless thread slid along the axis wherever its
  ends play no part, so each point of a face touches at one instant, read in closed form
  (`Rack`), and each face's sheet and each convex corner's fan is exact at every point, nothing
  traced. `closed::cut_from` takes this road before K2's and the general road's, where the roll is
  whole turns of the observer and whole leads of the slide; where one copy of the period stands
  apart from its neighbours it trims one tooth space within its sector and patterns the cut. The
  worm wheel's volume and area are cadrs's within 1.8e-9 and 3.1e-9, in 25 s on four cores.
- **`trim::Reach::Sector`** (new): one sector of a cylinder about an axis, a sweep's copy trimmed
  within it alone. **Breaking** for code matching `Reach` exhaustively.
- **`pattern::pattern` takes a sector through its axis**: what its two sides share (the axis) is
  left out with them, so a solid disc's slice patterns into the disc, refused before ("across a
  side, a plane meets a plane").

## [0.27.0] - 2026-11-27

- **A traced meeting is a smooth curve, its rates exact and its enclosure proved** (#1034,
  `traced`, new). Between two of its points a trace is the quintic of the arc length through both
  with the meeting's tangent `∇a × ∇b` and curvature vector in closed form there
  (`Surface::bend`, new: a surface's normal curvature along a tangent), pulled onto both surfaces;
  its pace runs on through every point. `Curve::d1` of a trace is `T (T · g')` at the point, not a
  difference of two projections, and `Curve::d2` its second rate, no longer nothing: a spiric
  section's and two crossed cylinders' curvature agree with their closed forms to 1e-9. Its
  enclosure is proved where both surfaces bound how fast their normals turn
  (`ssi::curvature_bound`), so a Boolean through a traced meeting of analytic surfaces is proved,
  not measured. A torus cut aslant grows (`offset::grown`), refused before: its volume and area
  are Steiner's to 1e-9. `Traced`'s fields are as they were, but it is built by `Traced::new`
  (it keeps what it reads at its points, once).
  `Meter::crossings` is new.
- **A trace's parameter runs evenly along its length** (#1034): its `m` stretches still run over
  `[0, m]`, but each point stands where the length run to it puts it (`Traced::parameter_of`,
  `parameter_at_index`, `index_at`), not at a whole number, so the speed is the same everywhere.
  A trace moved, reflected or mapped by a similarity keeps its parameters at its points
  (`Traced::carried`); under any other affine map its image is a `Curve::Affine` of it.
- **STEP writes a trace as a cubic over its own parameter**, as any smooth curve: `Along` and the
  polyline written where no cubic closed in are gone. Where no cubic holds a trace within the fit's
  bar (a kink beside a touch, `Traced::kinks`, now public), the cubic within the least bar `MOST`
  pieces hold, which the file states. A loft face between traced rails is fitted as a smooth net,
  and `nurbs::fit_net_broken` is gone.
- **Two meetings' crossing is polished by Gauss–Newton** (`meeting::crossings`): after alternating
  feet, which close in by only `cos² θ` a step where the two cross at a shallow angle, a coupled
  step on both parameters. The ball-end mill screwed keeps every cell, and the cube tumbling 10°
  either way, refused in its trim before, builds.
- **A traced meeting is read on the layers its march walked** (`geom::Traced::feet`): a point of a
  traced curve between its marched points is pulled onto each B-spline sheet from the foot of its
  nearest marched point, those feet read once and carried along the curve, where it was pulled from
  the thread's last foot on the sheet — on a sheet that comes back near itself, whatever layer the
  thread had read last. The crossed tumbling tori's Booleans were right, wrong or refused as their
  cores' order fell; they now hold inclusion–exclusion to 1e-8, the same on one core or four, in
  about half the time. `Traced` keeps them beside it (`Feet`), built by `Traced::new`; every
  reading of the curve (its point, rates and the points read once) takes each sheet so.
- **The faces on one sheet's net that share no edge are written on one surface** (`step::face_nets`,
  public; `step_check` reads it too): each face's own stretch of its net (#1013) wrote the poles
  where the stretches overlap once a face. Faces are taken in the order written into the first
  stretch of their net none of whose faces they share an edge with, where it then holds no more
  poles than the two apart; two faces sharing an edge, or of two lumps, are never on one surface. A
  net several faces share is written once. Of brep-bench's 538 files seven are smaller — the crossed
  tumbling tori's forward member 24.1 MB to 21.7 MB, the reverse 350 MB to 298 MB, their union,
  intersection and difference 126, 220 and 236 MB to 117, 202 and 233 MB, `integration/benchy` and
  `swept/tumbling-torus-half-turn` by a surface or two, each measured the same — and the rest the
  same to the byte.
- **A ball whose radius varies along the edge** (`fillet::roll_varying`, new): at each point of the
  edge the ball of the radius a law gives there, touching both faces with its centre in the plane
  square to the edge; its canal fitted as `roll`'s is and the run cut off at its ends. brep-bench's
  fillet/variable-radius-semicircular-rim, refused before, builds to 7e-11; the straight edges
  (fillet/variable-radius-edge, -concave-edge, -obtuse-edge), built before round the kernel as
  sheared cones, build by it to 7e-11.
- **A side of faces cut from one sheet is one side to the ball** (`fillet::roll`): faces whose
  B-spline nets go on one into the next along `u` are read together, the ball rolling on the offset
  of the nets joined, and the side's strip laid one face on each. fillet/nurbs-cylinder-rim, refused
  before ("a fillet's run cannot be cut off where it ends"), builds to 5e-11. `Net::joined_u` is new.
- **How nearly flat is too flat is the ball's to say** (`fillet::roll`): faces turning less than a
  degree were refused whatever the radius; now a round is refused as too flat only where it stands off
  the edge by no more than a hundred times as far as its centre is read. fillet/nearly-flat-ridge
  (179°, radius 180) builds to 3e-15.
- **Rounds together lose what they close to nothing** (`rounds::rounded`): a round whose two
  corners' balls are one vanishes, and a face its rounds close to no area is gone, its two rounds
  meeting along the line. fillet/plate-full-round builds to 4e-16; a face rounded away entirely is
  refused by name.
- **A face the round swallows** (`rounds::rounded`): where edges cannot be rounded as they stand and a
  face lies between two of them, the face is deleted, the edge left rounded in their place, and the
  answer kept where the face is gone from it. fillet/round-swallowing-a-tiny-face, refused before
  ("larger than `flat` can hold"), builds to 2e-16.
- **A small cell is a cell by its own measure** (`complex`): a shell under `1e-12` of the whole's
  cube holds a volume where it holds more than its area times the tolerance. A gap of 2.5e-8 a flat
  0.0001 wide closes was no cell, and `defeature::deleted` refused the flat.
- **A spline face is swept along its normal on its exact offset** (`offset::normal_sweep`,
  `offset::carried_sweep`), so a spline sheet is thickened: the face moved lies on the sheet's offset `S + d N`
  (`Surface::Offset`, read by Weingarten's equations over the sheet's own parameters, no fitted
  net), keeping its pcurves; its walls are the sheet's normals along its edges, a `Blend` (a plane
  where they lie in one). Refused where the sweep folds, past the sheet's least radius of curvature
  (`(1 − h κ₁)(1 − h κ₂)` read exactly as a quadratic in `h` over each knot span). brep-bench's
  parabolic trough thickened is its closed forms to 1e-9 in volume and area, and a paraboloid sheet
  thickened is Steiner's volume.
- **`Curve::Parallel`** (`parallel::Parallel`): a curve on a surface carried `d` along the
  surface's normal onto its offset, its parameter its own — a face's edge moved with the face.
  Written to STEP as the cubic through it within the file's bar. Its foot on the surface is read off
  the face's pcurve where that is a line or a curve of the parameters (`parallel::Foot`), not
  searched for (some 7–9× faster a point on a sheet). **Breaking** for code matching `Curve`
  exhaustively.
- **One normal sweep for every surface whose offset keeps its parameters**
  (`Surface::normal_moved`, `offset::carried_sweep`): `S + d N` over the surface's own
  parameters — a plane, cylinder, sphere or torus with its radius grown, a cone stood `d sin α`
  back along its axis with its radius grown by `d cos α` (its offset by `Surface::offset` keeps its
  frame and shifts `v`), a sheet's offset, a spline swept along a line read as its sheet. Any such
  face is carried between its moved copies on it, its edges `Curve::Parallel`, its walls the
  normals along them; a plane's, a cylinder's and a sphere's are still their affine images, whose
  edges are of the kernel's own kinds. A cone's or a torus's face, or a spline extrusion's, not
  bounded by its own parameter lines is swept, not refused, so it is grown, shrunk and thickened,
  each to its closed form to 1e-9; the fold check (`offset::unfolded`) runs for every carried face,
  a torus's grid cut where its curvature turns, and a cone's face reaching its apex is refused.
  A cone whose radius at its origin is less than nothing (its origin past its apex, as a face moved
  inward lies on) is written to STEP placed at its apex. A carried edge is enclosed
  (`enclose::normal_at`: on the analytic kinds the unit normal a closed form of the point), so the
  Booleans prove its meetings and a grown cone's sweep unites.
- **A face's wall is read only past its fold** (#1037, `swept::general::candidates`): where a
  plane face's second rate by the roll along its characteristic line is negative, the face at its
  neighbouring instants holds the point inside, and past that fold its wall doubles back over
  itself. Each face's wall is read from its fold to its reach's end on the side kept, a chord
  holding the fold ending there; read whole, the hypoid tooth's flank folded inside its face and a
  crossing traced on it ran 3.8e-2 off both walls. An edge's fan and the wall of a face of it are
  always given their meeting, seeded only where they cross past a least sine, and a crossing beside
  the path that passes near a corner is marched on to it in both walls' parameters.
- **Cut from a blank, a general sweep is trimmed within the blank's reach first**
  (`swept::closed`): seen from a turn, a cylinder about its axis past the blank's radial reach (a
  cone about the axis read by its edges), otherwise a box, then cut from the blank; trimmed whole
  where that fails. The hypoid gear's tooth space is cut by its pinion (a slow-tier test, 70 s).

## [0.26.0] - 2026-11-26

- **A whole ring the ring road refuses is built by the tube road** (`swept::closed::ring`): whatever
  the ring road refuses a whole torus for (not past a budget, not cut from a blank), the tube road is
  tried, and the ring road's refusal stands where it refuses too. Three fuzzed tumbles so refused
  build, each volume cadrs's to 1e-6.
- **The tube road's solid is held to the sweep's boundary** (`swept::tube::faces::held`): each face
  read at points over it against the tool's least depth over the roll, a face off the boundary
  refused with its point (`Unbuilt::Wrong`). A build so refused is built again with each chart's
  depth held to a grid at the feature (`Tube::completed`), the crossings no traced piece crosses
  seeding its trace. A tumble seen from its own axis was built with its folded sheet kept 0.15 inside
  the solid (volume 18.0825371883, every check of its own passed): it builds at 18.0818507296.
  `Tube` gains `completed`.  **Breaking** for code building `Tube` as a literal.
- **The tube road's membership over its charts, and its charts cut into patches**
  (`swept::tube::membership`, not yet the road's): a chart's point kept, covered (with the instant
  that covers it), held or unread; each chart cut into fixed patches whose edges are lines the patches
  beside them share, and what crosses each edge read once on it — on the crossed members, the present
  road's trims' crossings of those lines.
- **The tube road's trims as stretches, patch by patch** (`swept::tube::membership::stretches`, not
  yet the road's): each patch's zero set traced from its edges' crossings and cut where the face
  across changes or the double curve turns back, each end named; on the full turn and the crossed
  forward member the present road's trims, in about half its time. `Tube::partner` is public.
- **A tube's chart whose trims leave no angle free is cut across them** (`swept::tube::faces`): its
  windows' cuts read clear of its points alone, each trim crossed split at a vertex on its double
  curve; no longer refused "the trims leave no angle … free for the windows' cuts". Every other
  build the same.
- **A sheet's trim fitted short is fitted again held smoothly** (`swept::tube::faces`): its points
  held on a line turning between its polyline's tangents, as a band's are, where held square to its
  segments they jumped along the curve at each corner (a double curve crossing a sheet's half turn
  fitted to 2e-6 against 4.4e-7). Every build that fitted before the same.

- **A face's area on a large net in a ninth the time, the same to the bit** (brep-bench's
  `swept/tumbling-torus-crossed-reverse`, whose faces lie on nets of some 940 × 850 poles: its area
  297 s to 32 s on four cores, each face's area and every integrand read the same):
  - each way's basis kept where it is read again (`Net::basis`): a column's nodes across, read at
    every node along, and its basis along once at each, `Surface::d1`'s very bits; a polynomial
    net's area off its rates alone;
  - a strip's whole cells read on every core, summed in their order, the integrand's reads the
    workers made counted as the caller's (`props::reads`).
- **A swept tube's double curves read more surely beside a fold, and a band's charts readied** (#880
  T1f; the files a tube's sweep writes change at the rounding only): a double curve's point settled
  while the gap between its two points still shrinks, not only its steps; a caller's seed on an
  inner edge, read just past it, traced from that edge (`zero_set`); and on a band's chart, not yet
  the road's, a trim's stray points settled, a swallowtail point's probe kept on the chart and the
  seam's arcs fitted paced.
- **A tube's sheets' nets stretched across a near miss's line** (`Tube::stretched`, `Band::stretch`
  and `Band::unstretch`, `Band::straight`; not yet the ring's road): the pinched tube's faces, each
  sheet's window's net read in parameters stretched across the line by a smooth map onto the plane
  itself — the crossed reverse member's nets a quarter the poles.
- **Breaking**: `swept::tube::faces::sheet_net` takes the stretches its net is read through (`&[]`
  for none, as before), and `swept::tube::Tube` has a field `stretches` (empty but on a
  `Tube::stretched`).

## [0.25.0] - 2026-11-25

- **A swept tube's crossed members, and their Boolean, built in a quarter the time** (brep-bench's
  `swept/tumbling-torus-crossed-intersection`, 87 s to 20.6 s end to end, its STEP file byte for byte
  the same at every step):
  - a screw's pose read in closed form, one twist seen from another with no level between
    (`Screw::at_rate`, `Trajectory::unchecked`);
  - a sewn shell turned by its faces' fluxes estimated first where a face lies on a large net
    (`props::fluxes_bounded`), read exactly unless every shell's volume stands clear of ten times its
    bound;
  - a net's span index built once however many threads ask, on every core (`query::net_index`), each
    span's Bézier points by its blossom's weights read once each way (`nurbs::blossom_weights`), a
    large tree's first levels grown on threads of their own (`util::bvh`), the very tree one thread
    grows;
  - a sheet's foot kept from the thread's warm start, without its spans' boxes searched, where it
    stands within a thousandth of the sheet's size of the point, and a point off the sheet given its
    nearest poles through a tree of them (`query::net_poles`), as the scan of every pole gives them;
  - a Boolean's traced meetings read on every core before its face pairs are laid, in order;
  - the tube road's two sheets traced side by side once the collar is traced (`swept::tube::faces`);
  - a STEP file's points written where they go (`step::push_real`).
- **A near pinch of a tube's sheets found and charted** (`swept::tube::band`, not yet the road's): the
  line through a near miss of the spine's two terms, its band chart `(τ, η)`, the seam the sheets' hole
  and their stand-in inside it, and the band's chart traced; `closed::ring` still builds pinched.
  `swept::tube::Chart` gains `Band(k, side)`, and `Tube` its `bands`.  **Breaking** for code
  matching `Chart` exhaustively or building `Tube` as a literal.
- **Two lines nearly parallel cross where they cross** (`query::curve_curve`, #1024): their
  nearest points were read over `1 − (d₁·d₂)²`, which loses half its digits to cancellation
  where the lines lie near parallel; there they are read over `|d₁ × d₂|²`.  A cube's side and
  its copy turned 0.001° crossed 3.7e-7 (37 tolerances) from where the planes cross, and the
  union minted a sliver edge the complex refused (brep-bench `tangent/cube-turned-a-hair`:
  "faces 1 and 22 coincide along it"); it now builds, its volume and area to 2e-16.  Two
  stretches standing within the tolerance of each other all along cross nowhere.

## [0.24.0] - 2026-11-25

- **A round offset past its radius in one step** (`offset`): a torus's or a sphere's sweep, as a
  distance set's piece, stops at the centre of its section's circle, where the moved face would
  turn inside out (a point past it is nearer the far side), so a concave fillet grown past its
  radius or a convex round shrunk past it is one `grown`/`shrunk`, no longer refused ("swept past
  the centre of its torus"). A crease's tube as wide as its circle (a horn torus) closes its
  section's arc on the axis, so a plate grows by its hole's radius in one step.
- **A crease turning tighter than the distance is joined by its faces' sector** (`offset::sectors`):
  where the tube about it would fold, the sector of it the two faces' normals span — all a point
  nearest the crease stands in, on the side away from the centre of curvature — a face family of
  its arc and radii, widened into the faces' sweeps and its apex set back into the solid so it holds
  the crease within it; a closed crease's a ring. A cylinder cut at 45° grown by 2.5 or 4 builds,
  to Steiner's formula. A sheet's crease is joined so along any curve, not lines and circles only.
- **An extrusion's face is swept along its normal** (`offset::extruded_sweep`): the face family of
  the rectangle each line of it sweeps, closed round a closed curve; an elliptic or spline cylinder
  grows and shrinks (within its least radius of curvature) to its closed form.
- **A spline face lying on a sphere is offset as the sphere** (`offset::on_spheres`): proved on a
  `(2du + 1) × (2dv + 1)` grid of every span, its pcurves read again on the sphere; a ball drawn as
  one rational net grows to the ball.
- **A face family closes on itself with any loop of walls** (`family::ring`, `recipe::family_solid`),
  not one round wall only, its walls on a plane or a surface of revolution put on it.
  `family::ring` takes the loop (`&[Wall]`), where it took one `&Wall`.  **Breaking.**
- **A plane meets a ruled sheet one of whose rails lies in it in that rail and the rulings where the
  other crosses it** (`ssi`), exactly; traced, the rail's ends missed its vertices and a plane's
  pieces did not close.
- **A face family's wall is written piece by piece on a grid doubled only the way it misses**
  (`step::family_pieces`, `nurbs::fit_net_each`): a ball's ring along a spline ellipse was 381 MB.

## [0.23.2] - 2026-11-24

- **A meeting along a sheet's iso line is read over the face's own parameters** (`boolean`, #1013):
  a plane's cut of a sheet along a row carried or a level iso line is cut to the face's parameter
  box before its spans are read. A sheet folded back over its face (past a cuspidal edge) had the
  folded-back stretch, the face's own points again, laid on the face a second time; a block under
  such a patch notched across its rim was refused ("a bspline's pieces do not close") and builds.
- **A sheet's face is crossed on its own stretch of the net** (`query::Located::read_surface`, used
  by `solid_place`'s rays and the Boolean's edges against faces): the net cut down to the face's
  parameter box (grown by a sixteenth), once a face. A net folded back past its face left the
  interval search nothing to contract at the fold: such a Boolean fell from 2.2 s to 0.02 s.
- **A sheet's face is traced and settled on its own stretch of the net** (`boolean`, #1013): a
  meeting is traced on its surface class's net cut down to the union of its faces' parameter
  boxes, an edge's crossing is settled on the face's, and a span's on-patch test reads it. A net
  folded back past its face, its layer a few ten-thousandths beneath it, had meetings, crossings and
  spans read on that layer; a block under such a patch pierced by a hole was refused and builds.
- **A face's parameter box is grown only while its net stays regular** (`query::Located::grown_parameters`,
  #1013): each side's growth halved while the added strip loses half the face's `|S_u × S_v|` or
  turns its normal past 60°, so a fold or a pinch just outside a face is never in the stretch of net
  the face is read on. A curve whose parameter is one of a net's own is cut to the face's box
  whether the net's other parameter is constant along it or runs (a row carried onto a plane).
  `BSpline::refined` steps by Gauss–Newton where Newton's curvature is not positive, where it
  stopped at the curve's end (an iso line beside a fold).
- **A march ends where it can go no farther on a pair of sheets** (`ssi`, #1013): where its steps
  land back where they stood, where it runs back onto its own path (a loop entered at a singular
  point, lapped to its step budget), where a sheet's normal turns about across one step (a fold),
  and at a touch it arrives at, at the point the touch is known by; a curve ended a little short of
  a touch the trace leaves branches from is carried on to it.
  `touch_near` takes sixteen Newton steps, not thirty-two. With them brep-bench's crossed
  tumbling tori combine: union, difference and intersection each `check` and mesh, and agree with
  the members' volumes to 3e-9, 47 s each at the members' tolerance (refused in 1008 s).
- **A sheet's grid seeds by false position** (`boolean`, #1013): each sign change of the other's
  distance settled by Illinois, and dropped at once where the distance changes by more than twice
  its ends stand apart, not halved forty times: the crossed tori's seeding from 29.5 s to 10.6 s.
- **An edge's gap is measured as a reader measures it** (`topo::Brep::measure_tolerances`): each use
  read as `standing` reads it (64 places, the knots and ends, halfway between each two), not at 33.
  A swept sheet's rim stated 1.1e-5 where its pcurve stood 1.5e-5 off.
- **Faces deleted** (`defeature::deleted`): faces taken out of a solid and the gap they leave
  closed by the faces round them, each run on along its own surface (a plane, a cylinder, a cone,
  a sphere or a torus) until they meet.  The solid and its neighbours' surfaces, run on as sheets,
  part space into cells; every cell a deleted face and a run-on sheet close off is turned over, so
  a convex round, a hole or a flat is filled and a concave round or a boss taken away by one rule,
  and the faces round the gap are joined to their run-on pieces, the solid's faces as they were
  before the feature.  A face nothing closes over is refused by name.  brep-bench's 47 delete
  cases (rounds, bevels, holes, bosses, grooves, keyways, flats, notches and steps on blocks and
  turned parts), each to its closed form.
- **Two loops of one edge healed leave none** (`boolean`'s `heal`): where a meeting healed out of
  a face is a whole loop on either side (a hole's rim and the disc closing it), both loops go and
  the face's outer loop is read again, where the splice left an empty loop behind.

## [0.23.1] - 2026-11-24

- **A slide through a blank, by its shadow** (`swept::through`): a tool the closed class refuses
  (`Curved`, `Folded`) slid from wholly before a blank to wholly past it is cut as the blank less
  the prism over the tool's shadow along the slide — each face's contact and each sharp edge carried
  exactly onto the plane square to the slide, arranged and kept by whether the line along the slide
  meets the tool, linked into regions, judged, extruded (its walls `Surface::Extrusion`s) and cut —
  ahead of the contact's road. brep-bench's coil spring pushed aslant through a plate: 51 s to
  0.6 s, the same solid (3541.93797026, to 1e-10), its walls ten extrusions where they were 21
  fitted sheets.  The arrangement is `shadow::arranged`, shared with the whole turn's shadow
  (`shadow::Candidate`), its crossings now found among runs of chords whose boxes meet, and a
  candidate's crossings with itself read too.
- **A line read against a meshed tool** (`member::Solid::line`): whether the line through a point
  along a direction meets the tool, by its crossings with the mesh's triangles through their boxes,
  no winding number read; and `Solid::mesh_sag`, the mesh's own sag where the tool is read exactly.
  The sag of a mesh is measured over its triangles on all the cores.
- **A contact's points filled to a chord of the caller's** (`contacts::face_contact_within`), each
  still settled within the tolerance; `face_contact` fills to the tolerance as before, its settling,
  filling and gradients spread over the cores.
- **A plane meets an extrusion it crosses at a slant exactly** (`ssi`): a B-spline's or a line's
  curve carried along the sweep onto the plane (affine, so its poles carried), where only a plane
  square to the sweep did and any other was traced.
- **A ball's tube has its half balls sewn on** (`build::canal`): each half ball's flat face is the
  tube's end disc, so the three are sewn where the discs were (`sew::sewn`), not united by the
  Boolean, which traced the tube's wall against each disc's plane — on the bench's three-turn spring
  2.3 s of the build, now nothing.

## [0.23.0] - 2026-11-23

- **A net's face read cell by cell** (#880, `props`'s `Cells` and `by_cells`): Green's `G` on a
  B-spline or offset face — its area, a rational net's flux, a field's flux and a weighed area;
  a polynomial net's flux keeps its exact table (`Prefix`) — was gathered from the face's middle
  across every knot span between, for every node of every stretch of its uses, so a face cost its
  nodes times the spans they lie from the middle: on the crossed forward member's graded sheets
  (nets of 251×224 and 306×231 poles) 34 to 50 million integrand reads a face, its area 78 s.  It is
  now taken along each stretch from the knot line bounding its strip on the middle's side, and the
  strips' columns, gathered once each a cell at a time into a table along `v`, are added where the
  loop hands over from one knot to another — each column's cell at a crossing read on the face's
  side of it, so nothing beyond the trim is read (a sheet trimmed at its fold folds back past it,
  and a cell read whole across it was 1.1e-7 off).  The cost is the cells the face spans and its
  uses' nodes, each a span's rule: the forward's area is read in 18 s, 3 to 11 million reads a face.
  Six of its nine sheet faces read as before to 12 digits; three move, 13.397730012278 to
  13.397730012206, 11.629456925629 to 11.629456926940 and 1.234519263683 to 1.234519269024 — the
  last the old reading's error, the face read transposed 1.234519269094 and on four and eight
  Gauss pieces 1.234519269096.  A face reaching a collapsed row keeps `integrated`'s reading along
  the parameter collapsed; a stretch is read as `integrated` reads one (ten nodes, `checked`), a
  use's ends closed where its curve arrives; a line in the parameters is cut at every knot line
  it crosses, in closed form.  A creased net needs nothing: each cell's nodes lie inside it.
  `props::reads` counts the integrand's reads on the thread, what the gates hold the cost to.
- **A kink a use's sixteenth lands on exactly is crossed there** (`props::crossings`): read
  between a sixteenth's two ends alone, a knot (or a spindle torus's or a cone's kink) at a
  sixteenth's end lay in neither and the stretch across it went uncut — a rational torus with
  knots on the sixteenths read 2.9e-8 off its area, and a sheet face of the crossed reverse member
  its flux −4.602553423 where read with its net's parameters transposed it is −4.602553430438, as
  it now reads (the member's volume 13.7898471917 now 13.7898471844).  An offset net's knot lines
  are crossed as a B-spline's are.
- **The crossed tumbling tori built by the tube road** (#880 T1f): the reverse member (15 faces,
  13.7898471844 against cadrs's 13.7898472784; 13.7898471917 before a knot a step lands on was
  crossed, below) and the forward (14 faces, 16.6109998153 against
  16.6109997999; read 16.6116290673 before its flux was cut at its net's knot lines, below). `zero_set`'s search answers a cell beside a traced
  piece only on the side of it its sign says (a piece's ends excepted): a closed cuspidal edge
  folded within the feature of another in space, beside a near-pinch, was never sought.
  `tube::round` takes one side per inner edge, so an exit across a fold is not solved on the
  pinch's rim where the march began. `tube::beside_edges` reads a point held by its neighbours as
  below nought. The faces' runs: a crossing shallow to a cut read on its two sides is one where the
  cut between stands in the depth's tolerance band, and a run in that band of one kept before it is
  dropped. Each sheet's net over a window is fitted once.
- **A face's flux read cut where its pcurves cross its net's knot lines** (#880 T1f,
  `props::integrated`): `G` read along a use is smooth only between its crossings of the net's knot
  lines, where a derivative past the net's continuity jumps; each use on a B-spline or offset net is
  now cut there as at its own breaks (`props::crossings`, each settled by bisection to the
  rounding). A graded net crowds hundreds of knot lines across one stretch of a trim: the crossed
  forward member read 16.6116290673 (its face holding the pinch's hole 6.6e-4 off), now
  16.6109998153 against cadrs's 16.6109997999. The area takes the same cut (it is keyed on the
  surface and the pcurve, not on what is read); a traced use, read along its chord in space, needs
  none. Gated with no sweep: a plane through a net of 300 graded knots, a triangle's diagonal
  across them all, area and flux the closed form's to 4e-16 (uncut, 1.2e-10 off in 25 s).
- **The crossed tumbling tori built by `closed::ring`** (#880 T1f): where the old ring road refuses a
  meridian touched whole for an instant by name (`Curved`, `Ring::touched_once`) and no two instants
  touch one, `closed::ring` builds the tube road's solid (`Tube::pinched`, `tube::faces::solid`);
  nowhere else, and cut from a blank it stays refused. Forward: 14 faces, 16.6109998153 (cadrs
  16.6109997999), about 15 s; reverse: 15 faces, 13.7898471844 (cadrs 13.7898472784; 13.7898471917
  before a knot a step lands on was crossed), about a minute; each built again with the observer's
  origin one ulp and 1e-6 off to the same volume.
- **A trim against an end pose reaching that pose's rim is the corner** (#880 T1f, `faces::solid`):
  beside the rim the end pose stands from the sheet by half its depth's second rate times the
  square of the way to the end, nought only on the cuspidal edge, so the run reaches the rim at the
  corner alone; its tail is the straight join (`cornered`) wherever that join holds the end pose.
  Whether the trace stopped at the cuspidal edge or ran on beside the corner was a rounding's (the
  reverse one ulp off fitted only to 1.2e-5). And a run's end on the pinch's rim read twice (the
  tracer's seed and its exit, one crossing) keeps the end alone: the forward one ulp off left its
  collar face by a segment 7e-15 long and was not sewn.
- **The collar about the pinch as the tube road's third chart** (#880 T1f): `Tube::pinched` reads
  the tool as a tube and, where an instant inside the roll touches a meridian whole, charts the
  pinch by `rings::Collar` over `(ψ, ρ)` (`Chart::Collar`, `tube::Pinch`): its point and rates in
  closed form through the place's (`Tube::collar_at`), its side the sheets' `J` in sign
  (`Tube::collar_side`), its cuspidal edges on a regular metric (`Tube::collar_metric`), their
  swallowtail points read on any chart (`tube::swallowtails_on`), its radius `ρ₀` by a rule (half
  the least of its reach and the `|ρ|` of the swallowtail points it holds). The sheets are cut by
  the hole `|(A, B)| < ρ₀`, its rim an inner edge of their edges and depth (`Tube::hole`,
  `Pinch::side`, `Pinch::deep`), read across the rim to `ρ₀/2` and, inside, by a smooth stand-in
  (`Tube::net_point`), which is also the depth's metric there; a sheet's window holding the hole is
  fitted with its parameters graded toward it (`tube::faces::sheet_net`). The collar's trims beside
  its cuspidal edges are seeded on its rim (`tube::beside_edges`). Not yet faces.
- **An upright tool of revolution under a motion keeping its plane, swept closed** (#880 T1f,
  `swept::upright`, new): a convex tool of revolution with flat ends whose axis stands along the
  normal of a plane every pose keeps sweeps, at each height, the region within the radius there
  of the path its axis's foot runs (`{(p, h) : d(p) ≤ ρ(h)}`). Each piece of the meridian is a
  slab; the region's offsets and end discs are its sheets, their double curves traced exactly by
  continuation in `(p₁, p₂, σ)` from the region's corners (`region::SweptRegion`), ended on rims,
  joins, triple points (solved with the third foot) and swallowtail births (a pair on one side in
  its divided chart, its stretch into the birth read in its normal form); each sheet parted as a
  planar graph, cut from each birth to the rim, each part kept by the path's certified distance;
  sides fitted as nets with their pcurves, ends the tool's own faces posed, caps the regions; the
  faces sewn and judged. The closed class asks it before K2, whose pencil reads no contact
  touched whole (a flat bottom under a translation). brep-bench's bull nose along a looping
  spline builds through `closed::cut_from` (10956.98646, 2.3 s; with its area, volume, check, mesh
  and STEP 4.9 s — a double curve's run is halved where 64 spans do not hold it, where one fitted
  whole on 2048 spans read its faces' area in 6.9 s each). `region::SweptRegion::held`
  (new) says which candidates are edges held at an end pose; `planar_solid::holding` is
  `pub(super)`.
- **K2 refuses a flat end its instant touches whole, by name** (#880 T1f, `patches::touched_whole`):
  a face square to the tool's axis with `n · v` nought all over it (the twist turning about the
  axis alone, the face's middle moving in its plane) is `Curved` at that face before any fit; its
  pencil's sign test on the noughts had put the root at whichever corner the rounding favoured,
  and the bull nose's sheet was reported fitting to 1.9.
- **The tube road builds every ring case the old road builds** (#880 T1f): the full turn (14
  faces, volume 23.6738858153 against the old road's 23.6738852531), the thin (10 faces,
  0.6963027945 against 0.6963027896) and the bench's tumbling torus (8 faces, 25.2750727786
  against the volume made apart, 25.2750727653; the old road's 25.2750392926 at that spelling
  carries surface covered by other instants, 3.4e-3 deep), each `check`ed with no misfit at the
  size's tolerance. `tube::Depth::along` ends a far cover whose least falls at its stretch's cut
  toward the point's own instant (its own contact's slope, no basin: the double curve's instants
  meeting), where each corrector's pass slid it into the own contact, a phantom branch. A switch
  of what covers a run whose sheet-covered side is the run kept has its rim crossing solved on its
  partner's rim (`faces::switched`). The two end poses' meeting is read: the start pose's seams
  covered by the end pose are trims between the poses, each end a rim crossing standing on both
  (`faces::met`). The cut from a swallowtail point ends at the first trim it meets, that trim split
  there; a window's island is a hole of the face about it; each chart has its own windows' cuts,
  in order within the turn. **`zero_set`**: a point is read as traced where a traced chord is
  within the radius in space *and*, by the metric there, in the parameters (a surface meeting itself
  brings another place of the chart to the same point: a preimage of a double curve seeded across a
  cut was never traced); a piece every point of which lies on the one side it started on is that
  side's crossing read twice, no piece; and a march that can step no farther and finds the field
  undefined within a tolerance of it ends there, `End::Undefined` (a curve run to the edge of its
  field's own domain), where it was refused as stalled.
- **The tube road's own certified cover, and its charts' sides proved over cells** (#880 T1f):
  `Tube::cover` reads how a point stands under the sweep with the torus's depth in closed form and
  a bound on its second rate along the roll (`swept::tube::cover`: `|d''| ≤ A + V² max(1/g, 1/ρ)`),
  marching the point's own contact to its top by steps the bound keeps within the tolerance of it
  and finding the least past it best-first over halved stretches, settled by the secant on its rate
  — some 40 µs a cover where `depth::cover`'s first-order march took 0.5 ms (and 2.7 ms along a
  seam), `depth::cover` still read where the motion gives no bound. `Trajectory::point_jet_bound_over`
  bounds the first four rates of a point under a motion of constant twists, forward or inverse
  (`inverse_point_acceleration_bound` its second, inverse), and `Trajectory::spin_bound` its
  rotation's speed; `Tube::rates` holds the core circle's. `Tube::jacobian_bound` proves a sheet's
  Jacobian's sign over a cell (`Q = w I − s r II'` definite or indefinite, its entries' moves over the
  cell bounded by the circle's rates, Weyl), and `Tube::contact_bound` an end pose's side: the
  search of `tube::edges` clears cells by them where it sampled every cell of the feature's size.
  The half turn builds in 3.9 s where it took 28 s, its volume 12.2377154879 to the digit.
- **The tube road read beyond the half turn** (#880 T1f): `tube::Depth`'s bound has a top where
  its middle is covered deeper than its reach; a swallowtail point held inside by another instant
  has no disc, and a disc's rim does not count another basin's cover; runs' ends on one cut within
  the tolerance in space are joined. The 80° torus builds in 2.2 s (volume 10.9393141712, the old
  road's 10.9393141414); the full turn and the thin trace every seam and are refused by name.
- **`zero_set` halves a cell spanning a whole turn across it** (#880 T1f): a cell's longer way is
  read along its path through its middle, not between its sides' ends, which over a whole turn are
  one point (the search halved such a cell one way only and never settled). And `tube::Depth`'s
  bound reads its cell's middle alone (each instant's depth 1-Lipschitz in space), one certified
  cover a cell where nine were: the half turn built in 19 s, not 39.
- **The tube road builds the half turn** (#880 T1f, `swept::tube::faces::solid`): each sheet's
  depth zero set read as runs by what covers it (a double curve of the sheets kept on its later
  preimage, its partner read off its cover; a double curve with an end pose traced on the sheet
  alone), every end an event found once and shared by everything meeting there — a rim crossing
  solved on the rim (`Tube::on_end`, the crossing's root along it), the switch where its partner's
  cover passes to the end pose, a swallowtail point joined along the normal form
  (`rings::joined_by_normal_form`, the ring road's rule lifted out of `rings::joined`, which now
  calls it, with `rings::normal_form`), a corner where a cuspidal edge reaches the roll's end
  (`Tube::corner`, `J`'s root along the rim) joined straight; the charts cut into windows clear of
  every trim and from each swallowtail point to the rim it opens away from, each window walked as a
  planar graph, each part kept where its inner point bounds the sweep, sheets on nets fitted over
  their windows and end poses on their tori, sewn. The half turn: 9 faces, `check` at its
  tolerance, volume 12.2377154879 against the old road's 12.2377154283.
- **The tube road's charts and depth** (#880 T1f, `swept::tube`; not yet a road that builds): a
  torus's sweep read as the offset of the surface `S` its core circle sweeps — its two sheets
  `X± = S ± r N` in closed form (`Tube::point`), each one map over the whole `(θ, t)` rectangle
  fitted as a net with no fold check; the sheet's Jacobian `J` (`Tube::jacobian`), whose zero set is
  its cuspidal edge (`tube::edges`) and whose sign is the far cover's `Near`; swallowtail points
  where the sheet's kernel runs along that edge (`tube::swallowtails`); the end poses as charts
  over `(θ, ψ)` with their contact circles; the far cover's depth over any chart as a
  `zero_set::Field` with a bound (`tube::Depth`, `tube::seams`), each rectangle traced in parts
  across a whole turn (`tube::round`, a piece leaving a part seeding the next), a disc about each
  swallowtail point cut from its domain (`tube::disc`). Probe: `tube_profile`.
- **The crossed tori's tubes fitted through a meridian touched whole for an instant, with a hole**
  (#880 T1f, `swept::rings::Hole`, `closed::ring_fitted_holed`, `rings::pairs_over`; not yet the
  road's): the roll cut at the instant, each tube read inside `|(A, B)| < ρ₀` as a smooth stand-in
  exact from `ρ₀/2` out, a narrow pair's end through the swing pulled onto the row's least
  `|(A, B)|` by smooth weights, a pair born or vanishing at a cut read unborn to its swallowtail
  point before fitting (matched by its curve's labels; `Apex` carries its label), the swallowtail
  gauge not read in the hole. The forward fits to the instant; the stretch after it is refused
  `Folded` at a vanishing pair with no swallowtail point outside the hole. Probes:
  `ring_profile holed`, `rings::stretch_pieces`, `rings::stretch_point`.
- **The collar about a meridian touched whole for an instant** (#880 T1f, `swept::rings::Collar`,
  `rings::collar_meridian`): `(A, B)(θ, t) = ρ (−sin ψ, cos ψ)` solved by Newton's method charts both
  tubes and the meridian about the instant as one smooth annulus; on the crossed tumbling tori the
  sweep's boundary on it is one strip across the meridian between two double curves, nothing of it
  at the event. A probe, `ring_profile collar`. Not yet built into the ring road.
- **A ring's contact followed by its label, and a meridian touched whole for an instant refused
  by name** (#880 T1f): `Ring::instant` follows each contact from angle to angle by its label
  first (an arc's branch is continuous where `A` and `B` are not both nought), its place round
  the meridian only where the label changes — read by place alone, a contact turning fast beside
  a meridian all but touched whole was taken for the other branch and the instant refused.
  `Ring::touched_once`, new, finds each instant inside the roll at which a meridian is touched
  whole for that instant alone (the tube's two branches meeting and exchanging its halves), and
  `closed::ring`'s road and `rings::admits` refuse there (`Curved` at the meridian's outer point)
  before anything is fitted.  Probes: `rings::shape_at`, `whole_gap`, `meridian_read`.
- **A class of faces takes the index of a surface given it is the same as, in any frame** (#880):
  `meeting::Shared::class` takes the tolerance (breaking) and takes a given surface's index where
  one of the class's surfaces is `ssi::same` to it, as `Shared::index` reads a face against it —
  not only where it is that surface exactly — and only an index no other class has taken.  Since
  0.21.0's phase 0 (`Arrangement::classed`) a ring's pose turned about its own axis lost the
  meetings given it: the ring road's 80° tumbling torus was judged wrong with its start pose's
  seam at −2.78, and its full turn refused at every end pose's seam but its own; both build again.

## [0.22.1] - 2026-11-23

- **A blend screwed round reads its foot near by its lead** (#1004): #1002 (0.22.0) read a
  blend's foot near by its sections' size, and a section longer than the lead it is screwed at
  comes back within the lead of itself. The screw's domain in a thread with sharp crests, its
  edges 116 long screwed thirty turns at a lead of 1, kept a stationary foot a tenth of the lead
  off a point of its own rim, and the thread, built before #1002, was refused. A blend's foot is
  near by its sections' size and no more than the rise a turn of a screw carrying it. And a level
  line's screwed sheet keeps Newton's foot from its closed-form start where it reads farther only
  by the rounding of the point's coordinates: a point of its first rim was searched onto the next
  turn.

- **An elliptic cylinder's rim is chamfered and rounded** (brep-bench's chamfer/elliptic-cylinder-rim,
  chamfer/elliptic-hole-rim and fillet/elliptic-cylinder-rim):
  - A profile takes an ellipse, its whole turn, as `ProfileEdge::Exact(Curve::Ellipse(..))`: a
    prism (or a slide or a screw) sweeps it into a side closed round it, `Surface::Extrusion` of the
    ellipse, written as STEP's own `SURFACE_OF_LINEAR_EXTRUSION` of an `ELLIPSE`. A turn and a draft
    refuse it by name.
  - A spline or an ellipse swept along a line has an offset (`Surface::parallel`,
    `Surface::has_parallel`): the sheet it is, its spline's poles carried along the sweep, read by
    its signed distance as a B-spline sheet's. A ball rolls on it (`fillet::roll`), and
    `fillet::flat_along` reads a chamfer's legs from `parallel` (it read `offset`'s closed forms
    only, and refused a sheet's leg as wider than its face). A side swept from a spline is still
    no surface closed round it (a spline has no period), so a loop round it is not chamfered yet.
  - A foot on a net's continuation runs as far as it likes along a way the net is one straight
    span, the line it lies on (it was held to the domain's width past it).
  - `Curve::inverse` of an ellipse is its nearest point (`affine::ellipse_foot`): Newton from the
    point's own angle settled, inside the ellipse near its evolute, on another stationary point.
  - `fillet`'s seamed strip takes a swept curve's iso line, a line along the sweep.

- **A fill of four curves** (brep-bench's fill/coons-patch-of-four-parabolas):
  `nurbs::coons(edges: [&BSpline; 4]) -> Result<Net, String>` is the bilinearly blended Coons patch
  of four curves closing a loop, the first and third along `u`, the second and fourth along `v`,
  each one's parameter carried onto `[0, 1]`. Opposite curves are made one space, so the patch is
  exactly a net whose boundary rows are the curves' own poles: `build::sheet` makes its face and
  `sew::sewn` closes it with what it caps. Refused for rational curves and a loop that does not
  close. Beside it, `BSpline::elevated` raises a curve's degree exactly (each knot once more per
  degree, so as continuous as it was), and `BSpline::reversed` and `BSpline::over` run a curve
  the other way and over another interval.

## [0.22.0] - 2026-11-23

- **A solid is the same wherever it stands** (#1002): three readings measured a patch by its
  distance from the origin, so a part built there was refused, or built hundreds of times slower,
  once it stood a few of its own sizes off. A foot found from the last one on a face family's
  wall, a blend, a B-spline sheet or its offset was taken for the nearest within a thousandth of
  the *point's* distance from the origin (six millimetres, 6.3 m out); it is within a thousandth
  of the patch's own size (`geom::NEAR`), and a foot refined from a hint is on its patch by that
  size too. A rational spline's and a rational net's enclosures divided `A` by `W` with every pole
  read from the origin, and a blend's read the point between its sections so, each as wide as the
  distance from it; both are read from a point of the surface. A lofted blade unites with its hub
  a metre out as at the origin, a NURBS ball is cut ten sizes out (refused before, after three
  minutes), and a canal's cut ten thousand sizes out takes what it takes at the origin (700 times
  that before). `family::Sheet::size` is new.

- **Real files through a document** (#993 stage 2), each found by a CADGenBench input:
  - The reader refuses a face whose outer loop turns against the face's sense, or a hole the
    other way (`Brep::turned`, the rule `Brep::check` holds a solid to, at the measured
    tolerances of the loop's edges and vertices, never the uncertainty the file states): its
    normal points into the material its own edges bound it on, and which the file meant is not
    guessed. Such a face was read and refused only when written.
  - A sliver thinner than its edges' tolerance turns no way (`topo`'s `sliver`): its area carried
    into space no more than its length times that tolerance, or every point of each use within
    twice it of another use, so a strip some 1e-5 mm wide is neither refused nor read the other
    way when written again.
  - A lune of two edges, one after the other in a loop, is a face's two sides however thin, never
    two pieces meeting along a line (`Brep::self_touching_edges`).
  - The mesher reads a use's last corner where the triangulation laid it, so a crescent whose two
    ends stand apart at a vertex by less than its tolerance meshes; it was refused, and the body's
    volume with it.
  - `Brep::edge_bounds`: a box about the vertices and edges, read off the edges' own curves with
    no surface inverted.

- **The kernel writes every solid its reader reads** (#993 stage 2): a face on a surface swept or
  turned from a line, a circle or an ellipse (`Surface::Extrusion`, `Surface::Revolution`, as a
  reading makes them) is written as STEP's own `SURFACE_OF_LINEAR_EXTRUSION` or
  `SURFACE_OF_REVOLUTION` of that curve, exactly; `step::write` panicked on one. A curve no entity
  writes is refused with a reason, and a `Brep` whose indices leave its arrays, or whose geometry
  is not finite, is refused rather than followed. `step_check::verify` holds a swept surface's
  axis or direction and its curve, and an offset's distance and basis, to the solid's.

- **A body of several lumps, or with a void, is written as the solids it is** (#993 stage 2,
  `step::lumps`): a `Brep`'s shells (its faces' components) are nested as the reader judges them
  (`step_read::sound::nesting`), each lump written as its own `MANIFOLD_SOLID_BREP` among the
  representation's items, a lump with voids as a `BREP_WITH_VOIDS` whose voids are
  `ORIENTED_CLOSED_SHELL`s turned (`.F.`). Every shell went into one `CLOSED_SHELL`, which ISO
  10303-42 holds to be a connected face set. `write_assembly` writes a part so, and
  `step_check` verifies the structure written: each solid, its shells and each face's sense in
  its shell.

- **Cut from a blank under a screw, a turn or a slide, the contact's road works within the region
  the cut can depend on** (`swept::closed::cut_from`): the motion keeps every point's distance from
  its axis, so nothing of the tool farther from the axis than the blank reaches ever enters it. The
  blank's reach about the axis is bounded first; the tool is clipped to a square prism about the
  axis a little past it, its candidates read with the faces lying wholly past the reach left out
  (a face in contact all over among them, no longer refused there), and the sweep trimmed within a
  cylinder about the axis (`swept::trim::Reach::Turned`; the trim's reach, a box before, is now
  `Reach::Box` or `Reach::Turned`, and the judge reads within it). Where it refuses, the whole road
  is taken. brep-bench's spline bar screwed through a rod builds in under 2 s where it took 17, to
  the same volume within 5e-10.

- **A cylinder about the axis a sheet is carried round or along meets it in the sheet's paths**
  (`ssi::intersect`): the `Iso` of each of the section's crossings of the cylinder, read certified,
  where it was traced.

- **A long non-rational curve's whole spans' Bézier forms are blossomed once for the curve and
  kept** (`enclose`): a stretch across many of its spans — a sheet's section, read at every box of a
  ray's search — reads each span it covers whole off them and blossoms only the two it ends in, the
  same enclosure. And the judge of a swept solid reads its volume only where some face was not read
  facing out: where every face was, the sum of their fluxes is that of what the solid holds.

- **A sweep's contact and trim read faster, to the same answers** (brep-bench's spline bar
  screwed through a rod, 33 s to 17 s, its STEP the same to the byte): an interval's product and
  quotient take their ends by the operands' signs, two products rather than four, the enclosure
  the same; a spline's derivative over many spans hulls each difference of neighbouring
  coefficients once, not once a span; `BSpline::nearest_indexed` reads each span's seventeen
  samples off the curve's index, evaluated once for the curve, a curve of few spans included (each
  thread holding the indexes it asked for last, out of the store's lock); and a curve enclosed over
  a stretch past its domain — a blend's edge over `[0, 1]` grown outward by a rounding — is
  enclosed as it reads there, clamped, by its spans' Bézier forms over the stretch within, its
  derivative with nought, rather than by de Boor's steps in intervals over every span.

- **The kernel reads STEP** (#993 stage 1, `step_read::read`, `step_read::reading`, `step_file`):
  a manifold solid of an AP203, AP214 or AP242 advanced B-rep is read into a `Brep`, each face on
  the file's own surface and each edge on its own curve, nothing refitted and nothing healed, each
  face, edge and vertex naming its entity (`Given`). A file is read correctly or refused with a
  `Refusal {why, entity, msg}` naming the entity at fault; an open shell, a face that crosses
  itself, an unsupported surface and an assembly's product structure are refusals. Units and the
  stated uncertainty are read (`step_read::context`), tolerances measured and never widened, and
  the boundary read is held sound (`step_read::sound`) before it is given. Every file `step`
  writes reads back to the same solid.

- **A torus whose hole is a hair wide has a pole** (#993 stage 1): `topo::poleless` called any
  torus whose major radius passes its minor poleless, so a horn torus built a bit open (its minor
  radius one bit under its major, as a platform whose `sin` rounds lower builds one) had its pole's
  degenerate edge left unlaid by the reader and `close_poles`, though `pole_at` reads a pole there.
  A ring torus is now one whose hole is wider than a millionth of its radius.

- **How far an edge stands off its face is the boundary's to say** (#993 stage 1): the measure
  `step::write` states a file's uncertainty from is `Brep::standing`, one function for the writer
  and whatever holds a file to it.

- **A foot just past a joint runs at its own rate** (#993 stage 1): `Pcurve::derivative` of an
  inverse curve off its face read the surface's second derivatives as differences a millionth of
  a parameter apart, which straddle a knot within that and read its two sides' mean (a foot a
  millionth past a quadratic net's knot ran at 0.92 where its feet run at 0.99). A net's second
  derivatives are its own, in the span holding the foot; any other surface's differences are
  taken on the foot's side of a break within them.

- **A polynomial net's `G` is read along its iso curve** (#993 stage 1): away from the flux's
  table, `props` integrated `G` from a face's middle across every span to each node of every use,
  each point a two-way evaluation of the sheet; it now reads the net's rows across the held
  parameter once a node and each point as a curve's (`Iso`), the same values to rounding.
  brep-bench's bull-nose carried along a spline (a 91 × 143 quintic) had its area read in 13 s,
  and now in 6.5 s.

- **A net creased at its knots is measured as a smooth one** (#993 stage 1): `props` tabled a
  polynomial net's `G` per `v` span through Chebyshev nodes that include the span's far end, and
  read the net there in the next span, so across a knot of the degree's multiplicity (a net joined
  in value only, where `S_v` jumps) a column was tabled from the wrong side: a face family's wall
  written piece by piece between its stations read its flux 2.8e-5 off (`paths/bent_pipe.sv`'s
  bar).  Each column's rows are read in its own span.  A pcurve that is a line is also cut where
  it crosses such a crease, in closed form, where `G` jumps.

- **A stretch of a use is read by ten nodes only where they read it** (#993 stage 1): `props`
  read each stretch of an edge between its breaks by one ten-point Gauss rule, unchecked, so an
  edge whose curve had a knot a hair past its start had its whole half turn about a rational net
  read by ten points (brep-bench's frustum screwed across a ring sector, one face's area 3.8e-5
  off; its drum leaning across a turn, two 1.7e-6).  Each stretch is checked by the rule's 21-point
  Kronrod extension, which reuses its nodes: kept where they agree to rounding (to the bit as
  before), the extension where its own error estimate is within the budget, else settled.

- **A face on an offset surface is written as one** (#993 stage 1): `step` refused a solid with a
  face on `Surface::Offset`, which only a reading makes (an `OFFSET_SURFACE` of a net), so such a
  solid read could not be written again.  It is written as the `OFFSET_SURFACE` of its net at its
  distance, as it was read.

- **A face family's wall and rail that turn at their stations' joints are written** (#993 stage
  1): a family's numbers are a polynomial through six stations a piece, two pieces meeting in value
  only, and `step` fitted its wall and rails smooth across the joints, which no net closes in on
  (`lofts/pipe.sv`'s tube 1.7e-2 mm off at the fit's cap, refused).  Where the smooth fit misses
  `step::FIT`, the wall is fitted piece by piece on one grid along its edge and the rail stretch
  by stretch between its breaks, joined with a knot of the degree's multiplicity.

- **A STEP file prefers the curve in space where that is the exact one** (#993 stage 1): every
  `SURFACE_CURVE` and `SEAM_CURVE` was written with `master_representation` `.PCURVE_S1.`, which
  ISO 10303-42 reads as the representation preferred where they differ, though the kernel's
  pcurves are fitted to its curve in space or read off it.  It is now `.CURVE_3D.`, and
  `.PCURVE_Sk.` only where the curve in space is a fit and the `k`th pcurve is the kernel's own
  spline in the parameters of a surface written exactly.

- **A STEP file never states less than it holds** (#993 stage 1): `step::write` stated the
  uncertainty asked (1e-7 in the tests) over a loft's net and rails fitted within `step::FIT`
  (1e-6) and over a solid's own edges standing up to 2e-5 off their faces, so a reader measured 26
  of the library's solids looser than their files said.  The file now states the tolerance asked
  where it covers a quarter more than its geometry holds, and else what it holds, up to the next
  of 1, 2 and 5 times a power of ten — each edge's distance off its faces measured afresh at 64
  points, its knots and halfway between, plus its curve's, its faces' and its pcurves' measured
  misses, and each vertex's tolerance.  `step::write_stating` returns that uncertainty with the
  text (`write` is it without), and the export says so where it is past the one asked.

- **No curve of a STEP file is written in more than `3 MOST + 1` points** (`step::MOST`, 4096
  pieces; #993 stage 1): where no cubic closed in on an edge's curve in a toolpath's net, the
  writer fell back to a polyline within the stated uncertainty, one pcurve of 2.5 million points
  (a 257 MB file for `capped_thread`, 3.1 GB for `whole_turn`, a drill not written in a minute).
  A pcurve no cubic and no polyline of `MOST` points holds is now left out (a reader puts the edge
  on the face itself, as where a file writes none; a seam's two are written both or neither), and
  a traced curve's polyline is written within the bar `MOST` points hold, which the file states.
  A fitted pcurve is held no nearer the edge's foot than the edge stands off the face: the cubic
  held to 1e-9 against an edge standing 1e-7 off chased a rate read wrongly just past a joint into
  pieces of `2⁻³⁰` of the edge.

- **A cone's curves in its parameters are written along its axis, as the standard reads them**
  (#993 stage 1): ISO 10303-42's `conical_surface` runs `v` along the axis, `C + (R + v tan α)(cos u
  x + sin u y) + v z`, where the kernel's cone (and OCCT's) runs it along the generator; `step`
  wrote the kernel's `v`, so every pcurve on a cone lay off its edge (a frustum's by 0.2 mm, a
  drilled frustum's traced edges by 2.5 mm, which OCCT read 1.4e-4 off in volume).  The file's `v`
  is now the kernel's times `cos α`.

- **A pcurve in a net's parameters is written as a line only where it is one** (#993 stage 1): an
  affine image's face is written as its preimage's net, whose parameters reach an angle at the arc
  parameter, and the test that an edge's curve in them is a line looked only at eighths of a turn,
  where the two agree by symmetry: a sheared torus's circles were written as lines 0.075 mm off
  their edges between.  The test reads sixteen uneven fractions, and such a curve is the cubic
  fitted within `step::EXACT`.

- **A spindle torus's lemon is written as a degenerate torus** (#993 stage 1): a toroidal surface's
  radii are positive lengths, and the kernel's torus of negative major radius was written as one.
  It is now `DEGENERATE_TOROIDAL_SURFACE` of major radius `−big` with `select_outer` false, its
  pcurves in that surface's parameters `(u + π, π − v)` and its face's sense turned with them
  (`step::turned`; `step_check` reads the degenerate torus and the turned sense).

- **A rational net's foot is not stopped by a seam or a pole** (#993 stage 1): `geom::net_inverse`
  took the first foot Newton's method settled on from a pole's Greville point, one held on the
  domain's edge among them, and a warm start held there; a ball's net read a point on it 2.2 off.
  A foot held on an edge is sought again across a closed net's seam and from beside a collapsed
  row (`net_settle`), the first foot inside the domain or on the sheet taken, else the nearest;
  the grid's last resort polishes its eight nearest distinct samples by Newton's method.

- **A sheet's offset at a pole is the pole's offset** (#993 stage 1): `Surface::Offset` returned the
  sheet's own point where `S_u × S_v` vanished (and a garbage normal where rounding left it a hair
  off nought); it now takes the normal's limit along the collapsed row, so a ball's net offset is
  the ball grown, and its partials there carried from beside it.

## [0.21.0] - 2026-11-22

- **An edge is read against what its faces are known to meet, by one rule** (#990): an edge lies in
  each of its own faces' surfaces, so it meets another surface only where one of those faces meets
  it.  New `meeting::Met` (the two surfaces are one, or meet on these curves and touch at these
  points) and `meeting::Shared::known`, what an edge's faces are known to meet another surface on,
  given (#880 Q1b) or in closed form (#962 item 7).  The arrangement reads an edge against those
  meetings in closed form where both are lines or circles, tangencies among the crossings with no
  search, in place of the given meetings' own path and a search a double root refused.  A vane
  filled into a spherical crown builds with its four torus stretches (198988.300 mm³, 22 faces).

- **Whether a standing ball's meeting comes back within the faces it ends on, read exactly**
  (#994, `fillet::dome_cut`): the meeting over the gap is split where it meets each end's surface
  (`query::curve_surface`) and read at one point of each piece, within by more than
  `tolerant::on_meeting` at the faces' turn, where it was read at 511 samples; a reading not
  proved refuses.  The bar `dome` and `dome_cut` read a point on a still ball's section, seam or
  meeting by is named once (`standing_bar`).  `fillet::faces_on` is private (its one user outside
  the file, the lowering's `held`, reads the faces `end_faces` decided).

- **A face's outward gradient** (`topo::Face::outward_gradient`, new): its surface's `gradient`
  turned where the face is the reversed side — what a run's end faces are read by (`end_at`,
  `beyond_end`), written once.  `fillet::meeting` builds the faces each edge bounds once for a
  run (`end_at` and `dome` take it), and `dome` reads the face going on from either side by
  `goes_on`.  The results are the same to the last bit.

- **One rule of a surface onto a surface, before a Boolean and after it** (#994):
  `tolerant::one_surface`, new, is the reading `Arrangement::classed` joins faces into one surface
  by (within `ON_CURVE` tolerances over what the faces' boxes share and as far past it as
  `on_meeting` at `LEAST_SINE`; the same to the tolerance where they share nothing), and
  `fillet::one_surface` reads two faces of a body by it over their boxes, where it read them by
  `ssi::same` to the tolerance: faces a union made one surface, each kept on its own operand's
  surface leaning a hair off the others', are one side to a ball and one surface to the field.

- **Two curves on one surface cross within the reach in every reading of `query::crossings_in`**
  (#994): `curve_curve` is read at the reach in every test it makes (its doc says each is a test
  of two curves coming within it of one another); two cuts of screwed sheets and a carrier's
  roots are kept where they lie within the reach of the other curve inside its stretch by as
  much, where the stretch was read by the tolerance; whether two sheets, screws or planes are
  one, and a carrier's roots, are still read to the tolerance.

- **Two surfaces resting on one another at a point, their least distance in closed form, are
  known to meet there alone** (#994): `ssi::meeting_resting`, new, is `intersect` with the point
  `apart` finds them resting at, which `meeting::Shared::known` gives as their meeting (no curve
  and that touch), so an edge lying in either is read against it as every known meeting is
  (`boolean`'s `on_known`), where it was searched and, refused, sampled at 64 points for the touch
  (`resting_on`, which now reads only pairs whose meeting has no closed form).

- **Two surfaces clear of one another, or resting on one another at a point alone, meet in no
  curve by one rule** (#994): `ssi::apart` reads their least distance in closed form where it has
  one (`ssi::least`: two cylinders leaning apart, a sphere and a plane, cylinder, sphere or torus,
  and — new — a plane and a torus), and where it is within the tolerance asks the touch there the
  question an arrangement asks a resting touch (`ssi::touch` definite, `ssi::alone_over`),
  replacing `ssi::rods_apart` and `ssi::ball_clear` (below), each a rule of its own: the rods'
  lean bound, borrowed from `SHALLOW`, now follows from the touch's own radius (`sin θ ≥
  SHALLOW / √2`), and a ball a hair off a tube's axis — within the tolerance of it round a whole
  circle — is no longer read as meeting it in no curve. A ring resting aslant on a plane meets it
  in no curve in closed form, where it was traced. The plane–sphere arm `intersect` never reached
  (the two meet about the sphere's own axis) is gone.

- **A span of a meeting along a face's boundary is a rule of tolerant topology**
  (`tolerant::along_boundary`, new), and whether the edge it lies along was laid
  in the other face is phase 1's answer (`Meets::Along`), looked up, where it was read again from
  samples at the reach and disagreed with it (116 spans in `brep_coincident`'s strips, two in
  `composed_rounds`, the results the same to the last bit).

- **Two cylinders' loops: `D`'s roots isolated, not sampled** (`ssi::cylinder_loops`): whether
  the discriminant keeps above nothing is read from its enclosures (`util::isolate`) where it was
  read at 4096 samples and a golden-section search; the loops' chord bounds are named
  (`LOOP_CHORD`, `2 ON_CURVE tol`, the parameter's own resolution) and a loop past `LOOP_POINTS`
  points is traced rather than cut off. `spill`'s checks that a section lands on the seam read the
  arrangement's reach (`ON_CURVE` tolerances) where they read a millionth of the part's size.

- **A run's end read by one walk, and its sides by one rule** (#994): new `fillet::beyond_end`
  (the faces beyond a run's end face shorter than the section that cut it off too, with the vertex
  each is reached at), `fillet::others_at` (the faces at a vertex besides a run's sides),
  `fillet::goes_on` (a face going on from a side, `tangent` to either side's normal) and
  `fillet::one_surface` (two faces of a body on one surface the same way out: `ssi::same` and
  their outward normals one) — what `end_at`, `dome` and `meeting` read, now public so a reader of
  the same boundary reads the same ends.  `meeting`'s sides compare outward normals, not the
  `reversed` flags: two faces of one plane whose frames point opposite ways and whose flags differ
  face the same way and are one side.


- **A face too short for its ball is told one way** (#994): `fillet::larger_than_face`, new, is
  the sentence the rolled ball's refusal (`holds_ball`) and a lowering's carried one say alike —
  the face too short, the face across the edge it ends at, how far that edge stands off the other
  face and where, how far off the ball touches it, and what to do; the rolled ball's refusal now
  ends "so no ball of that radius rolls against it there — it would roll on across that edge
  against …. Make … reach past the ball's touch (or remove it, where it is a sliver a cut left), or
  round the edge smaller than … reaches".  `fillet::reaches`, new: whether a curve stands as far
  as a height off a surface, read exactly at its ends and where it meets the surface's offsets
  (`query::curve_surface`), no sample of it.
- **Faces on one surface are one surface whatever order a Boolean's operands come in** (#994,
  fixture 115's feet and lip at a plate's true edge): an arrangement reads which faces lie on one
  surface face by face before any phase asks (`Arrangement::classed`) — two of one kind joined
  where `ssi::same_over` holds over their two boxes, a class every face so joined, standing for it
  a surface every face of it lies within the reach of — where it had joined each face onto the
  first surface given an index over the box the faces before it filled, so a pad leaning `1e-7`
  rad read first stood for the plate's top along its whole length and the plate's other face on
  that plane was a surface of its own.  New: `meeting::Shared::class` (two classes of one kind are
  never `one`).  Two curves on one surface cross where they come within its reach
  (`query::crossings_in` reads `curve_curve`'s closed forms at `ON_CURVE` tolerances, as it keeps a
  carrier's roots); a vertex on an edge at its end is that end, the two made one
  (`tolerant::onto_edge` and `tolerant::Onto`, new: the stretch and its ends read from one
  inverse), and the box a vertex is sought on an edge in reaches as far as that rule.  So a plate,
  a lip and a foot whose pads lie flush in its thickness or abut its edges unite in every order,
  where some orders were refused ("a plane's pieces do not close", "a piece …
  touches … along no face", "a shell … kept on one side … and dropped on another") and the rest
  built with a face more or less.

- **Faces crossing along the line their boxes share are two surfaces, and a meeting along a
  face's boundary is kept** (#994, fixture 115's strips past the reach): `Arrangement::classed`
  reads two faces over what their boxes share and as far past it as a point near both is read onto
  their meeting at the least sine (`tolerant::on_meeting` at `LEAST_SINE`), so two faces whose
  boxes share only the line they cross along are one surface only where they lean apart less than
  a meeting is resolved at — read over the line alone, a plate's top and a lip's pad turned `1e-3`
  rad across it were one class, and a third operand's meeting with it was laid `3e-4` off the pad.
  And `Arrangement::kept` keeps a span of a meeting lying along a face's boundary within
  `ON_CURVE` tolerances at every eighth of it, as the vertex-onto-edge rule reads it — unless that
  edge lies in the other face's surface all along and is laid there as it is — where it had
  dropped it as outside the face and left the other face a slit.  Strips turned `1e-5` to `1e-3`
  rad across a plate's faces, in its thickness or abutting its edges, now unite in every order to
  their closed form, where some orders were refused ("a shell … kept on one side … and dropped on
  another").

- **A boss on a lobe of a plate, of the lobe's radius or a hair off it, builds** (#994, fixture
  141 of #961): three readings of an arrangement agree with the reach two features are one at.
  The complex orders faces round an edge a step into each from the face's own point at the edge,
  not the edge's, which stands within the reach of its faces and not on them
  (`complex::Complex::new`); a piece narrower than any outline the readings draw — a crescent a few
  tolerances wide — is read inside all the same (merged with #996: by the one reading of a strip
  thinner than its outline, `reading::beside_halves`, below), not dropped as having no inside; and two circles in one plane are read touching only where they
  stand within the tolerance of one another (`query::curve_curve` by `plane2::circles`), not where
  the chord they share stands within it of the first.  Refused before as "a shell of the
  arrangement is kept on one side of a cylinder … two of its cells joined round an edge" and "a
  plane's pieces do not close" at radii a micron apart.

- **Two cylinders resting on one another at a point meet in no curve, in closed form** (#994 item
  5): `ssi::intersect` reads two cylinders whose axes lean apart and stand at least the sum of
  their radii apart, less the tolerance, as meeting in no curve (`ssi::rods_apart`) — clear of one
  another, or touching at one point — as a ball resting on a plane is read.  They were traced, and
  the search for a meeting no edge crosses found a point beside the touch that the trace could not
  follow ("a cylinder and a cylinder meet at …, where no edge crosses, in a curve that could not be
  traced", or "nearly touching"): a blanket round over a clevis's top.  Two crossing, or leaning
  less than a degree apart (where they stand within the tolerance along a stretch), are traced as
  before.

- **Two surfaces resting on one another at a point meet there alone, whatever their kinds** (#994
  item 5): a definite touch (the relative curvature `Q` definite) is read alone whatever the
  faces' size — merged with #996's item 3, by its one rule, `ssi::alone_over` over the touch's
  radius (below); the second-order reach `8 √(2 tol / λ)` this entry first read it by
  (`ssi::resting`) is gone.  `ssi::touch_near` is Newton on the difference of the two exact unit normals,
  settled by the height a step changes, and finds a touch whose `λ` is small.  An edge refused
  where a surface of its own rests on the other is read as touching it there, alone over the
  touch's radius (`boolean::resting_on`).  A ball standing its radius or more from a cylinder or a torus meets it
  in no curve, in closed form (`ssi::ball_clear`).  A cylinder, a torus, a ball resting on a
  cylinder, a torus or a cone at a point was refused ("a cylinder and a torus meet at …, where no
  edge crosses, in a curve that could not be traced", "nearly touching", "pieces do not close").
  No public API changes.

- **Two cylinders whose axes lean apart meet in closed-form loops** (#994, fixture 146): where the
  lesser goes right through the other, `ssi::intersect` gives the meeting as two closed traces
  whose points are the graph of the meeting over the lesser's angle (`ssi::crossed_cylinders`,
  `cylinder_loops`), sampled so no projection between two crosses a neck to the other loop — no
  march.  The two ellipses of one radius and crossing axes are kept within the tolerance, the
  axes' gap now read by the axes' nearest points.  A loop turning back, or a lean under `SHALLOW`,
  is traced as before.  Rods of radius 6 a micron apart crossing were refused ("a cylinder's
  pieces do not close").

- **A run ends on every face beyond a short end face that faces on past it, and a ball too large
  for its face is said by that face** (#994, fixture 147's vane): `fillet::end_at` follows each
  edge an end face makes with the run's faces to its other vertex — only where that edge is no
  longer than the section's size (a round's radius, a flat's longer leg), so the faces past the far
  end of an end face as long as the run's whole end (a hub's side an arm's round ends on) do not
  end it — and a face there that faces on past the end (`fillet::faces_on`: its
  outward normal turned more than a degree from square to the run, off its end) and that a closed
  form reads (`fillet::cuts_off`: a plane, a cylinder, a cone, a sphere or an
  affine image) cuts the run off too, kept on its material's side, and its edges are none of the
  ball's band — a vane's toe cut by a slope `1e-4` over the foot, its upright face shorter than
  the section, cut its side's rolled round off at that face alone and refused the slope's edge with
  the side as entering the band ("larger than `vo0` can hold").  One lying alongside the run (the
  slope along the toe's own foot) ends nothing.  `holds_ball`'s refusal now says the face the ball
  overflows, the face it ends at, how far that edge stands off the other face and how far off the
  ball touches it.

- **Whether a face goes on tangent from a run's side is one public test** (#994):
  `fillet::tangent(n, m)`, new and public — two unit normals one either way, `1 - |n·m|` within
  `1e-9` — is what `end_at` reads an end face going on by and what a standing ball's dome reads
  an end no face goes on from by, so a caller predicting either reads it the same way.

- **A standing ball's dome carried past an end a face cuts across** (#994): `fillet::roll`, where
  the ball stands still over a stretch of its loop and the stretch ends where a face cuts across
  it (a lid's chord, a hub's side across an arm's rounded end), no longer refuses ("no stretch of
  its dome is carried past and cut off by a face yet").  The dome goes on round past that end as
  far as the faces' meeting stays out of the faces it ends on: round the whole loop (the meeting
  in closed form, the whole loop's hemisphere) where both ends are cut across, half round from
  the other end's section where a face goes on tangent there — then cut off by every face at the
  cut end (a plane's half-space, a curved face's solid).  Refused by name where the meeting comes
  back within those faces elsewhere, where the run going on ends apart from the ball's section,
  or where the surfaces meet in no closed curve in closed form.  No public API changes.

- **A round beyond a seam that starts where its touch crosses the seam** (#994): `spill::Beyond`
  has a new field `seamed: [bool; 2]` — with `run`, an end where the ball's touch crosses a line
  seam lying aslant the edge, the piece starting at the section through it (square to the edge,
  the touch the vertex on the seam, no strip of the next face there) and not carried past it, the
  edge's own run glued to it there.  `round_beyond` builds it; a cap carried past an edge's end
  whose touch has come back short of the seam is refused rather than built inside out.
  `flat_beyond` refuses a seamed end.  **Breaking** for code building `Beyond` as a literal: set
  the field (`[false; 2]` for what was built before).

- **An end pose's seam stands by a rule, not by rounding** (#942, `swept::closed::seam_away`; the
  torus-general-position branch's 7bf4d72, re-applied): among the touched angles' gaps, those within
  `HALF_READ` of a turn of the widest are alike and the first from the frame's own `x` is taken. The
  full turn builds at sixteen seams (`the_full_turn_is_built_wherever_its_end_poses_seams_stand`), so
  it is taken: every case builds as before, the thin tumbling torus with 29 faces where it had 28 (a
  face its seam now crosses parted), its volume the same to 1e-14.

- **A bridge's end gives way to a double curve within the arrangement's band of it** (#942
  T1d-tori, new `swept::rings::give_way`, `Way`, `fitted_giving_way`, `Fitted::ways`): a narrow
  pair's bridge ends where `s''` leaves the fold's band, at the depth of its least — a construction
  line — and a double curve's preimage that starts on the fold at its swallowtail point crosses it as
  `s''` climbs; where it crosses the sheet's rates are all but one way, and the thin tumbling torus's
  first curve ran within 8.8e-7 of the end in space (three tolerances) over 9.9e-4 of its length,
  inside the band (`tolerant::ON_CURVE` tolerances) within which the arrangement takes two curves for
  one: the strip between was laid as one edge and the check refused a pcurve 8.47e-7 off. Each branch
  of each double curve (its points between swallowtail points) that comes within that band of the
  bridge's end nearest it, and spans a stretch's rolls as a graph over the roll, is that end over
  every stretch it spans: the reader puts the end on the branch's preimage at each roll (a cubic
  spline of its angle over the roll through the traced points — settled row by row beside the
  swallowtail point the pair is ill posed, two families 1.5e-6 of an angle apart), the face before
  the bridge ends on the double curve, and `cut_along` lays that branch as no chord. brep-bench's
  `tumbling-torus-thin` is built: 28 faces, checked at the call's tolerance, held to membership and
  agreeing with the sweep's definition at all 20 000 points of its box, its mesh within 1e-5
  enclosing 0.6962961 (cadrs 0.69630) — and so with the observer's origin moved by one ulp or by
  1e-6 either way, its mesh's volume the same to 1.2e-6. Each sheet enters with its seams first (new
  `rings::seams_first`): where the arrangement takes two of a sheet's edges for one it keeps the
  first and reads the other uses as inverses of it, and the face given way ends on the fold at the
  swallowtail point, where that inverse is ill posed — with the chord on the other leaf kept
  instead, the bench's input passed the check by luck and one ulp off it was refused (a pcurve 1.2e-5
  off, its foot on the leaf folded back). With `boolean::carried_pcurve` (merged from the full turn's
  branch: a piece merged into another edge carries its own pcurve) every input builds even without
  the seams first, but the face given way then carries the far leaf's chord as its seam and
  `props::volume` reads 0.054; with both it reads 0.6963028 (cadrs 0.69630), the same to 1e-9 one ulp
  off, and the same in every run. The half turn gives no way and is unchanged. `depth_probe` reads
  `ends` and `ratio`; `ring_profile` reads `nudge`, `fluxes` and the misfits after a build.

- **An inverse pcurve read beside a fold** (`topo`, #942 T1d-tori): a foot carried from the node
  before (`at_and_derivative_from`, as `props` reads an edge) that stands farther from the edge's
  point than the edge's own gap is sought again from the line between the pcurve's ends, and the
  nearer kept — the thin torus's double curve dipping below a swallowtail point's row had its foot
  carried onto the face's top row and held there by the domain's edge, 1.7e-3 of the roll off; and
  where the surface's two rates stand one way to half the digits (the square of their sine below
  `HALF_READ`), the rate in parameters is read by the chord of the curve's own feet either side, as
  where the least squares has no answer (a rate in `v` read −0.997 against the feet's −5e-6). The
  thin tumbling torus's `props::volume` from 0.785 to 0.6975 (its mesh's 0.6963).
- **brep-bench's `tumbling-torus-full-turn` is built** (#942): 35 faces, volume 23.6738854 (the
  peer kernel cadrs's 23.6739), its check clean at the call's tolerance, in some 39 s
  (`swept_rings::the_full_turn_is_built_closed`, held to membership). Two last changes. A double
  curve joined to its swallowtail point (`swept::rings`'s `joined`) is laid in chords doubled
  until each leaf's chord straight in its own `(θ, t)` stands at its middle within the tolerance of
  the curve's own middle: across the kernel each preimage is a parabola, and the leaves' straight
  chords parted by 3.8e-4. And a piece merged by the arrangement into another edge keeps its own
  polyline pcurve, carried onto the other's parameter (`boolean`'s `carried_pcurve`), the merge's
  gap read at either polyline's vertices too; inverted from the other's curve, the full turn's
  landed on the leaf past the fold, 1.3e-5 off. It builds wherever either end torus's seam stands
  (`swept_rings::the_full_turn_is_built_wherever_its_end_poses_seams_stand`) and with its observer's
  origin moved by an ulp or by 1e-6 (`ring_profile full-at`).

- **A trim's refusal names the piece that is mixed, not a face tangent to it** (#942,
  `swept::trim`'s `missing_across`): a point read across an open edge on a candidate face is on a
  kept face where a face of the solid on that candidate's own surface holds it. Read against the
  face kept beside the edge alone, a candidate tangent to it along the edge (the full turn's start
  torus, its rim the tube's) read as kept, and the refusal named the torus; it now names the early
  tube's mixed piece.

- **A ring's tube cut where it passes back over itself, and holed where an end pose crosses it
  inside a face** (#942, the full turn): `swept::closed::ring_entered` now enters
  `depth::passed_back`'s runs with the fold pairs' double curves. `rings::traces` reads a closed
  trace inside a face through a place the caller knows — where a curve cut into the face ends on
  the tool inside it — and a face's pieces among its chords keep a component touching no side as a
  hole (`rings::loops_of_square`, gated in
  `swept_rings::a_closed_chord_inside_a_faces_square_is_a_hole_in_the_piece_about_it` and
  `the_full_turns_tube_is_holed_where_the_end_torus_crosses_it`); a piece touching no side is judged
  beside its longest chord. A chord cut at one of its own points no longer takes a step of no
  length there. The full turn's trim is refused next by the check, at a double curve's edge merged
  across the cut where the contact changes shape. Reading the end rows costs the half turn 60 ms,
  the 80° torus 26 ms and the thin 1.1 s, where they find nothing (`ring_entered` now marks the
  road's fit as its own phase: its time had been read as theirs).

- **Where a ring's sheet passes back over itself, read off the depth** (#942 T1d-tori, new
  `swept::depth::passed_back`, `seams_through`, `Seam::own`): over a whole turn the tube late in the
  roll sweeps across the tube where it began, a crossing no fold pair's double curve is. Each end row
  is read for where the far cover changes sign, the cover's boundary traced through there with no
  search (`zero_set::through`), and the runs an instant inside the roll covers kept, each ended at
  its corner on an end pose's trace and laid as a double curve is, with its partner
  (`swept_rings::the_full_turns_tube_passing_back_over_its_start_is_read_from_the_start_row`).

- **Two given curves one operand holds as edges cross on a face of another at a vertex they
  share** (#942 T1d-tori, `boolean`'s new step `given_crossings`): a sweep's sheet passing back over
  itself — the full turn's tube, late in the roll, over its own start rim on the start torus — holds
  both as its own edges, and no phase read an operand's edges against one another, so the rim
  dangled there and a piece of the torus leaked round it. Both are now cut where their curves cross,
  to the tolerance (`arrangement::two_given_edges_of_one_operand_crossing_on_a_face_share_a_vertex`).
  The full turn is refused further on, beside its fold pair's swallowtail point: an open edge of
  the ring sheet's faces near (3.0803, 2.6830, 1.6896).

- **The tool at the roll's start and at its end met where both bound the sweep** (#942 T1d-tori,
  new `swept::depth::ends_met`, read by `closed::ring_entered`): over a full turn the end pose's
  torus stands beside the start's, and most of their meeting is buried; two arcs of it, each some
  0.02 long, bound the sweep, ending at corners on the tubes' seams with either pose, where the
  other pose's signed distance changes sign. Those corners are found along the given seams, the
  meeting is traced through them (`meeting::through`) and settled on both surfaces by alternating
  feet, and each stretch is given where both poses are uncovered at its
  middle (`depth::cover`). The trim completes a witness's meeting at no crossing the sweep is proved
  to hold or leave (`trim::completed`): a buried meeting needs no cut. The full turn's refusal stands
  where it was, now without the false claim that search missed the tori's meeting
  (`swept_rings::the_full_turns_end_poses_meet_uncovered_along_two_short_arcs_given`).

- **A far cover is read from the top of its own contact's climb** (#942 T1d-tori,
  `swept::depth::cover`): the end of a point's own contact is where its distance from the tool first
  falls a rounding below the greatest sample so far, not below the sample before. Where the own
  contact climbed barely past the rounding and the far instant then fell slowly, no two neighbours
  stood a rounding apart and the point was read `Alone`: the thin tumbling torus's lens beside its
  second swallowtail point (climbing to 3.1e-8 against 3e-8, held 2.2e-6 deep 0.018 of the roll
  on) was kept as boundary where the tail above its row was dropped, and the boundary was left open
  there. `depth_probe` reads `cover`, `pieces`, `edges`, `rowgap` and `fit t0 t1`, and `face` an
  offset.

- **A ring touching a meridian whole enters only what depth keeps of the tool at either end**
  (#942, `swept::touched`): the end poses' tori were entered whole, and beside the strip's rim the
  part of the torus beyond the meridian stood tangent to the strip to second order — 1.3e-9 rad
  apart at the edge, 6.5e-6 a full step in — so the build stood on the fitted tie reading them at
  its farthest depth. Each end is now its kept part: the quadrant behind the meridian between the
  strip's and the branches' rims and the equator's meridian, and the wedge between each end
  piece's leaf rim and its crossing, its torus framed so neither seam crosses a face. The bench's
  ring along a spline builds to the same volume (10696.461766118806 against …784) with the same
  seventeen faces and no tie left for the fitted tie alone. `complex` says, under
  `SOLVENT_BREP_DEBUG`, each pair of ways in a fitted surface's tie alone ties. A ring a hair off
  the symmetric case (its centre moved 1e-9 along the path), still read touched whole within the
  rounding, is refused `Curved` at the meridian rather than `Failed` in its fit.

- **An edge leaving a point of a known meeting is read there by construction** (#942,
  `boolean::on_known`): where its end lies on a given curve and it runs on hugging the face within
  `ON_CURVE` tolerances, that run is the touch at the end, and the search reads only the rest. The
  ring along a spline, whose kept wedge's rim hugs the end piece from their shared corner, built
  in 8.7 s with five seconds an end in a refused search; now 3.5 s.

- **An exact surface beside a fitted one is tied round an edge at the tolerance's angle** (#942,
  `complex::tie_between`): `16 tol / ρ` of the exact surface's least radius, capped at `TANGENT`,
  as two exact surfaces already were; `TANGENT` now decides only two fitted surfaces' ways.

- **brep-bench's 80° tumbling torus is built at every spelling of its motion** (#942, `complex`):
  it built only where its observer's origin was (0, 0.5, 0.5) exactly. An end pose's seam stands
  in the widest gap among angles spaced evenly round it, so rounding chose the gap, and with the
  start torus's seam crossing its touch just past a corner of the inner tube's pieces, a short edge
  of the touch had the tube's fitted sheet leaning 2e-4 into the torus at first order, past
  `TANGENT`, and was ordered so, while the rest of the touch was ordered by a step in the other way:
  three cells one, refused by the judge. Two ways into faces from an edge that a step in turns the
  other way round, having stood apart in the edge's order by no more than the tolerance
  (`g² s / 4 (g − h)`, new `complex::turned_back`), are now a run of tangent ways ordered by the
  step in. `ring_profile` reads `eighty-at` and `half-at` (a case at any spelling of its motion).

- **brep-bench's `tumbling-torus-half-turn` is built** (#942 T1d-tori, `swept::rings`,
  `swept::closed`): a fold pair born partway is parted at its swallowtail point, not its birth. The
  birth's row is a construction line, and the pair's double curve, which begins at the swallowtail
  point and runs back below it, stood within the tolerance of that row's contact over 8.6e-4 of it,
  where the arrangement cut the row's edge at the point and the trim was refused ("loop breaks in
  parameters"). Where the stretch holding a swallowtail point begins at its pair's birth, it and the
  stretch before are fitted as one up to the point with the pair read as not yet born (new
  `rings::fitted_unborn`, `Fitted::unborn`: an instant whose shape is not the stretch's first read
  with the pair nearest the swallowtail point's angle not put in, the folds check passing over the
  newborn pair's bridge as over any bridge), and the rest from the point. The pair's sliver before
  the point lies wholly in the tail above the double curve, which the trim drops. The half turn: 20 faces, volume 12.2377154 (cadrs
  12.2377), 5.9 s; `depth_probe` reads `sliver` and `about`, `ring_profile` `agree`. A double
  curve's point past a stretch's end ends its line though the point before stood on the end
  (`rings::cut_along`): the thin torus's second preimage, leaving its swallowtail point's row and
  crossing it again further on, was laid along the row.

- **A ring touching a meridian whole is cut from a blank, entered by depth** (#942, the depth trim,
  new `swept::touched`): brep-bench's ring carried along a spline, refused by name until now, is
  built through `closed::cut_from` (2.8 s, volume 10696.461766). Of each contact parallel's sheet
  the leaf depth keeps, cut at the meridian; the strip; and at each end the other leaf from its rim
  to where it crosses the end pose's tool, each its own sheet fitted over its closed form, every
  meeting given. `member::Swept` gains `sampled`: asked for by this entry alone, a path that
  encloses nothing is read at its greatest sampled speed rather than refused `Unbounded` (no proof).

- **The zero set of a scalar function over a rectangle of parameters, traced** (#942, new
  `zero_set`): `trace` follows `f = 0` (a least value `min over s of g` with its minimiser, through
  the `Field` trait) by arclength in the caller's surface metric, cut at the corners where the
  minimiser switches branches and at the rim and given inner edges, each piece's ends classified;
  seeded from the boundary, the caller and a halving search that proves cells free or monotone where
  `Field::bound` encloses `f` and its gradient, and says what it only sampled where it does not. `through` traces from
  the caller's seeds alone, completeness not sought.

- **A double curve traced from a row's seed is joined to its swallowtail point; a tube's tail is read
  from the depth** (#942 T1d-tori, `swept::rings`, `swept::closed`): the swallowtail points are
  sought in every stretch (`rings::swallowtails`, kept as `Fitted::ends` where the rows also find a
  seed), and the march toward the pair is joined to its point along the swallowtail's normal form
  once every point of the join stands within the tolerance on outer leaves (`rings::joined`) —
  beside the point the two leaves stand within the tolerance of one another over a band, the curve
  fixed there to the tolerance alone, and the thin torus's march slid onto a fold's inner leaf 2e-3
  short of its points and cut the roll at false apexes. A place of a tube is tail where an instant
  other than its own covers it deeper than its fit (`depth::cover`), not where it stands above the
  curve over its first preimage's angle, which the joined curve turns back over.
  `tumbling-torus-thin` is refused later, on the row sewn at its first pair's birth, where the
  second preimage dips below the row and comes back.

- **A boundary read from the depth enters the ring road as a seam** (#942, `swept::depth`): new
  `depth::Covered`, the far cover's depth as a `zero_set::Field` over a ring's sheet (its gradient by
  the envelope theorem), and `depth::seams`, its zero set traced over a box of the sheet's `(θ, t)`
  from the caller's seeds, each chord's middle pulled onto it and held to the tolerance in space
  (beside a swallowtail point the sheet's rates are nearly one way and a first-order distance took
  a chord 3.6e-5 off as near); each `Seam` with the covering instant's preimages, and
  `Seam::curves` in `rings::cut_along`'s form. On `tumbling-torus-half-turn` it traces the double
  curve; the half turn's refusal is measured to be no missing seam (its birth cut at `s''` nought to
  3e-7; the double curve from its swallowtail point to the cut within 3.03e-6 of the cut's contact,
  the tolerance 3.2e-6). `depth_probe` reads `seams`, `birth`, `near`, `find` and `chord`; the
  sweep probe reads a dump's `faces`; `SOLVENT_TRIM_DEBUG` says the check's refusal.

- **The full-turn tumbling torus gets past its start and end tori** (#942 T1d-tori, `boolean`,
  `swept::rings`, `swept::closed`), and is refused further on, where the two tori's meeting found
  by search misses an arc between the two points where they touch. A given curve a face holds as
  several edges is laid as each of them, not the first alone (the tube's row at the start, cut where
  the end pose holds the tube beside it, left half the start torus's rim unlaid). Where a
  double curve lies below a stretch at a place's angle, dipping into the stretch before and coming
  back, the place above it is tail only where a pose holds it more than the tolerance deep
  (`Ring::held`, read off the ring's exact signed distance): a tail ends where its curve meets the
  tool at an end pose, and the places above that tool's chord stand on the boundary. A double curve's end stays where it is and the trace it stands on is
  cut there: put on the trace's polyline, it stood two tolerances from the same point on the leaf
  whose rim it is. `rings::entered_at` takes the test of the sweep's inside.

- **A fold pair's double curve is built from its swallowtail point** (#942 T1d-tori,
  `swept::rings`, `swept::closed`): where a stretch's rows find no pair of a narrow pair's leaves
  crossing — beside a pair's birth one preimage lies in the stretch before the cut, the other within
  the bridge — the swallowtail point is found where a fold runs along the kernel of the sheet's
  rates (`rings::swallowtails`, `Fitted::apexes`), and the curve built outward from it, its first
  pair from the swallowtail's normal form (`rings::double_curve_from_apex`). A double curve's march
  takes no pair whose preimages have met (nor, built from a swallowtail point, one whose second
  preimage comes back over the angle), and seeks the next pair from the last two where the last
  alone does not settle it. A tube's tail is read above its double curve over the angle round the
  axis and against the whole curve (`Fitted::tails`), not over a stretch's `u`.
  `tumbling-torus-half-turn` gets past its double curve beside the birth and is refused, by name,
  where the sheet's kernel through the swallowtail point stands within the tolerance of it and a
  sliver of the leaf is narrower than the tolerance. The `ring_profile` example builds the half turn.

- **The thin tumbling torus gets past its shallow refusal and its rim's slit** (#942 T1d-tori,
  `boolean`, `swept::rings`): a grid seed is a root the bisection reached within the tolerance,
  and none where the other sheet's signed distance changes sign by a jump — the thin torus's
  "two tubes meet at 0.00°" was a seed 0.03 (the tube's diameter) off the other tube, its distance
  read across a net's seam where the inverse leapt to a far corner. A double curve's end inside a
  face's square, standing on the tube's crossing with the tool, stays where it is — the tube's own
  vertex, where its other preimage ends on the rim — and the crossing is cut there, not the end
  put on the crossing's polyline 1e-6 off it, which left the touching rim a slit in the tool's face.
  `tumbling-torus-thin` is still refused, later: in the trim, beside the swallowtail point where its
  fold pair is born, among stretches 1.4e-4 of the roll wide whose tail stands within the tolerance
  of the boundary.

- **A ring touching a meridian whole at every instant is refused by name; its tubes are arranged
  with it at both ends** (#942 T1d-ring, `swept::rings`, `swept::closed::ring_entered`, `boolean`,
  `swept::dump`, `trajectory`): brep-bench's ring along a spline, read on the ring road. Along a
  path in a plane its axis lies in, a torus touches its top and bottom meridians whole at every
  instant, and the sweep of each is a sheet of its own — the groove's floor — that no contact
  curve's tube holds; arranged from the tubes alone, the groove and the block beside it were one
  cell. New `Ring::touched_whole` (and `Ring::meridian_point`); a meridian touched whole at two of
  the closed class's poses or more is `Curved` there, before anything is fitted. Beside the tube's
  vertex where a touching piece's rim meets a dipped one's, a seam's crossing whose seam down to the
  rim stands within the tolerance of the tool is that vertex (the fit's slope across the rim, 2.7e-5,
  had put one 4e-4 of the roll up the seam, its chord zigzagging 1.1e-5 off both surfaces round a
  sliver face laid over its neighbour), and a face two chords run into one vertex of is parted as
  its chords' planar graph. A grid's seed across a sheet's face is kept only on the other face's
  patch (`boolean::off_patch`, the reading `kept` makes): off it, a sheet's distance along the
  normal at a foot clamped to its patch has zeros of its own, and a seed 1.0 off the other tube was
  refused as the two meeting at 0.19°. A trim's dump writes a frame carried along a B-spline
  (`trajectory::Along`) by its curve, home, frame and name, made again from them (new
  `Path::along`, `Guide::spline`), which F5's dump refused by name. `closed`/`cut_from` take a ring
  to the ring road where K2 and the general road refuse it as `Curved` and `rings::admits` reads it
  (`closed::k2`): the bench's runner, which ended at K2's `Curved` at the torus's rim, is refused by
  name at the ring's top meridian. Where a contact curve crosses a meridian touched whole, `s''`
  changes sign without its sheet folding: the bridge's piece on the side clear of the sliver is
  touching, its rim on the meridian the crossing, and the sliver's piece alone is dipped (a narrow
  pair's bridge now shares its neighbours' branch). The meridian's touching half is fitted as a sheet
  of its own between the two tubes' crossings (new `rings::Strip`, `Crossing`, `Fitted::strips`,
  `Fitted::crossings`, `Ring::touched_near`) and entered with its sides the tubes' own seam curves,
  its meetings with the ring and the tubes given by construction (`entered` returns the strips after
  the tubes). Arranged so the groove and the block are still one cell, at the end poses' corners, and
  the refusal stands.

- **A definite touch is read alone by its own orders, not by the faces' size** (#996 item 3): two
  faces touching at a point, their meeting there the point alone to second order, were read so only
  where the touch's radius — where a trace cannot follow them — was under a twentieth of the
  smaller face; a rim's round on a short side crossing a wide blend's foot was refused ("a cylinder
  and a cylinder meet … where no edge crosses, in a curve that could not be traced").  Now such a
  touch is alone where `b`'s distance along `a` grows as its second order says over the whole
  radius (`ssi::alone_over`), and `meeting::meet`'s search passes the touches it found, which it
  refused before in the same words.

- **A turn joined to the legs tangent to it, exactly or all but** (#996 item 1): a quarter elbow
  whose section is clipped where it reaches the bend axis (a spindle torus, its arc up to 308°) and
  the cylinders standing on its ends build for every tube from a hundredth under the legs' radius to
  a hundredth over, the tangent one among them, each with the step it has. `ssi::disc_reach` reads
  a spindle's and a horn's torus away from its other sheet, so a near-contact on the lemon past the
  turn's arc is clear of its face; `ssi::intersect` meets a plane through a torus's axis in its two
  meridians in closed form (the turn's caps: 3.3 s of traced marches before); the unseen-meeting
  search's bounds over a strip are the torus's parallels', which vanish at its poles, and a meeting
  it finds off either face is not traced; `Brep::loop_area` and a cycle's area in a Boolean are
  Simpson's rule, doubled until settled (a crescent 308° long and a thousandth wide read the wrong
  way round); a piece thinner than its outlines is read inside from beside its curved halves, not
  dropped as a sliver while its sides stay two edges; and an inverse pcurve ending within its edge's
  tolerance of a pole takes the pole's collapsed parameter from its end, not from the far side of
  the axis (a union 2.6 times the solid it made). A use within its vertex's or edge's tolerance of
  a pole is at it wherever the pole is read (`Brep::close_poles`, a half's points in a Boolean), a
  pole's half runs along the parameter the pole collapses, and two uses of one edge at one place,
  out and back, are a spur and not a seam: an axle and a slab through the near-miss turn's poles
  build ("loop 0 breaks in parameters" at the pole before). **A tube all but tangent to another at
  a seam is on it**: `flush::tubes_flushed` (called by `boolean::combined_written`, as `flushed` is)
  moves a cylinder whose end circle stands concentric with and in the plane of the other's circle,
  its radius off by no more than `FLUSH` tolerances, onto that radius, exactly; the issue's
  document, cored and flanged as the fixture is, and every near-miss of its legs whatever is joined
  or cut after, build as the tangent turn.

- **One area rule and one pole rule** (#996 cleanup): `topo::green_area` is the Simpson-on-Green
  routine `Brep::loop_area` and a Boolean's cycles both read, its samples kept as the steps double;
  `topo::near_pole` the one reading of a point within a tolerance of a pole, at every site that
  asks. A piece's inside is read with its first bar and its finest outline drawn once, and a
  meeting's touches read alone (`ssi::alone_over`) only where the search passes them.

- **The bench's cube tumbling 75° is built** (#942 T1d-cube, `swept::general`, `family`, `topo`):
  a fan's crossing with itself is built from the pinch it is born at — the runs' corner where the
  sheet's rate across their rim turns over — as the pairs of points of the two runs that meet, each
  solved by Newton and marched out from the Whitney umbrella's own pairs, not traced toward the
  pinch, where the trace lost itself on the runs' rim. A wall's foot is found by a bounded
  Levenberg–Marquardt (`Sheet::newton`); on a run of a fan crossing itself (`Sheet::layered`) its
  last foot is trusted only where it settles on the point, else the nearest four of a grid are
  settled and the nearest kept (`Sheet::inverse`), any other wall's as before. An inverse curve
  on a face takes its feet's chord for its rate where the face is singular. New
  `nurbs::BSpline::with_knot`; a branch's end carried onto a rail or a pinch bends only its last
  span. The 15° cube's volume moves by 4e-8 with its crossing built.

- **The cube tumbling 15° is built** (#942 T1d-cube, `swept::general`): a fan's runs are
  found before the bearers are met, and two fans' branches beside a shared rail are traced on each
  run's own wall (traced on the whole wall a fan crossing itself folds over, they ran 1e-5 off both
  walls); any other curve given of a whole wall is cut to what lies on each run's wall, not given
  whole. The bench's 75° cube now gets through its trim, refused by the solid's check (a loop
  breaking in its parameters by 6.8e-7 beside a run's end); the 10° and 12° cubes are refused in
  their trim, with no fan crossing itself.

- **A branch beside a rail ends where the two fans touch** (#942 T1d-cube,
  `swept::general`): two fans' second branch beside the corner's path they share reaches the path
  only where the two are tangent, and its trace stopped short there or ran on along the path (the
  cube tumbling 75°: 3.95e-6 past the corner, at a sine of 7e-7), the branch left hanging in a face
  as a slit. An end within its meeting's reach of the path is carried to where the walls' normals
  turn past each other along it, and to the road's corner there, the curve cut at it. New
  `nurbs::BSpline::segment`, a curve's stretch exactly. The 75° cube is now refused where the 15°
  one is, the boundary open along a rail edge.

- **A fan that passes back through itself is cut into runs, their crossing given** (#942 T1d-cube,
  `swept::general`): an edge's fan was one wall over the whole roll, its strips faces of one
  surface, and where the edge's line passed back through where it stood a while before two faces of
  one surface crossed — refused by the trim's witness as a meeting of a surface with itself (the
  bench's cube tumbling 75°, its edge 5's fan). Each two of a bearer's stretches are met as two
  surfaces, its wall restricted to each (`family::Sheet::restricted`); a fan crossing itself is cut
  into the fewest runs of stretches that part every two crossing ones, each run its wall restricted
  to it and a candidate of its own, given the rim it shares with the next, where the runs cross
  (traced run against run, one curve across a run's stretches), and each meeting of the whole wall
  restricted to the run (a rail over the run's span). A fan crossing itself nowhere is as it was.
  The cube tumbling 15° and 75° get past it. A seed on a branch traced already
  is read within `tolerant::on_meeting`'s reach (two fans meeting shallowly traced one branch twice,
  4e-7 apart); a dump writes each wall with the number it is shared by, so a trim read back shares
  its walls as built and replays bit for bit. Gated by `swept_general`'s replays of the 15° and 75°
  cubes, refused where they are now and replayed alike.

## [0.20.0] - 2026-11-21

- **A drafted corner where an arc meets a side at an angle is built** (#962 item 8b): `build::offset`
  knew only corners that move along a line as the offset grows, so a draft of an outline where an
  arc meets a line or another arc at a corner was refused ("a curve where a cone meets a plane, not
  built yet").  Such a corner's edge is always a conic — a parabola where a line meets a circle, an
  ellipse, parabola or hyperbola where two circles do — and is built exactly as a quadratic
  (rational) Bézier, each arc's side its cone, reflex corners mitred.  New: `build::drafted_away`,
  the section's own rule for a side the draft takes to nothing (with the height it goes at), and
  `build::corners_move_straight`.

- **Rounds against a spherical crown** (#962 item 7): an edge lying in its own face's surface meets
  the other operand's surface only on that surface's meeting with its face, so where the search is
  refused and that meeting has a closed form the edge is read against it, tangencies included (a cap
  on a torus touching it round a circle, "was not proved").  `fillet`'s `holds_ball` reads the
  ball's band as the strip its section sweeps, each station's reach measured to the crease, not by
  height alone (a 2 mm ball "larger than" an R800 crown).  A sphere face whose boundary runs through
  the chart's pole takes the collapsed parameter from the half-edge ("a sphere has a hole in no
  piece").

- **An error building a face says the face once** (#962 diagnostics): `build::Seg::length` is a
  length whatever the curve's parameter measures (an arc's angle was compared to a length
  tolerance), and `build::no_length` is the one rule for an edge of none; the kernel's check names
  the edge.

- **A round as tight as its corner, and a boss rounded onto a filled edge** (#962 items 1 and 5):
  `fillet::roll_beside` builds the part of a standing ball's piece past the end of its run, a run
  going on from there holding it; `recipe::Rolled` gains `beside`, which asks for it.  **Breaking**
  for code building `Rolled` as a literal.

- **A rim's pieces glued at a seam the body reads as tangent** (#962 item 2): a drawing tangent to
  only some 1e-7 rad left the body seeing no end and the assembly no shared section ("two pieces
  joined at a section share no face there").  `recipe::Lowered` gains `gaps`, one per join, how
  far apart the two caps a seam glues stand; the chain is glued at that gap and its edge tolerances
  measured.  `boolean::glued` takes two faces as one surface where `ssi::same_over` reads them so.
  New: `tolerant::least_sine_apart`, the least turn at which two meetings are told apart.
  **Breaking** for code building `Lowered` as a literal.

- **An edge is a stretch two faces touch along only where it lies in both**: a pair of faces' stretches
  were every edge of one operand lying in the other's face, whatever face of its own the edge
  bounds; now an edge is one only where it also lies in this face's surface.  A rim rounded past a
  reflex corner 1e-3 rad off tangent builds again (a regression the next entry exposed).

- **A near-contact off either face no longer refuses a Boolean** (#961 item 2): `ssi::unseen_beside`
  takes a `clear(p, r)` callback, and a leaf cell clear of either face is neither traced nor
  refused (a countersink beside a counterbore, refused where the cone's other nappe passed the
  wall's cylinder below the floor).  New: `query::Located::face_clear`, and `ssi::disc_reach`, how far
  along a surface the points within `r` of `p` can be.  `ssi::unseen` and `meeting::meet` behave as
  before.

- **Faces on one surface but for rounding are one surface in every phase** (#961 item 3):
  `ssi::same_over(a, b, tol, region)` holds two planes, cylinders, cones or tori one where every
  point of either inside `region` lies within `tol` of the other; `meeting::Shared::index_over` and
  `Shared::one` index each face's surface by it over the overlap of the faces' boxes, within
  `ON_CURVE`·tol, and every phase of the arrangement asks that one index.  Pads drawn flush from
  coordinates rounded to five decimals build.  `ssi::same` is unchanged; new: `meeting::common`.

- **A round or a flat beside a seam along its edge into a cone** (#962 item 6): `spill::Beyond` gains
  `run`, the planes a piece carried the whole length of the edge past the seam is kept behind, and
  `spill::round_beyond` returns those planes with the piece.  **Breaking.**

- **STEP: fitted curves held to a bar, the stated tolerance's where one is stated** (#961 item 4):
  every traced edge and cubic pcurve was refined to a fixed 1e-7 at every marched point, whatever
  tolerance was given (a tube with one cross-hole, 3.3 MB at any tolerance).  One Hermite fit marches
  pieces sized by their miss, over a traced curve's length rather than its point count, each held to
  the bar on both faces it trims.  `step::write` and `step::write_assembly` take a `step::Fit`:
  `Fit::Exact`, every fitted curve within `step::EXACT` = 1e-9 mm, or `Fit::Within(b)`.  The tube is
  997 KB by default and 55 KB at `--tolerance 0.01mm`.  **Breaking.**

- **A span of a traced meeting lying along edges a face already has is those edges** (#962 item 3):
  the arrangement took a traced meeting for an edge one of its faces has only where the whole curve
  was one `Traced` lying along one edge (`along_an_edge`), and a traced meeting is fitted, and runs
  on past the faces; now each span it lays is checked against the faces' edges, any number of them
  (`span_along_edges`), and laid once. A ring kept within a cylinder its round crosses 0.001 deep
  has its meeting with that cylinder cut at the ring's top circle, which it passes 5e-7 under; the
  union beside it laid the meeting again a hair from those two edges, tangent all along, and the
  walk round the cylinder's face — reading ties nearer the node since #942 F6 — ordered the two
  wrongly ("a cylinder's pieces do not close").

- **The roads under any motion read no threshold of their own** (#942 F6): every local number the
  T1d work added to the ring road, the general road, the trim, `closed`, `contacts` and the Boolean
  is now the tolerance's, a feature size's, the rounding's (`util::fmath::HALF_READ = √ε`, `G` carried
  within `ε^(1/(order+2))` of a rim), the normal form's (a narrow pair's crossing within `√3 − 1` of
  its bridge's half-width), the trace's step, or the structure's (a side of a face's square read by
  its own way, a halving to the roll's rounding), or is gone. New shared rules: `closed::grain` (the
  roll over which no corner of the tool moves the tolerance), `closed::road_trim` (the hair a trim reads
  at, #880 Q1b's), and
  `rings::on_double_curve`. `rings::cut_along` takes the tolerance. A chord whose ends are snapped
  to one place has no length and is dropped; a double curve is stepped adaptively, by its own
  chord's sag. Brep-bench's swept category run before and after: the 68 cases that built still
  build, each within 1e-10 in volume and area but `tumbling-torus` (3e-9, beside the 3.3e-5 it stands
  from the volume made apart), the 23 refused still refused. The full turn's tumbling torus reaches
  its refusal in 34 s where it took 30: its first swallowtail point now stands where its double
  curve settles it, at roll 1.47717 — settled to `tol / r` it stands there to the digit — where the
  fixed step of `2e-4` put it 5e-4 of the roll past (1.47767). Its stretches either side are fitted
  over their true spans, entered in 43 faces where they were 38, and its trim reads the more.

- **Faces tangent along an edge are ordered round it nearest first** (#942 F6): the complex reads
  the faces tangent along an edge a step into each, and that step was a hundredth of their least
  exact radius or a thousandth of the complex, whichever is less — a thousandth of the box where a
  face has no exact radius. It is now read sixty-four tolerances in first, and ten times farther
  only while two still agree within a tolerance's lean there (`4 tol / step`), to that step at
  most. The drum screwed a short lead through most of a turn has rims' ramps thinner than a
  hundredth folding against the cylinders its side sweeps; a thousandth of its box read past them,
  so its solid depended on the box's size — built right in a box with a twentieth of its extent to
  spare, judged wrong with a tenth, at the tool's size or at the extent, and cut from a slab a
  hundred times its sweep it left the slab almost whole (99993.7 where 99897.9 is the slab less
  the sweep). It is now right with a twentieth, a tenth and half the extent to spare, and from the
  slab. Gated by
  `swept_closed::a_drum_screwed_a_short_lead_cut_from_a_slab_a_hundred_times_its_sweep_takes_its_sweep`
  (1.5 s), the slab left whole without the rule. The screw domain's room, a twentieth (#806), stands:
  it now decides how much a sweep reads, not whether its solid is right.

- **A double curve crossing its tube's seam bounds a tail beside it, not the whole tube** (#942
  F6): a ring's tube entered beside a fold pair drops what lies above its double curve's preimage,
  the swallowtail's tail; that preimage, read in the tube's `[0, pieces)`, is now unwrapped along it,
  as it already was where it is cut at the seams between faces. One crossing the seam ran from one
  end of the tube to the other, and all but a sliver of the thin tumbling torus's middle stretch
  was dropped: its tube was sewn into two candidates where it is one, and its trim searched three
  more pairs (85 s to 117 s, the same refusal). Gated by
  `swept_rings::a_double_curve_crossing_its_tubes_seam_bounds_a_tail_beside_it_not_the_whole_tube`
  (slow tier), refused without the rule. `closed::ring_entered` gives what the ring road enters
  before it trims (`RingEntered`).

- **A trace of no length is no chord** (#942 F6): a ring's tube entered at an end pose leaves out
  a trace of its face's meeting with the tool whose points all stand at one place on the face's
  square — the tool touching the face there, not crossing it; a trace along a side, a rim lying on
  the tool, is kept. The near-orthogonal tumbling tori each had one,
  two points 2.4e-13 apart where a crossing of the face ends on the rim, and were refused ("two of a
  ring's sheet's crossings of the tool end at one place on a face's rim"); their tubes are now
  entered, and they are refused later, where the end pose's torus face is assembled.

- **A sampled stretch held nearer than its tolerance where its fit closes in** (`cubic::fit_held`,
  `cubic::HELD_SPANS`): the cubic doubled until it stands within `held`, the nearest fit met within
  `tol` standing where a doubling no longer brings it four times nearer or its spans pass
  `HELD_SPANS`.  `cubic::fit_sampled` is the same fit held to `tol` itself, as it was.
- **The recipe is typed values, never JSON** (`recipe::Recipe`, `recipe::Node`): a writer builds
  the nodes itself and the kernel builds them as they are, with no text written and read back.
  `recipe::build`, `recipe::node` and `recipe::node_named` take a `&Recipe` or a `&Node`;
  `Recipe::read`, `Node::read`, `Section::read`, `Sectioned::read` and `Profile::from_json` are
  gone (`Sectioned::of`, `Profile::of`); `Profile::to_json` is `Profile::section`; `Writer`'s
  methods return numbers, not JSON, and `Writer::at` and `Writer::triple` are gone (`moved`);
  `cubic::bspline_edge` returns a `recipe::Stroke` and drops the fit it never wrote anywhere read,
  and `cubic::spline_edge` is the same cubic as a `build::ProfileEdge`; `swept::region::profiles`
  returns `build::Profile`s, built directly.  `Recipe` and `Body` are `Default`.  `Kind::Recipe` is
  gone: `build::sheet` checks its net itself (`Failed`).  **Breaking.**

## [0.19.0] - 2026-11-20

- **A half-space bounded by the material it is kept with** (`recipe::Node::Half`, #953): the block
  behind a plane standing over the box of the nodes it is kept in common with, reaching past that
  box so only the plane's face meets them. **Breaking** for code matching `Node` exhaustively.
- **Sheets and faces sewn into the solid they enclose** (`recipe::Node::Sewn`, `SewnPiece`, #953):
  each piece a profile's planar face or a B-spline net's sheet, named, sewn to a tolerance
  (`sew::sewn`) and refused where they do not close. **Breaking** for code matching `Node`
  exhaustively.
- **The ten moments of a solid, and of a face** (`props::moments`, `props::face_moments`, #953):
  `∫ 1`, the three first and the six second moments of `(X − c) / h`, a solid's by the divergence
  theorem and a face's by area, each read off the faces' loops as the volume and the area are, so
  nothing is meshed. Only the moments asked for are read.
- **The nearest point on a long B-spline reads its spans through an index**
  (`BSpline::nearest_indexed`, `BSpline::gap_indexed`): built once for a curve and kept, it reads
  the spans `nearest` would and finds the same foot. `Located::edge_gap` is bounded by a long
  spline's spans' boxes, so a point beside a long edge skips measuring it, and a polynomial net's
  inverse tries its last foot first, accepted by the bound every other candidate is.

## [0.18.0] - 2026-11-19

- **A ring's tube cut at an end pose carries the places it was traced through as the cut's pcurve**
  (#942 F3): `rings::chord_curve` returns, beside the curve, the places on the face it passes — the
  traced points and the meeting's own point settled between each two — at the curve's own
  parameters, and the cut's pcurve is the coarsest cubic through every so many of them whose image
  holds the curve's bar (a quarter of the tolerance) at each and at 64 places along it, where it was
  the curve inverted onto the face from the line between its ends. Beside a fold pair's birth the
  leaf folds back on itself within 2e-4, and the half turn's cut, so inverted, landed on the other
  fold ("edge 28's pcurve is 2.15e-4 off it"); its build now reaches the pair's untraced double curve.

- **A ring's stretches are sewn along a cut as one row, the cut's** (#942 F3): `sew::sewn_open`'s
  `across` now names which row a face's parameters lie on (`Option<usize>`, the cut's index) where
  it said only whether they lay on one, and two rows are one where they are the same cut's. The
  stretches either side of a cut are fitted a billionth of the roll clear of it; read by their
  parameters' values (equal within 1e-9 of the value) the half turn's two rows, 6.3e-9 apart, were
  two, nothing was sewn across its cut, and a stretch's row lying along the next stretch's sheet was
  searched for where it met it and not proved. Gated with no sweep by
  `brep::two_stretches_of_a_sheet_fitted_either_side_of_a_cut_are_sewn_along_it_as_one_row`.

- **A given meeting's curve that is an edge a face already has is that edge, laid once** (#942 F3):
  a ring's tube, cut along its crossing of the tool where it starts and given that chord as their
  meeting, had it laid a second time on itself, and the ring along a spline's tube face was refused
  ("a bspline's pieces do not close"). A given curve equal to either face's edge curve is now that
  edge, as a traced meeting along an edge already was, its crossings with the meeting's other curves
  read first and kept on them. The ring along a spline's arrangement now assembles; the build is
  refused later, where its cells' membership does not settle. Gated by each of its tubes arranged
  with the torus where it ends, its chord a later span of a curve of several
  (`swept_rings::a_tubes_chord_given_as_its_meeting_with_the_tool_is_its_own_edge_laid_once`,
  refused without the rule).

- **Two curves on a face crossing where one ends on a circle the face touches a plane along**
  (#942 F3): `query::crossings_in` reads one curve against a surface carrying the other. Where a
  circle's plane is refused, the circle's cylinder is read instead. A bull-nose's round touches its
  flat end's plane all along the circle they share, so a curve on the round reaching that circle
  touches the plane there: a double root no search proves, where it crosses the circle's cylinder
  square. The plane stays first, since a helix about the circle's axis lies on its cylinder. Brep-bench's bull-nose swung partway into the ring sector was
  refused ("where a traced … meets a plane was not proved") and is now cut to its settled volume.

- **A meeting given by construction holds its points of touching** (#942 F3): `boolean::Given` gains
  `touches`, points where its two surfaces touch beside its curves. An edge of either through one is
  read as touching the other there, with no search: a touch is a double root, which no search proves
  by a change of sign. The slide road gives them where a band's contact crosses a seam: the
  neighbour's face at each end pose, and every face of its candidate's solid, touches the band's
  sheet only at the seam points. Brep-bench's bull-nose pushed in at a lean, its side's rim touching
  its round's sheet mid-span, was refused ("a circle … meets a extrusion was not proved") and is now
  cut to its closed form. `Given` literals need the new field (`touches: Vec::new()` for none).
  Gated with no sweep (`arrangement::a_rim_touching_a_wall_at_points_given_is_read_there_with_no_search`):
  a drum's rim touching a parabolic channel's two extruded walls at a point each is refused with
  nothing given, and read there, its volumes to the rounding, given the walls' meetings and the points.

## [0.17.0] - 2026-11-19

- **One fallback for shallow meetings, marched in both surfaces' parameters** (#942 F1): where the
  trace is refused as shallow, `meeting::marched` marches each seed no branch holds along the
  solutions of `A(u_a, v_a) = B(u_b, v_b)` — the general road's four-parameter march, moved into the
  kernel as `meeting::parametric`, bounded by both surfaces' boxes of parameters and closed where it
  returns to its start — where it followed level curves `f = 0` in one surface's parameters. Those
  strayed 1e-4 from the 75° tumbling cube's fans at their 0.02° pinch, followed a wall's extension
  past its patch, and closed on themselves about each seed near a ball's pole; across the suite they
  read no branch the march does not, and are gone (`meeting::level_curves`). A plane crossing a
  cylinder and a ball of radius 100 at 0.02°, the closed forms bypassed, is met in the closed form's
  two lines and its circle to 1e-9, where the general method gave three lines and eight pieces of the
  circle 4.5e-4 off. The general road's branches beside its rails and the trim's completion now go
  through it too (`meeting::through`), where they called the trace and a march of their own.

- **A trim missing a meeting completes it from where it parts a piece** (#942 F2): a piece the trim
  reads is held to one verdict at up to eight of its points, and two that differ, the one off the
  boundary proved clear of it, are a witness, where a piece was kept or dropped whole by its first
  point. Where the result does not close, the faces either side of each open edge are read the same
  way. From a witness the trim walks the face between its two points, traces the meeting of each
  surface crossing it there that it was not given, adds it to what it was given and trims again (the
  tumbling cube at 5°, its branches beside its rails taken out, builds the same solid). What it cannot
  complete is refused by name: a pair met by search that missed the crossing, or a surface crossing
  itself (the bench's tumbling cube at 75°, its edge 5's fan passing back through itself). Faces
  whose surfaces were given a meeting are now always met in the trim where their boxes meet, and
  `trim::Report::completed` counts the curves completed.

- **A ring's double curves are cut into its stretches by the fit itself** (#942 F4): each double
  curve point's place round the loop is read from the seams' angles of the stretch's own net at its
  row, where it read a whole instant's contact (a root on every meridian and its joins settled) to
  find the two joins of its piece. That was 70% of the tumbling torus turned whole: 19 314 instants,
  74 s of 106, now 0.14 s. The turned torus reaches its refusal in 32 s, and the thin one in 58 s,
  where it took over forty minutes. Both are still refused, in the trim's Boolean.
- The ring road says where its time goes where `SOLVENT_BREP_TIME` is set: each step of a ring's
  build (the shape changes found, each stretch fitted and its narrow pairs' crossings sought, the
  double curves traced and cut, the stretches entered and sewn) with how many instants it read, their
  time on the cores and the roots read alone; the trim's Boolean beside its pieces' membership; and
  the arrangement's edges read against faces, all told and by kinds of curve and surface. The
  `ring_profile` example builds brep-bench's two tumbling tori so.

- A sweep refused in its trim is written whole where `SOLVENT_SWEEP_DUMP` names a directory
  (`swept::dump::dump_trim`, #942 F5): the tool, the trajectory by its structure (a twist, one seen
  from another, a twist placed at a pose), the roll, the bar, the trim's reading, the candidates and
  the meetings given them. A face family's wall (`Surface::Family`) and the rails and rims along it
  are now written and read back bit for bit. `load_trim` gives a `Trimming` whose `replay()` runs the
  trim alone, so the general road's and a ring's refusals are questioned without remaking their
  candidates: where the sweep's boundary crosses a line and on which candidate's face
  (`Trimming::boundary_along`), and what passes near a point (`Trimming::through`), put from the
  command line by the `sweep_probe` example.

- **A face swept along its normal whatever bounds it, and a tube about any smooth edge** (`offset`):
  an offset refused a curved face its own parameter lines do not bound, and a crease along any
  curve but a line or a circle. A plane's, a cylinder's or a sphere's move along its normal is one
  affine map of space, linear in the distance (a step, a stretch square to the axis, a scaling about
  the centre), so the face's sweep is the face carried between its two moved copies on the offset
  surface, its pcurves its own, walled by the ruled sheet each edge sweeps between its two images
  (`Blend`, or a plane where they lie in one) — exactly, where a profile's prism or a band of
  revolution does not take the face. A crease along any other curve is the ball carried along it
  (`swept::canal`, the one tube a ball sweeps along a path), flat-ended; along a closed edge a ring
  with no end (`swept::canal::ring`, `family::ring`: the frame's holonomy unwound along the roll,
  the wall's `s` periodic), so each face's moved copy lies along it whole; refused, with the radius
  and a point, where the curve turns tighter than the distance. brep-bench's
  offset/cylinder-cut-at-thirty-degrees-grown and the slant-cut cylinder grown by ½, 1, 1½ and 2
  build to Steiner's formula within 1e-11; grown past the ellipse's curvature they are refused.

## [0.16.0] - 2026-11-18

- **The contact's road under any motion, begun** (`swept::general`, #880 T1d): a polyhedral tool's
  candidates under a motion no constant twist takes — its contact read per tool at each instant,
  chords of its faces' characteristic lines and stretches of its sharp edges, cut where its shape
  changes; each piece on a moving wall (`family::Sheet`) per edge or face, its strips the faces of
  one candidate; and the meetings known by construction given. No build takes it yet: a stretch born
  at a point of its edge pinches the edge's carried line, and two edges may sweep one surface.
- **A ring's fold pair narrower than the band it is read in is seen** (`swept::rings`): its least
  `s''` sought along the band on the curve's own branch, where samples alone read the whole curve as
  touching (the tumbling torus turned whole, and thin). A sheet is refused as folding where it turns
  over, not where it is merely thin.
- **A ring's meridian the instant touches whole is read through** (`swept::rings`, #880 T1d M2): on
  an arc of the meridian `n · v = A cos ψ + B sin ψ`, and where `A` and `B` both vanish — the ring's
  top and bottom carried along a path in the plane square to them, their velocity along the path —
  the arc's root was refused (no root there, so the contact's count changed round the axis:
  `Curved`). Beside such a meridian `A` and `B` are read in closed form, each `2 sin((θ − θ*)/2)`
  times a vector that is not small, so the two curves pass through it smoothly; and a piece ending
  on it is read a hair inside, on its own side, where the end's root stands apart from it. brep-bench's ring carried along a spline is admitted,
  its contact one shape over the roll, and its tubes fit. Beside the whole meridian each curve has a
  narrow fold pair, one fold on the meridian itself, where its branch's label turns over: a join
  inside a bridge is the bridge's (a fold piece on its own label), so the bridge holds the pair whole;
  and a trace of a face's crossing of the tool walked from both its ends is one chord. A trace
  leaving a face beside its corner ends at a crossing of the rim nearer than the corner; a crossing
  both faces beside its seam trace straight back into one corner is a cap about the vertex and
  dropped; a seam's place is matched within the snap its two faces' readings were merged at; and a
  meeting's chord takes the
  meeting's own point halfway between two of its points wherever its cubic strays from it, settled
  on the tool itself within `G`'s carried reach of the rim. Its sheets now close and are arranged;
  it is refused further on, the circle's band swept twice over beside its whole meridians, two faces
  coinciding along an edge by the start pose.
- The general road gives two edges' fans sharing a vertex the second branch of their meeting
  beside its path, traced from where an edge of either crosses the other (`general::beside_rails`):
  given the path alone, the arrangement searched the pair for nothing more, and the cube tumbling
  five degrees was left a hole between its top front edge's fan and its top side edge's. It builds.
  Where the march in space is refused — two fans meeting at 0.02° where the branch reaches the pinch
  a third's rail starts at, the cube at 75° — the branch is marched in the two sheets' own
  parameters (`general::marched`: the 3 × 4 Jacobian's null vector, minimum-norm Newton), landed on
  the patch's edge, and drawn as a cubic, or as a polyline where it turns within a few points. At
  75° the cube is still refused, a second branch between two other fans left in pieces.
- A ring's tubes sewn across the cuts of their roll (`sew::sewn_open`) merge a vertex only with
  vertices of other stretches on its own row, and cut a row's rim only at that row's vertices:
  beside a swallowtail's point, where a stretch a two-hundredth of a radian wide is cut, the two
  rows stand within the tolerance of one another, and the tumbling torus turned whole had a face's
  rim sewn to its own other row, the face left a loop walking one edge both ways. It is refused
  further on, an edge of one sheet lying within a few tolerances of another over a long stretch.
- **A rod threaded at a lead that grows is built** (`swept::contacts::pose_meeting`, #880 T1d): a
  branch of a sheet's meeting with the tool at an end pose has each end put at its own nearest corner
  that `h`'s rounding reaches, and only one within two cells of it — a strip's corner at a vertex,
  `h` whole there, extrapolated to a root half the square away and took the branch's other end, so
  both ends were one point and the branch, fitted to nothing, was dropped (the bottom edge's strip of
  the bar, where it leaves the bar posed at the start). brep-bench's
  `swept/square-thread-at-a-growing-lead` builds by the general road, to the volume and area OCCT
  and cadrs agree on at 7.5e-11; a cube tumbling two degrees builds.
- **An outline stops halving where halving no longer helps** (`query::Outline::of`): past eight
  halvings a chord is halved again only while a halving at least halves what it misses its run by —
  a run read off a sheet all but folded flat beside a swallowtail's point, its inversion settling
  nowhere, was halved twenty times over, a million points (#880 T1d, the tumbling torus turned
  whole). Each point of a run is inverted beside the middle of the chord it cuts, so it stays on its
  own leaf of a surface that folds, and the Boolean keeps the points it inverted onto a face within
  one arrangement. A face walked into one cycle is that cycle's piece whatever its area reads (no
  face is a hole alone): a tube's corner beside a swallowtail's point read its one cycle's area off
  by its sign, `a bspline has a hole in no piece`. The tumbling torus turned to 2.0 rad now reaches
  its trim's check in 25 s, where it ran past half an hour.
- **`closed` asks the general road where K2 cannot read the tool** (`swept::closed`,
  `general_built`, #880 T1d): a polyhedral tool under a motion no constant twist takes and keeping
  no plane, refused by K2 as `Curved` (no convex solid of revolution), has its candidates made by
  `swept::general` and trimmed by membership and judged; a tool the general road cannot read either
  keeps K2's refusal.
- **A face's spurs that keep its walk from closing bound nothing** (`boolean`'s pieces of a face):
  where the walk into pieces does not close, it is read again with each edge walked both ways
  between the same two nodes, to a node nothing else reaches, dropped (and the edge it hung from
  reread, until none is left) — a strip's two sides leaving its point of birth tangent within the
  tolerance, the start of one merged onto the other a little way along it (#880 T1d, the tumbling
  cube's fan at a pinch point of its edge's carried line), where it refused (`a family's pieces do
  not close`). A walk that closes keeps its spurs: a slit, a line two faces touch along. `Brep::check` narrates, under `SOLVENT_BREP_DEBUG`, the faces using an edge
  it finds open and the edges passing near it.
- **A bearer of the general road standing on one cylinder is that cylinder** (`swept::general`,
  #880 T1d): its lines all parallel and their feet on one circle, within a few times what the sheet is
  fitted to, its faces put on `Surface::Cylinder` with their edges inverted onto it. A bar's two
  edges at one radius under a screw whose lead grows are one surface to the trim. The thread is
  still refused, now where a bottom edge's strip is not cut beside its vertex.
- **A box along a spline frame is swept closed** (`swept::region`, #880 T1d): a side's contact a
  hair from its end is its corner's; a corner moving along one of its sides reads that side by its
  rate along it, its normals the sides' own; and every edge is held where the turn changes sense
  within the roll (`turning_back`), as at an end pose. `path.sv`'s box, once `Folded`, builds.
- **A ring's roll is cut where its contact changes shape** (`swept::rings::changes`,
  `fitted_over`, `entered_at`): each stretch fitted on its own, the tubes sewn across the cuts
  (`sew::sewn_open`, `sew::parts`) and trimmed by membership. A newborn pair's bridge is the sheet
  itself, and its double curve — where its outer leaves cross — is traced over the whole roll
  (`rings::double_curve`) and cut into each stretch, its tail dropped (`rings::cut_along`). Where the
  double curve ends on the tube's meeting with the tool at an end pose such a build is still refused:
  never returned. The roll is cut again at each swallowtail point, where the double curve's two
  halves meet; the tubes are sewn only along the rows at the cuts (`sewn_open`'s `across`), the
  nearest two edges paired first where an instant's contact doubles back on itself; and a fit's fold
  check reads the loop's last join as the first piece's. A double curve's seed is read with its
  first preimage wrapped round the loop (before the first face it is on the last, not the bridge),
  sought within two of the bridge's half-widths past each end; and a pair born and later vanishing
  has its double curve closed through its second swallowtail point, the roll cut at both. Every
  stretch is cut where its tube crosses the tool at either end pose (`entered_at`'s `rimmed`: a
  stretch whose rim is no end of the roll read plainly), where a double curve can end partway along.
- **`swept::contacts`'s meeting of a sheet with the tool at an end of the roll reads any sheet**
  (`Rolled`): a constant twist's blend as before, or a moving wall.
- **A contact's fit given up on keeps to its nodes** (`swept::contacts`): a branch whose fit stops at
  its most nodes with spans still wide is kept only where its poles stand within its nodes' box grown
  by its size; past it, it swung hundreds of kilometres out between nodes crowding at one spot.

- **A swallowtail narrower than a stretch is cut at its double point** (`swept::contacts`, #880
  T1e): where a contact's image in the motion's invariants turns back twice, its outer leaves cross
  over one path, and a stretch holding both folds held both leaves of the crossing, a sheet crossing
  itself the trim never parts. Each double point is found exactly, by Newton's method on its four
  equations, and the piece is cut at both its points: the outer leaves meet as stretches, the tail
  between is buried. A ring pushed in at 56°, just past its fold, refused with a hole in no piece,
  builds cut and alone within ten tolerances; at 60° it stood 1.6e-4 off and holds to 2e-6. Every
  whole lean from 55° to 85° builds. Under a screw only crossings within one turn are double points;
  two whose spans nest are not cut.
- **A tool of revolution has its seams turned off its contact's folds** (`swept::contacts`): turned
  about its own axis, the same solid, where a seam stands within a tenth of a radian of a fold of its
  contact, so no seam runs through the cusp's meetings on the tool posed at an end of the roll. The
  twist drill's flute wheel too steep for its helix builds alone, with no blank, and cut from the
  stock by its whole sweep, no longer within the stock's reach.
- **A branch of a sheet's meeting with a posed face ends where the face does** (`swept::contacts`):
  a branch meeting a face the section does not lie on is clipped to that face, its ends put on a
  corner of the sheet within the root of the tolerance; read whole it ran on past the face's rim.
- **A crossing of a swept sheet, a fitted net or a family's wall is placed on it** (`boolean`): an
  edge crossing such a surface at a shallow angle had its root off the surface by what the angle
  makes of the tolerance, read outside the face and dropped. Newton's method on the curve less the
  surface settles it onto the crossing. The ring pushed in at 80° builds; a branch crossing the
  torus's seam had left a hole in no piece.
- **Two splines of one meeting are crossed** (`boolean`, `query::enclosed_crossings`): where two
  curves given or found for one pair of surfaces have no closed form between them, their crossings
  are sought by their enclosures, each held back from an end lying on the other, and kept only where
  they part (a thousand tolerances along either way, more than eight apart). A meeting
  `enclosed_crossings` settles outside the stretches asked about no longer refuses the pair as
  shallow.
- **A frame carried along a curve** (`trajectory::Along`, K2): the rotation-minimising frame along a
  B-spline from its start (double reflection on a 4096-step grid; along a curve in a plane the
  turn about its normal by the tangent's angle, exactly but for rounding), with its pose, rate and
  stretches enclosed by the curve's hodographs, so a sweep's speed bound reads it — a rational
  curve's stretch fails closed. A caller sweeping along a curve writes no `Path` of its own.
- **`Along` is generic over its curve** (`trajectory::Guide`: a domain, a jet, derivative
  bounds), from a home anywhere on it (`Along::from`), the rotation-minimising frame or the curve's
  own (Frenet) one; geomsolver's frames along a path are this type over its own paths. The
  sampled enclosure a stretch is read from is `trajectory::Extremes`; `BSpline::hodograph` is the
  curve's derivative as a B-spline.
- **Bounds on a polynomial B-spline's first two derivatives** (`nurbs::derivative_bounds`,
  `BSpline::derivative_bounds`): its hodographs' longest poles, what `Along` encloses by.
- **A prism under a motion that keeps a plane is cut from a blank** (`swept::closed::cut_from`):
  the planar road `closed` takes before K2's (#880 Q2, `swept::planar_solid`) is asked with a
  blank too, its swept solid cut from it by the Boolean. brep-bench's
  `swept/key-carried-along-a-spline`, refused at the key's corner (`Curved`), is cut in about a
  second, to the volume and area OCCT and cadrs agree on within 3e-12.
- **The swept region's keeping test halves to a length, not a roll** (`swept::region`): a stretch
  of the roll is read at both ends alone once a point moves no farther over it than over
  `KEEP_STEP` of a roll turning the tool at its reach; a roll that is no angle — a curve's
  parameter, the tool running 30 along it a unit — let a corner's sliver covered for 5e-4 of the
  roll stand as boundary, and the region did not close.

## [0.15.0] - 2026-11-17

- **Any tool of revolution's path of pieces is cut from a blank piece by piece** (`swept::pieces`,
  the road `swept::closed::cut_from` takes after `raster`): each move's sweep in closed form where
  it has one — slid along the tool's axis, slid square to it, turned about a line along it, a
  ball-end mill at a slant — and the closed class's of that piece alone where not; each move after
  the first shut where it starts by its section, the move before holding the tool there, so no two
  moves' sweeps lie on one surface at their corner. brep-bench's `cnc/flat-end-mill-profile`,
  refused after two minutes, is cut in under two seconds, to its closed form within 3e-15.
- **`swept::raster` is the pieces' road's sweep of a ball-end mill's run at a slant**: the
  separate road `cut_from` took first is gone, and every path of pieces is cut by `swept::pieces`.
- **A smooth run of moves is one sweep** (`swept::pieces`, #931): moves square to the tool's axis
  running on smoothly are a chain, their sides sewn along their sections (a closed one a ring); a
  plunge into a chain or a whole turn, or a lift out of one, the column over the tool's top alone;
  a drill's pecks one slide. brep-bench's `cnc/bull-nose-profile` and `cnc/pocket-with-an-island`
  (timed out and refused before) build in about two seconds each, to their closed forms within
  2e-15; `cnc/flat-end-mill-profile` in 0.2 s. `patches::Revolved::read` takes a cone's apex as a
  point of its meridian (a drill).
- **`build::prism` takes an arc facing against its profile's normal** (`Seg::facing`): it wrote
  such an arc's cylinder's parameters along the normal and turned the face the wrong way, so a
  bull-nose's section, its corner mirrored across the axis, stood its cylinder 80 off an edge it
  bounds.
- **Sharp corners of a path of slides** (`swept::pieces`, #931): a chain ending where an earlier sweep holds the whole
  tool (a closed path come back to its start) is shut there by its section; and a ball's quarter in
  a half is built with its poles off the section and the equator (`raster::lune`), not on the
  axis, where the next move's side touches it along a great circle through the pole ("a sphere has
  a hole in no piece"). A bull-nose run round a triangle and back, and a ball-end mill round a slot
  narrower than itself and back, are cut to their closed forms; of 25 random polylines cut by a
  ball-end mill, 1 is refused (13 before).
- **A run of slides turning at sharp corners is one sweep** (`swept::pieces::mitred`, #931): each
  slide's halves carried and cut, on the side a corner turns toward, at the plane bisecting it
  (a mitre: a line on a plane, an ellipse on a cylinder), and the tool's wedge turned through the
  corner on the side it turns from, sewn — taken while each slide outlasts its mitres and the run
  turns through a right angle at most. A curve written as a fine polyline is one sweep a quarter
  turn: a bull-nose along 135 sides of a 180-gon in 1.4 s (15 s a side at a time), to the same
  volume. A half of the tool at a run's end is that wedge turned a half turn.
- **A line square to a torus's axis meets it in closed form** (`query`): as the chords of the
  circles at its height, and at the top or bottom of the tube, where they are one circle, only
  touches — where the quartic is `(ρ² − R²)²` and a line tangent to that circle its quadruple root,
  which no isolation proves (a slide's bottom edge ending on the torus a sweep before it turned
  at). A line all but level is the general reading's, as against a turned meridian.
- **Booleans at tangencies** (`complex`, `boolean`): two exact faces leaving an edge are tied only
  within `16 tol / ρ` of one another (a fit's `TANGENT` else), and a tie is read a hundredth of their
  least radius in, not a thousandth of the whole complex — a cylinder and a ball of its radius
  leaving a short edge 2e-6 apart were read swapped 0.14 in, and two cells joined; no vertex is taken
  onto a meeting found in closed form from farther than the tolerance, nor a root that lies flat
  along a face moved off such a meeting; and an edge merged with another records how far apart they
  stood (`Edge::tol`), as an operand's edge keeps its own through a Boolean.
- **A ball-end mill's path of slides is cut from a blank run by run** (`swept::raster`, the road
  `swept::closed::cut_from` takes for it before the arrangement): the mill read off its B-rep
  (`raster::Mill::read`), its moves in runs — each a polyline of the ball's centre in one plane
  holding the axis, every step forward along one way across it — each run's sweep built from its
  surfaces (half cylinders under the path, the ball's lune at each valley, the two cylinders'
  ellipse at each hill, the shank's walls and halves, cut off by a plane past the blank), the runs
  swept across the cores and cut in order, and the cut judged. brep-bench's
  `cnc/ball-end-surface-raster` (41 passes, 944 moves), refused after nine minutes by the
  arrangement's membership budget, is cut in about 7 seconds and agrees with cadrs's solid to
  1e-10. Any other tool or path takes the arrangement as before, as does a path whose runs the
  road could not sweep or cut.
- **Membership along a path of pieces skips the pieces far from the point** (`swept::member`): a
  slide's sweep lies within the box of the tool's box at its two ends, so a point outside it is read
  against no more of that piece. The judge reads a 944-move raster in 0.6 s rather than 6.5 s, and
  `build::SEAM` is public.
- **An outward shell ends where its opening is** (`offset::shelled`, `Side::Out`): each piece that
  reaches an opening is ended at its plane, and no other, where the whole wall was cut off at the
  plane. brep-bench's `shell/l-block-open-at-its-step-outward-sharp`, an L open at its step, kept
  none of its tall leg's walls past the step's plane and was wrong (904 for 1868); it is now its
  closed form, sharp and rounded. A wall meeting its opening aslant is cut off at the plane where
  it runs past it, rounded, and refused where nothing fills what it falls short of — sharp, always
  — where it was built short of the plane before.
- **A sheet's face is read by columns only at its fold** (`props`, #880 T1b): 0.14.0 read a carried
  section's sheet by columns wherever its area factor fell below `geom::NEAR_FOLD` across a face's
  box, which caught sheets whose rates merely lean together without folding. brep-bench's
  `swept/spline-bar-screwed-through-rod`, read so at every reading its trim made, took 606 s where
  0.13.0 took 73 and timed out on the board. A face is now read by columns where its sheet's area
  factor falls below a millionth at a point of a use, those its box is read from: the bar builds in
  58 s again, to the same volume, and every fold case reads as it did.

- **A fold reaches the contact's road from a drawing** (`swept::dispatch`, #880 T1c): under a constant
  twist the closed class's admission takes a tool whose sheet folds — the class's own `Folded`, and
  the walk's fold rows E3 and S3 — for the road, as it takes T1, T2, S1 and E1, keeping the first
  refusal where the road refuses too. A ring pushed into a block past its fold builds from a
  drawing, and so do a ball screwed round a helix tighter than itself and a rod turned along itself,
  whose fold's two leaves lie on one surface of revolution and are kept once.
- **The contact's road trims a sweep within the blank's reach where the whole does not close**
  (`swept::closed`, `swept::trim`, #880 T1c): cut from a blank, the sweep is wanted only inside a
  box holding the blank. Where the whole sweep's trim does not close, it is trimmed there: the
  candidates' pieces outside the box are dropped and paired only near it, and the box's faces are
  kept where the sweep holds them. The judge reads membership inside the box. `trim::Trim` gains
  `reach` (**breaking** for a struct literal). The twist drill's flute wheel too steep for its helix
  builds so: its flank's fold meets the wheel posed at the roll's ends far outside the stock. So
  does a pin domed over its axis's pole, turned about an axis its own meets, to its closed form.
  The whole sweep is still asked first, so every sweep the road built before builds as it did.
- **Two sections with one meridian image under a turn sweep one surface** (`swept::contacts`): a
  section's image about the axis was matched to a surface already made against that meridian's
  256-chord polyline, whose sag (~2e-5 on a unit arc) stood above the tolerance, so the second of
  two identical images — a rod's two end rims — was fitted a surface of its own, which `ssi::same`
  did not read as the first, and the trim kept both copies of where they overlap, leaving an edge
  three faces used. The match is measured on the meridian itself.

## [0.14.0] - 2026-11-14

- **A sheet that folds under a slide, a turn or a screw goes the contact's road** (`swept::closed`,
  #880 T1): what the closed class refuses as `Folded` under a constant twist is asked of the road,
  as `Curved` is, whose trim keeps of each folded sheet what bounds the sweep. brep-bench's
  `swept/ring-pushed-in-past-its-fold` and `swept/ball-screwed-round-a-tight-helix` build, each at
  the kernel's tolerance within 5e-10 of a volume made apart from the build; a ring slid past its
  fold and a ball screwed tighter than its radius, refused by name before, build too.
- **A stretch of contact is cut clear of its folds** (`swept::contacts`, #880 T1b): not within half
  its reach of where its image in the motion's invariants turns back, or where the contact runs
  within a tenth of a radian of the flow. A cut drawn onto a cusp ended the stretch on the fold's
  path, where its pieces did not close: a ring leaning just past its fold (60°) is built now, at
  every tolerance. Still refused: a swallowtail narrower than the contact's points (56°).
- **A swept sheet's face across its fold is measured by columns** (`props`, #880 T1b): where a
  carried section's sheet folds within a face's box, its area and flux are read as `∬ g du dv`
  column by column, not by Green's theorem, whose `G` carried the inverted uses' error beside the fold (the
  ball screwed tighter than its radius, 3.3e-9 off; now 2.4e-10). Every other face reads as before.
- **A half's way at a node where its face's rates nearly run together** (`boolean`, #880 T1b) is
  first read a fiftieth along it rather than a ten-thousandth: beside a fold's path a point stands
  in the parameters at the square root of its distance in space, and the way read off by radians.
  `Surface::area_factor` and `geom::NEAR_FOLD` say where a sheet's rates run together, for this
  and for `props`.
- **A ball rolls on a B-spline sheet** (`fillet::roll`): brep-bench's fillet/bezier-dome-one-edge
  builds, its volume within 1.2e-8 of one integrated from the patch alone. A sheet's offset is read
  by its signed distance, on the sheet carried on past its domain by its own polynomials:
  `Surface::Offset` (a sheet's frame and net, and the distance) is a new kind (**breaking** for code
  matching `Surface` exhaustively), made by `Surface::parallel` (`has_parallel`), which answers an
  `Offset` as `Surface::offset` does, with `Net::d2_continued` and `Surface::continued_inverse`.
  `ssi::same` takes two nets that agree over the domain they share for one surface (a net and itself
  carried on by `Net::extended`), so two solids sharing a sheet now join where the Boolean refused
  ("coincide or touch to higher order"); and an edge lying along a face is split where it crosses the
  face's edges though neither is a line or a conic (`query::enclosed_crossings`, where it was left
  whole), so a Boolean's root where an edge touches a round flatly is the round's contact crossing
  it. `roll`'s refusal for a kind with no offset read names the kinds it rounds.

## [0.13.0] - 2026-11-13

- **A drawing's sweep reaches the contact's road** (`swept::dispatch`, #880 Q1b): under a slide, a
  turn or a screw a tool the closed class reads no candidate for is admitted to it where the class
  asked first refused the sweep by a row the road answers (T1, T2, S1, E1), and its build takes the
  road; `dispatch::Closed` gains `first`, that refusal, said where the road refuses too (**breaking**
  for code building a `Closed` literally). A fold of a section's meridian image is read only from
  steps past the tolerance (`swept::contacts`), where a contact meeting the turn's velocity at its end
  was cut twice a hair from it.

## [0.12.0] - 2026-11-13

- **Free-form faces on the contact's road** (`swept::contacts`, #880 Q1b S6): a piece of contact
  ending on its face's boundary now ends at the root of `n·v` along that edge, so the pieces either
  side of an edge the faces are tangent across meet (the coil spring's tube and its ball ends,
  4.3e-5 apart before); and `piece_curve` takes the tool's `Located` (**breaking**) and unwraps a
  piece across a face's own seam — a parameter the surface gives no period whose box's two sides are
  one curve, an extrusion of a closed spline. brep-bench's `swept/coil-spring-pushed-aslant-through-plate`
  builds, and `swept/spheroid-wheel-screwed-through-rod`, each to a volume made apart from the build,
  and the screwed ball with a flat the closed class refuses builds through the road to its volume
  worked apart.
- **Membership's mesh is held to its sag as measured over every triangle** (`swept::member::Solid`):
  the mesher measures a triangle's sag at its middle and its inner sides' middles, and a point on a
  drafted cone stood 1.1e-3 off a mesh measured 9.5e-4, which `Swept::beyond` then proved outside the
  sweep; the sag is now the greater of the mesher's and each triangle's sides' and middle's distance
  from its face. brep-bench's
  `swept/drafted-slot-screwed-through-rod` builds, to its volume made apart from the build.
- **A contact piece is cut where its burial changes** (`swept::contacts`): under a screw or a slide a
  face's piece is cut, as a corner, where the path of its points passes from dipping inside the tool
  to rising off it, which is where the sheet's meeting with the posed tool leaves its rim; two
  stretches with a buried one left out between them are no longer given a rail as neighbours; a
  smoothly closed B-spline's nearest point found at its seam is refined from the seam's other end
  too and the nearer kept (`nurbs::BSpline`); and a meeting's walked parameters at a vertex the
  face's boundary holds take that node's (`boolean`), where at a sheet's nearly singular corner they
  stood 0.017 off. brep-bench's `swept/spline-bar-screwed-through-rod` builds, to its volume made
  apart from the build: all of Q1b's fourteen cases now do.
- **A foot on a blend's edge is polished in `u` after the coupled step** (`geom::Blend`): where 0.10.0
  stepped `u` alone at every step `v` was held at the patch's edge, Gauss–Newton now takes the
  coupled step throughout and, its foot settled with `v` at the edge, polishes `u` alone there:
  stepped alone throughout, feet the coupled step leaves for the inside were held, and
  brep-bench's box screwed inside a rod came out 0.015 off.
- **No two faces draw one diagonal, and a triangle with no plane is refined** (`mesh`): once every
  face is meshed, a side more than two triangles meet at is split at its middle on each face past
  the one keeping it, so a short traced edge two faces cut off with the same diagonal no longer
  leaves a side used three times (an STL refused as `EdgeUseCount`); a mesh with no such side is
  left as it was. A degenerate triangle (a sphere's first strip across its seam, two corners one
  point) stands off by its distance from its sides, where its sag read 0 and it was dropped, the
  face with it.

## [0.11.0] - 2026-11-12

- **A facet the mesh would count as turned is refined past the turning budget** (`mesh`): a
  facet facing against its surface at its middle, thicker than a tenth of the bar — what
  `Mesh::turned` counts and an exporter refuses — is refined whatever the budget that bounds the
  refinement for a turn short of that, as a sag past the bar is. A long face with a tight bend
  (a helical gear's tooth space, its root where the rack's tip corners pass) spent the budget
  on its bends first, and left a facet inside it turned over.
- **A circle touching an algebraic surface reads alike at every attitude** (`query`): beside a
  touch, the run a circle or an ellipse keeps within the tolerance of a plane, quadric or torus is
  proved by the Taylor model of the polynomial the surface's form is along it, as against a
  surface turned from a conic, besides the form over the curve's box. The box is the world's, and
  read into the surface's frame it proved the run only a hair wide: a circle in the plane tangent
  to a torus's tube, at one attitude in a dozen, read past any search's boxes and was refused.
- **An ellipse cuts in closed form under a planar motion, and a helical rack with rounded tips
  stays in the closed form** (#904 A6): `swept::planar_cut::Cutting::Ellipse` (**new**,
  **breaking** for exhaustive matches) cuts as a circle cuts, by Newton from its support point
  toward the instant centre. `swept::extruded::Screwed::read` sections an arc of the profile as
  the ellipse it is square to the axis, so a hob's tip round is carried up the helix with the
  flanks, where it sent the rack's space to the traced, fitted sheet (1.7e-2 mm and 4° off its
  contacts): the space is the rounded tooth's arithmetic to 6e-4 mm³.
- **A traced sheet is laid in its cut's own scale** (#904 A3): a cutter of revolutions' cut has a
  unit, the length its walk runs over at the band's middle station against `trace::REFERENCE_WALK`
  (**new**), so a pair with every length scaled is the same construction. `trace::Tracer` gains
  `unit` (**breaking** for code building a `Tracer` literally) and `sheet::settle` takes it
  (**breaking**: a new argument); `cutter::Loop::scaled` and `Loop::walked` (**new**). Every piece
  of a section loop is asked at the same 32 places, and the missed run measured by its faces'
  length, where a tip narrower than the reach's step was missed.
- **A revolved cutter's band is read where its contacts first reach the blank, and a margin column
  leaping beside the blank costs the sheet that column** (#904 A4): the band no longer moves with
  the half-plane a world axis picks, so a gear builds alike in any frame (`cutter::Cutter::turned`,
  **new**); outside the columns holding the blank, a column leaping a turn round is dropped with
  those beyond it, where every column's rows were trimmed back before it (`trace::charted` takes
  the columns `reached` and returns `Charted`, **breaking**).
- **A fold's gap outside the blank is crossed, not turned at, and a cell thinner than its first
  mesh's sag is sampled on a finer one** (#904 A1/A2): a station holding contacts in the blank on
  both sides of its fold's gap walks across it, where it turned onto the other root and ran a turn
  round the pinion; `query::interior` reads a cell its first mesh vouches no point of again on one
  ten times finer, so a tip relief a hundredth of a millimetre thick is sampled. The configured
  hypoid pinion at the mill its balance finds builds. A fold the admission refuses (E3) names the
  tool face whose generated surface folds.
- **A face's sampled loops are simple polygons** (`mesh`, #904 A9): two chords between the same two
  corners, an arc sampled as the very chord a line is, are split as crossing, so a face whose loop
  is a circle's segment triangulates, where its inside flooded past the loop.

## [0.10.0] - 2026-11-12

- **The contact's road takes a turn and a screw past the axis** (`swept::contacts`, `swept::trim`,
  `boolean`, #880 Q1b S5): brep-bench's seven S5 cases build through the front door, each to a
  volume computed apart from the build and to a STEP file that reads back as the solid — the rod,
  cone and ball spun or swung about a line through them, the coin turned about a line through its
  rim, the pin swung through a ring sector, and the drum's end and the cone's point screwed through a
  rod. Under a turn each sheet lies on the surface of revolution of its section's meridian (a plane,
  cylinder, cone, ball or torus where the meridian is a line or a circle, else a fitted
  `Surface::Revolution`), its rails circles about the axis, so sheets meet in circles; a section is
  cut where its meridian folds back and where it crosses the axis, a pole of the sheets either side;
  a part whose path dips into the tool on both sides is buried and left out; a contact along a
  face's own edge is the edge's fan's, and one along its seam its own; a piece beside a cone's apex
  runs on to it. `swept::contacts::carried` takes the surface a sheet lies on and the tolerance, and
  `Carried` gains `blend` (**breaking** for code calling it or building a `Carried` literally). A
  sheet's meeting with a posed face is read only where the face is, and not along the rim lifted
  whole turns on where it touches the face again; a trimmed piece inside the tool at an end of the
  roll is read so exactly, and one of that end's own faces by how it leads the motion where
  membership cannot settle. The arrangement takes an edge's crossing with a given meeting where the
  edge crosses the given curves (two sheets crossing at a degree) and leaves a sliver no outer
  cycle holds, a millionth of its face, out. A STEP pcurve leaving a surface's pole is written by
  its chord there, where its rate was NaN. The screwed bull-nose builds through the road too.
- **A point on a blend's edge is inverted onto it exactly** (`geom::Blend`): Gauss–Newton held `v` at
  the patch's edge but kept the coupled step in `u`, and a point of a sheet's end rim where its two
  rates nearly agree settled 3.8e-8 along the rim, which broke a loop in its parameters at the
  kernel's tolerance (the torus screwed through a rod, refused there since the turn's sheets came
  in); `u` is now stepped alone while `v` is held.
- **A round between two planes is a cylinder** (`fillet::roll`, `fillet::flat_along`): a run
  between two planes that ends with no tangent run-on is the prism on the round's section (the
  corner, its legs to the contacts and the ball's arc) carried past each end and cut off there,
  with no Boolean where an end is one plane square to the run, where it was a fitted 65 × 129
  bicubic canal cut by a Boolean. brep-bench's `fillet/box-one-edge` goes from about 120 ms and
  835 KB of STEP to a few milliseconds and 15 KB, `fillet/notched-cube-inside-corner` from 1.8 s
  to about 0.1 s, each to its closed forms. `topo::EdgeCurve::kind` (**new**).

## [0.9.0] - 2026-11-12

- **A sheet's meeting with the tool beside the rim it touches is read off the rim's exact rate**
  (`swept::contacts`): the rate across the rim was read by five-point differences of the distance
  a thousandth of the roll apart, and on a tool whose carry moves far in that step took the series'
  truncation (2.7e-5 for 1e-8 on the leaning torus), so the meeting beside the rim stood off the
  tool; and a branch passes smoothly from the rim's reading to the distance's own. The three S4
  cases now build at the kernel's own tolerance, the torus among them.
- **A tool the closed sweep refuses under a constant twist goes the contact's road**
  (`swept::closed::closed`, `cut_from`): what it refused as `Curved` is built from its contact's
  sheets, the end poses and their given meetings, trimmed by membership and judged; where that
  road refuses too, the `Curved` refusal stands. brep-bench's `swept/v-wheel-screwed-through-rod`
  and `swept/drum-leaning-to-a-screw` build through it, and the torus through its rod, each to a
  volume computed apart from the build and to a STEP file that reads back as the solid.
- **A sharp edge's fan is swept** (`swept::contacts::fan_runs`, `candidates`): each stretch of a
  sharp edge where its two faces' `n · v` differ in sign is carried as a sheet of its own, where
  the candidates refused the tool. `swept::contacts::Carried` gains `rails`, the paths of a sheet's
  ends (**breaking** for code building a `Carried` literally).
- **Membership reads exactly any tool that is where all its faces' surfaces have it inside**
  (`swept::member`): faces planes, cylinders, cones, balls or tori, the greatest of their signed
  distances, taken where every point of the tool's mesh stands on each surface's inner side and
  held to the tool's point location; it was one ball or one torus.
- **A torus screwed along a rod is swept, trimmed and cut** (`swept::contacts`, `swept::trim`,
  `swept::member`): brep-bench's `swept/torus-screwed-through-rod` to the groove's volume computed
  apart from the build, within 3e-5 at a tolerance of 1e-5. A tool bounded by one ball or one
  torus is read for membership by its exact signed distance; a trimmed piece proved inside or
  outside the sweep is dropped before its sides are read; and a fitted curve merges nodes within
  the tolerance, where a cubic through two nodes a hair apart swung 160 off. It builds to 1e-6 as
  well: a given meeting is held to the tolerance wherever the arrangement reads a reach, a touch
  run reaching an edge's own end is read at that end, and an edge whose search against a given
  partner is refused is read off the given curves.
- **A sweep's sheets are given their meetings with the tool at the roll's ends**
  (`swept::contacts::candidates`): what of a sheet passes back into the tool where it touches it
  along a rim, the zero set of the distance over its double root, read in the sheet's parameters,
  in place of a march that stopped short of the rim; and a given meeting is held to the tolerance
  where two meetings are crossed (`boolean`'s `triple_points`). Every pair of the leaning torus's
  candidates is now given, none searched.
- **A sweep's contact is cut at its double points** (`swept::contacts::face_contact`): a double
  point standing on a node of the grid (the leaning torus's, on its seams' crossing) was walked
  through twice as one closed piece with two corners, and every sheet carried from it was creased.
  A piece turning sharply is now cut there, its ends `Singular`, and the shared paths of the
  stretches ending there are placed on their exact end. The leaning torus's trim runs in 6 s.
- **A sweep's contact sheets are fitted at a cubic's rate and given their meetings with one another**
  (`swept::contacts`): a piece of contact is interpolated through points of the contact, refined
  where a span strays from it, where it was read along its polyline and doubled to four thousand
  spans; and every two sheets of one carry are given the paths they share, where their sections
  cross or touch in the carry's invariants, in place of a search. The leaning torus screwed through
  its rod: an inverse on a sheet 750 µs to 28 µs, every pair of its candidates arranged, the trim
  825 s to 26 s.
- **A meeting arriving at an edge two surfaces touch along ends on it** (`boolean`'s `landing`,
  `ssi::trace_landing`): near the junction the two part as the square of the distance, so a march
  stopped short; the stop was read as a touch of its own, its other branches were traced along the
  edge, and the arrangement refused ("a blend's pieces do not close"). The branch is now followed
  down to the edge at halved gaps and ends where it meets it: a screwed torus's carried contact
  arranges with the start pose it passes back through.
- **A recipe's `hull` node** (`recipe::Node::Hull`, **new**, **breaking** for exhaustive matches):
  the convex hull of its `points` (`build::hull`), each face called its `face`, so a solid read as
  the hull of finitely many points is built without a Boolean.

## [0.8.0] - 2026-11-11

- **The convex hull of points, as a solid** (`build::hull`): one plane face for each facet, its
  topology built whole with no block cut and no Boolean, its corners the points given. Quickhull
  on the exact orientation test finds the triangles, so points on one plane never decide by
  rounding; the triangles within the tolerance of one plane are one face, grown from the
  largest's plane and kept a disc, and a point midway along an edge is no corner. A tetrahedron,
  an octahedron or a pyramid is its corners' hull where it was a block cut by each face's plane
  (brep-bench's offset/tetrahedron-grown, swept/tetrahedron-screwed and the octahedra), and a
  convex solid slid along a line the hull of where it starts and where it stops. The filtered
  orientation and power predicates move into the kernel as `util::predicates`.
- **A circle or an ellipse against a surface turned from a conic, in closed form**
  (`query::conic_revolution`): the turned surface's algebraic form, read span by span from each
  arc's Bézier poles (`F(ρ, z) F(−ρ, z)`, or `F` alone for an arc symmetric about the axis), is a
  trigonometric polynomial along the curve, whose roots are isolated and whose runs within the
  tolerance are proved by its Taylor model. A ball's meridian meets the paraboloid that fits its
  bottom within the fourth power of the way from the pole it ends at, and the general reading,
  seeing a whole patch nearly coincide, gave up past its boxes: brep-bench's
  `tangent/ball-in-a-paraboloid-cup`, refused by 0.7.0 ("where a circle … meets a revolution was
  not proved"), builds, union, common and cut, to its closed forms.
- **A polyhedral tool's screwed sweep builds in a third of the time** (`swept::closed`; brep-bench's
  swept/tetrahedron-screwed, 2.9 s to 1.0 s on four cores, the same solid): a line against the
  sheet a straight edge is screwed into is read in closed form where it crosses cleanly
  (`query::line_screwed_line`: one unknown, the ruling's `v`, where the general reading isolated
  three), a touch or a meeting at an end still by the general reading; such a sheet's flux is
  integrated along its rulings by two Gauss nodes, exact there (`props`); a cell's interior
  points read a winding once for every ball clear of its mesh, not once a candidate
  (`query::interior`, the same points chosen); and a Boolean's edge-against-face and three-face
  readings run on every core, taken in order (`boolean`, the same vertices).
- **A root met flatly goes onto a crossing found beside its edge** (`boolean`'s `flat_roots`):
  where an edge of the other operand lying along a face the edge bounds crosses the edge, that
  crossing is one a root met flatly may be, as the edge's own cuts were. A torus's circle at a
  sweep's start pose meets the fitted sheet touching the torus along its rim within the tolerance
  of the touch, and since 0.7.0's restricted Bézier enclosures the search proves the fit's own
  crossing there, 2.7e-4 off the rim's: two vertices, and the sheet's face never closed. brep-bench's
  `swept/tumbling-torus`, built by 0.6.3 and refused by 0.7.0 ("a bspline's pieces do not close"),
  builds again: the same solid, in 6 s on the bench's runner where 0.6.3 took 15.
- **A face's contact under a slide, a turn or a screw, for any surface, carried over the roll**
  (`swept::contacts`, **new**, #880 Q1b): `face_contact` reads it as the zero set of `n·v` over
  the face's parameters in pieces (`Contact`, `Piece`, `End`), whole where the motion keeps the
  face in its own surface; `piece_curve` fits a piece, `carried` carries it exactly over the roll
  as one blend face (`Carried`), and `candidates` gives every face's sheets and the tool at both
  ends with their meetings given. A blend face carried by its own carry is inverted off the
  motion's invariants, exact to rounding. `query::Located::parameter_box` and `holds_parameters`
  (**new**) read a face's outline in its parameters.
- `util::space::Region`'s `Vertex` and `Edge` name which vertex or edge of the triangle,
  `Vertex(u8)` and `Edge(u8)` (**breaking**). `util::par::map_in_order` and `Meter::mark` /
  `restore` (**new**): parallel readings under a budget are refused at the same point every run.

## [0.7.0] - 2026-11-11

- **Two rounds tangent to one face union wherever their meeting ends at the touch**
  (`ssi::trace_beside`, `boolean`): two surfaces' meeting through a point where they touch and
  its branches cross ends there, and a march that steps across such a touch lying on a face's own
  edge now ends at the touch, where it ended a step past it, off that face ("beside a meeting
  known"). The curve then ran through that vertex twice, one stretch of it was never laid, and
  the union was refused ("a shell of the arrangement is kept on one side … and dropped on
  another") or built, as the steps fell: a box's corner rounded 5 and its top rim rounded 1
  refused, the same at its bottom rim built. A closed curve with no period has the vertex both
  its ends are at both of them wherever along it that vertex was read (`boolean`'s `spans`):
  read at its far end, the stretch from the last point on the curve round to it was dropped.
- `recipe::Named::said` (**new** field, **breaking** for code building a `Named` literally) and
  `Named::called()` (**new**): what a failure to build a
  node calls it, where the recipe's writer says (`"said"`), else its name between backticks — a
  node named by nothing its author wrote says what it is of. A body's `built_names` hold what
  `called()` gives, no longer bare names it puts backticks round.
- **A rail screwed many turns is inverted on its own turn** (`geom::Curve::inverse` of a
  `Curve::Iso`): Newton is seeded from the nearest of the rail's samples and of the points where
  its screw turns it to face the point, one a turn, by the one seeding `Blend`'s own inverse uses.
  From the samples alone, a rail whose pitch is small beside its radius had half its points read a
  turn off, so two edges along one helix were never merged: the square bar screwed four turns
  (brep-bench's swept/square-bar-screwed-through-rod) was refused with "a cylinder's pieces do not
  close", and now builds, its volume the closed form's to rounding, and cut from the rod gives
  the bench's settled volume and area.
- **Faster Booleans and evaluation on spline patches**: face pairs whose boxes overlap are
  proved apart where subdivided, outward-rounded surface enclosures separate them, avoiding
  expensive intersection seeding on disjoint sheets; unresolved pairs use the ordinary reader.
  The proof is `boolean::separated_nets` (**new**), made once for every two nets.
  Clamped cubic Bézier basis functions and their first two derivatives are evaluated directly.
  The full brep-bench Utah teapot run falls below one second on the development benchmark,
  preserving the mesh geometry and measurements to rounding (the existing pole-related
  measurement discrepancy is unchanged).
- **A finite screw whose roll does not carry its section past the blank builds**
  (`swept::helical::helical_sheet`): where an end of the section's columns that the roll cut
  short stands in the blank, or no column is left, the sheet is laid on the characteristic
  itself carried through the roll's own poses, `M(t)·c(s)`, where it was refused ("the roll does
  not carry the characteristic past the blank", or points of the sheet's edge in the blank).
  `constant_twist::Characteristic::at` reads a stretch whose two nodes are one point, a closed
  face's seam, as that point, where it read a ring between the face's last station and its first.
- **A hypoid gear's part builds in half the time** — four costs, each measured on geomsolver's
  hypoid drive and pair:
  - `swept::tool::Material::near` (**new**, default `|value| < r`): whether a point is within `r`
    of the material's boundary; `Tool::on` asks it, and `read::Boundary` reads it off the faces and
    edges within `r` alone, the first found deciding, where `value` read every face and edge nearer
    than the best found (a traced edge's foot by projections onto both surfaces). A gear's
    admission: 9.6 s → 3.8 s.
  - `query::Located::solid_place`: a point off the box its faces' boxes fill is out, and a ray
    reaches only out of that box, its directions tried by how soon they leave it; `settled` asks
    whether a stretch's end is on a net only where it stands by one of the net's spans
    (`near_net`), where it searched for the end's foot on every sheet a ray passed; `along` likewise
    at a curve's start, middle and end. A part's cut of its bore:
    1.8 s → 0.19 s.
  - `props`: a polynomial net's `G` tabled from the face's middle, each column filled only as far
    as asked, a span at a time by the net's rows read at that `v` (curves in `u`), where every
    column was integrated across the whole net in 2D; an inverse edge's Gauss nodes sought each
    from the last (`topo::Pcurve::at_and_derivative_from`, **new**).
- **Certified curve–surface readings several times faster on fitted sheets** (#814's general
  reading): a non-rational B-spline curve or net of degree below `enclose::BEZIER` is enclosed
  over a box by its spans' Bézier forms restricted to the box (`Net::restricted`,
  `BSpline::restricted`: blossoms in floats, each hull widened by its rounding), not de Boor in
  intervals — far tighter, so a search reads a fraction of the boxes, and each at a fraction of
  the cost; `isolate::solve_by` halves a box across the side it smears farthest along (its width
  times its Jacobian column), not the widest in the unknowns' own scales. geomsolver's hypoid
  pinion, as its document writes it, refused by every build since the certified readings (0.5.0) —
  its side's spline edges, hugging its cut's sheet of 240 × 66 poles, read past any search's boxes
  over the whole net — splits its sector in 1.7 s (3.2 before the certified readings), its volume
  as before them; a bull-nose screwed instant by instant builds in 10 s where it took 28. Where the
  whole net still reads past any search's boxes (a circle along a quintic tube's rim), the curve is
  read over the hull of the spans it can reach (`query::reached`).
- **Closed sweeps by new roads, asked before the arrangement**: a whole turn of any tool is the
  solid of revolution of its shadow in a half-plane through the axis (`swept::shadow::turned`,
  **new**, #880 Q1), built from exact curves with no surface met in space; brep-bench's
  `swept/v-wheel-turned-once-round-rod`, which the arrangement refused, builds in a tenth of a
  second. A prism under a motion that turns one plane in itself is swept slab by slab as the
  region its section sweeps in that plane (`swept::planar_solid::swept`, **new**, #880 Q2;
  `swept::subtraction::kept_normals`, `Prismatic::split`, `slabs`, `setting`, **new**). Candidates may
  be trimmed by certified membership instead of split on one arrangement (`swept::trim`, **new**:
  `trimmed`, `Trim`, `Report` and the candidate builders; `boolean::trimmed` and `boolean::Meet`,
  **new**, the arrangement's phases under a filter of the face pairs met; #880 E1).
- **A plane's cut of a screwed sheet is crossed with the ruling it holds** (#885): the cut has its
  domain as its stretch, and its crossing with a held ruling is read in closed form
  (`geom::SheetCut::held_along`, **new**), so an edge lying along that ruling is cut where the two meet.
- **The constant twist walks a prism's silhouettes and cap contacts through its vertices** (#721
  G1b), flat contact lines through convex cap vertices among them.

## [0.6.3] - 2026-11-09

- **Measures resolve an edge passing close to a surface's pole** (`props::settled`): where two
  quadrature readings disagree, refine their intervals locally instead of stopping after six
  doublings of the whole edge. brep-bench's `boolean/unequal-lens-aslant` now measures its two
  spherical caps to rounding, where its volume was 1.5% too large and its area 0.28% too large.
- **Edges rounded together, in one call** (`rounds::rounded(b, edges, r, tol)`, **new**): where the
  edges are straight, between planes, and each vertex they reach has all three of its edges among
  them (all convex or all concave), the solid is built anew by surgery on its boundary: each edge a
  cylinder, each face shrunk to the contact lines, each corner the triangle of the ball touching its
  three faces, nothing intersected or fitted. brep-bench's `fillet/box-all-edges` is built in a fifth
  of a millisecond, twelve cylinders, six planes and eight spheres, its volume and area its closed
  forms' to 5e-16. A set of edges no two of which share a vertex is rolled edge by edge
  (`fillet::roll`); anything else is refused by name.
- **Faster measures on analytic faces**: `props::area`, `volume` and `fluxes` integrate along one
  parameter of a plane, a cylinder, a cone, a sphere or a torus (and along an extrusion's rulings) in
  closed form, where a Gauss rule ran at every node of every edge: the same values to rounding, some
  five to twenty times faster.
- **Faster meshing, the same triangles**: `mesh` reads each point's place and normal once, however
  many triangles and passes ask for it, and looks for a point to weld to in a `util::space::Grid`
  of cells eight welds wide, one cell mostly, not 27: every mesh bit for bit as before, in about a
  third less time.

## [0.6.2] - 2026-11-09

- **A ring's sweep cut from a blank** (`swept::closed::ring_cut_from`, **new**): the blank split by
  the ring's candidates at once and kept where the sweep is not, as `cut_from` cuts any other
  tool's sweep. brep-bench's `swept/ring-pushed-in-at-a-lean` (a torus slid into a block at 35°)
  and `swept/torus-turned-across-block` (a torus turned about an axis skew to its own) are built,
  each within the Monte Carlo of its definition.

## [0.6.1] - 2026-11-09

- **A ring's tubes are refined only where they miss** (`swept::rings::fitted`): each interval along
  the roll and round each face is halved where the fitted net misses at its middle, with its
  neighbours kept within twice its length, where every one was halved at once. A quintic's miss
  falls some sixtyfold a halving, so halving them all overshot the tolerance as much wherever it
  was barely missed. The tumbling torus's tubes fall from 170 840 poles to about 14 000 (its STEP
  file from 16.5 MB to 1.6 MB), and its build from about 30 s to 15 s, its volume unchanged.

## [0.6.0] - 2026-11-09

- **A ring swept by a motion no constant twist takes is built closed** (`swept::rings`, **new**;
  `swept::closed::ring`, **new**, not yet a class the dispatch admits). A tool of revolution whose
  meridian is a loop clear of its axis (a torus, any ring of lines and arcs) has its contact read in
  closed form in each half-plane through its axis (`Ring::read`, `contacts`), its folds read from
  how the tool's distance bends over the roll, and each contact curve entered as a closed tube
  (`fitted`, `Fitted`, `Side`): its buried stretch dipped so it crosses the tool at the end poses,
  each face of a folding tube cut where it crosses the tool there and kept only outside it
  (`traces`, `trimmed`, `entered`, against `Ring::signed` and `Ring::holds`). The tumbling torus is
  built closed, its volume within the Monte Carlo of its definition. `boolean`'s given curves may
  end on one another.
- **The constant twist walks across a concave corner, through an apex and round a vertex**
  (`swept::constant_twist`). Where both faces' characteristic points meet a concave corner the walk
  crosses it and creases the sheet; where they part it ends a stretch and walks the others
  (`Characteristic::others`, `Characteristic::concave`, **new**), each stretch's sheet fitted on its
  own and the blank split by all of them at once (`swept::sheet::Fitted::parted`, **new**:
  **breaking** for code building a `Fitted` literally). A face of revolution meeting its own axis (a
  cone to a point, an ogive) is walked down one root to the apex and up the other
  (`Characteristic::apexes`, **new**); a prism's corner, rim or crease running to the end of its
  ruling goes on round the vertex there along the next fan (`Characteristic::vertices`, **new**).
  `Characteristic::sharp` and `Characteristic::concave()` name the creases.
- **Cutters are read from the tool's B-rep**: `swept::cutter::Cutter::of_boundary` and
  `section::Sectioned::of_boundary` (**new**) section a tool of revolutions about one line or about
  parallel lines (the spiral bevel's and the hypoid's) from its faces; `Cutter::read`, which read a
  recipe, is gone (**breaking**; `Sectioned::read` of a recipe stays).
  `swept::admission::Lone::read` reads a prism standing alone drafted (one way, or both from a
  parting plane), holed, of any loops, its cutter the prism of its widest section, and its caps are
  cut where it is undrafted or drafted with plane sides (`Lone::sectioned_across`, **new**).
- **A point's path under turns and slides, exactly** (`trochoid`, **new**): `Trochoid`, a sum of
  terms `(a + b t) e^{iωt}` in a plane, as `geom::Curve::Trochoid` and a recipe's `trochoid` profile
  edge (`recipe::node::Stroke::Trochoid`) — both **new** variants, **breaking** for exhaustive
  matches — cut by a plane in closed form. The planar class's pocket is read from the tool's B-rep
  (`swept::pocket::Pocket::read`, `pocket::Unread`, **new**), the Wankel housing's volume its closed
  form's to 1e-9. `swept::dispatch::Sweep`'s `pocket` is `pocketed: bool` (**breaking**), and `Seen`
  gains `Envelope` (**breaking** for exhaustive matches).
- **A sweep does not depend on where a revolution's chart starts**: `RevolvedSurface::started`,
  `turn_of`, `polar`, `meridian_param` and `over` (**new**); faces a Boolean cut from one surface of
  revolution are read once, over the span of the meridian they reach.
- **A point's foot on a cone or a torus across its axis**: `Surface::inverse` takes the nearer of
  the meridians in the point's own half-plane and the opposite one (a cone's generator past its
  apex, a spindle torus's circle across its axis), and `Surface::feet` (**new**) gives both.
- **Faster point location against fitted nets**: each net's knot spans are boxed in a
  bounding-volume hierarchy, so `query::curve_surface` reads a line against only the spans it meets
  and `Surface::inverse` of a net seeds Newton's method from the nearest;
  `swept::subtraction::Loops` holds its edges in one too. Classifying the tumbling torus's cells
  went from some seventeen minutes to a second.

## [0.5.0] - 2026-11-07

- **A face is split along a meeting through its pole**: an edge laid across a face ends on a pole
  of its surface at the value of the collapsed parameter it arrives along, not where the surface's
  inverse reads the pole, and the face's pole edge is cut there (its pieces closed again by
  `Brep::close_poles`, which `boolean::selection` now runs too). A ball halved through its poles or
  cut aslant through one, two balls meeting through a pole of each, a napkin ring with its ball's
  poles on its rims and a cone halved through its apex (brep-bench's singular cases) are built,
  where each was refused as "a shell of the arrangement … kept on one side … and dropped on
  another". `topo::leaving_pole` (**new**, crate-internal) is the value `close_poles` reads too.
- **A plane through a cone's apex meets it in the generators it holds**, exactly
  (`ssi::intersect`): two lines through the apex where the plane leans to the axis by more than
  they do. A cone cut aslant through its apex (brep-bench's
  singular/cone-cut-aslant-through-its-apex) is built, where the meeting was traced past a hundred
  thousand points and refused at the apex as a near touch.
- **Certified readings by interval Newton on per-kind enclosures, never a guess** (#814).
  `util::isolate` reads each box through a test behind one boundary — `Test` (`Krawczyk`, the
  default, and `Kantorovich`) and `Test1` (`Slope`, the default, and `Bounded`) — over a `System` or
  a `Function` that encloses itself in outward-rounded intervals (`Formula`, `Written`, `Parts`,
  `Poly`, `Closures`: **new**); `solve`, `roots` and `roots_by` take them (**breaking**: the
  second-derivative and `[|g'|, |g''|]` bound arguments are gone, `roots_charged` and
  `poly_bounds` with them). A root is returned only once settled within its certified box;
  otherwise the search gives up as `GaveUp::Unsettled { at }` (**new**; `GaveUp` is no longer
  `Copy`). A `System` encloses its values with its Jacobian over a box (`over`; `Closures` takes
  `at` and `over`), and may offer a frame its equations are read in (`frame`) and prove a run
  through a point (`run`); a `Function` may prove a stretch within the tolerance (`within`); a
  `Test1`'s monotone verdict carries the slope it was proved by (`Stretch::Monotone(Iv)`): a run is proved, its ends read as touches, never
  parted. A stretch's ends' signs are proved by enclosures, and two crossings a hair apart the
  opposite ways are kept as a pair. `util::interval` holds `Iv`, `Num` and `Jet` (**moved** from
  `turned`, which re-exports them) with `Iv`'s hull, meet and ends; `Num` gains `iv` and `from_iv`
  (**breaking** for an implementor). A posed turned curve (`turned::Crossing`, `Section`) reads
  in intervals. `enclose` (**new**): `Enclosed<P>` and `Patch<P>`, an
  enclosure of every `Curve` and `Surface` kind's point and first derivatives over a box, with
  `Carried` (a carry read over an interval, its turn's sine read once), `conic_at` and `scalar`.
  `query::curve_surface` reads every pair: the closed forms as fast paths, the general reading
  (`General`) for every other, through `Reader` (**new**, with `Fast` and `curve_surface_by`);
  `curve_surface_searched` returns `Meets` (**breaking**). The sampled search is retired: a reading
  that proves nothing is `Meets::Refused(Refusal)` (**new**, **breaking** for exhaustive matches),
  a ray abandons its direction, a Boolean is refused with the witness, and `crossings_in` answers
  `Result` (**breaking**). `Net::second_bounds` and `Heights::bounds` are gone (**breaking**);
  `Carry::jet`, `SheetCut::line`, `SheetCut::u_enclosed`, `Heights::coefficients`,
  `query::domain` and `query::curve_domain` are **new**. `Meter::sampled` is `Meter::measured`
  (**breaking**): the readings through a trace's measured enclosure.
- **Meetings given to an arrangement** (#810, #780 R5): `boolean::Given` and
  `boolean::arrangement_given` (**new**) — curves known to be two operands' surfaces' whole meeting,
  laid as an edge of both with no search for that pair (`meeting::Shared::give`, **new**).
  `arrangement_within` is `arrangement_given` with none. The sweep profile counts each pair's
  meetings given beside those found in closed form and traced. `swept::dump::dump` takes them
  (**breaking**: a new argument) and `replay` meets them; `swept::dump::Arrangement` gains `given`
  (**breaking** for code building one literally).
- **A bull-nose's round slid at a lean is built** (`swept::closed`): a torus band between two
  smooth seams, its contact's arc swept into the sheet over that arc of its contour, which the
  plane the neighbour's ruling sweeps touches along the seam point's path — given, not sought. A
  band meeting a neighbour in a sharp rim at a lean is refused as `Curved` at the rim. The closed
  class now gives every touch it knows by construction (#805's, C3's, L2's), and `ssi::bypassing`
  with `ssi::Recognised` (**new**) turns off `intersect`'s pair-by-pair recognition of each, on the
  workers `util::par` starts too (`util::bypass`, **new**: the bits, set for a closure and put back
  however it ends).
- **Membership reads its stretches of the roll best first** (`swept::member::Swept::member`), the
  one whose bound reaches deepest inside first: depth first, a point on the tool at the middle pose
  could spend its reads halving the stretch before it and never read the one after, where it lay
  deep inside, and was refused as `Near`.

- **A loop through a pole is closed along it** (#797): `Brep::close_poles` (**new**), run on every
  Boolean's result, ends each inverse pcurve reaching a pole at the value it arrives along and
  runs a degenerate edge along the pole between the use arriving and the use leaving, as a
  primitive's loop does. `Pcurve::Inverse` ends on a pole at the value its line from `a` to `b`
  gives, not the one the surface's inverse reads there. Two spherical sectors sharing their apex
  (brep-bench's singular/sectors-sharing-an-apex) mesh closed, where their pieces' triangles
  overlapped.
- **Two cones with one apex meet in lines through it**, exactly (`ssi::intersect`): the meeting
  had been traced, fitted with tens of thousands of knots, and measured in seconds.
- **A B-spline sheet lying in a plane is that plane** (`ssi::same`, so `ssi::intersect` answers
  `Same`): every pole within the tolerance of the plane, the sheet within its poles' hull. Two
  faces on them coincide in an arrangement as two planes' do, where they had been two faces
  coinciding along their shared edges. `query::Located::face_holds` (**new**): whether a face
  holds a point of a surface the same as its own, on its patch too where its surface has a rim,
  which the arrangement's coincidences now ask in place of `face_place`.
- **A root on the face two halves of a box share is found** (#796, `util::isolate::solve`): each
  box is read grown past its sides by `isolate::GROW` (**new**), and Kantorovich's theorem read in
  the norm that box is the unit ball of, so a crossing at the middle of a stretch is certified
  rather than dropped by both halves. A ray from inside a bilinear B-spline block met its side
  there and missed it, so points inside the block read as outside, and the block in common with a
  cylinder (brep-bench's `geometry/saddle-drum`) was refused: built again, as 0.3.0 built it.
- **A B-spline sheet's foot is not left on its rim** (`Surface::inverse_near`, `inverse`): a
  parameter held at the patch's edge is let go where the descent pulls it back in, where the foot
  was returned on the edge a long way from a point of the patch.
- **A traced edge is measured across planes** (#798, `props::volume`, `props::area`): a traced
  curve inverted onto its face is read over spans of its points, each node the curve's crossing of
  a plane and its rate there, where each of its thousand stretches was read with three projections
  at each of ten nodes. brep-bench's swept/ball-thread-groove measures in 0.04 s (volume) and 0.1 s
  (areas) where 0.4.0 took 13 s and 26 s, and its volume no longer moves with the solid (by 2e-10
  of itself, read by central differences). A traced curve's `Curve::point` is one projection, not
  three.
- **A ball's pipe is inverted off the stretches of its spine that can hold the nearest foot**
  (`geom::Pipe::nearest_feet`, **new**), not the whole coil: its sheet's side and inverse, read at
  every projection onto a meeting traced on it, about twelve times faster on a coil of six turns
  (swept/ball-thread-groove's Boolean 1.5 s to 0.2 s, its check 95 ms to 4 ms, its mesh 0.7 s to
  0.12 s).

## [0.4.0] - 2026-11-05

- **A round about one axis is turned, exact** (`fillet::roll`): between a plane square to an axis
  and cylinders or cones about it, round a closed loop, the piece is the section revolved — a torus
  face and its strips — where a canal was fitted as a B-spline net of hundreds of poles. A boss's
  rim and root rounded (brep-bench's fillet/boss-s-curve) is built, measured and meshed in
  milliseconds rather than 8.7 s, its faces two tori, not two B-splines. `Rolled::spine` and
  `Rolled::contacts` are then exact circles.
- **A Boolean is its complex's selection, with no other road** (#735 A4): a shell kept on one side
  and dropped on another is refused, where each face was once kept by its own sides; `Complex::try_new`
  is gone. Ways into faces from an edge within 1e-4 rad are tangent (`complex::TANGENT`), a fitted
  round being tangent to its faces only as closely as its fit.
- **Every arrangement lays touches** (`boolean::split` too; `lay_touches` is gone), and every edge a
  meeting laid is healed out of a Boolean's, a split's or a swept solid's result where one face is
  kept on both sides of it (`heal`, `boolean::selection`, **new**); `Complex::met` (**new field**)
  and `Complex::select_cells` (**new**). A split's sheet piece with no inside is merged into its
  edge, not refused.
- **A traced meeting is one per pair of surfaces** (`meeting::Shared::traced`, `add_traced`,
  **new**): traced over the box every face on the two surfaces fills, and handed to every later
  pair of faces on them.
- **A sweep cut from a blank on one arrangement** (`swept::closed::cut_from`, **new**): the blank
  split by the sweep's candidates, its cells kept where they are not swept.

- **The closed swept solid under a screw** (`swept::closed`): a polyhedral tool whose edges run
  along the screw's axis or square to it, on one arrangement — its level edges' helicoidal sheets
  open faces reaching past a box square to the axis (`arrangement_within` takes a sheet as it takes
  a solid). An edge or a face leaning to a screw's axis is refused as `Unbuilt::Leaning` (**new
  variant**), where every screw was `Unbuilt::Motion`.
- A sheet a level line screws into meets a coaxial cylinder, another such sheet of its screw and a
  level plane in closed form (`ssi::intersect`: helices as `Curve::Iso`, a ruling as a line), and
  any other plane in its cut, `geom::Curve::SheetCut` (**new variant**, `geom::SheetCut`), with the
  rulings the plane holds; crossings of such curves on a sheet, or of two cuts on one plane, in
  closed form (`query::crossings_in`); a point's foot on such a sheet from the ruling level with it
  (`Blend::inverse`). Each reads the sheet through `Blend::screwed_line` (`geom::ScrewedLine`).
  A profile screwed into a solid, public (`build::screwed`).
- **Booleans lay touches as edges** (`boolean::combined`, #735): a span two faces only touch along
  is laid in the Boolean's complex, so the cells either side are classified apart, and healed out
  of the result wherever one face of an operand is kept on both sides of it (its pieces joined, a
  slit closed): results keep their faces whole where they are manifold. `complex::Parts::twin_of`
  (**new field**): the edge each twin is of.

- **A body names each operand's faces by a step of its own** (#760): a recipe's body node may
  carry `steps`, the step each operand (by its id) adds to its faces' routes through that body,
  read into `recipe::Body::steps` (**new field**); an operand it does not list adds its name
  whole. A node's own `step` is retired (**breaking**: `recipe::Named::step` and
  `recipe::route_step` are gone, the language's rule for a step its caller's to apply).

## [0.3.0] - 2026-11-02

- A traced meeting dropped as an edge one face already has (#735 A2) is laid across the other face
  where it lies inside it (`boolean::combined` and every selection): a torus cut by the plane
  through its axis that holds its seam is half the torus again, not an open boundary — a regression
  of the surface arrangement (brep-bench's shell/half-torus-open-ends).
- A sheet's net whose first or last row of poles collapses to a point is a pole
  (`build::grid_sheet`): one vertex and a degenerate edge in each face, so the standard NURBS
  sphere is a closed boundary `check` holds.
- A plane through a quadric's asymptotic cone is tangent where the constant at the hyperbola's
  centre is rounding (`ssi::intersect`): a plane holding a hyperboloid's ruling meets it in two
  lines at any tolerance, where at a tolerance under some 1e-7 it came out as a hyperbola's
  branches. The closed swept solid of a leaning block's part turn builds at 1e-7.
- The solid a line bounds turned about an axis, its meridian exact (`swept::closed::revolved`),
  public.
- The closed swept solid (`swept::closed`) is one arrangement of its box and every candidate and one
  selection by membership: no separator planes, cut order, per-cell Booleans or deferred unions.
- Points along a shallow meeting are one vertex (#735 A3): crossings with a meeting read to its own
  reach; a triple point where two surfaces touch placed on the third's root along their curve; an
  edge touching a surface its own face touches placed at their touch curve; two closed-form curves
  of one meeting crossed whether open or closed (a plane tangent to a hyperboloid's throat, cut
  along its two rulings); the faces round an edge ordered where they stand farthest apart.
- **Rounds that take the whole of a face** (`fillet::roll`): a ball whose contact lands on another
  edge of the face it rolls on, or short of it by less than the face can hold, is rolled rather
  than refused — the face goes (a slab's top rounded from both edges to half its width, an L's
  inside edge filled as wide as both faces beside it, a hole's rims rounded to meet at its waist),
  or a strip of it stays between the rounds. Only an edge reaching inside the ball's band refuses
  it: the band is read against the contact's own height rather than 1% past its greatest.
- **Affine maps of solids** (`Brep::mapped`, `affine::Affine`): any invertible `p ↦ M p + t`
  carries a solid onto its exact image, its topology and pcurves its own. A kind whose image is
  its own kind is written so (`Surface::mapped`, `Curve::mapped`: a similarity scales, a plane is
  a plane, a line a line, a conic an ellipse, a B-spline its poles); anything else is wrapped,
  `geom::Surface::Affine` and `geom::Curve::Affine` (**new variants**), its foot found in space's
  metric (exact for a sphere's and a cylinder's image) and its meetings read in the preimage's
  closed forms and mapped back (`ssi::intersect`, `ssi::same`, `query::curve_surface`). Written to
  STEP as each face's exact net with its poles mapped (`step::face_net`), pcurves fitted in the
  net's parameters (`nurbs::arc_parameter`).
- **The ellipsoid** by its numbers (`build::ellipsoid`): the unit ball stretched along a frame's
  axes, one face on the sphere's image, its seam a half ellipse.
- **Faces sewn into a solid** (`sew::sewn`): sheets built apart — a B-spline net with a pole, a
  plane face, any shell's faces — joined where their boundaries are one curve by tolerant topology:
  poles made degenerate edges, vertices merged, an edge cut at another's vertex, edges along one
  another made one; the faces turned to agree, each shell outward and a void inward; refused as
  `Open`, `NotManifold` or `Refused` by what it is. A profile's region of its plane as a face of its
  own (`build::face`).
- Tolerant topology's vertex-onto-edge and edge-onto-edge rules as predicates (`tolerant::on_stretch`,
  `tolerant::same_edge`), which the Booleans and sewing both call; each edge's uses
  (`Brep::uses`); how hard a surface is to invert onto (`Surface::inversion`).
- **The surface arrangement** (#735). A cell complex (`complex::Complex`): faces each parting two
  cells, an edge bounding any number of faces in order round it (tangent faces by their curvature),
  touches along edges and at points held; `select` the boundary between kept cells and the rest,
  each wedge of a self-touch its own edge, and where it touches said (`Touch`).
- Any number of solids arranged at once (`boolean::arrangement`, `arrangement_within`), every
  meeting laid, touches as edges, coincident faces one face naming each operand; each cell's
  membership in each (`members`); a Boolean of many solids in one pass (`selected`).
- The Booleans (`combined`, `boolean`) and `split` are selections over the complex, with the same
  results; a union touching itself along an edge now comes back a valid boundary (an edge for each
  wedge) rather than one `check` refuses.
- Where two surfaces meet as a topological answer (`meeting::meet`): branches crossing or touching,
  singular points, coincidence, complete by boundary seeds, critical points and the proved search;
  each pair of surfaces' closed-form meeting computed once in an arrangement (`meeting::Shared`).
- Tolerant topology in one place (`tolerant`): the pool of vertices, each keeping its tolerance
  (`topo::Vertex::tol`, **a new field**), and every rule by which two features merge.
- A search's warm start (`util::warm`) is forgotten at every arrangement and parallel item and kept
  across narration: a split is the same bits with `SOLVENT_BREP_DEBUG` set or not, on any thread.
- Arrangements hold degeneracies they refused: a thin piece's side read along its curves where its
  outline is coarser than it is wide; a meeting off a surface's patch (a hyperboloid's rulings past
  its heights) not laid on it; a traced meeting along an edge either face has taken for that edge;
  where two meetings cross on a face with no closed form for it, the crossing found by search
  (`meeting::crossings`) and polished onto the three surfaces; a piece shorter than a vertex's reach
  collapsed; a cell too thin to mesh read inside at points of its faces stepped in
  (`Complex::inside_points`).

- A face of revolution's contacts under any rigid motion, read at each instant (`swept::instant`):
  its chart over roll, ring height and branch (`ring_chart`), and the branch locus where a ring's
  two roots meet (`branch_locus`).
- A polyhedral tool leaning to the axis turned part of a turn closes into its swept solid
  (`swept::closed::closed`), by the arrangement.
- A plane meets a surface of revolution whose meridian is a conic symmetric about its axis (a
  hyperboloid, a cone, an ellipsoid as a rational quadratic) in closed form (`ssi::intersect`): an
  ellipse, a hyperbola's branches or two lines, held to the meridian's heights, where it was traced.
- A Boolean drops a face piece with no inside (a sliver cut off along an edge a surface touches)
  rather than refusing; whether what is left closes is the result's check.
- A convex polyhedral tool turned a whole turn, however it leans to the axis, closes into its
  solid of revolution (`swept::closed::closed`): its slices' radial spans as a profile of
  hyperbola arcs (rational quadratics) and lines, cut where what reaches farthest or nearest
  changes, turned once with no Boolean.
- A plane through a cone's apex leaning to its axis by its half-angle meets it in the generator it
  touches along, in closed form (`ssi::intersect`), where it was traced and refused as nearly
  touching.
- The closed swept solid of a polyhedral tool under a slide, or under a turn when its edges run
  along the axis or square to it (`swept::closed::closed`, `slid`): the candidate
  planes split a box holding the sweep, each cell kept by membership, the kept cells united;
  anything else refused by what it is (`Unbuilt`).
- Whether a point is in a swept solid (`swept::member`): the tool's B-rep meshed, its signed
  distance by the generalised winding number (`Solid`), branch and bound over the roll with the
  trajectory's speed bound (`Swept::member`), unsettled near the boundary rather than guessed.
- A point's, line's or circle's cut under a planar motion (`swept::planar_cut`: a program of turns,
  slides and relatives, `PlanarStep`, its cut and derivative along the roll in closed form) and the
  extruded cutter's sheet built from it (`swept::extruded::sheet`).
- An indexed body's sector (`swept::sector`): its indexing, the side through the gaps its cuts
  leave, the slicings a recipe suggests, the cells a sector is split into and the blank turned to
  its seam.
- The cubic B-spline basis, its knots, Piegl and Tiller's interpolation and a sampled stretch's fit
  (`cubic`); the planar classes' builds (`swept::planar::InnerEnvelope::prism`,
  `swept::region::profiles`, `swept::region::lofted`) and the generating class's traced sheet
  (`swept::trace::traced_sheet`).
- The generating class's rows asked of one placement (`swept::admission`): M2, E1–E4 and T1–T3 for
  a tool under a relative rotation (`check`), T2, E1 and S1–S4 under a constant twist
  (`check_screw`), sampled (`Sampling`), returning what they found (`Found`, `Capped`) and the
  blank's reads (`Reads`); `constant_twist::Row` gains the generating class's rows.
- The planar classes' readings: a closed curve's inner envelope under a planar motion
  (`swept::planar`, its curve a `Section` and its material a `Region`, read in a `View`) and the
  region a planar tool's section sweeps (`swept::region`), each refused by a typed row with a
  witness. A planar profile edge (`plane2::Edge`: a line, an arc, a conic) and its readers.
- A trajectory's pose alone (`Trajectory::pose`, `Pose`) and an interval bound on the speed it
  carries a point or a box back at (`Trajectory::inverse_point_speed_bound`, `_over`), read through
  a pace's value and enclosure (`Pace::value`, `Pace::enclose`) and a path's pose and stretch
  (`Path::pose`, `Path::stretch`, `Path::speed_over`, `Stretch`).
- A ball's tube along a trajectory (`swept::canal`): in closed form along a constant twist, a face
  family fitted to its disc along any other, refused by rows typed with what they saw where it
  would meet itself. The rotation-minimising frame's step (`trajectory::reflected`) and a face
  family's tolerance, longest piece and Lagrange weights (`family::EXACT`, `LONGEST_PIECE`,
  `weights`).

## [0.2.0] - 2026-11-01

- Offsets (`offset`): a solid grown or shrunk by a distance (`grown`, `shrunk`), hollowed to a
  wall open at some faces, inside or out (`shelled`), and a sheet thickened over a range of its
  normals (`thickened`; `sheet_of` lifts faces off a solid), each the union of its faces' normal
  sweeps (`normal_sweep`) and the tubes and balls of the distance set (`Join::Round`) or the kites
  and parallelepipeds of faces extended until they meet (`Join::Sharp`).
- A plane square to a rational spline's sweep meets it in the spline with its weights kept, and a
  closed clamped spline meeting runs round from its last point to its first, not dropped there (an
  elliptic bore cut through a plate was the plate untouched; two cylinders tangent inside at a
  point were refused).
- A face whose chart collapses at the middle of its box (a horn torus) is meshed by its mean
  speed, not shrunk to slivers.
- A chamfer or a round run on past its ends (`fillet::flat_along`, `fillet::roll`) goes on until
  its section is wholly past one cut there, not each of its points past some cut: where two
  chamfers before it mitre at its end, a third took too little off (a cube chamfered edge by edge
  was 809.73 against 808).

- Generating sweeps' contact times (`swept::generating`): a tool point's contact chart along a
  trajectory that turns it, its form read once (`Form`: a sinusoid in the roll under a turn or a
  turn seen from a turn, a line under a slide seen from a turn), its roots
  (`NormalVelocity::roots`), the contact times of a point or a surface over the roll (`Chart`), and
  a trajectory with no chart refused by what it is (`Uncharted`).
- A cutter sectioned at its stations (`swept::cutter`) and its stations' contact curves traced into
  a candidate sheet (`swept::trace`).
- Sweeps of a constant twist (`swept`): a tool read as its faces (`swept::tool::Tool`, faces of
  revolution in `swept::surface`) carried by a screw, a turn or a slide, the characteristic walked
  through a blank with its rows typed (`swept::constant_twist`), and its sheet fitted and judged to
  a tolerance (`swept::sheet`, `swept::helical`).
- A ring's contact under a motion (`contact::RingFrame`) and its roots on a chart of the ring
  (`contact::Sinusoid::roots_over`), and a moving surface point (`contact::SurfacePoint`,
  `contact::contact`).

## [0.1.0] - 2026-11-01

The first release: the kernel as geomsolver builds and tests it.

- Geometry: planes, cylinders, cones, spheres, tori, extrusions and revolutions of curves,
  rational and polynomial B-spline curves and surfaces, traced intersection curves.
- Topology: oriented edge uses with p-curves, seams, degenerate poles, a validity check.
- Construction: spheres, cones and tori by their numbers; prisms (drafted too), revolutions and
  canals of line, arc and spline profiles.
- Booleans: union, cut and common, closed-form intersections where one exists, else traced; a
  meeting the kernel cannot resolve is refused.
- Measures: exact volume and area.
- Meshing: constrained Delaunay refined to a measured sag.
- Output: STEP AP214 with p-curves and seam curves, and STL.
- Errors carry a `Kind`.
- Deterministic elementary functions (`util::fmath`): the same bits on every target.
