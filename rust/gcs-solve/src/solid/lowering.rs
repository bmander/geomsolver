//! **What a region over a body's faces is built as** (#194, #183's L7): the rounds and chamfers of
//! `rust/lib/std/rounds.sv` say what they mean as sets, and the field reads them point by point;
//! where a set is one this table recognises, the same points are built exactly — a section swept
//! along the edge it rounds, a ball's patch where three meet — so a body taking it is exported by
//! the kernel and evaluated as a B-rep.
//!
//! **Lowering is a representation, never a meaning** (`lowering.rs`'s rule, here for solids): an
//! entry is recognised from the region's terms — what each bounds, of which faces, by which
//! number — never from the name of the word that wrote them, and what it builds is held to the
//! region's own field before anything reads it (`gate`). A region no entry recognises stays the
//! field's, its exact export refused by name.
//!
//! The entries so far, over plane faces meeting in straight edges (or a plane and a cylinder, or
//! two cylinders, about lines along the edge: in the section lines and circles), corners of any
//! three faces among planes, cylinders, cones and spheres (a face in pieces taking the piece at
//! each vertex), and planes, cylinders, cones, spheres and tori about one axis meeting in a circle;
//! a face named in pieces (a plate's top a rod splits) is a piece per edge. A run is where its
//! nearest point of the faces' meeting is on the edge (the slab square to it over its stretch, a
//! sector of a ring's) and on the side the edge runs on of each face at its ends: a straight run's
//! prism is kept within each plane face standing at a slant there and reaching into it (a run-out),
//! one leaning away leaving the slab's square end; one ending on a cylinder, a cone or a sphere is
//! carried on into it and kept on its side of that solid (`Kept`). A face going on tangent from
//! one of the run's is no end (a seam), so a round along an obround's flat side stops at the
//! section the ring round its half circle starts from, and the two are glued there; a ring's
//! stretch is turned through its circle's angle, and on round past an end on a plane not through
//! its axis until its section has crossed it, kept within it (or into a cylinder or a ball it ends
//! on, kept on its side of that solid) — and no further than the meridian halfway to where its
//! circle comes back within the faces it ends on, where the crease stops being the nearest of the
//! meeting (#962): there square, whatever of its section those faces leave (a disc's rim chamfered
//! deeper than its flat stands in), round its whole turn where the circle never comes back.  A
//! straight run some lines of whose section pass a curved end by goes on to the run beyond it
//! along the line, or, where none is, to the plane halfway across the chord the face cuts from
//! the line. Along an edge no line or coaxial circle carries, a round's
//! ball is rolled and a chamfer's flat cut (`brep::fillet`), each run of such edges one piece, cut
//! off by every face at its ends (a plane's half-space, a curved face's solid) or, where a corner
//! stands there, cut short at the corner's section and glued to its cell.
//!
//! | the region's body | built as |
//! |---|---|
//! | `Run` / `Fill`: within (outside) two faces, beyond reach of the ball rolled along their edge | a prism of the corner less the ball's arc (a cylinder face); beside a cylinder, its arc a side of the section; between two, the ball where the two circles grown by its radius meet |
//! | `Flat` / `FlatFill`: within (outside) two faces, short of the flat through the legs | a prism of the triangle (a plane face); beside a cylinder (or a sphere, in a meridian) the flat is a conic's arc, the sum of a distance from a line and one from a circle (`Corner2`, by `brep::corners`' rule: an extrusion, or a revolution, face); between two circles with equal legs an ellipse or a hyperbola's arc, their centres its foci (with unequal ones a Cartesian oval, which no rational curve holds: refused) |
//! | `Corner` / `CornerFill`: within (outside) three faces meeting at a corner, beyond reach of the ball touching all three | the ball where Newton's steps put it, `r` from each surface; the corner's cell — the trihedron cut by the planes of the ball's arc between each two faces (its sections) — less the ball (a sphere's patch), over the three surfaces, their meetings in closed form or traced about the corner (`brep::fillet::corner_among`); and each edge's run, ring stretch or rolled run cut short at its section there and glued to it |
//! | `Run` / `Fill` / `Flat` round a circle (or a stretch of one between seams) where a plane, a cylinder, a cone, a sphere or a torus meet about one axis | the section turned about the axis through the circle's angle (a torus face); in the meridian a sphere is a circle, a torus its tube's |
//! | `Run` / `Fill` along an edge no line or coaxial circle carries (two pipes' saddle, a plane across a cylinder, a cone's generator) | the ball rolled along the run, traced, against the stratum (`brep::fillet::roll`): its canal fitted, carried past each end and cut off by the faces there |
//! | `Flat` / `FlatFill` along such an edge | the flat sectioned square to the faces' meeting between its legs and fitted (`brep::fillet::flat_along`), its strips and ends as a rolled round's |
//! | any of them where a face goes on tangent across a seam beside the edge the section reaches (`F.smooth`, #422): along a line seam, or round a circle seam about its axis | the section against the chain — the face's own trace to the seam, the next face's from there — the ball against the piece it touches, the flat each piece's sum of distances in turn (`chain`) |
//! | the same round a circle seam off its axis, or along an edge no line or coaxial circle carries | the edge's own piece kept short of the seam's normal surface (a ring, a flat cut along the run) or with the stretch past the seam cut away (a ring's stretch, a ball rolled along the run), and the section against the next face beyond it, sectioned and fitted (`Beyond`, `brep::spill`), glued to it |
//! | the same along a straight edge beside a line seam along it into a face no line along the edge turns about (a drafted side's plane into its corner's cone, #962) | the section reaches across the seam the edge's whole length: a round's ball rolled against the next face all along it, a flat's run kept short of the seam's normal plane and the flat against the next face beyond it, sectioned square to the edge and fitted (`Piece::Along`, `brep::spill`), carried past the edge's ends and cut off where the run is |
//! | `Run` / `Fill` along a straight edge beside a line seam crossing its footprint aslant (a foot upright against a drafted side near its corner's cone, #994) | the run's prism short of the section where the ball's touch crosses the seam, and from that section the ball rolled against the next face (`piece::aslant_pieces`, `Beyond::seamed`), carried past the other end and cut off, glued to the run there — or that piece the edge's whole length where the touch is past the seam all along |
//! | any of them where the faces meet nowhere, or an edge turns the other way | nothing |
//!
//! A region is its **pieces** (`Piece`: a run along an edge, a ball's cell at a corner), and the
//! regions a body takes in one set (its cuts, its fills) are one union of pieces (`assemble`):
//! each distinct piece once, a run cut short at the section of a corner standing at its end and
//! joined to the corner's cell there (`brep::boolean::glued`, nothing intersected), and what is
//! left unioned (two runs crossing at a corner whose third edge stays sharp: a mitre).
#[allow(unused_imports)]
use crate::fmath::Det;
use crate::model::{Sketch, SolidDef};
use crate::space::{add, cross, distance, dot, norm, normalised, scale, sub};
use piece::toward;
use recognise::Faces;
use std::rc::Rc;

mod assemble;
mod chain;
mod piece;
mod recognise;
pub use assemble::{assemble, Assembly, BackOver, EndOf};

type V = [f64; 3];

/// A stroke of a lowered region's section, in model units: a line, or an arc of the circle about
/// `centre` turning counter-clockwise about the section's normal from `angles[0]` to `angles[1]`
/// (radians, measured from the unit `x`), or a conic's arc: the rational quadratic Bézier from `a`
/// to `b` over `m`, where their tangents meet, its middle weighed `w`.
#[derive(Clone, Debug, PartialEq)]
pub enum Stroke {
    Line { from: V, to: V },
    Arc { centre: V, radius: f64, x: V, angles: [f64; 2] },
    Conic { a: V, m: V, b: V, w: f64 },
}

impl Stroke {
    /// Where it starts and ends, an arc's in the plane square to `along` (the section's).
    fn ends(&self, along: V) -> [V; 2] {
        match *self {
            Stroke::Line { from, to } => [from, to],
            Stroke::Arc { centre, radius, x, angles } => {
                let frame = crate::brep::geom::Frame::new(centre, along, x);
                angles.map(|a| { let (s, c) = a.dsin_cos(); frame.at([radius * c, radius * s, 0.0]) })
            }
            Stroke::Conic { a, b, .. } => [a, b],
        }
    }
}

/// A section swept along a straight edge (model units): the section in the plane through `origin`
/// (the edge's first end) square to the unit `along`, its loop `strokes` (each named, the name of
/// the face it sweeps), carried over the stretch `span` of the edge (`0` its origin; the edge, or
/// past its ends), and kept within each half-space `n·x <= d` of `within` (`(n, d)`, `n` a unit
/// normal): the faces an end stands at a slant to cut it off; and on its side of each curved face
/// of `kept` it ends on (#218's 2).  Its edge is the stretch `[0, edge]` (none for a ring's
/// section).
#[derive(Clone, Debug, PartialEq)]
pub struct Run {
    pub origin: V,
    pub along: V,
    pub edge: f64,
    pub span: [f64; 2],
    pub strokes: Vec<(Stroke, &'static str)>,
    pub within: Vec<(V, f64)>,
    pub kept: Vec<Kept>,
    /// Where it ends on a plane flush with another face only to the drawing's numbers
    /// (`piece::flush_only`): what a failure to build it says of why, in the faces' names.
    pub flush: Option<String>,
}

/// A face's surface as a corner's cell or a piece's end reads it (model units): a plane through
/// `origin`, its `normal` away from the material; a cylinder of `radius` about the line through
/// `origin` along the unit `axis`; a cone about it, `radius` at `origin` and growing along `axis`
/// by the tangent of `half` (a drafted eye's side, #245); or a sphere; or a torus about the line
/// through `origin` along the unit `axis`, its tube of radius `tube` about the circle of radius
/// `big` there (a rim's round a section reaches across, #422).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Surf {
    Plane { origin: V, normal: V },
    Cylinder { origin: V, axis: V, radius: f64 },
    Cone { origin: V, axis: V, radius: f64, half: f64 },
    Sphere { centre: V, radius: f64 },
    Torus { origin: V, axis: V, big: f64, tube: f64 },
}

impl Surf {
    /// Face `fi`'s surface, where it is one of these.
    fn of(body: &super::faces::BodyFaces, fi: usize) -> Option<Surf> {
        if let Some((normal, origin)) = body.plane(fi) {
            Some(Surf::Plane { origin, normal })
        } else if let Some((origin, axis, radius)) = body.cylinder(fi) {
            Some(Surf::Cylinder { origin, axis, radius })
        } else if let Some((origin, axis, radius, half)) = body.cone(fi) {
            Some(Surf::Cone { origin, axis, radius, half })
        } else if let Some((centre, radius)) = body.sphere(fi) {
            Some(Surf::Sphere { centre, radius })
        } else {
            body.torus(fi).map(|(origin, axis, big, tube)| Surf::Torus { origin, axis, big, tube })
        }
    }

    /// Whether `other` is the same surface, however its faces place it (two halves of a pin's
    /// wall each about its own point of the axis, two pieces of a plate's top each about its own
    /// operand's origin): a plane's normal one and its origins in it, a cylinder's, a cone's or a
    /// torus's axis one line, a sphere's or a torus's centre one point, the same size and slope, to
    /// a billionth of the surface's place.
    fn same(&self, other: &Surf) -> bool {
        let size = |o: V, r: f64| 1e-9 * (1.0 + norm(o) + r);
        let on = |p: V, o: V, axis: V| norm(cross(sub(p, o), axis));
        match (*self, *other) {
            (Surf::Plane { origin: o, normal: n }, Surf::Plane { origin: p, normal: m }) =>
                norm(sub(n, m)) <= 1e-9 && dot(sub(p, o), n).abs() <= size(o, norm(p)),
            (Surf::Cylinder { origin: o, axis: a, radius: r }, Surf::Cylinder { origin: p, axis: b, radius: s }) => {
                let tol = size(o, r);
                (r - s).abs() <= tol && norm(cross(a, b)) <= 1e-9 && on(p, o, a) <= tol
            }
            (Surf::Cone { origin: o, axis: a, radius: r, half: h },
             Surf::Cone { origin: p, axis: b, radius: s, half: k }) => {
                // the first's radius where the second's origin stands on the axis, and its slope
                // along the second's axis
                let (tol, along) = (size(o, r), dot(a, b).signum());
                let there = r + dot(sub(p, o), a) * h.dtan();
                norm(cross(a, b)) <= 1e-9 && on(p, o, a) <= tol && (there - s).abs() <= tol
                    && (along * h.dtan() - k.dtan()).abs() <= 1e-9
            }
            (Surf::Sphere { centre: c, radius: r }, Surf::Sphere { centre: d, radius: s }) =>
                (r - s).abs() <= size(c, r) && distance(c, d) <= size(c, r),
            (Surf::Torus { origin: o, axis: a, big: r, tube: t },
             Surf::Torus { origin: p, axis: b, big: s, tube: u }) => {
                let tol = size(o, r + t);
                distance(o, p) <= tol && norm(cross(a, b)) <= 1e-9
                    && (r - s).abs() <= tol && (t - u).abs() <= tol
            }
            _ => false,
        }
    }

    /// A point within the solid a cylinder, a sphere or a cone bounds (its axis's point where the
    /// cone is wider than nothing); a plane's origin.
    fn within(&self) -> V {
        match *self {
            Surf::Plane { origin, .. } | Surf::Cylinder { origin, .. } => origin,
            Surf::Sphere { centre, .. } => centre,
            Surf::Torus { origin, axis, big, .. } => add(origin, scale(crate::brep::geom::Frame::about(origin, axis).x, big)),
            Surf::Cone { origin, axis, radius, half } => {
                let slope = half.dtan();
                if radius > 0.0 || slope.abs() < 1e-12 { origin }
                else { add(origin, scale(axis, (1.0 - radius) / slope)) }
            }
        }
    }

    /// The gradient of `side` at `x` (a unit vector but at a cone's axis).
    fn gradient(&self, x: V) -> V {
        match *self {
            Surf::Plane { normal, .. } => normal,
            Surf::Sphere { centre, .. } => normalised(sub(x, centre)).unwrap_or([0.0; 3]),
            Surf::Torus { origin, axis, big, .. } => normalised(sub(x, Surf::tube_centre(origin, axis, big, x))).unwrap_or([0.0; 3]),
            _ => {
                let (origin, axis, _, half) = self.axial().expect("a cylinder or a cone");
                let w = sub(x, origin);
                let radial = normalised(sub(w, scale(axis, dot(w, axis)))).unwrap_or([0.0; 3]);
                let (sn, cs) = half.dsin_cos();
                sub(scale(radial, cs), scale(axis, sn))
            }
        }
    }

    /// A cylinder or a cone about its axis: a point of the axis, its unit direction, the radius
    /// there and the half-angle (a cylinder's nothing, whose tangent and cosine change no bit).
    fn axial(&self) -> Option<(V, V, f64, f64)> {
        match *self {
            Surf::Cylinder { origin, axis, radius } => Some((origin, axis, radius, 0.0)),
            Surf::Cone { origin, axis, radius, half } => Some((origin, axis, radius, half)),
            Surf::Plane { .. } | Surf::Sphere { .. } | Surf::Torus { .. } => None,
        }
    }

    /// The point of a torus's tube's centre circle nearest `x` (about the line through `origin`
    /// along `axis`, of radius `big`).
    fn tube_centre(origin: V, axis: V, big: f64, x: V) -> V {
        let w = sub(x, origin);
        let radial = sub(w, scale(axis, dot(w, axis)));
        let out = normalised(radial).unwrap_or(crate::brep::geom::Frame::about(origin, axis).x);
        add(origin, scale(out, big))
    }

    /// From `x` to the surface along its normal: positive on the side the plane's normal points
    /// to, or outside the cylinder, the cone or the ball.
    fn side(&self, x: V) -> f64 {
        match *self {
            Surf::Plane { origin, normal } => dot(normal, sub(x, origin)),
            Surf::Sphere { centre, radius } => distance(x, centre) - radius,
            Surf::Torus { origin, axis, big, tube } => distance(x, Surf::tube_centre(origin, axis, big, x)) - tube,
            _ => {
                let (origin, axis, radius, half) = self.axial().expect("a cylinder or a cone");
                let w = sub(x, origin);
                let h = dot(w, axis);
                (norm(sub(w, scale(axis, h))) - radius - h * half.dtan()) * half.dcos()
            }
        }
    }

    /// Where the line `q + s·along` crosses a cylinder, a cone or a sphere: its two crossings in
    /// order, if it does (a plane is no solid a line goes into and out of; a cone's on its own
    /// nappe, short of its apex).
    fn crossings(&self, q: V, along: V) -> Option<[f64; 2]> {
        // |w⊥ + s a⊥|² = (r + t (h + s a·axis))², the right side's root positive: a sphere's with
        // nothing taken off and no taper
        let (w, a, radius, t, k) = match *self {
            Surf::Plane { .. } | Surf::Torus { .. } => return None,
            Surf::Sphere { centre, radius } => (sub(q, centre), along, radius, 0.0, 0.0),
            _ => {
                let (origin, axis, radius, half) = self.axial().expect("a cylinder or a cone");
                let flat = |v: V| sub(v, scale(axis, dot(v, axis)));
                let (w, t) = (sub(q, origin), half.dtan());
                (flat(w), flat(along), radius + t * dot(w, axis), t, dot(along, axis))
            }
        };
        match crate::roots::quadratic(dot(a, a) - t * t * k * k, 2.0 * (dot(w, a) - t * radius * k),
            dot(w, w) - radius * radius)[..] {
            [s0, s1] if [s0, s1].iter().all(|&s| radius + t * k * s > 0.0) => Some([s0.min(s1), s0.max(s1)]),
            _ => None,
        }
    }
}

/// A curved face a piece ends on, carried on into it and cut off by it: the piece kept within the
/// solid its surface bounds (`inside`) or outside it.
#[derive(Clone, Debug, PartialEq)]
pub struct Kept {
    pub face: Surf,
    pub inside: bool,
}

impl Kept {
    /// How far `x` stands on the side cut off (positive there).
    fn away(&self, x: V) -> f64 { if self.inside { self.face.side(x) } else { -self.face.side(x) } }

    /// Whether its surface passes through `p` (within a billionth of `size`).
    fn through(&self, p: V, size: f64) -> bool { self.face.side(p).abs() <= 1e-9 * size }
}

impl Run {
    /// A round's ball centre in the section at `origin`: its arc's.
    pub fn centre(&self) -> Option<V> {
        self.strokes.iter().find_map(|(s, n)| match *s { Stroke::Arc { centre, .. } if *n == Section::Round(0.0).face() => Some(centre), _ => None })
    }

    /// Points at both ends of the prism whose hull holds it (`section_hull`, at either end).
    fn hull(&self) -> Vec<V> {
        let mut points = self.end_hull(0);
        points.extend(self.end_hull(1));
        points
    }

    /// Points of the section at end `k` of its stretch whose hull holds it (`section_hull` there).
    fn end_hull(&self, k: usize) -> Vec<V> {
        let by = scale(self.along, self.span[k]);
        self.section_hull().into_iter().map(|p| add(p, by)).collect()
    }

    /// Points of the section's plane whose hull holds the section: each line's ends, and each
    /// arc's or conic's with the point its tangents there meet (each lies within those three).
    fn section_hull(&self) -> Vec<V> {
        self.strokes.iter().flat_map(|(s, _)| match *s {
            Stroke::Arc { centre, radius, x, angles: [a0, a1] } => {
                let frame = crate::brep::geom::Frame::new(centre, self.along, x);
                let apex = radius / (0.5 * (a1 - a0)).dcos().max(1e-3);
                let (sin, cos) = (0.5 * (a0 + a1)).dsin_cos();
                let [e0, e1] = s.ends(self.along);
                vec![e0, e1, frame.at([apex * cos, apex * sin, 0.0])]
            }
            Stroke::Conic { m, .. } => { let [a, b] = s.ends(self.along); vec![a, m, b] }
            Stroke::Line { .. } => s.ends(self.along).to_vec(),
        }).collect()
    }

    /// The ends of each arc of the section: where a round's ball touches its faces.
    fn arc_ends(&self) -> Vec<V> {
        self.strokes.iter().filter(|(s, _)| matches!(s, Stroke::Arc { .. }))
            .flat_map(|(s, _)| s.ends(self.along)).collect()
    }

    /// Where its stretch ends, `k` 0 or 1.
    fn end(&self, k: usize) -> V { add(self.origin, scale(self.along, self.span[k])) }

    /// No longer kept within the faces standing at `vertex`: a corner's cell takes that end over.
    fn release(&mut self, vertex: V, size: f64) {
        self.within.retain(|&(m, d)| (dot(m, vertex) - d).abs() > 1e-9 * size);
        self.kept.retain(|k| !k.through(vertex, size));
    }
}

/// A ball's patch where three faces meet (model units): the corner's cell — the trihedron at
/// `vertex` cut by the three sections through `centre` square to its edges — less the ball of
/// radius `r` about `centre`, over the faces' surfaces (`brep::fillet::corner_among`).
#[derive(Clone, Debug, PartialEq)]
pub struct Corner {
    pub vertex: V,
    pub centre: V,
    pub r: f64,
    /// The three faces' surfaces in closed form; none where one is not (a sheet: a boat's side at
    /// its deck's ramp's foot), the corner then read off the body where the recipe builds it
    /// (`brep::fillet::corner_at`), as the runs rolled along that face are.
    pub faces: Option<[Surf; 3]>,
    /// Each of its three sections, one of the runs between two of the faces: the middles of the
    /// edges that run is along, and where the ball touches the two.
    pub sections: Vec<(Vec<V>, [V; 2])>,
}

/// A section turned about an axis (model units): a run round a circle, or a stretch of one, where
/// a plane meets a cylinder or a cone about it — the section in the meridian through
/// `section.origin`, square to `section.along` (its `span` nothing), turned `angle` (radians, a
/// whole turn for a whole circle) about the line through `axis_origin` along the unit `axis`.
#[derive(Clone, Debug, PartialEq)]
pub struct Ring {
    pub section: Run,
    pub axis_origin: V,
    pub axis: V,
    pub angle: f64,
    /// The section beyond a seam's normal surface the ring is kept short of, glued to it there
    /// (#422): made with it, so it is joined to this ring and no other (#423).
    pub beyond: Option<Beyond>,
}

impl Ring {
    /// Where its section stands at the end of its turn, and the way the turn runs on there.
    fn end(&self) -> (V, V) {
        let turn = self.turn();
        (turn.point(self.section.origin), turn.vector(self.section.along))
    }

    /// Its whole turn, which carries its section from where it starts to where it ends.
    fn turn(&self) -> crate::brep::geom::Rigid {
        crate::brep::geom::Rigid::turn(self.axis_origin, self.axis, self.angle)
    }

    /// Whether it turns short of a whole turn: a stretch, with an end at each side.
    fn stretch(&self) -> bool { self.angle < std::f64::consts::TAU - 1e-12 }
}

/// A piece of what a region is built as; a region is the union of its pieces, and one of none
/// holds nowhere (its faces never meet, or an edge they meet in turns the other way from the one
/// its gate asks).
#[derive(Clone, Debug, PartialEq)]
pub enum Piece {
    Run(Run),
    Ring(Ring),
    Corner(Corner),
    Rolled(Rolled),
    /// **A straight run beside a seam along its edge into a face no cylinder along it** (#962: a
    /// foot standing against a drafted side by its rounded corner, the side's plane going on into
    /// the corner's cone): the section reaches across the seam all along the edge, so the piece
    /// beyond it runs the edge's whole length (`Beyond::run`, cut off where the run is) — a round's
    /// ball touching the next face everywhere, the whole of it; a flat's the edge's own run too,
    /// kept short of the seam's normal plane (`run`), the piece beyond glued to it there and held
    /// by it (#423).  Beside a seam crossing the edge aslant (#994, `piece::aslant_pieces`): a
    /// round's run short of the section where its touch crosses the seam, cut off there, and the
    /// piece beyond from that section (`Beyond::seamed`), glued to it there — or that piece alone.
    Along { run: Option<Run>, beyond: Beyond },
}

/// A section beyond a seam's normal surface (#422, model units): where an edge's face goes on
/// tangent across a seam its section reaches, and the seam is no line along the edge nor circle
/// about its axis (a boss near a plate's rounded rim; one standing through a slope near its rounded
/// edge), the edge's own piece — a ring, or a flat cut along a traced run — is kept short of the
/// seam's normal surface (its `Kept`) and this takes the rest: the section against the next face,
/// in the planes square to the edge — the meeting of the face it stands on (`face`) and the wall,
/// a ring's half-planes through its axis — fitted (`brep::spill`), glued to it on that surface.  It
/// is held by the piece it is made with (`Ring::beyond`, `Rolled::beyond`), so the join is the
/// one made there, never one found again by its geometry (#423).
/// `toward` is the way from the edge's face into the region; `chain` the next face's surface and
/// `wall` the other face's, each with the way its signed distance runs toward the piece (`sides`,
/// ±1); `seam` the seam; `section` a chamfer's flat — its legs, on the chain from the wall and on
/// the wall from the chain, and the seam's normal surface, the edge's side of it within — or a
/// round's ball (#426); and `ends`, where the leg on the edge's face crosses the seam — or where
/// the ball touches it, a round's ring a stretch glued to this at both ends.
#[derive(Clone, Debug, PartialEq)]
pub struct Beyond {
    pub face: Surf,
    pub toward: V,
    pub chain: Surf,
    pub wall: Surf,
    pub sides: [f64; 2],
    pub seam: Seam,
    pub section: Across<Surf>,
    pub ends: [V; 2],
    /// Along the whole length of a straight edge beside a seam along it (#962, `Piece::Along`):
    /// `ends` the edge's ends, and the half-spaces `n·x <= d` its run is kept within there (its
    /// `within`), past which it is carried and cut off.  None: between where the leg or the touch
    /// crosses the seam.
    pub run: Option<Vec<(V, f64)>>,
    /// Along a straight edge a seam crosses aslant (#994, `piece::across_beyond`): whether it
    /// starts at `ends[k]`'s section, where the ball's touch crosses the seam, the edge's own run
    /// taking the other side and glued to it there (`Piece::Along`'s `run`).
    pub seamed: [bool; 2],
}

/// A seam a section reaches across (model units here, the recipe's in its own): a circle or a line;
/// and what a piece beyond it is across it, a flat or a round.
pub use crate::brep::spill::{Across, Seam};

/// A ball rolled along a run of edges no line or coaxial circle carries — a pipe tee's crotch, a
/// bore's rim on a pipe's wall, a boss's root across a sloped face (model units): the ball of
/// radius `r` touching both faces, rolled from where it stands over `at` on the run, its spine
/// traced and its canal fitted (`brep::fillet::roll`) against the body as its other terms make it
/// (the stratum), where the recipe builds it.
#[derive(Clone, Debug, PartialEq)]
pub struct Rolled {
    pub at: V,
    pub r: f64,
    /// A chamfer's flat cut along the run instead (#218's 6): its legs, on the face `on` stands
    /// beside and on the other, each from the other face's surface (`brep::fillet::flat_along`).
    pub flat: Option<([f64; 2], V)>,
    /// Where its run ends (an open one's two vertices).
    pub ends: Vec<V>,
    /// The seam's normal surface a flat is kept short of, a piece beyond it taking the rest (#422).
    pub kept: Vec<Kept>,
    /// Where a round's ball crosses a seam a piece beyond takes it past (#422): the planes of its arc
    /// at either end of that stretch, each a point (the ball's centre) and its normal into the
    /// stretch; what lies on both normals' sides is cut away.
    pub wedge: Vec<(V, V)>,
    /// The section beyond that seam's normal surface, glued to this (#422): made with it, so it is
    /// joined to this run and no other kept short of the same surface (#423).
    pub beyond: Option<Beyond>,
    /// The sections of the corners standing at its ends, each a point of it, the normal toward the
    /// run, and how far the corner's cell reaches from it: what lies on the corner's side within
    /// that reach is cut from the piece, the cell taking it (#218's 7).
    pub cuts: Vec<(V, V, f64)>,
    /// Where the ball stands still past the run along another face's end at this vertex — the run
    /// stopped short of its crease's end, its ball standing within its faces no further — the part
    /// of the standing ball's piece past that end, which the run's region holds (#962,
    /// `brep::fillet::roll_beside`): `at` a point of the stretch the ball stands over.
    pub beside: Option<V>,
    /// Whether its ball may stand still (a face of its two is a cylinder or a torus as tight as it,
    /// `brep::fillet::dome`): where its run ends in a run's or a ring's section, the two are glued
    /// there, and a piece `beside` it is glued to it (#962).  Not where a face cuts across the run
    /// at an end: there the dome is carried past and cut off (`brep::fillet::dome_cut`), its section
    /// at the other end the next run's only in part, and the two are unioned (#994).
    pub stands: bool,
    /// Where its ball rolls along a whole smooth crease — round a loop, or on to where a face cuts
    /// it off (`brep::fillet::rolls_on`) — the run is its stretch of that crease's one piece, built
    /// where the region's own construction is refused (#1154 item 2, `lowered`).
    pub whole: Option<Whole>,
}

/// **A run's stretch of a whole smooth crease** (model units; the recipe's `Whole` in its own,
/// #1154 item 2): the crease's one piece kept about the box its run's edges stand in (`within`)
/// and cut at `cuts` (a point, the section's normal toward the run, its reach) where the run ends
/// but the crease goes on.  `hands` is, for each of those cuts, where a straight run going on from
/// it hands its ball over to this crease (`brep::fillet::hands_on`): where the two are cut and glued
/// instead, both taken (`assemble`); none where no straight run a section is carried along goes on.
#[derive(Clone, Debug, PartialEq)]
pub struct Whole {
    pub within: [V; 2],
    pub cuts: Vec<(V, V, f64)>,
    pub hands: Vec<Option<V>>,
}

/// What the region's section is beside its edges (or, in the meridian, beside its corner:
/// `region::meridian_corner`).
#[derive(Clone, Copy, Debug)]
pub(crate) enum Section {
    /// Beyond reach of a ball of this radius touching every face.
    Round(f64),
    /// Short of the flat through the point `la` along `a` and the point `lb` along `b`, each from
    /// the other face's surface.
    Flat { la: f64, lb: f64 },
}

impl Section {
    /// The name of the face it leaves on the body (#879): a round's ball `round`, a chamfer's
    /// `flat` — its strokes' names, which the kernel's rolled pieces and corners take too, and
    /// what a block over the body's faces lists it by (`face_name`).
    pub(crate) fn face(self) -> &'static str {
        match self { Section::Round(_) => "round", Section::Flat { .. } => "flat" }
    }

    /// Its size: a round's radius, a flat's longer leg.
    fn size(self) -> f64 {
        match self { Section::Round(r) => r, Section::Flat { la, lb } => la.max(lb) }
    }

    /// Its size, and whether it is a ball's (`BodyFaces::end_faces`).
    fn sized(self) -> super::faces::SectionSize {
        super::faces::SectionSize { size: self.size(), ball: matches!(self, Section::Round(_)) }
    }

    /// The same section, its faces named the other way round.
    fn swapped(self) -> Section {
        match self { Section::Flat { la, lb } => Section::Flat { la: lb, lb: la }, s => s }
    }
}

/// **Why a region is not built**: in the core's words, and whether what refused it showed that no
/// such shape exists (`brep::error::Kind::Impossible`; a corner tighter than the round's ball,
/// `piece::stands_within`) — else it is a shape this core could not finish, which may well exist —
/// and whether it is the face a run ends on that refuses it (`brep::fillet::PAST_END`): that face
/// stands where it does however the statements that left the others are named, so a refusal by it
/// says nothing of naming them (`cad::refused`, #1886).
#[derive(Clone, Debug, PartialEq)]
pub struct Refusal {
    pub why: String,
    pub impossible: bool,
    pub by_end: bool,
}

impl From<String> for Refusal {
    fn from(why: String) -> Refusal { Refusal { why, impossible: false, by_end: false } }
}

impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result { f.write_str(&self.why) }
}

/// Region solid `solid`'s lowering, its pieces (none where it holds nowhere): `None` where no
/// entry recognises it (it stays the field's), else what it is built as or why the entry that
/// recognised it refuses it. Remembered against its own terms (`MemoKey::lowered`) and the
/// stratum it reads, `faces::cached`'s (`Caches::lowering`): a body rounded all over has
/// hundreds of regions, each reading one body, and a key over the body's every term would walk
/// them all for each.
pub fn lowered(sk: &Sketch, solid: usize) -> Option<Result<Rc<Vec<Piece>>, Refusal>> {
    let (faces, section, body) = match on_body(sk, solid)? {
        Ok(on) => on,
        Err(e) => return Some(Err(e.into())),
    };
    let key = super::MemoKey::lowered(sk, solid, body.clone());
    // its own pieces, and where those are refused, its runs along a whole smooth crease each its
    // stretch of the crease's one piece (#1154 item 2), and that refused too, each rolled along
    // itself alone (`Rolls`) — the own refusal said where all are
    let build = || {
        crate::progress::made(crate::progress::Made::Lowered, || sk.solids[solid].name.clone());
        let spill = seams_beside(&body, &faces, section);
        let gated = |pieces: Rc<Vec<Piece>>| {
            gate(sk, solid, &pieces, &body, || beside_edges(&body, &faces, section))?;
            Ok(pieces)
        };
        let pieces = |rolls| pieces_of(sk, solid, &key, rolls)
            .unwrap_or_else(|| piece::build(&body, &faces, section, &spill, sk.units, rolls).map(Rc::new));
        let mut tried = vec![pieces(Rolls::Own)];
        let Err(why) = tried[0].clone().and_then(gated) else { return tried.remove(0) };
        for rolls in [Rolls::Whole, Rolls::Each] {
            let next = pieces(rolls);
            // (pieces refused once are refused again)
            if next.is_ok() && !tried.contains(&next) {
                if let Ok(built) = next.clone().and_then(gated) { return Ok(built) }
            }
            tried.push(next);
        }
        // (none stands: where a face hangs over the end of its edge, that is said, and not what each
        // construction of it came to)
        Err(match hung_over(sk, &body, &faces, section) {
            Some(said) if !why.impossible => said.into(),
            _ => why,
        })
    };
    Some(sk.caches.lowering.get_or(solid, key.clone(), || match &sk.caches.incremental {
        Some(cache) => cache.round(sk, solid, key.clone(), build),
        None => build(),
    }))
}

/// **How a round's runs are asked for** (`lowered`), each where the last is refused.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Rolls {
    /// Each region's own construction.
    Own,
    /// A run whose ball goes on round a whole smooth crease its stretch of that crease's one roll.
    Whole,
    /// Each run rolled along itself alone, on over a face too narrow for the ball onto the face
    /// beyond: a roof's rim beside the round under its eaves, whose one roll round the roof the
    /// arrangement refuses where the walls lean (the 3DBenchy's cabin). Last, so that the runs of
    /// one crease are all one roll where they can be: some rolled so and some alone meet a hair off.
    Each,
}

/// A region's pieces as they were last read off its body (`Caches::pieces`): the region, its own terms
/// and that body, how its runs are rolled, and the pieces or why not.
pub(crate) type ReadOff = (usize, super::MemoKey, Rolls, Result<Rc<Vec<Piece>>, Refusal>);

/// The pieces of region `solid` where `ahead` read them (`Caches::pieces`).
fn pieces_of(sk: &Sketch, solid: usize, key: &super::MemoKey, rolls: Rolls)
    -> Option<Result<Rc<Vec<Piece>>, Refusal>> {
    sk.caches.pieces.borrow().iter().find(|(o, k, w, _)| *o == solid && *w == rolls && k == key).map(|k| k.3.clone())
}

/// The faces region `solid` is recognised by, the section it is built of, and the body those faces
/// are of: `None` where no entry recognises it, an error where its body is not to be read.
fn on_body(sk: &Sketch, solid: usize)
    -> Option<Result<(Faces<'_>, Section, std::sync::Arc<super::faces::BodyFaces>), String>> {
    let SolidDef::Region { terms, .. } = &sk.solids.get(solid)?.def else { return None };
    let (faces, section) = recognise::recognised(sk, terms)?;
    Some(super::faces::cached(sk, faces.faces[0].solid as usize).map(|body| (faces, section, body)))
}

/// **A face a run ends on reaching back over a seam, said by the faces it is of** (#962): the
/// round of region `solid`'s set going on tangent across a seam between two faces of its body,
/// the face one of its runs ends on standing over the section there by `b.depth` — in the names
/// the document gives them and its unit, the seam's point the witness — and what the author can
/// do (`back_over_in`); by the point alone where the region's body is not to be read.
pub fn back_over_said(sk: &Sketch, solid: usize, b: &BackOver) -> String {
    match on_body(sk, solid) {
        Some(Ok((faces, _, body))) => {
            let rounded: Vec<usize> = faces.faces.iter().flat_map(|r| body.faces(r)).collect();
            back_over_in(sk, &body, &rounded, b)
        }
        _ => back_over_unnamed(sk, b),
    }
}

/// **A refused fill whose edge ends where one side stands out over the other**, said so (#422,
/// `BodyFaces::hangs_over`): the faces in the names the document gives them, the point the edge ends
/// at, and what the author can do.  `None` where no edge of the region ends so, or it cuts.
fn hung_over(sk: &Sketch, body: &super::faces::BodyFaces, f: &Faces, section: Section) -> Option<String> {
    if f.within {
        return None;
    }
    let groups: Vec<Vec<usize>> = f.faces.iter().map(|r| body.faces(r)).collect();
    let (at, [on, next, own, over]) = f.pairs().iter().find_map(|&[i, j]| {
        body.runs(&body.creases(&groups[i], &groups[j])).iter()
            .filter(|run| body.convex(run[0]) == Some(false)).find_map(|run| body.run_ends(run).into_iter()
                .find_map(|(p, _, vid)| Some((p, body.hangs_over(run, vid)?))))
    })?;
    let [on, next, own, over] = [on, next, own, over].map(|f| body.said(f));
    // (carried on, its edge crosses the seam: a ball rolls on over it, and a flat is not built yet)
    let (what, instead) = match section {
        Section::Round(_) => ("round", format!("Carry {own} on into the body under it, or keep it")),
        Section::Flat { .. } => ("chamfer", format!("Keep {own}")),
    };
    Some(format!("its edge ends at {}, where {on} goes on smoothly into {next} and {own} stands out over that, \
        {over} hanging clear of it: the gap between the two closes to nothing there, so the {what} has nothing \
        to end on, and none is built. {instead} clear of {next}", point_said(at, sk.units)))
}

/// `back_over_said` off `body`: the seam's two faces, those of the seam edge nearest its point
/// (`BodyFaces::seam`, the body's reading of tangent); the face reaching back, the one on `b.end`'s
/// surface nearest the point, never one of the faces the region rounds (`rounded`), which no run
/// of it ends on though one lie on that surface (a flange's underside, in the plane of the top of
/// a block it stands on); and the run's own face of the two, the one that face meets in an edge.
fn back_over_in(sk: &Sketch, body: &super::faces::BodyFaces, rounded: &[usize], b: &BackOver)
    -> String {
    let at = b.at;
    let (lo, hi) = body.bounds();
    let tol = 1e-7 * (1.0 + distance(lo, hi));
    let n = body.paths().len();
    let seams: Vec<u32> = (0..n).flat_map(|fi| body.edges_of(fi).iter().copied()).filter(|&e| body.seam(e)).collect();
    let seam = body.nearest_edge(&seams, at).filter(|&(_, _, d)| d <= tol)
        .and_then(|(e, _, _)| match *body.faces_of(e) { [f, g] => Some((f, g)), _ => None });
    let on = |fi: usize| match b.end {
        EndOf::Half(m, d) => body.plane(fi).is_some_and(|(nf, o)| norm(cross(nf, m)) <= 1e-9 && (dot(m, o) - d).abs() <= tol),
        EndOf::Solid(surf) => Surf::of(body, fi).is_some_and(|s| s.same(&surf)),
    };
    let away = |fi: usize| body.nearest_edge(body.edges_of(fi), at).map_or(f64::INFINITY, |(_, _, d)| d);
    let end = (0..n).filter(|&fi| !rounded.contains(&fi) && on(fi)).map(|fi| (fi, away(fi)))
        .min_by(|a, b| a.1.total_cmp(&b.1)).map(|(fi, _)| fi);
    let (Some((f, g)), Some(e)) = (seam, end) else { return back_over_unnamed(sk, b) };
    let (own, next) = if body.edges_between(&[e], &[g]).is_empty() { (f, g) } else { (g, f) };
    let (witness, depth) = back_over_numbers(sk, b);
    // a face the run's own face runs on into tangent, which no one moves: the run's face shorter
    // than the round reaches — a band's foot arc tapering onto the disc it stands on (#994)
    if body.smooth(&[own]).contains(&e) {
        let side = body.side(e, at).abs();
        let off = length_said(side, sk.units);
        return format!("its round goes on tangent from {} into {} across their seam at {witness}, and {} runs on \
            tangent into {}, which its run along {} ends on: the seam stands {off} off {}, nearer than the round's \
            section reaches, so {} reaches {depth} back over the section there, the round along {} ends nowhere \
            there and keeps that section whole, and the two meet in no one section: no exact construction is made \
            of that yet. A smaller round, or a longer {}, keeps {} clear of the seam",
            body.said(own), body.said(next), body.said(own), body.said(e), body.said(own), body.said(e),
            body.said(e), body.said(next), body.said(own), body.said(e));
    }
    format!("its round goes on tangent from {} into {} across their seam at {witness}, and {}, which its run \
        along {} ends on, reaches {depth} back over the section there: the round along {} ends nowhere there and \
        keeps that section whole, so the two meet in no one section, and no exact construction is made of that \
        yet. Move {} clear of the seam, or over it",
        body.said(own), body.said(next), body.said(e), body.said(own), body.said(next), body.said(e))
}

/// A point as a refusal says it: each coordinate to six figures, in the document's unit
/// (`[-30, -15, 18]mm`).
pub(super) fn point_said(p: V, units: crate::units::Units) -> String {
    let figures = |x: f64| crate::json::fmt_g(x, 6);
    format!("[{}, {}, {}]{}", figures(p[0]), figures(p[1]), figures(p[2]), units.name())
}

/// A length as a refusal says it: to two figures, in the document's unit (`0.12mm`).
fn length_said(x: f64, units: crate::units::Units) -> String {
    crate::units::Dim::LENGTH.number_text(crate::json::fmt_g(x, 2).parse().unwrap_or(x), units)
}

/// `back_over_said` where the faces are not to be named: the seam's point and the depth.
fn back_over_unnamed(sk: &Sketch, b: &BackOver) -> String {
    let (witness, depth) = back_over_numbers(sk, b);
    format!("where its round goes on tangent across a seam at {witness}, a face one of its runs ends on reaches \
        {depth} back over the section the two share: no exact construction is made of that yet; move that face \
        clear of the seam, or over it")
}

/// A back-over's seam point and depth as the document says them: the point to six figures in its
/// unit, the depth a length to two.
fn back_over_numbers(sk: &Sketch, b: &BackOver) -> (String, String) {
    let witness = point_said(b.at, sk.units);
    (witness, length_said(b.depth, sk.units))
}

/// **The face a recognised region leaves on its body, by the name its construction gives it**
/// (#879, `Section::face`) — what a block over the body's faces lists it by
/// (`faces::face_paths`), so a round over another's faces names what the body's boundary has: its
/// round or its flat, listed before its caps (`CAPS`).  `None` for a region no entry recognises.
pub fn face_name(sk: &Sketch, terms: &[crate::model::RegionTerm]) -> Option<&'static str> {
    recognise::recognised(sk, terms).map(|(_, section)| section.face())
}

/// **A recognised region's caps, by the names its construction gives them** (#962): where a
/// piece is cut off by a face it ends on with the body's material beyond, the piece's cap there —
/// on that face's surface, beside it, a face of the body: a run's prism's `far` and `near`, a
/// ring's stretch's `start` and `end`.  A fill's ends on a step's sides or a pocket's top; an
/// upright's round's foot on the plate a boss stands on.  So a round over the rounded body rounds
/// the edge a cap makes with the round (a step's side's rim round its fill, a boss's foot round
/// its upright's round), as it rounds that face's own edges.  A name the boundary has not is no
/// face of it.
pub const CAPS: [&str; 4] = ["far", "near", "start", "end"];

/// How many points along each edge `seams_beside` stands a section at (and its ends).
const SEAM_SAMPLES: usize = 32;

/// The seams a section reaches across, by the face each goes on from: each seam's edge and the
/// face going on across it.
pub(crate) type Spill = std::collections::BTreeMap<usize, Vec<(u32, usize)>>;

/// **A smooth surface the section reaches across** ([0.149], #422): the round or the flat stands
/// against a face's smooth surface (`F.smooth`), so where the face goes on tangent into another
/// across a seam running beside the edge and the section reaches across it — its footprint on the
/// face (`footprint`: a flat's leg, where a ball touches it), stood at points along the edge, lands
/// past that seam, a chamfer's leg onto a round's face — the section is against the chain of the
/// two (`chain`), and what no construction of the table builds so is refused by name
/// (`piece::spilled`).  A seam beyond the section's reach is none of it: the region's points are
/// over the face between its edge and its footprint, nearest the face's own surface.  A seam the
/// edge runs into at its end (a slot's side going on into its end's half circle) is the table's
/// own rule, a run going on into the next piece, and is none of it either.  Nor is a seam between
/// two pieces of one surface (`BodyFaces::pieces`: a plate's top in the pieces the union of its
/// operands left it, #952): the section stands against the surface, not the faces it is named by,
/// so its footprint lands past such a seam onto the same surface, and the seam it reaches is the
/// one where that surface's pieces go on into another.
fn seams_beside(body: &super::faces::BodyFaces, f: &Faces, section: Section) -> Spill {
    let groups: Vec<Vec<usize>> = f.faces.iter().map(|r| body.faces(r)).collect();
    let mut out = Spill::new();
    for (k, _) in f.faces.iter().enumerate().filter(|(_, r)| r.smooth) {
        let (own, beyond) = going_on(body, &groups[k]);
        if beyond.is_empty() {
            continue;
        }
        let creases: Vec<u32> = f.pairs().iter().filter(|p| p.contains(&k))
            .flat_map(|&[i, j]| body.creases(&groups[i], &groups[j])).collect();
        let at: Vec<u32> = creases.iter().flat_map(|&e| body.ends(e)).collect();
        let seams: Vec<u32> = body.edges_between(&own, &beyond).into_iter()
            .filter(|&s| !body.ends(s).iter().any(|v| at.contains(v))).collect();
        if seams.is_empty() {
            continue;
        }
        let mut reached: Vec<(usize, u32)> = Vec::new();
        // each face's pieces of its surface, walked once
        let mut surfaces: std::collections::BTreeMap<usize, Vec<usize>> = Default::default();
        for &e in &creases {
            let &[x, y] = body.faces_of(e) else { continue };
            // (an edge turning the other way holds nowhere: nothing of it reaches anywhere)
            if body.convex(e) != Some(f.within) {
                continue;
            }
            let (fk, fo) = if groups[k].contains(&x) { (x, y) } else { (y, x) };
            let surface = surfaces.entry(fk).or_insert_with(|| body.pieces(fk));
            for s in 0..=SEAM_SAMPLES {
                let p = body.along(e, s as f64 / SEAM_SAMPLES as f64);
                let Some(q) = footprint(body, fk, fo, p, f.within, section, k) else { continue };
                if let Some(seam) = off_pieces(body, surface, q).filter(|s| seams.contains(s)) {
                    if !reached.contains(&(fk, seam)) {
                        reached.push((fk, seam));
                    }
                }
            }
        }
        // with each seam reached, the rest of the curve it lies on (a seam in pieces is one seam
        // to the section)
        let one = |a: u32, b: u32| match (body.segment(a), body.segment(b), body.circle(a), body.circle(b)) {
            (Some([p, q]), Some([u, w]), ..) => {
                let d = normalised(sub(q, p)).unwrap_or([0.0; 3]);
                let off = |x: V| norm(crate::space::cross(sub(x, p), d));
                off(u) <= 1e-9 * (1.0 + norm(u)) && off(w) <= 1e-9 * (1.0 + norm(w))
            }
            (_, _, Some((c, n, r, _)), Some((k, m, s, _))) => distance(c, k) <= 1e-9 * (1.0 + norm(c))
                && norm(crate::space::cross(n, m)) <= 1e-9 && (r - s).abs() <= 1e-9 * (1.0 + r),
            _ => a == b,
        };
        for &(fk, r) in &reached {
            let surface = &surfaces[&fk];
            let on = |s: u32| body.faces_of(s).iter().any(|g| surface.contains(g));
            for &s in seams.iter().filter(|&&s| one(s, r) && on(s)) {
                let next = body.faces_of(s).iter().copied().find(|g| !own.contains(g));
                let entry = out.entry(fk).or_default();
                if let Some(g) = next.filter(|_| !entry.iter().any(|&(t, _)| t == s)) {
                    entry.push((s, g));
                }
            }
        }
    }
    out
}

/// **The pieces of the surfaces of `faces`** (#952, `BodyFaces::pieces`), each once, in the order
/// met (`faces` first).  A section stands against a surface, not the names of its faces: to it
/// they are one face, and a seam between two of them is none it reaches across.
pub(crate) fn own_pieces(body: &super::faces::BodyFaces, faces: &[usize]) -> Vec<usize> {
    let (mut own, mut seen) = (Vec::new(), std::collections::BTreeSet::new());
    for g in faces.iter().flat_map(|&fi| body.pieces(fi)) {
        if seen.insert(g) {
            own.push(g);
        }
    }
    own
}

/// **The faces `faces` go on into smoothly, their own surfaces aside** (#994): the pieces of each
/// one's surface (`own_pieces`), and every other face of their smooth chain
/// (`BodyFaces::smooth`) — the faces a section standing against them can come to across a seam.
/// A piece of the same surface is none of those: a flat's point or a ball's centre over it is as
/// far from the surface as from `faces`' own patch, and a plate's bottom flush with a post's,
/// each named by its own operand, is one plane to whatever stands against either.
pub(crate) fn going_on(body: &super::faces::BodyFaces, faces: &[usize]) -> (Vec<usize>, Vec<usize>) {
    let own = own_pieces(body, faces);
    let beyond = body.smooth(&own).into_iter().filter(|g| !own.contains(g)).collect();
    (own, beyond)
}

/// Where `q` (on the surface of `faces`, the pieces of one: `BodyFaces::pieces`) lies off them
/// all: the edge of theirs nearest it that is no edge between two of them (`None` where it lies on
/// one) — one face's own `off_face`.
pub(crate) fn off_pieces(body: &super::faces::BodyFaces, faces: &[usize], q: V) -> Option<u32> {
    if let [fi] = faces {
        return body.off_face(*fi, q);
    }
    if faces.iter().any(|&fi| body.off_face(fi, q).is_none()) {
        return None;
    }
    let rim: Vec<u32> = faces.iter().flat_map(|&fi| body.edges_of(fi).iter().copied())
        .filter(|&e| !body.faces_of(e).iter().all(|g| faces.contains(g))).collect();
    body.nearest_edge(&rim, q).map(|(e, ..)| e)
}

/// Where the section beside the edge of faces `fk` and `fo` at its point `p` reaches furthest
/// along `fk` (the region's `k`th face): a flat's leg, the point of `fk`'s surface its leg from
/// `fo`'s; a round's touch, where the ball `r` from both surfaces touches `fk`'s — on the region's
/// side of both (`within`), in the plane through `p` square to the edge, by Newton's steps (none
/// where they find none).
fn footprint(body: &super::faces::BodyFaces, fk: usize, fo: usize, p: V, within: bool, section: Section, k: usize)
    -> Option<V> {
    let (nk, no) = (body.normal(fk, p), body.normal(fo, p));
    let t = normalised(crate::space::cross(nk, no))?;
    let want = if within { -1.0 } else { 1.0 };
    let (into_k, into_o) = (toward(nk, within), toward(no, within));
    let size = section.size();
    let settled = |at: &[(V, f64); 3]| at.iter().all(|(_, m)| m.abs() <= 1e-12 * (size + norm(p)));
    let square = (t, dot(t, p));
    match section {
        Section::Flat { la, lb } => {
            let l = if k == 0 { la } else { lb };
            // along `fk` away from the edge, the way `fo`'s side grows toward the region
            let w = normalised(sub(into_o, scale(nk, dot(into_o, nk))))?;
            let start = add(p, scale(w, l / dot(w, into_o).max(0.1)));
            crate::roots::newton_onto::<3>(start, size, |q| {
                let (sk, gk) = body.side_grad(fk, q);
                let (so, go) = body.side_grad(fo, q);
                Some([(gk, sk), (go, so - want * l), (square.0, dot(square.0, q) - square.1)])
            }, settled)
        }
        Section::Round(r) => {
            let start = crate::brep::fillet::across(p, [into_k, into_o], r);
            let c = crate::roots::newton_onto::<3>(start, size, |c| {
                let (sk, gk) = body.side_grad(fk, c);
                let (so, go) = body.side_grad(fo, c);
                Some([(gk, sk - want * r), (go, so - want * r), (square.0, dot(square.0, c) - square.1)])
            }, settled)?;
            let (sk, gk) = body.side_grad(fk, c);
            Some(sub(c, scale(gk, sk)))
        }
    }
}

/// Where the gate reads the region beside each edge it rounds or cuts (`gate`): points of the edge
/// — a quarter, a half and three quarters along it, and a fiftieth from each end, where a run's
/// ball may be stopped short by a face its own goes on into (#962) — each with the ways across the
/// section from it toward the region, the first the bisector of its two faces, then five from along
/// one face to along the other; and the section's size.
fn beside_edges(body: &super::faces::BodyFaces, f: &Faces, section: Section) -> Vec<(V, Vec<V>, f64)> {
    let size = match section { Section::Round(r) => r, Section::Flat { la, lb } => la.min(lb) };
    let groups: Vec<Vec<usize>> = f.faces.iter().map(|r| body.faces(r)).collect();
    let mut out = Vec::new();
    for &[i, j] in f.pairs() {
        for e in body.creases(&groups[i], &groups[j]) {
            let &[fa, fb] = body.faces_of(e) else { continue };
            if body.convex(e) != Some(f.within) {
                continue;
            }
            for s in [0.02, 0.25, 0.5, 0.75, 0.98] {
                let p = body.along(e, s);
                let (ta, tb) = (toward(body.normal(fa, p), f.within), toward(body.normal(fb, p), f.within));
                let Some(w) = normalised(add(ta, tb)) else {
                    continue;
                };
                // along each face, square to the edge, into the region
                let (Some(da), Some(db)) = (normalised(sub(tb, scale(ta, dot(ta, tb)))),
                    normalised(sub(ta, scale(tb, dot(ta, tb))))) else { continue };
                let mut ways = vec![w];
                ways.extend([0.1, 0.3, 0.5, 0.7, 0.9].into_iter().filter_map(|s| normalised(add(scale(da, 1.0 - s), scale(db, s)))));
                out.push((p, ways, size));
            }
        }
    }
    out
}

/// **The gate**: a lowering stands only where the region's own field agrees with it — every probe
/// a little inside the built boundary material by the field, every one a little outside not
/// (`agreement`, sampled by area), and what the field reads `beside` each edge held: just inside
/// the corner, and just past where the pieces' boundary crosses the bisector, along each edge and
/// near both its ends (a prism's faces meshed in strips the length of the edge put no probe of
/// the agreement's there, and a run whose ball the next face stops short of its end built the
/// section on to the end unseen, #962); one holding nowhere, only where the field reads it empty
/// too.
fn gate(sk: &Sketch, solid: usize, pieces: &[Piece], body: &std::sync::Arc<super::faces::BodyFaces>,
    beside: impl FnOnce() -> Vec<(V, Vec<V>, f64)>) -> Result<(), Refusal> {
    if pieces.is_empty() {
        let empty = matches!(super::region::form(sk, solid), Ok(super::region::Form::General(f)) if f.is_empty());
        return if empty { Ok(()) } else {
            Err("the field reads material where the faces it reads say there is none".to_string().into())
        };
    }
    let field = super::MaterialField::read(sk, solid, super::cad::AXIS_TOLERANCE)?;
    let built = gated(sk, solid, pieces, body)?;
    let ((b, mesh), mm) = (built.made.as_ref().map_err(Clone::clone)?, built.mm);
    // no piece left out: what the field reads of the region just inside each edge, the pieces
    // hold (a probe of the boundary built sees nothing of a piece never built)
    let located = crate::brep::query::Located::new(b, 1e-9 * b.size().max(f64::MIN_POSITIVE));
    use crate::brep::query::Place;
    let place = |p: V| located.solid_place(if mm.is_some() { body.q(p) } else { p });
    // the agreement's own offset (model units)
    let offset = 2e-3 * b.size().max(f64::MIN_POSITIVE) / mm.unwrap_or(1.0);
    let leaves_out = |p: V| format!("its exact construction leaves out what the field reads beside its edge at \
        [{:.6}, {:.6}, {:.6}]", p[0], p[1], p[2]);
    // (each edge's points read on every core, and what the first of them says said)
    let found = crate::par::map(&beside(), |&(e, ref ways, size)| -> Result<(), String> {
        let p = add(e, scale(ways[0], 0.1 * size));
        if field.side(p) < -1e-6 * (1.0 + norm(p)) && place(p) == Place::Out {
            return Err(leaves_out(p));
        }
        // where the pieces' boundary crosses each way across, and a step past it: no material there
        for &w in ways {
            let (mut inside, mut outside) = (0.02 * size, 4.0 * size);
            if place(add(e, scale(w, inside))) != Place::In || place(add(e, scale(w, outside))) != Place::Out {
                continue;
            }
            // (one ray from the point in, the last it crosses before the point out, where it reads
            // the boundary; else halved to a thousandth of the step past it: the probe stands beyond
            // the crossing either way)
            let from = add(e, scale(w, inside));
            let (at, to) = if mm.is_some() { (body.q(from), body.q(add(e, scale(w, outside)))) } else { (from, add(e, scale(w, outside))) };
            let reach = norm(sub(to, at));
            match located.last_crossed(at, scale(sub(to, at), 1.0 / reach), reach) {
                Some(t) => outside = inside + (outside - inside) * t / reach,
                None => for _ in 0..48 {
                    if outside - inside <= 1e-3 * offset {
                        break;
                    }
                    let mid = 0.5 * (inside + outside);
                    if place(add(e, scale(w, mid))) == Place::Out { outside = mid } else { inside = mid }
                },
            }
            let q = add(e, scale(w, outside + offset));
            if field.side(q) < -0.25 * offset {
                return Err(leaves_out(q));
            }
        }
        Ok(())
    });
    found.into_iter().collect::<Result<(), String>>()?;
    let back = |p: V| body.back(p);
    let back = mm.map(|mm| (&back as &dyn Fn(V) -> V, mm));
    Ok(super::agreement::gate_meshed(&field, b, mesh, back, "its exact construction disagrees with the field")?)
}

/// **A gate's construction** (`gated`): the pieces' boundary — in model units, or a rolled one
/// rolled against the stratum in millimetres (`mm` of them a model unit) — and its mesh as the
/// gate probes it, or why the kernel refuses it, with what it was built from: the node's text up to its order (`canonical`)
/// and the stratum a rolled one rolls against.
#[derive(Debug)]
pub(crate) struct Gated {
    key: String,
    stratum: Option<std::sync::Arc<super::faces::BodyFaces>>,
    made: Result<(crate::brep::topo::Brep, crate::brep::mesh::Mesh), Refusal>,
    mm: Option<f64>,
}

/// A lowered node's text up to the order it lists things in: its pieces, its corners (each's
/// faces sorted), its rolled runs, and its joins, each as the pair of what it joins — every item
/// said by its `Debug` text, which writes each number so it reads back exactly.
fn canonical(node: &crate::brep::recipe::Lowered) -> String {
    let said = |x: &dyn std::fmt::Debug| format!("{x:?}");
    let corner = |c: &crate::brep::recipe::Corner| {
        let mut faces: Vec<String> = c.faces.iter().map(|f| said(f)).collect();
        faces.sort();
        format!("{:?} {:?} {:?} {faces:?}", c.vertex, c.centre, c.radius)
    };
    // in the order joins count them: runs and rings, then corners, then rolled runs, then the
    // pieces beyond a seam's normal surface
    let each: Vec<String> = node.pieces.iter().map(|p| said(p)).chain(node.corners.iter().map(corner))
        .chain(node.rolled.iter().map(|r| said(r))).chain(node.beyond.iter().map(|b| said(b))).collect();
    let mut joins: Vec<[&str; 2]> = node.joins.iter().map(|j| {
        let mut pair = j.map(|k| each.get(k).map_or("", String::as_str));
        pair.sort();
        pair
    }).collect();
    joins.sort();
    let mut sorted: Vec<&str> = each.iter().map(String::as_str).collect();
    sorted.sort();
    format!("{sorted:?} {joins:?} {:?}", node.stratum)
}

/// How many constructions `Caches::gated` keeps, the latest asked: enough for the orders of a
/// corner of nine faces, met among nine distinct constructions.  `std.rounds`' words state each edge
/// and corner once (#415); this is for the words that do not — a document's own written without
/// `symmetric`, a round over faces drawn `in` a plane or riding a frame.
const GATED: usize = 32;

/// How many constructions are built together (`ahead`): half of what is kept, so that those made as
/// they are asked beside them (a refused run's whole crease) leave each there to be found.
pub(crate) const TOGETHER: usize = GATED / 2;

/// The pieces' boundary and its mesh, remembered against the recipe node they are built from up
/// to its order (`canonical`; and the stratum a rolled one rolls against, by identity), the
/// latest few (`Caches::gated`): a round over every edge of a body is a region for each order of
/// the faces it names, so `Corner(a, b, c)` and `Corner(b, a, c)` lower to the same pieces
/// listed in another order — one point set, built and meshed once and held to each region's own
/// field.
fn gated(sk: &Sketch, solid: usize, pieces: &[Piece], body: &std::sync::Arc<super::faces::BodyFaces>)
    -> Result<Rc<Gated>, String> {
    let making = making(sk, solid, pieces, body)?;
    match making.found(sk) {
        Some(found) => Ok(found),
        None => Ok(remember(sk, making.make())),
    }
}

/// A gate's construction (`Gated`) not yet made: what it is known by, and the node it is built from.
struct Making {
    key: String,
    stratum: Option<std::sync::Arc<super::faces::BodyFaces>>,
    node: crate::brep::recipe::Node,
    mm: Option<f64>,
}

/// The construction `pieces` of region `solid` over `body` are gated by, its node written.
fn making(sk: &Sketch, solid: usize, pieces: &[Piece], body: &std::sync::Arc<super::faces::BodyFaces>)
    -> Result<Making, String> {
    use crate::brep::recipe::Writer;
    let rolled = pieces.iter().any(|p| matches!(p, Piece::Rolled(_)));
    // the pieces' boundary in model units; a rolled one in the stratum's own frame (millimetres
    // about its origin), as the recipe builds it — the lowered node, rolled against the stratum
    // standing in its built set — and brought back
    let (_, by, origin) = body.brep();
    let (writer, mm) =
        if rolled { (Writer::about(by, scale(origin, by)), Some(by)) } else { (Writer::world(1.0), None) };
    let assembly = assemble(pieces);
    if let Some(b) = &assembly.across {
        return Err(back_over_said(sk, solid, b));
    }
    let mut lowered = assembly.node(&writer)?;
    if rolled {
        lowered.stratum = Some(crate::brep::recipe::Body { stock: 0, ..Default::default() });
    }
    let key = canonical(&lowered);
    Ok(Making { key, stratum: rolled.then(|| body.clone()), node: crate::brep::recipe::Node::Lowered(lowered), mm })
}

impl Making {
    /// Whether `other` builds the same construction.
    fn same(&self, key: &str, stratum: &Option<std::sync::Arc<super::faces::BodyFaces>>) -> bool {
        let at = |s: &Option<std::sync::Arc<super::faces::BodyFaces>>| s.as_ref().map(std::sync::Arc::as_ptr);
        self.key == key && at(&self.stratum) == at(stratum)
    }

    /// The construction where it is remembered, then the latest asked.
    fn found(&self, sk: &Sketch) -> Option<Rc<Gated>> {
        let mut cache = sk.caches.gated.borrow_mut();
        let k = cache.iter().position(|g| self.same(&g.key, &g.stratum))?;
        let found = cache.remove(k);
        cache.push(found.clone());
        Some(found)
    }

    /// What it is built to: the body's own floor, where it is rolled against one.
    fn floor(&self) -> f64 {
        self.stratum.as_ref().map_or(0.0, |b| { let (_, mm, origin) = b.brep(); super::exact::floor(origin, mm) })
    }

    /// What the kernel says, a place it names said where the drawing has it: a round against a body
    /// is written about the body's own origin, and a place read there is nowhere the reader knows.
    fn placed(&self, e: crate::brep::KernelError) -> Refusal {
        let impossible = e.kind == crate::brep::error::Kind::Impossible;
        let by_end = e.phase == Some(crate::brep::fillet::PAST_END);
        let why = match (&self.stratum, &e.witness) {
            (Some(b), Some(crate::brep::error::Witness::Point(p))) => {
                let (_, mm, _) = b.brep();
                // (in millimetres, as the kernel's lengths beside it are)
                e.msg.replace(&format!("{p:.4?}"), &format!("{:.4?}", b.back(*p).map(|x| x * mm)))
            }
            _ => e.msg,
        };
        Refusal { why, impossible, by_end }
    }

    /// It built and meshed: of the drawing it reads nothing but what it holds.
    fn make(&self) -> Gated {
        // (a copy of the body, which keeps with it what every region of it gates against reads once:
        // the body on its nets, the balls rolled along its creases, `Brep::kept_of`)
        let built: std::collections::BTreeMap<_, _> =
            self.stratum.iter().map(|b| (0, b.brep().0.clone())).collect();
        let made = crate::brep::recipe::node_named(&self.node, &built, &Default::default(), self.floor())
            .map_err(|e| self.placed(e))
            .and_then(|brep| Ok(super::agreement::gate_mesh(&brep).map(|mesh| (brep, mesh))?));
        Gated { key: self.key.clone(), stratum: self.stratum.clone(), made, mm: self.mm }
    }
}

/// `built` remembered, the oldest forgotten where there are `GATED` of them.
fn remember(sk: &Sketch, built: Gated) -> Rc<Gated> {
    let built = Rc::new(built);
    let mut cache = sk.caches.gated.borrow_mut();
    if cache.len() >= GATED {
        cache.remove(0);
    }
    cache.push(built.clone());
    built
}

/// **The constructions regions `of` are gated by, built together, one to a core**: each made from
/// its own node and the body it is on, so none waits for another; then, where a region's own pieces
/// are refused, its runs' whole creases, as `lowered` tries them.  The pieces themselves are read off
/// the body so too, and kept for `lowered` to find (`pieces_of`).  What is asked of each finds it
/// remembered, so no more than `TOGETHER` at a time; one already lowered, or that this makes
/// nothing of, is left to be asked.
pub(crate) fn ahead(sk: &Sketch, of: &[u32]) {
    let mut open = Vec::new();
    for &o in of.iter().take(TOGETHER) {
        let o = o as usize;
        let general = matches!(super::region::form(sk, o), Ok(super::region::Form::General(_)));
        if !general || super::carried::built(sk, o).is_some() {
            continue;
        }
        let Some(Ok((faces, section, body))) = on_body(sk, o) else { continue };
        let key = super::MemoKey::lowered(sk, o, body.clone());
        if sk.caches.lowering.get(o, &key).is_some() {
            continue;
        }
        match sk.caches.incremental.as_ref().and_then(|c| c.round_kept(sk, o, &key)) {
            Some(kept) => sk.caches.lowering.put(o, key, Ok(kept)),
            None => {
                let spill = seams_beside(&body, &faces, section);
                open.push((o, key, faces, section, body, spill));
            }
        }
    }
    for rolls in [Rolls::Own, Rolls::Whole] {
        let mut makings: Vec<Making> = Vec::new();
        let units = sk.units;
        let read = crate::par::map(&open, |(_, _, faces, section, body, spill)|
            piece::build(body, faces, *section, spill, units, rolls));
        let mut read = read.into_iter();
        open.retain(|(o, key, _, _, body, _)| {
            let pieces = read.next().expect("as many as are open").map(Rc::new);
            {
                let mut kept = sk.caches.pieces.borrow_mut();
                if kept.len() >= GATED {
                    drop(kept.remove(0));
                }
                kept.push((*o, key.clone(), rolls, pieces.clone()));
            }
            let Ok(pieces) = pieces else { return true };
            if pieces.is_empty() {
                return false;
            }
            let Ok(m) = making(sk, *o, &pieces, body) else { return true };
            match m.found(sk) {
                Some(g) => return g.made.is_err(),
                None if !makings.iter().any(|n| n.same(&m.key, &m.stratum)) => makings.push(m),
                None => {}
            }
            true
        });
        // (the creases first, each once: runs of one, built together, would each roll it)
        for (k, m) in makings.iter().enumerate() {
            let Some(b) = &m.stratum else { continue };
            let on = |n: &Making| n.stratum.as_ref().is_some_and(|x| std::sync::Arc::ptr_eq(x, b));
            if makings[..k].iter().any(on) {
                continue;
            }
            let nodes: Vec<_> = makings[k..].iter().filter(|n| on(n)).map(|n| &n.node).collect();
            crate::brep::recipe::creases_rolled(&nodes, b.brep().0, m.floor());
        }
        for built in crate::par::map(&makings, Making::make) {
            remember(sk, built);
        }
    }
}

// Portable, already validated lowerings. The stroke label is a closed vocabulary.
// Leave any extension to the normal builder until its names have a representation.
impl crate::archive::Wire for (Stroke, &'static str) {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> {
        self.0.put(out)?;
        out.push(match self.1 { "a" => 0, "b" => 1, "round" => 2, "flat" => 3, _ => return None });
        Some(())
    }

    fn get(r: &mut crate::archive::Reader<'_>) -> Option<Self> {
        Some((r.read()?, *["a", "b", "round", "flat"].get(r.read::<u8>()? as usize)?))
    }
    crate::whole!();
}

crate::choice!(Piece { Run(a), Ring(a), Corner(a), Rolled(a), Along { run, beyond } });
crate::choice!(Stroke { Line { from, to }, Arc { centre, radius, x, angles }, Conic { a, m, b, w } });
crate::choice!(Surf { Plane { origin, normal }, Cylinder { origin, axis, radius },
    Cone { origin, axis, radius, half }, Sphere { centre, radius }, Torus { origin, axis, big, tube } });
crate::choice!(Across<Surf> { Flat { legs, split }, Round { radius } });
crate::choice!(Seam { Circle(a, b, r), Line(a, b) });
crate::record!(Run { origin, along, edge, span, strokes, within, kept, flush });
crate::record!(Kept { face, inside });
crate::record!(Corner { vertex, centre, r, faces, sections });
crate::record!(Ring { section, axis_origin, axis, angle, beyond });
crate::record!(Beyond { face, toward, chain, wall, sides, seam, section, ends, run, seamed });
crate::record!(Rolled { at, r, flat, ends, kept, wedge, beyond, cuts, beside, stands, whole });
crate::record!(Whole { within, cuts, hands });
