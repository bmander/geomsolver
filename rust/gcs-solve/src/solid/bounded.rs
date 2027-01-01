//! **A region in general position, built exactly** (#238): a region solid whose terms share no
//! axis (`region::in_general`), each a ball, a cylinder, a cone narrower than square, a
//! half-space or a join of sets read as the hull of finitely many points ([0.212],
//! `solid::joined`: the kernel's hull of them), is the common of the primitives its terms bound —
//! each one the region keeps within taken in common, each one it keeps outside taken away — every
//! primitive bounded past the box
//! the region lies in (`RegionField::support`), so nothing but its terms' own surfaces reaches the
//! material: Steinmetz's bicylinder, two cylinders crossing.  The recipe's `region` node; held to
//! the region read point by point before it stands (`gate`), as the lowering table's pieces are.
//!
//! **A body's faces' sides** (an edit said as a set, `p in block.near.side`): a term of a face is
//! the solid its surface bounds read whole (`faces::BodyFaces::level`) — a plane's half-space, a
//! cylinder, a ball, a cone or a torus, grown or shrunk by the term's number — kept within where
//! the material is within the surface, taken away where it is outside: what deleting a face
//! leaves, the faces round it run on along their own surfaces until they meet.  Only where the
//! lowering table builds none of it, after it (`region::route`).
//!
//! **A drawn face's prism** (`p in sec` of a face, #1056): the face slid along its normal, as far
//! as the region's box reaches either way, so what ends the prism is whatever the region's other
//! terms say does: a plane at each end that leans to the section, and no length stated.
//! Any other term (a sum of measurements, an offset) leaves the region the field's.
use crate::brep::build::{ball_section, disc, square, Profile, ProfileEdge};
use crate::brep::geom::Frame;
use crate::brep::recipe::Writer;
use crate::brep::recipe::{Endless, Kept, Node, Use};
use crate::model::{RegionShape, Sketch, SolidDef};
use crate::space::{add, dot, norm, scale, sub};
use crate::vocab::Cmp;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::rc::Rc;

#[allow(unused_imports)]
use crate::fmath::Det;

type V = [f64; 3];

/// A region in general position as its terms' primitives, in the order they are combined: first
/// those it keeps within, then those it keeps outside.
#[derive(Clone, Debug)]
pub struct Bounded {
    pieces: Vec<Piece>,
}

/// One term's primitive: what it is, whether the region lies within it (taken in common) or
/// outside it (taken away), and the set the term came from — what the faces it makes are called.
#[derive(Clone, Debug)]
struct Piece {
    keep: bool,
    shape: Shape,
    name: String,
}

#[derive(Clone, Debug)]
enum Shape {
    /// The ball of radius `r` about `c`.
    Ball { c: V, r: f64 },
    /// The cylinder of radius `r` about the line through `a` along `d` (unit), `reach` along it
    /// either way from `a`.
    Cylinder { a: V, d: V, r: f64, reach: f64 },
    /// The cone with its apex at `a`, opening along `d` (unit) `half` off it, `reach` long.
    Cone { a: V, d: V, half: f64, reach: f64 },
    /// The half-space `n · (x − o) ≤ 0` (`n` unit) as a block standing on its plane, `reach` from
    /// `o` across it either way and `reach` deep.
    Half { o: V, n: V, reach: f64 },
    /// The hull of `corners` ([0.212]): a join of sets, read as the hull of finitely many points.
    Hull { corners: Vec<V> },
    /// The half-space `n · (x − o) ≤ 0` (`n` unit) kept in common with a body (#953,
    /// `defined::kept_half`): the block standing on its plane over the box of the body's material,
    /// which whoever writes the node gives it (`Node::Half`).
    Kept { o: V, n: V },
    /// A cylinder, a cone, grown or not, or all of space kept in common with a body (#1870, #1896,
    /// `defined::kept_endless`; model units): ended past the box of the body's material, given it
    /// alike (`Node::Endless`).
    Endless(Endless),
    /// The solid torus about the line through `c` along `d` (unit): the tube of radius `r` about
    /// the circle of radius `big` about that line.
    Torus { c: V, d: V, big: f64, r: f64 },
    /// The prism over the drawn face `face` (#1056): its section between the ordinates `from` and
    /// `to` along its normal, from its own plane.
    Prism { face: u32, from: f64, to: f64 },
    /// A region of its own, its pieces kept within or taken away: a set a term is outside of.
    Region(Vec<Piece>),
}

impl Bounded {
    /// The recipe's node, written by `w`: `region`, its `pieces` each a `revolve` or a `prism` with
    /// `keep` beside it.  `material` is what of the solids written before it a half-space kept with a
    /// body is bounded by (`cad::ended_by`): the walk's own, since a term of the body lowered to nothing (a convex
    /// edge's fill) is written nowhere (#1869).  Nothing else reads it.
    pub fn node(&self, sk: &Sketch, w: &Writer, material: &[Use]) -> Result<Node, String> {
        region_node(sk, &self.pieces, w, material)
    }
}

/// The recipe's `region` node of `pieces`, written by `w`: each a `revolve`, a `prism`, a `hull`
/// or a `region` of its own, with `keep` beside it.
fn region_node(sk: &Sketch, pieces: &[Piece], w: &Writer, material: &[Use]) -> Result<Node, String> {
    {
        let scale_by = w.scale;
        let mm = |p: V| p.map(|x| x * scale_by);
        let pieces = pieces.iter().map(|piece| {
            // each edge named by the term's set
            let profile = |p: Profile| {
                let names = vec![vec![piece.name.clone(); p.loops[0].len()]];
                Profile { names, ..p }.section(w)
            };
            let node = match piece.shape {
                Shape::Hull { ref corners } =>
                    Node::Hull { points: corners.iter().map(|&c| mm(c)).collect(), face: piece.name.clone() },
                Shape::Ball { c, r } => {
                    // a half disc turned once about a line through the centre
                    let f = Frame::about(c, [0.0, 0.0, 1.0]);
                    Node::Revolve { profile: profile(ball_section(&f, r))?, origin: w.line_origin(mm(c), f.y), axis: f.y,
                        angle: TAU }
                }
                Shape::Cylinder { a, d, r, reach } => {
                    Node::Prism { profile: profile(disc(a, d, r))?, from: -reach * scale_by, to: reach * scale_by, draft: None }
                }
                Shape::Cone { a, d, half, reach } => {
                    // the triangle from the apex to the rim and back along the axis, turned once
                    let f = Frame::about(a, d);
                    let tip = add(a, scale(d, reach));
                    let rim = add(tip, scale(f.x, reach * half.dtan()));
                    let edges = vec![ProfileEdge::Line { a, b: rim }, ProfileEdge::Line { a: rim, b: tip },
                                     ProfileEdge::Line { a: tip, b: a }];
                    let section = Profile { origin: a, normal: f.y, loops: vec![edges], names: Vec::new() };
                    Node::Revolve { profile: profile(section)?, origin: w.line_origin(mm(a), d), axis: d, angle: TAU }
                }
                Shape::Half { o, n, reach } => half_space(w, o, scale(n, -1.0), reach, &piece.name)?,
                Shape::Kept { o, n } => Node::Half { origin: w.plane_origin(mm(o), n), keep: scale(n, -1.0),
                    uses: material.to_vec(), face: piece.name.clone() },
                Shape::Endless(set) => {
                    let set = match set {
                        Endless::Cylinder { origin, axis, radius } =>
                            Endless::Cylinder { origin: w.line_origin(mm(origin), axis), axis, radius: radius * scale_by },
                        Endless::Cone { apex, axis, half } => Endless::Cone { apex: w.point(apex), axis, half },
                        Endless::ConeGrown { apex, axis, half, by } =>
                            Endless::ConeGrown { apex: w.point(apex), axis, half, by: by * scale_by },
                        Endless::Space => Endless::Space,
                    };
                    Node::Endless { set, uses: material.to_vec(), face: piece.name.clone() }
                }
                Shape::Region(ref inner) => region_node(sk, inner, w, material)?,
                // its sides named by the face's edges, as a prism's are; one with no name, by the set
                Shape::Prism { face, from, to } => {
                    let mut profile = super::cad::profile(sk, face as usize, w)?;
                    for e in profile.loops.iter_mut().flatten().filter(|e| e.name.is_empty()) {
                        e.name = piece.name.clone();
                    }
                    Node::Prism { profile, from: from * scale_by, to: to * scale_by, draft: None }
                }
                Shape::Torus { c, d, big, r } => {
                    // the tube's circle, in a plane through the line, turned once about it
                    let f = Frame::about(c, d);
                    let section = disc(add(c, scale(f.x, big)), f.y, r);
                    Node::Revolve { profile: profile(section)?, origin: w.line_origin(mm(c), d), axis: d, angle: TAU }
                }
            };
            // a half-space's plane is its block's cap, which no edge names
            let half = matches!(piece.shape, Shape::Half { .. }) && !piece.name.is_empty();
            Ok(Kept { node, keep: piece.keep, face: half.then(|| piece.name.clone()) })
        }).collect::<Result<Vec<_>, String>>()?;
        Ok(Node::Region(pieces))
    }
}

/// The block a half-space is kept within, written by `w`: the square on the plane through `o`,
/// `reach` from it either way along the plane, swept `reach` along the unit `keep` into the
/// half-space (model units), its sides named `name`.
fn half_space(w: &Writer, o: V, keep: V, reach: f64, name: &str) -> Result<Node, String> {
    let p = square(o, keep, reach);
    let profile = Profile { names: vec![vec![name.to_string(); p.loops[0].len()]], ..p }.section(w)?;
    Ok(Node::Prism { profile, from: 0.0, to: reach * w.scale, draft: None })
}

/// Region solid `solid` built as the common of its terms, where it is read in general position
/// and every term is one this construction makes (`None` otherwise): the construction, or why it
/// stands not — its gate refused it, or it holds nowhere.  Remembered against `solid::reads`
/// (`Caches::bounded`).
pub fn built(sk: &Sketch, solid: usize) -> Option<Result<Rc<Bounded>, String>> {
    let SolidDef::Region { .. } = &sk.solids.get(solid)?.def else { return None };
    sk.caches.bounded.get_or(solid, super::MemoKey::of(sk, solid), || {
        if super::defined::kept_endless(sk, solid) {
            return Some(kept(sk, solid).map(Rc::new));
        }
        construction(sk, solid).map(|b| b.and_then(|b| {
            gate(sk, solid, &b)?;
            Ok(Rc::new(b))
        }))
    })
}

/// **A set kept in common with a body, ended by it** (#953, #1870, `defined::kept_endless`): each
/// term the primitive it bounds, run past the material of the bodies the set is kept with — a
/// half-space's block on its plane, a cylinder, a cone; a ball whole — kept within, or taken away
/// where the set is outside it, from all of space where it is within nothing.  A cone's or a
/// half-space's offset (`RegionTerm::grow`) is its own primitive too (`cone_grown`).  Exact by
/// construction, so no gate reads it (each is its set wherever the material reaches).
fn kept(sk: &Sketch, solid: usize) -> Result<Bounded, String> {
    use crate::solid::field::region::Measure;
    let SolidDef::Region { terms, .. } = &sk.solids[solid].def else {
        return Err("no region".into());
    };
    let name = &sk.solids[solid].name;
    let (mut keeps, mut cuts) = (Vec::new(), Vec::new());
    for t in terms {
        let crate::model::OffsetBy { lo, first, grow } = t.stood(sk).map_err(|e| format!("`{name}`: {e}"))?;
        let Ok(Some(measure)) = super::region::measure_at(sk, &t.shape, lo, first) else {
            return Err(format!("`{name}`: a term that is no half-space, ball, cylinder or cone"));
        };
        // each `(within, number)`: the points at most the number, or at least it
        let sides: Vec<(bool, f64)> = match t.cmp {
            Cmp::Le => vec![(true, lo)],
            Cmp::Ge => vec![(false, lo)],
            Cmp::In => vec![(true, t.hi.unwrap_or(lo)), (false, lo)],
        };
        for (within, v) in sides {
            // the primitive, and whether the set is within it
            let (within, shape) = match measure {
                Measure::Ordinate { o, n } => {
                    let len = norm(n);
                    if !(len > 0.0) {
                        return Err(format!("`{name}`: a half-space of no direction"));
                    }
                    // `n · x ≤ e`, or `≥ e` turned round
                    let (n, e) = (scale(n, 1.0 / len), (dot(n, o) + v) / len + grow);
                    let (n, e) = if within { (n, e) } else { (scale(n, -1.0), -e) };
                    (true, Shape::Kept { o: scale(n, e), n })
                }
                // within nothing holds nowhere; outside nothing, everywhere
                _ if v <= 0.0 => {
                    if grow != 0.0 { return Err(no_width(name)) }
                    if within { return Err(format!("`{name}` holds nowhere")) }
                    continue;
                }
                Measure::Point(c) => (within, Shape::Ball { c, r: v }),
                Measure::Line { a, d } => (within, Shape::Endless(Endless::Cylinder { origin: a, axis: d, radius: v })),
                // no way leans more than half a turn off the axis, and what is left out is a line
                Measure::Cone { .. } if v >= PI => {
                    if grow != 0.0 { return Err(no_width(name)) }
                    if !within { return Err(format!("`{name}` holds nowhere")) }
                    continue;
                }
                Measure::Cone { a, d } if (v - FRAC_PI_2).abs() <= 1e-9 => {
                    let n = if within { scale(d, -1.0) } else { d };
                    (true, Shape::Kept { o: sub(a, scale(d, grow)), n })
                }
                // wider than square: all but the cone the other way, shrunk as this one grows
                Measure::Cone { a, d } if v > FRAC_PI_2 =>
                    (!within, Shape::Endless(cone_grown(a, scale(d, -1.0), PI - v, -grow))),
                Measure::Cone { a, d } => (within, Shape::Endless(cone_grown(a, d, v, grow))),
                Measure::Signed(_) => return Err(format!("`{name}`: a term read point by point")),
            };
            let pieces = if within { &mut keeps } else { &mut cuts };
            pieces.push(Piece { keep: within, shape, name: t.name.clone() });
        }
    }
    if keeps.is_empty() {
        keeps.push(Piece { keep: true, shape: Shape::Endless(Endless::Space), name: name.to_string() });
    }
    keeps.extend(cuts);
    Ok(Bounded { pieces: keeps })
}

/// Why a cone of no width, or all of space but one, is not offset (as `region::meridian` says it).
fn no_width(name: &str) -> String {
    format!("`{name}`: a cone of no width, which has no offset")
}

/// The points at most `g` outside the cone opening `half` (less than square) off the unit `d` from
/// `a` (§6.21, F4, #1896): shrunk (`g < 0`), the cone alone whose apex stands `-g / sin half` along;
/// grown, the one whose apex stands `g / sin half` back, rounded by the ball of `g` about `a`.
fn cone_grown(a: V, d: V, half: f64, g: f64) -> Endless {
    if g > 0.0 {
        Endless::ConeGrown { apex: a, axis: d, half, by: g }
    } else {
        Endless::Cone { apex: sub(a, scale(d, g / half.dsin())), axis: d, half }
    }
}

/// The pieces of region solid `solid`, or `None` where it is not read in general position or a
/// term is none this construction makes.
fn construction(sk: &Sketch, solid: usize) -> Option<Result<Bounded, String>> {
    let SolidDef::Region { terms, .. } = &sk.solids[solid].def else { return None };
    // only a term of these shapes, at a stated number with no offset
    let made = |shape: &RegionShape| matches!(shape, RegionShape::Ball { .. } | RegionShape::Cylinder { .. }
        | RegionShape::Cone { .. } | RegionShape::Plane { .. } | RegionShape::Join { .. }
        | RegionShape::FaceSide { .. } | RegionShape::Outside { .. } | RegionShape::Section { .. });
    if !terms.iter().all(|t| made(&t.shape) && t.grow.is_none()) {
        return None;
    }
    let field = match super::region::in_general_position(sk, solid)? {
        Ok(f) => f,
        Err(e) => return Some(Err(e)),
    };
    let name = &sk.solids[solid].name;
    let mut read = Vec::new();
    // where no planes close a region over a body's faces, the box of the bodies it reads grown by
    // its own size: a region reaching past it is cut off there, so the gate refuses it
    let support = match field.support() {
        Some(b) => b,
        None => match bodies_box(sk, terms, &mut read)? {
            Ok(b) => b,
            Err(e) => return Some(Err(format!("`{name}`: {e}"))),
        },
    };
    // the box's middle and how far its corners stand from it
    let middle: V = std::array::from_fn(|k| (support[k][0] + support[k][1]) / 2.0);
    let h = 0.5 * norm(std::array::from_fn(|k| support[k][1] - support[k][0])).max(f64::MIN_POSITIVE);
    let (mut keeps, cuts) = match gather(sk, name, terms, middle, h, &mut read)? {
        Ok(k) => k,
        Err(e) => return Some(Err(e)),
    };
    if keeps.is_empty() {
        // only taken away (a union, `p in a or p in b`): from a block holding the box
        if cuts.is_empty() {
            return Some(Err(format!("`{name}` keeps within no term, which this construction needs")));
        }
        keeps.push(Piece { keep: true, shape: holding(middle, h), name: name.to_string() });
    }
    keeps.extend(cuts);
    Some(Ok(Bounded { pieces: keeps }))
}

/// A block holding the box about `middle` whose corners stand `h` from it, and more: the
/// half-space under the plane `2h` over the middle, bounded as every half-space is.
fn holding(middle: V, h: f64) -> Shape {
    let up = [0.0, 0.0, 1.0];
    let foot = add(middle, scale(up, 2.0 * h));
    Shape::Half { o: foot, n: up, reach: 6.0 * h }
}

/// The box of the bodies whose faces `terms` read (through the sets a term is outside of too),
/// grown on every side by its own diagonal: `None` where they read none.  Each body read is kept
/// in `read`.
fn bodies_box(sk: &Sketch, terms: &[crate::model::RegionTerm], read: &mut super::faces::Read)
    -> Option<Result<[[f64; 2]; 3], String>> {
    fn walk(sk: &Sketch, terms: &[crate::model::RegionTerm], read: &mut super::faces::Read)
        -> Result<(), String> {
        for t in terms {
            match &t.shape {
                RegionShape::FaceSide { face } => { super::faces::reading(sk, face, read)?; }
                RegionShape::Outside { set } => {
                    if let crate::model::Target::Set { terms: inner, .. } = set.as_ref() {
                        walk(sk, inner, read)?;
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }
    if let Err(e) = walk(sk, terms, read) {
        return Some(Err(e));
    }
    if read.is_empty() {
        return None;
    }
    let mut b = [[f64::INFINITY, f64::NEG_INFINITY]; 3];
    for (_, body) in read.iter() {
        let (lo, hi) = body.bounds();
        for k in 0..3 {
            b[k] = [b[k][0].min(lo[k]), b[k][1].max(hi[k])];
        }
    }
    let size = norm(std::array::from_fn(|k| b[k][1] - b[k][0]));
    if !(size.is_finite() && size > 0.0) {
        return None;
    }
    Some(Ok(b.map(|[lo, hi]| [lo - size, hi + size])))
}

/// The pieces `terms` bound, kept within and taken away, each bounded past the box about `middle`
/// whose corners stand `h` from it (`construction`'s): `None` where a term is none this
/// construction makes.  A term outside a set (`p in a or p in b`, the set of each turned) takes
/// away the region of that set, built the same way.
fn gather(sk: &Sketch, name: &str, terms: &[crate::model::RegionTerm], middle: V, h: f64,
          read: &mut super::faces::Read) -> Option<Result<(Vec<Piece>, Vec<Piece>), String>> {
    let mut keeps = Vec::new();
    let mut cuts = Vec::new();
    // a half-space kept: the block on its plane under the box's middle, reaching past the box
    let half = |n: V, e: f64| {
        let foot = sub(middle, scale(n, dot(n, middle) - e));
        Shape::Half { o: foot, n, reach: 2.0 * (h + norm(sub(middle, foot))) }
    };
    for t in terms {
        if t.grow.is_some() {
            return None;
        }
        // outside a set: the set's own region, within a block holding the box where it keeps
        // within nothing, taken away
        if let RegionShape::Outside { set } = &t.shape {
            let crate::model::Target::Set { terms: inner, .. } = set.as_ref() else { return None };
            if t.cmp != Cmp::Le || inner.is_empty() {
                return None;
            }
            let (mut within, out) = match gather(sk, name, inner, middle, h, read)? {
                Ok(k) => k,
                Err(e) => return Some(Err(e)),
            };
            if within.is_empty() {
                within.push(Piece { keep: true, shape: holding(middle, h), name: t.name.clone() });
            }
            within.extend(out);
            cuts.push(Piece { keep: false, shape: Shape::Region(within), name: t.name.clone() });
            continue;
        }
        let lo = match t.value(sk) {
            Ok((lo, _)) => lo,
            Err(e) => return Some(Err(format!("`{name}`: {e}"))),
        };
        let piece = |keep: bool, shape: Shape| Piece { keep, shape, name: super::faces::term_face(t) };
        // a face's side: the solid its surface bounds at each of the term's numbers
        if let RegionShape::FaceSide { face } = &t.shape {
            use super::faces::{Bound, Level};
            let r = match super::faces::reading(sk, face, read) {
                Ok(r) => r,
                Err(e) => return Some(Err(format!("`{name}`: {e}"))),
            };
            if r.faces.is_empty() {
                return None;
            }
            // each `(at_most, number)`: the points whose side is at most the number, or more
            let sides: Vec<(bool, f64)> = match t.cmp {
                Cmp::Le => vec![(true, lo)],
                Cmp::Ge => vec![(false, lo)],
                Cmp::In => vec![(true, t.hi.unwrap_or(lo)), (false, lo)],
            };
            for (at_most, v) in sides {
                for level in r.levels(v, at_most)? {
                    let (bound, within) = match level {
                        Level::Bound(b, within) => (b, within == at_most),
                        // all of space, or none of it, and its complement
                        Level::Everywhere if at_most => continue,
                        Level::Nowhere if !at_most => continue,
                        Level::Everywhere | Level::Nowhere => {
                            return Some(Err(format!("`{name}` holds nowhere")));
                        }
                    };
                    let shape = match bound {
                        Bound::Half { n, d } => {
                            let (n, e) = if within { (n, d) } else { (scale(n, -1.0), -d) };
                            keeps.push(piece(true, half(n, e)));
                            continue;
                        }
                        Bound::Ball { c, r } => Shape::Ball { c, r },
                        Bound::Cylinder { a, d, r } => {
                            let a = add(a, scale(d, dot(sub(middle, a), d)));
                            Shape::Cylinder { a, d, r, reach: 2.0 * h }
                        }
                        Bound::Cone { a, d, half } => {
                            if !(half < FRAC_PI_2 - 1e-9) {
                                return None;
                            }
                            let far = dot(sub(middle, a), d) + h;
                            if far <= 0.0 {
                                if within { return Some(Err(format!("`{name}` holds nowhere"))) }
                                continue;
                            }
                            Shape::Cone { a, d, half, reach: far + h }
                        }
                        Bound::Torus { c, d, big, r } => Shape::Torus { c, d, big, r },
                    };
                    if within { keeps.push(piece(true, shape)) } else { cuts.push(piece(false, shape)) }
                }
            }
            continue;
        }
        // a join of sets ([0.212]): the hull itself, kept within or taken away — within it at
        // nothing, or outside it at nothing; grown or shrunk by a number, the field's
        if let RegionShape::Join { of } = &t.shape {
            if lo != 0.0 || t.cmp == Cmp::In {
                return None;
            }
            let corners = match super::joined::Hull::of(sk, of) {
                Ok(h) => h.corners,
                Err(e) => return Some(Err(format!("`{name}`: {e}"))),
            };
            let shape = Shape::Hull { corners };
            match t.cmp {
                Cmp::Le => keeps.push(piece(true, shape)),
                _ => cuts.push(piece(false, shape)),
            }
            continue;
        }
        // a drawn face (#1056): the prism over it, kept within or taken away; grown in its plane by
        // a number, the field's
        if let RegionShape::Section { face } = t.shape {
            if lo != 0.0 || t.cmp == Cmp::In {
                return None;
            }
            let (b, ..) = match super::field::section(sk, face as usize) {
                Ok(s) => s,
                Err(e) => return Some(Err(format!("`{name}`: {e}"))),
            };
            let at = dot(sub(middle, b.o), b.normal());
            let shape = Shape::Prism { face, from: at - 2.0 * h, to: at + 2.0 * h };
            match t.cmp {
                Cmp::Le => keeps.push(piece(true, shape)),
                _ => cuts.push(piece(false, shape)),
            }
            continue;
        }
        let Ok(Some(measure)) = super::region::measure_of(sk, &t.shape) else { return None };
        use crate::solid::field::region::Measure;
        // the bounds a term sets, each `(within, number)`: `within` the region keeps what lies
        // within the shape at the number, else what lies outside it
        let sides: Vec<(bool, f64)> = match t.cmp {
            Cmp::Le => vec![(true, lo)],
            Cmp::Ge => vec![(false, lo)],
            Cmp::In => vec![(true, t.hi.unwrap_or(lo)), (false, lo)],
        };
        for (within, v) in sides {
            let shape = match measure {
                Measure::Point(_) | Measure::Line { .. } if v <= 0.0 => {
                    // within nothing holds nowhere; outside nothing, everywhere
                    if within { return Some(Err(format!("`{name}` holds nowhere"))) }
                    continue;
                }
                Measure::Point(c) => Shape::Ball { c, r: v },
                Measure::Line { a, d } => {
                    let a = add(a, scale(d, dot(sub(middle, a), d)));
                    Shape::Cylinder { a, d, r: v, reach: 2.0 * h }
                }
                Measure::Cone { a, d } => {
                    if !(v > 0.0 && v < FRAC_PI_2 - 1e-9) {
                        // a cone no narrower than square: the field's
                        return None;
                    }
                    let far = dot(sub(middle, a), d) + h;
                    if far <= 0.0 {
                        if within { return Some(Err(format!("`{name}` holds nowhere"))) }
                        continue;
                    }
                    Shape::Cone { a, d, half: v, reach: far + h }
                }
                Measure::Ordinate { o, n } => {
                    // `n · (x − o) ≤ v`, or `≥ v` turned round: one half-space either way
                    let len = norm(n);
                    if !(len > 0.0) { return None }
                    let (n, e) = (scale(n, 1.0 / len), (dot(n, o) + v) / len);
                    let (n, e) = if within { (n, e) } else { (scale(n, -1.0), -e) };
                    keeps.push(piece(true, half(n, e)));
                    continue;
                }
                Measure::Signed(_) => return None,
            };
            if within { keeps.push(piece(true, shape)) } else { cuts.push(piece(false, shape)) }
        }
    }
    Some(Ok((keeps, cuts)))
}

/// **The gate**, as the lowering table's (`lowering::gate`): the construction stands only where
/// the region's own field agrees with it — every probe a little inside its boundary material by
/// the field, every one a little outside not (`agreement`, sampled by area).
fn gate(sk: &Sketch, solid: usize, b: &Bounded) -> Result<(), String> {
    super::agreement::gate_node(sk, solid, &b.node(sk, &Writer::world(1.0), &[])?)
}
