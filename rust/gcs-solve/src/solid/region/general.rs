//! **A region read point by point** (#183): a region solid whose terms share no axis — so no
//! meridian folds them — read as `solid::field::RegionField`, each term the exact signed distance
//! from its surface, the region their largest; a sum of measurements and a body's faces leaves of
//! the same kind.
#[allow(unused_imports)]
use crate::fmath::Det;
use crate::model::{EntKind, EntRef, RegionShape, RegionTerm, Sketch, SolidDef};
use crate::space::{across, dot, normalised, scale, sub};
use crate::vocab::Cmp;
use std::f64::consts::FRAC_PI_2;

type V = [f64; 3];
/// A set's distance, read once and shared by the terms measuring from it.
type Set = std::sync::Arc<crate::solid::conditions::SetDistance>;

/// Region solid `solid` read point by point (`solid::field::RegionField`): its terms in general
/// position, each the exact signed distance from its surface.  Its support is the box of the
/// planes every term lies within — a ball's six, a cylinder's four about its line, a cone's four
/// about its axis, a half-space's own — and refused where they close nothing.
pub fn general(sk: &Sketch, solid: usize) -> Result<crate::solid::field::RegionField, String> {
    let s = sk.solids.get(solid).ok_or("no such solid")?;
    let SolidDef::Region { terms, .. } = &s.def else {
        return Err(format!("`{}` is not a region", s.name));
    };
    // a set kept in common with a body may have the body's end, not one of its own (#953, #1870)
    let bounded = !crate::solid::defined::kept_endless(sk, solid);
    if terms.is_empty() && !bounded {
        // all of space, less what the body it is the stock of leaves out (#1968)
        return Ok(crate::solid::field::RegionField::everywhere());
    }
    let made = field_of(sk, &s.name, terms, bounded, &mut Vec::new(), &mut Boxes::new())?;
    // what it is outside of ends nothing, though it is a body read (#1923)
    if bounded && made.support().is_none() && crate::solid::defined::only_outside(sk, solid) {
        return Err(no_end(&s.name));
    }
    Ok(made)
}

/// Why region solid `name` is refused where its terms close nothing.
pub fn no_end(name: &str) -> String {
    format!("`{name}` has no end: bound it all round (a ball, two planes, …)")
}

/// The box of each set a term is outside of, where it has one, by where its terms stand
/// (`field_of`).
type Boxes = std::collections::BTreeMap<*const RegionTerm, Option<[[f64; 2]; 3]>>;

/// The field of `terms` taken together, the region of solid `name`'s; `bounded` where it must
/// have an end (a solid's), and not where it is a set a complement reads (#737).  `read` holds the
/// bodies whose faces are read, each once across a complement's sets too, and `boxes` the box of
/// each of those sets: what is outside one that is itself outside another reads the inner one's box
/// as its own end, and building that one's field again for it was twice the work at each level of
/// sets left out of one another (#1971).
fn field_of(sk: &Sketch, name: &str, terms: &[RegionTerm], bounded: bool,
            read: &mut crate::solid::faces::Read, boxes: &mut Boxes)
    -> Result<crate::solid::field::RegionField, String> {
    use crate::solid::field::region::{polytope_box, Measure, Term};
    let point = |i: u32| sk.world_point(i as usize);
    use crate::solid::field::region::Signed;
    let mut out = Vec::new();
    let mut planes: Vec<(V, f64)> = Vec::new();
    let mut reads_faces = false;
    // the longest length a term says (a radius, a leg), where a region of a body's faces finds
    // its support from the bodies it reads
    let mut reach_of_faces = 0.0f64;
    let named = |m: String| format!("{name}: {m}");
    // the six planes of the cube about `c` reaching `r`
    let cube = |planes: &mut Vec<(V, f64)>, c: V, r: f64| {
        for k in 0..3 {
            let mut n = [0.0; 3];
            n[k] = 1.0;
            planes.push((n, c[k] + r));
            n[k] = -1.0;
            planes.push((n, -c[k] + r));
        }
    };
    // the half-spaces where the ordinate `n · x - d` holds to `t`'s number
    let slab = |planes: &mut Vec<(V, f64)>, t: &RegionTerm, n: V, d: f64, lo: f64| match t.cmp {
        Cmp::Le => planes.push((n, d + lo)),
        Cmp::Ge => planes.push((scale(n, -1.0), -(d + lo))),
        Cmp::In => {
            planes.push((n, d + t.hi.unwrap_or(lo)));
            planes.push((scale(n, -1.0), -(d + lo)));
        }
    };
    // a gate, or a term read by a closure: negative where it holds
    let signed = |f: std::sync::Arc<dyn Fn(V) -> f64 + Send + Sync>| {
        Term { measure: Measure::Signed(Signed::new(f)), cmp: Cmp::Le, lo: 0.0, hi: None, grow: 0.0 }
    };
    // each set measured from, read once across the terms: one distance, and the nearest point it
    // remembers (`conditions::Conds`), for every term measuring from the same set (`std.rounds`'
    // `centres`, from which `rolled` is measured too)
    let mut sets_read: Vec<(&[RegionTerm], Result<Set, String>)> = Vec::new();
    for t in terms {
        let crate::model::OffsetBy { lo, first, grow } = t.stood(sk).map_err(named)?;
        let reach = t.hi.unwrap_or(lo).max(lo);
        let within = t.cmp != Cmp::Ge;
        reads_faces |= crate::solid::faces::reads_faces(&t.shape);
        let measure = match t.shape {
            RegionShape::Measured { ref of } => {
                // the sets it measures from, each read once (`sets_read`)
                let mut sets: Vec<Option<Result<Set, String>>> = Vec::new();
                for (target, _) in of {
                    let crate::model::Target::Set { terms: inner, .. } = target else {
                        sets.push(None);
                        continue;
                    };
                    let set = match sets_read.iter().find(|(k, _)| *k == &inner[..]) {
                        Some((_, set)) => set.clone(),
                        None => {
                            let set = crate::solid::conditions::SetDistance::of(sk, inner, read)
                                .map(std::sync::Arc::new);
                            sets_read.push((inner, set.clone()));
                            set
                        }
                    };
                    sets.push(Some(set));
                }
                if t.cmp != Cmp::In && never(of, &sets, t.cmp) {
                    return Ok(crate::solid::field::RegionField::empty());
                }
                let m = measured(sk, of, &sets, section_size(sk, terms), read)?;
                // a sum of distances, each from a point, with no number below nothing, is within
                // the ball about each point whose distance alone reaches the bound
                if t.cmp == Cmp::Le && of.iter().all(|&(_, c)| c > 0.0) {
                    for (e, c) in of {
                        let crate::model::Target::Ent(e) = e else { continue };
                        if e.kind == crate::model::EntKind::Point {
                            cube(&mut planes, point(e.i() as u32), (lo + grow) / c);
                        }
                    }
                }
                let n: f64 = of.iter().map(|&(_, c)| c.abs()).sum();
                let least = of.iter().map(|&(_, c)| c.abs()).filter(|c| *c > 0.0).fold(f64::INFINITY, f64::min);
                if least.is_finite() {
                    reach_of_faces = reach_of_faces.max(((lo + grow).abs().max(t.hi.unwrap_or(lo).abs())) / least);
                }
                out.push(Term { measure: m, cmp: t.cmp, lo: lo / n, hi: t.hi.map(|h| h / n), grow: grow / n });
                continue;
            }
            RegionShape::FaceSide { ref face } => {
                let mut r = crate::solid::faces::reading(sk, face, read).map_err(named)?;
                // a smooth chain's rim to a face the region holds its point outside of or within: a
                // point in that face's plane reads the chain as one just past it or just within it
                // (`BodyFaces::nearest_face`)
                if r.smooth {
                    for u in terms {
                        let RegionShape::FaceSide { face: f } = &u.shape else { continue };
                        if u.cmp == Cmp::In || u.hi.is_some() || f.solid != face.solid {
                            continue;
                        }
                        let o = crate::solid::faces::reading(sk, f, read).map_err(named)?;
                        let new: Vec<(usize, bool)> = o.faces.into_iter().filter(|g| !r.faces.contains(g))
                            .map(|g| (g, u.cmp == Cmp::Ge)).collect();
                        r.held.extend(new);
                    }
                }
                if let Some((n, d)) = r.half_space() {
                    slab(&mut planes, t, n, d, if t.cmp == Cmp::In { lo } else { lo + grow });
                } else if within {
                    // kept within a face's ball, torus or cylinder, or its convex planes: within
                    // the planes about those
                    use crate::solid::faces::{Bound, Level};
                    for level in r.levels(reach + grow, true).unwrap_or_default() {
                        match level {
                            Level::Bound(Bound::Half { n, d }, true) => planes.push((n, d)),
                            Level::Bound(Bound::Ball { c, r }, true) => cube(&mut planes, c, r),
                            Level::Bound(Bound::Torus { c, big, r, .. }, true) => cube(&mut planes, c, big + r),
                            Level::Bound(Bound::Cylinder { a, d, r }, true) => {
                                let (e1, e2) = across(d);
                                for e in [e1, e2, scale(e1, -1.0), scale(e2, -1.0)] {
                                    planes.push((e, dot(e, a) + r));
                                }
                            }
                            Level::Bound(Bound::Cone { a, d, half }, true) if half + 1e-12 < FRAC_PI_2 => {
                                // the four planes through the apex leaning `half` off the axis
                                let (e1, e2) = across(d);
                                let tan = half.dtan();
                                for e in [e1, e2, scale(e1, -1.0), scale(e2, -1.0)] {
                                    let n = sub(e, scale(d, tan));
                                    planes.push((n, dot(n, a)));
                                }
                            }
                            _ => {}
                        }
                    }
                }
                reads_faces = true;
                Measure::Signed(Signed::new(std::sync::Arc::new(move |p| r.side(p))))
            }
            RegionShape::Angle { ref a, ref b } => {
                // the material's angle is at an edge, two faces of one body meeting (#961)
                let [ra, rb] = <[_; 2]>::try_from(crate::solid::faces::one_body(sk, &[a, b], read)
                    .map_err(named)?).ok().expect("two readings");
                let edges = ra.body.creases(&ra.faces, &rb.faces);
                let body = ra.body.clone();
                let (cmp, lo, hi) = (t.cmp, lo, t.hi.unwrap_or(lo));
                reads_faces = true;
                // which way an edge turns is the edge's: against a half turn, a gate no edge
                // passes holds nowhere
                let half = (lo - std::f64::consts::PI).abs() < 1e-12 && cmp != Cmp::In;
                if half && !edges.iter().any(|&e| body.convex(e).is_some_and(|c| c == (cmp == Cmp::Le))) {
                    return Ok(crate::solid::field::RegionField::empty());
                }
                // a gate: the field reads whether it holds, never how near it is to failing
                let gate = move |p: V| -> f64 {
                    let holds = body.angle(&edges, p).is_some_and(|a| match cmp {
                        Cmp::Le => a <= lo,
                        Cmp::Ge => a >= lo,
                        Cmp::In => a >= lo && a <= hi,
                    });
                    if holds { -GATE } else { GATE }
                };
                out.push(signed(std::sync::Arc::new(gate)));
                continue;
            }
            RegionShape::Ends { ref edge } => {
                let crate::model::Target::Set { terms: inner, .. } = edge.as_ref() else {
                    return Err(format!("{name}: where an edge ends is read of a set"));
                };
                let set = crate::solid::conditions::SetDistance::of(sk, inner, read).map_err(named)?;
                let within = crate::solid::conditions::ends(&set, section_size(sk, terms)).map_err(named)?;
                reads_faces = true;
                // a run that ends nowhere is cut off by nothing
                let f = move |p: V| { let v = within(p); if v == f64::NEG_INFINITY { -GATE } else { v } };
                out.push(signed(std::sync::Arc::new(f)));
                continue;
            }
            RegionShape::Reach { ref edge } => {
                let past = crate::solid::conditions::past_reach(sk, edge, read).map_err(named)?;
                reads_faces = true;
                // (short of every edge there, it is cut off by nothing)
                let f = move |p: V| past(p).unwrap_or(-GATE);
                out.push(signed(std::sync::Arc::new(f)));
                continue;
            }
            // a drawn face read as a set (#737 P1): its region's signed distance at the point's
            // foot on its plane, within the square about the plane's origin its loops are in
            RegionShape::Section { face } => {
                let (b, region, reach) =
                    crate::solid::field::section(sk, face as usize).map_err(named)?;
                if within {
                    if let Some(r) = reach {
                        for e in [b.u, b.v, scale(b.u, -1.0), scale(b.v, -1.0)] {
                            planes.push((e, dot(e, b.o) + r + lo.max(0.0)));
                        }
                    }
                }
                let at = move |p: V| {
                    let (x, y) = b.view_coords(p);
                    region.value([x, y])
                };
                Measure::Signed(Signed::new(std::sync::Arc::new(at)))
            }
            // a face's patch swept by a screw or a slide (#846): its path crosses the section's
            // plane once, or once a turn (`carried::Reading`); or turned about a line off its plane
            RegionShape::Swept { motion, roll, face } if let Some(c) =
                crate::solid::carried::Carried::advancing(sk, motion, roll, face) => {
                let mut r = c.map_err(named)?.reading(sk).map_err(named)?;
                if within {
                    planes.append(&mut r.planes);
                }
                Measure::Signed(Signed::new(std::sync::Arc::new(move |p| r.value(p))))
            }
            // a face's patch swept by a turn about a line in its plane (#737): within its meridian
            // in the section's half-plane turned through the roll, read on each side of the line
            RegionShape::Swept { motion, roll, face } => {
                let (b, region, reach) =
                    crate::solid::field::section(sk, face as usize).map_err(named)?;
                let Some((_, a, d, ratio)) = crate::solid::defined::turn_of(sk, motion) else {
                    return Err(named("a face swept by a motion is read point by point where the \
                        motion is a turn, a screw or a slide at a constant rate: a motion of \
                        several steps, or one driven by a law, is not read yet".to_string()));
                };
                if !crate::solid::defined::lies_in(&b, a, d) {
                    return Err(named("a face swept by a turn is read point by point where the \
                        line it turns about lies in the face's plane".to_string()));
                }
                let (t0, t1) = (ratio * roll[0].min(roll[1]), ratio * roll[0].max(roll[1]));
                let whole = t1 - t0 >= std::f64::consts::TAU - 1e-12;
                let e0 = crate::space::cross(b.normal(), d);
                let e1 = crate::space::cross(d, e0);
                if let Some(r) = reach {
                    cube(&mut planes, a, crate::space::norm(sub(b.o, a)) + r);
                }
                let at = move |p: V| {
                    let q = sub(p, a);
                    let z = dot(q, d);
                    let (x, y) = (dot(q, e0), dot(q, e1));
                    let rho = x.dhypot(y);
                    let phi = if whole { 0.0 } else { y.datan2(x) };
                    let mut best = f64::INFINITY;
                    for (side, offset) in [(1.0, 0.0), (-1.0, std::f64::consts::PI)] {
                        let m = crate::space::add(a, crate::space::add(scale(d, z), scale(e0, side * rho)));
                        let (u, v) = b.view_coords(m);
                        let inside = region.value([u, v]);
                        let wedge = if whole { f64::NEG_INFINITY } else {
                            // the roll this side of the line is turned to, within the interval
                            let tau = std::f64::consts::TAU;
                            let th = (phi - offset - t0).rem_euclid(tau) + t0;
                            if th <= t1 { -rho * (th - t0).min(t1 - th).min(FRAC_PI_2).dsin() }
                            else { rho * (th - t1).min(t0 + tau - th).min(FRAC_PI_2).dsin() }
                        };
                        best = best.min(inside.max(wedge));
                    }
                    best
                };
                Measure::Signed(Signed::new(std::sync::Arc::new(at)))
            }
            // the join of sets ([0.212]): the hull of what each is the hull of, every plane of it
            // a support plane of the region
            RegionShape::Join { ref of } => {
                let hull = crate::solid::joined::Hull::of(sk, of).map_err(named)?;
                if within {
                    planes.extend(hull.planes.iter().map(|&(n, d)| (n, d + lo)));
                }
                Measure::Signed(Signed::new(std::sync::Arc::new(move |p| hull.value(p))))
            }
            // outside a set (#737 P3): where its terms do not all hold, the negated field of the
            // set taken together — so within the union of what each of them turned holds, the box
            // about each of those its support
            RegionShape::Outside { ref set } => {
                let crate::model::Target::Set { terms: inner, .. } = set.as_ref() else {
                    return Err(named("outside is read of a set".to_string()));
                };
                let f = field_of(sk, name, inner, false, read, boxes)?;
                boxes.insert(inner.as_ptr(), f.support());
                if within {
                    let mut boxed = [[f64::INFINITY, f64::NEG_INFINITY]; 3];
                    let mut every = !inner.is_empty();
                    for u in inner {
                        let Some(turned) = u.turned() else { every = false; break };
                        let field = |boxes: &mut Boxes, read: &mut crate::solid::faces::Read|
                            field_of(sk, name, &turned, false, read, boxes).ok()
                                .and_then(|g| g.support());
                        let support = match &turned {
                            std::borrow::Cow::Borrowed(set) => match boxes.get(&set.as_ptr()) {
                                Some(met) => *met,
                                None => field(boxes, read),
                            },
                            // (terms of its own, gone after: where they stood is no key)
                            std::borrow::Cow::Owned(_) => field(&mut Boxes::new(), read),
                        };
                        match support {
                            Some(b) => for k in 0..3 {
                                boxed[k] = [boxed[k][0].min(b[k][0]), boxed[k][1].max(b[k][1])];
                            },
                            None => { every = false; break; }
                        }
                    }
                    if every {
                        for k in 0..3 {
                            let mut n = [0.0; 3];
                            n[k] = 1.0;
                            planes.push((n, boxed[k][1]));
                            n[k] = -1.0;
                            planes.push((n, -boxed[k][0]));
                        }
                    }
                }
                Measure::Signed(Signed::new(std::sync::Arc::new(move |p| -f.value(p))))
            }
            ref shape => {
                let m = measure_at(sk, shape, lo, first)?
                    .ok_or("a region bounds distances, angles and planes")?;
                match m {
                    Measure::Point(c) if within => cube(&mut planes, c, reach),
                    Measure::Line { a, d } if within => {
                        let (e1, e2) = across(d);
                        for e in [e1, e2, scale(e1, -1.0), scale(e2, -1.0)] {
                            planes.push((e, dot(e, a) + reach));
                        }
                    }
                    Measure::Cone { a, d } if within && reach + 1e-12 < FRAC_PI_2 && grow <= 0.0 => {
                        // within the four planes through the apex leaning `reach` off the axis
                        let (e1, e2) = across(d);
                        let tan = reach.dtan();
                        for e in [e1, e2, scale(e1, -1.0), scale(e2, -1.0)] {
                            let n = sub(e, scale(d, tan));
                            planes.push((n, dot(n, a)));
                        }
                    }
                    // the ordinate `n · (x - o)` against its number
                    Measure::Ordinate { o, n } => slab(&mut planes, t, n, dot(n, o), lo),
                    _ => {}
                }
                m
            }
        };
        out.push(Term { measure, cmp: t.cmp, lo, hi: t.hi, grow });
    }
    // a region of a body's faces has its support where its planes close it, and is otherwise
    // within the bodies it reads grown by a few of its longest lengths — what a round or a
    // chamfer adds or takes is beside their edges, within its radius or legs of their faces,
    // the gate's field reading one the table did not build ([0.149]) — or read with none
    // known: a cut needs none, and a box asked of it says so
    let support = match polytope_box(&planes) {
        Some(b) => Some(b),
        None if reads_faces && reach_of_faces > 0.0 && !read.is_empty() => {
            let grow = SUPPORT_REACH * reach_of_faces;
            let mut b = [[f64::INFINITY, f64::NEG_INFINITY]; 3];
            for (_, body) in read.iter() {
                let (lo, hi) = body.bounds();
                for k in 0..3 {
                    b[k] = [b[k][0].min(lo[k] - grow), b[k][1].max(hi[k] + grow)];
                }
            }
            b.iter().all(|r| r[0] < r[1]).then_some(b)
        }
        None if reads_faces || !bounded => None,
        None => {
            return Err(no_end(name))
        }
    };
    Ok(crate::solid::field::RegionField::new(out, support))
}

/// **Whether `terms`, half-spaces, balls, cylinders and cones, have an end of their own**: the
/// planes about those the region lies within close a box (`polytope_box`), as `field_of`'s support
/// is found.  A cone wider than `CLOSING` closes nothing here, so one a plane ends far out is
/// ended by the body it is kept with, which is the same solid; and so is a cone grown or shrunk,
/// which only a meridian builds with an end of its own (#1896).  What lies within a ball is ended
/// whatever the ball's radius, which the drawing may be still to find; else `false` for a number
/// nothing gives.
pub(crate) fn closes(sk: &Sketch, terms: &[RegionTerm]) -> bool {
    use crate::solid::field::region::{polytope_box, Measure};
    if terms.iter().any(|t| t.cmp != Cmp::Ge && matches!(measure_of(sk, &t.shape), Ok(Some(Measure::Point(_))))) {
        return true;
    }
    let mut planes: Vec<(V, f64)> = Vec::new();
    for t in terms {
        if t.stood(sk).is_err() {
            return false;
        }
        let Some(of) = planes_about(sk, t) else { return false };
        planes.extend(of);
    }
    polytope_box(&planes).is_some()
}

/// The planes about what `t`, a half-space, a ball, a cylinder or a cone, lies within, each the
/// side `n · x <= d`: a ball's six, a cylinder's and a cone's four about its line, a half-space's
/// own, each where the term's number stands, offset and all — at nothing for a number the drawing is
/// still to find, which leaves every direction but a cone's.  `None` for any other shape, and one
/// that is not there to measure.
pub(crate) fn planes_about(sk: &Sketch, t: &RegionTerm) -> Option<Vec<(V, f64)>> {
    use crate::solid::field::region::Measure;
    let m = measure_of(sk, &t.shape).ok()??;
    let stood = t.stood(sk).ok();
    let moved = stood.map_or(0.0, |s| s.first + s.grow);
    let lo = stood.map_or(0.0, |s| s.lo);
    // the most its measure may be, and the least
    let most = (t.cmp != Cmp::Ge).then(|| t.hi.unwrap_or(lo) + moved);
    let least = (t.cmp != Cmp::Le).then_some(lo + moved);
    let about = |a: V, d: V, r: f64| {
        let (e1, e2) = across(d);
        [e1, e2, scale(e1, -1.0), scale(e2, -1.0)].map(|e| (e, dot(e, a) + r)).to_vec()
    };
    let mut planes: Vec<(V, f64)> = Vec::new();
    match m {
        Measure::Point(c) => if let Some(r) = most {
            planes.extend(about(c, [0.0, 0.0, 1.0], r));
            planes.extend([1.0, -1.0].map(|s| ([0.0, 0.0, s], s * c[2] + r)));
        },
        Measure::Line { a, d } => planes.extend(most.into_iter().flat_map(|r| about(a, d, r))),
        Measure::Cone { a, d } => if stood.is_some() && moved == 0.0 {
            // outside a cone wider than square is within the one the other way
            let within = [most.map(|v| (d, v)), least.map(|v| (scale(d, -1.0), std::f64::consts::PI - v))];
            for (d, half) in within.into_iter().flatten().filter(|&(_, h)| h <= CLOSING) {
                let (e1, e2) = across(d);
                planes.extend([e1, e2, scale(e1, -1.0), scale(e2, -1.0)].map(|e| {
                    let n = sub(e, scale(d, half.dtan()));
                    (n, dot(n, a))
                }));
            }
        },
        Measure::Ordinate { o, n } => {
            planes.extend(most.map(|v| (n, dot(n, o) + v)));
            planes.extend(least.map(|v| (scale(n, -1.0), -(dot(n, o) + v))));
        }
        _ => {}
    }
    Some(planes)
}

/// The widest cone, half its angle, that a plane across it ends within the box a meridian is folded
/// in (`meridian::Fold::reach`, eight times the farthest of the region's numbers and places, which
/// stand the plane at most twice that from the apex): its tangent less than four.
const CLOSING: f64 = 1.3;

/// How many of its longest lengths a region of a body's faces is supported beyond the bodies it
/// reads: a fill reaches its radius or its legs from both faces, and further from their edge only
/// where they meet at a sharp angle (four reaches a corner of some fifteen degrees).
const SUPPORT_REACH: f64 = 4.0;

/// What a ball, a cylinder, a cone or a half-space measures (`None` for any other shape): the
/// distance from its centre or its line, the angle off its axis, the ordinate along its normal.
pub(crate) fn measure_of(sk: &Sketch, shape: &RegionShape)
    -> Result<Option<crate::solid::field::region::Measure>, String> {
    use crate::solid::field::region::Measure;
    let point = |i: u32| sk.world_point(i as usize);
    let line = |l: EntRef, what: &str| -> Result<(V, V), String> {
        line_of(sk, l).ok_or(format!("a {what} about no line"))
    };
    Ok(Some(match *shape {
        RegionShape::Ball { center } => Measure::Point(point(center)),
        RegionShape::Cylinder { about } => { let (a, d) = line(about, "cylinder")?; Measure::Line { a, d } }
        RegionShape::Cone { axis } => { let (a, d) = line(EntRef::line(axis as usize), "cone")?; Measure::Cone { a, d } }
        RegionShape::Plane { from, sign, .. } => Measure::Ordinate {
            o: point(from),
            n: scale(shape.normal(sk).ok_or("a half-space along a line of no length")?, sign),
        },
        _ => return Ok(None),
    }))
}

/// `measure_of` with the first of two offsets taken (`model::OffsetBy::first`): a cone's, whose surface
/// at the angle `lo` offset `first` toward its outside is that of the cone whose apex stands
/// `first / sin lo` back along its axis — shrunk where it is narrower than square, or grown where it
/// is wider and the cone the other way is the one shrunk.  No other shape keeps two.
pub(crate) fn measure_at(sk: &Sketch, shape: &RegionShape, lo: f64, first: f64)
    -> Result<Option<crate::solid::field::region::Measure>, String> {
    use crate::solid::field::region::Measure;
    Ok(match measure_of(sk, shape)? {
        Some(Measure::Cone { a, d }) if first != 0.0 => {
            Some(Measure::Cone { a: sub(a, scale(d, first / lo.dsin())), d })
        }
        m => m,
    })
}

/// Line `l` from its first end along its unit direction, or axis `l` from where it stands, `None`
/// where it has no length: what a cylinder or a cone turns about and a distance from a line or an
/// axis is measured from.
pub(crate) fn line_of(sk: &Sketch, l: EntRef) -> Option<(V, V)> {
    if l.kind == EntKind::Axis {
        let x = sk.axes.get(l.i())?;
        let read = |k: [u32; 3]| k.map(|p| sk.params[p as usize].value);
        return Some((read(x.a), normalised(read(x.d))?));
    }
    let l = sk.lines.get(l.i())?;
    let (a, b) = (sk.world_point(l.p1 as usize), sk.world_point(l.p2 as usize));
    Some((a, normalised(sub(b, a))?))
}

/// What a distance from an entity measures: from a point, a line produced or an axis, or a
/// plane.
fn ent_measure(sk: &Sketch, e: crate::model::EntRef) -> Result<crate::solid::field::region::Measure, String> {
    use crate::solid::field::region::Measure;
    Ok(match e.kind {
        EntKind::Point => Measure::Point(sk.world_point(e.i())),
        EntKind::Line => {
            let (a, d) = line_of(sk, e).ok_or("a distance from a line of no length")?;
            Measure::Line { a, d }
        }
        EntKind::Axis => {
            let (a, d) = line_of(sk, e).ok_or("a distance from an axis of no direction")?;
            Measure::Line { a, d }
        }
        EntKind::Frame => {
            let b = sk.basis(e.i());
            Measure::Ordinate { o: b.o, n: b.normal() }
        }
        _ => return Err(format!("a distance from {} is not measured yet", e.kind.a())),
    })
}

/// A sum of measurements of a point (`RegionShape::Measured`), divided through by the sum of its
/// numbers' sizes so it is one-Lipschitz as every term of the field is: each the distance from a
/// point, a line produced or an axis, or a plane.
fn measured(sk: &Sketch, of: &[(crate::model::Target, f64)], sets: &[Option<Result<Set, String>>],
            reach: Option<crate::solid::faces::SectionSize>, read: &mut crate::solid::faces::Read)
    -> Result<crate::solid::field::region::Measure, String> {
    use crate::model::Target;
    use crate::solid::field::region::{Measure, Signed};
    type Dist = Box<dyn Fn(V) -> f64 + Send + Sync>;
    let n: f64 = of.iter().map(|&(_, c)| c.abs()).sum();
    if n <= 0.0 {
        return Err("a bound on measurements measures something".to_string());
    }
    let mut reads: Vec<(Dist, f64)> = Vec::new();
    // a set compared with one it lies in: the larger read past the smaller (`conditions::Rest`)
    let mut rest: Vec<Option<std::sync::Arc<crate::solid::conditions::Rest>>> = vec![None; of.len()];
    for (i, (ti, ci)) in of.iter().enumerate() {
        for (j, (tj, cj)) in of.iter().enumerate() {
            let Target::Set { terms: m, .. } = tj else { continue };
            if !(*ci > 0.0 && (ci + cj).abs() <= 1e-12 * ci.abs() && rest[j].is_none()) { continue }
            // (a face alone is the set of the points on it)
            let on;
            let (e, edge) = match ti {
                Target::Set { terms, .. } => (terms, sets[i].clone()),
                Target::Face(f) if !f.surface => {
                    on = vec![RegionTerm { shape: RegionShape::Measured { of: vec![(ti.clone(), 1.0)] }, cmp: Cmp::Le,
                        lo: crate::model::TermNumber { c: 0.0, free: None }, hi: None, grow: None,
                        through: Vec::new(), name: String::new() }];
                    let set = crate::solid::conditions::SetDistance::of(sk, &on, read);
                    (&on, Some(set.map(Set::from)))
                }
                _ => continue,
            };
            if let (Some(Ok(edge)), Some(Ok(meeting))) = (&edge, &sets[j]) {
                rest[j] = crate::solid::conditions::Rest::of(sk, e, m, edge, meeting, reach, read)
                    .map(std::sync::Arc::new);
            }
        }
    }
    // a set stated as another's terms and more (`E` within `M`), measured less that one:
    // `d(p, E) − d(p, M)` as written, `E`'s nearest point sought from `M`'s nearest `p` (#994,
    // `std.rounds`' `rolled` within `centres`) — so nothing where that point is of `E` (a ball
    // rolled along the edge), and `E`'s steps start on the set they lie in; where `M` is found
    // nowhere, nothing to say
    let mut within: Vec<Option<(usize, usize)>> = vec![None; of.len()];
    let same = |a: &RegionTerm, b: &RegionTerm| a.shape == b.shape && a.cmp == b.cmp && a.lo == b.lo
        && a.hi == b.hi && a.grow == b.grow && a.through == b.through;
    for (i, (ti, ci)) in of.iter().enumerate() {
        for (j, (tj, cj)) in of.iter().enumerate() {
            let (Target::Set { terms: e, .. }, Target::Set { terms: m, .. }) = (ti, tj) else { continue };
            let holds = e.len() > m.len() && m.iter().all(|t| e.iter().any(|u| same(t, u)));
            if *ci > 0.0 && (ci + cj).abs() <= 1e-12 * ci.abs() && holds && rest[j].is_none()
                && within.iter().all(|w| w.is_none_or(|(a, b)| a != j && b != i)) {
                within[i] = Some((i, j));
                within[j] = Some((i, j));
            }
        }
    }
    for (k, (target, c)) in of.iter().enumerate() {
        let d: Dist = match target {
            Target::Set { .. } if within[k].is_some() => {
                let (ie, im) = within[k].expect("checked");
                let (Some(Ok(e)), Some(Ok(m))) = (sets[ie].clone(), sets[im].clone()) else {
                    return Err("a set's distance, read".to_string());
                };
                if k == im {
                    Box::new(move |p| m.nearest(p).map_or(0.0, |q| crate::space::norm(sub(p, q))))
                } else {
                    Box::new(move |p| m.nearest(p).map_or(0.0, |q| e.distance_from(p, q)))
                }
            }
            Target::Set { .. } if rest[k].is_some() => {
                let r = rest[k].clone().expect("checked");
                Box::new(move |p| r.distance(p))
            }
            Target::Ent(e) => {
                let m = ent_measure(sk, *e)?;
                Box::new(move |p| m.distance(p))
            }
            Target::Face(f) => {
                let r = crate::solid::faces::reading(sk, f, read)?;
                let surface = f.surface;
                Box::new(move |p| r.distance(p, surface))
            }
            Target::Set { .. } => {
                let set = sets[k].clone().expect("a set's distance, read")?;
                Box::new(move |p| set.distance(p))
            }
        };
        reads.push((d, c / n));
    }
    // a distance from a set that holds nowhere is past every number: what it bounds fails
    let bounded = |v: f64| if v.is_nan() { GATE } else { v.clamp(-GATE, GATE) };
    let sum = std::sync::Arc::new(move |p| bounded(reads.iter().map(|(m, c)| c * m(p)).sum()));
    // one set's distance alone, its search stopped at a point of it near enough (`distance_under`)
    Ok(Measure::Signed(match (of, sets) {
        ([(_, c)], [Some(Ok(set))]) if *c > 0.0 => {
            let set = set.clone();
            Signed::stopped(sum, std::sync::Arc::new(move |p, until| bounded(set.distance_under(p, until))))
        }
        _ => Signed::new(sum),
    }))
}

/// Whether a sum of measurements can hold nowhere: it bounds from above a distance from a set
/// that is empty (faces that do not meet), with nothing to take it back.
fn never(of: &[(crate::model::Target, f64)], sets: &[Option<Result<Set, String>>], cmp: Cmp) -> bool {
    use crate::solid::conditions::SetDistance;
    let empty = |s: &Option<Result<Set, String>>| match s.as_ref().and_then(|s| s.as_deref().ok()) {
        Some(SetDistance::Edges { edges, .. }) => edges.is_empty(),
        Some(SetDistance::Points(ps)) => ps.is_empty(),
        Some(SetDistance::Patch(r)) => r.faces.is_empty(),
        _ => false,
    };
    let up = |c: f64| if cmp == Cmp::Ge { -c } else { c };
    of.iter().zip(sets).any(|((_, c), s)| up(*c) > 0.0 && empty(s))
}

/// What a gate's term reads where it holds and where it fails: far past any distance, so the
/// field reads it only by its sign.
const GATE: f64 = 1e30;

/// The size of the section a region over a body's faces rounds or cuts its edge by, where its terms
/// state one (#994): a ball's radius (`distance(p, centres) >= r`), a flat's longer leg (`distance(p,
/// a)/lb + distance(p, b)/la <= 1`) — how far past a run's end the faces beyond a short end face
/// reach it (`BodyFaces::end_faces`), as the lowering reads it by its section.
fn section_size(sk: &Sketch, terms: &[RegionTerm]) -> Option<crate::solid::faces::SectionSize> {
    use crate::model::Target;
    use crate::solid::faces::SectionSize;
    terms.iter().filter_map(|t| {
        let RegionShape::Measured { of } = &t.shape else { return None };
        let lo = t.lo.read(sk)?;
        match (&of[..], t.cmp) {
            ([(Target::Set { .. }, c)], Cmp::Ge) if *c > 0.0 => Some(SectionSize { size: lo / c, ball: true }),
            ([(Target::Face(_), kx), (Target::Face(_), ky)], Cmp::Le) if *kx > 0.0 && *ky > 0.0 => {
                Some(SectionSize { size: (lo / kx).max(lo / ky), ball: false })
            }
            _ => None,
        }
    }).reduce(|a, b| if b.size > a.size { b } else { a })
}
