//! **Where a face of a solid lies**, read off the solved drawing (#162 F5): the numeric twin of
//! the set `flatten::faces` makes of the face — a cap the profile's plane at its extent, a side
//! over a straight edge the plane through the edge along the profile's normal or leaning off it by
//! the draft, an end of a partial turn the profile's plane or it turned, a face family's end the
//! plane its section stands in there, and of a side over a round edge, what a revolution's edge
//! sweeps or a face family's wall the plane touching it where it is asked — for a gesture to seed a
//! plane on it, and to find one lying there already.

#[allow(unused_imports)]
use crate::fmath::Det;
use crate::model::{EntKind, EntRef, Sense, SolidDef, Sketch};
use crate::plane::Basis;
use crate::space::{add, cross, dot, scale, sub};

/// The surface a face lies on: a frame in it (`u`, `v` along it, `o` on it) and the face's
/// middle, where a sketch on it starts when nothing says where.  Of a curved face the frame is the
/// plane touching it at `o`, and `middle` is `o`.
#[derive(Clone, Copy, Debug)]
pub struct Carrier {
    pub basis: Basis,
    pub middle: [f64; 3],
    /// Whether the face lies in the frame's plane, wherever it is touched.
    pub flat: bool,
}

/// The carrier of the face `path` of object `solid` — the path the face is named by (`b0.near`,
/// `body.b0.far`, `b0.ab`), the object's own name first — or why it has none.  A curved face's is
/// read at the point of it nearest `near`, or at its middle.
pub fn carrier(sk: &Sketch, solid: usize, path: &str, near: Option<[f64; 3]>)
    -> Result<Carrier, String> {
    let object = sk.solids.get(solid).ok_or("there is no such solid")?;
    let rest = path.strip_prefix(&format!("{}.", object.name))
        .ok_or_else(|| format!("`{path}` is no face of `{}`", object.name))?;
    let segs: Vec<&str> = rest.split('.').collect();
    // through bodies by their operands' names, and from a body to the stock it was swept as
    let mut at = solid;
    let mut steps: &[&str] = &segs;
    loop {
        let s = &sk.solids[at];
        let SolidDef::Body { stock, .. } = &s.def else { break };
        // a body's own set, moved out beneath what is in `union` with it (#1929), is a stock of its
        // name too: what is put on it is asked first
        let put = s.operands().into_iter().filter(|&o| sk.solids[o as usize].name != s.name)
            .find_map(|o| crate::solid::past_step(s, &sk.solids[o as usize], steps)
                .filter(|r| !r.is_empty()).map(|r| (o, r)));
        let under = &sk.solids[*stock as usize];
        if under.name == s.name && (put.is_none() || !matches!(under.def, SolidDef::Body { .. })) {
            at = *stock as usize;
            continue;
        }
        let (Some(seg), true) = (steps.first(), steps.len() > 1) else {
            return Err(format!("`{path}` names no face: `{}` is a body", s.name));
        };
        let (o, rest) = put.ok_or_else(|| format!("`{path}` names no face: no `{seg}` in `{}`", s.name))?;
        at = o as usize;
        steps = rest;
    }
    // past the solid the rest is one name, a hole's side's (`slot.ab`) or a family's wall's
    let face = steps.join(".");
    let solid = &sk.solids[at].def;
    if matches!(solid, SolidDef::Family { .. }) {
        if face != "start" && face != "end" {
            let basis = super::family::touching(sk, at, &face, near)
                .map_err(|why| format!("`{path}`: {why}"))?;
            return Ok(Carrier { basis, middle: basis.o, flat: false });
        }
        let (basis, middle) = super::family::cap(sk, at, face == "end")
            .map_err(|why| format!("`{path}`: {why}"))?;
        return Ok(Carrier { basis, middle, flat: true });
    }
    let (SolidDef::Prism { face: fi, .. } | SolidDef::Revolve { face: fi, .. }) = solid else {
        return Err(format!("`{path}`: only a prism's, a revolution's and a face family's faces are \
                            drawn on yet"));
    };
    let f = &sk.faces[*fi as usize];
    let unit = (sk.extent() / 256.0).max(super::REPORT_UNIT);
    let poly = super::face_poly(sk, *fi as usize, unit)
        .ok_or_else(|| format!("`{path}`: its profile is no face to draw on"))?;
    // the edge of the profile, or of a hole in it, that swept the face
    let swept = || {
        f.edges.iter().zip(&f.edge_names)
            .chain(f.holes.iter().flat_map(|h| h.edges.iter().zip(&h.edge_names)))
            .find_map(|(e, n)| (*n == face).then_some(*e))
            .ok_or_else(|| format!("`{path}` names no face"))
    };
    let profile = poly.basis;
    let n = profile.normal();
    let SolidDef::Prism { from, to, draft, .. } = solid else {
        if face == "start" || face == "end" {
            return turn_end(sk, solid, &poly, face == "end").map_err(|why| format!("`{path}` {why}"));
        }
        return turned(sk, solid, swept()?, &poly, near).map_err(|why| format!("`{path}` {why}"));
    };
    let (lo, hi) = (from.value.min(to.value), from.value.max(to.value));
    match face.as_str() {
        "near" | "far" => {
            let d = if face == "near" { hi } else { lo };
            let (cx, cy) = super::ring_centroid(&poly.pts);
            let middle = add(profile.lift(cx, cy), scale(n, d));
            Ok(Carrier { basis: Basis { o: add(profile.o, scale(n, d)), ..profile }, middle,
                         flat: true })
        }
        _ => match swept()? {
            e if e.kind == EntKind::Line => {
                let l = &sk.lines[e.i()];
                let (a, b) = (sk.world_point(l.p1 as usize), sk.world_point(l.p2 as usize));
                let u = crate::plane::unit(sub(b, a))
                    .ok_or_else(|| format!("`{face}` has no length"))?;
                // up the side: along the normal, or into the material as it leaves the face's plane
                let rise = match draft {
                    None => n,
                    Some(_) if lo < 0.0 && hi > 0.0 => {
                        return Err(format!("`{path}` is a drafted side either side of the face's \
                                            plane, two planes under one name: sketch on a cap"));
                    }
                    Some(draft) => {
                        let edges: Vec<EntRef> = f.edges.iter()
                            .chain(f.holes.iter().flat_map(|h| &h.edges)).copied().collect();
                        let (x, y) = super::material_side(sk, &edges, e.i())
                            .ok_or_else(|| format!("`{path}`: its profile is no face to draw on"))?;
                        let into = sub(profile.lift(x, y), profile.o);
                        let lean = draft.value.dtan() * if hi > 0.0 { 1.0 } else { -1.0 };
                        add(n, scale(into, lean))
                    }
                };
                let middle = add(scale(add(a, b), 0.5), scale(rise, (lo + hi) / 2.0));
                let v = crate::plane::unit(rise).unwrap_or(n);
                Ok(Carrier { basis: Basis { u, v, o: a }, middle, flat: true })
            }
            _ if draft.is_some() && lo < 0.0 && hi > 0.0 =>
                Err(format!("`{path}` is a drafted side either side of the face's plane, two \
                             surfaces under one name: sketch on a cap")),
            e if draft.is_some() && round(sk, e).is_none() =>
                Err(format!("`{path}` is a side over a spline drafted: sketch on a flat one, a round \
                             one or a cap")),
            e => match round(sk, e) {
                Some(r) => {
                    let (of, hole) = f.holes.iter().find(|h| h.edges.contains(&e))
                        .map_or((&f.edges, false), |h| (&h.edges, true));
                    let ring = super::profile::loop_poly(sk, of, &[], f.plane, 1e-3 * r.radius);
                    let (up, at) = near.map_or(((lo + hi) / 2.0, None), |p| {
                        let (x, y) = profile.view_coords(p);
                        (dot(sub(p, profile.o), n), Some((x - r.center.0, y - r.center.1)))
                    });
                    let lean = draft.as_ref().map_or(0.0, |d| d.value.dtan());
                    walled(&profile, &r, ring.map(|p| p.pts), hole, at, up, lean)
                        .ok_or_else(|| format!("`{path}` comes to a point there, where no one plane \
                                                touches it"))
                }
                None if e.kind == EntKind::Spline => {
                    let edges: Vec<EntRef> = f.edges.iter()
                        .chain(f.holes.iter().flat_map(|h| &h.edges)).copied().collect();
                    let (up, t) = near.map_or(((lo + hi) / 2.0, middle_of(sk, e.i())), |p| {
                        let (x, y) = profile.view_coords(p);
                        (dot(sub(p, profile.o), n), crate::curve::closest(sk, e.i(), x, y).0)
                    });
                    splined(sk, &profile, e.i(), &edges, t, up)
                        .ok_or_else(|| format!("`{path}` has no one direction there"))
                }
                None => Err(format!("`{path}` is swept by a curve no plane is read touching yet: \
                                     sketch on a flat side or a round one")),
            },
        },
    }
}

/// **An end of a partial turn** (#162): the profile's own plane, where the turn begins, or that
/// plane turned about the axis by what the turn comes to.  In words that follow the face's name, why
/// there is none.
fn turn_end(sk: &Sketch, solid: &SolidDef, poly: &super::profile::FacePoly, end: bool)
    -> Result<Carrier, String> {
    let SolidDef::Revolve { face, axis, sweep, sense } = solid else { unreachable!("a revolution") };
    if sweep.value.abs() >= std::f64::consts::TAU - 1e-9 {
        return Err("names no face: a whole turn stops nowhere".into());
    }
    let b = &poly.basis;
    let (cx, cy) = super::ring_centroid(&poly.pts);
    let middle = b.lift(cx, cy);
    if !end {
        return Ok(Carrier { basis: *b, middle, flat: true });
    }
    let (a, d) = sk.revolve_axis(*face, *axis)
        .map(|(p, q)| (b.lift(p.0, p.1), b.lift(q.0, q.1)))
        .and_then(|(p, q)| Some((p, crate::plane::unit(sub(q, p))?)))
        .ok_or("turns about no line of its profile's plane")?;
    let turn = if *sense == Sense::Cw { -sweep.value } else { sweep.value };
    let (sin, cos) = turn.dsin_cos();
    let turned = |v: [f64; 3]| add(add(scale(v, cos), scale(cross(d, v), sin)),
                                   scale(d, dot(d, v) * (1.0 - cos)));
    let place = |p: [f64; 3]| add(a, turned(sub(p, a)));
    Ok(Carrier { basis: Basis { u: turned(b.u), v: turned(b.v), o: place(b.o) },
                 middle: place(middle), flat: true })
}

/// A circle or an arc of a profile, in the profile's plane: its centre, its radius and the
/// direction of its middle from the centre.
struct RoundEdge {
    center: (f64, f64),
    radius: f64,
    middle: (f64, f64),
}

fn round(sk: &Sketch, e: EntRef) -> Option<RoundEdge> {
    let (center, radius, mid) = match e.kind {
        EntKind::Circle => (sk.circles[e.i()].center, sk.circles[e.i()].radius, 0.0),
        EntKind::Arc => {
            let (a, b) = sk.arc_angles(e.i());
            (sk.arcs[e.i()].center, sk.arcs[e.i()].radius, (a + b) / 2.0)
        }
        _ => return None,
    };
    let (sin, cos) = mid.dsin_cos();
    Some(RoundEdge { center: sk.point_xy(center as usize), middle: (cos, sin),
                     radius: sk.params[radius as usize].value.abs() })
}

/// **Where the plane touching a prism's round side stands** (#162): at the point of it on the side
/// of the centre `at` is (off the centre, in the plane), else at the edge's middle, `up` the
/// normal; facing out of the material, which is inside the loop `ring` or, the loop a hole's,
/// outside it.  A drafted one is a cone, `lean` into the material for each unit off the face's
/// plane; at its tip there is none.
fn walled(profile: &Basis, r: &RoundEdge, ring: Option<Vec<(f64, f64)>>, hole: bool,
          at: Option<(f64, f64)>, up: f64, lean: f64) -> Option<Carrier> {
    let n = profile.normal();
    let w = at.and_then(|(x, y)| {
        let len = x.dhypot(y);
        (len > 0.0).then(|| (x / len, y / len))
    }).unwrap_or(r.middle);
    let on = |k: f64| (r.center.0 + k * r.radius * w.0, r.center.1 + k * r.radius * w.1);
    let (foot, centre) = (on(1.0), profile.lift(r.center.0, r.center.1));
    let within = ring.is_none_or(|pts| super::section::inside_ring(&pts, on(0.98)));
    let foot = profile.lift(foot.0, foot.1);
    let side = if within == hole { -1.0 } else { 1.0 };
    let out = scale(sub(foot, centre), side / r.radius);
    // how far into the material the side has gone by `up`, and how it runs there
    let moved = lean * up.abs();
    if r.radius - side * moved <= 1e-9 * r.radius {
        return None;
    }
    let v = crate::plane::unit(add(n, scale(out, -lean * if up < 0.0 { -1.0 } else { 1.0 })))?;
    let o = add(add(foot, scale(n, up)), scale(out, -moved));
    Some(Carrier { basis: Basis { u: cross(n, out), v, o }, middle: o, flat: false })
}

/// The parameter a spline is at half way along what it is drawn over.
fn middle_of(sk: &Sketch, i: usize) -> f64 {
    let (a, b) = crate::curve::domain(sk, i);
    0.5 * (a + b)
}

/// **Where the plane touching a prism's side over spline `i` stands** (#162): over the curve at
/// `t`,
/// `up` the profile's normal, facing out of the material of the face `edges` bound.
fn splined(sk: &Sketch, profile: &Basis, i: usize, edges: &[EntRef], t: f64, up: f64)
    -> Option<Carrier> {
    let f = crate::curve::eval(sk, i, t);
    let n = profile.normal();
    let run = crate::plane::unit(sub(profile.lift(f.d1.0, f.d1.1), profile.o))?;
    let left = super::profile::material_left(sk, edges, EntRef::spline(i), t).unwrap_or(true);
    let u = if left { run } else { scale(run, -1.0) };
    let o = add(profile.lift(f.p.0, f.p.1), scale(n, up));
    // `u × n` is on the right of the way `u` runs, and the material on its left
    Some(Carrier { basis: Basis { u, v: n, o }, middle: o, flat: false })
}

/// **Where the plane touching what a revolution's edge sweeps stands** (#162 F5): at the point of
/// the face nearest `near` — read in the half plane through the axis `near` stands in, where the
/// face is the edge itself — with `u` round the axis and `v` along the edge.  A line square to the
/// axis sweeps a flat.  In words that follow the face's name, why there is none.
fn turned(sk: &Sketch, solid: &SolidDef, edge: EntRef, poly: &super::profile::FacePoly,
          near: Option<[f64; 3]>) -> Result<Carrier, String> {
    let SolidDef::Revolve { face, axis, sweep, sense } = solid else { unreachable!("a revolution") };
    let b = &poly.basis;
    let line = sk.revolve_axis(*face, *axis).map(|(p, q)| (b.lift(p.0, p.1), b.lift(q.0, q.1)));
    let (a, d) = line.and_then(|(p, q)| Some((p, crate::plane::unit(sub(q, p))?)))
        .ok_or("turns about no line of its profile's plane")?;
    // the profile's own half plane: `side` from the axis toward the profile
    let (cx, cy) = super::ring_centroid(&poly.pts);
    let side = cross(d, b.normal());
    let side = if dot(sub(b.lift(cx, cy), a), side) < 0.0 { scale(side, -1.0) } else { side };
    let meridian = |p: (f64, f64)| {
        let q = sub(b.lift(p.0, p.1), a);
        [dot(q, d), dot(q, side)]
    };
    // the half plane `near` stands in, and where in it; with nothing said, the middle of the turn
    let (out, at) = match near.map(|p| sub(p, a)) {
        Some(q) => {
            let along = dot(q, d);
            let off = sub(q, scale(d, along));
            (crate::plane::unit(off), Some([along, dot(off, off).sqrt()]))
        }
        None => (None, None),
    };
    let half = if *sense == Sense::Cw { -0.5 } else { 0.5 } * sweep.value;
    let (sin, cos) = half.dsin_cos();
    let out = out.unwrap_or_else(|| add(scale(side, cos), scale(cross(d, side), sin)));
    // the edge's own point nearest there, and its direction
    let (o, along) = match edge.kind {
        EntKind::Line => {
            let l = &sk.lines[edge.i()];
            let [p, q] = [l.p1, l.p2].map(|p| meridian(sk.point_xy(p as usize)));
            let v = [q[0] - p[0], q[1] - p[1]];
            let len = v[0].dhypot(v[1]);
            if !(len > 0.0) { return Err("is swept by a line of no length".into()); }
            // run so the plane faces away from the axis
            let v = v.map(|x| x / if v[0] < 0.0 { -len } else { len });
            let t = at.map_or(if q[0] < p[0] { -len } else { len } / 2.0, |m| (m[0] - p[0]) * v[0] + (m[1] - p[1]) * v[1]);
            ([p[0] + t * v[0], p[1] + t * v[1]], v)
        }
        EntKind::Spline => {
            let i = edge.i();
            let t = at.map_or(middle_of(sk, i), |m| {
                // the half plane's place in the profile's own coordinates
                let p = b.view_coords(add(a, add(scale(d, m[0]), scale(side, m[1]))));
                crate::curve::closest(sk, i, p.0, p.1).0
            });
            let f = crate::curve::eval(sk, i, t);
            let (p, q) = (meridian(f.p), meridian((f.p.0 + f.d1.0, f.p.1 + f.d1.1)));
            let v = [q[0] - p[0], q[1] - p[1]];
            let len = v[0].dhypot(v[1]);
            if !(len > 0.0) { return Err("has no one direction there".into()); }
            // run so the plane faces away from the axis
            (p, v.map(|x| x / if v[0] < 0.0 { -len } else { len }))
        }
        _ => {
            let r = round(sk, edge).ok_or("is swept by a curve that is no circle: sketch on a flat \
                                           face or a round one")?;
            let c = meridian(r.center);
            let mid = meridian((r.center.0 + r.middle.0, r.center.1 + r.middle.1));
            let mid = [mid[0] - c[0], mid[1] - c[1]];
            let w = at.map_or(mid, |m| [m[0] - c[0], m[1] - c[1]]);
            let len = w[0].dhypot(w[1]);
            let w = if len > 0.0 { w.map(|x| x / len) } else { mid };
            ([c[0] + r.radius * w[0], c[1] + r.radius * w[1]], [w[1], -w[0]])
        }
    };
    let flat = edge.kind == EntKind::Line && along[0].abs() < 1e-12;
    let tip = matches!(edge.kind, EntKind::Line | EntKind::Spline) && !flat;
    if tip && o[1].abs() <= 1e-9 * o[0].abs().max(1.0) {
        return Err("comes to a point there, where no one plane touches it".into());
    }
    let place = |q: [f64; 2]| add(scale(d, q[0]), scale(out, q[1]));
    let o = add(a, place(o));
    Ok(Carrier { basis: Basis { u: cross(d, out), v: place(along), o }, middle: o, flat })
}
