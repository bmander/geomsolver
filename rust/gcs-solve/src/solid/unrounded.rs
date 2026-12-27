//! **Rounds taken off a body, built exactly** (#993, `std.rounds`' `sharp`): the word puts back what
//! each round took off the edge its two walls make — the points within both walls' sides and past
//! the round, between where the round ends, whose nearest point of the round's surface is on the
//! round itself — and, of a round in a foot, takes away what it filled, every side turned round.
//! This module recognises those regions by what their terms say, never by the word that wrote
//! them, and builds every one a body has among its terms as one construction: the kernel takes the
//! rounds' faces out of the body its other terms make and runs the faces round each on until they
//! meet (`cad_kernel::taken_out`, the recipe's `Body::taken_out`).  One, because each wall is then
//! one face again under its own name, where a corner united to the body leaves it in pieces, and
//! because rounds that meet one another have no walls of their own between them.
//!
//! The rounds are named to the kernel by a point well inside each (`brep::query::face_points`).
//! What it builds stands only where the regions' own field agrees with it beside every face made or
//! taken (`gate`).  Refused by name: a round that goes on into a face neither listed as one nor a
//! wall, another term of the body reading the same faces, and what the kernel cannot close.
use crate::brep::query::{Located, Place};
use crate::brep::topo::Brep;
use crate::model::{FaceRef, RegionShape, RegionTerm, Sketch, SolidDef, Target};
use crate::space::{add, norm, scale, sub};
use crate::vocab::Cmp;
use super::faces::BodyFaces;
use std::collections::BTreeSet;
use std::rc::Rc;

type V = [f64; 3];

/// The rounds taken off a body, built (model units): a point well inside each of their faces.
#[derive(Clone, Debug)]
pub struct Unrounded {
    pub out: Vec<V>,
    /// Each face run on past the end of its own surface, along its tangent there, and the round it
    /// ended at: what no file says, so what a drawing is told of (`N081`).
    pub run_on: Vec<RunOn>,
}

/// A face whose surface ends where a round began, run on (`Unrounded::run_on`): the two as a
/// message names them.
#[derive(Clone, Debug, PartialEq)]
pub struct RunOn { pub wall: String, pub round: String }

/// What a region gives back or takes away at a round.
struct Corner<'a> {
    round: &'a FaceRef,
    /// The two walls the round lies between, and any other the region is held to the side of.
    walls: Vec<&'a FaceRef>,
    /// Whether it is given back (the corner a round took off), or taken away (a foot's filling).
    given: bool,
}

/// `t` held at nothing, no more than its shape and which way.
fn plain(t: &RegionTerm) -> bool {
    t.lo.free.is_none() && t.lo.c == 0.0 && t.hi.is_none() && t.grow.is_none()
}

/// The face the distance `t` holds to nothing is from: `q in F`'s (`surface` false), or `q in
/// boundary(F.side)`'s.
fn held(t: &RegionTerm, surface: bool) -> Option<&FaceRef> {
    let RegionShape::Measured { of } = &t.shape else { return None };
    match &of[..] {
        [(Target::Face(f), c)] if *c > 0.0 && t.cmp == Cmp::Le && plain(t) && f.surface == surface && !f.smooth => Some(f),
        _ => None,
    }
}

/// The two faces whose edge's ends `t` keeps between (`within`), `p in { q | q in F; q in G
/// }.ends`, or past.
fn ends(t: &RegionTerm, within: bool) -> Option<[&FaceRef; 2]> {
    let RegionShape::Ends { edge } = &t.shape else { return None };
    let Target::Set { terms, .. } = &**edge else { return None };
    let [a, b] = &terms[..] else { return None };
    (t.cmp == if within { Cmp::Le } else { Cmp::Ge } && plain(t)).then(|| Some([held(a, false)?, held(b, false)?]))?
}

/// The wall `t` bounds by where its edge with the round `g` ends.
fn wall_ends<'a>(t: &'a RegionTerm, g: &FaceRef, within: bool) -> Option<&'a FaceRef> {
    match ends(t, within)? {
        [a, b] if a == g => Some(b),
        [a, b] if b == g => Some(a),
        _ => None,
    }
}

/// `terms` read as what a round took off its edge or filled of a foot, where they are.
fn corner(terms: &[RegionTerm]) -> Option<Corner<'_>> {
    // no farther from the round than from its surface between the round's ends
    let (nearer, reach) = terms.iter().find_map(|t| {
        let RegionShape::Measured { of } = &t.shape else { return None };
        match &of[..] {
            [(Target::Face(g), c), (Target::Set { terms, .. }, d)]
            | [(Target::Set { terms, .. }, d), (Target::Face(g), c)]
                if *c > 0.0 && c + d == 0.0 && t.cmp == Cmp::Le && plain(t) && !g.surface && !g.smooth => Some((g, &terms[..])),
            _ => None,
        }
    })?;
    let g = nearer;
    let same = |f: &FaceRef| f.solid == g.solid && f.path == g.path;
    // between two walls, short of where the round's edges with them end; or a ball's among three
    if reach.iter().filter(|t| held(t, true).is_some_and(same)).count() != 1 { return None }
    let between: Vec<&FaceRef> = reach.iter().filter_map(|t| wall_ends(t, g, true)).collect();
    if between.len() + 1 != reach.len() || !matches!(between.len(), 0 | 2) { return None }
    // the sides it is held to: the walls' one way, the round's the other
    let mut sides: Vec<(&FaceRef, Cmp)> = Vec::new();
    let mut kept: Vec<&FaceRef> = Vec::new();
    for t in terms {
        match &t.shape {
            RegionShape::FaceSide { face } if plain(t) && !face.surface && !face.smooth
                && matches!(t.cmp, Cmp::Le | Cmp::Ge) => sides.push((face, t.cmp)),
            RegionShape::Ends { .. } => kept.push(wall_ends(t, g, true)?),
            RegionShape::Measured { .. } => {}
            _ => return None,
        }
    }
    if sides.len() + kept.len() + 1 != terms.len() || !between.iter().all(|w| kept.contains(w)) {
        return None;
    }
    let (of_round, walls): (Vec<_>, Vec<_>) = sides.into_iter().partition(|(f, _)| *f == g);
    let [(_, past)] = of_round[..] else { return None };
    let within = if past == Cmp::Ge { Cmp::Le } else { Cmp::Ge };
    let walls: Vec<&FaceRef> = walls.into_iter().map(|(f, c)| (c == within && f.solid == g.solid).then_some(f))
        .collect::<Option<_>>()?;
    let apart = walls.iter().enumerate().all(|(i, w)| !walls[..i].contains(w));
    (apart && (walls.len() == 2 || between.is_empty() && !walls.is_empty()) && kept.iter().all(|w| walls.contains(w))).then_some(Corner { round: g, walls, given: past == Cmp::Ge })
}

/// Region `solid` read as one of the rounds taken off a body it is a term of (`corner`): the body.
pub fn of_body(sk: &Sketch, solid: usize) -> Option<usize> {
    let SolidDef::Region { terms, .. } = &sk.solids.get(solid)?.def else { return None };
    let c = corner(terms)?;
    let body = c.round.solid as usize;
    let SolidDef::Body { on, through, .. } = &sk.solids.get(body)?.def else { return None };
    (if c.given { on } else { through }).contains(&(solid as u32)).then_some(body)
}

/// The face region `solid` takes off its body as a round, where it is one (`of_body`).
pub fn round(sk: &Sketch, solid: usize) -> Option<&FaceRef> {
    of_body(sk, solid)?;
    let SolidDef::Region { terms, .. } = &sk.solids[solid].def else { return None };
    corner(terms).map(|c| c.round)
}

/// The terms of `body` that take a round off it, in the order it lists them.
fn among(sk: &Sketch, body: usize) -> Vec<usize> {
    let SolidDef::Body { on, through, .. } = &sk.solids[body].def else { return Vec::new() };
    on.iter().chain(through).map(|&o| o as usize).filter(|&o| of_body(sk, o) == Some(body)).collect()
}

/// Region `solid`'s body with its rounds taken off, where the region is one of what they took or
/// filled (`None` otherwise): the construction every such term of the body shares, or why it stands
/// not.  Remembered by the body, against its stratum and every such term (`Caches::unrounded`).
pub fn built(sk: &Sketch, solid: usize) -> Option<Result<Rc<Unrounded>, String>> {
    of_body(sk, solid).and_then(|body| taken_off(sk, body))
}

/// Body `body`'s rounds taken off, where a term of it says so (`built`).
pub fn taken_off(sk: &Sketch, body: usize) -> Option<Result<Rc<Unrounded>, String>> {
    Some(match asked(sk, body)? {
        Ok((terms, faces, key)) => sk.caches.unrounded.get_or(body, key, || construction(sk, body, &terms, &faces).map(Rc::new)),
        Err(e) => Err(e),
    })
}

/// Whether region `solid`'s body is remembered with its rounds taken off, built and held to its
/// terms: false while it is being built, whose gate reads the region itself.
pub fn known(sk: &Sketch, solid: usize) -> bool {
    let Some(body) = of_body(sk, solid) else { return false };
    let Some(Ok((_, _, key))) = asked(sk, body) else { return false };
    matches!(sk.caches.unrounded.get(body, &key), Some(Ok(_)))
}

/// What body `body`'s construction is made of, where a term of it takes a round off: every such
/// term, the faces they read, and the key it is remembered against.
#[allow(clippy::type_complexity)]
fn asked(sk: &Sketch, body: usize) -> Option<Result<(Vec<usize>, std::sync::Arc<BodyFaces>, super::MemoKey), String>> {
    let terms = among(sk, body);
    let &first = terms.first()?;
    let faces = match super::faces::cached(sk, body) {
        Ok(f) => f,
        Err(e) => return Some(Err(e)),
    };
    let key = terms[1..].iter().fold(super::MemoKey::lowered(sk, first, faces.clone()),
        |k, &t| k.and(super::MemoKey::lowered(sk, t, faces.clone())));
    Some(Ok((terms, faces, key)))
}

/// Where two of `body`'s faces share an edge: whether one goes on into the other there without an
/// edge a person would name (`BodyFaces::seam`).
fn beside(faces: &BodyFaces, fi: usize) -> Vec<(usize, bool)> {
    faces.edges_of(fi).iter().flat_map(|&e| faces.faces_of(e).iter().map(move |&g| (g, faces.seam(e))))
        .filter(|&(g, _)| g != fi).collect()
}

fn construction(sk: &Sketch, body: usize, terms: &[usize], faces: &BodyFaces) -> Result<Unrounded, String> {
    if !super::EVALUATES {
        return Err(super::UNEVALUATED.into());
    }
    let regions = terms.iter().map(|&t| {
        let SolidDef::Region { terms, .. } = &sk.solids[t].def else { unreachable!("read as a region") };
        corner(terms).expect("read as a corner")
    }).collect::<Vec<_>>();
    let indices = |f: &FaceRef| faces.faces(f);
    let rounds: BTreeSet<usize> = regions.iter().flat_map(|c| indices(c.round)).collect();
    let walls: BTreeSet<usize> = regions.iter().flat_map(|c| c.walls.iter().flat_map(|w| indices(w))).collect();
    if let Some(&both) = rounds.intersection(&walls).next() {
        // a round between two rounds is listed as one, and its walls are what those lie between
        return Err(format!("{} is listed both as a round and as a wall", told(faces, faces.brep().0, both)));
    }
    // a round goes on into nothing but its walls and the other rounds taken off with it
    for &g in &rounds {
        if let Some((other, _)) = beside(faces, g).into_iter().find(|(o, seam)| *seam && !rounds.contains(o) && !walls.contains(o)) {
            return Err(format!("{} goes on into {}, which is neither a round listed with it nor a wall: list it as whichever \
                                it is", told(faces, faces.brep().0, g), told(faces, faces.brep().0, other)));
        }
    }
    // what else reads the faces reads the body with its rounds on
    if let SolidDef::Body { on, through, .. } = &sk.solids[body].def {
        for &o in on.iter().chain(through) {
            let o = o as usize;
            let SolidDef::Region { terms: other, .. } = &sk.solids[o].def else { continue };
            if terms.contains(&o) { continue }
            let read = other.iter().flat_map(|t| t.shape.faces()).filter(|f| f.solid as usize == body)
                .flat_map(|f| indices(f)).find(|i| rounds.contains(i) || walls.contains(i));
            if let Some(i) = read {
                return Err(format!("another term of `{}` reads {} as well, which its rounds are taken off beside: write it over \
                                    the body this makes (`then := solid({})`)", sk.solid_name(body), told(faces, faces.brep().0, i),
                                    sk.solid_name(body)));
            }
        }
    }
    let (b, ..) = faces.brep();
    // each with the flat ends its own fill left on the faces it ends on
    let gone: Vec<usize> = rounds.iter().flat_map(|&g| std::iter::once(g).chain(faces.caps_of(g)))
        .collect::<BTreeSet<_>>().into_iter().collect();
    let points = crate::brep::query::face_points(b, &gone).map_err(|why| format!("its rounds not found: {why}"))?;
    let points = gone.iter().zip(points).map(|(&fi, q)|
        q.ok_or_else(|| format!("no point of {} is found inside it", faces.said(fi)))).collect::<Result<Vec<_>, _>>()?;
    let after = crate::brep::recipe::rounds_out(b, &points, 0.0).map_err(|e| {
        let e = crate::vocab::public_words(&e.to_string());
        // the two walls a lone round lies between, as the word names them
        match &regions[..] {
            _ if rounds.len() == 1 => {
                let g = *rounds.first().expect("one");
                let w: Vec<String> = beside(faces, g).into_iter().map(|(i, _)| i).filter(|i| walls.contains(i))
                    .collect::<BTreeSet<_>>().into_iter().map(|i| told(faces, b, i)).collect();
                format!("{} do not meet past {}: {e}", w.join(" and "), told(faces, b, g))
            }
            _ => format!("the walls do not meet past the {} rounds taken off: {e}", rounds.len()),
        }
    })?;
    gate(sk, terms, &regions, faces, &after)?;
    let run_on = run_on(faces, b, &after, &rounds);
    Ok(Unrounded { out: points.into_iter().map(|q| faces.back(q)).collect(), run_on })
}

/// Face `i` as a message tells it from the others: by its path, or — a file's face, which no path
/// reaches — by what it lies on and a point of it.
fn told(faces: &BodyFaces, b: &Brep, i: usize) -> String {
    let said = faces.said(i);
    let Some(of) = said.strip_prefix("a face of ") else { return said };
    let at = crate::brep::query::face_points(b, &[i]).ok().and_then(|p| p[0]).map(|q| faces.back(q))
        .map_or(String::new(), |p| format!(" through ({:.3}, {:.3}, {:.3})", p[0], p[1], p[2]));
    format!("the {} face of {of}{at}", b.faces()[i].surface.kind())
}

/// The faces beside the rounds whose surfaces the kernel ran on past their own ends.
fn run_on(faces: &BodyFaces, before: &Brep, after: &Brep, rounds: &BTreeSet<usize>) -> Vec<RunOn> {
    let mut out: Vec<RunOn> = Vec::new();
    for &g in rounds {
        for i in beside(faces, g).into_iter().map(|(i, _)| i).filter(|i| !rounds.contains(i)).collect::<BTreeSet<_>>() {
            let f = &before.faces()[i];
            // (a face the body no longer has, a round's flat end, was run on nowhere)
            let mut now = after.faces().iter().filter(|h| h.name == f.name).peekable();
            if now.peek().is_none() || now.any(|h| h.surface == f.surface) { continue }
            let r = RunOn { wall: told(faces, before, i), round: told(faces, before, g) };
            if !out.iter().any(|o| o.wall == r.wall) { out.push(r) }
        }
    }
    out
}

/// How many places on the rounds are probed from, about.
const PROBES: usize = 120;

/// **The gate**: the body the kernel made (`after`, in the millimetres `faces` stands in) and the
/// one its terms say — the body as its other terms make it, with every corner given back and every
/// foot's filling taken away — agree either side of where each round was, half way from it to the
/// boundary made in its place, and a little either side of that.
fn gate(sk: &Sketch, terms: &[usize], regions: &[Corner], faces: &BodyFaces, after: &Brep) -> Result<(), String> {
    let (before, ..) = faces.brep();
    let (tol, size) = (crate::brep::geom::tolerance(before.size()), before.size());
    let fields = terms.iter().map(|&t| super::MaterialField::read(sk, t, super::cad::AXIS_TOLERANCE).map_err(|e| e.to_string()))
        .collect::<Result<Vec<_>, String>>()?;
    let (was, now) = (Located::new(before, tol), Located::new(after, tol));
    // what the terms say of a point: none where the body's own boundary cannot place it
    let material = |q: V| -> Option<bool> {
        let mut m = match was.solid_place(q) { Place::In => true, Place::Out => false, _ => return None };
        let p = faces.back(q);
        for (f, c) in fields.iter().zip(regions) {
            // (each cornered region is given and then each foot's taken: no point is of both)
            if m != c.given && f.side(p) <= 0.0 { m = c.given }
        }
        Some(m)
    };
    // the places probed from: on each round, at every triangle of a mesh of it
    let mesh = crate::brep::mesh::mesh(before, 1e-3 * size, 0.2).map_err(String::from)?;
    let gone: BTreeSet<usize> = regions.iter().flat_map(|c| faces.faces(c.round)).collect();
    let places: Vec<(usize, V, f64)> = mesh.tris.iter().zip(&mesh.of).filter(|(_, f)| gone.contains(&(**f as usize)))
        .flat_map(|(t, &f)| {
            let t = t.map(|i| mesh.pts[i as usize]);
            let across = norm(crate::space::cross(sub(t[1], t[0]), sub(t[2], t[0]))).sqrt();
            (0..3).map(move |k| {
                let q = add(scale(t[k], 0.6), scale(add(t[(k + 1) % 3], t[(k + 2) % 3]), 0.2));
                (f as usize, q, across)
            })
        }).collect();
    let mut wrong: Option<(V, usize)> = None;
    let (mut probed, mut reached, mut still) = (0, 0, None);
    for &(f, q, across) in places.iter().step_by(places.len().div_ceil(PROBES).max(1)) {
        let face = &before.faces()[f];
        let q = face.surface.point(face.surface.inverse(q));
        let Some(n) = face.outward(q) else { continue };
        let least = 20.0 * tol;
        let mut d = (2e-3 * size).min(0.1 * across).max(least);
        // the way the boundary went: out, past a corner given back, or in, past a foot's filling —
        // read nearer the round where, beside a wall it runs into, it went less than `d`
        let out = loop {
            match (now.solid_place(add(q, scale(n, d))), now.solid_place(sub(q, scale(n, d)))) {
                (Place::In, Place::In) => break Some(n),
                (Place::Out, Place::Out) => break Some(scale(n, -1.0)),
                _ if d <= least => break None,
                _ => d = (0.25 * d).max(least),
            }
        };
        let Some(out) = out else { still = still.or(Some(f)); continue };
        // how far off it is now
        let mut reach = 4.0 * d;
        let far = loop {
            if let Some(h) = now.last_crossed(q, out, reach) { break Some(h) }
            reach *= 2.0;
            if reach > 2.0 * size { break None }
        };
        let mut at = vec![d, -d];
        if let Some(h) = far {
            reached += 1;
            let e = d.min(0.1 * h);
            at.extend([0.5 * h, h - e, h + e]);
        }
        for t in at {
            let p = add(q, scale(out, t));
            let expected = match now.solid_place(p) { Place::In => true, Place::Out => false, _ => continue };
            let Some(m) = material(p) else { continue };
            probed += 1;
            if m != expected {
                let n = wrong.map_or(0, |(_, n)| n);
                wrong = Some((wrong.map_or(faces.back(p), |(p, _)| p), n + 1));
            }
        }
    }
    match wrong {
        _ if reached == 0 && still.is_some() => Err(format!("{} is still a boundary once it is taken off",
            faces.said(still.unwrap_or(0)))),
        _ if reached == 0 => Err("no point beside the rounds taken off could be read against their terms".to_string()),
        Some((p, n)) => Err(format!("its exact construction disagrees with the field at [{:.6}, {:.6}, {:.6}] ({n} of {probed} \
                                     probes)", p[0], p[1], p[2])),
        None => Ok(()),
    }
}
