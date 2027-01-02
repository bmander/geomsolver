//! **The faces of a body, read as sets** (#183 F1, F7, F9): a region's body that names a face of
//! a solid (`p inside pad.plate.near`, `distance(p, block.near)`) reads it off the solid's exact
//! boundary as the faces stand in it.  A face is its patch (the trimmed face) and has a surface
//! (`F.surface`, the whole plane or cylinder it lies on); `inside F` is the surface's side the
//! material is on.
//!
//! **The stratum** (F6): a region that reads a body's faces and is a term of that body reads the
//! body as made by the terms that do not read it, so a round never reads its own faces or
//! another round's over the same body — but for one whose faces it names by the name its
//! statement was given, which it reads the body as that one leaves it (`layers`, [0.149]).
use crate::model::{FaceRef, RegionShape, RegionTerm, Sketch, SolidDef, Target};
use std::collections::BTreeSet;

mod body;
mod flush;
mod layers;
mod lays;
mod meets;
mod path;
pub(crate) use body::along_run;
pub use body::{not_one_body, one_body, reading, BodyFaces, Bound, EndBy, Level, Read, Reading, SectionSize};
pub(crate) use body::TANGENT;
pub use flush::Flush;
pub use layers::layer;
pub use lays::Lays;
pub use meets::{nameless, Meeting, Meets};
pub use path::{face_paths, face_source, one_body_of, FacePath, FaceSource};
pub(crate) use path::uses_naming;
pub use path::same_step;
pub(crate) use path::{face_primitive, faces_reached};

/// Whether `body`'s faces as its readers read them (`BodyFaces::read`) are the faces of the whole
/// body: none of its terms reads them, so its stratum leaves nothing out (`without`).  Its terms,
/// by what each is made of, and never what a tool among them is ended by: that is the material of
/// every body the tool cuts, `body` grown among it, and no term of `body` (#1904).
pub fn stratum_is_whole(sk: &Sketch, body: usize) -> bool {
    let (mut pending, mut terms) = (vec![body], BTreeSet::new());
    while let Some(i) = pending.pop() {
        if i < sk.solids.len() && terms.insert(i) {
            pending.extend(sk.solids[i].operands().into_iter().map(|o| o as usize));
        }
    }
    readers_of(sk, body).is_disjoint(&terms)
}

/// **How far a face of `body` may stand off its surface as it is read** (#1974, model units): the
/// tolerance a file of it is held to, where a sweep cuts it, whose cut leaves fitted faces
/// (`exact::swept_as_made`); `None` of any other body, whose surfaces are exact.
pub fn fitted(sk: &Sketch, body: usize) -> Option<f64> {
    crate::brep::export::held_to(sk, body, None).map(|t| t.millimetres / super::cad::millimetres(sk))
}

/// The solids that read the faces of `body`: the regions whose terms read them, and the bodies
/// standing on one (a shell's cavity, the body within its faces less each wall cut from it).
pub fn readers_of(sk: &Sketch, body: usize) -> BTreeSet<usize> {
    (0..sk.solids.len()).filter(|&i| reads_faces_of(sk, i, body)).collect()
}

/// **A solid over faces it makes** (#993): a region that reads the faces of a body made with it —
/// its own, or another's that is — whose boundary would be read to make that boundary.  Never a
/// term of the body it reads: a body's readers are taken out of what they read (`without`), so a
/// round of `part`'s edges acts on `part`.  The first found, or none.
pub fn reads_itself(sk: &Sketch) -> Option<usize> {
    // the bodies whose faces region `r` reads
    let read = |r: usize| -> Vec<usize> {
        let SolidDef::Region { terms, .. } = &sk.solids[r].def else { return Vec::new() };
        let of: BTreeSet<usize> = terms.iter().flat_map(|t| t.shape.entities())
            .filter(|e| e.kind == crate::model::EntKind::Solid && e.i() < sk.solids.len())
            .map(|e| e.i()).collect();
        of.into_iter().collect()
    };
    // the regions that read faces and make the body `b` as its readers read it
    let made_of = |b: usize| -> Vec<usize> {
        let late = readers_of(sk, b);
        let (mut pending, mut seen, mut out) = (vec![b], BTreeSet::new(), Vec::new());
        while let Some(s) = pending.pop().filter(|s| *s < sk.solids.len()) {
            if (s != b && late.contains(&s)) || !seen.insert(s) {
                continue;
            }
            if matches!(sk.solids[s].def, SolidDef::Region { .. }) && !read(s).is_empty() {
                out.push(s);
            }
            pending.extend(sk.solids[s].operands().into_iter().map(|o| o as usize));
        }
        out
    };
    // each body the regions read is walked once, what it is made of read in turn, and a body
    // reached again on its own walk is read to be made
    let mut walked = vec![false; sk.solids.len()];
    for r in 0..sk.solids.len() {
        for b in read(r) {
            if walked[b] {
                continue;
            }
            let mut walk: Vec<(usize, Vec<(usize, usize)>)> = Vec::new();
            let next = |b: usize| -> Vec<(usize, usize)> {
                made_of(b).into_iter().flat_map(|r| read(r).into_iter().map(move |c| (r, c))).collect()
            };
            walked[b] = true;
            walk.push((b, next(b)));
            while let Some((_, left)) = walk.last_mut() {
                let Some((by, c)) = left.pop() else {
                    walk.pop();
                    continue;
                };
                if walk.iter().any(|(on, _)| *on == c) {
                    return Some(by);
                }
                if !walked[c] {
                    walked[c] = true;
                    walk.push((c, next(c)));
                }
            }
        }
    }
    None
}

/// Whether solid `i` reads the faces of `body` (`readers_of`'s test): a region whose terms read
/// them, or a body other than `body` whose stock does, so every term it has acts on what they
/// read.  A body's layer stands on the layer beneath, whose faces are its own, so reads nothing.
pub(crate) fn reads_faces_of(sk: &Sketch, i: usize, body: usize) -> bool {
    let mut at = i;
    // a stock is made before what stands on it, so the walk ends; the bound is a guard alone
    for _ in 0..=sk.solids.len() {
        match &sk.solids[at].def {
            SolidDef::Region { terms, .. } => return terms.iter().any(|t| reads_body(&t.shape, body)),
            SolidDef::Body { stock, .. } if at != body && *stock as usize != body => at = *stock as usize,
            _ => return false,
        }
    }
    false
}

/// The steps the sweeps cutting body `body` are named by from it (`step_through`): what a path of a
/// face one of them cuts goes on from.
pub(crate) fn sweep_steps(sk: &Sketch, body: usize) -> Vec<String> {
    let SolidDef::Body { through, .. } = &sk.solids[body].def else { return Vec::new() };
    through.iter().filter(|&&c| super::cad::contains_sweep(sk, c as usize))
        .map(|&c| super::step_through(&sk.solids[body], &sk.solids[c as usize])).collect()
}

/// Whether solid `i`, one that reads the faces of `body` (`reads_faces_of`), names one that an operand of
/// it made: by a path going on from one of `steps`, the operands' own (`step_through`).
pub(crate) fn reads_operand(sk: &Sketch, i: usize, body: usize, steps: &[String]) -> bool {
    let mut at = i;
    for _ in 0..=sk.solids.len() {
        match &sk.solids[at].def {
            SolidDef::Region { terms, .. } => return terms.iter().flat_map(|t| t.shape.faces())
                .filter(|f| f.solid as usize == body).flat_map(|f| f.path.paths())
                .any(|p| steps.iter().any(|s| p.join(".").strip_prefix(s.as_str()).is_some_and(|r| r.starts_with('.')))),
            SolidDef::Body { stock, .. } if at != body => at = *stock as usize,
            _ => return false,
        }
    }
    false
}

/// Whether a term's shape reads the faces of `body`: `body` among the solids of
/// `RegionShape::entities`, sought without gathering them, and no further than the first.  A
/// drawing rounded all over asks it of every region for every `cached` key, so the gathering was
/// most of the asking.
fn reads_body(shape: &RegionShape, body: usize) -> bool {
    let solid = |e: &crate::model::EntRef| e.kind == crate::model::EntKind::Solid && e.i() == body;
    match shape {
        RegionShape::Ball { .. } | RegionShape::Cylinder { .. } | RegionShape::Cone { .. }
        | RegionShape::Sheet { .. } | RegionShape::Section { .. } | RegionShape::Enclosed { .. }
        | RegionShape::Swept { .. } => false,
        RegionShape::Plane { along, .. } => solid(along),
        RegionShape::Measured { of } => of.iter().any(|(t, _)| target_reads_body(t, body)),
        RegionShape::FaceSide { face } => face.solid as usize == body,
        RegionShape::Angle { a, b } => a.solid as usize == body || b.solid as usize == body,
        RegionShape::Ends { edge } | RegionShape::Reach { edge } => target_reads_body(edge, body),
        RegionShape::Outside { set } => target_reads_body(set, body),
        RegionShape::Join { of } => of.iter().any(|t| target_reads_body(t, body)),
    }
}

/// `reads_body` of what a measurement measures (`Target::entities`' solids).
fn target_reads_body(t: &Target, body: usize) -> bool {
    match t {
        Target::Ent(e) => e.kind == crate::model::EntKind::Solid && e.i() == body,
        Target::Face(face) => face.solid as usize == body,
        Target::Set { terms, .. } => terms.iter().any(|t| reads_body(&t.shape, body)),
    }
}

/// **The stratum's order** (#183 F6): body `body`'s fills `on` and cuts `cut` as
/// `[on, cut, on_late, cut_late]`, the late ones those reading its faces (`readers_of`), which act
/// on the body the rest make, after them, fills then cuts — the order the field, the recipe and the
/// native host apply them in.
pub fn stratum(sk: &Sketch, body: usize, on: impl IntoIterator<Item = u32>, cut: impl IntoIterator<Item = u32>)
    -> [Vec<u32>; 4] {
    // each term asked, rather than every solid of the drawing gathered into a set first
    let late = |o: &u32| reads_faces_of(sk, *o as usize, body);
    let (on_late, on): (Vec<u32>, Vec<u32>) = on.into_iter().partition(late);
    let (cut_late, cut): (Vec<u32>, Vec<u32>) = cut.into_iter().partition(late);
    [on, cut, on_late, cut_late]
}

/// The drawing with `readers`, the solids that read the faces of `body`, taken out of every body's
/// terms: the stratum they read.
///
/// **And no tool is ended there by what stands on it** (#1904): a body whose material is made from
/// `body` — `body` grown, a lid drawn off its faces — is none of the stratum, and is left there with
/// no cut and no set kept with it.  A tool with no end of its own (`document::evaluation_operands`)
/// that cuts both is ended by the material of both; read to make the stratum, that material would
/// be read off the stratum it makes.
fn without(sk: &Sketch, body: usize, readers: &BTreeSet<usize>) -> Result<Sketch, String> {
    // what it builds of the bodies beneath is the drawing's own (#994): its memos are shared, each
    // entry read only where its solid reads as it does in the drawing — a body's lists of terms
    // are read by every key reaching it, so nothing reached through one changed here is shared
    let mut out = sk.clone_with(sk.caches.shared());
    for (i, s) in out.solids.iter_mut().enumerate() {
        // a reader is none of the stratum: what it stands on is its own
        if readers.contains(&i) {
            continue;
        }
        if let SolidDef::Body { stock, on, through, bound } = &mut s.def {
            if readers.contains(&(*stock as usize)) {
                return Err(format!("`{}` stands on a solid that reads its own faces", s.name));
            }
            for v in [on, through, bound] {
                v.retain(|o| !readers.contains(&(*o as usize)));
            }
        }
    }
    let above = standing_on(&out, body);
    for i in above {
        if let SolidDef::Body { through, bound, .. } = &mut out.solids[i].def {
            through.clear();
            bound.clear();
        }
    }
    Ok(out)
}

/// The bodies some of whose material is made from `body`, none of their operands and none of
/// `body`'s own terms: what a cut of one is ended by reads `body`'s faces.  Their late unions are no
/// such material: each is read with the body it is a term of, whose stratum it is taken out of.
fn standing_on(sk: &Sketch, body: usize) -> Vec<usize> {
    let cut = |s: &crate::model::SolidE| matches!(&s.def,
        SolidDef::Body { through, bound, .. } if !through.is_empty() || !bound.is_empty());
    // every solid made from `body`, by its operands and by the bodies its terms read
    let mut users: Vec<Vec<usize>> = vec![Vec::new(); sk.solids.len()];
    for (i, s) in sk.solids.iter().enumerate() {
        for o in s.operands().into_iter().map(|o| o as usize).chain(bodies_read(sk, i)) {
            if let Some(u) = users.get_mut(o) {
                u.push(i);
            }
        }
    }
    let mut made = vec![false; sk.solids.len()];
    let mut pending = vec![body];
    while let Some(i) = pending.pop() {
        if !std::mem::replace(&mut made[i], true) {
            pending.extend(&users[i]);
        }
    }
    let material = |b: usize| {
        let (mut pending, mut seen) = (vec![b], BTreeSet::new());
        while let Some(i) = pending.pop().filter(|i| *i < sk.solids.len()) {
            if !seen.insert(i) {
                continue;
            }
            match &sk.solids[i].def {
                SolidDef::Body { stock, on, .. } => {
                    let [on, ..] = stratum(sk, i, on.iter().copied(), []);
                    pending.extend(std::iter::once(*stock).chain(on).map(|o| o as usize));
                }
                _ if made[i] => return true,
                _ => {}
            }
        }
        false
    };
    (0..sk.solids.len()).filter(|&i| i != body && made[i] && cut(&sk.solids[i]) && material(i)).collect()
}

/// Whether a term's shape is one of a face's (`Target::Face` inside a sum included).
pub fn reads_faces(shape: &RegionShape) -> bool {
    match shape {
        RegionShape::FaceSide { .. } | RegionShape::Angle { .. } | RegionShape::Ends { .. }
        | RegionShape::Reach { .. } => true,
        RegionShape::Measured { of } => of.iter().any(|(t, _)| !matches!(t, Target::Ent(_))),
        _ => false,
    }
}

/// The one face a term measures from, and the weight it gives it: a sum over that face (or its
/// surface) alone, what `q coincident F` and `q distance(d) F` make.  The one reader of that
/// pattern; its callers ask the rest of the term themselves, and differ: the lowering table takes a
/// weight of one and a plain number (`lowering::one_face`), a set measured from any weight above
/// nothing at nothing (`conditions::on_face`).
pub fn measured_face(t: &RegionTerm) -> Option<(&FaceRef, f64)> {
    let RegionShape::Measured { of } = &t.shape else { return None };
    let [(Target::Face(f), c)] = of.as_slice() else { return None };
    Some((f, *c))
}

/// The face a term bounds the distance from, its surface read no further than an edge's faces reach
/// (#1931: `c distance(>= r) { q | q in boundary(a.smooth); q in crease.reach }`), the weight it gives
/// it, and the edge.
pub fn measured_reach(t: &RegionTerm) -> Option<(&FaceRef, f64, &Target)> {
    let RegionShape::Measured { of } = &t.shape else { return None };
    let [(Target::Set { terms, .. }, c)] = of.as_slice() else { return None };
    let nothing = |t: &RegionTerm| t.cmp == crate::vocab::Cmp::Le && t.hi.is_none() && t.lo.free.is_none()
        && t.lo.c == 0.0 && t.unmoved();
    let (on, reach) = match terms.as_slice() {
        [a, b] if matches!(b.shape, RegionShape::Reach { .. }) => (a, b),
        [a, b] => (b, a),
        _ => return None,
    };
    let RegionShape::Reach { edge } = &reach.shape else { return None };
    let (face, one) = measured_face(on)?;
    (one == 1.0 && face.surface && nothing(on) && nothing(reach)).then_some((face, *c, &**edge))
}

/// **What the face a region's term makes is called**: by the set the term came from, and a body's
/// face's side that no set names (`p in block.top.side`) by that face, as a body shrunk names its
/// own by the faces it lines (`shelled::face_names`) — by its path from its solid, or by the set of
/// faces it is.  Nothing for any other term no set names.
pub fn term_face(t: &RegionTerm) -> String {
    match &t.shape {
        RegionShape::FaceSide { face } if t.name.is_empty() => match &face.path {
            crate::model::Named::Path(path) => path.join("."),
            crate::model::Named::Set { name, .. } => name.rsplit('.').next().unwrap_or(name).to_string(),
        },
        _ => t.name.clone(),
    }
}

/// Whether any of a region's terms reads a body's faces (`reads_faces`).
pub fn terms_read_faces(terms: &[RegionTerm]) -> bool {
    terms.iter().any(|t| reads_faces(&t.shape))
}

/// **A solid's listed faces, read off its stratum** (#625, #763): the stratum (`cached`: the body
/// as made by the terms that do not read its faces) where the drawing stands, and each face the
/// solid lists (`face_paths`) by its name from the solid (`FacePath::text`) with its patches there
/// — none for a face a Boolean ate, and `None` for a face a round of the body made, which the
/// stratum may not have.  What `Meets` and `Lays` are read from, once for both.
#[derive(Debug)]
pub struct ListedFaces {
    read: std::sync::Arc<BodyFaces>,
    faces: Vec<(String, Option<Vec<usize>>)>,
    /// The operand each face the boundary has without a name of its own is of (`BodyFaces::unnamed_under`).
    unnamed: std::collections::BTreeMap<String, String>,
}

/// **Why a body's faces are not read where the drawing stands** (#994): nothing has asked for a
/// body that is slow to build, or it does not build there.  The two are told apart because only the
/// second may come out otherwise where the drawing solves: a seed that puts a short edge's ends past each other
/// (a straight of 0.05 between two corner rounds, seeded from its corners) builds nothing where
/// the drawing is seeded, and its body where it solves.
#[derive(Clone, Debug, PartialEq)]
pub enum Unread {
    /// A body a sweep cuts, which nothing has asked to be built (#1974): its faces are named and its
    /// boundary left, until a condition reads it (`Layered::named`).
    Swept,
    /// A body that does not build where the drawing stands, and why (the stratum's refusal).
    Unbuilt(String),
    /// A body a sweep cuts that a condition asked for and that does not build, and why (#1974): the
    /// condition is refused, where one of a body the seeds do not build waits for the solve.
    Uncut(String),
}

/// How near a face a point drawn is on it (`ListedFaces::through`), as a part of the body's
/// size: as near as a face's place is reported to (`READING_SIG` figures), so a point read off
/// the report is on the face it was read of.
const ON_FACE: f64 = 1e-5;

impl ListedFaces {
    /// **Whether the point `p` (the world's) is on face `face`**, by its name from the solid
    /// (#993): within `ON_FACE` of the body's size of one of its patches, its edges the patch's
    /// own.  `None` where it is no face listed, an error where a round of the body made it; a face
    /// a Boolean ate holds nothing.
    pub fn through(&self, face: &str, p: [f64; 3]) -> Option<Result<bool, String>> {
        if !super::EVALUATES {
            return Some(Err(super::UNEVALUATED.to_string()));
        }
        let (brep, mm, _) = self.read.brep();
        let near = ON_FACE * brep.size() / mm;
        Some(self.off(face, p)?.map(|d| d <= near))
    }

    /// How far the point `p` (the world's) is from face `face` (model units): without end from one
    /// a Boolean ate; `None` and an error as `through`.
    pub fn off(&self, face: &str, p: [f64; 3]) -> Option<Result<f64, String>> {
        let (_, own) = self.faces.iter().find(|(name, _)| name == face)?;
        let Some(own) = own else { return Some(Err(self.untold(face))) };
        if !super::EVALUATES {
            return Some(Err(super::UNEVALUATED.to_string()));
        }
        Some(Ok(own.iter().map(|&k| self.read.patch_distance(k, p)).fold(f64::INFINITY, f64::min)))
    }

    /// **What face `face`, by its name from the solid, measures** (#993, model units): its
    /// `Radius`, where every patch of it lies on a cylinder or a sphere of one radius, or its
    /// `Area`, its patches' together — `Ok(None)` where it has none, a face on any other surface
    /// having no one radius and one a Boolean ate nothing to measure.  `None` where it is no face
    /// listed, an error where a round of the body made it.
    pub fn measures(&self, face: &str, by: crate::expr::Measure)
        -> Option<Result<Option<f64>, String>> {
        let (_, own) = self.faces.iter().find(|(name, _)| name == face)?;
        let Some(own) = own else { return Some(Err(self.untold(face))) };
        if own.is_empty() || !super::EVALUATES {
            return Some(Ok(None));
        }
        Some(Ok(match by {
            crate::expr::Measure::Area => Some(own.iter().map(|&k| self.read.patch_area(k)).sum()),
            crate::expr::Measure::Radius => {
                let one = |a: f64, b: f64| crate::expr::Cmp::Eq.stands(a, b).then_some(a);
                own.iter().map(|&k| self.read.patch_radius(k))
                    .reduce(|a, b| one(a?, b?)).flatten()
            }
            _ => None,
        }))
    }

    /// Whether the faces named `named` lie on one surface, the same way out (`same_surface`):
    /// nothing to tell apart in one face, however many pieces it is in.
    pub fn one_surface(&self, named: &[String]) -> bool {
        let own = |name: &String| self.faces.iter().find(|(n, _)| n == name)
            .and_then(|(_, own)| own.as_deref()).and_then(|own| own.first().copied());
        let mut on = named.iter().filter_map(own);
        let Some(first) = on.next() else { return true };
        named.len() < 2 || on.all(|fi| self.read.same_surface(fi, first))
    }

    /// The faces `listed` of solid `body`, or `None` where it does not build.  One a sweep cuts is
    /// built for it, as a round over its faces builds it (#1974).
    pub fn read(sk: &Sketch, body: usize, listed: &[FacePath]) -> Option<ListedFaces> {
        ListedFaces::read_above(sk, body, listed, &|_| false).ok()
    }

    /// `read`, a face made by a use that stands `below` this body (a layer beneath it, whose
    /// rounds its stratum has) read as the stratum has it: one it has not is no face there.
    /// Where the boundary is not read, why (`Unread`).  A swept cut's faces are read off the boundary
    /// the body is built as, by every name of the cutter's (#1979): what a round of them takes and
    /// what a condition over them says are asked there alike (#1974).
    fn read_above(sk: &Sketch, body: usize, listed: &[FacePath], below: &dyn Fn(&str) -> bool)
        -> Result<ListedFaces, Unread> {
        if body >= sk.solids.len() {
            return Err(Unread::Unbuilt(format!("solid {body} is not drawn")));
        }
        let swept = super::cad::contains_sweep(sk, body);
        let read = cached(sk, body).map_err(Unread::Unbuilt)?;
        // each patch under its face's name, in one pass over the stratum
        let mut by_name: std::collections::BTreeMap<(&[String], &str), Vec<usize>> =
            Default::default();
        for (k, p) in (0..read.paths().len()).flat_map(|k| read.names(k).map(move |p| (k, p))) {
            by_name.entry((&p.route, &p.face)).or_default().push(k);
        }
        let mut unnamed = std::collections::BTreeMap::new();
        // the sweeps none of whose faces has a name there, where some of the body's have none
        let bare: Vec<String> = if swept && read.paths().iter().any(|p| p.text().is_empty()) {
            let under = |s: &str| (0..read.paths().len()).flat_map(|k| read.names(k))
                .any(|p| p.text().strip_prefix(s).is_some_and(|r| r.is_empty() || r.starts_with('.')));
            sweep_steps(sk, body).into_iter().filter(|s| !under(s)).collect()
        } else {
            Vec::new()
        };
        let faces = listed.iter().map(|f| {
            // with the caps lying on it (`BodyFaces::with_caps`, #994), as a reference reads it
            // (a swept cut's faces keep the cutter's route in their own name: matched step by step)
            let path: Vec<&str> = f.segments().collect();
            let own = by_name.get(&(&f.route[..], &f.face[..])).cloned().unwrap_or_else(|| {
                let same = |p: &FacePath| p.segments().count() == path.len() && p.matches(&path);
                (0..read.paths().len()).filter(|&k| swept && read.names(k).any(same)).collect()
            });
            let own = read.with_caps(own);
            // a round's face the stratum has not: it cannot say of that one, unless the round
            // is of a layer beneath, which the stratum holds whole
            // — nor of a face its operand's own do not name there, built as one without names
            // (`BodyFaces::unnamed_over`), which is what a round by it says of itself
            let nameless = if own.is_empty() && swept {
                read.unnamed_under(&path.iter().map(|s| s.to_string()).collect::<Vec<_>>()).map(|[_, of]| of)
                    .or_else(|| bare.iter().find(|s| f.text().strip_prefix(s.as_str())
                        .is_some_and(|r| r.starts_with('.'))).cloned())
            } else {
                None
            };
            let unread = own.is_empty() && f.of.as_deref().is_some_and(|of| !below(of))
                || nameless.is_some();
            if let Some(of) = nameless {
                unnamed.insert(f.text(), of);
            }
            (f.text(), (!unread).then_some(own))
        }).collect();
        Ok(ListedFaces { read, faces, unnamed })
    }
}

/// **A body's layers** ([0.149], #879): a body whose rounds name one another stands in layers
/// (`layer`), each a body of its name, the stock of the one above — and the layer each use that
/// reads the body's faces stands in (`use_key`).  One layer where its rounds name nothing of each
/// other.
#[derive(Clone, Debug)]
pub struct Layers {
    /// The bodies, the lowest first and the body itself the last.
    bodies: Vec<usize>,
    uses: std::collections::BTreeMap<String, usize>,
}

impl Layers {
    /// Body `body`'s layers.
    pub fn of(sk: &Sketch, body: usize) -> Layers {
        let bodies = layer_bodies(sk, body);
        let mut uses = std::collections::BTreeMap::new();
        for (k, &b) in bodies.iter().enumerate() {
            for r in readers_of(sk, b) {
                uses.insert(path::use_key(&sk.solids[r].name).to_string(), k);
            }
        }
        Layers { bodies, uses }
    }

    /// Whether every layer's boundary is read already as the drawing stands, so that reading it
    /// (`Layered::read`) builds nothing: asked of what is remembered, and never built here.
    pub fn made(&self, sk: &Sketch) -> bool {
        self.bodies.iter().all(|&b| read_already(sk, b).is_some())
    }

    /// Whether `other` stands its uses in the same layers: the faces are named again where not.
    pub fn same_uses(&self, other: &Layers) -> bool { self.uses == other.uses }

    /// The layer a condition reads the faces `faces` in, asked under the absolute prefix `at`:
    /// the layer of the use it stands in, where that use reads the body; and never beneath the
    /// layer above each use that made one of the faces, which no layer under it has.
    pub fn layer(&self, at: &str, faces: &[&FacePath]) -> usize {
        if self.bodies.len() == 1 {
            return 0;
        }
        let stands = self.uses.get(path::use_key(at.trim_end_matches('.'))).copied().unwrap_or(0);
        let made = faces.iter().filter_map(|f| self.uses.get(f.of.as_deref()?)).map(|&l| l + 1);
        made.fold(stands, usize::max).min(self.bodies.len() - 1)
    }

    /// The faces `listed` of the body read in layer `layer` (the top's, past it): a face made by
    /// a use standing in a layer beneath it read as that layer's stratum has it
    /// (`ListedFaces::read_above`).  What `Layered::read` reads each layer by, and what a round
    /// asks how two faces meet edge by edge in (`ListedFaces::meeting`, #962) — of a body with a
    /// swept cut too, off the boundary its rounds are built on (#1979).
    pub fn listed(&self, sk: &Sketch, listed: &[FacePath], layer: usize) -> Option<ListedFaces> {
        self.read(sk, listed, layer).ok()
    }

    /// `listed`, and where the boundary is not read, why.
    fn read(&self, sk: &Sketch, listed: &[FacePath], layer: usize) -> Result<ListedFaces, Unread> {
        let k = layer.min(self.bodies.len() - 1);
        let below = |of: &str| self.uses.get(of).is_some_and(|&l| l < k);
        ListedFaces::read_above(sk, self.bodies[k], listed, &below)
    }
}

/// Body `body` and the bodies of its layers beneath it, the lowest first: each a body of its
/// name standing as the stock of the one above (`layer`) — and never the body's own set, made
/// before what is in `union` with it (#1929), whose faces no condition is asked of without it, nor
/// the set of one member, `{ q | q in block }`, which a statement leaves as a stock with no term of its
/// own (`defined::membership`): no round stands in it, and a face `hole` cut in `body` is none of its.
fn layer_bodies(sk: &Sketch, body: usize) -> Vec<usize> {
    let mut bodies = vec![body];
    let mut at = body;
    while let Some(SolidDef::Body { stock, .. }) = sk.solids.get(at).map(|s| &s.def) {
        let stock = *stock as usize;
        if stock == at || sk.solids[stock].name != sk.solids[at].name
            || !matches!(&sk.solids[stock].def, SolidDef::Body { on, through, bound, .. }
                if on.len() + through.len() + bound.len() > 0) || sk.solids[stock].is_own_set() {
            break;
        }
        bodies.push(stock);
        at = stock;
    }
    bodies.reverse();
    bodies
}

/// **A body's listed faces read layer by layer** ([0.149], #879): which faces meet (`Meets`) and
/// how each lies (`Lays`) is a question of the layer asked in (`Layers::layer`).  The faces `ab`
/// and `bc` of a box meet where a round of their edge reads them, and no longer where a round over
/// that round's face reads them: read off the top alone, the first round's `b meets a` came
/// out false once the second stood over it, and the round was not made.
#[derive(Clone, Debug)]
pub struct Layered {
    /// Each layer's reading, the lowest first.
    layers: Vec<(Meets, Lays, Flush, std::sync::Arc<ListedFaces>)>,
}

impl Layered {
    /// The faces `listed` of solid `body` read in each of its `layers`, or why its boundary is
    /// not read (`Unread`, the first layer's that is not).
    #[inline]
    pub fn read(sk: &Sketch, layers: &Layers, listed: &[FacePath]) -> Result<Layered, Unread> {
        if !super::EVALUATES {
            return Err(Unread::Unbuilt(super::UNEVALUATED.into()));
        }
        let layers = (0..layers.bodies.len()).map(|k| {
            layers.read(sk, listed, k).map(|l| (Meets::of(&l), Lays::of(&l), Flush::of(&l), std::sync::Arc::new(l)))
        }).collect::<Result<Vec<_>, _>>()?;
        Ok(Layered { layers })
    }

    /// `read`, for naming the body's faces: one a sweep cuts is read only where a condition has
    /// `asked` of its boundary (#1974), since it may take minutes to build, and naming its faces, or
    /// rounding them, needs none of it.
    pub fn named(sk: &Sketch, layers: &Layers, listed: &[FacePath], asked: bool) -> Result<Layered, Unread> {
        if !asked && layers.bodies.iter().any(|&b| super::cad::contains_sweep(sk, b)) {
            return Err(Unread::Swept);
        }
        Layered::read(sk, layers, listed).map_err(|why| match why {
            Unread::Unbuilt(w) if layers.bodies.iter().any(|&b| super::cad::contains_sweep(sk, b)) => Unread::Uncut(w),
            why => why,
        })
    }

    /// Layer `layer`'s reading (the top's, past it).
    fn at(&self, layer: usize) -> &(Meets, Lays, Flush, std::sync::Arc<ListedFaces>) { &self.layers[layer.min(self.layers.len() - 1)] }

    /// Which faces meet in layer `layer`.
    pub fn meets(&self, layer: usize) -> &Meets { &self.at(layer).0 }

    /// How each face lies in layer `layer`.
    pub fn lays(&self, layer: usize) -> &Lays { &self.at(layer).1 }

    /// Which names are names of one face in layer `layer` (#1930).
    pub fn flush(&self, layer: usize) -> &Flush { &self.at(layer).2 }

    /// The faces themselves in layer `layer`, which a point is on or off (`ListedFaces::through`).
    pub fn faces(&self, layer: usize) -> &ListedFaces { &self.at(layer).3 }
}

/// `BodyFaces::read`, remembered against what it reads (`Caches::faces`): the stratum, so
/// a round's own numbers do not build its body again.
#[inline]
pub fn cached(sk: &Sketch, body: usize) -> Result<std::sync::Arc<BodyFaces>, String> {
    if !super::EVALUATES {
        return Err(super::UNEVALUATED.into());
    }
    // where the drawing is held still the stratum is read once for the reading (#994), its key
    // walked once rather than by every region of every edge and corner over the body
    sk.caches.held.stratum(body, || {
        // each solid the walk reaches asked whether it reads `body`'s faces, rather than every
        // solid of the drawing gathered into a set first: a body rounded all over is asked this
        // by each of its rounds
        let key = super::MemoKey::except(sk, body, &|s| reads_faces_of(sk, s, body));
        sk.caches.faces.get_or(body, key, || BodyFaces::stratum_of(sk, body, |from| {
            let build = || BodyFaces::built(from, body, false).map(std::sync::Arc::new);
            match &sk.caches.incremental {
                Some(cache) => cache.faces(from, body, build),
                None => build(),
            }
        }))
    })
}

/// **The stratum of `body` as its rounds' reading made it** (#996): the written terms of the body
/// `cached` built, where it has built them for the drawing as it stands — never built here.  What
/// the body's own build goes on from (`solid::exact`), where it is made of the same B-reps.
pub(crate) fn stratum_made(sk: &Sketch, body: usize)
    -> Option<crate::brep::recipe::Offered> {
    read_already(sk, body)?.ok()?.stratum().cloned()
}

/// What `cached` remembers of `body` as the drawing stands, a refusal too; never built here.
fn read_already(sk: &Sketch, body: usize) -> Option<Result<std::sync::Arc<BodyFaces>, String>> {
    let key = super::MemoKey::except(sk, body, &|s| reads_faces_of(sk, s, body));
    sk.caches.faces.get(body, &key)
}

/// The strata of the bodies whose faces region terms `terms` read (`cached`'s, each body once, in
/// order): what a reading of them is keyed on beside its own numbers (`MemoKey::own`).
pub fn strata(sk: &Sketch, terms: &[RegionTerm]) -> Result<Vec<std::sync::Arc<BodyFaces>>, String> {
    terms_bodies(terms).iter().map(|&b| cached(sk, b)).collect()
}

/// The solids region terms `terms` read, each once, in order.
fn terms_bodies(terms: &[RegionTerm]) -> Vec<usize> {
    let mut bodies: Vec<usize> = terms.iter().flat_map(|t| t.shape.entities())
        .filter(|e| e.kind == crate::model::EntKind::Solid).map(|e| e.i()).collect();
    bodies.sort_unstable();
    bodies.dedup();
    bodies
}

/// The solids region solid `i`'s terms read (none for a solid of another kind), each once, in
/// order: the bodies whose stratum it may be built against (`stratum_made`).
pub(crate) fn bodies_read(sk: &Sketch, i: usize) -> Vec<usize> {
    match sk.solids.get(i).map(|s| &s.def) {
        Some(SolidDef::Region { terms, .. }) => terms_bodies(terms),
        _ => Vec::new(),
    }
}
