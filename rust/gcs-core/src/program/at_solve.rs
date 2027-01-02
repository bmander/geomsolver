//! **Faces read apart where the drawing is seeded, read again where it is solved** (#625, #761).
//!
//! `a meets b` is decided as the block is elaborated, before the solve, so it reads the body
//! where the drawing is seeded (`flatten::Apart`).  A pair it read apart that meets where the
//! drawing solves is a copy that should have made something — an edge a round left sharp.  So too
//! `a parallel l` and `a perpendicular l` (#763): a block over faces read along a
//! direction that, decided again with the faces as the drawing solves, comes out the other way
//! made a copy that should not have been made, or left out one that should.  Where either does,
//! the elaboration solves the drawing and decides the conditions again there (`at_solve`), so a
//! shape whose seed is not its size or its place — a circle's radius left to `radius(r)`, an
//! instance placed by a mate, a line held along an axis — rounds as it would seeded where it
//! stands.  What still comes out otherwise where the drawing solves is said here, at the
//! document's statement that made the block, rather than built wrong.
use super::refused::Placing;
use super::{own_values, public_path, Code, Diag, Elaborated, Site, SourceMap, Stood};
use crate::flatten::{Drawn, FaceRead, MeasuredRead, Selected, Unmade};
use crate::ir::PathStep;
use crate::model::{EntKind, EntRef, Sketch};
use crate::solid::faces::{face_paths, FacePath, Layered, Layers, ListedFaces, Meeting};
use crate::syntax::Span;
use std::collections::{BTreeMap, BTreeSet};

/// **Where the drawing of `e` solves before any block over a solid's faces is made** (its pass read
/// none, `SourceMap::unfaced`): every entity's own numbers there, by its key, for the bodies those
/// blocks run over to be read where the drawing stands them from the start.  A round adds no row,
/// so the drawing it is made in solves to the same numbers, and the bodies built to name its faces
/// are the drawing's own; read at the seeds, each was built twice, once where no one asked for it.
/// Empty — the seeds — where that pass refused anything or the solve does not settle.
pub(super) fn stands(e: &Elaborated) -> Stood {
    if !crate::solid::EVALUATES || !e.ok() {
        return Stood::new();
    }
    let mut sk = e.sketch.clone();
    if !crate::solve::solve(&mut sk, crate::solve::SolveOpts::default()).settled() {
        return Stood::new();
    }
    e.map.keys().map(|(k, x)| (k.clone(), own_values(&sk, x))).collect()
}

/// Where the drawing of `e` solves, where a pair of faces `meets` read apart where it is seeded
/// meets there, a block over faces read along a direction comes out the other way (#761, #763),
/// or a body a block read along a direction was not built where it is seeded (#948): every
/// entity's own numbers there by its key, for the faces a block runs over to be named again at
/// that pose (`elaborate`, `stand`).  Empty where nothing was read so, where the solve
/// does not settle — a pose it stopped at is no answer to read faces at (#571) — or where every
/// condition comes out there as it did: the elaboration stands as it is.
pub(super) fn at_solve(e: &mut Elaborated) -> Stood {
    // a build that evaluates no solids reads no face there either
    if !crate::solid::EVALUATES {
        return Stood::new();
    }
    // a solid a set could not read where the drawing is seeded is read again where it solves,
    // though that pass refused the block (#948), where such refusals are all it refused
    let unread = !e.map.unread.is_empty()
        && e.errors().all(|d| d.code == Code::E103 && e.map.unread.contains(&d.span));
    let read = e.map.read_apart().next().is_some() || !e.map.along.is_empty() || !e.map.flush.is_empty();
    if !unread && (!read || !e.ok()) {
        return Stood::new();
    }
    let mut sk = e.sketch.clone();
    if !crate::solve::solve(&mut sk, crate::solve::SolveOpts::default()).settled() {
        return Stood::new();
    }
    let again = unread || !read_again(&sk, &e.map).is_empty();
    // what reading the solids where the drawing solves built is the drawing's to start from: each
    // entry is keyed by everything it read, and that pose is where a front end solves it (#994)
    e.sketch.caches = std::mem::take(&mut sk.caches).carried();
    if !again {
        return Stood::new();
    }
    e.map.keys().map(|(k, x)| (k.clone(), own_values(&sk, x))).collect()
}

/// Both checks where the drawing stands in `sk`, each solid they name read once: which of its
/// faces meet where a pair was read of it, how each lies where a face was read along a direction.
pub(super) fn read_again(sk: &Sketch, map: &SourceMap) -> Vec<Diag> {
    // each solid read once over one reading held still (#994)
    let _holding = sk.caches.held.open();
    let reads = map.along.iter().flat_map(|w| &w.reads);
    let meets: BTreeSet<&str> = map.read_apart().map(|(_, solid, ..)| solid)
        .chain(map.flush.iter().map(|f| f.solid.as_str()))
        .chain(reads.clone().filter_map(|r| match r {
            FaceRead::Meets { solid, .. } => Some(solid.as_str()),
            _ => None,
        })).collect();
    let lays: BTreeSet<&str> = reads.flat_map(|r| match r {
        FaceRead::Along(a) => vec![a.solid.as_str()],
        FaceRead::Through(t) => vec![t.solid.as_str()],
        FaceRead::Measured(m) => m.faces.iter().map(|f| f.solid.as_str()).collect(),
        FaceRead::Every(e) => e.solids(&map.every),
        _ => Vec::new(),
    }).collect();
    let read: Read = meets.union(&lays).filter_map(|&solid| {
        let e = map.ent_named(solid).filter(|e| e.kind == EntKind::Solid)?;
        Some((solid, read_of(sk, e).ok()?))
    }).collect();
    let mut diags = apart(map, &read);
    diags.extend(flush(map, &read));
    diags.extend(along(sk, map, &read));
    diags
}

/// **A round or a chamfer that selects no edge** (#962, W120): each statement whose blocks over a
/// solid's faces paired them by `meets` (`flatten::Unmade`), read where the drawing stands in `sk`
/// edge by edge (`ListedFaces::meeting`, in the layer each pair was asked in): where no pair it
/// asked meets in an edge — the faces apart or one of them taken in by the body's other terms, at
/// a corner alone, or along seams where one goes on tangent into the other, which are no edges —
/// or its blocks ran over one face alone, it makes nothing, and says so once at the statement,
/// naming what it looked at and why.  Never where a pair meets in an edge, where the boundary
/// cannot say of a face, nor at a statement `said` already (`read_again`'s E080).  Nor at one that
/// takes rounds off the body (`solid::unrounded`, #993), whose faces meet along seams: there each
/// face listed as a round that is taken off by nothing it made, having no two walls beside it, is
/// what is said.
///
/// **Each statement of a body by itself, in each instance** (#1901), and once however many
/// instances it makes nothing in, naming them: where the document writes it, and at the first
/// such instance where a module does, led by its place there (`Placing::said`).  Over several
/// pairs of operands — a copy each, in a `repeat` — it is alive where any selects an edge.
pub(super) fn unmade(sk: &Sketch, map: &SourceMap, place: &Placing, said: &[Diag]) -> Vec<Diag> {
    // each solid read once over one reading held still (#994)
    let _holding = sk.caches.held.open();
    let mut edges = Edges { sk, map, taken: rounds_taken(sk, map), bodies: BTreeMap::new(),
                            listed: BTreeMap::new() };
    let mut dead: BTreeMap<Span, (&Site, String, Vec<String>)> = BTreeMap::new();
    for u in &map.unmade {
        if said.iter().any(|d| d.span == u.of.under) {
            continue;
        }
        let Some(why) = edges.none_of(u) else { continue };
        let of = dead.entry(u.of.site.span).or_insert_with(|| (&u.of.site, why, Vec::new()));
        if !u.of.instance.is_empty() {
            // (one the language named for itself is told by what the message names)
            of.2.extend(crate::vocab::said_path(&u.of.instance));
        }
    }
    dead.into_values().map(|(site, why, within)| {
        let named: Vec<String> = within.iter().map(|n| format!("`{n}`")).collect();
        let within = match named.len() {
            0 => String::new(),
            // a few by name, and the rest counted
            n if n > 4 => format!("in {} and {} more instances: ", named[..3].join(", "), n - 3),
            _ => format!("in {}: ", crate::vocab::all_of(&named)),
        };
        let (span, _, message) = place.said(Some(site), within + &why);
        Diag::new(Code::W120, span, None, message)
    }).collect()
}

/// What `unmade` reads a solid's edges by: each solid's layers and faces read once, and each of
/// its layers' listed faces once.
struct Edges<'a> {
    sk: &'a Sketch,
    map: &'a SourceMap,
    taken: Vec<(&'a [PathStep], BTreeSet<String>)>,
    bodies: BTreeMap<usize, (Layers, Vec<FacePath>)>,
    listed: BTreeMap<(usize, usize), Option<ListedFaces>>,
}

impl Edges<'_> {
    /// Why the statement `u` makes nothing, or `None` where it makes something or cannot be told.
    fn none_of(&mut self, u: &Unmade) -> Option<String> {
        let rounds: Vec<Option<BTreeSet<&String>>> =
            u.uses.iter().map(|s| self.rounds(u, s)).collect();
        if rounds.iter().any(Option::is_some) {
            return u.uses.iter().zip(&rounds)
                .find_map(|(s, r)| self.left(s, r.as_ref()?));
        }
        let mut first = None;
        let mut over = BTreeSet::new();
        for s in &u.uses {
            let why = self.selects_none(s)?;
            over.insert(s.blocks.iter().map(|b| b.0.as_str()).collect::<Vec<_>>());
            first.get_or_insert(why);
        }
        let more = match over.len() {
            0 | 1 => "",
            _ => &format!(" — the first of {} pairs of operands it is over, and none meets in an \
                           edge", over.len()),
        };
        first.map(|why| why + more)
    }

    /// The faces the application `s` of `u`'s word takes off as rounds, where it takes any.
    fn rounds(&self, u: &Unmade, s: &Selected) -> Option<BTreeSet<&String>> {
        let at = &s.path.0;
        let mut made = self.taken.iter().filter(|(path, _)| path.strip_prefix(&at[..])
            .is_some_and(|p| p.first() == Some(&PathStep::Instance(u.of.site.stmt)))).peekable();
        made.peek()?;
        Some(made.flat_map(|(_, faces)| faces).collect())
    }

    /// The first face `s` lists beside its `rounds` that it leaves as it is.
    fn left(&self, s: &Selected, rounds: &BTreeSet<&String>) -> Option<String> {
        // (of the faces the body has: a block runs over the names it may have)
        let has = self.map.ent_named(&s.solid)
            .and_then(|e| crate::solid::faces::cached(self.sk, e.i()).ok());
        let there = |f: &String| has.as_ref()
            .is_some_and(|b| (0..b.paths().len()).any(|k| b.names(k).any(|p| p.text() == *f)));
        let b = s.blocks.iter().find(|b| b.1.iter().any(|f| rounds.contains(f)))?;
        let f = b.1.iter().find(|f| !rounds.contains(f) && there(f))?;
        Some(format!("{} of `{}` goes on into no two of the walls listed, so it is left as it is",
                     crate::vocab::face_quoted(f), public_path(&b.0)))
    }

    /// Why the application `s` selects no edge, `None` where it selects one or cannot be told.
    fn selects_none(&mut self, s: &Selected) -> Option<String> {
        let (sk, map) = (self.sk, self.map);
        let e = map.ent_named(&s.solid).filter(|e| e.kind == EntKind::Solid)?;
        let solid = public_path(&s.solid);
        // a round's `A` and its `B`; `round(r) X` is `X` with itself — and where a block over
        // faces written by hand pairs them, each copy's own face one of that block's, the block's
        // faces are its `A` (#993)
        let (a, b) = match &s.blocks[..] {
            [a] => (a, a),
            [a, rest @ ..] => {
                let of: BTreeSet<&String> = a.1.iter().collect();
                (a, rest.iter().find(|b| b.1.iter().any(|f| !of.contains(f))).unwrap_or(&rest[0]))
            }
            [] => return None,
        };
        let between = if a.0 == b.0 {
            format!("no two of `{}`'s faces meet in an edge of `{solid}`", public_path(&a.0))
        } else {
            format!("`{}` and `{}` meet in no edge of `{solid}`", public_path(&a.0), public_path(&b.0))
        };
        // the pairs whose edge the word takes: two faces, one of `A` and one of `B` — what else a
        // set asked (a corner's third face against a face of its own side, a face against
        // itself) selects no edge of its own
        let ina: BTreeSet<&str> = a.1.iter().map(String::as_str).collect();
        let inb: BTreeSet<&str> = b.1.iter().map(String::as_str).collect();
        let asked = s.pairs.iter().map(|([x, y], layer)| ([x.as_str(), y.as_str()], *layer));
        // and those its blocks made no copy of (#994)
        let apart = s.pruned.iter().flat_map(|&k| map.pruned[k].pairs());
        let pairs: Vec<([&str; 2], usize)> = asked.chain(apart)
            .filter(|([x, y], _)| x != y && (ina.contains(x) && inb.contains(y)
                || inb.contains(x) && ina.contains(y))).collect();
        let why = if pairs.is_empty() {
            if a.1.iter().chain(&b.1).collect::<BTreeSet<_>>().len() != 1 {
                return None;
            }
            format!("`{}` is one face, and an edge is where two meet", public_path(&a.0))
        } else {
            // nothing is said where a pair meets in an edge, or where the boundary cannot say
            let (layers, paths) = self.bodies.entry(e.i())
                .or_insert_with(|| (Layers::of(sk, e.i()), face_paths(sk, e.i())));
            let mut worst = Meeting::Apart;
            let mut eaten = BTreeSet::new();
            let mut nameless = None;
            for (faces, layer) in pairs {
                let read = self.listed.entry((e.i(), layer))
                    .or_insert_with(|| layers.listed(sk, paths, layer));
                let read = read.as_ref()?;
                // (faces the boundary has under no name of their own: no round of them is made, #1979)
                if let Some(of) = faces.iter().find_map(|f| read.unnamed(f)) {
                    nameless.get_or_insert_with(|| of.to_string());
                    continue;
                }
                eaten.extend(faces.into_iter().filter(|f| read.eaten(f)));
                match read.meeting(faces[0], faces[1])? {
                    Meeting::Edge => return None,
                    m => worst = worst.max(m),
                }
            }
            // a block every face of which the body took in says so before anything else
            let gone = [a, b].into_iter()
                .find(|blk| blk.1.iter().all(|f| eaten.contains(f.as_str())));
            if let Some(of) = nameless {
                return Some(format!("{between} that can be told: the faces `{solid}.{}` makes there \
                    carry no name of their own, so nothing is made over them", public_path(&of)));
            }
            match (gone, worst) {
                (Some(blk), _) => format!("none of `{}`'s faces is left on `{solid}`'s \
                    boundary, the body's other terms having taken them in", public_path(&blk.0)),
                (None, Meeting::Apart) => "they meet nowhere".to_string(),
                (None, Meeting::Corner) => "they meet only at a corner".to_string(),
                (None, _) => "they meet only where one goes on tangent into the other, a seam \
                    and no edge".to_string(),
            }
        };
        Some(format!("{between}: {why}, so nothing is made over them"))
    }
}

/// The faces each region solid takes off a body as rounds (`solid::unrounded`), each by its name
/// from the solid, with the path the region was made by.
fn rounds_taken<'a>(sk: &Sketch, map: &'a SourceMap) -> Vec<(&'a [PathStep], BTreeSet<String>)> {
    (0..sk.solids.len()).filter_map(|i| {
        let round = crate::solid::unrounded::round(sk, i)?;
        let site = map.site_of(EntRef::solid(i))?;
        Some((&site.path.0[..], round.path.paths().iter().map(|p| p.join(".")).collect()))
    }).collect()
}

/// **A face run on past the end of its surface** (#993, N081): where a round taken off a body left a
/// wall whose own surface ends there (a file's spline), that it is run on along its tangent, which
/// no file says — once a wall, at the statement that takes the round off.
pub(super) fn run_on(sk: &Sketch, map: &SourceMap, place: &Placing) -> Vec<Diag> {
    let bodies: BTreeMap<usize, usize> = (0..sk.solids.len())
        .filter_map(|i| Some((crate::solid::unrounded::of_body(sk, i)?, i))).rev().collect();
    bodies.into_iter().filter_map(|(body, term)| {
        let made = crate::solid::unrounded::taken_off(sk, body)?.ok()?;
        let (span, stmt) = place.site(map.site_of(EntRef::solid(term)));
        Some(made.run_on.iter().map(move |r| Diag::new(Code::N081, span, stmt, format!(
            "{} ends at {}: it is run on along its tangent, which the file does not say", r.wall, r.round)))
            .collect::<Vec<_>>())
    }).flatten().collect()
}

/// **A point on no face** (#993, W122): each statement whose blocks over a solid's faces ask
/// `p in a` of a drawn point (`flatten::ThroughRead`) and make nothing by it, the point being on
/// none of the faces asked where the drawing stands in `sk`: said once at the statement, with how
/// far the nearest of them is.  Never where a face it was asked of is not read, nor at a statement
/// `said` already.
pub(super) fn off_every_face(sk: &Sketch, map: &SourceMap, said: &[Diag]) -> Vec<Diag> {
    let _holding = sk.caches.held.open();
    let mut layered: BTreeMap<&str, Option<Layered>> = BTreeMap::new();
    // the nearest of the faces each point was asked of, by statement and solid; `None` once one
    // holds it, is not read, or its block is made without it (`p not in a`)
    let mut near: BTreeMap<(Span, &str, &str), Option<f64>> = BTreeMap::new();
    for w in &map.along {
        for r in &w.reads {
            let FaceRead::Through(t) = r else { continue };
            let read = layered.entry(&t.solid).or_insert_with(|| {
                let e = map.ent_named(&t.solid).filter(|e| e.kind == EntKind::Solid)?;
                Layered::read(sk, &Layers::of(sk, e.i()), &face_paths(sk, e.i())).ok()
            });
            let off = (|| {
                let Drawn::Point(p) = drawn(sk, |n| map.ent_named(n), &t.point)? else { return None };
                let faces = read.as_ref()?.faces(t.layer);
                if t.held || w.truth.value() || faces.through(&t.face, p)?.ok()? { return None }
                faces.off(&t.face, p)?.ok()
            })();
            let best = near.entry((w.at, &t.solid, &t.point)).or_insert(Some(f64::INFINITY));
            *best = best.zip(off).map(|(a, b)| a.min(b));
        }
    }
    near.into_iter().filter(|((at, ..), _)| !said.iter().any(|d| d.span == *at))
        .filter_map(|((at, solid, point), off)| {
            let far = match off? {
                d if d.is_finite() => format!(", the nearest {}{} away",
                    crate::expr::reading(crate::constraints::SpecKind::Length, d), sk.units.name()),
                _ => String::new(),
            };
            Some(Diag::new(Code::W122, at, None, format!(
                "`{}` is on none of the faces of `{}` asked of it{far}, so nothing is made of a \
                 face it is on", public_path(point), public_path(solid))))
        }).collect()
}

/// **A claim over a set of faces, judged** (#993), at the drawing `sk` solved to.
#[derive(Clone, Debug)]
pub struct FacesJudged {
    pub text: String,
    pub span: Span,
    pub stmt: crate::syntax::StmtId,
    /// Whether it holds of every face, or why it has no answer.
    pub holds: Result<bool, String>,
    /// How many faces it was asked of, and each that breaks it by its absolute name.
    pub of: usize,
    pub broken: Vec<String>,
    /// The name it gives a face, and what it measures of the first that breaks it: `None` where
    /// that has no such measure.
    pub bound: String,
    pub reads: Vec<(String, Option<crate::flatten::Valued>)>,
    /// How far a face it read may stand off its surface (model units), of a body a sweep cuts, whose
    /// cut faces are fitted (#1974): `None` where every face it read is exact.
    pub within: Option<f64>,
}

impl FacesJudged {
    /// `c` with no answer, and why.
    pub(crate) fn unanswered(c: &crate::flatten::FacesClaimed, why: String) -> FacesJudged {
        FacesJudged { text: c.text.clone(), span: c.span, stmt: c.stmt, holds: Err(why), of: 0,
            broken: Vec::new(), bound: c.read.bound.clone(), reads: Vec::new(), within: None }
    }
}

/// **Judge a claim over a set of faces** at the drawing `sk` solved to, its solids read there.
pub fn judge_faces(sk: &Sketch, map: &SourceMap, c: &crate::flatten::FacesClaimed) -> FacesJudged {
    let mut judged = FacesJudged { text: c.text.clone(), span: c.span, stmt: c.stmt, holds: Ok(true), of: 0,
        broken: Vec::new(), bound: c.read.bound.clone(), reads: Vec::new(), within: None };
    if !crate::solid::EVALUATES {
        judged.holds = Err("this build evaluates no solid".to_string());
        return judged;
    }
    let _holding = sk.caches.held.open();
    let mut read = Read::new();
    for solid in c.read.solids(&map.every) {
        if read.contains_key(solid) { continue }
        let e = map.ent_named(solid).filter(|e| e.kind == EntKind::Solid);
        match e.map(|e| read_of(sk, e)) {
            Some(Ok(r)) => {
                read.insert(solid, r);
                judged.within = judged.within.or_else(|| crate::solid::faces::fitted(sk, e?.i()));
            }
            why => {
                let why = why.and_then(Result::err).map(|why| {
                    format!(": {}", why.strip_prefix(&format!("`{solid}`'s faces: ")).unwrap_or(&why))
                }).unwrap_or_default();
                judged.holds = Err(format!("the faces of `{}` cannot be read where the drawing \
                    solves{why}", public_path(solid)));
                return judged;
            }
        }
    }
    let (at, faces) = (At { sk, map, read: &read }, &map.every[c.read.over].faces);
    let mut first = None;
    for (k, held) in c.read.each(&map.every, &at) {
        judged.of += 1;
        match held {
            Some(true) => {}
            Some(false) => {
                first.get_or_insert(k);
                judged.broken.push(faces[k].name.clone());
            }
            None => {
                judged.holds = Err(format!("it cannot be read of {}",
                                           crate::vocab::face_quoted(&faces[k].name)));
                return judged;
            }
        }
    }
    judged.holds = Ok(first.is_none());
    if let Some(k) = first {
        judged.reads = c.read.measured(&map.every, &at, k).into_iter().map(|(text, m, v)| {
            (text, v.map(|value| crate::flatten::Valued { value, dim: m.dim() }))
        }).collect();
    }
    judged
}

/// **Whether judging `c` at the drawing `sk` solved to builds no solid** (#1867): every solid it
/// reads the faces of has been read there already, as elaborating the document reads one to name
/// its faces, or it is of no face.  Asked before anything is built, and builds nothing: false of a
/// document taken compiled, whose solids no one has read, and of one the solve moved since.
pub fn faces_read(sk: &Sketch, map: &SourceMap, c: &crate::flatten::FacesClaimed) -> bool {
    !crate::solid::EVALUATES || c.read.solids(&map.every).into_iter().all(|solid| {
        map.ent_named(solid).filter(|e| e.kind == EntKind::Solid)
            .is_none_or(|e| Layers::of(sk, e.i()).made(sk))
    })
}

/// Solid `e`'s faces where the drawing stands, in each of its layers.
fn read_of(sk: &Sketch, e: EntRef) -> Result<Layered, String> {
    Layered::read(sk, &Layers::of(sk, e.i()), &face_paths(sk, e.i())).map_err(|why| match why {
        crate::solid::faces::Unread::Unbuilt(why) | crate::solid::faces::Unread::Uncut(why) => why,
        crate::solid::faces::Unread::Swept => String::new(),
    })
}

/// What an `every` reads where the drawing stands in `sk`.
struct At<'r, 'm> {
    sk: &'r Sketch,
    map: &'r SourceMap,
    read: &'r Read<'m>,
}

impl crate::flatten::every::Pose for At<'_, '_> {
    fn solid(&self, name: &str) -> Option<&Layered> { self.read.get(name) }

    fn drawn(&self, name: &str) -> Option<Drawn> { drawn(self.sk, |n| self.map.ent_named(n), name) }
}

/// Each solid's faces where the drawing is solved, by its absolute name, where its boundary says:
/// which meet and how each lies, in each of its layers — a read is asked again in the layer it
/// was read in (#879).
type Read<'m> = BTreeMap<&'m str, Layered>;

/// One E080 for each statement and solid whose faces read apart meet where the drawing is solved:
/// the first such pair named, and how many more.
fn apart(map: &SourceMap, read: &Read) -> Vec<Diag> {
    // each pair once, whichever way round it was asked
    let mut said = BTreeSet::new();
    let met = map.read_apart().filter(|&(at, solid, [x, y], layer)| {
        said.insert((at, solid, x.min(y), x.max(y)))
            && read.get(solid).is_some_and(|r| r.meets(layer).meets(x, y))
    });
    grouped(met.map(|(at, solid, faces, _)| (at, solid, (solid, faces)))).into_iter()
        .map(|(at, (solid, [x, y]), n)| {
            Diag::new(Code::E080, at, None, format!(
                "`{}`'s faces `{x}` and `{y}` meet where the drawing solves, but not where it is \
                 seeded, where `meets` read them apart{}: what they would make is not made — seed \
                 the drawing nearer where it solves",
                public_path(solid), more(n, "pair")
            ))
        }).collect()
}

/// One E080 for each solid whose names were read as names of one face, or as not, and are not so where
/// the drawing is solved (#1930): the first such pair named.
fn flush(map: &SourceMap, read: &Read) -> Vec<Diag> {
    map.flush.iter().filter_map(|f| {
        let [x, y] = read.get(f.solid.as_str())?.flush(f.layer).apart_from(&f.held)?;
        Some(Diag::new(Code::E080, f.at, None, format!(
            "`{}`'s faces `{x}` and `{y}` are not flush alike where the drawing is seeded and where it \
             solves, and whether they are one face was decided at the seed — seed the drawing nearer \
             where it solves", public_path(&f.solid)
        )))
    }).collect()
}

/// One E080 for each statement and solid with a set over faces read along a direction that,
/// decided again with what it read of faces as the drawing is solved, is made where it was not or
/// the other way round: the first read that came out otherwise named, and how many more.
fn along(sk: &Sketch, map: &SourceMap, read: &Read) -> Vec<Diag> {
    let solved = |r: &FaceRead| match r {
        FaceRead::Meets { solid, faces: [x, y], layer, held } => read.get(solid.as_str())
            .map_or(*held, |r| r.meets(*layer).meets(x, y)),
        FaceRead::Along(a) => (|| {
            let Drawn::Direction(d) = drawn(sk, |n| map.ent_named(n), &a.line)? else { return None };
            read.get(a.solid.as_str())?.lays(a.layer).holds(&a.face, a.along, d)?.ok()
        })().unwrap_or(a.held),
        FaceRead::Through(t) => (|| {
            let Drawn::Point(p) = drawn(sk, |n| map.ent_named(n), &t.point)? else { return None };
            read.get(t.solid.as_str())?.faces(t.layer).through(&t.face, p)?.ok()
        })().unwrap_or(t.held),
        FaceRead::Measured(m) => MeasuredRead::decide(&m.cond, &|by, name| {
            let at = m.faces.iter().find(|f| f.name == name).ok_or("no face")?;
            read.get(at.solid.as_str()).and_then(|r| r.faces(at.layer).measures(&at.face, by))
                .ok_or("no face")?
        }).unwrap_or(m.held),
        FaceRead::Every(e) => match e.decide(&map.every, &At { sk, map, read }) {
            Ok(broke) => broke.is_none(),
            Err(_) => r.held(),
        },
        FaceRead::Taken { .. } => true,
        FaceRead::Fixed(held) => *held,
    };
    let turned = map.along.iter().flat_map(|w| {
        let now: Vec<bool> = w.reads.iter().map(solved).collect();
        let made = w.truth.value();
        let again = w.truth.holds(&|k| now[k]) != made;
        w.reads.iter().zip(now).filter(move |(r, now)| again && *now != r.held())
            .filter_map(move |(r, _)| Some((w.at, said(r, sk, map, read)?, (made, w.set.as_str()))))
    });
    let turned = turned.map(|(at, (solid, what), made)| (at, solid, (solid, what, made)));
    grouped(turned).into_iter().map(|(at, (solid, what, (made, set)), n)| {
        let of = match (set, made) {
            (s, true) => format!("the set `{s}` was decided at the seed, so the face is in it"),
            (s, false) => format!("the set `{s}` was decided at the seed, so the face is left \
                out of it"),
        };
        Diag::new(Code::E080, at, None, format!(
            "`{}`'s {what}{}: {of} — seed the drawing nearer where it solves",
            public_path(solid), more(n, "face")
        ))
    }).collect()
}

/// The solid a read is of, and how it came out where the drawing is seeded and where it solves,
/// it having come out the other way there: nothing for one no pose changes.
fn said<'r>(r: &'r FaceRead, sk: &Sketch, map: &'r SourceMap, read: &Read)
    -> Option<(&'r str, String)> {
    Some(match r {
        FaceRead::Along(a) => {
            let (seeded, solved) = if a.held { ("", "not ") } else { ("not ", "") };
            (a.solid.as_str(), format!(
                "face `{}` is {seeded}`{} {}` where the drawing is seeded, but {solved}where it \
                 solves", a.face, a.along.word(), public_path(&a.line)
            ))
        }
        FaceRead::Through(t) => {
            let (seeded, solved) = if t.held { ("", "not ") } else { ("not ", "") };
            (t.solid.as_str(), format!(
                "`{}` is {seeded}on {} where the drawing is seeded, but {solved}where it solves",
                public_path(&t.point), crate::vocab::face_quoted(&format!("{}.{}", t.solid, t.face))
            ))
        }
        FaceRead::Measured(m) => {
            let (seeded, solved) = if m.held { ("holds", "not") } else { ("does not hold", "does") };
            let face = m.faces.first()?;
            let measures = m.cond.measures();
            let (by, of) = measures.first()?;
            (face.solid.as_str(), format!(
                "`{}`, asked of {}, {seeded} as compared where the drawing is seeded, but {solved} \
                 where it solves", by.text(of),
                crate::vocab::face_quoted(&format!("{}.{}", face.solid, face.face))
            ))
        }
        FaceRead::Every(e) => {
            let (seeded, solved) = match e.broke {
                None => ("holds", "not"),
                Some(_) => ("does not hold", "does"),
            };
            // the face that breaks it, wherever it is broken
            let broke = e.broke.or_else(|| e.decide(&map.every, &At { sk, map, read }).ok()?)?;
            let on = e.on.as_ref()?;
            (on.solid.as_str(), format!(
                "`{}`, asked of {}, {seeded} where the drawing is seeded, but {solved} where it \
                 solves (`{}` being {})", e.text, crate::vocab::face_quoted(&on.name), e.bound,
                crate::vocab::face_quoted(&map.every[e.over].faces[broke].name)
            ))
        }
        FaceRead::Meets { solid, faces: [x, y], held, .. } => {
            let (seeded, solved) = if *held { ("meet", "not") } else { ("do not meet", "do") };
            (solid.as_str(), format!(
                "faces `{x}` and `{y}` {seeded} where the drawing is seeded, but {solved} where it \
                 solves"
            ))
        }
        FaceRead::Taken { .. } | FaceRead::Fixed(_) => return None,
    })
}

/// Each statement and solid's first item, and how many more it has, in the order they come.
fn grouped<'a, T>(items: impl Iterator<Item = (Span, &'a str, T)>) -> Vec<(Span, T, usize)> {
    let mut out: Vec<(Span, &str, T, usize)> = Vec::new();
    for (at, solid, t) in items {
        match out.iter_mut().find(|m| m.0 == at && m.1 == solid) {
            Some(m) => m.3 += 1,
            None => out.push((at, solid, t, 0)),
        }
    }
    out.into_iter().map(|(at, _, t, n)| (at, t, n)).collect()
}

/// `(and one {noun} more)`, or how many more, after the first said.
fn more(n: usize, noun: &str) -> String {
    match n {
        0 => String::new(),
        1 => format!(" (and one {noun} more)"),
        n => format!(" (and {n} {noun}s more)"),
    }
}

/// **What `name` stands for to a set over faces** (#763, #993), where the drawing stands in
/// `sk`, each entity by `of`: a point's place in space, else a direction (`direction`).
pub(super) fn drawn(sk: &Sketch, of: impl Fn(&str) -> Option<EntRef>, name: &str) -> Option<Drawn> {
    if let Some(e) = of(name).filter(|e| e.kind == EntKind::Point) {
        return Some(Drawn::Point(sk.world_point(e.i())));
    }
    direction(sk, of, name).map(Drawn::Direction)
}

/// **The direction `name` stands for** (#763), where the drawing stands in `sk`, each entity by
/// `of`: an axis's own, a line's from its first point to its second (`analysis::direction`), or a
/// frame's `u`, `v` or `normal` (`n`) under the frame's name.
fn direction(sk: &Sketch, of: impl Fn(&str) -> Option<EntRef>, name: &str)
    -> Option<[f64; 3]> {
    if let Some(e) = of(name) {
        return crate::diagnose::analysis::direction(sk, e).ok();
    }
    let (frame, member) = name.rsplit_once('.')?;
    let b = sk.basis(of(frame).filter(|e| e.kind == EntKind::Frame)?.i());
    match member {
        "u" => Some(b.u),
        "v" => Some(b.v),
        "n" | super::NORMAL => Some(b.normal()),
        _ => None,
    }
}
