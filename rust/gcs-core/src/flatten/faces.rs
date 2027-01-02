//! **A face of a solid is a set** (§6.9, §6.21, #162 F5, [0.68]): `b0.near`, `b0.far`, a side
//! `b0.ab`, and through a body `body.b0.near`, each the face, and `.surface` the surface it lies
//! on — its *carrier*, the face carried past its edges.  What is drawn on a face is drawn on its
//! surface: `m coincident b0.near.surface` puts a point on it, and `v1 tangent(at: v1.origin)
//! b0.near.surface` is a plane lying on it, which is sketching on a face.
//!
//! **One meaning, two representations**: this is the surface as the solve reads it, rows over the
//! drawing's unknowns, for a point or a plane the drawing draws.  A region's point reads the same
//! face off the solid as the solid stands (`solid::faces`, #183) — the face bounded by its edges,
//! or with `.surface` the whole surface — after the solve.  So the set is made here under a name
//! the source cannot write (`b0.near#surface`), and only the statement that asked for it is
//! pointed at it: a region's body naming the same face never meets it.
//!
//! The set is made here, from the solid's own text, before the uses are expanded, so every use
//! is an ordinary one.  Its body is written over what the solid is written over, so it follows
//! the solid's extents and its profile wherever they move:
//!
//! * a cap at the extent `D`: `{ p | p distance(D, along: n) f0#plane }` (`p coincident f0#plane`
//!   at `D = 0`), `near` at the higher ordinate and `far` at the lower;
//! * a side over the straight edge `e`: `{ p | p level(M) e.p1 }`, `M` a hidden axis square to
//!   `e` and parallel to the profile's plane — the plane through `e` along the normal — or leaning
//!   off that plane by the draft (`Walk::lean`).
//!
//! * what a revolution's edge `e` sweeps about `ax` (#373): `{ p | p coincident(about: ax) e }` —
//!   a cone, a cylinder or a plane over a straight one, a torus or a sphere over a round one.
//!
//! `f0#plane` is a name the source cannot write: the plane the face's edges are drawn in, which
//! only the elaborator knows (memberships), bound there before any relation reads it
//! (`Expansion::face_planes`).  The hidden axis is seeded there too (`Expansion::face_axes`).
//!
//! * what a face family's edge sweeps (#243), `boundary(body.sec.bc.side)`: a point of it is on
//!   the edge of the family's station at *some* value of its number, so the set is `{ p | p
//!   coincident e }` over a station of its own, the call as written with that number left to the
//!   solve (`Walk::station`) — one a use, since two points stand at two stations; over a chain
//!   (#1576), a station of the link the point starts nearest (`Walk::leg_read`);
//! * a family's cap, `body.start` and `body.end`: the plane the station's face is drawn in at
//!   that end of the interval.
//!
//! * the ends of a partial turn (#373): the face's plane, and the plane through the axis that is
//!   it turned (`Walk::turn_end`);
//! * a prism's side over a circle or an arc (#162): a cylinder, or drafted a cone
//!   (`Walk::round_side`);
//! * its side over a spline, and what a spline turned sweeps (#373, #737): a point of it is where
//!   some point of the curve is carried, a point one use's own (`Walk::along_curve`),
//!   and a plane touches it there as it touches what the curve's tangent line sweeps
//!   (`Walk::tangent_line`, #162).
//!
//! What has no carrier yet is refused at the use, in its words: a `through:` solid's caps (known
//! only after the solve), a side over a spline drafted, a side whose frame has to be integrated to
//! its station (`program::stations::beside`), and what a motion sweeps.

use super::*;
use super::apply::local;
use crate::model::EntKind;
use crate::program::public_path;
use crate::vocab::written_path;
use crate::constraints::Fixity::Infix;
use crate::syntax::{Arg, Chained, DeclName, Lowered, Member, OpArg, Relation, SetLit, Sweep, Worded};

/// The plane a face of a solid is drawn in, by the hidden name its carriers read it under — see
/// `Expansion::face_planes`.
#[derive(Clone, Debug)]
pub struct FacePlane {
    /// `{face}#plane`, absolute.
    pub key: String,
    /// What the face is made of — its edges or points — by absolute name, every one of which
    /// must be drawn in the one plane.
    pub edges: Vec<String>,
    /// The use that asked for it, where a refusal is said.
    pub span: Span,
    /// The face's name, for that refusal.
    pub face: String,
    /// Whether a carrier reads its normal, which is then made (`{face}#plane.normal`).
    pub normal: bool,
}

/// The hidden axis a side's carrier is level along — see `Expansion::face_axes`.
#[derive(Clone, Debug)]
pub struct FaceAxis {
    /// `{face}#{edge}#m`, absolute, or an end's `{solid}.end#m`.
    pub key: String,
    /// Which way it starts out.
    pub toward: Toward,
    /// The face's plane, `FacePlane::key`.
    pub plane: String,
}

/// A station of a face family drawn beside it, its running number the drawing's own unknown — see
/// `Expansion::stations_beside`.
#[derive(Clone, Debug)]
pub struct StationBeside {
    /// Its instance, absolute.
    pub station: String,
    /// The use it was drawn for, where a refusal is said.
    pub span: Span,
    /// The face that use names, for that refusal.
    pub face: String,
    /// The station the family itself holds drawn, which a surface its side is read as is carried
    /// from (`Walk::swept_side`), and not one beside it.
    pub home: bool,
    /// Over a chain, the stations the family draws on the links before this one's, each absolute:
    /// the frame here is the one they carry on.
    pub before: Vec<String>,
    /// Where it starts, one the use drew.
    pub start: Option<StationStart>,
}

/// Where a station a use drew starts (`program::stations::begun`).
#[derive(Clone, Debug)]
pub struct StationStart {
    /// Its running number, absolute, and the interval it is begun within.
    pub number: String,
    pub ends: (f64, f64),
    /// The station the family holds drawn there, absolute, at the middle of the interval.
    pub home: String,
    /// The point put on it and the paths its call is given, by absolute names, one of which its
    /// number is taken to be a place on; none of a station whose number is held.
    pub on: Option<(String, Vec<String>)>,
}

/// A point put on a side of a face family run over a chain, whose link is the one it starts by
/// (#1576) — see `Expansion::links_wanted`.
#[derive(Clone, Debug)]
pub struct LinkWanted {
    /// The family's station and the point, `Named::links`' key.
    pub key: String,
    /// The point, absolute.
    pub point: String,
    /// The links each leg runs, one of each chain run in step, by absolute name.
    pub legs: Vec<Vec<String>>,
}

/// Where a hidden axis starts out in its face's plane or off it, by absolute names.
#[derive(Clone, Debug)]
pub enum Toward {
    /// Square to this edge within the plane: a prism's side.
    Side(String),
    /// Into the material of the face, square to this edge, so many degrees from the plane's normal
    /// (`Walk::lean`) — within the plane where the draft is no number yet: a drafted side.
    Lean { edge: String, off: Option<f64> },
    /// The plane's normal turned about this line or axis by so many degrees — none where the turn
    /// is no number yet: the end of a revolution.
    End { about: String, turn: f64 },
}

/// Where a point put on what a curve sweeps is read on the curve, to start where that point
/// stands (`Walk::along_curve`) — see `Expansion::curve_places`.  By absolute names.
#[derive(Clone, Debug)]
pub struct CurvePlace {
    /// The hidden point of the curve, and the far end of the line it is carried along.
    pub at: String,
    pub far: String,
    pub curve: String,
    /// The line or axis it is turned about, or none: square to the curve's plane.
    pub about: Option<String>,
    /// The point the use puts there.
    pub like: Option<String>,
    /// What a plane touching the face at that point is read off (`Walk::tangent_line`).
    pub touch: Option<CurveTouch>,
}

/// Where the parts a tangency at a place on a curve makes start out (`Walk::tangent_line`): the
/// far end of the curve's tangent line there, and the axis square to it in the curve's plane.
#[derive(Clone, Debug)]
pub struct CurveTouch {
    pub far: String,
    pub square: Option<String>,
}

/// Where the parts of a round side's carrier start out (`Walk::round_side`) — see
/// `Expansion::round_sides`.  By absolute names.
#[derive(Clone, Debug)]
pub struct RoundSide {
    /// The hidden axis through the centre.
    pub axis: String,
    /// The hidden point of a circle the line stands on; an arc's stands on its start.
    pub at: Option<String>,
    /// The line's far end.
    pub far: String,
    /// The circle or the arc.
    pub curve: String,
    /// The lean of a drafted side.
    pub lean: Option<RoundLean>,
}

/// How a drafted round side leans, and where what says so starts out (`Walk::round_side`).
#[derive(Clone, Debug)]
pub struct RoundLean {
    /// The hidden axis square to the radius the line stands at the end of.
    pub square: String,
    /// The plane of the face, and the edges it is bounded by: which side of the edge the material
    /// is.
    pub plane: String,
    /// The draft in degrees, negative below the face's plane; none where it is no number yet.
    pub draft: Option<f64>,
}

/// One edge of a face's boundary, as the solid swept from it names its side
/// (`program::solids::faces::build_face`): the last name of the edge, through a chain or a face
/// standing in its place, or for a hole's `{loop}.{edge}`; a straight run the face makes to a
/// corner is `close{k}`, in the order it makes them (`close_gaps`).
#[derive(Clone)]
struct Side {
    name: String,
    /// The edge, absolute.
    abs: String,
    of: Of,
}

/// What an item of a face's boundary is.
#[derive(Clone, PartialEq)]
enum Of {
    /// An edge the drawing has.
    Edge,
    /// A corner the loop turns at: no side, but in the plane the face is drawn in.
    Corner,
    /// The straight run between two corners, each absolute: a line once a side reads it.
    Run(String, String),
    /// A straight run between a corner and an edge, whose end there is the elaborator's to find.
    Gap,
}

impl Side {
    /// Whether it is the side called `name`.
    fn is(&self, name: &str) -> bool { self.of != Of::Corner && self.name == name }
}

/// A face or a closed chain as written.
struct Loop {
    edges: Vec<Ref>,
    holes: Vec<Ref>,
    scope: Scope,
    /// Written `-> close`, so the way back to its first item is a run.
    close: bool,
    /// Whether `edges` is every item: a stretch of a curve is none.
    whole: bool,
}

/// What a statement in the walk's output declares, read once for every face a use names.
struct Table {
    /// Every solid, by absolute name: its declaration and the scope it was written in.
    solids: BTreeMap<String, (Decl, Scope, crate::syntax::StmtId, Span)>,
    /// Every face and closed chain, by absolute name: what its boundary is made of as written,
    /// and what each of its holes is, in its scope.
    faces: BTreeMap<String, Loop>,
    /// Every line, by absolute name, with its ends as far as they are named.
    lines: BTreeMap<String, Vec<String>>,
    /// Every circle and arc, by absolute name.
    rounds: BTreeSet<String>,
    /// Those of them that are arcs, which have a start to stand on.
    arcs: BTreeSet<String>,
    /// Every circle, arc and spline, by absolute name: the plane it is drawn in, as written, and
    /// the scope that reads it.
    curves: BTreeMap<String, (crate::syntax::Membership, Scope)>,
    /// Each body's operands, by absolute name: its stock and what is united, cut or bound.
    operands: BTreeMap<String, Vec<String>>,
    /// What is drawn that can lie on a face (#1394), by absolute name: its kind, and how many
    /// control points a spline has.
    drawn: BTreeMap<String, (EntKind, usize)>,
}

impl Walk<'_> {
    /// Every face of a solid a set's word names, made a set before the uses are expanded — each
    /// once, under `{solid}.{path}` — and a statement naming one that cannot be dropped, said
    /// once at the operand.
    pub(super) fn face_sets(&mut self) {
        // nothing to look up unless a solid is made and a set's word names a path
        let solid = |st: &Stmt| matches!(&st.kind, StmtKind::Decl(d) if d.kind == EntKind::Solid);
        let by_path = |st: &Stmt| match &st.kind {
            StmtKind::Relation(r) => r.form.written()
                .is_some_and(|w| sets::may_use(w) && w.ops.iter().any(|o| !o.path.is_empty())),
            _ => false,
        };
        let by_path = |st: &Stmt| by_path(st) || !self.faces.sets.is_empty();
        if !self.standard.given.any() && !self.out.iter().any(|(st, ..)| solid(st))
            || !self.out.iter().any(|(st, ..)| by_path(st))
        {
            return;
        }
        self.pieces();
        let alias = self.alias_table();
        // each operand naming a solid's face: where it stands, the solid, and the path past it
        let mut wanted: Vec<(usize, usize, Span, String, Vec<String>, Option<String>)> = Vec::new();
        // and each naming a set of faces (#993), as it is resolved
        let mut chosen: Vec<(usize, usize, Span, String, Vec<String>)> = Vec::new();
        let access = self.access_now(&alias);
        for (i, (st, _, sc)) in self.out.iter().enumerate() {
            let StmtKind::Relation(r) = &st.kind else { continue };
            let Some(w) = r.form.written().filter(|w| sets::may_use(w)) else { continue };
            // (one reading what it was not given is left for `resolve` to say so, §8.3)
            if self.reads_past(&st.kind, sc, &access, &alias) {
                continue;
            }
            for (k, op) in w.ops.iter().enumerate() {
                if let Some((abs, rest)) = self.look(&alias).raw(op, sc) {
                    if super::queries::Read::of(&self.faces).names(&abs, &rest) {
                        chosen.push((i, k, op.span, abs, rest));
                    } else if !rest.is_empty() && !self.sets.made.contains_key(&abs) {
                        // the point put on it, first: `q coincident S`
                        let like = w.ops.first().filter(|_| k > 0)
                            .and_then(|q| self.look(&alias).raw(q, sc)).map(dotted);
                        wanted.push((i, k, op.span, abs, rest, like));
                    }
                }
            }
        }
        if wanted.is_empty() && chosen.is_empty() {
            return;
        }
        let table = self.table(&alias);
        for (i, k, span, abs, rest) in chosen {
            self.curve_on_set(&table, &alias, (i, k), span, &abs, &rest);
        }
        // each point a plane touches a face at, by the face: a face family's side is read there as a
        // surface, and not at one station
        let touched: BTreeSet<(String, Vec<String>, String)> = wanted.iter()
            .filter(|(i, ..)| self.touches(*i)).filter_map(|(i, _, _, abs, rest, _)| {
                let StmtKind::Relation(r) = &self.out[*i].0.kind else { return None };
                let p = at(r.form.written()?)?;
                let p = dotted(self.look(&alias).raw(p, &self.out[*i].2)?);
                Some((abs.clone(), rest.clone(), p))
            }).collect();
        let on: BTreeSet<(String, Vec<String>, String)> = wanted.iter()
            .filter(|(i, ..)| !self.touches(*i))
            .filter_map(|(.., abs, rest, like)| Some((abs.clone(), rest.clone(), like.clone()?)))
            .collect();
        // each plane touching what a curve sweeps, once every point is on what it is put on
        let mut touching: Vec<(usize, usize, Span, String, Sweeping, Scope)> = Vec::new();
        for (i, k, span, abs, rest, like) in wanted {
            if !table.solids.contains_key(&abs) && !table.operands.contains_key(&abs) {
                // (a file's body has faces a curve is read against, and none of them drawn here)
                if self.standard.given.gives(&abs) {
                    self.curve_on_face(&table, &alias, (i, k), span, &abs, &rest, None);
                }
                continue; // not a solid: whatever it is, it is someone else's to read
            }
            // a face is the face; what is drawn on it here is drawn on the surface it lies on
            // the member read past a solid, as `resolve` reads it (#188)
            let surface = |l: &String| Member::of(l) == Some(Member::Surface);
            let face = rest.split_last().filter(|(l, f)| surface(l) && !f.is_empty())
                .map(|(_, f)| f);
            // a curve in the face itself (#1394): the relation, or its claim
            if face.is_none() && self.curve_on_face(&table, &alias, (i, k), span, &abs, &rest, None)
            {
                continue;
            }
            let Some(face) = face else {
                let said = format!("{}.{}", public_path(&abs), rest.join("."));
                let m = if rest.len() == 1 && surface(&rest[0]) {
                    let s = public_path(&abs);
                    format!("`{said}` is every face of `{s}`: a point or a plane is drawn on one \
                             face's surface, `boundary({s}.near.side)`")
                } else {
                    format!("`{said}` is the face, bounded by its edges; a point or a plane is \
                             drawn on the surface it lies on, `boundary({said}.side)`")
                };
                self.once(Code::E040, span, m);
                self.checks.refused.push(span);
                continue;
            };
            // under a name the source cannot write, so only this statement reads the set: a
            // region's reading of the same face is the face's own (`solid::faces`)
            // — and a mirrored instance's face read from outside it, its image, is another (#578)
            let from = self.out[i].2.clone();
            let places = self.faces.places.len();
            let mut one = self.image_of(&abs, &from); // or this use's own, made for one use
            let key = format!("{abs}.{}{}{one}", face.join("."), Member::Surface.key());
            if !self.sets.made.contains_key(&key) {
                let touches = self.touches(i);
                let of = |p: String| (abs.clone(), rest.clone(), p);
                let family = match touches {
                    true => Touched::Plane { on: self.touched_at(&alias, i)
                        .is_some_and(|p| on.contains(&of(p))) },
                    false if like.clone().is_some_and(|p| touched.contains(&of(p))) =>
                        Touched::Point,
                    false => Touched::No,
                };
                self.faces.by = match touches {
                    true => self.touched_at(&alias, i),
                    false => like.clone(),
                };
                match self.carrier(&table, &alias, &abs, face, span, &from, (touches, family)) {
                    Ok(Carrier::Surface(swept)) => {
                        self.on_swept((i, k), &swept, span);
                        continue;
                    }
                    Ok(Carrier::Set(site)) => {
                        self.names.insert(key.clone());
                        self.sets.made.insert(key, site);
                    }
                    Ok(Carrier::Swept(what)) => {
                        touching.push((i, k, span, format!("{abs}.{}", face.join(".")), what, from));
                        continue;
                    }
                    Ok(Carrier::Station(site)) => {
                        if matches!(&self.out[i].0.kind, StmtKind::Relation(r) if r.claim) {
                            let m = format!("a point on `{}` is read at a place of its own the \
                                solve finds, which a claim cannot add",
                                format_args!("{}.{}", public_path(&abs), face.join(".")));
                            self.once(Code::E040, span, m);
                            self.checks.refused.push(span);
                            continue;
                        }
                        let own = keys::use_of(self.sets.made.len());
                        self.names.insert(format!("{key}{own}"));
                        self.sets.made.insert(format!("{key}{own}"), site);
                        one.push_str(&own);
                    }
                    // and a statement over it says nothing more: it was said at the operand
                    Err(m) => {
                        self.once(Code::E040, span, m);
                        self.checks.refused.push(span);
                        continue;
                    }
                }
            }
            if let [place] = &mut self.faces.places[places..] {
                place.like = like;
            }
            self.on_surface(&alias, (i, k), &format!("{abs}.{}", face.join(".")), &one);
        }
        for (i, k, span, face, what, from) in touching {
            match self.tangent_line(&table, &alias, i, &what, span, &from) {
                Ok(site) => {
                    let own = keys::use_of(self.sets.made.len());
                    let key = format!("{face}{}", Member::Surface.key());
                    self.names.insert(format!("{key}{own}"));
                    self.sets.made.insert(format!("{key}{own}"), site);
                    self.on_surface(&alias, (i, k), &face, &own);
                }
                Err(m) => {
                    self.once(Code::E040, span, m);
                    self.checks.refused.push(span);
                }
            }
        }
    }

    /// Statement `i`'s operand `k`, on the surface of the face `face`, made to read the set made
    /// of that (`surface_of`).
    fn on_surface(&mut self, alias: &BTreeMap<String, String>, (i, k): (usize, usize), face: &str,
                  one: &str) {
        let sc = self.out[i].2.clone();
        let StmtKind::Relation(r) = &self.out[i].0.kind else { return };
        let Some(op) = r.form.written().and_then(|w| w.ops.get(k)) else { return };
        let mut op = op.clone();
        self.surface_handed(alias, &mut op, &sc, face, one);
        if let StmtKind::Relation(r) = &mut self.out[i].0.kind {
            if let Some(w) = r.form.written_mut() {
                w.ops[k] = op;
            }
        }
    }

    /// `r`, the surface of the face `face` read in `sc`, as the name of the set made of it
    /// (`surface_of`) — and where `r` reads the face by the name it was handed it under, a
    /// formal's or a group's member, that name's own surface said to be that set.
    fn surface_handed(&mut self, alias: &BTreeMap<String, String>, r: &mut Ref, sc: &Scope,
                      face: &str, one: &str) {
        let of = match r.path.split_last() {
            Some((Seg::Field(f), past)) if Member::of(&f.text) == Some(Member::Surface) => past,
            _ => &r.path[..],
        };
        let fields: Option<Vec<String>> = of.iter().map(|s| match s {
            Seg::Field(f) => Some(f.text.clone()),
            _ => None,
        }).collect();
        surface_of(r, one);
        let Some(past) = fields else { return };
        let mut segs: Vec<String> = std::iter::once(r.root.text.clone()).chain(past).collect();
        let hidden = format!("{}{one}", Member::Surface.key());
        // (a name alone took the surface's own, `s#surface`)
        if let Some(plain) = segs[0].strip_suffix(&hidden).filter(|_| segs.len() == 1) {
            segs[0] = plain.to_string();
        }
        let root = (!sc.closed).then(String::new);
        let mut from: Vec<String> = sc.prefixes.iter().cloned().chain(root).collect();
        for _ in 0..super::MAX_DEPTH {
            let fields: Vec<&str> = segs.iter().map(String::as_str).collect();
            let Some((take, at, to)) = self.look(alias).handed_at(&fields, &from) else { return };
            if take == fields.len() {
                let name = format!("{at}{}{hidden}", fields.join("."));
                if !self.aliases.iter().any(|(key, ..)| *key == name) {
                    let set = Ref::dotted(&format!("{face}{hidden}"), r.span);
                    self.aliases.push((name, set, Scope::absolute()));
                }
                return;
            }
            segs = to.split('.').map(str::to_string).chain(segs[take..].iter().cloned()).collect();
            from = vec![String::new()];
        }
    }

    /// Whether statement `i` is a tangency stated at a point, `v tangent(at: p) S`.
    fn touches(&self, i: usize) -> bool {
        let StmtKind::Relation(r) = &self.out[i].0.kind else { return false };
        !r.claim && r.form.written().is_some_and(|w| w.word.text == "tangent" && at(w).is_some())
    }

    /// **A curve in a face** (§6.9 [0.303], #1394): `score in plate.body.far`, statement `i`'s
    /// operand `k` the face `{abs}.{rest}` itself and its other a line, an arc, a circle or a
    /// spline — whether it is one, so nothing more is to be read of it here.
    ///
    /// Claimed, `claim score in F`, it is a claim read off
    /// the exact face (`model::OnFace`), and nothing is made of it.  Stated, it is that as well,
    /// and lays the curve in the plane the face lies on: a line by its ends, a spline by its
    /// control points, and a circle or an arc by its centre and the plane it is drawn in, each an
    /// ordinary use of `boundary(F.side)` made here beside it, described as the statement was
    /// written.
    fn curve_on_face(&mut self, t: &Table, alias: &BTreeMap<String, String>, (i, k): (usize, usize),
                     span: Span, abs: &str, rest: &[String], set: Option<&str>) -> bool {
        let (st, path, sc) = {
            let (st, path, sc) = &self.out[i];
            (st.clone(), path.clone(), sc.clone())
        };
        let StmtKind::Relation(r) = &st.kind else { return false };
        let Some(w) = r.form.written().filter(|w| {
            w.word.text == "inside" && w.ops.len() == 2 && k == 1 && w.args.is_empty()
                && matches!(w.lowered, Lowered::Set | Lowered::Every)
        }) else { return false };
        if rest.len() == 1 && Member::of(&rest[0]) == Some(Member::Surface) {
            return false;
        }
        // (what names nothing is said as that, where it is read, and not of the face)
        let Some((curve, past)) = self.look(alias).raw(&w.ops[0], &sc) else { return true };
        let Some(&(kind, ctrl)) = t.drawn.get(&curve).filter(|_| past.is_empty()) else {
            return false;
        };
        let named = match set {
            Some(set) => set.to_string(),
            None => format!("{abs}.{}", rest.join(".")),
        };
        let said = public_path(&named);
        let piece = self.sets.pieces.contains_key(&curve);
        let mut refuse = |m: String| {
            self.once(Code::E040, span, m);
            self.checks.refused.push(span);
            true
        };
        // **a line is the infinite line** (#1922): what is asked of every point is asked of a piece
        if kind == EntKind::Line && w.lowered == Lowered::Every && !piece {
            let l = ref_text(&w.ops[0]);
            return refuse(format!("`{l}` is the whole of a line, which runs on both ways, and what \
                holds of its points is asked of a piece of it: `claim every q in \
                std.sets.Segment({l}.p1, {l}.p2): q in {said}` is the piece drawn"));
        }
        if !matches!(kind, EntKind::Line | EntKind::Circle | EntKind::Arc | EntKind::Spline) {
            return refuse(format!("`{}` is {}, which is not yet read on a face: a line, an arc, a \
                circle or a spline is", public_path(&curve), kind.a()));
        }
        let (at, score) = (w.word.span, w.ops[0].clone());
        let claim = r.claim;
        if !claim {
            // the plane it is laid in, or why the face has none to lay it in
            let checked = format!("; where it lies is checked by `claim {} in {said}`",
                                  ref_text(&score));
            let one = self.image_of(abs, &sc);
            let key = format!("{named}{}{one}", Member::Surface.key());
            // (such a face is a body's own (#993), or one of a body made with it)
            if !t.solids.contains_key(abs) && !t.operands.contains_key(abs)
                || rest.last().is_some_and(|f| f.starts_with(crate::model::GIVEN_FACE)) {
                self.checks.refused.push(span);
                self.once(Code::E040, span, format!("`{said}` is a face of a body a file \
                    gives, which nothing drawn is laid on yet: draw `{0}` where the face is, and say so \
                    by `claim {0} in {said}`", ref_text(&score)));
                return true;
            }
            if !self.sets.made.contains_key(&key) {
                match self.carrier(t, alias, abs, rest, span, &sc, (false, Touched::No)) {
                    Ok(Carrier::Set(site)) => {
                        self.names.insert(key.clone());
                        self.sets.made.insert(key.clone(), site);
                    }
                    Ok(Carrier::Station(_) | Carrier::Swept(_) | Carrier::Surface(_)) => {}
                    Err(m) => {
                        // (a face there is none of is claimed on no better)
                        let checked = if m.contains("names no face") { "" } else { &checked };
                        self.once(Code::E040, span, format!("{m}{checked}"));
                        self.checks.refused.push(span);
                        return true;
                    }
                }
            }
            if !self.sets.made.get(&key).is_some_and(|on| !round(on) && self.flat(t, abs, rest)) {
                self.once(Code::E040, span, format!("`{said}` is not a flat face, and a curve is \
                    stated to lie on a flat one alone yet{checked}"));
                self.checks.refused.push(span);
                return true;
            }
            let worded = Worded {
                word: "in".to_string(),
                ops: vec![score.clone()],
                args: String::new(),
                sets: vec![(1, said.clone())],
                through: Vec::new(),
                laid: Some(0),
                span: at,
            };
            let mut surface = w.ops[1].clone();
            self.surface_handed(alias, &mut surface, &sc, &named, &one);
            let on = |p: Ref| relation("coincident", vec![p, surface.clone()], Vec::new(), at);
            let rows = match kind {
                EntKind::Line => vec![on(field(&score, "p1", at)), on(field(&score, "p2", at))],
                EntKind::Spline => (0..ctrl).map(|n| {
                    on(field(&score, &keys::control(n), at))
                }).collect(),
                _ => {
                    let center = field(&score, "center", at);
                    let about = OpArg::Named(Name { text: "at".into(), span: at },
                                             Arg::Ref(center.clone()));
                    let plane = field(&center, "plane", at);
                    vec![on(center), relation("tangent", vec![plane, surface.clone()], vec![about], at)]
                }
            };
            for (n, mut row) in rows.into_iter().enumerate() {
                // each a use of the face's surface as the notation of sets says one
                if let Some(w) = row.form.written_mut() {
                    w.lowered = Lowered::Set;
                }
                // (and an application of its own)
                row.word = Some(Worded { laid: Some(n as u32), ..worded.clone() });
                row.class = r.class.clone();
                row.within = r.within.clone();
                let made = Stmt { kind: StmtKind::Relation(row), ..st.clone() };
                self.out.push((made, path.clone(), sc.clone()));
            }
        }
        // and the statement itself is read once the solids are made (`program::solids::claims`)
        if let StmtKind::Relation(r) = &mut self.out[i].0.kind {
            if let Some(w) = r.form.written_mut() {
                w.lowered = Lowered::Every;
            }
        }
        true
    }

    /// **The piece of a line a claim puts on a face** (#1922), `claim every q in
    /// std.sets.Segment(a, b): q in body.far` or a name for that set: the line the set draws, which
    /// the face is read along between its ends, called what the source calls the set.
    fn pieces(&mut self) {
        let claimed = |st: &Stmt| match &st.kind {
            StmtKind::Relation(r) => r.form.written().filter(|w| w.lowered == Lowered::Every)
                .map(|w| (w.ops[0].clone(), w.ops[1].clone())),
            _ => None,
        };
        if self.sets.made.is_empty() || !self.out.iter().any(|(st, ..)| claimed(st).is_some()) {
            return;
        }
        let alias = super::resolve::Lazy::new(self);
        let found: Vec<(usize, String, String)> = self.out.iter().enumerate()
            .filter_map(|(i, (st, _, sc))| {
                let (set, face) = claimed(st)?;
                let (abs, rest) = self.look(&alias).raw(&set, sc)?;
                let site = self.sets.made.get(&abs).filter(|_| rest.is_empty())?;
                let [line, a, b] = site.segment(self.units)?;
                let (line, rest) = self.look(&alias).raw(line, site.scope())?;
                // drawn from the one end to the other, and no further
                let ends = self.out.iter().find_map(|(st, _, sc)| match &st.kind {
                    StmtKind::Decl(d) if d.kind == EntKind::Line && d.name.key().text == line =>
                        Some(d.children.iter().flatten().map(|k| match k {
                            Kid::Ref(r) => self.look(&alias).raw(r, sc).map(dotted),
                            _ => None,
                        }).collect::<Vec<_>>()),
                    _ => None,
                })?;
                let between = [a, b].map(|r| self.look(&alias).raw(r, site.scope()).map(dotted));
                if !rest.is_empty() || ends != between || between[0].is_none() {
                    return None;
                }
                // (what the face names is judged where it is written, the line being the walk's)
                self.look(&alias).find(&face, sc)?;
                let said = match abs.contains('#') {
                    true => self.set_written(&set),
                    false => public_path(&abs),
                };
                Some((i, line, said))
            }).collect();
        drop(alias);
        for (i, line, said) in found {
            self.out[i].2 = Scope { found: true, closed: false, ..self.out[i].2.clone() };
            if let StmtKind::Relation(r) = &mut self.out[i].0.kind {
                if let Some(w) = r.form.written_mut() {
                    w.ops[0] = Ref::dotted(&line, w.ops[0].span);
                }
            }
            self.sets.pieces.insert(line, said);
        }
    }

    /// **A curve in a set of faces** (#993): `score in wall` is in the faces `{abs}.{rest}` holds,
    /// one or the pieces of one surface, laid in that surface under the set's own name.  A set not
    /// made yet, or that holds no face, is said or waited on where it is read (`queries::Read`).
    fn curve_on_set(&mut self, t: &Table, alias: &BTreeMap<String, String>, at: (usize, usize),
                    span: Span, abs: &str, rest: &[String]) {
        let mut on = Ref::dotted(abs, span);
        let (solid, face, apart) = {
            let faces = super::queries::Read::of(&self.faces);
            let Ok(Some((solid, path))) = faces.read(abs, rest, &on, &self.out[at.0].2) else {
                return;
            };
            on.path = path;
            let names = |path: &[Seg]| path.iter().map(|s| match s {
                Seg::Field(f) => Some(f.text.clone()),
                _ => None,
            }).collect::<Option<Vec<String>>>();
            let face = match &on.path[..] {
                [Seg::Faces(_, faces)] => faces.first().cloned(),
                path => names(path),
            };
            // (a side of it is a point's to be on)
            let Some(face) = face.filter(|f| !f.is_empty()) else { return };
            (solid, face, faces.sideless(&on).is_some())
        };
        let set = std::iter::once(abs).chain(rest.iter().map(String::as_str))
            .collect::<Vec<_>>().join(".");
        let StmtKind::Relation(r) = &self.out[at.0].0.kind else { return };
        let curve = at.1 == 1 && r.form.written().is_some_and(|w| w.word.text == "inside");
        if apart && curve && !r.claim {
            self.once(Code::E040, span, format!("the faces of `{0}` lie on more than one surface, \
                and a curve is stated to lie on one: name a face of it, or add to `{0}` a condition \
                that only one meets", public_path(&set)));
            self.checks.refused.push(span);
            return;
        }
        self.curve_on_face(t, alias, at, span, &solid, &face, Some(&set));
    }

    /// Whether the face `{abs}.{rest}` a carrier was found for is flat: a prism's cap or side, an
    /// end of a turn, a family's cap — and not what a revolution's edge sweeps, or a family's.  (A
    /// prism's round side is told by its set, `round`.)
    fn flat(&self, t: &Table, abs: &str, rest: &[String]) -> bool {
        let mut solid = abs.to_string();
        let (end, mut steps) = rest.split_last().expect("a path");
        while !t.solids.contains_key(&solid) {
            let next = t.operands.get(&solid).into_iter().flatten().find_map(|o| {
                let step = crate::solid::step_between(&public_path(&solid), &public_path(o));
                crate::solid::route_past(&step, steps).map(|r| (o.clone(), r))
            });
            let Some((next, r)) = next else { return false };
            (solid, steps) = (next, r);
        }
        t.solids.get(&solid).is_some_and(|(d, ..)| match d.sweep {
            Some(Sweep::Depth { .. } | Sweep::Prism { .. } | Sweep::Family(_)) => true,
            Some(Sweep::Revolve { .. }) => steps.is_empty() && matches!(end.as_str(), "start" | "end"),
            _ => false,
        })
    }

    fn table(&self, alias: &BTreeMap<String, String>) -> Table {
        let mut t = Table {
            solids: BTreeMap::new(),
            faces: BTreeMap::new(),
            lines: BTreeMap::new(),
            rounds: BTreeSet::new(),
            arcs: BTreeSet::new(),
            curves: BTreeMap::new(),
            operands: BTreeMap::new(),
            drawn: BTreeMap::new(),
        };
        let abs = |r: &Ref, sc: &Scope| {
            self.look(alias).raw(r, sc)
                .filter(|(_, rest)| rest.is_empty())
                .map(|(a, _)| a)
        };
        for (st, _, sc) in self.out.iter() {
            match &st.kind {
                StmtKind::Decl(d) => {
                    let key = d.name.key().text.clone();
                    if !matches!(d.kind, EntKind::Solid | EntKind::Point | EntKind::Frame) {
                        let ctrl = d.children.first().map_or(0, Vec::len);
                        t.drawn.insert(key.clone(), (d.kind, ctrl));
                    }
                    match d.kind {
                        EntKind::Solid => {
                            if matches!(d.sweep, Some(Sweep::Body)) {
                                let stock = d.children.iter().flatten().filter_map(|k| match k {
                                    Kid::Ref(r) => abs(r, sc),
                                    _ => None,
                                });
                                t.operands.entry(key.clone()).or_default().extend(stock);
                            } else {
                                t.solids.insert(key, (d.clone(), sc.clone(), st.id, st.span));
                            }
                        }
                        EntKind::Face => {
                            t.faces.insert(key, written(d, sc));
                        }
                        EntKind::Line => {
                            let ends = refs(d, 0).into_iter().chain(refs(d, 1));
                            t.lines.insert(key, ends.filter_map(|r| abs(&r, sc)).collect());
                        }
                        EntKind::Circle | EntKind::Arc | EntKind::Spline => {
                            if d.kind != EntKind::Spline {
                                t.rounds.insert(key.clone());
                            }
                            if d.kind == EntKind::Arc {
                                t.arcs.insert(key.clone());
                            }
                            t.curves.insert(key, (d.membership.clone(), sc.clone()));
                        }
                        _ => {}
                    }
                }
                StmtKind::Chain(c) if c.closed => {
                    let key = c.name.key().text.clone();
                    t.faces.insert(key, Loop {
                        edges: c.links.clone(),
                        holes: Vec::new(),
                        scope: sc.clone(),
                        close: false,
                        whole: true,
                    });
                }
                StmtKind::SolidRel(r) => {
                    if let (Some(what), Some(body)) = (abs(&r.what, sc), abs(&r.body, sc)) {
                        t.operands.entry(body).or_default().push(what);
                    }
                }
                _ => {}
            }
        }
        t
    }

    /// The set `{solid}.{path}` is: the solid the path reaches through bodies' operands, and the
    /// carrier of its face — or why there is none.
    /// Read by a use standing in `from`: from outside a mirrored instance its face is the image of
    /// the one its body made (#578).  `touches`: the use is a tangency at a point, which what a
    /// spline sweeps is told to (`tangent_line`), and makes nothing here.
    #[allow(clippy::too_many_arguments)]
    fn carrier(&mut self, t: &Table, alias: &BTreeMap<String, String>, abs: &str, rest: &[String],
               at: Span, from: &Scope, (touches, touched): (bool, Touched))
        -> Result<Carrier, String> {
        let used = from;
        let said = format!("{}.{}", public_path(abs), rest.join("."));
        // through bodies, operand by operand, by the step each is (§6.9 [0.18], #760: its path
        // as the body's scope writes it, `solid::step_between`, the rule a face is named by)
        let mut solid = abs.to_string();
        let (_, mut steps) = rest.split_last().expect("a path");
        while let Some(seg) = steps.first() {
            // past a solid that is no body the rest is one name, a hole's side's (`pad.bore.ab`)
            // or a family's, by the path its station's are (`body.sec.bc`)
            if t.solids.contains_key(&solid) {
                break;
            }
            let past = |o: &String| {
                let step = crate::solid::step_between(&written_path(&solid), &written_path(o));
                crate::solid::route_past(&step, steps).map(|r| (o.clone(), r))
            };
            let Some((next, r)) = t.operands.get(&solid).and_then(|ops| ops.iter().find_map(past))
            else {
                return Err(format!("`{said}` names no face: `{seg}` is not a solid `{}` is made \
                                    of", public_path(&solid)));
            };
            solid = next;
            steps = r;
        }
        let face = &rest[rest.len() - 1 - steps.len()..].join(".");
        let Some((decl, sc, stmt, span)) = t.solids.get(&solid) else {
            return Err(format!("`{said}` names no face: `{}` is a body, and its faces are its \
                                operands' — `{}.<operand>.{face}`", public_path(&solid),
                               public_path(&solid)));
        };
        if let Some(Sweep::Family(f)) = &decl.sweep {
            return self.family_face(t, alias, f, face, sc, *stmt, &said, at, used, touched);
        }
        // a revolution's side is its edge turned about the axis it turns about (#373)
        if let Some(Sweep::Revolve { axis, .. }) = &decl.sweep {
            let (face_abs, sides) = self.swept_face(t, alias, &solid, decl, sc, &said)?;
            // by the absolute name it is read under beside the edge's (`reading`)
            let mut about = self.absolute(axis, sc, alias).unwrap_or_else(|| axis.clone());
            about.span = at;
            let Some(e) = sides.iter().find(|e| e.is(face)) else {
                if matches!(face.as_str(), "start" | "end") {
                    let Some(Sweep::Revolve { from, to, .. }) = &decl.sweep else { unreachable!() };
                    let turn = turned(from.as_ref(), to.as_ref());
                    return self.turn_end(t, &solid, (&face_abs, &sides), sc, (*stmt, *span), about,
                                         turn, face, &said, at, used);
                }
                return Err(format!("`{said}` names no face: `{}` has a side for each edge it turns, \
                                    and `start` and `end` where it stops short of a whole turn{}",
                                   public_path(&solid), here(&sides)));
            };
            let whole = |r: &Ref, sc: &Scope| self.look(alias).raw(r, sc)
                .filter(|(_, rest)| rest.is_empty()).map(|(a, _)| a);
            if whole(axis, sc).as_ref() == Some(&e.abs) {
                return Err(format!("`{said}` names no face: `{face}` is what `{}` turns about, and \
                                    sweeps nothing", public_path(&solid)));
            }
            self.axis_reflects(&about, &e.abs, used, &said)?;
            about.span = at;
            if t.curves.contains_key(&e.abs) && !t.rounds.contains(&e.abs) {
                let what = Sweeping { stmt: (*stmt, *span), curve: e.abs.clone(),
                                      how: Swept::About(about), scope: sc.clone(), said };
                return self.along_curve(t, what, at, used, touches);
            }
            if !(self.straight(t, e, &said, (*stmt, *span), sc)? || t.rounds.contains(&e.abs)) {
                return Err(format!("`{said}`: only what a line, a circle, an arc or a spline \
                                    sweeps is a set yet"));
            }
            let about = OpArg::Named(Name { text: "about".into(), span: at }, Arg::Ref(about));
            let edge = Ref::dotted(&e.abs, at);
            let on = relation("coincident", vec![local("p", at), edge], vec![about], at);
            return Ok(Carrier::Set(site(vec![on], *stmt, at, &reading(sc, &e.abs))));
        }
        let (from, to, drafted) = match &decl.sweep {
            Some(Sweep::Depth { depth, draft }) =>
                (format!("-({})", arg_text(depth)), "0".to_string(), draft.as_ref()),
            Some(Sweep::Prism { from, to, draft }) => (arg_text(from), arg_text(to), draft.as_ref()),
            Some(Sweep::Through) => {
                return Err(format!("`{said}`: a prism through everything's ends are known only \
                                    once the drawing is solved, so they are no set to draw on"));
            }
            Some(Sweep::Region { .. }) => {
                return Err(format!("`{said}`: `{}` is a set that reads as no prism and no \
                                    revolution before the drawing is solved, so its faces are not \
                                    known yet to draw on: say how far it goes along its section's \
                                    own normal (`along: n`), each end once, or turn it about a \
                                    line",
                                   public_path(&solid)));
            }
            _ => {
                return Err(format!("`{said}`: only a prism's, a revolution's and a face family's \
                                    faces are sets yet — what a motion sweeps is not"));
            }
        };
        let (face_abs, sides) = self.swept_face(t, alias, &solid, decl, sc, &said)?;
        // the plane the face is drawn in, under a name only the elaborator binds — and its image's
        let plane_key = keys::face_plane(&face_abs);
        let edges = placed(&sides).map(|e| e.abs.clone()).collect();
        self.plane_of_face(&plane_key, edges, at, public_path(&face_abs), used);
        let plane = local(plane_key.clone(), at);
        let p = local("p", at);
        let mut stands = &face_abs; // whose privacy the set reads by: the face's, or its edge's
        let body = match face.as_str() {
            "near" | "far" => {
                // which end is nearer the viewer is the ordinates', where both are numbers here
                let end = |t: &str| crate::expr::literal(&crate::expr::unhomed(t));
                let (lo, hi) = match (end(&from), end(&to)) {
                    (Some(a), Some(b)) if a > b => (to, from),
                    _ => (from, to),
                };
                let d = if face == "near" { hi } else { lo };
                // a plane's image is right-handed as it is, so its normal is the image's reversed
                let d = match self.image_of(&solid, used).is_empty() {
                    true => d,
                    false => format!("-({d})"),
                };
                if crate::program::written_zero(&d, self.units) {
                    vec![relation("coincident", vec![p, plane], Vec::new(), at)]
                } else {
                    let along = OpArg::Named(Name { text: "along".into(), span: at },
                                             Arg::Word("n".into()));
                    vec![relation("distance", vec![p, plane], vec![OpArg::Dim(d, at), along], at)]
                }
            }
            edge => {
                let Some(e) = sides.iter().find(|e| e.is(edge)) else {
                    return Err(format!("`{said}` names no face: `{}` has `near`, `far` and a side \
                                        for each edge it names{}", public_path(&solid),
                                       here(&sides)));
                };
                let lean = drafted.map(|draft| self.lean(&from, &to, draft, &said)).transpose()?;
                let straight = self.straight(t, e, &said, (*stmt, *span), sc)?;
                if lean.is_some() && !straight && !t.rounds.contains(&e.abs) {
                    return Err(format!("`{said}` is a side over a spline drafted, which is not yet \
                                        a set: draw on a flat side, a round one or a cap"));
                }
                if t.rounds.contains(&e.abs) {
                    let normal = self.normal_of(&plane, &plane_key, at);
                    // a drafted one's below the face's plane as far down as it is above
                    let draft = drafted.map(|d| {
                        let below = lean.as_ref().is_some_and(|l| l.starts_with("90deg -"));
                        (arg_text(d), if below { -1.0 } else { 1.0 })
                    });
                    let on = self.round_side(t, (*stmt, *span), &face_abs, e, &plane, normal, sc,
                                             &said, at, used, draft)?;
                    return Ok(Carrier::Set(on));
                }
                if t.curves.contains_key(&e.abs) {
                    let normal = self.normal_of(&plane, &plane_key, at);
                    let what = Sweeping { stmt: (*stmt, *span), curve: e.abs.clone(),
                                          how: Swept::Square(normal), scope: sc.clone(), said };
                    return self.along_curve(t, what, at, used, touches);
                }
                if !straight {
                    return Err(format!("`{said}`: only what a line, a circle, an arc or a spline \
                                        sweeps is a set yet"));
                }
                stands = &e.abs;
                let e_ref = Ref::dotted(&e.abs, at);
                // square to the edge and along the face's plane: the side's own normal, and its
                // image's beside it, which is read by the same name (`resolve`)
                let m_key = keys::side_axis(&face_abs, edge);
                let image = self.image_of(&m_key, used);
                let name = format!("{m_key}{image}");
                self.names.insert(m_key.clone());
                if self.faces.axes.iter().all(|a| a.key != name) {
                    let mut axis = Decl::point(DeclName::Key(Name { text: name.clone(), span: at }),
                                               [0.0; 2], None);
                    axis.kind = EntKind::Axis;
                    axis.seed = vec![0.0, 0.0, 1.0, 0.0, 0.0, 0.0];
                    axis.seed_text = vec![None; 6];
                    let m = local(&m_key, at);
                    let scope = match image.is_empty() {
                        true => beside(sc, &e.abs),
                        false => reading(sc, &e.abs),
                    };
                    let path = Vec::new();
                    let stmt = |kind| Stmt { id: *stmt, kind, span: *span, chained: Chained::No };
                    self.out.push((stmt(StmtKind::Decl(axis)), path.clone(), scope.clone()));
                    // along the face's plane, or leaning off it by the draft
                    let (along, toward) = match lean {
                        None => (relation("parallel", vec![m.clone(), plane.clone()], Vec::new(), at),
                                 Toward::Side(format!("{}{image}", e.abs))),
                        Some(off) => {
                            let normal = self.normal_of(&plane, &format!("{plane_key}{image}"), at);
                            // a plane's image has its normal the other way (`image_of`)
                            let off = match image.is_empty() {
                                true => off,
                                false => format!("180deg - ({off})"),
                            };
                            let from = value_of(&off, &Vals::default(), self.units).ok();
                            (relation("angle", vec![normal, m.clone()], vec![OpArg::Dim(off, at)], at),
                             Toward::Lean { edge: format!("{}{image}", e.abs), off: from })
                        }
                    };
                    let square = relation("perpendicular", vec![m, e_ref.clone()], Vec::new(), at);
                    for r in [square, along] {
                        self.out.push((stmt(StmtKind::Relation(r)), path.clone(), scope.clone()));
                    }
                    self.faces.axes.push(FaceAxis {
                        key: name,
                        toward,
                        plane: format!("{plane_key}{image}"),
                    });
                }
                let start = field(&e_ref, "p1", at);
                let level = vec![OpArg::Ent(local(&m_key, at))];
                vec![relation("level", vec![p, start], level, at)]
            }
        };
        Ok(Carrier::Set(site(body, *stmt, at, &reading(sc, stands))))
    }

    /// `#image` where what is named `abs` is read from outside the mirrored instance whose body
    /// made it, whose image it is there (`keys::image`, `resolve`'s rule); nothing anywhere else.
    fn image_of(&self, abs: &str, from: &Scope) -> String {
        let under = |p: &String| abs.starts_with(p.as_str())
            && !from.prefixes.iter().any(|q| q.starts_with(p.as_str()));
        match self.standard.mirrored.iter().any(under) {
            true => keys::image(""),
            false => String::new(),
        }
    }

    /// Refused where the image of what `edge` sweeps about `about` is asked for (`image_of`) and the
    /// axis is none of the mirrored instance's: only a datum of the frame it stands in, which its
    /// mirror carries onto itself, is known to be the image's too.
    fn axis_reflects(&self, about: &Ref, edge: &str, used: &Scope, said: &str) -> Result<(), String> {
        let axis = ref_text(about);
        let datum = axis.starts_with("std.") || keys::frame_datum(&axis).is_some();
        if self.image_of(edge, used).is_empty() || datum || !self.image_of(&axis, used).is_empty() {
            return Ok(());
        }
        Err(format!("`{said}` is a side of a mirrored part turned about `{}`, which is not its own, \
                     and is not yet a set from outside it: draw on it inside the component",
                    public_path(&axis)))
    }

    /// The plane a face is drawn in bound under `key`, or its image under its image's, as the use
    /// standing in `from` reads it: once each.
    fn plane_of_face(&mut self, key: &str, edges: Vec<String>, span: Span, face: String,
                     from: &Scope) {
        let image = self.image_of(key, from);
        self.names.insert(key.to_string());
        let key = format!("{key}{image}");
        if self.faces.planes.iter().all(|f| f.key != key) {
            let edges = edges.into_iter().map(|e| format!("{e}{image}")).collect();
            self.faces.planes.push(FacePlane { key, edges, span, face, normal: false });
        }
    }

    /// Refused where the side `curve` sweeps is a mirrored part's read from outside it (`image_of`).
    fn curved_here(&self, curve: &str, used: &Scope, said: &str) -> Result<(), String> {
        match self.image_of(curve, used).is_empty() {
            true => Ok(()),
            false => Err(format!("`{said}` is a curved side of a mirrored part, which is not yet a \
                                  set from outside it: draw on it inside the component")),
        }
    }

    /// **What a spline of a face sweeps** (#373, #737): square to the face's plane, a prism's
    /// side, or about an axis.  A point is on it where a point
    /// `c` of the curve, the use's own, is carried to it, and what carries `c` is a line from it
    /// along the direction swept, `l`: the point is on `l` — or, turned, on the cylinder `l` sweeps
    /// and level with `c`.  `c` is drawn in the curve's plane and `l`'s far end stands in space,
    /// so no row is said twice.
    fn along_curve(&mut self, t: &Table, what: Sweeping, at: Span, used: &Scope, touches: bool)
        -> Result<Carrier, String> {
        self.curved_here(&what.curve, used, &what.said)?;
        if touches {
            return Ok(Carrier::Swept(what));
        }
        let Sweeping { stmt: (stmt, span), curve, how, scope: sc, said } = &what;
        let (stmt, span, curve) = (*stmt, *span, curve.as_str());
        let within = beside(sc, curve);
        let (membership, drawn) = &t.curves[curve];
        let one = format!("{curve}{}", keys::use_of(self.sets.made.len()));
        let key = |k: &str| format!("{one}#{k}");
        let about = match &how {
            Swept::About(axis) => Some(ref_text(axis)),
            Swept::Square(_) => None,
        };
        self.faces.places.push(CurvePlace { at: key("c"), far: key("d"), curve: curve.to_string(),
                                            about, like: None, touch: None });
        let name = |k: &str| {
            self.names.insert(key(k));
            DeclName::Key(Name { text: key(k), span: at })
        };
        let [c, far, l] = ["c", "d", "l"].map(name);
        let mut c = Decl::point(c, [0.0; 2], None);
        c.membership = membership.clone();
        let mut far = Decl::point(far, [0.0; 2], None);
        (far.seed, far.seed_text) = (vec![0.0, 0.0, REACH], vec![None; 3]);
        let mut line = Decl::point(l, [0.0; 2], None);
        line.kind = EntKind::Line;
        (line.seed, line.seed_text) = (Vec::new(), Vec::new());
        let [cr, fr, lr] = ["c", "d", "l"].map(|k| local(&key(k), at));
        line.children = vec![vec![Kid::Ref(cr.clone())], vec![Kid::Ref(fr.clone())]];
        let along = match &how {
            Swept::About(axis) | Swept::Square(axis) => axis.clone(),
        };
        let reach = vec![OpArg::Dim(format!("{REACH}"), at)];
        let rel = |word: &str, ops, args| StmtKind::Relation(relation(word, ops, args, at));
        for (kind, scope) in [
            (StmtKind::Decl(c), drawn),
            (StmtKind::Decl(far), &within),
            (StmtKind::Decl(line), &within),
            (rel("coincident", vec![cr.clone(), Ref::dotted(curve, at)], Vec::new()), &within),
            (rel("parallel", vec![lr.clone(), along], Vec::new()), &within),
            (rel("distance", vec![cr.clone(), fr], reach), &within),
        ] {
            self.out.push((Stmt { id: stmt, kind, span, chained: Chained::No }, Vec::new(),
                           scope.clone()));
        }
        let p = local("p", at);
        let on = match how {
            Swept::Square(_) => vec![relation("coincident", vec![p, lr], Vec::new(), at)],
            Swept::About(axis) => vec![
                // along the axis, by the line's own name: the axis's may be a direction word (`up`)
                relation("level", vec![p.clone(), cr], vec![OpArg::Ent(lr.clone())], at),
                relation("coincident", vec![p, lr],
                         vec![OpArg::Named(Name { text: "about".into(), span: at },
                                           Arg::Ref(axis.clone()))], at),
            ],
        };
        let on = site(on, stmt, at, &reading(sc, curve));
        Ok(Carrier::Station(on.beside(&format!("boundary({said}.side)"))))
    }

    /// **What a plane touching what a spline sweeps touches** (#162): at a point `p` of it, what
    /// the
    /// curve's tangent line `tl` sweeps from the place `c` the curve is read at for `p`.  Two
    /// surfaces swept alike by curves that touch at `c` touch all along what `c` sweeps, and `p` is
    /// on it: about an axis a cone, and square to the curve's plane a plane.  So it is a set of
    /// the ordinary kind, `{ q | q coincident(about: ax) tl }`, or `{ q | q level(M) c }` with `M`
    /// square to `tl` and to the direction swept, and touching it is that set's derivative.
    ///
    /// The place is the one `p in boundary(S)` finds: off the face no one plane touches it, so a
    /// tangency at a point nothing puts there is refused.
    fn tangent_line(&mut self, t: &Table, alias: &BTreeMap<String, String>, i: usize,
                    what: &Sweeping, at_span: Span, used: &Scope) -> Result<sets::Site, String> {
        let Sweeping { stmt: (stmt, span), curve, how, scope: sc, said } = what;
        let point = {
            let StmtKind::Relation(r) = &self.out[i].0.kind else { unreachable!("a relation") };
            at(r.form.written().expect("a tangency is written")).expect("stated at a point").clone()
        };
        let stood = self.look(alias).raw(&point, used).map(dotted);
        let about = match how {
            Swept::About(axis) => Some(ref_text(axis)),
            Swept::Square(_) => None,
        };
        let place = self.faces.places.iter_mut().find(|p| {
            p.curve == *curve && p.about == about && p.like.is_some() && p.like == stood
        }).ok_or_else(|| {
            let p = ref_text(&point);
            format!("`{p}` is not said to be on `{said}`, and a plane touches a curved face at a \
                     point of it: say `{p} in boundary({said}.side)`")
        })?;
        let c_key = place.at.clone();
        let one = c_key.strip_suffix("#c").expect("a place's key").to_string();
        let key = |k: &str| format!("{one}#{k}");
        let square = matches!(how, Swept::Square(_));
        let made = place.touch.is_some();
        place.touch = Some(CurveTouch { far: key("e"), square: square.then(|| key("m")) });
        let [c, e, tl, m] = ["c", "e", "t", "m"].map(|k| local(&key(k), at_span));
        let p = local("p", at_span);
        let on = match how {
            Swept::About(axis) => {
                let about = Name { text: "about".into(), span: at_span };
                let about = vec![OpArg::Named(about, Arg::Ref(axis.clone()))];
                relation("coincident", vec![p, tl.clone()], about, at_span)
            }
            Swept::Square(_) => relation("level", vec![p, c.clone()], vec![OpArg::Ent(m.clone())],
                                         at_span),
        };
        let on = site(vec![on], *stmt, at_span, &reading(sc, curve));
        if made {
            return Ok(on); // another plane touching it there
        }
        let within = beside(sc, curve);
        let (membership, drawn) = &t.curves[curve];
        let hidden = |k: &str, kind, seed: Vec<f64>| {
            let name = DeclName::Key(Name { text: key(k), span: at_span });
            let mut d = Decl::point(name, [0.0; 2], None);
            (d.kind, d.seed_text, d.seed) = (kind, vec![None; seed.len()], seed);
            d
        };
        let mut far = hidden("e", EntKind::Point, vec![0.0; 2]);
        far.membership = membership.clone();
        let mut line = hidden("t", EntKind::Line, Vec::new());
        line.children = vec![vec![Kid::Ref(c.clone())], vec![Kid::Ref(e.clone())]];
        let named_at = OpArg::Named(Name { text: "at".into(), span: at_span }, Arg::Ref(c.clone()));
        let reach = vec![OpArg::Dim(format!("{REACH}"), at_span)];
        let rel = |word: &str, ops, args| {
            StmtKind::Relation(relation(word, ops, args, at_span))
        };
        let mut parts = vec![
            (StmtKind::Decl(far), drawn),
            (StmtKind::Decl(line), &within),
            (rel("tangent", vec![Ref::dotted(curve, at_span), tl.clone()], vec![named_at]), &within),
            (rel("distance", vec![c, e], reach), &within),
        ];
        if let Swept::Square(normal) = how {
            let axis = hidden("m", EntKind::Axis, vec![0.0, 0.0, 1.0, 0.0, 0.0, 0.0]);
            parts.extend([
                (StmtKind::Decl(axis), &within),
                (rel("perpendicular", vec![m.clone(), tl], Vec::new()), &within),
                (rel("perpendicular", vec![m, normal.clone()], Vec::new()), &within),
            ]);
        }
        for k in ["e", "t", "m"].into_iter().filter(|k| square || *k != "m") {
            self.names.insert(key(k));
        }
        for (kind, scope) in parts {
            self.out.push((Stmt { id: *stmt, kind, span: *span, chained: Chained::No }, Vec::new(),
                           scope.clone()));
        }
        Ok(on)
    }

    /// **What a circle or an arc sweeps square to its face** (#162): the cylinder a line `l` of it
    /// sweeps about the line's own direction through the centre, `{ p | p coincident(about: m) l }`.
    /// `l` stands on the arc's start, or on a circle's point level with its centre, which no unknown
    /// of a use moves: so every use shares the one set, a plane touches it and it is claimed of.
    /// **Drafted**, `draft` its text and which way the side goes, `l` leans off the direction by
    /// the
    /// draft, into the material, square to an axis `t` square to the radius it stands at the end
    /// of,
    /// and what it sweeps is a cone (#162, [0.356]).
    #[allow(clippy::too_many_arguments)]
    fn round_side(&mut self, t: &Table, (stmt, span): (crate::syntax::StmtId, Span), face: &str,
                  edge: &Side, plane: &Ref, normal: Ref, sc: &Scope, said: &str, at: Span,
                  used: &Scope, draft: Option<(String, f64)>) -> Result<sets::Site, String> {
        self.curved_here(&edge.abs, used, said)?;
        let within = beside(sc, &edge.abs);
        let key = |k: &str| keys::round_part(face, &edge.name, k);
        let [m, c, d, l] = ["m", "c", "d", "l"].map(|k| local(&key(k), at));
        let about = OpArg::Named(Name { text: "about".into(), span: at }, Arg::Ref(m.clone()));
        let on = relation("coincident", vec![local("p", at), l.clone()], vec![about], at);
        if self.names.insert(key("m")) {
            let (membership, drawn) = &t.curves[&edge.abs];
            let curve = Ref::dotted(&edge.abs, at);
            let centre = field(&curve, "center", at);
            let hidden = |k: &str, kind, seed: Vec<f64>| {
                let name = DeclName::Key(Name { text: key(k), span: at });
                let mut d = Decl::point(name, [0.0; 2], None);
                d.kind = kind;
                d.seed_text = vec![None; seed.len()];
                d.seed = seed;
                d
            };
            let rel = |word: &str, ops, args| StmtKind::Relation(relation(word, ops, args, at));
            let mut made = vec![
                (StmtKind::Decl(hidden("m", EntKind::Axis, vec![0.0, 0.0, 1.0, 0.0, 0.0, 0.0])),
                 &within),
                (rel("coincident", vec![centre.clone(), m.clone()], Vec::new()), &within),
                (rel("parallel", vec![m, normal.clone()], Vec::new()), &within),
            ];
            let arc = t.arcs.contains(&edge.abs);
            let foot = if arc { field(&curve, "start", at) } else { c.clone() };
            if !arc {
                self.names.insert(key("c"));
                let mut c_decl = hidden("c", EntKind::Point, vec![0.0; 2]);
                c_decl.membership = membership.clone();
                let across = OpArg::Ent(field(plane, "v", at));
                made.extend([
                    (StmtKind::Decl(c_decl), drawn),
                    (rel("coincident", vec![c.clone(), curve], Vec::new()), &within),
                    (rel("level", vec![c, centre.clone()], vec![across]), &within),
                ]);
            }
            for k in ["d", "l"] { self.names.insert(key(k)); }
            let mut line = hidden("l", EntKind::Line, Vec::new());
            line.children = vec![vec![Kid::Ref(foot.clone())], vec![Kid::Ref(d.clone())]];
            let reach = vec![OpArg::Dim(format!("{REACH}"), at)];
            made.extend([
                (StmtKind::Decl(hidden("d", EntKind::Point, vec![0.0, 0.0, REACH])), &within),
                (StmtKind::Decl(line), &within),
            ]);
            match &draft {
                None => made.push((rel("parallel", vec![l, normal], Vec::new()), &within)),
                Some((lean, _)) => {
                    let [r, t] = ["r", "t"].map(|k| local(&key(k), at));
                    for k in ["r", "t"] { self.names.insert(key(k)); }
                    let mut radius = hidden("r", EntKind::Line, Vec::new());
                    radius.children = vec![vec![Kid::Ref(centre)], vec![Kid::Ref(foot.clone())]];
                    let axis = hidden("t", EntKind::Axis, vec![0.0, 0.0, 1.0, 0.0, 0.0, 0.0]);
                    let lean = vec![OpArg::Dim(lean.clone(), at)];
                    made.extend([
                        (StmtKind::Decl(radius), &within),
                        (StmtKind::Decl(axis), &within),
                        (rel("perpendicular", vec![t.clone(), r], Vec::new()), &within),
                        (rel("perpendicular", vec![t.clone(), normal.clone()], Vec::new()), &within),
                        (rel("perpendicular", vec![t, l.clone()], Vec::new()), &within),
                        (rel("angle", vec![normal, l], lean), &within),
                    ]);
                }
            }
            made.push((rel("distance", vec![foot, d], reach), &within));
            for (kind, scope) in made {
                self.out.push((Stmt { id: stmt, kind, span, chained: Chained::No }, Vec::new(),
                               scope.clone()));
            }
            let lean = draft.map(|(text, way)| RoundLean {
                square: key("t"),
                plane: ref_text(plane),
                draft: value_of(&text, &Vals::default(), self.units).ok().map(|v| way * v),
            });
            self.faces.rounds.push(RoundSide { axis: key("m"), at: (!arc).then(|| key("c")),
                                               far: key("d"), curve: edge.abs.clone(), lean });
        }
        Ok(site(vec![on], stmt, at, &reading(sc, &edge.abs)))
    }

    /// The angle from the face's normal to a drafted side's, into the material: a right angle and the
    /// draft over ordinates above the face's plane, where the section shrinks as it rises, and a
    /// right angle less it below.  Across the plane a side is two, under one name.
    fn lean(&self, from: &str, to: &str, draft: &Arg, said: &str) -> Result<String, String> {
        let [a, b] = [from, to].map(|t| value_of(t, &Vals::default(), self.units));
        let (Ok(a), Ok(b)) = (a, b) else {
            return Err(format!("`{said}` is a drafted side, which leans one way above the face's \
                                plane and the other below it, and which it is is not known here"));
        };
        if a.min(b) < 0.0 && a.max(b) > 0.0 {
            return Err(format!("`{said}` is a drafted side either side of the face's plane, two \
                                planes under one name: draw on a side of a prism that stops there"));
        }
        let sign = if a.max(b) > 0.0 { '+' } else { '-' };
        Ok(format!("90deg {sign} ({})", arg_text(draft)))
    }

    /// The normal of the plane `face` is read in, asked of the elaborator with it.
    fn normal_of(&mut self, plane: &Ref, key: &str, at: Span) -> Ref {
        for f in self.faces.planes.iter_mut().filter(|f| f.key == key) {
            f.normal = true;
        }
        field(plane, crate::program::NORMAL, at)
    }

    /// **An end of a partial turn** (#373), the face as drawn or as it stands turned: `start` is the
    /// plane the face is drawn in, where every turn begins, and `end` the plane through the axis
    /// whose normal is that plane's turned about it by what the turn comes to, `m` — a hidden axis
    /// square to the axis and at that angle from the normal — so a point of it is level with one of
    /// the axis along `m`: the end of a drawn line, or an axis's foot of a point of the profile.
    #[allow(clippy::too_many_arguments)]
    fn turn_end(&mut self, t: &Table, solid: &str, (face_abs, sides): (&str, &[Side]), sc: &Scope,
                (stmt, span): (crate::syntax::StmtId, Span), about: Ref, turn: String,
                end: &str, said: &str, at: Span, used: &Scope)
        -> Result<Carrier, String> {
        // (an end no number is told here, a parameter's text settled already, is a turn's still)
        let angle = value_of(&turn, &Vals::default(), self.units).ok();
        if angle.is_some_and(|v| v.abs() >= 360.0 - 1e-9) {
            return Err(format!("`{said}` names no face: `{}` turns the whole way round, and stops \
                                nowhere", public_path(solid)));
        }
        let plane_key = keys::face_plane(face_abs);
        let edges = placed(sides).map(|e| e.abs.clone()).collect();
        self.plane_of_face(&plane_key, edges, at, public_path(face_abs), used);
        let plane = local(plane_key.clone(), at);
        let p = local("p", at);
        if end == "start" {
            let on = relation("coincident", vec![p, plane], Vec::new(), at);
            return Ok(Carrier::Set(site(vec![on], stmt, at, &reading(sc, face_abs))));
        }
        let image = self.image_of(solid, used);
        if !image.is_empty() && self.image_of(&ref_text(&about), used).is_empty() {
            return Err(format!("`{said}` is an end of a mirrored part turned about `{}`, which is not \
                                its own, and is not yet a set from outside it: draw on it inside the \
                                component", public_path(&ref_text(&about))));
        }
        // a point of the axis the end is through: a drawn line's own end, or the foot on an axis of a
        // point of the profile
        let turns = ref_text(&about);
        let (m_key, c_key) = (keys::side_axis(solid, end), keys::turn_centre(solid));
        let (centre, of) = match t.lines.contains_key(&turns) {
            true => (format!("{turns}.p1"), None),
            false => {
                let of = sides.iter().find_map(|e| {
                    let field = if t.lines.contains_key(&e.abs) { "p1" }
                        else if t.rounds.contains(&e.abs) { "center" } else { return None };
                    Some(format!("{}.{field}", e.abs))
                });
                let of = of.ok_or_else(|| format!("`{said}`: the end of a turn is read off a \
                    line, a circle or an arc of what it turns, and this has none"))?;
                (c_key.clone(), Some(of))
            }
        };
        let edge = of.as_ref().unwrap_or(&centre);
        let within = reading(sc, edge);
        // each made once, and its image beside it where a use reads that (`side_axis`), whose turn
        // is the other way: about the axis's image, from a normal that is the image's reversed
        let name = format!("{m_key}{image}");
        self.names.insert(m_key.clone());
        if self.faces.axes.iter().all(|a| a.key != name) {
            let scope = if image.is_empty() { beside(sc, edge) } else { within.clone() };
            let turned_by = |s: String| if image.is_empty() { s } else { format!("-({s})") };
            let hidden = |key: &str, kind, seed: Vec<f64>| {
                let key = DeclName::Key(Name { text: format!("{key}{image}"), span: at });
                let mut d = Decl::point(key, [0.0; 2], None);
                d.kind = kind;
                d.seed_text = vec![None; seed.len()];
                d.seed = seed;
                d
            };
            let m = local(&m_key, at);
            let turned = vec![OpArg::Dim(turned_by(turn), at),
                OpArg::Named(Name { text: "about".into(), span: at }, Arg::Ref(about.clone()))];
            let normal = self.normal_of(&plane, &format!("{plane_key}{image}"), at);
            let mut kinds = vec![
                StmtKind::Decl(hidden(&m_key, EntKind::Axis, vec![0.0, 0.0, 1.0, 0.0, 0.0, 0.0])),
                StmtKind::Relation(relation("perpendicular", vec![m.clone(), about.clone()],
                                            Vec::new(), at)),
                StmtKind::Relation(relation("angle", vec![normal, m], turned, at)),
            ];
            if let Some(of) = &of {
                self.names.insert(c_key.clone());
                let c = local(&c_key, at);
                kinds.extend([
                    StmtKind::Decl(hidden(&c_key, EntKind::Point, vec![0.0; 3])),
                    StmtKind::Relation(relation("coincident", vec![c.clone(), about.clone()],
                                                Vec::new(), at)),
                    StmtKind::Relation(relation("level", vec![c, Ref::dotted(of, at)],
                                                vec![OpArg::Ent(about)], at)),
                ]);
            }
            for kind in kinds {
                self.out.push((Stmt { id: stmt, kind, span, chained: Chained::No }, Vec::new(),
                               scope.clone()));
            }
            let turn = angle.unwrap_or(0.0) * if image.is_empty() { 1.0 } else { -1.0 };
            self.faces.axes.push(FaceAxis {
                toward: Toward::End { about: format!("{turns}{image}"), turn },
                plane: format!("{plane_key}{image}"),
                key: name,
            });
        }
        let level = vec![OpArg::Ent(local(&m_key, at))];
        let on = relation("level", vec![p, Ref::dotted(&centre, at)], level, at);
        Ok(Carrier::Set(site(vec![on], stmt, at, &within)))
    }

    /// The set a face family's face `path` is (#243): what an edge of its station's face sweeps,
    /// over a station of the use's own, or a cap, over the station at that end.
    #[allow(clippy::too_many_arguments)]
    fn family_face(&mut self, t: &Table, alias: &BTreeMap<String, String>,
                   f: &crate::syntax::FamilySpec, path: &str, sc: &Scope,
                   stmt: crate::syntax::StmtId, said: &str, at: Span, used: &Scope,
                   touched: Touched) -> Result<Carrier, String> {
        let family = format!("{}{}", sc.prefix(), f.instance.name.text);
        let by = self.faces.by.clone();
        let (drawn, before) = self.leg_read(&family, path);
        let Some(call) = self.held.calls.get(&drawn).cloned() else {
            return Err(format!("`{said}`: the family has no station drawn to read it at"));
        };
        let leg = call.instance.name.text.clone();
        // the face the drawn station sweeps, and each thing it is made of past the station
        let face = format!("{drawn}.{}", ref_text(&f.face));
        let profile = t.faces.get(&face)
            .ok_or_else(|| format!("`{said}`: its profile is no face to draw on"))?;
        // by the path its face is at inside the station, then the edge's (`sec.ab`)
        let at_face = ref_text(&f.face);
        let at_face = at_face.rsplit_once('.').map_or(String::new(), |(p, _)| format!("{p}."));
        let sides: Vec<Side> = self.sides(t, alias, &face, profile).into_iter()
            .map(|e| Side { name: format!("{at_face}{}", e.name), ..e }).collect();
        // each as the same thing of another station; what the call was given is every station's
        let at_station = |abs: &str, station: &str| match abs.strip_prefix(&format!("{drawn}.")) {
            Some(e) => format!("{station}.{e}"),
            None => abs.to_string(),
        };
        let cap = match path {
            "start" => Some(call.ends.0),
            "end" => Some(call.ends.1),
            _ => None,
        };
        let refused = |m: String| not_beside(said, &m);
        if let Some(v) = cap {
            let name = format!("{leg}{}", keys::station(path));
            let station = format!("{}{name}", sc.prefix());
            let key = keys::face_plane(&format!("{station}.{}", ref_text(&f.face)));
            if !self.names.contains(&key) {
                self.station(&call, &name, StationAt::At(v)).map_err(refused)?;
            }
            let edges = placed(&sides).map(|e| at_station(&e.abs, &station)).collect();
            self.plane_of_face(&key, edges, at, said.to_string(), used);
            let on = relation("coincident", vec![local("p", at), Ref::dotted(&key, at)],
                              Vec::new(), at);
            return Ok(Carrier::Set(site(vec![on], stmt, at, &reading(sc, &key))));
        }
        let Some(Side { abs, .. }) = sides.iter().find(|e| e.is(path)) else {
            return Err(format!("`{said}` names no face: a face family has `start`, `end` and a \
                                side for each edge its station's face names{}",
                               match here(&sides) {
                none if none.is_empty() => " — here it names none".to_string(),
                some => some,
            }));
        };
        if !(t.lines.contains_key(abs) || t.rounds.contains(abs)) {
            return Err(format!("`{said}`: only what a line, a circle or an arc sweeps is a set yet"));
        }
        match touched {
            Touched::Plane { on: false } => return Err(format!("no point `{said}` holds is said to \
                be where the plane touches it: say `p in boundary({said}.side)` of the point `p` it \
                is `tangent(at: p)`")),
            Touched::Plane { .. } | Touched::Point => {
                // a link past the first has its frame from the ones before, so the station the
                // family draws there is none the drawing solves (`solids::carry_legs`): one of the
                // side's own is
                let name = keys::carried_from(&leg);
                let own = format!("{}{name}", sc.prefix());
                if call.link.as_ref().is_none_or(|(k, _)| *k == 0.0) {
                    return self.swept_side(t, abs, &drawn, &call, before, stmt, said, at, sc, used)
                        .map(Carrier::Surface);
                }
                let number = format!("{own}.{}", call.swept);
                if !self.held.names.contains_key(&number) {
                    self.station(&call, &name, StationAt::Run).map_err(refused)?;
                    self.faces.stations.push(StationBeside {
                        station: own.clone(), span: at, face: said.to_string(), home: true,
                        before: before.clone(),
                        start: Some(StationStart { number, ends: call.ends, home: drawn.clone(),
                                                   on: None }),
                    });
                }
                let t = self.table(&self.alias_table());
                return self.swept_side(&t, &at_station(abs, &own), &own, &call, before, stmt, said,
                                       at, sc, used)
                    .map(Carrier::Surface);
            }
            Touched::No => {}
        }
        let name = format!("{leg}{}", keys::use_of(self.instances.len()));
        let station = self.station(&call, &name, StationAt::Free).map_err(refused)?;
        let number = format!("{station}.{}", call.swept);
        let on = by.map(|p| (p, self.paths_given(&call)));
        self.faces.stations.push(StationBeside {
            station: station.clone(), span: at, face: said.to_string(), home: false, before,
            start: Some(StationStart { number, ends: call.ends, home: drawn.clone(), on }),
        });
        let edge = at_station(abs, &station);
        let within = reading(sc, &edge);
        let edge = Ref::dotted(&edge, at);
        let on = relation("coincident", vec![local("p", at), edge], Vec::new(), at);
        Ok(Carrier::Station(site(vec![on], stmt, at, &within)
            .beside(&format!("boundary({said}.side)"))))
    }

    /// The paths a family's call is given, by absolute name.
    fn paths_given(&self, call: &FamilyCall) -> Vec<String> {
        if let Some((_, links)) = &call.link {
            return links.clone();
        }
        let Ok(comp) = self.prog.resolve_component(&call.instance.component.text,
                                                   call.scope.module) else { return Vec::new() };
        let alias = self.alias_table();
        self.prog.components[comp].formals.iter()
            .filter(|fo| matches!(fo.ty, Ty::Path | Ty::Ent(EntKind::Line | EntKind::Arc
                                                            | EntKind::Spline | EntKind::Curve)))
            .filter_map(|fo| {
                let at = bindings::arg_index(&self.prog.components[comp], &call.instance, fo)?;
                match &call.instance.args[at].value {
                    crate::syntax::InstVal::Ref(r) => {
                        self.look(&alias).raw(r, &call.scope).map(dotted)
                    }
                    _ => None,
                }
            }).collect()
    }

    /// The station a face `path` of the face family drawn at `family` is read off, and those the
    /// family draws on the links before it: the one station of a family over one path; over a
    /// chain (#1576), the first link's for `start`, the last one's for `end`, and for a side the
    /// one the point put on it starts by, which the elaborator says once the points stand
    /// (`Named::links`), the first until then.
    fn leg_read(&mut self, family: &str, path: &str) -> (String, Vec<String>) {
        let Some(legs) = self.held.chained.get(family) else {
            return (family.to_string(), Vec::new());
        };
        let drawn = |(held, _): &(String, f64)| {
            held.rsplit_once('.').map_or(held.clone(), |(p, _)| p.to_string())
        };
        let mut stations: Vec<String> = legs.iter().map(drawn).collect();
        let k = match (path, self.faces.by.take()) {
            ("start", _) => 0,
            ("end", _) => legs.len() - 1,
            (_, None) => 0,
            (_, Some(point)) => {
                let key = format!("{family}@{point}");
                if let Some(&k) = self.faces.links.get(&key) {
                    k.min(legs.len() - 1)
                } else {
                    let links = |(held, _): &(String, f64)| self.held.legs[held].1.clone();
                    let legs = legs.iter().map(links).collect();
                    if !self.faces.links_wanted.iter().any(|w| w.key == key) {
                        self.faces.links_wanted.push(LinkWanted { key, point, legs });
                    }
                    0
                }
            }
        };
        let leg = stations.swap_remove(k);
        stations.truncate(k);
        (leg, stations)
    }

    /// The point statement `i` is stated at, `tangent(at: p)`, by its absolute name.
    fn touched_at(&self, alias: &BTreeMap<String, String>, i: usize) -> Option<String> {
        let StmtKind::Relation(r) = &self.out[i].0.kind else { return None };
        self.look(alias).raw(at(r.form.written()?)?, &self.out[i].2).map(dotted)
    }

    /// **A face family's side as a surface** (#1576): what its edge `edge` sweeps as the family's
    /// number and a place along the edge both run, `trace(q over (s, t))` with `q
    /// coincident(t == t) edge` on the station the family holds drawn (`followed::lower`).  A
    /// station of the use's own has no derivative from one station to the next, which a plane
    /// touching the side needs and the surface has.  Made once a side, and named by its edge: the
    /// name.
    #[allow(clippy::too_many_arguments)]
    fn swept_side(&mut self, t: &Table, edge: &str, drawn: &str, call: &FamilyCall,
                  before: Vec<String>, stmt: crate::syntax::StmtId, said: &str, at: Span,
                  sc: &Scope, used: &Scope)
        -> Result<String, String> {
        self.curved_here(edge, used, said)?;
        let key = |k: &str| keys::swept_part(edge, k);
        let surface = key("e");
        if !self.names.insert(surface.clone()) {
            return Ok(surface);
        }
        let place = keys::swept_place(edge);
        self.held.names.insert(place.clone(), (crate::units::Dim::SCALAR, 0.5));
        self.faces.stations.push(StationBeside { station: drawn.to_string(), span: at,
                                                 face: said.to_string(), home: true, before,
                                                 start: None });
        let within = beside(sc, edge);
        let hidden = |k: &str, kind, seed: Vec<f64>| {
            let name = DeclName::Key(Name { text: key(k), span: at });
            let mut d = Decl::point(name, [0.0; 2], None);
            (d.kind, d.seed_text, d.seed) = (kind, vec![None; seed.len()], seed);
            d
        };
        let rel = |word: &str, ops, args| StmtKind::Relation(relation(word, ops, args, at));
        let curve = Ref::dotted(edge, at);
        let q = local(&key("c"), at);
        self.names.insert(key("c"));
        let mut parts = vec![(StmtKind::Decl(hidden("c", EntKind::Point, vec![0.0; 3])), &within)];
        if t.rounds.contains(edge) && !t.arcs.contains(edge) {
            // a circle has no ends to be a fraction between: `q` is out along a radius turned from
            // one across the page, both in its plane, where an angle is signed
            let (membership, drawn) = &t.curves[edge];
            let centre = field(&curve, "center", at);
            for (foot, radius, side) in [("a", "m", 1.0), ("r", "l", -1.0)] {
                self.names.extend([key(foot), key(radius)]);
                let mut end = hidden(foot, EntKind::Point, vec![side, 0.0]);
                end.membership = membership.clone();
                let mut line = hidden(radius, EntKind::Line, Vec::new());
                let end_of = local(&key(foot), at);
                line.children = vec![vec![Kid::Ref(centre.clone())], vec![Kid::Ref(end_of.clone())]];
                parts.extend([
                    (StmtKind::Decl(end), drawn),
                    (StmtKind::Decl(line), &within),
                    (rel("coincident", vec![end_of, curve.clone()], Vec::new()), &within),
                ]);
            }
            let [m, l, r] = ["m", "l", "r"].map(|k| local(&key(k), at));
            let turned = vec![OpArg::Dim(format!("360deg * {place}"), at)];
            parts.extend([
                // `m` across the page: its ends at one height
                (rel("level", vec![centre.clone(), local(&key("a"), at)],
                     vec![OpArg::Ent(Ref::dotted("v", at))]), &within),
                (rel("angle", vec![m, l], turned), &within),
                (rel("coincident", vec![q.clone(), r], Vec::new()), &within),
            ]);
        } else {
            let slot = OpArg::Slot { key: Name { text: "t".into(), span: at },
                                     arg: Arg::Tie { name: place.clone(), seed: None, m: 1.0, c: 0.0,
                                                     span: at } };
            parts.push((rel("coincident", vec![q.clone(), curve], vec![slot]), &within));
        }
        let ends = |(a, b): (f64, f64)| (crate::syntax::num(a), crate::syntax::num(b));
        let name = |text: String| Name { text, span: at };
        let curve = crate::syntax::CurveSpec {
            target: crate::syntax::CurveTarget::Drawn(q),
            swept: name(format!("{drawn}.{}", call.swept)),
            domain: ends(call.ends),
            second: Some((name(place), ends((0.0, 1.0)))),
            ends: Vec::new(),
            of: Some(crate::syntax::CurveOf { instance: String::new(), point: key("c") }),
        };
        parts.push((StmtKind::Decl(Decl::curve(DeclName::Key(name(surface.clone())), curve,
                                               Default::default(), at)), &within));
        for (kind, scope) in parts {
            self.out.push((Stmt { id: stmt, kind, span: at, chained: Chained::No }, Vec::new(),
                           scope.clone()));
        }
        Ok(surface)
    }

    /// Statement `i`, a point's membership of a face family's side or a plane touching it there,
    /// its operand `k` the side: said of the surface `swept` the side is (`swept_side`).
    fn on_swept(&mut self, (i, k): (usize, usize), swept: &str, at: Span) {
        let within = beside(&self.out[i].2, swept);
        let (st, _, sc) = &mut self.out[i];
        let StmtKind::Relation(r) = &mut st.kind else { return };
        let Some(w) = r.form.written_mut() else { return };
        w.ops[k] = Ref::dotted(swept, at);
        if w.word.text == "tangent" && k == 1 {
            w.ops.swap(0, 1); // a surface is the first operand of its own tangency
        }
        w.lowered = Lowered::No;
        *sc = within;
    }

    /// The face solid `solid` sweeps — one named, or one written in place, `solid(face(ab, bc,
    /// …), …)`: its absolute name, and its sides.
    fn swept_face(&self, t: &Table, alias: &BTreeMap<String, String>, solid: &str, decl: &Decl,
                  sc: &Scope, said: &str)
        -> Result<(String, Vec<Side>), String> {
        match decl.children.first().map(Vec::as_slice) {
            Some([Kid::Ref(r)]) => {
                let face_abs = self.look(alias).raw(r, sc)
                    .filter(|(_, rest)| rest.is_empty())
                    .map(|(a, _)| a)
                    .ok_or_else(|| format!("`{said}`: `{}` names no face", ref_text(r)))?;
                let Some(face) = t.faces.get(&face_abs) else {
                    return Err(format!("`{said}`: `{}` is not a face", ref_text(r)));
                };
                let sides = self.sides(t, alias, &face_abs, face);
                Ok((face_abs, sides))
            }
            Some([Kid::Face { decl: f, .. }]) => {
                let face_abs = keys::written_face(solid);
                let sides = self.sides(t, alias, solid, &written(f, sc));
                Ok((face_abs, sides))
            }
            _ => Err(format!("`{said}`: its profile is no face to draw on")),
        }
    }

    /// The edges of a face's boundary, of the outline and then of each hole, by the names the
    /// solid's sides have: `owner` is the face, whose scope its edges' names and a hole's path are
    /// written from.  A corner is among them as what it is, and each straight run the face makes to
    /// one after it.
    fn sides(&self, t: &Table, alias: &BTreeMap<String, String>, owner: &str, face: &Loop)
        -> Vec<Side> {
        let whole = |r: &Ref, sc: &Scope| self.look(alias).raw(r, sc)
            .map(|(a, rest)| std::iter::once(a).chain(rest).collect::<Vec<_>>().join("."));
        let scope = owner.rsplit_once('.').map_or("", |(p, _)| p);
        let past = |abs: &str| {
            let past = abs.strip_prefix(scope).filter(|_| !scope.is_empty())
                .and_then(|x| x.strip_prefix('.')).unwrap_or(abs);
            public_path(past)
        };
        let leaf = |abs: String| {
            let of = if t.drawn.contains_key(&abs) { Of::Edge } else { Of::Corner };
            Side { name: past(&abs).rsplit('.').next().unwrap_or_default().to_string(), abs, of }
        };
        // a chain or a face standing for its edges is each of them
        let outline = |r: &Ref, sc: &Scope| -> Vec<Side> {
            let Some(abs) = whole(r, sc) else { return Vec::new() };
            match t.faces.get(&abs) {
                Some(l) => runs(t, &abs, l, l.edges.iter().filter_map(|r| whole(r, &l.scope))
                    .map(leaf).collect()),
                None => vec![leaf(abs)],
            }
        };
        let items: Vec<Side> = face.edges.iter().flat_map(|r| outline(r, &face.scope)).collect();
        let mut out = runs(t, owner, face, items);
        for r in &face.holes {
            let Some(abs) = whole(r, &face.scope) else { continue };
            let (at, round) = (past(&abs), !t.faces.contains_key(&abs));
            out.extend(outline(r, &face.scope).into_iter().map(|e| Side {
                name: if round { at.clone() } else { format!("{at}.{}", e.name) }, ..e }));
        }
        out
    }

    /// Whether side `e` is swept by a straight edge: a line, or a run between two corners, which is
    /// made the line it is here — the face's own, as a block walking the face makes it
    /// (`keys::run`), so it is one line whatever reads it.
    fn straight(&mut self, t: &Table, e: &Side, said: &str, at: (crate::syntax::StmtId, Span),
                sc: &Scope) -> Result<bool, String> {
        match &e.of {
            Of::Run(from, to) => {
                if self.names.insert(e.abs.clone()) {
                    let (id, span) = at;
                    let name = DeclName::Key(Name { text: e.abs.clone(), span });
                    let line = Decl::line(name, Ref::dotted(from, span), Ref::dotted(to, span),
                                          crate::style::Classes::one("closure"));
                    let st = Stmt { id, kind: StmtKind::Decl(line), span, chained: Chained::No };
                    self.out.push((st, Vec::new(), beside(sc, &e.abs)));
                }
                Ok(true)
            }
            Of::Gap => Err(format!("`{said}` is what a straight run between a corner and an edge \
                sweeps, which is not yet a set: draw the run as a line, and name it in the face")),
            _ => Ok(t.lines.contains_key(&e.abs)),
        }
    }
}

/// `items` with the straight runs the loop makes among them, each named as the elaborator names it
/// (`program::solids::faces::close_gaps`): between two items of which one is a corner, and back to
/// the first where the face says `-> close`, wherever they share no point.  It stops at the first
/// place that cannot be told here, whose names would be a guess.
fn runs(t: &Table, owner: &str, face: &Loop, items: Vec<Side>) -> Vec<Side> {
    let corner = |s: &Side| s.of == Of::Corner;
    if !face.whole || items.len() < 2 || !(face.close || items.iter().any(corner)) {
        return items;
    }
    let taken: BTreeSet<String> =
        items.iter().filter(|s| !corner(s)).map(|s| s.name.clone()).collect();
    let mut names = (0..).map(|k| format!("close{k}")).filter(|n| !taken.contains(n));
    let ends = |s: &Side| match corner(s) {
        true => Some(vec![s.abs.clone()]),
        false => t.lines.get(&s.abs).filter(|e| e.len() == 2).cloned(),
    };
    let (n, mut out, mut told) = (items.len(), Vec::with_capacity(2 * items.len()), true);
    for (k, item) in items.iter().enumerate() {
        out.push(item.clone());
        let next = &items[(k + 1) % n];
        if !told || (k + 1 == n && !face.close) {
            continue;
        }
        let (Some(a), Some(b)) = (ends(item), ends(next)) else {
            told = false;
            continue;
        };
        if a.iter().any(|p| b.contains(p)) {
            continue;
        }
        let of = match corner(item) && corner(next) {
            true => Of::Run(item.abs.clone(), next.abs.clone()),
            false => Of::Gap,
        };
        out.push(Side { name: names.next().unwrap_or_default(), abs: keys::run(owner, k), of });
    }
    out
}

/// What of a face's boundary the drawing has whatever reads it: all but the runs.
fn placed(sides: &[Side]) -> impl Iterator<Item = &Side> {
    sides.iter().filter(|s| matches!(s.of, Of::Edge | Of::Corner))
}

/// The sides there are, as a refusal lists them: `, here `ab`, `bc``.
fn here(sides: &[Side]) -> String {
    let names: Vec<&str> =
        sides.iter().filter(|s| s.of != Of::Corner).map(|s| s.name.as_str()).collect();
    crate::vocab::here(&names)
}

/// A face declaration as its loop.
fn written(d: &Decl, sc: &Scope) -> Loop {
    let edges = refs(d, 0);
    let whole = d.children.first().map_or(0, Vec::len) == edges.len();
    Loop { edges, holes: refs(d, 1), scope: sc.clone(), close: d.close.is_some(), whole }
}

/// What a use of a face family's side is told where no station can be drawn beside the family.
pub(crate) fn not_beside(said: &str, why: &str) -> String {
    format!("`{said}`: its station is not one the drawing can solve for beside it — {why}")
}

/// What a face is written over: its outline (`slot` 0) or its holes (1).
fn refs(d: &Decl, slot: usize) -> Vec<Ref> {
    d.children.get(slot).into_iter().flatten().filter_map(Kid::as_ref).cloned().collect()
}

/// How far the line a curve's point is carried along runs, in the document's unit: any length but
/// none.
pub(crate) const REACH: f64 = 10.0;

/// How a curve of a face is swept: about a line or an axis, or along the normal of its plane.
enum Swept {
    About(Ref),
    Square(Ref),
}

/// The set a face's word reads: one every use shares, or one a use has to itself.
enum Carrier {
    Set(sets::Site),
    Station(sets::Site),
    /// What a spline sweeps, where the use touches it (`Walk::tangent_line`).
    Swept(Sweeping),
    /// A face family's side as a surface of its own, by name (`Walk::swept_side`).
    Surface(String),
}

/// What a use of a face says of a plane touching it, as a face family's side is read by.
#[derive(Clone, Copy)]
enum Touched {
    No,
    /// A point on the face, where some plane touches it.
    Point,
    /// A plane touching it, and whether the point it is said to at is on the face.
    Plane { on: bool },
}

/// A spline of a face and how the solid it bounds sweeps it: the solid's statement and scope, the
/// curve's absolute name, and the face as it is said.
struct Sweeping {
    stmt: (crate::syntax::StmtId, Span),
    curve: String,
    how: Swept,
    scope: Scope,
    said: String,
}

/// The point a relation is stated at, `at: p`.
fn at(w: &crate::syntax::Written) -> Option<&Ref> {
    w.args.iter().find_map(|a| match a {
        OpArg::Named(n, Arg::Ref(p)) if n.text == "at" => Some(p),
        _ => None,
    })
}

/// `sc`, reading `edge` wherever it is declared: a side is the solid's, public whatever drew the
/// edge, so a profile's private outline is no secret of its faces.  What is read there is by its
/// absolute name: the solid's own scope is closed where a component makes it, and in it `box.sq.ab`
/// would be sought under `box.` (#1394).
fn reading(sc: &Scope, edge: &str) -> Scope {
    Scope { owner: format!("{edge}."), prefixes: vec![String::new()], closed: false, ..sc.clone() }
}

/// `reading`, for what is made where the solid is and not where a use reads it: in a mirrored
/// instance's body it reads what the body made, and not the image (`resolve`).
fn beside(sc: &Scope, edge: &str) -> Scope {
    let mut own = reading(sc, edge);
    own.prefixes.extend(sc.prefixes.iter().cloned());
    own
}

/// Whether a face's set is a round one: what an edge sweeps `about` an axis (`Walk::round_side`).
fn round(on: &sets::Site) -> bool {
    on.lit().body.iter().any(|s| matches!(&s.kind, StmtKind::Relation(r)
        if r.form.written().is_some_and(|w| w.args.iter()
            .any(|a| matches!(a, OpArg::Named(n, _) if n.text == "about")))))
}

/// The set `{ p | body }` a carrier is, at the solid's own statement and in its scope.
fn site(body: Vec<Relation>, stmt: crate::syntax::StmtId, at: Span, sc: &Scope) -> sets::Site {
    let body = body.into_iter().map(|r| Stmt {
        id: stmt,
        kind: StmtKind::Relation(r),
        span: at,
        chained: Chained::No,
    });
    let lit = SetLit { bound: Name { text: "p".into(), span: at }, body: body.collect(), span: at };
    sets::Site::new(lit, sc.clone())
}

/// `F.surface` as the hidden name its carrier is made under: `b0.near.surface` is
/// `b0.near#surface`.
/// `{one}` after it where the set is one use's own.
fn surface_of(r: &mut Ref, one: &str) {
    if matches!(r.path.last(), Some(Seg::Field(f)) if Member::of(&f.text) == Some(Member::Surface)) {
        r.path.pop();
    }
    let key = format!("{}{one}", Member::Surface.key());
    match r.path.iter_mut().rev().find_map(|s| match s {
        Seg::Field(f) => Some(f),
        Seg::Index(_) | Seg::Member(_) | Seg::Faces(..) | Seg::Opposite => None,
    }) {
        Some(f) => f.text.push_str(&key),
        None => r.root.text.push_str(&key),
    }
}

/// `r.field`: an edge's `p1`.
fn field(r: &Ref, f: &str, at: Span) -> Ref {
    let mut r = r.clone();
    r.path.push(Seg::Field(Name { text: f.to_string(), span: at }));
    r.span = at;
    r
}

fn relation(word: &str, ops: Vec<Ref>, args: Vec<OpArg>, at: Span) -> Relation {
    sets::relation((word, at), Infix, ops, args, at)
}

/// An absolute name and what is read past it, as one name.
fn dotted((abs, rest): (String, Vec<String>)) -> String {
    std::iter::once(abs).chain(rest).collect::<Vec<_>>().join(".")
}

/// How far a revolution turns from its face, signed, of an interval one end of which is nothing
/// (`model::turn_between`): the two ends' sum.
fn turned(from: Option<&Arg>, to: Option<&Arg>) -> String {
    match (from, to) {
        (Some(a), Some(b)) => format!("({}) + ({})", arg_text(a), arg_text(b)),
        (Some(a), None) | (None, Some(a)) => arg_text(a),
        (None, None) => "360deg".to_string(),
    }
}

/// An extent as text, as the flattener settled it.
fn arg_text(a: &Arg) -> String {
    match a {
        Arg::Num(v) => crate::syntax::num(*v),
        Arg::Int(v) => v.to_string(),
        Arg::Dim { text, .. } | Arg::SeedExpr { text, .. } => text.clone(),
        // no extent is written otherwise; a number nothing reads is refused where it is built
        _ => "0".to_string(),
    }
}
