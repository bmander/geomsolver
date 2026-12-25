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
//!   `e` and parallel to the profile's plane — the plane through `e` along the normal.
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
//!   solve (`Walk::station`) — one a use, since two points stand at two stations;
//! * a family's cap, `body.start` and `body.end`: the plane the station's face is drawn in at
//!   that end of the interval.
//!
//! What has no carrier yet is refused at the use, in its words: a prism's curved side, a
//! `through:` solid's caps (known only after the solve), the ends of a partial turn, what a
//! spline sweeps, a family's face over a chain, and what a motion sweeps.

use super::*;
use super::apply::local;
use crate::model::EntKind;
use crate::program::public_path;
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
}

/// The hidden axis a side's carrier is level along — see `Expansion::face_axes`.
#[derive(Clone, Debug)]
pub struct FaceAxis {
    /// `{face}#{edge}#m`, absolute.
    pub key: String,
    /// The edge, absolute.
    pub edge: String,
    /// The face's plane, `FacePlane::key`.
    pub plane: String,
}

/// One edge of a face's boundary, as the solid swept from it names its side
/// (`program::solids::faces::build_face`): the last name of the edge, through a chain or a face
/// standing in its place, or for a hole's `{loop}.{edge}`.
struct Side {
    name: String,
    /// The edge, absolute.
    abs: String,
}

/// What a statement in the walk's output declares, read once for every face a use names.
struct Table {
    /// Every solid, by absolute name: its declaration and the scope it was written in.
    solids: BTreeMap<String, (Decl, Scope, crate::syntax::StmtId, Span)>,
    /// Every face and closed chain, by absolute name: what its boundary is made of as written,
    /// and what each of its holes is, in its scope.
    faces: BTreeMap<String, (Vec<Ref>, Vec<Ref>, Scope)>,
    /// Every line, by absolute name.
    lines: BTreeSet<String>,
    /// Every circle and arc, by absolute name.
    rounds: BTreeSet<String>,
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
        let dotted = |st: &Stmt| match &st.kind {
            StmtKind::Relation(r) => r.form.written()
                .is_some_and(|w| sets::may_use(w) && w.ops.iter().any(|o| !o.path.is_empty())),
            _ => false,
        };
        if !self.out.iter().any(|(st, ..)| solid(st)) || !self.out.iter().any(|(st, ..)| dotted(st))
        {
            return;
        }
        let alias = self.alias_table();
        // each operand naming a solid's face: where it stands, the solid, and the path past it
        let mut wanted: Vec<(usize, usize, Span, String, Vec<String>)> = Vec::new();
        for (i, (st, _, sc)) in self.out.iter().enumerate() {
            let StmtKind::Relation(r) = &st.kind else { continue };
            let Some(w) = r.form.written().filter(|w| sets::may_use(w)) else { continue };
            for (k, op) in w.ops.iter().enumerate() {
                if let Some((abs, rest)) = self.look(&alias).raw(op, sc) {
                    if !rest.is_empty() && !self.sets.made.contains_key(&abs) {
                        wanted.push((i, k, op.span, abs, rest));
                    }
                }
            }
        }
        if wanted.is_empty() {
            return;
        }
        let table = self.table(&alias);
        for (i, k, span, abs, rest) in wanted {
            if !table.solids.contains_key(&abs) && !table.operands.contains_key(&abs) {
                continue; // not a solid: whatever it is, it is someone else's to read
            }
            // a face is the face; what is drawn on it here is drawn on the surface it lies on
            // the member read past a solid, as `resolve` reads it (#188)
            let surface = |l: &String| Member::of(l) == Some(Member::Surface);
            let face = rest.split_last().filter(|(l, f)| surface(l) && !f.is_empty())
                .map(|(_, f)| f);
            // a curve in the face itself (#1394): the relation, or its claim
            if face.is_none() && self.curve_on_face(&table, &alias, (i, k), span, &abs, &rest) {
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
            let key = format!("{abs}.{}{}", face.join("."), Member::Surface.key());
            let mut one = String::new(); // this use's own, where the set is made for one use
            if !self.sets.made.contains_key(&key) {
                match self.carrier(&table, &alias, &abs, face, span) {
                    Ok(Carrier::Set(site)) => {
                        self.names.insert(key.clone());
                        self.sets.made.insert(key, site);
                    }
                    Ok(Carrier::Station(site)) => {
                        if matches!(&self.out[i].0.kind, StmtKind::Relation(r) if r.claim) {
                            let m = format!("`{}` is what a face family sweeps: a point on it is \
                                at a station the solve finds, which a claim cannot add",
                                format_args!("{}.{}", public_path(&abs), face.join(".")));
                            self.once(Code::E040, span, m);
                            self.checks.refused.push(span);
                            continue;
                        }
                        one = keys::use_of(self.sets.made.len());
                        self.names.insert(format!("{key}{one}"));
                        self.sets.made.insert(format!("{key}{one}"), site);
                    }
                    // and a statement over it says nothing more: it was said at the operand
                    Err(m) => {
                        self.once(Code::E040, span, m);
                        self.checks.refused.push(span);
                        continue;
                    }
                }
            }
            if let StmtKind::Relation(r) = &mut self.out[i].0.kind {
                if let Some(op) = r.form.written_mut().and_then(|w| w.ops.get_mut(k)) {
                    surface_of(op, &one);
                }
            }
        }
    }

    /// **A curve in a face** (§6.9 [0.272], #1394): `score in plate.body.far`, statement `i`'s
    /// operand `k` the face `{abs}.{rest}` itself and its other a line, an arc, a circle or a
    /// spline — whether it is one, so nothing more is to be read of it here.
    ///
    /// Claimed, `claim every q in score: q in F` or `claim score in F`, it is a claim read off
    /// the exact face (`model::OnFace`), and nothing is made of it.  Stated, it is that as well,
    /// and lays the curve in the plane the face lies on: a line by its ends, a spline by its
    /// control points, and a circle or an arc by its centre and the plane it is drawn in, each an
    /// ordinary use of `boundary(F.side)` made here beside it, described as the statement was
    /// written.
    fn curve_on_face(&mut self, t: &Table, alias: &BTreeMap<String, String>, (i, k): (usize, usize),
                     span: Span, abs: &str, rest: &[String]) -> bool {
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
        let Some((curve, past)) = self.look(alias).raw(&w.ops[0], &sc) else { return false };
        let Some(&(kind, ctrl)) = t.drawn.get(&curve).filter(|_| past.is_empty()) else {
            return false;
        };
        let said = format!("{}.{}", public_path(abs), rest.join("."));
        let mut refuse = |m: String| {
            self.once(Code::E040, span, m);
            self.checks.refused.push(span);
            true
        };
        if !matches!(kind, EntKind::Line | EntKind::Circle | EntKind::Arc | EntKind::Spline) {
            return refuse(format!("`{}` is {}, which is not yet read on a face: a line, an arc, a \
                circle or a spline is", public_path(&curve), kind.a()));
        }
        let (at, score) = (w.word.span, w.ops[0].clone());
        let claim = r.claim;
        if !claim {
            // the plane it is laid in, or why the face has none to lay it in
            let checked = format!("; where it lies is checked by `claim every q in {}: q in {said}`",
                                  ref_text(&score));
            let key = format!("{abs}.{}{}", rest.join("."), Member::Surface.key());
            if !self.sets.made.contains_key(&key) {
                match self.carrier(t, alias, abs, rest, span) {
                    Ok(Carrier::Set(site)) => {
                        self.names.insert(key.clone());
                        self.sets.made.insert(key.clone(), site);
                    }
                    Ok(Carrier::Station(_)) => {}
                    Err(m) => {
                        self.once(Code::E040, span, format!("{m}{checked}"));
                        self.checks.refused.push(span);
                        return true;
                    }
                }
            }
            if !self.sets.made.get(&key).is_some_and(|_| self.flat(t, abs, rest)) {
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
            surface_of(&mut surface, "");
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

    /// Whether the face `{abs}.{rest}` a carrier was found for is flat: a prism's cap or side, a
    /// family's cap — and not what a revolution's edge sweeps, or a family's.
    fn flat(&self, t: &Table, abs: &str, rest: &[String]) -> bool {
        let mut solid = abs.to_string();
        let mut steps = &rest[..rest.len() - 1];
        while !t.solids.contains_key(&solid) {
            let next = t.operands.get(&solid).into_iter().flatten().find_map(|o| {
                let step = crate::solid::step_between(&public_path(&solid), &public_path(o));
                crate::solid::route_past(&step, steps).map(|r| (o.clone(), r))
            });
            let Some((next, r)) = next else { return false };
            (solid, steps) = (next, r);
        }
        t.solids.get(&solid).is_some_and(|(d, ..)| matches!(d.sweep,
            Some(Sweep::Depth { .. } | Sweep::Prism { .. } | Sweep::Family(_))))
    }

    fn table(&self, alias: &BTreeMap<String, String>) -> Table {
        let mut t = Table {
            solids: BTreeMap::new(),
            faces: BTreeMap::new(),
            lines: BTreeSet::new(),
            rounds: BTreeSet::new(),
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
                            t.faces.insert(key, (refs(d, 0), refs(d, 1), sc.clone()));
                        }
                        EntKind::Line => {
                            t.lines.insert(key);
                        }
                        EntKind::Circle | EntKind::Arc => {
                            t.rounds.insert(key);
                        }
                        _ => {}
                    }
                }
                StmtKind::Chain(c) if c.closed => {
                    let key = c.name.key().text.clone();
                    t.faces.insert(key, (c.links.clone(), Vec::new(), sc.clone()));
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
    fn carrier(&mut self, t: &Table, alias: &BTreeMap<String, String>, abs: &str, rest: &[String],
               at: Span)
        -> Result<Carrier, String> {
        let said = format!("{}.{}", public_path(abs), rest.join("."));
        // through bodies, operand by operand, by the step each is (§6.9 [0.18], #760: its path
        // as the body's scope writes it, `solid::step_between`, the rule a face is named by)
        let mut solid = abs.to_string();
        let mut steps = &rest[..rest.len() - 1];
        while let Some(seg) = steps.first() {
            // past a solid that is no body the rest is one name, a hole's side's (`pad.bore.ab`)
            // or a family's, by the path its station's are (`body.sec.bc`)
            if t.solids.contains_key(&solid) {
                break;
            }
            let past = |o: &String| {
                let step = crate::solid::step_between(&public_path(&solid), &public_path(o));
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
            return self.family_face(t, alias, f, face, sc, *stmt, &said, at);
        }
        // a revolution's side is its edge turned about the axis it turns about (#373)
        if let Some(Sweep::Revolve { axis, .. }) = &decl.sweep {
            let (_, sides, _) = self.swept_face(t, alias, &solid, decl, sc, &said, at)?;
            let Some(e) = sides.iter().find(|e| e.name == *face) else {
                return Err(match face.as_str() {
                    "start" | "end" => format!("`{said}` is an end of a turn, which is not yet a \
                        set: sketch on what an edge sweeps, `{}.<edge>`", public_path(&solid)),
                    _ => format!("`{said}` names no face: `{}` has a side for each edge it turns",
                                 public_path(&solid)),
                });
            };
            let whole = |r: &Ref, sc: &Scope| self.look(alias).raw(r, sc)
                .filter(|(_, rest)| rest.is_empty()).map(|(a, _)| a);
            if whole(axis, sc).as_ref() == Some(&e.abs) {
                return Err(format!("`{said}` names no face: `{face}` is what `{}` turns about, and \
                                    sweeps nothing", public_path(&solid)));
            }
            if !(t.lines.contains(&e.abs) || t.rounds.contains(&e.abs)) {
                return Err(format!("`{said}`: only what a line, a circle or an arc sweeps is a set \
                                    yet"));
            }
            let mut about = axis.clone();
            about.span = at;
            let about = OpArg::Named(Name { text: "about".into(), span: at }, Arg::Ref(about));
            let edge = Ref::dotted(&e.abs, at);
            let on = relation("coincident", vec![local("p", at), edge], vec![about], at);
            return Ok(Carrier::Set(site(vec![on], *stmt, at, &reading(sc, &e.abs))));
        }
        let (from, to, drafted) = match &decl.sweep {
            Some(Sweep::Depth { depth, draft }) =>
                (format!("-({})", arg_text(depth)), "0".to_string(), draft.is_some()),
            Some(Sweep::Prism { from, to, draft }) => (arg_text(from), arg_text(to), draft.is_some()),
            Some(Sweep::Through) => {
                return Err(format!("`{said}`: a prism through everything's ends are known only \
                                    once the drawing is solved, so they are no set to draw on"));
            }
            _ => {
                return Err(format!("`{said}`: only a prism's, a revolution's and a face family's \
                                    faces are sets yet — what a motion sweeps is not"));
            }
        };
        let (face_abs, sides, plane) =
            self.swept_face(t, alias, &solid, decl, sc, &said, at)?;
        // the plane the face is drawn in, under a name only the elaborator binds
        let plane_key = keys::face_plane(&face_abs);
        if self.names.insert(plane_key.clone()) {
            let edges = sides.iter().map(|e| e.abs.clone()).collect();
            let face = public_path(&face_abs);
            self.faces.planes.push(FacePlane { key: plane_key.clone(), edges, span: at, face });
        }
        let p = local("p", at);
        let mut within = sc.clone();
        let body = match face.as_str() {
            "near" | "far" => {
                // which end is nearer the viewer is the ordinates', where both are numbers here
                let (lo, hi) = match (crate::expr::literal(&from), crate::expr::literal(&to)) {
                    (Some(a), Some(b)) if a > b => (to, from),
                    _ => (from, to),
                };
                let d = if face == "near" { hi } else { lo };
                if crate::program::written_zero(&d, self.units) {
                    vec![relation("coincident", vec![p, plane], Vec::new(), at)]
                } else {
                    let along = OpArg::Named(Name { text: "along".into(), span: at },
                                             Arg::Word("n".into()));
                    vec![relation("distance", vec![p, plane], vec![OpArg::Dim(d, at), along], at)]
                }
            }
            _ if drafted => {
                return Err(format!("`{said}` is a drafted side, which leans off the face's plane, \
                                    and is not yet a set: sketch on a cap"));
            }
            edge => {
                let Some(e) = sides.iter().find(|e| e.name == edge) else {
                    return Err(format!("`{said}` names no face: `{}` has `near`, `far` and a side \
                                        for each edge it names", public_path(&solid)));
                };
                if !t.lines.contains(&e.abs) {
                    return Err(format!("`{said}` is a curved side, and a curved face is not yet a \
                                        set: sketch on a flat one"));
                }
                let e_ref = Ref::dotted(&e.abs, at);
                within = reading(sc, &e.abs);
                // square to the edge and along the face's plane: the side's own normal
                let m_key = keys::side_axis(&face_abs, edge);
                if self.names.insert(m_key.clone()) {
                    let mut axis = Decl::point(DeclName::Key(Name { text: m_key.clone(), span: at }),
                                               [0.0; 2], None);
                    axis.kind = EntKind::Axis;
                    axis.seed = vec![0.0, 0.0, 1.0, 0.0, 0.0, 0.0];
                    axis.seed_text = vec![None; 6];
                    let m = local(&m_key, at);
                    let (path, scope) = (Vec::new(), within.clone());
                    let stmt = |kind| Stmt { id: *stmt, kind, span: *span, chained: Chained::No };
                    self.out.push((stmt(StmtKind::Decl(axis)), path.clone(), scope.clone()));
                    for (word, other) in [("perpendicular", e_ref.clone()), ("parallel", plane.clone())] {
                        let r = relation(word, vec![m.clone(), other], Vec::new(), at);
                        self.out.push((stmt(StmtKind::Relation(r)), path.clone(), scope.clone()));
                    }
                    self.faces.axes.push(FaceAxis {
                        key: m_key.clone(),
                        edge: e.abs.clone(),
                        plane: plane_key.clone(),
                    });
                }
                let start = field(&e_ref, "p1", at);
                let level = vec![OpArg::Ent(local(&m_key, at))];
                vec![relation("level", vec![p, start], level, at)]
            }
        };
        Ok(Carrier::Set(site(body, *stmt, at, &within)))
    }

    /// The set a face family's face `path` is (#243): what an edge of its station's face sweeps,
    /// over a station of the use's own, or a cap, over the station at that end.
    #[allow(clippy::too_many_arguments)]
    fn family_face(&mut self, t: &Table, alias: &BTreeMap<String, String>,
                   f: &crate::syntax::FamilySpec, path: &str, sc: &Scope,
                   stmt: crate::syntax::StmtId, said: &str, at: Span)
        -> Result<Carrier, String> {
        let drawn = format!("{}{}", sc.prefix(), f.instance.name.text);
        let Some(call) = self.held.calls.get(&drawn).cloned() else {
            return Err(format!("`{said}`: a face of a family run over a chain is not yet a set, \
                                each link's being its own: sketch on a family over one path"));
        };
        // the face the drawn station sweeps, and each thing it is made of past the station
        let face = format!("{drawn}.{}", ref_text(&f.face));
        let (edges, holes, face_sc) = t.faces.get(&face)
            .ok_or_else(|| format!("`{said}`: its profile is no face to draw on"))?;
        // by the path its face is at inside the station, then the edge's (`sec.ab`)
        let at_face = ref_text(&f.face);
        let at_face = at_face.rsplit_once('.').map_or(String::new(), |(p, _)| format!("{p}."));
        let sides: Vec<Side> = self.sides(t, alias, &face, edges, holes, face_sc).into_iter()
            .map(|e| Side { name: format!("{at_face}{}", e.name), ..e }).collect();
        // each as the same thing of another station; what the call was given is every station's
        let beside = |abs: &str, station: &str| match abs.strip_prefix(&format!("{drawn}.")) {
            Some(e) => format!("{station}.{e}"),
            None => abs.to_string(),
        };
        let cap = match path {
            "start" => Some(call.ends.0),
            "end" => Some(call.ends.1),
            _ => None,
        };
        let refused = |m: String| format!("`{said}`: its station is not one the drawing can solve \
            for beside it — {m}");
        if let Some(v) = cap {
            let name = format!("{}{}", f.instance.name.text, keys::station(path));
            let station = format!("{}{name}", sc.prefix());
            let key = keys::face_plane(&format!("{station}.{}", ref_text(&f.face)));
            if self.names.insert(key.clone()) {
                self.station(&call, &name, Some(v)).map_err(refused)?;
                let edges = sides.iter().map(|e| beside(&e.abs, &station)).collect();
                self.faces.planes.push(FacePlane { key: key.clone(), edges, span: at,
                                                   face: said.to_string() });
            }
            let on = relation("coincident", vec![local("p", at), Ref::dotted(&key, at)],
                              Vec::new(), at);
            return Ok(Carrier::Set(site(vec![on], stmt, at, sc)));
        }
        let Some(Side { abs, .. }) = sides.iter().find(|e| e.name == path) else {
            let sides: Vec<String> = sides.iter().map(|e| format!("`{}`", e.name)).collect();
            return Err(format!("`{said}` names no face: a face family has `start`, `end` and a \
                                side for each edge its station's face names{}", match sides.len() {
                0 => " — here it names none".to_string(),
                _ => format!(", here {}", sides.join(", ")),
            }));
        };
        if !(t.lines.contains(abs) || t.rounds.contains(abs)) {
            return Err(format!("`{said}`: only what a line, a circle or an arc sweeps is a set yet"));
        }
        let name = format!("{}{}", f.instance.name.text, keys::use_of(self.instances.len()));
        let station = self.station(&call, &name, None).map_err(refused)?;
        let edge = beside(abs, &station);
        let within = reading(sc, &edge);
        let edge = Ref::dotted(&edge, at);
        let on = relation("coincident", vec![local("p", at), edge], Vec::new(), at);
        Ok(Carrier::Station(site(vec![on], stmt, at, &within)
            .beside(&format!("boundary({said}.side)"))))
    }

    /// The face solid `solid` sweeps — one named, or one written in place, `solid(face(ab, bc,
    /// …), …)`: its absolute name, its sides, and the name its plane is read under (`FacePlane`).
    #[allow(clippy::too_many_arguments)]
    fn swept_face(&self, t: &Table, alias: &BTreeMap<String, String>, solid: &str, decl: &Decl,
                  sc: &Scope, said: &str, at: Span)
        -> Result<(String, Vec<Side>, Ref), String> {
        match decl.children.first().map(Vec::as_slice) {
            Some([Kid::Ref(r)]) => {
                let face_abs = self.look(alias).raw(r, sc)
                    .filter(|(_, rest)| rest.is_empty())
                    .map(|(a, _)| a)
                    .ok_or_else(|| format!("`{said}`: `{}` names no face", ref_text(r)))?;
                let Some((edges, holes, face_sc)) = t.faces.get(&face_abs) else {
                    return Err(format!("`{said}`: `{}` is not a face", ref_text(r)));
                };
                let sides = self.sides(t, alias, &face_abs, edges, holes, face_sc);
                Ok((face_abs, sides, suffixed(r, keys::PLANE, at)))
            }
            Some([Kid::Face { decl: f, .. }]) => {
                let face_abs = keys::written_face(solid);
                let plane = local(keys::face_plane(&face_abs), at);
                let sides = self.sides(t, alias, solid, &refs(f, 0), &refs(f, 1), sc);
                Ok((face_abs, sides, plane))
            }
            _ => Err(format!("`{said}`: its profile is no face to draw on")),
        }
    }

    /// The edges of a face's boundary, of the outline and then of each hole, by the names the
    /// solid's sides have: `owner` is the face, whose scope a hole's path is written from.
    fn sides(&self, t: &Table, alias: &BTreeMap<String, String>, owner: &str, edges: &[Ref],
             holes: &[Ref], sc: &Scope) -> Vec<Side> {
        let whole = |r: &Ref, sc: &Scope| self.look(alias).raw(r, sc)
            .map(|(a, rest)| std::iter::once(a).chain(rest).collect::<Vec<_>>().join("."));
        let leaf = |abs: String| {
            let public = public_path(&abs);
            Side { name: public.rsplit('.').next().unwrap_or(&public).to_string(), abs }
        };
        // a chain or a face standing for its edges is each of them
        let outline = |r: &Ref, sc: &Scope| -> Vec<Side> {
            let Some(abs) = whole(r, sc) else { return Vec::new() };
            match t.faces.get(&abs) {
                Some((links, _, sc)) =>
                    links.iter().filter_map(|l| whole(l, sc)).map(leaf).collect(),
                None => vec![leaf(abs)],
            }
        };
        let mut out: Vec<Side> = edges.iter().flat_map(|r| outline(r, sc)).collect();
        let scope = owner.rsplit_once('.').map_or("", |(p, _)| p);
        for r in holes {
            let Some(abs) = whole(r, sc) else { continue };
            let past = abs.strip_prefix(scope).filter(|_| !scope.is_empty())
                .and_then(|x| x.strip_prefix('.')).unwrap_or(&abs);
            let at = public_path(past);
            let round = !t.faces.contains_key(&abs);
            out.extend(outline(r, sc).into_iter().map(|e| Side {
                name: if round { at.clone() } else { format!("{at}.{}", e.name) }, ..e }));
        }
        out
    }
}

/// What a face is written over: its outline (`slot` 0) or its holes (1).
fn refs(d: &Decl, slot: usize) -> Vec<Ref> {
    d.children.get(slot).into_iter().flatten().filter_map(Kid::as_ref).cloned().collect()
}

/// The set a face's word reads: one every use shares, or one a use has to itself.
enum Carrier {
    Set(sets::Site),
    Station(sets::Site),
}

/// `sc`, reading `edge` wherever it is declared: a side is the solid's, public whatever drew the
/// edge, so a profile's private outline is no secret of its faces.
fn reading(sc: &Scope, edge: &str) -> Scope {
    Scope { owner: format!("{edge}."), ..sc.clone() }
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
    sets::Site::new(lit, sc.clone(), 0)
}

/// `r` with `tail` on its last name: `f0` → `f0#plane`.
fn suffixed(r: &Ref, tail: &str, at: Span) -> Ref {
    let mut r = r.clone();
    match r.path.iter_mut().rev().find_map(|s| match s {
        Seg::Field(f) => Some(f),
        Seg::Index(_) | Seg::Member(_) => None,
    }) {
        Some(f) => f.text.push_str(tail),
        None => r.root.text.push_str(tail),
    }
    r.span = at;
    r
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
        Seg::Index(_) | Seg::Member(_) => None,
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
