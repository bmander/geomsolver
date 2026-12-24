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
//! What has no carrier yet is refused at the use, in its words: a prism's curved side, a
//! `through:` solid's caps (known only after the solve), the ends of a partial turn, what a
//! spline sweeps, and a face of anything but a prism or a revolution.

use super::*;
use super::apply::local;
use crate::model::EntKind;
use crate::program::public_path;
use crate::constraints::Fixity::Infix;
use crate::syntax::{Arg, Chained, DeclName, Member, OpArg, Relation, SetLit, Sweep};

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

/// What a statement in the walk's output declares, read once for every face a use names.
struct Table {
    /// Every solid, by absolute name: its declaration and the scope it was written in.
    solids: BTreeMap<String, (Decl, Scope, crate::syntax::StmtId, Span)>,
    /// Every face, by absolute name: what it is made of as written, and its scope.
    faces: BTreeMap<String, (Vec<Ref>, Scope)>,
    /// Every line, by absolute name.
    lines: BTreeSet<String>,
    /// Every circle and arc, by absolute name.
    rounds: BTreeSet<String>,
    /// Each body's operands, by absolute name: its stock and what is united, cut or bound.
    operands: BTreeMap<String, Vec<String>>,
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
            if !self.sets.made.contains_key(&key) {
                match self.carrier(&table, &alias, &abs, face, span) {
                    Ok(site) => {
                        self.names.insert(key.clone());
                        self.sets.made.insert(key, site);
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
                    surface_of(op);
                }
            }
        }
    }

    fn table(&self, alias: &BTreeMap<String, String>) -> Table {
        let mut t = Table {
            solids: BTreeMap::new(),
            faces: BTreeMap::new(),
            lines: BTreeSet::new(),
            rounds: BTreeSet::new(),
            operands: BTreeMap::new(),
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
                            let items = d.children.first().into_iter().flatten().filter_map(|k| {
                                match k {
                                    Kid::Ref(r) => Some(r.clone()),
                                    _ => None,
                                }
                            });
                            t.faces.insert(key, (items.collect(), sc.clone()));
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
                    t.faces.insert(c.name.key().text.clone(), (c.links.clone(), sc.clone()));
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
        -> Result<sets::Site, String> {
        let said = format!("{}.{}", public_path(abs), rest.join("."));
        // through bodies, operand by operand, by the step each is (§6.9 [0.18], #760: its path
        // as the body's scope writes it, `solid::step_between`, the rule a face is named by)
        let mut solid = abs.to_string();
        let mut steps = &rest[..rest.len() - 1];
        while let Some(seg) = steps.first() {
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
        let face = rest.last().unwrap();
        let Some((decl, sc, stmt, span)) = t.solids.get(&solid) else {
            return Err(format!("`{said}` names no face: `{}` is a body, and its faces are its \
                                operands' — `{}.<operand>.{face}`", public_path(&solid),
                               public_path(&solid)));
        };
        // a revolution's side is its edge turned about the axis it turns about (#373)
        if let Some(Sweep::Revolve { axis, .. }) = &decl.sweep {
            let (_, items, face_sc, _) = self.swept_face(t, alias, &solid, decl, sc, &said, at)?;
            let Some(e) = items.iter().find(|r| ref_text(r).rsplit('.').next() == Some(face)) else {
                return Err(match face.as_str() {
                    "start" | "end" => format!("`{said}` is an end of a turn, which is not yet a \
                        set: sketch on what an edge sweeps, `{}.<edge>`", public_path(&solid)),
                    _ => format!("`{said}` names no face: `{}` has a side for each edge it turns",
                                 public_path(&solid)),
                });
            };
            let whole = |r: &Ref, sc: &Scope| self.look(alias).raw(r, sc)
                .filter(|(_, rest)| rest.is_empty()).map(|(a, _)| a);
            let e_abs = whole(e, &face_sc);
            if e_abs.is_some() && e_abs == whole(axis, sc) {
                return Err(format!("`{said}` names no face: `{face}` is what `{}` turns about, and \
                                    sweeps nothing", public_path(&solid)));
            }
            if !e_abs.as_ref().is_some_and(|a| t.lines.contains(a) || t.rounds.contains(a)) {
                return Err(format!("`{said}`: only what a line, a circle or an arc sweeps is a set \
                                    yet"));
            }
            let mut about = axis.clone();
            about.span = at;
            let about = OpArg::Named(Name { text: "about".into(), span: at }, Arg::Ref(about));
            let mut edge = e.clone();
            edge.span = at;
            let on = relation("coincident", vec![local("p", at), edge], vec![about], at);
            return Ok(site(vec![on], *stmt, at, sc));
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
                return Err(format!("`{said}`: only a prism's and a revolution's faces are sets yet \
                                    — a face family's and a sweep's are not"));
            }
        };
        let (face_abs, items, face_sc, plane) =
            self.swept_face(t, alias, &solid, decl, sc, &said, at)?;
        // the plane the face is drawn in, under a name only the elaborator binds
        let plane_key = keys::face_plane(&face_abs);
        if self.names.insert(plane_key.clone()) {
            let edges = items.iter().filter_map(|r| {
                self.look(alias).raw(r, &face_sc).map(|(a, rest)| {
                    std::iter::once(a).chain(rest).collect::<Vec<_>>().join(".")
                })
            });
            let edges = edges.collect();
            let face = public_path(&face_abs);
            self.faces.planes.push(FacePlane { key: plane_key.clone(), edges, span: at, face });
        }
        let p = local("p", at);
        let body = match face.as_str() {
            "near" | "far" => {
                // which end is nearer the viewer is the ordinates', where both are numbers here
                let (lo, hi) = match (crate::expr::literal(&from), crate::expr::literal(&to)) {
                    (Some(a), Some(b)) if a > b => (to, from),
                    _ => (from, to),
                };
                let d = if face == "near" { hi } else { lo };
                if crate::expr::literal(&d) == Some(0.0) {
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
                let leaf = |r: &Ref| ref_text(r).rsplit('.').next() == Some(edge);
                let Some(e) = items.iter().find(|r| leaf(r)) else {
                    return Err(format!("`{said}` names no face: `{}` has `near`, `far` and a side \
                                        for each edge it names", public_path(&solid)));
                };
                let e_abs = self.look(alias).raw(e, &face_sc)
                    .filter(|(_, r)| r.is_empty())
                    .map(|(a, _)| a);
                if !e_abs.as_ref().is_some_and(|a| t.lines.contains(a)) {
                    return Err(format!("`{said}` is a curved side, and a curved face is not yet a \
                                        set: sketch on a flat one"));
                }
                // square to the edge and along the face's plane: the side's own normal
                let m_key = keys::side_axis(&face_abs, edge);
                if self.names.insert(m_key.clone()) {
                    let mut axis = Decl::point(DeclName::Key(Name { text: m_key.clone(), span: at }),
                                               [0.0; 2], None);
                    axis.kind = EntKind::Axis;
                    axis.seed = vec![0.0, 0.0, 1.0, 0.0, 0.0, 0.0];
                    axis.seed_text = vec![None; 6];
                    let m = local(&m_key, at);
                    let (path, scope) = (Vec::new(), sc.clone());
                    let stmt = |kind| Stmt { id: *stmt, kind, span: *span, chained: Chained::No };
                    self.out.push((stmt(StmtKind::Decl(axis)), path.clone(), scope.clone()));
                    for (word, other) in [("perpendicular", e.clone()), ("parallel", plane.clone())] {
                        let r = relation(word, vec![m.clone(), other], Vec::new(), at);
                        self.out.push((stmt(StmtKind::Relation(r)), path.clone(), scope.clone()));
                    }
                    self.faces.axes.push(FaceAxis {
                        key: m_key.clone(),
                        edge: e_abs.unwrap(),
                        plane: plane_key.clone(),
                    });
                }
                let start = field(e, "p1", at);
                let level = vec![OpArg::Ent(local(&m_key, at))];
                vec![relation("level", vec![p, start], level, at)]
            }
        };
        Ok(site(body, *stmt, at, sc))
    }

    /// The face solid `solid` sweeps — one named, or one written in place, `solid(face(ab, bc,
    /// …), …)`: its absolute name, what it is made of as written, the scope it was written in, and
    /// the name its plane is read under (`FacePlane`).
    #[allow(clippy::too_many_arguments)]
    fn swept_face(&self, t: &Table, alias: &BTreeMap<String, String>, solid: &str, decl: &Decl,
                  sc: &Scope, said: &str, at: Span)
        -> Result<(String, Vec<Ref>, Scope, Ref), String> {
        match decl.children.first().map(Vec::as_slice) {
            Some([Kid::Ref(r)]) => {
                let face_abs = self.look(alias).raw(r, sc)
                    .filter(|(_, rest)| rest.is_empty())
                    .map(|(a, _)| a)
                    .ok_or_else(|| format!("`{said}`: `{}` names no face", ref_text(r)))?;
                let Some((items, face_sc)) = t.faces.get(&face_abs) else {
                    return Err(format!("`{said}`: `{}` is not a face", ref_text(r)));
                };
                Ok((face_abs, items.clone(), face_sc.clone(), suffixed(r, keys::PLANE, at)))
            }
            Some([Kid::Face { decl: f, .. }]) => {
                let items = f.children.first().into_iter().flatten().filter_map(Kid::as_ref);
                let face_abs = keys::written_face(solid);
                let plane = local(keys::face_plane(&face_abs), at);
                Ok((face_abs, items.cloned().collect(), sc.clone(), plane))
            }
            _ => Err(format!("`{said}`: its profile is no face to draw on")),
        }
    }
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
fn surface_of(r: &mut Ref) {
    if matches!(r.path.last(), Some(Seg::Field(f)) if Member::of(&f.text) == Some(Member::Surface)) {
        r.path.pop();
    }
    let key = Member::Surface.key();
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
