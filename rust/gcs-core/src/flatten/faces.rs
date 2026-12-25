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
//!   solve (`Walk::station`) — one a use, since two points stand at two stations;
//! * a family's cap, `body.start` and `body.end`: the plane the station's face is drawn in at
//!   that end of the interval.
//!
//! * the ends of a partial turn (#373): the face's plane, and the plane through the axis that is
//!   it turned (`Walk::turn_end`);
//! * a prism's side over a circle or an arc (#162): a cylinder (`Walk::round_side`);
//! * its side over a spline, and what a spline turned sweeps (#373, #737): a point of it is where
//!   some point of the curve is carried, a point one use's own (`Walk::along_curve`).
//!
//! What has no carrier yet is refused at the use, in its words: a `through:` solid's caps (known
//! only after the solve), a curved side drafted, a family's face over a chain, and what a motion sweeps.

use super::*;
use super::apply::local;
use crate::model::EntKind;
use crate::program::public_path;
use crate::vocab::written_path;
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
    /// Those of them that are arcs, which have a start to stand on.
    arcs: BTreeSet<String>,
    /// Every circle, arc and spline, by absolute name: the plane it is drawn in, as written, and
    /// the scope that reads it.
    curves: BTreeMap<String, (crate::syntax::Membership, Scope)>,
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
        let by_path = |st: &Stmt| match &st.kind {
            StmtKind::Relation(r) => r.form.written()
                .is_some_and(|w| sets::may_use(w) && w.ops.iter().any(|o| !o.path.is_empty())),
            _ => false,
        };
        if !self.out.iter().any(|(st, ..)| solid(st)) || !self.out.iter().any(|(st, ..)| by_path(st))
        {
            return;
        }
        let alias = self.alias_table();
        // each operand naming a solid's face: where it stands, the solid, and the path past it
        let mut wanted: Vec<(usize, usize, Span, String, Vec<String>, Option<String>)> = Vec::new();
        for (i, (st, _, sc)) in self.out.iter().enumerate() {
            let StmtKind::Relation(r) = &st.kind else { continue };
            let Some(w) = r.form.written().filter(|w| sets::may_use(w)) else { continue };
            for (k, op) in w.ops.iter().enumerate() {
                if let Some((abs, rest)) = self.look(&alias).raw(op, sc) {
                    if !rest.is_empty() && !self.sets.made.contains_key(&abs) {
                        // the point put on it, first: `q coincident S`
                        let like = w.ops.first().filter(|_| k > 0)
                            .and_then(|q| self.look(&alias).raw(q, sc)).map(dotted);
                        wanted.push((i, k, op.span, abs, rest, like));
                    }
                }
            }
        }
        if wanted.is_empty() {
            return;
        }
        let table = self.table(&alias);
        for (i, k, span, abs, rest, like) in wanted {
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
            let places = self.faces.places.len();
            let mut one = String::new(); // this use's own, where the set is made for one use
            if !self.sets.made.contains_key(&key) {
                match self.carrier(&table, &alias, &abs, face, span) {
                    Ok(Carrier::Set(site)) => {
                        self.names.insert(key.clone());
                        self.sets.made.insert(key, site);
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
            if let [place] = &mut self.faces.places[places..] {
                place.like = like;
            }
            if let StmtKind::Relation(r) = &mut self.out[i].0.kind {
                if let Some(op) = r.form.written_mut().and_then(|w| w.ops.get_mut(k)) {
                    surface_of(op, &one);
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
            arcs: BTreeSet::new(),
            curves: BTreeMap::new(),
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
                            t.faces.insert(key, (refs(d, 0), refs(d, 1), sc.clone()));
                        }
                        EntKind::Line => {
                            t.lines.insert(key);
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
            return self.family_face(t, alias, f, face, sc, *stmt, &said, at);
        }
        // a revolution's side is its edge turned about the axis it turns about (#373)
        if let Some(Sweep::Revolve { axis, .. }) = &decl.sweep {
            let (_, sides, _) = self.swept_face(t, alias, &solid, decl, sc, &said, at)?;
            let Some(e) = sides.iter().find(|e| e.name == *face) else {
                if matches!(face.as_str(), "start" | "end") {
                    let Some(Sweep::Revolve { from, to, .. }) = &decl.sweep else { unreachable!() };
                    let turn = turned(from.as_ref(), to.as_ref());
                    return self.turn_end(t, alias, &solid, decl, sc, (*stmt, *span), axis, turn,
                                         face, &said, at);
                }
                return Err(format!("`{said}` names no face: `{}` has a side for each edge it turns, \
                                    and `start` and `end` where it stops short of a whole turn",
                                   public_path(&solid)));
            };
            let whole = |r: &Ref, sc: &Scope| self.look(alias).raw(r, sc)
                .filter(|(_, rest)| rest.is_empty()).map(|(a, _)| a);
            if whole(axis, sc).as_ref() == Some(&e.abs) {
                return Err(format!("`{said}` names no face: `{face}` is what `{}` turns about, and \
                                    sweeps nothing", public_path(&solid)));
            }
            let mut about = axis.clone();
            about.span = at;
            if t.curves.contains_key(&e.abs) && !t.rounds.contains(&e.abs) {
                return Ok(self.along_curve(t, alias, (*stmt, *span), &e.abs, Swept::About(about), sc,
                                           &said, at));
            }
            if !(t.lines.contains(&e.abs) || t.rounds.contains(&e.abs)) {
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
            _ => {
                return Err(format!("`{said}`: only a prism's, a revolution's and a face family's \
                                    faces are sets yet — what a motion sweeps is not"));
            }
        };
        let (face_abs, sides, plane) =
            self.swept_face(t, alias, &solid, decl, sc, &said, at)?;
        // the plane the face is drawn in, under a name only the elaborator binds
        let plane_key = self.plane_of(&face_abs, &sides, at);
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
                if crate::expr::literal(&d) == Some(0.0) {
                    vec![relation("coincident", vec![p, plane], Vec::new(), at)]
                } else {
                    let along = OpArg::Named(Name { text: "along".into(), span: at },
                                             Arg::Word("n".into()));
                    vec![relation("distance", vec![p, plane], vec![OpArg::Dim(d, at), along], at)]
                }
            }
            edge => {
                let Some(e) = sides.iter().find(|e| e.name == edge) else {
                    return Err(format!("`{said}` names no face: `{}` has `near`, `far` and a side \
                                        for each edge it names", public_path(&solid)));
                };
                let lean = drafted.map(|draft| self.lean(&from, &to, draft, &said)).transpose()?;
                if lean.is_some() && !t.lines.contains(&e.abs) {
                    return Err(format!("`{said}` is a curved side drafted, a cone where its edge is \
                                        round, and is not yet a set: draw on a flat side or a cap"));
                }
                if t.rounds.contains(&e.abs) {
                    let normal = self.normal_of(&plane, &plane_key, at);
                    let on = self.round_side(t, (*stmt, *span), &face_abs, e, &plane, normal, sc,
                                             at);
                    return Ok(Carrier::Set(on));
                }
                if t.curves.contains_key(&e.abs) {
                    let normal = self.normal_of(&plane, &plane_key, at);
                    return Ok(self.along_curve(t, alias, (*stmt, *span), &e.abs, Swept::Square(normal), sc,
                                               &said, at));
                }
                if !t.lines.contains(&e.abs) {
                    return Err(format!("`{said}`: only what a line, a circle, an arc or a spline \
                                        sweeps is a set yet"));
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
                    // along the face's plane, or leaning off it by the draft
                    let (along, toward) = match lean {
                        None => (relation("parallel", vec![m.clone(), plane.clone()], Vec::new(), at),
                                 Toward::Side(e.abs.clone())),
                        Some(off) => {
                            let normal = self.normal_of(&plane, &plane_key, at);
                            let from = value_of(&off, &Vals::default(), self.units).ok();
                            (relation("angle", vec![normal, m.clone()], vec![OpArg::Dim(off, at)], at),
                             Toward::Lean { edge: e.abs.clone(), off: from })
                        }
                    };
                    let square = relation("perpendicular", vec![m, e_ref.clone()], Vec::new(), at);
                    for r in [square, along] {
                        self.out.push((stmt(StmtKind::Relation(r)), path.clone(), scope.clone()));
                    }
                    self.faces.axes.push(FaceAxis {
                        key: m_key.clone(),
                        toward,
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

    /// **What a spline of a face sweeps** (#373, #737): square to the face's plane, a prism's
    /// side, or about an axis.  A point is on it where a point
    /// `c` of the curve, the use's own, is carried to it, and what carries `c` is a line from it
    /// along the direction swept, `l`: the point is on `l` — or, turned, on the cylinder `l` sweeps
    /// and level with `c`.  `c` is drawn in the curve's plane and `l`'s far end stands in space,
    /// so no row is said twice.
    #[allow(clippy::too_many_arguments)]
    fn along_curve(&mut self, t: &Table, alias: &BTreeMap<String, String>, (stmt, span): (crate::syntax::StmtId, Span), curve: &str,
                   how: Swept, sc: &Scope, said: &str, at: Span) -> Carrier {
        let within = reading(sc, curve);
        let (membership, drawn) = &t.curves[curve];
        let one = format!("{curve}{}", keys::use_of(self.sets.made.len()));
        let key = |k: &str| format!("{one}#{k}");
        let about = match &how {
            Swept::About(axis) => self.look(alias).raw(axis, sc).map(dotted),
            Swept::Square(_) => None,
        };
        self.faces.places.push(CurvePlace { at: key("c"), far: key("d"), curve: curve.to_string(),
                                            about, like: None });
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
                         vec![OpArg::Named(Name { text: "about".into(), span: at }, Arg::Ref(axis))],
                         at),
            ],
        };
        Carrier::Station(site(on, stmt, at, &within).beside(&format!("boundary({said}.side)")))
    }

    /// **What a circle or an arc sweeps square to its face** (#162): the cylinder a line `l` of it
    /// sweeps about the line's own direction through the centre, `{ p | p coincident(about: m) l }`.
    /// `l` stands on the arc's start, or on a circle's point level with its centre, which no unknown
    /// of a use moves: so every use shares the one set, a plane touches it and it is claimed of.
    #[allow(clippy::too_many_arguments)]
    fn round_side(&mut self, t: &Table, (stmt, span): (crate::syntax::StmtId, Span), face: &str,
                  edge: &Side, plane: &Ref, normal: Ref, sc: &Scope, at: Span) -> sets::Site {
        let within = reading(sc, &edge.abs);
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
                    (rel("level", vec![c, centre], vec![across]), &within),
                ]);
            }
            for k in ["d", "l"] { self.names.insert(key(k)); }
            let mut line = hidden("l", EntKind::Line, Vec::new());
            line.children = vec![vec![Kid::Ref(foot.clone())], vec![Kid::Ref(d.clone())]];
            let reach = vec![OpArg::Dim(format!("{REACH}"), at)];
            made.extend([
                (StmtKind::Decl(hidden("d", EntKind::Point, vec![0.0, 0.0, REACH])), &within),
                (StmtKind::Decl(line), &within),
                (rel("parallel", vec![l, normal], Vec::new()), &within),
                (rel("distance", vec![foot, d], reach), &within),
            ]);
            for (kind, scope) in made {
                self.out.push((Stmt { id: stmt, kind, span, chained: Chained::No }, Vec::new(),
                               scope.clone()));
            }
            self.faces.rounds.push(RoundSide { axis: key("m"), at: (!arc).then(|| key("c")),
                                               far: key("d"), curve: edge.abs.clone() });
        }
        site(vec![on], stmt, at, &within)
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

    /// The name `face`'s plane is read under, asked of the elaborator (`FacePlane`).
    fn plane_of(&mut self, face: &str, sides: &[Side], at: Span) -> String {
        let key = keys::face_plane(face);
        if self.names.insert(key.clone()) {
            let edges = sides.iter().map(|e| e.abs.clone()).collect();
            let face = public_path(face);
            self.faces.planes.push(FacePlane { key: key.clone(), edges, span: at, face,
                                               normal: false });
        }
        key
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
    fn turn_end(&mut self, t: &Table, alias: &BTreeMap<String, String>, solid: &str, decl: &Decl,
                sc: &Scope, (stmt, span): (crate::syntax::StmtId, Span), axis: &Ref, turn: String,
                end: &str, said: &str, at: Span)
        -> Result<Carrier, String> {
        // (an end no number is told here, a parameter's text settled already, is a turn's still)
        let angle = value_of(&turn, &Vals::default(), self.units).ok();
        if angle.is_some_and(|v| v.abs() >= 360.0 - 1e-9) {
            return Err(format!("`{said}` names no face: `{}` turns the whole way round, and stops \
                                nowhere", public_path(solid)));
        }
        let (face_abs, sides, plane) = self.swept_face(t, alias, solid, decl, sc, said, at)?;
        let plane_key = self.plane_of(&face_abs, &sides, at);
        let p = local("p", at);
        if end == "start" {
            let on = relation("coincident", vec![p, plane], Vec::new(), at);
            return Ok(Carrier::Set(site(vec![on], stmt, at, sc)));
        }
        // a point of the axis the end is through: a drawn line's own end, or the foot on an axis of a
        // point of the profile
        let turns = self.look(alias).raw(axis, sc).map(dotted);
        let (m_key, c_key) = (keys::side_axis(solid, end), keys::turn_centre(solid));
        let (centre, of) = match turns.as_ref().filter(|a| t.lines.contains(*a)) {
            Some(line) => (format!("{line}.p1"), None),
            None => {
                let of = sides.iter().find_map(|e| {
                    let field = if t.lines.contains(&e.abs) { "p1" }
                        else if t.rounds.contains(&e.abs) { "center" } else { return None };
                    Some(format!("{}.{field}", e.abs))
                });
                let of = of.ok_or_else(|| format!("`{said}`: the end of a turn is read off a \
                    line, a circle or an arc of what it turns, and this has none"))?;
                (c_key.clone(), Some(of))
            }
        };
        let within = reading(sc, of.as_ref().unwrap_or(&centre));
        let mut about = axis.clone();
        about.span = at;
        if self.names.insert(m_key.clone()) {
            let hidden = |key: &str, kind, seed: Vec<f64>| {
                let key = DeclName::Key(Name { text: key.to_string(), span: at });
                let mut d = Decl::point(key, [0.0; 2], None);
                d.kind = kind;
                d.seed_text = vec![None; seed.len()];
                d.seed = seed;
                d
            };
            let m = local(&m_key, at);
            let turned = vec![OpArg::Dim(turn.clone(), at),
                OpArg::Named(Name { text: "about".into(), span: at }, Arg::Ref(about.clone()))];
            let normal = self.normal_of(&plane, &plane_key, at);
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
                               within.clone()));
            }
            self.faces.axes.extend(turns.map(|about| FaceAxis {
                key: m_key.clone(),
                toward: Toward::End { about, turn: angle.unwrap_or(0.0) },
                plane: plane_key,
            }));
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
        let refused = |m: String| not_beside(said, &m);
        if let Some(v) = cap {
            let name = format!("{}{}", f.instance.name.text, keys::station(path));
            let station = format!("{}{name}", sc.prefix());
            let key = keys::face_plane(&format!("{station}.{}", ref_text(&f.face)));
            if self.names.insert(key.clone()) {
                self.station(&call, &name, Some(v)).map_err(refused)?;
                let edges = sides.iter().map(|e| beside(&e.abs, &station)).collect();
                self.faces.planes.push(FacePlane { key: key.clone(), edges, span: at,
                                                   face: said.to_string(), normal: false });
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
        self.faces.stations.push(StationBeside { station: station.clone(), span: at,
                                                 face: said.to_string() });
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
        Seg::Index(_) | Seg::Member(_) | Seg::Faces(..) => None,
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
        Seg::Index(_) | Seg::Member(_) | Seg::Faces(..) => None,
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
