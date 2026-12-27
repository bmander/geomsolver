//! **A face carried whole** (#357, Solvent §6.8 [0.118]): `sec := prof mapped(from -> a, to ->
//! b) in n` is the face `prof`, its loop walked as a block walks it (`resolve::face_walk`), each
//! corner carried by the map as a point is (`q mapped(…) p`, `CKind::Mapped`) and each edge
//! rebuilt between the images in the plane `n`.  Built here, where the loop can be walked, as the
//! statements a person would write for it, walked in the scope the definition stands in:
//!
//! * a **corner** of a face of corners keeps its name, `sec.k0`, and the image is `face(sec.k0,
//!   …, -> close)`, whose closing runs name its walls as the source's do (`close0`, …);
//! * an **edge** keeps its name, `sec.ab`, between corners keyed under the image (`sec#q0`, the
//!   image of the end the walk comes to it by, `p1` of a line and `start` of an arc unless the
//!   edge is drawn against the walk, `backward`): a line a line, and under the similarity of two
//!   pairs an arc an arc about its centre's image and a circle a circle (`CKind::MappedCircle`),
//!   its radius scaled;
//! * a **spline** is, under any map, the spline of its control points' images over the same knots
//!   and weights, a map of the plane carrying what a curve weighs together: `at t` of the image is
//!   the image of `at t`;
//! * **the mirror** (`mirror: true`) reverses the turn, so the image is walked the other way and
//!   an arc runs from its end's image to its start's: the image winds as the source does.
//!
//! Under an affine map of three pairs a circle is an ellipse, which a circle cannot be: an arc or
//! a circle there is refused, naming it.  So is a curve, which no map carries yet.

use super::*;
use crate::model::EntKind;
use crate::program::public_path;
use crate::syntax::{
    Arg, Chained, DeclName, FaceImage, Membership, OpArg, Relation, RelationForm, Written,
};

/// One link of the loop the image is built over: what it is, read where it was written.
enum Part {
    /// A corner of a face of corners: its name, read in the face's scope.
    Corner { at: Ref, scope: Scope, name: String },
    /// An edge: its kind and name, read in the scope the loop names it in, what a spline is
    /// drawn over, and the names of the points it runs from and to.
    Edge {
        at: Ref,
        scope: Scope,
        kind: EntKind,
        name: String,
        over: Option<Basis>,
        ends: [String; 2],
    },
}

/// A spline's own data, which a map leaves as it is: how many control points it has, its knots
/// and its weights.
struct Basis {
    ctrl: usize,
    knots: Option<Vec<f64>>,
    weights: Option<Vec<crate::syntax::Weight>>,
}

/// Which edges of a loop its walk runs from their end to their start, by the points neighbours
/// share: one drawn head to tail is false throughout.  Where two edges meet by a relation and no
/// name, the walk runs on as they are drawn.
fn backward(ends: &[[String; 2]]) -> Vec<bool> {
    let n = ends.len();
    let mut out: Vec<bool> = Vec::with_capacity(n);
    for k in 0..n {
        let [from, to] = &ends[k];
        out.push(match k {
            0 => n > 1 && !ends[1].contains(to) && ends[1].contains(from),
            _ => {
                let left = &ends[k - 1][usize::from(!out[k - 1])];
                from != left && to == left
            }
        });
    }
    out
}

impl Walk<'_> {
    /// The point the edge declared as `edge` runs from, or to (`last`), by the name it was
    /// declared by: read through the edges it is named an end of (`rims.p1`), and the edge's own
    /// where it names none.
    fn end_of(&self, edge: &str, last: bool, alias: &BTreeMap<String, String>, deep: usize)
        -> String {
        let drawn = self.out.iter().find_map(|(st, _, sc)| match &st.kind {
            StmtKind::Decl(d) if d.name.key().text == edge => Some((d, sc)),
            _ => None,
        });
        let own = || format!("{edge}.{}", if last { "p2" } else { "p1" });
        let named = drawn.and_then(|(d, sc)| {
            let kid = match d.kind {
                EntKind::Spline if last => d.children.first()?.last(),
                EntKind::Spline => d.children.first()?.first(),
                EntKind::Arc => d.children.get(1 + usize::from(last))?.first(),
                _ => d.children.get(usize::from(last))?.first(),
            };
            let Some(Kid::Ref(r)) = kid else { return None };
            self.look(alias).find(r, sc)
        });
        let Some((abs, rest)) = named else { return own() };
        match rest.as_slice() {
            [] => abs,
            [f] if deep < 64 && matches!(f.as_str(), "p1" | "start") => {
                self.end_of(&abs, false, alias, deep + 1)
            }
            [f] if deep < 64 && matches!(f.as_str(), "p2" | "end") => {
                self.end_of(&abs, true, alias, deep + 1)
            }
            _ => format!("{abs}.{}", rest.join(".")),
        }
    }

    /// The image of `p`'s face over its loop (`links`), in the scope the definition stands in,
    /// spliced in where the definition stood in the walk's output (`at_out`).
    pub(super) fn image_face(
        &mut self,
        p: &Pending,
        img: &FaceImage,
        links: &[Link],
        at_out: usize,
    ) {
        let alias = self.alias_table();
        let sec = img.name.text.clone();
        let at = img.word.span;
        let pairs = img.args.iter().filter(|a| matches!(a, OpArg::Ent(_))).count() / 2;
        let mirror = img.args.iter().any(|a| matches!(a, OpArg::Named(n, Arg::Bool(true))
            if n.text == "mirror"));
        let mut parts = Vec::with_capacity(links.len());
        for (k, link) in links.iter().enumerate() {
            match link {
                // a corner by its path as written (`k0`, `x0.p`)
                Link::Run { from, scope, .. } => {
                    let name = ref_text(from);
                    let plain = name.split('.').all(crate::syntax::is_name);
                    let name = if plain { name } else { format!("#k{k}") };
                    parts.push(Part::Corner { at: from.clone(), scope: scope.clone(), name });
                }
                Link::Edge(r, sc) => {
                    let Some((abs, _)) = self.look(&alias).find(r, sc) else {
                        let (code, m) = self.look(&alias).missing(r, sc);
                        self.err(code, r.span, m);
                        return;
                    };
                    let drawn = self.out.iter().find_map(|(st, _, _)| match &st.kind {
                        StmtKind::Decl(d) if d.name.key().text == abs => Some(d),
                        _ => None,
                    });
                    let ends = [false, true].map(|last| self.end_of(&abs, last, &alias, 0));
                    let kind = drawn.map(|d| d.kind);
                    let over = drawn.filter(|d| d.kind == EntKind::Spline).map(|d| Basis {
                        ctrl: d.children.first().map_or(0, Vec::len),
                        knots: d.knots.clone(),
                        weights: d.weights.clone(),
                    });
                    let public = public_path(&abs);
                    let leaf = public.rsplit('.').next().unwrap_or(&public).to_string();
                    let name = if crate::syntax::is_name(&leaf) { leaf } else { format!("#e{k}") };
                    let Some(kind) = kind else {
                        self.err(Code::E080, at, format!("`{public}` is no edge a map carries"));
                        return;
                    };
                    let (at, scope) = (r.clone(), sc.clone());
                    parts.push(Part::Edge { at, scope, kind, name, over, ends });
                }
            }
        }
        // what the map cannot carry, said naming the edge
        for part in &parts {
            let Part::Edge { kind, name, .. } = part else { continue };
            let why = match kind {
                EntKind::Line | EntKind::Spline => continue,
                EntKind::Arc | EntKind::Circle if pairs == 2 => continue,
                EntKind::Arc | EntKind::Circle => format!(
                    "`{name}` is {}, and under a map of three pairs a circle is an ellipse, \
                     which {} cannot be: carry it by two pairs, the similarity",
                    kind.a(), kind.a()
                ),
                _ => format!("`{name}` is {}, which a map does not carry yet", kind.a()),
            };
            self.err(Code::E080, at, why);
            return;
        }
        if parts.iter().any(|p| matches!(p, Part::Edge { kind: EntKind::Circle, .. }))
            && parts.len() != 1
        {
            self.err(Code::E080, at, "a circle is a loop of its own, and no edge of a longer one");
            return;
        }
        // a name the image gives twice, or one the source never wrote, is a key no source writes
        let names: Vec<String> = parts.iter().map(|p| match p {
            Part::Corner { name, .. } | Part::Edge { name, .. } => name.clone(),
        }).collect();
        let named = |k: usize| -> DeclName {
            let text = &names[k];
            let once = names.iter().filter(|n| *n == text).count() == 1;
            match once && !text.starts_with('#') {
                true => DeclName::Written(Name { text: format!("{sec}.{text}"), span: at }),
                false => DeclName::Key(Name { text: format!("{sec}#{k}"), span: at }),
            }
        };
        // each link's source, an alias the statements below read it by
        let prefix = p.scope.prefix().to_string();
        let src = |k: usize| format!("{sec}#src{k}");
        for (k, part) in parts.iter().enumerate() {
            let (r, sc) = match part {
                Part::Corner { at, scope, .. } | Part::Edge { at, scope, .. } => (at, scope),
            };
            self.aliases.push((format!("{prefix}{}", src(k)), r.clone(), sc.clone()));
        }
        let mut body = Vec::new();
        let stmt =
            |kind: StmtKind| Stmt { id: p.st.id, kind, span: p.st.span, chained: Chained::No };
        let in_n = || Membership::written_at(img.plane.clone(), Span::default());
        // a point of the image, drawn in `n`, seeded where its source is seen there: apart from
        // the others, so an arc's image starts with a radius (at none, its rows have no slope)
        let point = |name: DeclName, of: &Ref| Decl {
            membership: in_n(),
            ..Decl::point(name, [0.0; 2], Some(crate::syntax::AtRef::at(of.clone())))
        };
        // a round thing of the image over the points named, its radius unseeded: an arc's is
        // read off its centre and start once they are placed, a circle's the map's to set
        let round = |kind: EntKind, name: DeclName, points: &[&str]| Decl {
            kind,
            children: points.iter().map(|p| vec![Kid::Ref(Ref::dotted(p, at))]).collect(),
            seed: Vec::new(),
            seed_text: Vec::new(),
            membership: in_n(),
            ..Decl::point(name, [0.0; 2], None)
        };
        let carried = |what: Ref, of: Ref| Relation {
            form: RelationForm::Written(Written {
                word: img.word.clone(),
                fixity: crate::constraints::Fixity::Infix,
                ops: vec![what, of],
                args: img.args.clone(),
                span: at,
                rates: Vec::new(),
                lowered: crate::syntax::Lowered::No,
            }),
            place: None,
            place_span: Span::default(),
            claim: false,
            witness: None,
            class: Default::default(),
            class_span: Span::default(),
            word: None,
            along: None,
            used: None,
            space: false,
            over: None, initially: false,
            within: Vec::new(),
            name: None,
        };
        let local = |text: &str| Ref::dotted(text, at);
        let key = |text: &str| DeclName::Key(Name { text: text.to_string(), span: at });
        // a point of the image, and the map holding it where `of` goes
        let held = |body: &mut Vec<Stmt>, name: DeclName, of: Ref| {
            let q = local(&name.key().text);
            body.push(stmt(StmtKind::Decl(point(name, &of))));
            body.push(stmt(StmtKind::Relation(carried(q, of))));
        };
        let n = parts.len();
        let mut loop_kids: Vec<Kid> = Vec::with_capacity(n);
        let face_of_corners = parts.iter().all(|p| matches!(p, Part::Corner { .. }));
        if face_of_corners {
            for k in 0..n {
                let name = named(k);
                loop_kids.push(Kid::Ref(local(&name.key().text)));
                held(&mut body, name, local(&src(k)));
            }
        } else if let [Part::Edge { kind: EntKind::Circle, .. }] = parts.as_slice() {
            // a circle about its centre's image, its radius scaled (`CKind::MappedCircle`), which
            // carries the centre too: held by a row of its own as well, it would be said twice
            let name = named(0);
            let k = name.key().text.clone();
            let c = format!("{sec}#c0");
            body.push(stmt(StmtKind::Decl(point(key(&c), &local(&format!("{}.center", src(0)))))));
            body.push(stmt(StmtKind::Decl(round(EntKind::Circle, name, &[&c]))));
            body.push(stmt(StmtKind::Relation(carried(local(&k), local(&src(0))))));
            loop_kids.push(Kid::Ref(local(&k)));
        } else {
            // the image of the end the walk comes to each edge by, the corners the images meet at
            let q = |k: usize| format!("{sec}#q{}", k % n);
            // a face's walk is its corners or its edges, never both (`resolve::face_walk`)
            let kind = |k: usize| match &parts[k] {
                Part::Edge { kind, .. } => *kind,
                Part::Corner { .. } => unreachable!("a walk of edges"),
            };
            let ends: Vec<[String; 2]> = parts.iter().filter_map(|p| match p {
                Part::Edge { ends, .. } => Some(ends.clone()),
                Part::Corner { .. } => None,
            }).collect();
            let back = backward(&ends);
            for k in 0..n {
                let first = !back[k];
                let from = match (kind(k), &parts[k]) {
                    (EntKind::Arc, _) => if first { "start" } else { "end" }.to_string(),
                    (_, Part::Edge { over: Some(o), .. }) => {
                        super::keys::control(if first { 0 } else { o.ctrl.saturating_sub(1) })
                    }
                    _ => if first { "p1" } else { "p2" }.to_string(),
                };
                held(&mut body, key(&q(k)), local(&format!("{}.{from}", src(k))));
            }
            for k in 0..n {
                let name = named(k);
                let e = name.key().text.clone();
                // the corners the edge itself runs between
                let (from, to) = if back[k] { (q(k + 1), q(k)) } else { (q(k), q(k + 1)) };
                let decl = match kind(k) {
                    EntKind::Arc => {
                        let c = format!("{sec}#c{k}");
                        held(&mut body, key(&c), local(&format!("{}.center", src(k))));
                        // the mirror reverses the turn: the arc runs from its end's image
                        let (s, t) = if mirror { (to, from) } else { (from, to) };
                        round(EntKind::Arc, name, &[&c, &s, &t])
                    }
                    EntKind::Spline => {
                        let Part::Edge { over: Some(over), .. } = &parts[k] else { unreachable!() };
                        let last = over.ctrl.saturating_sub(1);
                        let inner: Vec<String> = (1..last).map(|i| {
                            let c = format!("{sec}#k{k}.{i}");
                            let of = format!("{}.{}", src(k), super::keys::control(i));
                            held(&mut body, key(&c), local(&of));
                            c
                        }).collect();
                        let ctrl = std::iter::once(from).chain(inner).chain([to]);
                        Decl {
                            kind: EntKind::Spline,
                            children: vec![ctrl.map(|c| Kid::Ref(local(&c))).collect()],
                            seed: Vec::new(),
                            seed_text: Vec::new(),
                            knots: over.knots.clone(),
                            weights: over.weights.clone(),
                            membership: in_n(),
                            ..Decl::point(name, [0.0; 2], None)
                        }
                    }
                    _ => Decl {
                        membership: in_n(),
                        ..Decl::line(name, local(&from), local(&to), Default::default())
                    },
                };
                body.push(stmt(StmtKind::Decl(decl)));
                loop_kids.push(Kid::Ref(local(&e)));
            }
        }
        // the mirror reverses the turn, so the image is walked the other way round
        if mirror {
            loop_kids.reverse();
        }
        let face = Decl {
            kind: EntKind::Face,
            children: vec![loop_kids, Vec::new(), Vec::new()],
            seed: Vec::new(),
            seed_text: Vec::new(),
            close: face_of_corners.then_some(at),
            ..Decl::point(DeclName::Written(img.name.clone()), [0.0; 2], None)
        };
        body.push(stmt(StmtKind::Decl(face)));
        let mut vals = Vals::over(p.scope.vals.clone());
        let outer = std::mem::take(&mut self.out);
        self.aside.held = outer.len();
        self.body(&body, &p.scope, &mut vals, &p.path, p.depth + 1);
        let made = std::mem::replace(&mut self.out, outer);
        self.aside.held = 0;
        self.out.splice(at_out, made);
    }
}
