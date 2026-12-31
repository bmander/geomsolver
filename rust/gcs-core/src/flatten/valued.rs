//! **Drawn in a frame with a value** (#398 B): `in screw { in std.front { … } }`, `screw` a
//! jointed frame whose value is stated (`fix(value == τ) screw`).  What its block draws stands
//! where the value puts it: each plane the block draws in is read as that plane drawn in the
//! frame (`P in screw`, #391 S3), minted once per body as a hidden twin, and the block's
//! declarations are drawn in the twin — so they stand where the frame's joint carries them at its
//! value, read again wherever the value is (a face family's every station), and ride on nothing
//! more.  A relation written in the block reads the planes it draws in the same way, so
//! `c on_u(d: r) std.front` holds `c` on the front plane as the screw carries it: the block is
//! the drawing at rest, carried whole.
//!
//! **A frame declared in the block rides on it** (#823) — a planet in its carrier — as the rest of
//! the block does: it rides on the valued frame no more, and its joint turns about its axis where
//! the relations hold it, which held to what the block draws (the planet's pin) is where the value
//! puts that.  What is drawn in its own block is drawn in the twins of the planes it draws in, so
//! it stands where the carrier's value puts it and rides on the inner frame: at a roll it turns on
//! the pin as carried, which is the carrier's turn and then the planet's.  Where the inner frame
//! has a value too, its block's planes are twinned again, `(P in carrier) in planet` — turned
//! about the carried pin after carrying, which is carrying after turning about the pin at rest —
//! so the frames of a train of valued frames compose outermost first, however deep they nest.
//! What is not drawn (a solid, a face, an instance making one) declared in the inner frame's block
//! and in no plane rides on the inner frame alone.
//!
//! **A definition called in the block** (#1866) draws in the planes it is handed and in the
//! standard ones its body names, so those are read as the values carry them too, whether or not the
//! block draws in them itself: a twin for each plane a call is handed (`flatten::handed` says which
//! are), and for a body that reads `std`, the world as the frames carry it, a twin of `std.top`
//! declared a frame (`keys::carried_world`), which the instance stands in and reads its datums of.
//!
//! Through #391 S5 anything drawn in such a block was refused (E080, `motions::values`): it would
//! have stood where it was drawn.  A declaration drawn in a valued frame and in no plane of it is
//! refused here, since a frame's value carries a plane.
use super::*;
use super::handed::Around;
use crate::syntax::{Chained, InstVal, OpArg, StmtId};

/// One plane a train of valued frames' blocks draws in, and the twin it is read as.
#[derive(Clone)]
struct Twin {
    /// The valued frames, outermost first, and the plane, by the segments the body writes them
    /// with.
    frames: Vec<Vec<String>>,
    plane: Vec<String>,
    /// The twin's name, one the source cannot write (`#in12`).
    name: String,
}

/// The segments a reference names, its root and the fields and indices past it (`[k]`).
pub(super) fn segments(r: &Ref) -> Vec<String> {
    std::iter::once(r.root.text.clone())
        .chain(r.path.iter().map_while(|s| match s {
            crate::syntax::Seg::Field(f) => Some(f.text.clone()),
            crate::syntax::Seg::Index(t) => Some(format!("[{t}]")),
            _ => None,
        }))
        .collect()
}

/// `r` read through `twin` where it names `plane` or a member of it (`std.front.origin`).
fn carry(r: &mut Ref, plane: &[String], twin: &str) {
    let segs = segments(r);
    if segs.len() < plane.len() || segs[..plane.len()] != *plane {
        return;
    }
    r.root = Name { text: twin.to_string(), span: r.root.span };
    r.path.drain(..plane.len() - 1);
}

/// The frames and planes a statement is in, as written: its membership's path, or the blocks
/// around a relation.
fn path_of(st: &Stmt) -> Vec<Ref> {
    match &st.kind {
        StmtKind::Decl(d) => d.membership.path().cloned().collect(),
        StmtKind::Instance(i) => i.membership.path().cloned().collect(),
        StmtKind::Relation(r) => r.within.clone(),
        _ => Vec::new(),
    }
}

/// The plane a statement in a valued frame's block is drawn in: the innermost frame of its path
/// neither valued nor ridden.
fn drawn_plane<'p>(path: &'p [Ref], v: &Valued) -> Option<&'p Ref> {
    path.iter().rev().find(|r| !v.is(r) && !v.is_inner(r))
}

/// The statement whose valued frames `st` stands in: itself, or of a ring what it turns — `None`
/// in none.
fn stood<'s>(st: &'s Stmt, v: &Valued) -> Option<&'s Stmt> {
    let own = match &st.kind {
        StmtKind::Block(b) => b.about.as_ref().and_then(|_| {
            each(&b.body).into_iter().find(|s| !v.train(s).is_empty())
        }),
        _ => Some(st),
    };
    own.filter(|s| !v.train(s).is_empty())
}

/// Whether a ring's centre (`Walk::handed_centre`) is a plane's origin, a point, and no axis.
fn is_origin((r, n): &(Ref, usize)) -> bool {
    segments(r).get(*n).is_some_and(|s| s == "origin")
}

/// Every statement of a body, its blocks' included.
fn each(body: &[Stmt]) -> Vec<&Stmt> {
    body.iter().flat_map(|st| match &st.kind {
        StmtKind::Block(b) => each(&b.body),
        _ => vec![st],
    }).collect()
}

/// The names read only in a block: what it declares, its index and what it runs over.
fn own_names(b: &Block) -> Vec<String> {
    let made = b.body.iter().filter_map(|st| st.kind.bound_name());
    let over = b.over.iter().flat_map(|o| o.walks().map(|(n, _)| n));
    made.chain(&b.binder).chain(over).chain(b.items.iter().map(|i| &i.var))
        .map(|n| n.text.clone()).collect()
}

/// What a body's valued frames are, and what is read through them.
pub(super) struct Valued {
    /// The frames the body gives a value, as it writes them.
    pub(super) frames: Vec<Vec<String>>,
    /// The frames declared bare in a valued frame's block (#823): ridden on, never a plane — each
    /// with the valued frames whose blocks it is declared in.
    pub(super) inner: Vec<(Vec<String>, Vec<Vec<String>>)>,
}

impl Valued {
    fn is(&self, r: &Ref) -> bool {
        self.frames.contains(&segments(r))
    }

    fn is_inner(&self, r: &Ref) -> bool {
        self.inner.iter().any(|(f, _)| *f == segments(r))
    }

    /// Whether frame `g` is declared in frame `f`'s block.
    fn declared_in(&self, g: &Ref, f: &Ref) -> bool {
        self.inner.iter().any(|(n, around)| *n == segments(g) && around.contains(&segments(f)))
    }

    /// The valued frames a statement is in, outermost first.
    pub(super) fn train(&self, st: &Stmt) -> Vec<Vec<String>> {
        path_of(st).iter().filter(|r| self.is(r)).map(segments).collect()
    }

    /// Whether a statement is in the block of a frame declared in a valued one's that has no
    /// value of its own: what reads the standard datums there reads that frame's.
    pub(super) fn rides(&self, st: &Stmt) -> bool {
        path_of(st).iter().any(|r| self.is_inner(r) && !self.is(r))
    }
}

/// What a body's blocks are read through, minted so far: a twin per plane, and a world per train
/// for the bodies called there to read their datums of.
#[derive(Clone, Default)]
struct Minted {
    twins: Vec<Twin>,
    worlds: Vec<(Vec<Vec<String>>, String)>,
}

impl Minted {
    fn twin(&self, frames: &[Vec<String>], plane: &[String]) -> Option<&str> {
        self.twins.iter().find(|t| t.frames == frames && t.plane == plane).map(|t| t.name.as_str())
    }

    fn world(&self, frames: &[Vec<String>]) -> Option<&str> {
        self.worlds.iter().find(|(fs, _)| fs == frames).map(|(_, n)| n.as_str())
    }
}

impl Walk<'_> {
    /// **A body's statements, those drawn in a frame with a value read through their twins**: the
    /// twins to walk first, then the body rewritten — or `None` where nothing in the body is
    /// drawn in a frame the body gives a value, which is then walked as it stands.  `scope` is
    /// where the body stands, what the twins' keys are made absolute under.
    pub(super) fn valued_blocks(&mut self, body: &[Stmt], scope: &Scope) -> Option<Vec<Stmt>> {
        // the frames this body gives a value, as it writes them
        let frames: Vec<Vec<String>> = body.iter().filter_map(|st| {
            let StmtKind::Relation(r) = &st.kind else { return None };
            let w = r.form.written().filter(|w| w.word.text == "fix")?;
            let value = w.args.iter().any(|a| matches!(a, OpArg::Slot { key, .. }
                if key.text == crate::constraints::JOINT_VALUE));
            value.then(|| w.ops.first().map(segments)).flatten()
        }).collect();
        let mut v = Valued { frames, inner: Vec::new() };
        if v.frames.is_empty() || !each(body).iter().any(|st| path_of(st).iter().any(|r| v.is(r))) {
            return None;
        }
        v.inner = body.iter().filter_map(|st| {
            let StmtKind::Decl(d) = &st.kind else { return None };
            let bare = d.kind == crate::model::EntKind::Frame && d.carried.is_none();
            let around = v.train(st);
            (bare && !around.is_empty()).then(|| (vec![d.name.key().text.clone()], around))
        }).collect();
        // the statements refused, each once however many calls it writes in place
        let mut refused: Vec<StmtId> = Vec::new();
        self.misplaced(body, &v, &mut refused);
        Some(self.carried_level(&[body], &v, scope, Minted::default(), &mut refused))
    }

    /// What is drawn where no value carries it: outside the block its frame is declared in, in two
    /// valued frames one of which does not carry the other, or in a valued frame and no plane.
    fn misplaced(&mut self, body: &[Stmt], v: &Valued, refused: &mut Vec<StmtId>) {
        for st in body {
            if let StmtKind::Block(b) = &st.kind {
                self.misplaced(&b.body, v, refused);
                continue;
            }
            let path = path_of(st);
            // a frame declared in a valued frame's block is drawn in only inside that block: it
            // rides on the valued frame no more, so a block of it outside would not be carried
            let outside = path.iter().enumerate().find_map(|(k, g)| {
                let (_, around) = v.inner.iter().find(|(n, _)| *n == segments(g))?;
                let before: Vec<Vec<String>> = path[..k].iter().map(segments).collect();
                let f = around.iter().find(|f| !before.contains(f))?;
                Some((ref_text(g), f.join(".")))
            });
            if let Some((g, f)) = outside {
                let m = format!("is drawn in `{g}`, which is declared in `{f}`'s block, and \
                                 outside it: `{f}` has a value, which carries what is drawn in \
                                 its block — draw it there, `in {f} {{ in {g} {{ … }} }}`");
                self.misdrawn(st, body, &m, refused);
                continue;
            }
            let frames: Vec<&Ref> = path.iter().filter(|r| v.is(r)).collect();
            let Some(&frame) = frames.first() else { continue };
            // a valued frame in another's block is carried by it where it is declared there: one
            // declared elsewhere turns about an axis the outer one does not carry
            if let Some(k) = (1..frames.len()).find(|&k| !v.declared_in(frames[k], frames[k - 1])) {
                let (f, g) = (ref_text(frames[k - 1]), ref_text(frames[k]));
                let m = format!("is drawn in two frames with a value, `{f}` and `{g}`, and \
                                 `{g}` is declared outside `{f}`'s block: a frame with a value \
                                 carries what is drawn in its block, a frame declared there too, \
                                 `in {f} {{ in ({g} := frame) {{ … }} }}`");
                self.misdrawn(st, body, &m, refused);
                continue;
            }
            // what is not drawn — a solid, a face, an instance making one — in a frame ridden in
            // the block rides on that frame alone
            let undrawn = match &st.kind {
                StmtKind::Decl(d) if d.kind == crate::model::EntKind::Frame => continue,
                StmtKind::Decl(d) => !d.kind.bears_points(),
                StmtKind::Instance(_) => true,
                _ => continue,
            };
            if drawn_plane(&path, v).is_some() || undrawn && path.iter().any(|r| v.is_inner(r)) {
                continue;
            }
            let f = ref_text(frames.last().copied().unwrap_or(frame));
            let m = format!("is drawn in `{f}`, which has a value, and in no plane of it: \
                             a value carries a plane, so draw it in one, `in {f} {{ in P {{ … \
                             }} }}`");
            self.misdrawn(st, body, &m, refused);
        }
    }

    /// The statements of `levels[0]`, a body or a block of one (`levels` past it the bodies around
    /// it), those drawn in a valued frame read through what is `minted` around them and what is
    /// minted here, which is walked first.
    fn carried_level(&mut self, levels: &[&[Stmt]], v: &Valued, scope: &Scope, mut minted: Minted,
                     refused: &mut Vec<StmtId>) -> Vec<Stmt> {
        let mut out: Vec<Stmt> = Vec::new();
        // the planes the declarations draw in, and then what the calls are handed or read
        for handed in [false, true] {
            self.mint(levels, &[], handed, v, scope, &mut minted, &mut out, refused);
        }
        for st in levels[0] {
            let st = self.read_through(st, levels, v, scope, &minted, refused);
            out.push(st);
        }
        out
    }

    /// The twins the statements of `levels[0]` are read through, those of a block's in it too
    /// where the plane is named by none of the block's own names (`locals`): of the planes their
    /// blocks draw in, or, `handed`, of what their calls and planes are made of.
    #[allow(clippy::too_many_arguments)]
    fn mint(&mut self, levels: &[&[Stmt]], locals: &[String], handed: bool, v: &Valued,
            scope: &Scope, minted: &mut Minted, out: &mut Vec<Stmt>, refused: &[StmtId]) {
        for st in levels[0] {
            if let StmtKind::Block(b) = &st.kind {
                let mut locals = locals.to_vec();
                locals.extend(own_names(b));
                let inner: Vec<&[Stmt]> = std::iter::once(b.body.as_slice())
                    .chain(levels.iter().copied()).collect();
                self.mint(&inner, &locals, handed, v, scope, minted, out, refused);
            }
            // a ring stands where what it turns does, its centre read there with it
            let Some(stood) = stood(st, v) else { continue };
            let path = path_of(stood);
            let frames: Vec<&Ref> = path.iter().filter(|r| v.is(r)).collect();
            if refused.contains(&host_of(st, levels[0]).id) {
                continue;
            }
            let train = v.train(stood);
            let around = Around { levels, v, scope };
            let mut planes: Vec<(Ref, usize)> = Vec::new();
            if let StmtKind::Block(b) = &st.kind {
                planes.extend(b.about.as_ref().filter(|_| handed)
                    .and_then(|r| self.handed_centre(r, &around)).filter(is_origin));
            } else if !handed {
                if matches!(&st.kind, StmtKind::Decl(d) if d.kind != crate::model::EntKind::Frame)
                    || matches!(&st.kind, StmtKind::Instance(_)) {
                    planes.extend(drawn_plane(&path, v).map(|p| (p.clone(), segments(p).len())));
                }
            } else {
                planes = self.handed_planes(st, &around);
            }
            for (plane, n) in planes {
                let p = segments(&plane)[..n].to_vec();
                // a block's own name, or an index in it, is read where the block is walked
                let indexed = p.iter().any(|s| s.starts_with('['));
                if !locals.is_empty() && (locals.contains(&p[0]) || indexed) {
                    continue;
                }
                let mut source = plane.clone();
                source.path.truncate(n - 1);
                let home = self.carried_by(&p[0], &train, &around);
                for k in home + 1..=train.len() {
                    if let Some(name) = minted.twin(&train[..k], &p) {
                        source = Ref::dotted(name, plane.span);
                        continue;
                    }
                    let name = match k {
                        1 => format!("#in{}", plane.span.lo),
                        _ => format!("#in{}_{k}", plane.span.lo),
                    };
                    self.mint_one(st, &mut source, frames[k - 1], &name, scope, out);
                    minted.twins.push(Twin { frames: train[..k].to_vec(), plane: p.clone(), name });
                }
            }
            // and the world as the train carries it, for a body that reads its datums itself
            if handed && minted.world(&train).is_none() && self.reads_world(st, &around) {
                let at = st.span;
                let mut source = Ref::dotted("std.top", at);
                for k in 1..=train.len() {
                    let name = keys::carried_world(at.lo, k);
                    self.mint_one(st, &mut source, frames[k - 1], &name, scope, out);
                    minted.worlds.push((train[..k].to_vec(), name));
                }
            }
        }
    }

    /// The twin `name` of `source` drawn in `frame`, into `out`, and `source` made it.
    fn mint_one(&mut self, st: &Stmt, source: &mut Ref, frame: &Ref, name: &str, scope: &Scope,
                out: &mut Vec<Stmt>) {
        let prefix = scope.prefix();
        out.push(twin_stmt(st, source, frame, source.span, name));
        // what the source calls it, for a diagnostic to say (`std.top in carrier`)
        let said = match self.carried_planes.get(&format!("{prefix}{}", source.root.text)) {
            Some(outer) => format!("({outer}) in {}", ref_text(frame)),
            None => format!("{} in {}", ref_text(source), ref_text(frame)),
        };
        self.carried_planes.insert(format!("{prefix}{name}"), said);
        *source = Ref::dotted(name, source.span);
    }

    /// A statement of `levels[0]` as it is walked: one drawn in a valued frame drawn in its twins.
    fn read_through(&mut self, st: &Stmt, levels: &[&[Stmt]], v: &Valued, scope: &Scope,
                    minted: &Minted, refused: &mut Vec<StmtId>) -> Stmt {
        let whole = st;
        let mut st = st.clone();
        if let StmtKind::Block(b) = &mut st.kind {
            let inner: Vec<&[Stmt]> = std::iter::once(b.body.as_slice())
                .chain(levels.iter().copied()).collect();
            let body = self.carried_level(&inner, v, scope, minted.clone(), refused);
            if let Some(j) = &mut b.joint {
                for s in &mut j.stmts {
                    *s = self.read_through(s, levels, v, scope, minted, refused);
                }
            }
            b.body = body;
            let train = stood(whole, v).map(|s| v.train(s)).unwrap_or_default();
            if let Some(r) = b.about.as_mut().filter(|_| !train.is_empty()) {
                let centre = self.handed_centre(r, &Around { levels, v, scope });
                if centre.as_ref().is_some_and(|c| !is_origin(c)) {
                    // a ring's axis is held where it stands, and one a value carries is not
                    let m = format!("turns its copies about `{0}`, in the block of `{1}`, which \
                                     has a value: a value carries what is drawn in its block and \
                                     not yet a `ring`'s axis — turn them about a point drawn in \
                                     a plane there, or outside the block", ref_text(r),
                                    train.last().map(|f| f.join(".")).unwrap_or_default());
                    self.once(Code::E080, r.span, format!("this `ring` {m}"));
                } else if let Some((settled, n)) = centre {
                    let plane = segments(&settled)[..n].to_vec();
                    if let Some(twin) = minted.twin(&train, &plane) {
                        *r = settled;
                        carry(r, &plane, twin);
                    }
                }
            }
            return st;
        }
        let frames = v.train(&st);
        if frames.is_empty() {
            return st;
        }
        let around = Around { levels, v, scope };
        if !refused.contains(&host_of(&st, levels[0]).id) {
            if let Err(m) = self.hand_on(&mut st, &around, &mut |r, n| {
                let plane = &segments(r)[..n].to_vec();
                if let Some(twin) = minted.twin(&frames, plane) {
                    carry(r, plane, twin);
                }
            }) {
                self.misdrawn(&st, levels[0], &m, refused);
            }
        }
        let read = |r: &mut Ref| {
            for t in minted.twins.iter().filter(|t| t.frames == frames) {
                carry(r, &t.plane, &t.name);
            }
        };
        let gone = |r: &Ref| frames.contains(&segments(r));
        let reads_world = self.reads_world(&st, &around);
        match &mut st.kind {
            // a frame ridden in the block rides on its valued frames no more
            StmtKind::Decl(d) if d.kind == crate::model::EntKind::Frame => {
                if d.carried.is_none() {
                    d.membership.leave(gone);
                }
            }
            StmtKind::Decl(d) => {
                drawn_in_twin(&mut d.membership, &gone, &read);
                for kid in d.children.iter_mut().flatten() {
                    kid.refs_mut().into_iter().for_each(read);
                }
            }
            StmtKind::Instance(i) => {
                drawn_in_twin(&mut i.membership, &gone, &read);
                for a in &mut i.args {
                    if let InstVal::Ref(r) = &mut a.value {
                        read(r);
                    }
                }
                if let Some(world) = minted.world(&frames).filter(|_| reads_world) {
                    i.membership.stands_mut().push(Ref::dotted(world, i.name.span));
                }
            }
            StmtKind::Relation(r) => {
                r.within.retain(|w| !gone(w));
                if let Some(w) = r.form.written_mut() {
                    super::words::refs_mut(w).into_iter().for_each(read);
                }
            }
            _ => {}
        }
        st
    }

    /// `st` of `body` refused, `m` what is wrong of it: said of the statement the author wrote and
    /// at it, once for a statement (`refused`) and once for a body walked more than once.
    fn misdrawn(&mut self, st: &Stmt, body: &[Stmt], m: &str, refused: &mut Vec<StmtId>) {
        let host = host_of(st, body);
        if refused.contains(&host.id) {
            return;
        }
        refused.push(host.id);
        // a host in a plane of its own is not what is misdrawn: what it writes in place is
        let placed = |s: &Stmt| path_of(s).iter().map(segments).collect::<Vec<_>>();
        let apart = host.id != st.id && !placed(host).is_empty() && placed(host) != placed(st);
        let (said, at) = match name_written(host) {
            Some(n) if apart => (format!("{}, written in `{n}`,", stmt_said(st)), st.span),
            Some(n) => (format!("`{n}`"), host.span),
            None => (stmt_said(st), st.span),
        };
        self.once(Code::E080, at, format!("{said} {m}"));
    }
}

/// A membership drawn in its plane's twin: the valued frames `gone` says of taken out of its path
/// — what it draws stands where their values put it, and rides on them no more; where one was its
/// plane, the innermost of the frames it rides on takes its place — and the frames left read
/// through `read`.
fn drawn_in_twin(m: &mut crate::syntax::Membership, gone: &impl Fn(&Ref) -> bool,
                 read: &impl Fn(&mut Ref)) {
    m.leave(gone);
    if let Some(p) = m.plane_mut() {
        read(p);
    }
    m.rides_mut().iter_mut().for_each(read);
}

/// The twin of `plane` drawn in `frame`, `#in12 := plane in frame`, made by `st` — `plane` the
/// plane the block names, or its twin in the frames further out — at the plane's span `at`.
fn twin_stmt(st: &Stmt, plane: &Ref, frame: &Ref, at: Span, name: &str) -> Stmt {
    let word = Name { text: crate::syntax::DRAWN_IN.into(), span: at };
    let args = vec![OpArg::Named(word.clone(), crate::syntax::Arg::Ref(frame.clone()))];
    let named = crate::syntax::DeclName::Written(Name { text: name.into(), span: at });
    let decl = Decl {
        kind: crate::model::EntKind::Frame,
        seed: vec![0.0; 3],
        seed_text: vec![None; 3],
        carried: Some(crate::syntax::CarriedFrame { source: plane.clone(), word, args }),
        ..Decl::point(named, [0.0; 2], None)
    };
    Stmt { id: st.id, kind: StmtKind::Decl(decl), span: at,
           chained: crate::syntax::Chained::No }
}

/// The statement of `body` whose text holds `st`, itself where it stands on its own: `b :=
/// solid(…)` of the call it writes in place (`Chained::InPlace`).
fn host_of<'s>(st: &'s Stmt, body: &'s [Stmt]) -> &'s Stmt {
    let mut at = st;
    while let Chained::InPlace(id) = at.chained {
        match body.iter().find(|s| s.id == id) {
            Some(host) => at = host,
            None => break,
        }
    }
    at
}

/// The name the source gives what a statement makes, a quantifier's point (`q#q0`) by its own;
/// none where its key is the parser's (`#i331`).
fn name_written(st: &Stmt) -> Option<&str> {
    let key = match &st.kind {
        StmtKind::Decl(d) => d.name.shown()?,
        k => k.bound_name()?,
    };
    let name = crate::syntax::bound_name(&key.text).unwrap_or(&key.text);
    (!crate::syntax::hidden(name)).then_some(name)
}

/// What a refusal calls a statement: its name, or where it has none what it is — the call as it
/// is written (`std.solids.Prism(…)`), or its kind (`a line`).
fn stmt_said(st: &Stmt) -> String {
    match (name_written(st), &st.kind) {
        (Some(n), _) => format!("`{n}`"),
        (None, StmtKind::Decl(d)) => d.kind.a(),
        (None, StmtKind::Instance(i)) => format!("`{}(…)`", i.component.text),
        (None, _) => "a relation".into(),
    }
}
