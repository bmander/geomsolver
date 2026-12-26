//! **A body is a set of statements (P2, #61 §3), and what builds it goes from first to last.**
//! A declaration may read one written under it — a line starts where a later line ends, a face is
//! cut by a later face, a traced point is seeded at a later point — so the declarations a build
//! needs made first are brought before what reads them, and nothing else moves: a document whose
//! declarations each read what is above them is built exactly as written.

use std::collections::BTreeMap;

use crate::ir::{Decl, Kid, Operation as StmtKind, Statement as Stmt};
use crate::model::{EntKind, Field};
use crate::syntax::{Arg, CurveSpec, CurveTarget, OpArg, Ref, Seg};

/// Which declarations a build needs made before one that reads them.
#[derive(Clone, Copy)]
pub(super) enum Needs<'a> {
    /// The drawing's, which is built kind by kind (`elaborate::geometry`): a name is known before
    /// anything is made, so only a part *minted* with a declaration of the reader's own kind
    /// waits for it (`resolve::follow_building`) — and, of the kinds evaluated rather than drawn,
    /// the declaration itself.  With what each instance is written over, which a curve of one
    /// reads.
    Drawing(&'a [crate::flatten::InstanceInfo]),
    /// A traced component's, whose names are bound as they are lowered: everything read.
    Traced,
}

/// `body`, each declaration after those it needs; statements that need no other keep their
/// places, and of declarations that need each other the build refuses whichever it reaches first.
pub(super) fn ordered(body: Vec<Stmt>, needs: Needs) -> Vec<Stmt> {
    let mut at: BTreeMap<&str, usize> = BTreeMap::new();
    for (i, st) in body.iter().enumerate() {
        if let Some(name) = named(st) {
            at.entry(name).or_insert(i); // the first of two, as `names` resolves them
        }
    }
    let mut shapes: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
    for (i, st) in body.iter().enumerate() {
        for r in operands(st) {
            // the point itself, or what the set's body draws from it: a cone's line to it
            let drawn = at.get(r.root.text.as_str()).and_then(|&j| match &body[j].kind {
                // (and not the envelope or the meshing, whose own hidden point it is)
                StmtKind::Decl(d) if !matches!(d.kind, EntKind::Envelope | EntKind::Meshing) => {
                    d.children.iter().flatten().filter_map(Kid::as_ref)
                        .find(|k| crate::flatten::is_probe(&k.root.text))
                }
                _ => None,
            });
            let probe = Some(r).filter(|r| crate::flatten::is_probe(&r.root.text)).or(drawn);
            if let Some(p) = probe {
                shapes.entry(flank(&p.root.text)).or_default().push(i);
            }
        }
    }
    let mut contacts: BTreeMap<(&str, &str), Vec<usize>> = BTreeMap::new();
    for (i, st) in body.iter().enumerate() {
        if let StmtKind::Relation(r) = &st.kind {
            let Some(w) = r.form.written().filter(|w| w.word.text == "coincident") else { continue };
            if let [p, on] = &w.ops[..] {
                contacts.entry((&p.root.text, &on.root.text)).or_default().push(i);
                contacts.entry((&on.root.text, &p.root.text)).or_default().push(i);
            }
        }
    }
    let read = Reading { body: &body, at: &at, shapes, contacts, needs };
    let above: Vec<Vec<usize>> = (0..body.len()).map(|i| read.needed(i)).collect();
    // nothing reads what is under it, as almost every document is written
    if above.iter().enumerate().all(|(i, js)| js.iter().all(|&j| j < i)) {
        return body;
    }
    let mut order: Vec<usize> = Vec::with_capacity(body.len());
    let mut met = vec![false; body.len()];
    // each statement in turn, what it needs first: a walk of its own stack, the depth of a
    // document's chain of reads being the document's
    for start in 0..body.len() {
        if met[start] {
            continue;
        }
        met[start] = true;
        let mut stack = vec![(start, 0)];
        while let Some((i, k)) = stack.last_mut() {
            match above[*i].get(*k) {
                Some(&j) => {
                    *k += 1;
                    if !std::mem::replace(&mut met[j], true) {
                        stack.push((j, 0));
                    }
                }
                None => {
                    order.push(*i);
                    stack.pop();
                }
            }
        }
    }
    let mut body: Vec<Option<Stmt>> = body.into_iter().map(Some).collect();
    order.into_iter().filter_map(|i| body[i].take()).collect()
}

/// The name a statement declares, by its key.
fn named(st: &Stmt) -> Option<&str> {
    match &st.kind {
        StmtKind::Decl(d) => Some(&d.name.key().text),
        StmtKind::Chain(c) => Some(&c.name.key().text),
        _ => None,
    }
}

/// Whether a kind is built whole as its statement is reached, so one it reads stands above it.
fn whole(kind: EntKind) -> bool {
    kind == EntKind::Curve || kind.spatial()
}

/// The envelope or meshing whose flank a hidden point is of (`{flank}#probe`,
/// `{contact}#first#probe`).
fn flank(probe: &str) -> &str {
    let of = probe.strip_suffix("#probe").unwrap_or(probe);
    of.strip_suffix("#first").or_else(|| of.strip_suffix("#second")).unwrap_or(of)
}

/// What a relation is stated of.
fn operands(st: &Stmt) -> impl Iterator<Item = &Ref> {
    let written = match &st.kind {
        StmtKind::Relation(r) => r.form.written(),
        _ => None,
    };
    written.into_iter().flat_map(|w| &w.ops)
}

/// Whether a contact pins the formal `over` of what it is on.
fn pins(st: &Stmt, over: &str) -> bool {
    let StmtKind::Relation(r) = &st.kind else { return false };
    r.form.written().is_some_and(|w| w.args.iter().any(|a| {
        matches!(a, OpArg::Slot { key, .. } if key.text == over)
    }))
}

struct Reading<'a> {
    body: &'a [Stmt],
    at: &'a BTreeMap<&'a str, usize>,
    /// The relations that state a flank's shape at its hidden point, by the flank's name (#283).
    shapes: BTreeMap<&'a str, Vec<usize>>,
    /// The incidences, by what each puts on what: what reads a curve or a surface `at:` a point
    /// reads the place its contact owns there.
    contacts: BTreeMap<(&'a str, &'a str), Vec<usize>>,
    needs: Needs<'a>,
}

impl<'a> Reading<'a> {
    /// The statements statement `i` needs built before it.
    fn needed(&self, i: usize) -> Vec<usize> {
        let mut refs: Vec<&Ref> = Vec::new();
        let kind = match &self.body[i].kind {
            StmtKind::Decl(d) => {
                built(d, &mut refs);
                // the drawing's seeds are settled once every declaration has one of its own
                if matches!(self.needs, Needs::Traced) {
                    seeded(d, &mut refs);
                }
                d.kind
            }
            StmtKind::Chain(c) => {
                refs.extend(&c.links);
                EntKind::Face
            }
            // held to an envelope or a meshing, whose set has said what surface it is
            StmtKind::Relation(_) => {
                let shapes = operands(&self.body[i]).flat_map(|r| self.shaped(&r.root.text));
                return shapes.chain(self.placed(&self.body[i])).filter(|&j| j != i).collect();
            }
            _ => return Vec::new(),
        };
        let mut found: Vec<usize> = match self.needs {
            Needs::Traced => refs.iter().filter_map(|r| self.of(&r.root.text)).collect(),
            Needs::Drawing(_) => refs.iter().filter_map(|r| self.minted(kind, r)).collect(),
        };
        if let StmtKind::Decl(d) = &self.body[i].kind {
            match self.needs {
                // a seed's text reads geometry by its absolute name
                Needs::Traced => {
                    found.extend(d.seed_names.iter().filter_map(|(_, abs)| self.of(abs)));
                }
                Needs::Drawing(insts) => {
                    if let Some(of) = d.curve.as_ref().and_then(|c| c.of.as_ref()) {
                        let over = insts.iter().find(|x| x.prefix == of.instance);
                        found.extend(over.into_iter().flat_map(|x| &x.ents)
                            .filter_map(|(_, given)| self.of(given.as_deref()?))
                            .filter(|&j| self.kind(j) == Some(EntKind::Curve)));
                    }
                }
            }
        }
        found.retain(|&j| j != i);
        found
    }

    /// The relations that say what surface an envelope or a meshing is of, its flanks' included.
    fn shaped(&self, name: &str) -> Vec<usize> {
        let Some(j) = self.of(name) else { return Vec::new() };
        let StmtKind::Decl(d) = &self.body[j].kind else { return Vec::new() };
        if !matches!(d.kind, EntKind::Envelope | EntKind::Meshing) {
            return Vec::new();
        }
        let mut found = self.shapes.get(name).cloned().unwrap_or_default();
        if d.kind == EntKind::Meshing {
            let flanks = d.children.iter().flatten().filter_map(Kid::as_ref);
            for f in flanks.filter(|f| f.root.text != name) {
                found.extend(self.shapes.get(f.root.text.as_str()).into_iter().flatten());
            }
        }
        found
    }

    /// The contacts a relation's `at:` point is held by, on what the relation is stated of, and
    /// those whose slot a rate runs over.
    fn placed(&self, st: &Stmt) -> Vec<usize> {
        let StmtKind::Relation(r) = &st.kind else { return Vec::new() };
        let Some(w) = r.form.written() else { return Vec::new() };
        let at = w.args.iter().filter_map(|a| match a {
            OpArg::Named(key, Arg::Ref(p)) if key.text == "at" => Some(p),
            _ => None,
        });
        let mut found: Vec<usize> = at.flat_map(|p| w.ops.iter().filter_map(|on| {
            self.contacts.get(&(p.root.text.as_str(), on.root.text.as_str()))
        })).flatten().copied().collect();
        // a rate over the slot of the contact its point is held by (`p coincident(t == 0) g`)
        for rate in &w.rates {
            let Some(p) = super::curves::rated_ref(w, rate.op) else { continue };
            let of = self.contacts.range((p.root.text.as_str(), "")..)
                .take_while(|((q, _), _)| *q == p.root.text).flat_map(|(_, js)| js);
            found.extend(of.filter(|&&j| pins(&self.body[j], &rate.over.text)));
        }
        found
    }

    fn of(&self, name: &str) -> Option<usize> {
        self.at.get(name).copied()
    }

    fn kind(&self, i: usize) -> Option<EntKind> {
        match &self.body[i].kind {
            StmtKind::Decl(d) => Some(d.kind),
            StmtKind::Chain(_) => Some(EntKind::Face),
            _ => None,
        }
    }

    /// The declaration of `kind`'s own that `r` reads a part minted with, followed through the
    /// parts declarations name as `resolve::follow_building` follows it — or, of a kind built
    /// whole, the one it names.
    fn minted(&self, kind: EntKind, r: &Ref) -> Option<usize> {
        let mut name = r.root.text.as_str();
        let mut path: Vec<&Seg> = r.path.iter().collect();
        // (a declaration naming its parts in a circle is refused where it is built)
        for _ in 0..64 {
            let j = self.of(name)?;
            let here = self.kind(j)?;
            if whole(kind) {
                return (here == kind).then_some(j);
            }
            let (Some(Seg::Field(f)), StmtKind::Decl(d)) = (path.first(), &self.body[j].kind)
            else { return None };
            match slot(d, &f.text) {
                Some(part) => {
                    name = part.root.text.as_str();
                    path = part.path.iter().chain(path[1..].iter().copied()).collect();
                }
                // a plane's origin is counted with the points, before any plane is made
                None if here == EntKind::Frame && f.text == "origin" => return None,
                None => return (here == kind).then_some(j),
            }
        }
        None
    }
}

/// What the child slot `f` of a declaration names, where it names one thing.
fn slot<'d>(d: &'d Decl, f: &str) -> Option<&'d Ref> {
    let children = d.kind.fields().iter().filter(|(_, k)| *k != Field::Scalar);
    let k = children.into_iter().position(|(n, k)| *k == Field::Child && *n == f)?;
    match d.children.get(k).map(Vec::as_slice) {
        Some([Kid::Ref(r)]) => Some(r),
        _ => None,
    }
}

/// Every reference a declaration is built from.
fn built<'d>(d: &'d Decl, refs: &mut Vec<&'d Ref>) {
    for kid in d.children.iter().flatten() {
        refs.extend(kid.refs());
        if let Kid::Face { decl, .. } = kid {
            built(decl, refs);
        }
    }
    refs.extend(d.sweep.iter().flat_map(|s| s.references()));
    refs.extend(&d.seen_from);
    if let Some(CurveSpec { target: CurveTarget::Drawn(r), .. }) = &d.curve {
        refs.push(r);
    }
}

/// Every reference a declaration is seeded from, and the plane it is drawn in.
fn seeded<'d>(d: &'d Decl, refs: &mut Vec<&'d Ref>) {
    refs.extend(d.membership.plane());
    refs.extend(d.seed_at.iter().flat_map(|at| {
        std::iter::once(&at.what).chain(&at.toward).chain(&at.along)
    }));
    for kid in d.children.iter().flatten() {
        if let Kid::Hint(s) = kid {
            refs.extend(s.dir.iter().flat_map(|d| d.refs()));
        }
    }
}
