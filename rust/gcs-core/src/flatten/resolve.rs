//! Alias resolution, private-member access and final reference rewriting.

use super::*;
use crate::model::EntKind;
use crate::program::NORMAL;
use crate::program::public_path;
use crate::syntax::{Kid, Member};
use std::borrow::Cow;
use std::cell::RefCell;

/// The geometry a kept seed text reads, renamed to the absolute names the sheet resolves — the
/// same `lookup` every reference goes through, so a formal reads as the actual it aliases and a
/// name inside a block's copy reads as that copy's.  The scalar (`x`, `y`, `r`, `b`) stays on the
/// end, since it is the build's question and not a name.
fn rescope_seeds(k: &mut StmtKind, sc: &Scope, look: Lookup, bad: &mut Vec<(Code, Span, String)>) {
    let StmtKind::Decl(d) = k else { return };
    let mut names: BTreeMap<String, String> = BTreeMap::new();
    for i in 0..d.seed_text.len() {
        let span = d.seed_spans.get(i).copied().unwrap_or_default();
        if let Some(t) = d.seed_text[i].as_deref() {
            rescope_text(t, span, sc, look, &mut names, bad);
        }
    }
    for kid in d.children.iter().flatten() {
        if let crate::syntax::Kid::Hint(ks) = kid {
            for i in 0..3 {
                if let Some(t) = ks.text[i].as_deref() {
                    rescope_text(t, ks.spans[i], sc, look, &mut names, bad);
                }
            }
            if let Some((t, span)) = ks.dir.as_ref().and_then(|d| d.turn.as_ref()) {
                rescope_text(t, *span, sc, look, &mut names, bad);
            }
        }
    }
    // a place's numbers are texts over the same names — `atan2(k2.center.y - k1.center.y, …)`
    for (t, span) in d.seed_at.iter().flat_map(|a| a.texts()) {
        rescope_text(t, *span, sc, look, &mut names, bad);
    }
    d.seed_names = names.into_iter().collect();
}

/// One kept seed text — see `rescope_seeds`: each dotted name in it, resolved.
fn rescope_text(
    t: &str,
    span: Span,
    sc: &Scope,
    look: Lookup,
    names: &mut BTreeMap<String, String>,
    bad: &mut Vec<(Code, Span, String)>,
) {
    let Ok(p) = expr::parse_in(t, look.units) else { return };
    for dep in p.body.deps() {
        if names.contains_key(&dep) {
            continue;
        }
        let mut segs: Vec<&str> = dep.split('.').collect();
        if segs.len() < 2 {
            continue;
        }
        let scalar = segs.pop().unwrap_or_default();
        match resolve_dotted(&segs, span, sc, look) {
            Ok((abs, rest)) => {
                let full = std::iter::once(abs).chain(rest).collect::<Vec<_>>().join(".");
                names.insert(dep.clone(), format!("{full}.{scalar}"));
            }
            Err((code, why)) => bad.push((code, span, why)),
        }
    }
}

/// A dotted name an expression reads (`gen_g`, `k.center`), resolved as the reference it spells
/// by the same `lookup` every reference goes through: the absolute name of what it denotes and
/// the fields past it, or the words for why nothing is.
fn resolve_dotted(segs: &[&str], span: Span, sc: &Scope, look: Lookup)
    -> Result<(String, Vec<String>), (Code, String)> {
    let r = Ref {
        root: Name { text: segs[0].to_string(), span },
        path: segs[1..].iter().map(|f| Seg::Field(Name::new(*f))).collect(),
        span,
    };
    look.find(&r, sc).ok_or_else(|| look.missing(&r, sc))
}

/// Which copy an index written `text` picks: a whole number with no unit, read in the scope.
fn index(text: &str, sc: &Scope, units: Units) -> Option<usize> {
    match super::values::value_dim(text, &*sc.vals, units) {
        Ok((v, dim)) if dim.is_scalar() && v.is_finite() && v >= 0.0 && v.round() == v => Some(v as usize),
        _ => None,
    }
}

/// The absolute name `name` has inside the copy `ks` of whichever block declares it: an index of
/// each block it stands in, the outermost first (`hole[0][1]`, [0.322]).
///
/// A block's copies are named `<enclosing>#<statement-id>.<k>.`, so this is a search for that
/// shape among the names the walk has already collected: for each scope the reference can see,
/// every block there that declares `name`, at the copy asked for.  Two blocks in one scope
/// declaring the same name make the index ambiguous, and an ambiguous name resolves to nothing
/// rather than to whichever came first; a name whose blocks are more or fewer than `ks` is none
/// (`vocab::misindexed` says so).
fn copy_of(name: &str, ks: &[usize], sc: &Scope, names: &BTreeSet<String>) -> Option<String> {
    let mut found: Option<String> = None;
    for p in &sc.prefixes {
        let from = format!("{p}#");
        for abs in names.range(from.clone()..).take_while(|n| n.starts_with(&from)) {
            let Some((copies, leaf)) = copies_in(&abs[p.len()..]) else { continue };
            // the copy's own declaration, or an *instance* the copy holds — `cyl[0].small` is
            // a point of copy 0's `cyl`, whose absolute prefix is what the rest is read under
            let is_inst = leaf.starts_with(name) && leaf[name.len()..].starts_with('.');
            if (leaf != name && !is_inst) || copies != ks {
                continue;
            }
            let copy = &abs[..abs.len() - leaf.len() + name.len()];
            if found.as_deref().is_some_and(|f| f != copy) {
                return None; // two blocks here declare it: say nothing rather than guess
            }
            found = Some(copy.to_string());
        }
        if found.is_some() {
            return found;
        }
    }
    found
}

/// The copies a key begins in, `#<id>.<j>.` of each block the outermost first, and the name past
/// them.  A word's application (`#<id>.u<n>.`) is read as a copy where it stands alone, as it is
/// named (`vocab::public_path`); what one makes within a block's copy is the word's own.
pub(super) fn copies_in(key: &str) -> Option<(Vec<usize>, &str)> {
    let (mut copies, mut rest) = (Vec::new(), key);
    while rest.starts_with('#') {
        let (_id, past) = rest.split_once('.')?;
        let (j, past) = past.split_once('.')?;
        rest = past;
        match crate::vocab::application_of(j) {
            Some(n) if copies.is_empty() && !rest.starts_with('#') => copies.push(n.parse().ok()?),
            Some(_) => return None,
            None => copies.push(j.parse().ok()?),
        }
    }
    Some((copies, rest))
}

/// A reference's dotted segments, its indices kept and a member left out (#188): what
/// `Lookup::raw` reads (`valued::segments` stops at the first that is no field).
pub(super) fn read_segments(r: &Ref) -> Vec<String> {
    let mut segs: Vec<String> = vec![r.root.text.clone()];
    for s in &r.path {
        match s {
            Seg::Field(f) => segs.push(f.text.clone()),
            Seg::Index(t) => segs.push(t.clone()),
            Seg::Opposite => segs.push(crate::syntax::OPPOSITE.to_string()),
            Seg::Member(_) | Seg::Faces(..) => {}
        }
    }
    segs
}

pub(super) fn under_member(target: &str, member: &str) -> bool {
    target == member || target.strip_prefix(member).is_some_and(|s| s.starts_with('.'))
}

/// What a reference is resolved against: the names declared so far (and which of them are
/// solids'), the aliases resolved (`Walk::alias_table`, or `Lazy`) and the units an index is
/// read in — the one context every reference's lookup reads (`Walk::look`).
#[derive(Clone, Copy)]
pub(super) struct Lookup<'l> {
    pub names: &'l BTreeSet<String>,
    pub solids: &'l BTreeSet<String>,
    pub alias: &'l dyn Aliases,
    pub units: Units,
    pub standard: &'l Datums,
}

/// What a lookup reads an alias from: the absolute name the alias under `key` stands for.  The
/// walk's whole table (`Walk::alias_table`), or the keys a lookup asks for, each worked out as
/// the table works it out (`Lazy`).
pub(super) trait Aliases {
    fn alias(&self, key: &str) -> Option<Cow<'_, str>>;
}

impl Aliases for BTreeMap<String, String> {
    fn alias(&self, key: &str) -> Option<Cow<'_, str>> {
        self.get(key).map(|t| Cow::Borrowed(t.as_str()))
    }
}

/// **The walk's aliases read a key at a time**: what `Walk::alias_table` gives each key a lookup
/// asks for, worked out for those keys alone.  A `when` asks of two or three names (`a != b`,
/// `c in B`), and a body rounded all over has made thousands of aliases by its last copies, every
/// one of which the table resolves again: a table per `when` was most of the elaboration of
/// `rounds/bores.sv`.  An entry reads as the table's first pass reads it — against the names and
/// the entries made before it, a key's last entry that resolves standing — and is then followed
/// where it lands, as the table's closure follows it (`Walk::reading`, `Walk::moved`: one rule
/// for both).
pub(super) struct Lazy<'w, 'a> {
    walk: &'w Walk<'a>,
    /// Each entry's first-pass reading, by its index in `Walk::aliases`, once read.
    first: RefCell<BTreeMap<usize, Option<String>>>,
    /// How many entries are being read, each asked for by the one before it.
    within: std::cell::Cell<usize>,
}

/// How many entries `Lazy` follows one within another before it reads what is left in order.
const FOLLOWED: usize = 64;

/// The first pass as it stands on reaching entry `before`: the entries made before it.
struct Before<'l, 'w, 'a> {
    lazy: &'l Lazy<'w, 'a>,
    before: usize,
}

impl Aliases for Before<'_, '_, '_> {
    fn alias(&self, key: &str) -> Option<Cow<'_, str>> {
        self.lazy.first_before(key, self.before).map(Cow::Owned)
    }
}

impl Aliases for Lazy<'_, '_> {
    fn alias(&self, key: &str) -> Option<Cow<'_, str>> {
        self.close(key).map(Cow::Owned)
    }
}

impl<'w, 'a> Lazy<'w, 'a> {
    pub(super) fn new(walk: &'w Walk<'a>) -> Self {
        walk.index_aliases();
        Lazy { walk, first: RefCell::default(), within: std::cell::Cell::new(0) }
    }

    /// The last of `key`'s entries before entry `before` that the first pass resolves, as it
    /// resolves it.
    fn first_before(&self, key: &str, before: usize) -> Option<String> {
        let keys = self.walk.alias_keys.borrow();
        let entries = keys.1.get(key)?;
        entries[..entries.partition_point(|&j| j < before)].iter().rev().find_map(|&j| self.first(j))
    }

    /// Entry `j` as the first pass reads it: what its reference finds among the names and the
    /// entries before it.  A long chain of them, a set over a set over a set (#1951), is no deeper on
    /// the stack than `FOLLOWED`: an entry reads those before it alone, so all of them are then read
    /// in order, each finding what it asks for read.
    fn first(&self, j: usize) -> Option<String> {
        if let Some(v) = self.first.borrow().get(&j) {
            return v.clone();
        }
        let within = self.within.get();
        self.within.set(within + 1);
        if within == FOLLOWED {
            (0..j).for_each(|k| { self.first(k); });
        }
        let (_, r, sc) = &self.walk.aliases[j];
        let v = self.walk.reading(&Before { lazy: self, before: j }, r, sc);
        self.first.borrow_mut().insert(j, v.clone());
        self.within.set(within);
        v
    }

    /// `key`'s alias as the closure leaves it: its first-pass reading, followed through the
    /// aliases until it lands.
    fn close(&self, key: &str) -> Option<String> {
        let mut v = self.first_before(key, usize::MAX)?;
        let all = Before { lazy: self, before: usize::MAX };
        for _ in 0..MAX_DEPTH {
            let Some(next) = self.walk.moved(&all, &v) else { break };
            v = next;
        }
        Some(v)
    }
}

/// The walk's table of aliases, kept from one reading to the next (`Walk::alias_table_on`).
#[derive(Default)]
pub(super) struct Tabled {
    pub alias: BTreeMap<String, String>,
    /// How many of `Walk::aliases` it has read.
    read: usize,
    /// Those of them that name nothing yet.
    left: Vec<usize>,
    /// The keys standing at no declared name, which one made later may move.
    open: BTreeSet<String>,
}

/// A name and the field path left over, as one dotted name.
pub(super) fn dotted(root: String, rest: Vec<String>) -> String {
    std::iter::once(root).chain(rest).collect::<Vec<_>>().join(".")
}

impl Lookup<'_> {
    /// An alias may denote a child (`f.origin`), including a child of another alias.
    /// Keep the field suffix while resolving its declared root; it is not a second entity.
    pub(super) fn alias_target(&self, target: &str, tail: &[String])
        -> Option<(String, Vec<String>)> {
        let Lookup { names, alias, .. } = *self;
        let mut segs: Vec<String> =
            target.split('.').map(str::to_string).chain(tail.iter().cloned()).collect();
        for _ in 0..MAX_DEPTH {
            let mut replaced = false;
            for take in (1..=segs.len()).rev() {
                let key = segs[..take].join(".");
                if names.contains(&key) || self.standard.given.known(&key) {
                    return Some((key, segs[take..].to_vec()));
                }
                if let Some(next) = alias.alias(&key) {
                    if *next == *key { continue; }
                    let tail = segs[take..].iter().cloned();
                    segs = next.split('.').map(str::to_string).chain(tail).collect();
                    replaced = true;
                    break;
                }
            }
            if !replaced { return None; }
        }
        None
    }

    /// The absolute name a reference denotes, and whatever field path is left over.
    ///
    /// Greedy on the dotted name: `t.lead` is one name if something declared it, and
    /// `c0.center` is the entity `c0` and its field `center`.  Which it is cannot be told from
    /// the spelling, only from what exists — so the longest match that names something wins.
    /// An instance's datums read from outside are its own frame's (`instance_datum`).
    pub(super) fn raw(&self, r: &Ref, sc: &Scope) -> Option<(String, Vec<String>)> {
        // a given body (#993) read by name stands where it is read, and is named there
        // (`flatten::given`); so named already, it is itself
        let given = &self.standard.given;
        if r.root.text.contains('.') && given.known(&r.root.text) {
            return Some((r.root.text.clone(), read_segments(r).split_off(1)));
        }
        let named = self.named(r, sc);
        if named.as_ref().is_some_and(|(abs, rest)| given.lacks(abs, rest)) {
            return None;
        }
        let (abs, rest) = match named {
            // by its own name, in a file that `use`s it — never what a formal was given
            Some((abs, rest)) if !sc.found && given.written(&abs, &self.indexed(r, sc), sc) => {
                (self.stands(abs, r, sc), rest)
            }
            // (one a formal was given at the root is read there)
            Some(found) => {
                given.at_home(&found.0);
                found
            }
            None => {
                let (path, rest) = given.used(&self.indexed(r, sc), sc)
                    .filter(|(path, rest)| !given.lacks(path, rest))?;
                (self.stands(path, r, sc), rest)
            }
        };
        match rest.first().map(String::as_str) {
            Some("std") => self.instance_datum(abs, rest),
            _ => Some((abs, rest)),
        }
    }

    /// **An instance's datum read from outside** (#548): `b.std.D` past instance `b` names the
    /// datum `D` of the frame it stands in, `keys::instance_frame`, as its body reads it — `None`
    /// where it was refused one, its body reading no datum (`Lookup::missing` says so).  Anything
    /// else past `b` is left as it was.
    fn instance_datum(&self, abs: String, rest: Vec<String>) -> Option<(String, Vec<String>)> {
        let frame = super::keys::instance_frame(&abs);
        let datum = rest.get(1).filter(|d| self.names.contains(&format!("std.{d}")));
        match datum {
            // a mirrored instance's are its image's (#578)
            Some(d) if self.standard.frames.contains_key(&frame)
                && self.standard.mirrored.contains(&format!("{abs}.")) => {
                self.standard.read.borrow_mut().insert(frame);
                Some((super::keys::image_datum(&format!("{abs}."), d), rest[2..].to_vec()))
            }
            Some(d) if self.standard.frames.contains_key(&frame) => {
                Some(self.frame_datum(frame, d, rest[2..].to_vec()))
            }
            Some(_) if self.standard.refused.contains_key(&abs) => None,
            _ => Some((abs, rest)),
        }
    }

    /// `r`'s segments, each index part of the one it stands on, as the whole number it comes to in
    /// `sc` where it comes to one: how a file's parts are named, `gearbox`, `bolt[0]`.
    fn indexed(&self, r: &Ref, sc: &Scope) -> Vec<String> {
        let mut segs = vec![r.root.text.clone()];
        for s in &r.path {
            match s {
                Seg::Field(f) => segs.push(f.text.clone()),
                Seg::Index(t) => {
                    let k = index(t, sc, self.units).map_or_else(|| t.clone(), |k| k.to_string());
                    segs.last_mut().expect("a reference has a root").push_str(&format!("[{k}]"));
                }
                Seg::Opposite => segs.push(crate::syntax::OPPOSITE.to_string()),
                Seg::Member(_) | Seg::Faces(..) => {}
            }
        }
        segs
    }

    /// What `r`, an index in it, reads of a file of several solids it is written by the name of
    /// (#1610, `gearbox.bolt[0]`), or `Some(None)` where that file has no such part; `None` where
    /// it is written of something else, a name nearer the read hiding the file's.
    fn given_part(&self, r: &Ref, sc: &Scope) -> Option<Option<(String, Vec<String>)>> {
        if !self.standard.given.any() {
            return None;
        }
        let hidden = sc.prefixes.iter().filter(|p| !p.is_empty()).any(|p| {
            let near = format!("{p}{}", r.root.text);
            self.names.range(near.clone()..).next().is_some_and(|n| under_member(n, &near))
                || self.alias.alias(&near).is_some()
        });
        if hidden {
            return None;
        }
        let given = &self.standard.given;
        let Some((path, rest)) = given.used(&self.indexed(r, sc), sc) else {
            // (loose solids are `box[0]` on, so `box[9]` is no `box` and its rest)
            let root = [r.root.text.clone()];
            return (given.several(&root[0]) && given.used(&root, sc).is_some()).then_some(None);
        };
        if !given.several(&path) {
            return None;
        }
        // an index past the part it names picks nothing: a file's faces have no names
        Some((!rest.iter().any(|s| s.ends_with(']'))).then_some((path, rest)))
    }

    /// `raw`'s reading of the name as written, before an instance's datums are read as its
    /// frame's.
    fn named(&self, r: &Ref, sc: &Scope) -> Option<(String, Vec<String>)> {
        let Lookup { names, alias, .. } = *self;
        // `p[k]` names *which copy* of a repeated statement, so it is resolved before anything
        // else and the rest of the path is read against the copy it picks.  The index may stand
        // on the root or on a dotted name — `l.p[1]` is copy 1 of the `p` a block inside the
        // instance `l` declares, which is how a component's repetition is reached from outside
        // (#45.3) — and what stands before it is the *container* the block was walked under,
        // never a field: an index selects a copy of the block a name was declared in, and a
        // field of a copy is still a field, so it comes after.  A copy of a block within a copy
        // is picked by an index of each, `p[0][1]` ([0.322]); an instance a copy holds is a
        // container as any is, of what its own body repeats, `row[0].p[1]` (#1394).
        if r.path.iter().any(|s| matches!(s, Seg::Index(_))) {
            // one of several parts of one name in a file (#1610), which is no copy of a block
            return match self.given_part(r, sc) {
                Some(part) => part,
                None => self.copy(r, sc).or_else(|| self.face_of_copy(r, sc)),
            };
        }

        let mut segs = read_segments(r);
        // `next` and `prev` name the sibling copy, so the rest of the path is read in *its* scope
        let mut prefixes = sc.prefixes.clone();
        if (segs[0] == "next" || segs[0] == "prev") && segs.len() > 1 {
            let c = sc.block.cyc.as_ref()?;
            let k = match segs[0].as_str() {
                "next" => (c.k + 1) % c.n,
                _ => (c.k + c.n - 1) % c.n,
            };
            segs.remove(0);
            prefixes = vec![format!("{}{}.", c.prefix, k)];
        }
        for take in (1..=segs.len()).rev() {
            let cand = segs[..take].join(".");
            let rest: Vec<String> = segs[take..].to_vec();
            for p in &prefixes {
                let abs = format!("{p}{cand}");
                if names.contains(&abs) && !(p.is_empty() && self.unread(&abs, sc)) {
                    return Some((abs, rest));
                }
                if let Some(t) = alias.alias(&abs) {
                    return self.alias_target(&t, &rest);
                }
            }
            if !sc.closed {
                if names.contains(&cand) && !self.unread(&cand, sc) { return Some((cand, rest)); }
                if let Some(t) = alias.alias(&cand) { return self.alias_target(&t, &rest); }
            }
        }
        // a definition's body reads the standard datums of the frame it stands in (#524)
        self.datum(&segs, sc)
    }

    /// Whether `name`, read by name from `sc`, is a standard datum its file does not read: a
    /// module's `use std` makes them, and a file reads them by a `use std` of its own.
    fn unread(&self, name: &str, sc: &Scope) -> bool {
        name.starts_with("std.") && !self.standard.files.is_empty()
            && !self.standard.files.contains(&sc.module)
    }

    /// **A standard datum read in a definition's body** (#524, #542): `std.front` there names
    /// the datum of the frame its instance stands in (`Scope::stands`), where the body's file
    /// says `use std` — the root's, the world's, where the instance stands in no frame, and the
    /// frame's own where it does: `std.x`, `std.y` and `std.z` are its `u`, `v` and `normal`,
    /// and the rest its `FrameDatums`, made under `keys::frame_datums` once a body reads one
    /// (`Datums::read`).  `None` for anything else, and outside a definition's body — a relation
    /// word reads only its operands.
    fn datum(&self, segs: &[String], sc: &Scope) -> Option<(String, Vec<String>)> {
        let stands = sc.stands.as_ref().filter(|_| sc.closed)?;
        if segs.first().map(String::as_str) != Some("std")
            || !self.standard.files.contains(&sc.module) {
            return None;
        }
        let (world, rest) = (2..=segs.len()).rev().find_map(|take| {
            let cand = segs[..take].join(".");
            self.names.contains(&cand).then(|| (cand, segs[take..].to_vec()))
        })?;
        let Some(frame) = self.stood_in(stands, sc) else { return Some((world, rest)) };
        let datum = world.strip_prefix("std.").unwrap_or(&world);
        Some(self.frame_datum(frame, datum, rest))
    }

    /// The frame a body standing at `stands` stands in: the innermost frame among those places,
    /// each read where it was written — `None` for the world.
    pub(super) fn stood_in(&self, stands: &[InPlane], sc: &Scope) -> Option<String> {
        stands.iter().rev().filter(|_| !self.standard.frames.is_empty())
            .find_map(|ip| {
                let at = Scope { stands: None, ..Scope::written_at(ip, sc) };
                self.raw(&ip.plane, &at)
                    .filter(|(abs, rest)| rest.is_empty() && self.frame(abs))
                    .map(|(abs, _)| abs)
            })
    }

    /// Whether `r`, read in `sc` as `abs` and the fields `rest` past it, is one of the standard
    /// datums of the frame the body `sc` is in stands in (#566): `std.…` as written, read as
    /// `datum` reads it.
    pub(super) fn reads_datum(&self, r: &Ref, sc: &Scope, abs: &str, rest: &[String]) -> bool {
        r.root.text == "std"
            && self.datum(&read_segments(r), sc).is_some_and(|(d, past)| d == abs && past == rest)
    }

    /// Frame `frame`'s own datum `datum` and the fields past it (#542): `x`, `y` and `z` its
    /// `u`, `v` and `normal`, and the rest its `FrameDatums`, made once read (`Datums::read`).
    fn frame_datum(&self, frame: String, datum: &str, rest: Vec<String>) -> (String, Vec<String>) {
        let (of, member) = match datum {
            "x" => (frame, Some("u")),
            "y" => (frame, Some("v")),
            "z" => (frame, Some(NORMAL)),
            _ => {
                self.standard.read.borrow_mut().insert(frame.clone());
                let made = super::keys::frame_datums(&frame);
                match datum {
                    "back" => (format!("{made}behind"), Some(NORMAL)),
                    _ => (format!("{made}{datum}"), None),
                }
            }
        };
        (of, member.map(str::to_string).into_iter().chain(rest).collect())
    }

    /// Whether `abs` names a frame (`Datums::frames`): declared bare, or a reading of one.
    pub(super) fn frame(&self, abs: &str) -> bool {
        let mut at = abs.to_string();
        for _ in 0..MAX_DEPTH {
            match self.standard.frames.get(&at).map(|f| &f.reads) {
                None => return false,
                Some(None) => return true,
                Some(Some((source, sc))) => match self.raw(source, sc) {
                    Some((next, rest)) if rest.is_empty() => at = next,
                    _ => return false,
                },
            }
        }
        false
    }

    /// `raw` for a reference with an index: the copy its last ones pick of the blocks a name was
    /// declared in, and the rest of the path read against that copy.
    fn copy(&self, r: &Ref, sc: &Scope) -> Option<(String, Vec<String>)> {
        let Lookup { names, alias, units, .. } = *self;
        let end = r.path.iter().rposition(|s| matches!(s, Seg::Index(_)))? + 1;
        let at = r.path[..end].iter().rposition(|s| !matches!(s, Seg::Index(_))).map_or(0, |i| i + 1);
        let ks: Vec<usize> = r.path[at..end].iter().map(|s| match s {
            Seg::Index(text) => index(text, sc, units),
            _ => None,
        }).collect::<Option<_>>()?;
        let abs = match at.checked_sub(1).map(|i| &r.path[i]) {
            None => copy_of(&r.root.text, &ks, sc, names)?,
            Some(Seg::Field(leaf)) => {
                // A layout argument may alias an instance whose body contains the repetition.
                // Resolve that container in the caller's scope before selecting its copy.
                let path = r.path[..at - 1].to_vec();
                let container = Ref { root: r.root.clone(), path, span: r.span };
                let (root, rest) = self.raw(&container, sc)?;
                let prefix = std::iter::once(root).chain(rest).collect::<Vec<_>>().join(".");
                let scope = Scope { prefixes: vec![format!("{prefix}.")], ..sc.clone() };
                copy_of(&leaf.text, &ks, &scope, names)?
            }
            Some(_) => return None,
        };
        // a member is no name (#188): the caller keeps it
        let rest: Vec<String> = r.path[end..]
            .iter()
            .filter_map(|s| match s {
                Seg::Field(f) => Some(f.text.clone()),
                Seg::Opposite => Some(crate::syntax::OPPOSITE.to_string()),
                Seg::Index(_) | Seg::Member(_) | Seg::Faces(..) => None,
            })
            .collect();
        // greedy under the copy, as below: `cyl[0].small` is the entity `…cyl.small` and no
        // field, where `p[1].x` is the entity `…p` and its field
        for take in (1..=rest.len()).rev() {
            let cand = format!("{abs}.{}", rest[..take].join("."));
            if names.contains(&cand) {
                return Some((cand, rest[take..].to_vec()));
            }
            if let Some(t) = alias.alias(&cand) {
                return self.alias_target(&t, &rest[take..]);
            }
        }
        // a copy that is another thing by a second name: an image on its mirror ([0.310])
        match alias.alias(&abs) {
            Some(t) => self.alias_target(&t, &rest),
            None => Some((abs, rest)),
        }
    }

    /// What is wrong with a reference to a name made in more blocks than it has indices, or in
    /// fewer (`vocab::misindexed`), its copies listed from the nearest scope that has any.
    fn misindexed(&self, r: &Ref, sc: &Scope) -> Option<String> {
        r.path.iter().position(|s| matches!(s, Seg::Index(_)))?;
        let asked = ref_text(r);
        sc.prefixes.iter().find_map(|p| {
            let made: Vec<String> = self.names.range(p.clone()..)
                .take_while(|n| n.starts_with(p.as_str())).map(|n| public_path(&n[p.len()..])).collect();
            crate::vocab::misindexed(&asked, made.iter().map(String::as_str))
        })
    }

    /// **One copy's faces, past a solid** (`flange.drill[1]`, [0.157]): where an index picks no
    /// copy of a declaration, it is read as part of the segment it stands on, as the faces are
    /// named (`solid::step_through`, `solid::faces::FacePath`) — a reference that, so read,
    /// reaches no solid is none.  The indices before it may each pick a copy still, the solid
    /// itself one of several (`m[0].flange.drill[1]`): as many as do.
    fn face_of_copy(&self, r: &Ref, sc: &Scope) -> Option<(String, Vec<String>)> {
        if self.solids.is_empty() {
            return None;
        }
        let indices = r.path.iter().filter(|s| matches!(s, Seg::Index(_))).count();
        (0..indices).rev().find_map(|copies| self.face_past(r, sc, copies))
    }

    /// `face_of_copy`, the first `copies` indices left to pick a copy each.
    fn face_past(&self, r: &Ref, sc: &Scope, copies: usize) -> Option<(String, Vec<String>)> {
        let mut path: Vec<Seg> = Vec::with_capacity(r.path.len());
        let mut met = 0;
        for s in &r.path {
            let Seg::Index(text) = s else {
                path.push(s.clone());
                continue;
            };
            met += 1;
            if met <= copies {
                path.push(s.clone());
                continue;
            }
            let k = index(text, sc, self.units)?;
            let Some(Seg::Field(f)) = path.last_mut() else { return None };
            f.text = format!("{}[{k}]", f.text);
        }
        let named = Ref { root: r.root.clone(), path, span: r.span };
        self.raw(&named, sc).filter(|(abs, rest)| !rest.is_empty() && (self.solids.contains(abs)
            || self.standard.given.gives(abs)))
    }

    /// **The private member `r` names and may not** (§13.3), where it names one: `private` says who
    /// may name a member, so the reference is judged by each name it goes through, as it is
    /// resolved (`named`, `alias_target`).  Where a name is an alias — a formal, a group's member,
    /// a block's variable — the reader is handed what it stands for, which was judged where that
    /// was written, and answers for the names it reads past it alone — as it does, to begin with,
    /// for those past where it stands: a word's body applied in a private instance reads its
    /// operands there.  So geometry handed on is
    /// read, itself or as a group's member (`{o: o}`), a layout handed on gives its public members
    /// and no private one further inside it, and what a private instance was given is not reached
    /// through its name.
    pub(super) fn private(&self, r: &Ref, sc: &Scope, target: &str) -> Option<String> {
        if sc.found || sc.access.private.is_empty() {
            return None;
        }
        let fields: Vec<&str> = std::iter::once(r.root.text.as_str())
            .chain(r.path.iter().map_while(|seg| match seg {
                Seg::Field(f) => Some(f.text.as_str()),
                _ => None,
            }))
            .collect();
        let mut prefixes = sc.prefixes.clone();
        if !sc.closed {
            prefixes.push(String::new());
        }
        let mut handed: Vec<String> = Vec::new();
        let mut rest = &fields[..];
        for _ in 0..MAX_DEPTH {
            let Some((take, from, to)) = self.handed_at(rest, &prefixes) else { break };
            // past where it stands, or what it was handed last
            let name = format!("{from}{}", rest[..take].join("."));
            if let Some(member) = sc.shut(&name, &[from.trim_end_matches('.').to_string()]) {
                return Some(public_path(member));
            }
            rest = &rest[take..];
            prefixes = vec![format!("{to}.")];
            handed.push(to);
        }
        sc.shut(target, &handed).map(public_path)
    }

    /// The first alias `fields` goes through read from one of `prefixes`, the longest name first:
    /// how many of them name it, the prefix and what it stands for.  `None` where a name declared
    /// comes first, or none is found.
    pub(super) fn handed_at(&self, fields: &[&str], prefixes: &[String]) -> Option<(usize, String, String)> {
        for take in (1..=fields.len()).rev() {
            let name = fields[..take].join(".");
            for p in prefixes {
                let key = format!("{p}{name}");
                if self.names.contains(&key) {
                    return None;
                }
                if let Some(to) = self.alias.alias(&key).filter(|to| **to != *key) {
                    let to = to.into_owned();
                    return Some((take, p.clone(), to));
                }
            }
        }
        None
    }

    /// Whether `r` reads through a name already said to name nothing (`read_through`), its own or
    /// a member of the group it is handed: `o.f`, `o` given `{ f: skin.r }` (#1890).
    pub(super) fn through_said(&self, r: &Ref, sc: &Scope, failed: &BTreeSet<String>) -> bool {
        if read_through(r, sc, failed) {
            return true;
        }
        let fields: Vec<&str> = std::iter::once(r.root.text.as_str())
            .chain(r.path.iter().map_while(|s| match s {
                Seg::Field(f) => Some(f.text.as_str()),
                _ => None,
            })).collect();
        let root = (!sc.closed).then(String::new);
        let prefixes: Vec<String> = sc.prefixes.iter().cloned().chain(root).collect();
        self.handed_at(&fields, &prefixes).is_some_and(|(take, _, mut to)| {
            failed.contains(&to) || fields[take..].iter().any(|f| {
                to = format!("{to}.{f}");
                failed.contains(&to)
            })
        })
    }

    /// `raw`, unless what it finds is a member private to where `r` is read.
    pub(super) fn find(&self, r: &Ref, sc: &Scope) -> Option<(String, Vec<String>)> {
        let found = self.raw(r, sc)?;
        // a group an interface types holds what it declares and nothing past it (§8.1 [0.84])
        if !found.1.is_empty() && sc.typed.contains_key(&found.0) {
            return None;
        }
        (self.private(r, sc, &found.0).is_none() && self.not_given(r, sc).is_none())
            .then_some(found)
    }

    /// Why `find` found nothing for `r`: the code and the words.
    pub(super) fn missing(&self, r: &Ref, sc: &Scope) -> (Code, String) {
        // (turned round, it is what it is of that is not there, #1897 — or is a number)
        if r.is_opposite() {
            let of = r.clone().opposite();
            if super::values::value_dim(&ref_text(&of), &*sc.vals, self.units).is_ok() {
                return (Code::E103, format!("`{}` is a number, and what is wanted here is drawn",
                                            ref_text(r)));
            }
            return self.missing(&of, sc);
        }
        for s in &r.path {
            let Seg::Index(text) = s else { continue };
            match super::values::value_dim(text, &*sc.vals, self.units) {
                Ok((_, dim)) if !dim.is_scalar() => {
                    return (Code::E103, format!("`{}`: an index is a plain number, and `{text}` \
                        is {}", ref_text(r), dim.name()));
                }
                _ => {}
            }
        }
        // an instance's datums read where its body reads none (#548)
        if let Some((target, rest)) = self.named(r, sc) {
            if let Some(def) = self.standard.refused.get(&target)
                .filter(|_| rest.first().map(String::as_str) == Some("std")) {
                return (Code::E111, format!(
                    "`{}` reads the frame of `{}`, and `{def}`'s body reads no standard datum: it \
                     is placed by what it is given, so a relation on its frame would place \
                     nothing — relate what it is given instead", ref_text(r),
                    ref_text(r).split(".std.").next().unwrap_or_default()));
            }
        }
        if let Some((target, rest)) = self.raw(r, sc) {
            if let (Some(shape), Some(member)) = (sc.typed.get(&target), rest.first()) {
                return (Code::E101, super::interfaces::undeclared(&ref_text(r), member, shape));
            }
            if let Some(member) = self.private(r, sc, &target) {
                return (Code::E101, format!("`{}` names `{member}`, which the \
                    language made for a statement and no source reads", ref_text(r)));
            }
            if let Some(why) = self.not_given(r, sc) {
                return (Code::E101, why);
            }
        }
        // `next` and `prev` name a sibling copy, which only a `cycle` has (§12.1)
        let word = r.root.text.as_str();
        if (word == "next" || word == "prev") && !r.path.is_empty() && sc.block.cyc.is_none() {
            return (Code::E020, format!(
                "`{word}` names the {} copy round a `cycle`, and no `cycle` closes the copies here",
                if word == "next" { "next" } else { "previous" }
            ));
        }
        // an element keyword bare where an operand is wanted is a name ([0.239]): how one is made
        let root = &r.root.text;
        let made = match crate::model::EntKind::parse(root) {
            Some(_) => format!("; `{root}` standing alone as an operand is a name: declare one with \
                parentheses, `{root}(…)`, or first, `NAME := {root}`"),
            None => String::new(),
        };
        let short = self.misindexed(r, sc).map_or(String::new(), |m| format!(": {m}"));
        let parts = self.standard.given.beside(&self.indexed(r, sc), sc).map_or(String::new(), |m| format!(": {m}"));
        (Code::E101, format!("no such entity: `{}`{made}{short}{parts}", ref_text(r)))
    }
}

/// A reference a statement or a call's argument makes, resolved: as written, where, and what it
/// came to (the absolute name and the fields after it, joined).  What a `ring` is judged by.
pub(super) struct Seen {
    written: String,
    span: Span,
    abs: String,
}

/// What a reference may resolve to once the walk is done: every name declared and every alias
/// resolved, read in the document's units (`look`), the sets (no entity of the drawing), the
/// solids, and the operands an application found naming nothing (said once already).
#[derive(Clone, Copy)]
struct Known<'k> {
    look: Lookup<'k>,
    sets: &'k BTreeSet<String>,
    /// Every solid declared, by absolute name: what a member `surface` or `body` is read past.
    solids: &'k BTreeSet<String>,
    failed: &'k BTreeSet<String>,
    /// Where a set's body names what is nothing, said there (`SetState::said`).
    said: &'k BTreeSet<Span>,
    /// The sets whose body reads what is not there, said there (`SetState::broken`).
    broken: &'k BTreeSet<String>,
    /// The names bound to what a call or a use wrote (`WordState::arguments`).
    arguments: &'k BTreeSet<String>,
    /// Set where a reference names nothing, said there or elsewhere: the relation is not stated,
    /// so it is not said again.
    unresolved: &'k std::cell::Cell<bool>,
    /// What each reference reading a member `normal` reads it of — see `Expansion::normals`.
    normals: &'k std::cell::RefCell<BTreeSet<String>>,
    /// What each reference reading a frame's member reads it of — see `Expansion::charts`.
    charts: &'k std::cell::RefCell<BTreeSet<String>>,
    /// What each reference reading a joint's member reads it of — see `Expansion::joints`.
    joints: &'k std::cell::RefCell<BTreeSet<String>>,
    /// Where a reference read through a name in `failed` — see `Expansion::quiet`.
    quiet: &'k std::cell::RefCell<BTreeSet<Span>>,
    /// Every material declared, stated or refused, by absolute name: what a solid's `of` may
    /// name (#510 P3).
    materials: &'k BTreeSet<String>,
    /// **What a refused file leaves unmade** (#993 stage 2): a given module whose file the kernel
    /// refused, and every declaration made of one — `Walk::unmade_by_refusal`.  A reference
    /// resolving to one is quiet and its statement is not emitted (`hit`): the refusal is said
    /// once, at the `use`.
    unmade: &'k BTreeSet<String>,
    /// Set where a reference resolved to a name in `unmade`, or read through one in `failed`.
    hit: &'k std::cell::Cell<bool>,
    /// The region probes a statement read (`keys::probe`), where they are asked for: a probe's
    /// relation reading a name in `unmade` leaves the region solid it is the probe of unmade.
    probed: Option<&'k std::cell::RefCell<BTreeSet<String>>>,
    /// The sets of faces a reference may name (#993), and what each reading of one came to.
    faces: &'k super::queries::Read<'k>,
    /// What a sign before a reference may turn round (#1897), and each it turned.
    turned: &'k super::opposites::Turned<'k>,
}

/// The kind of what `rest` reaches from an entity of kind `kind`, or the kind that has no such part
/// and where in `rest` that is.
pub(super) fn past(mut kind: EntKind, rest: &[String]) -> Result<EntKind, (EntKind, usize)> {
    for (at, field) in rest.iter().enumerate() {
        kind = match (kind, field.as_str()) {
            // turned round, it is what it was (#1897)
            (EntKind::Axis | EntKind::Line, crate::syntax::OPPOSITE) => kind,
            (EntKind::Frame, "u" | "v" | "axis" | NORMAL) => EntKind::Axis,
            (k, f) if k.fields().iter().any(|(n, t)| {
                *n == f && matches!(t, crate::model::Field::Child)
            }) => EntKind::Point,
            _ => return Err((kind, at)),
        };
    }
    Ok(kind)
}

/// Whether `rest` past an entity of kind `kind` names a number it has: one it owns, or one a
/// relation measures of it.
pub(super) fn has_number(kind: EntKind, rest: &[String]) -> bool {
    use EntKind as K;
    let owned = |f: &str| kind.members().contains(&f)
        || kind.fields().iter().any(|(n, t)| *n == f && matches!(t, crate::model::Field::Scalar));
    match rest {
        [f] => owned(f) || match f.as_str() {
            "length" => matches!(kind, K::Line | K::Arc | K::Spline | K::Curve),
            "angle" => matches!(kind, K::Line | K::Arc | K::Axis),
            "radius" => matches!(kind, K::Circle | K::Arc),
            crate::constraints::JOINT_VALUE => kind == K::Frame,
            _ => false,
        },
        _ => owned(&rest.join(".")) || matches!(kind, K::Spline | K::Curve),
    }
}

/// Why `name`, which reads `rest` past an entity of kind `kind`, is no number a dimension reads
/// (`Walk::no_dimension`).
pub(super) fn no_number_past(name: &str, kind: EntKind, rest: &[String]) -> (Code, String) {
    match past(kind, rest) {
        Ok(k) => (Code::E103, format!("`{name}` is {}, not a number", k.a())),
        Err((EntKind::Solid, _)) => (Code::E103, format!("`{name}` is no number: what is read past a \
            solid is a face of it")),
        Err((k, at)) if has_number(k, &rest[at..]) => of_the_geometry(name),
        Err(_) => (Code::E101, super::values::undefined(name)),
    }
}

/// Why `name`, a number of the geometry, is none a dimension reads.
fn of_the_geometry(name: &str) -> (Code, String) {
    (Code::E103, format!(
        "`{name}` is a number of the geometry, which only a traced body's dimension reads (§6.5); \
         here state the relation (`equal`, `radius`) or pass a number{}",
        super::values::bearing_read(name)))
}

/// Whether `r` reads a name bound to what a call or a use wrote — a formal, a bound variable —
/// which a ring's representative judges there, as written (#226).
fn through_argument(r: &Ref, sc: &Scope, arguments: &BTreeSet<String>) -> bool {
    sc.prefixes.iter().any(|p| arguments.contains(&format!("{p}{}", r.root.text)))
}

/// Whether `r` reads through a name already said to name nothing (`failed`): its root, or a
/// member past it (`d.far`, an interface's member its call did not give).
fn read_through(r: &Ref, sc: &Scope, failed: &BTreeSet<String>) -> bool {
    let mut name = r.root.text.clone();
    let mut names = vec![name.clone()];
    for seg in &r.path {
        let Seg::Field(f) = seg else { break };
        name = format!("{name}.{}", f.text);
        names.push(name.clone());
    }
    sc.prefixes.iter().any(|p| names.iter().any(|n| failed.contains(&format!("{p}{n}"))))
}

fn rewrite(
    k: &mut StmtKind,
    sc: &Scope,
    known: Known,
    bad: &mut Vec<(Code, Span, String)>,
    seen: &std::cell::RefCell<Vec<Seen>>,
) {
    let Known { look, sets, solids, failed, said, broken, arguments, unresolved, normals, charts,
        joints, quiet, materials, unmade, hit, probed, faces, turned } = known;
    // only a ring's representative is judged by what it reads (E021)
    let judged = sc.block.ring.as_ref().is_some_and(|r| !r.turned);
    // and a relation of an instance declared in it reads its own frame's datums turned (#566)
    let instanced = matches!(k, StmtKind::Relation(_))
        && sc.block.ring.as_ref().is_some_and(|r| sc.in_instance_of(r));
    // a member read already (a set's `ends`, `sets::measured_sets`) is kept; `surface` and
    // `body` past a solid are read here, where no name declared under it is written so (#188)
    let solid = |abs: &str| solids.contains(abs) || look.standard.given.gives(abs);
    let member = |r: &Ref, abs: &str, rest: &mut Vec<String>| -> Option<Seg> {
        let read = r.member().or_else(|| {
            let m = rest.last().and_then(|f| Member::of(f))
                .filter(|m| !m.of_edge() && solid(abs))?;
            rest.pop();
            Some(m)
        });
        read.map(Seg::Member)
    };
    // what stands for a direction, `along: pts`: a set there is none, which the elaborator says,
    // and that alone (#1952)
    let directions: BTreeSet<Span> = match &*k {
        StmtKind::Relation(rel) => rel.form.written().into_iter().flat_map(|w| &w.args)
            .filter_map(|a| match a {
                crate::syntax::OpArg::Named(n, crate::syntax::Arg::Ref(r))
                    if n.text == "along" => Some(r.span),
                _ => None,
            }).collect(),
        _ => BTreeSet::new(),
    };
    let read = |r: &mut Ref, found: Option<(String, Vec<String>)>,
                bad: &mut Vec<(Code, Span, String)>| match found
    {
        // a name in a set's body that is nothing, said there: what a use makes of it is quiet
        _ if said.contains(&r.span) => {
            hit.set(true);
            unresolved.set(true);
            quiet.borrow_mut().insert(r.span);
        }
        // and a set whose body reads what is not there, said there
        Some((abs, _)) if broken.contains(&abs) => {
            hit.set(true);
            unresolved.set(true);
            quiet.borrow_mut().insert(r.span);
        }
        Some((abs, rest)) if rest.is_empty() && sets.contains(&abs)
            && directions.contains(&r.span) => {}
        // a set is no entity: what it means is said where it is used (§6.21)
        Some((abs, rest)) if rest.is_empty() && sets.contains(&abs) => bad.push((
            Code::E040,
            r.span,
            format!(
                "`{}` is a set, the points its body holds: a point is put in it by `in` and out of \
                 it by `not in`, at a distance from it by `distance(d)`, on its boundary by `in \
                 boundary(S)`, and a line touches its boundary by `tangent`",
                ref_text(r)
            ),
        )),
        // what a given file the kernel refused leaves unmade: said once at its `use`, and the
        // statement reading it not stated (#993 stage 2)
        Some((abs, rest)) if unmade.contains(&abs) => {
            hit.set(true);
            unresolved.set(true);
            quiet.borrow_mut().insert(r.span);
            // (every face of a solid made over what is read of it waits as a set does)
            if faces.names(&abs, &rest) {
                let _ = faces.read(&abs, &rest, r, sc);
            }
            faces.hit(abs);
        }
        // a set of faces, or every face of a solid (`part.faces`): the faces in it (#993)
        Some((abs, rest)) if faces.names(&abs, &rest) => match faces.read(&abs, &rest, r, sc) {
            Ok(Some(path)) => {
                r.root = Name { text: path.0, span: r.root.span };
                r.path = path.1;
            }
            Ok(None) => {
                hit.set(true);
                unresolved.set(true);
                quiet.borrow_mut().insert(r.span);
            }
            // (a path past the set an operand was given, said there, #1890)
            Err(_) if look.through_said(r, sc, failed) => {
                hit.set(true);
                unresolved.set(true);
                quiet.borrow_mut().insert(r.span);
            }
            Err((code, m)) => {
                unresolved.set(true);
                bad.push((code, r.span, m))
            }
        },
        Some((abs, mut rest)) => {
            if let Some(probed) = probed
                .filter(|_| rest.is_empty() || super::keys::is_probe(&abs)) {
                probed.borrow_mut().insert(abs.clone());
            }
            // a plane's normal is minted only where it is read (`Sketch::plane_normal`)
            if let Some((_, of)) = rest.split_last().filter(|(f, _)| *f == NORMAL) {
                normals.borrow_mut().insert(std::iter::once(&abs).chain(of).cloned()
                    .collect::<Vec<_>>().join("."));
            }
            // and a frame's axes and origin where they are read (#383)
            if let Some((_, of)) = rest.split_last()
                .filter(|(f, _)| ["u", "v", "origin", NORMAL].contains(&f.as_str()))
            {
                charts.borrow_mut().insert(std::iter::once(&abs).chain(of).cloned()
                    .collect::<Vec<_>>().join("."));
            }
            // and a frame's joint where one of its members is read
            if let Some((_, of)) = rest.split_last()
                .filter(|(f, _)| ["axis", "ratio", "advance"].contains(&f.as_str()))
            {
                joints.borrow_mut().insert(std::iter::once(&abs).chain(of).cloned()
                    .collect::<Vec<_>>().join("."));
            }
            // a formal reads what its call was given, judged at the argument as written; a datum
            // of its own frame a ring's instance reads turns with it, and is not judged (#566)
            let was = (judged && !through_argument(r, sc, arguments)
                && !(instanced && look.reads_datum(r, sc, &abs, &rest))).then(|| ref_text(r));
            let member = member(r, &abs, &mut rest);
            // what a mirrored instance's body made, read from outside it, is its image (#578): a
            // solid is published reflected, and keeps its name
            let abs = match look.standard.mirrored.iter()
                .find(|p| abs.starts_with(p.as_str())
                    && !sc.prefixes.iter().any(|q| q.starts_with(p.as_str())))
            {
                Some(p) if !solid(&abs)
                    && !abs.starts_with(&super::keys::image_datum(p, "")) => {
                    super::keys::image(&abs)
                }
                _ => abs,
            };
            r.root = Name { text: abs, span: r.root.span };
            r.path = rest.into_iter().map(|f| Seg::Field(Name::new(f))).chain(member).collect();
            if let Some(was) = was {
                seen.borrow_mut().push(Seen { written: was, span: r.span, abs: ref_text(r) });
            }
        }
        // named as written, so an index that picked no copy says which one it was
        // read through an operand, or a member of one, already said to name nothing
        None if read_through(r, sc, failed) => {
            // a declaration over it is not made, and what reads that is quiet in turn (#318)
            hit.set(true);
            unresolved.set(true);
            quiet.borrow_mut().insert(r.span);
        }
        None => {
            // said here, and only here: what would be stated of it has nothing to relate (#1970)
            unresolved.set(true);
            // (a declaration over what is not given is not made, and what reads it is quiet, §8.3)
            hit.set(hit.get() || look.not_given(r, sc).is_some());
            let (code, why) = look.missing(r, sc);
            bad.push((code, r.span, why))
        }
    };
    // every reference: found, and read — turned round where it is written so (#1897), once what it
    // names is read as it would be with no sign
    let fix = |r: &mut Ref, bad: &mut Vec<(Code, Span, String)>| {
        let mut found = look.find(r, sc);
        let signs = found.as_mut().and_then(|(_, rest)| super::opposites::signs(rest));
        let Some(signs) = signs else { return read(r, found, bad) };
        let (abs, rest) = found.clone().expect("a path its signs were read in");
        let (written, said) = (ref_text(r), bad.len());
        let was = hit.replace(false);
        read(r, found, bad);
        let unmade = hit.replace(was || hit.get());
        if bad.len() == said && !unmade {
            if let Err(why) = turned.round(r, &abs, &rest, signs, &written) {
                unresolved.set(true);
                bad.extend(why.map(|(code, why)| (code, r.span, why)));
            }
        }
    };
    // what a solid or a beam is made of (#510 P3, S0): a name of the scope, and one that
    // resolves names a material — said here, where whether it resolved is known
    let made_of = |m: &mut Ref, what: &str, bad: &mut Vec<(Code, Span, String)>| {
        let (written, said) = (ref_text(m), bad.len());
        fix(m, bad);
        let resolved = bad.len() == said && !quiet.borrow().contains(&m.span);
        if resolved && !materials.contains(&ref_text(m)) {
            bad.push((Code::E103, m.span, format!("`{written}` is no material: {what} is made \
                of one the document states, `steel := material(E: 200GPa, nu: 0.3)`")));
        }
    };
    match k {
        StmtKind::Chain(chain) => {
            for r in &mut chain.links {
                fix(r, bad);
            }
        }
        StmtKind::Decl(d) => {
            rewrite_decl(d, sc, look, bad, &fix);
            if let Some(m) = d.material.as_mut() {
                made_of(m, "a solid", bad);
            }
            // a seed at a place in a frame's coordinates reads its axes (#383)
            if let Some(a) = d.seed_at.as_ref().filter(|a| a.x.is_some() || a.y.is_some() || a.z.is_some()) {
                charts.borrow_mut().insert(ref_text(&a.what));
            }
        }
        // an energy names the curve it is over (#121)
        StmtKind::Minimize(m) => fix(&mut m.curve, bad),
        // a bound on measurements names what it measures, as a motion's numbers do (#183 F3)
        // and an integral what it is over, never the point it binds (§6.25)
        StmtKind::Measured(m) => m.refs_mut().into_iter().for_each(|r| fix(r, bad)),
        // a load case names what it holds, loads and requires of (#510 P4)
        StmtKind::Scenario(sc) => sc.refs_mut().into_iter().for_each(|r| fix(r, bad)),
        // a frame's members name their lines, and the material they are made of (#510 S0)
        StmtKind::Beam(b) => {
            for r in &mut b.lines {
                fix(r, bad);
            }
            if let Some(m) = b.material.as_mut() {
                made_of(m, "a beam", bad);
            }
        }
        // `bore cut body` names two solids, and inside a component both wear the prefix
        StmtKind::SolidRel(r) => {
            fix(&mut r.what, bad);
            fix(&mut r.body, bad);
        }
        StmtKind::Relation(rel) => {
            rewrite_relation(rel, sc, look, bad, &fix);
            // (`p in S`, and every point of a curve claimed so, is in the faces, whatever
            // surface each lies on: `lowered` says which)
            if let Some(w) = rel.form.written().filter(|w| match w.lowered {
                crate::syntax::Lowered::Set | crate::syntax::Lowered::Every => false,
                crate::syntax::Lowered::Side => true,
                _ => w.side().is_some(),
            }) {
                bad.extend(w.ops.iter().filter_map(|r| faces.sideless(r)));
            }
            // an ordinate along a frame's axes reads them (#383), and a `fix` of a ratio, an
            // advance or a value its joint (#391 S3)
            if let Some(w) = rel.form.written() {
                let numbers = w.word.text == "fix" && w.args.iter().any(|a| matches!(a,
                    crate::syntax::OpArg::Slot { key, .. }
                        if key.text == "ratio" || key.text == "advance"
                            || key.text == crate::constraints::JOINT_VALUE));
                if numbers {
                    joints.borrow_mut().extend(w.ops.first().map(ref_text));
                }
                let along_chart = w.args.iter().any(|a| matches!(a,
                    crate::syntax::OpArg::Named(n, crate::syntax::Arg::Ref(r))
                        if n.text == "along" && r.path.is_empty()
                            && ["u", "v", "n"].contains(&r.root.text.as_str())));
                if along_chart {
                    charts.borrow_mut().extend(w.ops.iter().map(ref_text));
                }
            }
        }
        // a claim over a motion names the motion and, in its body, the solids it judges, each
        // as it would outside the block (`frame.body`); a free variable is no entity, and is
        // left as written for the claim's reader to find
        StmtKind::ClaimOver(c) => {
            if look.find(&c.formal, sc).is_some() || look.not_given(&c.formal, sc).is_some() {
                fix(&mut c.formal, bad);
            }
            for inner in &mut c.body {
                if let StmtKind::Relation(rel) = &mut inner.kind {
                    rewrite_relation(rel, sc, look, bad, &fix);
            // (`p in S`, and every point of a curve claimed so, is in the faces, whatever
            // surface each lies on: `lowered` says which)
            if let Some(w) = rel.form.written().filter(|w| match w.lowered {
                crate::syntax::Lowered::Set | crate::syntax::Lowered::Every => false,
                crate::syntax::Lowered::Side => true,
                _ => w.side().is_some(),
            }) {
                bad.extend(w.ops.iter().filter_map(|r| faces.sideless(r)));
            }
                }
            }
        }
        _ => {}
    }
}
/// A declaration's references rewritten (`rewrite`): its children, the plane it is drawn in —
/// one an instance gave it resolved in the caller's scope — its sweep, motion, curve, place and
/// a seeded axis's direction.
pub(super) fn rewrite_decl(
    d: &mut Decl,
    sc: &Scope,
    look: Lookup,
    bad: &mut Vec<(Code, Span, String)>,
    fix: &impl Fn(&mut Ref, &mut Vec<(Code, Span, String)>),
) {
    for g in &mut d.children {
        for kid in g.iter_mut() {
            // a seeded slot names nothing, so there is nothing in it to rescope
            match kid {
                crate::syntax::Kid::Ref(_) | crate::syntax::Kid::Trim { .. } => {
                    for r in kid.refs_mut() { fix(r, bad); }
                }
                crate::syntax::Kid::Face { decl: face, .. } => {
                    // An inline section reads the same scope as its solid. Its loop
                    // contains references, trims or seeds, never another section.
                    for k in face.children.iter_mut().flatten() {
                        for r in k.refs_mut() { fix(r, bad); }
                    }
                }
                crate::syntax::Kid::Hint(_) => {}
            }
        }
    }
    // a plane an instance gave the statement was written at the instance, in the
    // caller's scope, and is resolved there — the component's own names are not in
    // the caller's sight, so they may not take it (#45.4)
    let from_instance = d.membership.source() == crate::syntax::Source::Instance;
    if let Some(r) = d.membership.plane_mut() {
        match (&sc.stamps.plane, from_instance) {
            (Some(ip), true) => {
                let outer = Scope::written_at(ip, sc);
                match look.find(r, &outer) {
                    Some((abs, rest)) => {
                        r.root = Name { text: abs, span: r.root.span };
                        r.path =
                            rest.into_iter().map(|f| Seg::Field(Name::new(f))).collect();
                    }
                    None => {
                        let (code, why) = look.missing(r, &outer);
                        bad.push((code, r.span, why))
                    }
                }
            }
            _ => fix(r, bad),
        }
    }
    for r in d.membership.also_mut() {
        fix(r, bad);
    }
    // the frames it rides on (#383): its blocks', in this scope, and outside them every frame an
    // instance around it is drawn in or rides on, each where it was written
    for r in d.membership.rides_mut() {
        fix(r, bad);
    }
    for r in d.membership.stands_mut() {
        fix(r, bad);
    }
    let stands = d.reads_motion();
    if d.kind.bears_points() || d.kind == crate::model::EntKind::Frame || stands {
        let own = stands || !from_instance && d.membership.plane().is_some();
        let around = sc.stamps.rides.iter().chain(sc.stamps.plane.iter().filter(|_| own));
        let mut outer = Vec::new();
        for ip in around {
            let at = Scope::written_at(ip, sc);
            let mut r = ip.plane.clone();
            match look.find(&r, &at) {
                Some((abs, rest)) => {
                    r.root = Name { text: abs, span: r.root.span };
                    r.path = rest.into_iter().map(|f| Seg::Field(Name::new(f))).collect();
                    outer.push(r);
                }
                None => {
                    let (code, why) = look.missing(&r, &at);
                    bad.push((code, r.span, why))
                }
            }
        }
        if stands {
            d.membership.stands_mut().splice(0..0, outer);
        } else {
            for r in outer.iter().rev() {
                d.membership.ride_in(r);
            }
        }
    }
    // a circle's normal is a name of the scope (#363 S6), as what its seed is read off is
    for r in d.normal.iter_mut().flat_map(|n| n.refs_mut()) {
        fix(r, bad);
    }
    // a corner round's lines and corner are names of the scope its chain was written in (#576)
    if let Some(k) = d.round.as_mut() {
        let k = &mut **k;
        for r in [&mut k.from, &mut k.to].into_iter().chain(k.corner.as_mut()) {
            fix(r, bad);
        }
    }
    // a revolution's axis is a line of the body like any other name it writes
    for r in d.sweep.as_mut().map(|s| s.references_mut()).unwrap_or_default() {
        fix(r, bad);
    }
    // a meshing's ease names a point and a line (#345)
    let ease = d.angular_span.as_mut().and_then(|s| s.ease.as_mut());
    for r in ease.into_iter().flat_map(|e| e.refs_mut()) {
        fix(r, bad);
    }
    // the frame a motion is seen from (#383)
    if let Some(g) = d.seen_from.as_mut() {
        fix(g, bad);
    }
    if let Some(crate::syntax::CurveSpec { target: CurveTarget::Drawn(r), .. }) =
        d.curve.as_mut()
    {
        fix(r, bad);
    }
    if let Some(at) = d.seed_at.as_mut() {
        fix(&mut at.what, bad);
        for r in at.toward.iter_mut().chain(at.along.iter_mut()) {
            fix(r, bad);
        }
    }
    // a direction a plane's axis is seeded along, read off geometry like a place
    for kid in d.children.iter_mut().flatten() {
        if let crate::syntax::Kid::Hint(crate::syntax::KidSeed { dir: Some(dir), .. }) = kid {
            for r in dir.refs_mut() {
                fix(r, bad);
            }
        }
    }
}

/// **A direction word that is also the name of a direction where it is written** (E040, #1580):
/// `level(v)`, `along: u` read as the word, though a line or an axis the statement could name is
/// called so.  Asked in the scope of the text that says it: a component's own line or axis, a
/// formal typed one among them, is refused in its body as a file's is in the file ([0.365]), and a
/// line of the file is nothing to the body of a component or a word it uses.  Nor are the rows of
/// a face's set (`Scope::edges`), which no file wrote.
fn shadowed(
    st: &Stmt,
    sc: &Scope,
    look: Lookup,
    directions: &BTreeMap<String, EntKind>,
) -> Option<(Code, Span, String)> {
    use crate::syntax::{Arg, OpArg};
    let StmtKind::Relation(rel) = &st.kind else { return None };
    if sc.edges() {
        return None;
    }
    let w = rel.form.written()?;
    let level = w.word.text == "level";
    let (word, at) = w.args.iter().find_map(|a| match a {
        OpArg::Ent(r) if level => Some((r.direction_word()?.to_string(), st.span)),
        OpArg::Named(n, Arg::Word(d)) if n.text == "along" && w.word.text == "distance" =>
            Some((d.clone(), n.span)),
        _ => None,
    })?;
    crate::constraints::Toward::of(&word)?;
    let (abs, rest) = look.find(&Ref::new(word.as_str()), sc)?;
    // a formal is what its component types it, whatever a call gives it
    let own = sc.prefixes.iter().map(|p| format!("{p}{word}"))
        .find(|k| look.names.contains(k) || look.alias.alias(k).is_some());
    let named = rest.is_empty() && directions.contains_key(&abs);
    (named || own.is_some_and(|k| directions.contains_key(&k))).then(|| {
        let said = match level {
            true => format!("level({word})"),
            false => format!("distance(…, along: {word})"),
        };
        (Code::E040, at, format!(
            "`{word}` is a direction word and also the name of a direction here: `{said}` reads it \
             as the word, so name the direction otherwise"))
    })
}

/// An `along:` of a traced body that names nothing, in the words and at the place it is refused in
/// where the body is drawn (`program::relations`): the block's reader knows its own names alone,
/// and cannot tell it from a direction in space (#1970).
fn undirected_along(st: &Stmt, sc: &Scope, look: Lookup) -> Option<(Code, Span, String)> {
    use crate::syntax::{Arg, OpArg};
    let StmtKind::Relation(rel) = &st.kind else { return None };
    let w = rel.form.written()?;
    // (a standard datum is a direction, in space)
    let (key, r) = w.args.iter().find_map(|a| match a {
        OpArg::Named(n, Arg::Ref(r)) if n.text == "along" => Some((n, r)),
        _ => None,
    }).filter(|(_, r)| r.direction_word().is_none() && r.root.text != "std"
        && look.find(r, sc).is_none())?;
    let what = ref_text(r);
    let at = crate::constraints::retired_word(&what).map_or(r.span, |_| key.span);
    Some((Code::E040, at, crate::program::no_direction(&what, Some(w))))
}

/// A relation's references rewritten (`rewrite`): a defined word's operands as written, a
/// derivative row's point and line, and its operands and arguments.
pub(super) fn rewrite_relation(
    rel: &mut crate::syntax::Relation,
    sc: &Scope,
    look: Lookup,
    bad: &mut Vec<(Code, Span, String)>,
    fix: &impl Fn(&mut Ref, &mut Vec<(Code, Span, String)>),
) {
    let root = || Scope { prefixes: vec![String::new()], closed: false, ..sc.clone() };
    // the operands a defined word was written with, read where it was written (§9.9);
    // the body holds the same references, so one that names nothing is said there
    if let Some(w) = rel.word.as_mut() {
        for r in w.ops.iter_mut() {
            let found = match super::keys::names_operand(&r.root.text) {
                true => look.find(r, &root()),
                false => look.find(r, sc),
            };
            if let Some((abs, rest)) = found {
                r.root = Name { text: abs, span: r.root.span };
                r.path = rest.into_iter().map(|f| Seg::Field(Name::new(f))).collect();
            }
        }
    }
    // `level(up)` where nothing is called `up`: a direction word retired, which the elaborator
    // says, with what to write, as it does at `along:`
    let retired = |r: &Ref| r.path.is_empty() && look.find(r, sc).is_none()
        && crate::constraints::retired_word(&r.root.text).is_some();
    let level = rel.form.written().is_some_and(|w| w.word.text == "level");
    // a set's derivative row: its point and the line it is taken along (§6.21)
    if let Some(a) = rel.along.as_mut() {
        fix(&mut a.point, bad);
        if let crate::syntax::AlongBy::Line(l) = &mut a.toward {
            fix(l, bad);
        }
    }
    // the point a set's use puts on it (§6.21), by its absolute name
    if let Some(u) = rel.used.as_mut() {
        if let Some((abs, rest)) = look.find(&u.point, &root()) {
            u.point.root = Name { text: abs, span: u.point.root.span };
            u.point.path = rest.into_iter().map(|f| Seg::Field(Name::new(f))).collect();
        }
    }
    for a in rel.form.canonical_args_mut().iter_mut().flatten() {
        match a {
            crate::syntax::Arg::Ref(r) if !(level && retired(r)) => fix(r, bad),
            _ => {}
        }
    }
    // Written operators keep their operands outside the registry argument slots.
    if let Some(w) = rel.form.written_mut() {
        for r in w.ops.iter_mut() {
            fix(r, bad);
        }
        let word = w.word.text.clone();
        for a in w.args.iter_mut() {
            if directed(a, &word, |r| if !retired(r) { fix(r, bad) }) {
                continue;
            }
            match a {
                crate::syntax::OpArg::Ent(r) => fix(r, bad),
                // a direction an ordinate is measured along, `along: f.axis`; a name that
                // is nothing is a direction word misspelt, which the elaborator says
                // what `along:` takes about (and one not given is there, §8.3)
                crate::syntax::OpArg::Named(_, crate::syntax::Arg::Ref(r)) => {
                    if look.find(r, sc).is_some() || look.not_given(r, sc).is_some() {
                        fix(r, bad)
                    }
                }
                _ => {}
            }
        }
    }
}

/// **A direction said as the word or as the thing it names, once and for all** — asked of what the
/// body says, before its names are the document's: a line called `up`, handed to a formal `l`, is
/// that line in the body's `along: l` and `level(l)`.  Whether `a` was a direction dealt with here;
/// `name` puts the document's name for a reference.  An instant's `along:` (`x at(along: l) d`,
/// stated as a `coincident`) is a line and never a word.
fn directed(a: &mut crate::syntax::OpArg, word: &str, name: impl FnOnce(&mut Ref)) -> bool {
    use crate::syntax::{Arg, OpArg};
    let level = word == "level";
    match a {
        // `level(v)`: the word names nothing to rescope
        OpArg::Ent(r) if level && r.direction_word().is_some() => {}
        // a thing whose name reads as the word stands under its slot's own, where none is read
        OpArg::Ent(r) if level => {
            name(r);
            if r.direction_word().is_some() {
                let slot = Name { text: "t".into(), span: r.span };
                *a = OpArg::Named(slot, Arg::Ref(r.clone()));
            }
        }
        // a word there as a reference is one a use gave the body (`dir: right`): the use's word,
        // whatever the body calls `right`
        OpArg::Named(n, v) if n.text == "along" && word != "coincident" => {
            let Arg::Ref(r) = &*v else { return false };
            let Some(word) = r.direction_word().map(str::to_string) else { return false };
            *v = Arg::Word(word);
        }
        _ => return false,
    }
    true
}

impl<'a> Walk<'a> {
    /// A reference resolved against the names declared so far and `alias`, the walk's aliases
    /// as `alias_table` resolved them.
    pub(super) fn look<'l>(&'l self, alias: &'l dyn Aliases) -> Lookup<'l> {
        Lookup { names: &self.names, solids: &self.solid_names, alias, units: self.units,
                 standard: &self.standard }
    }

    /// `alias_keys` brought up to the aliases made so far (`Lazy`): they are only ever added to.
    pub(super) fn index_aliases(&self) {
        let mut index = self.alias_keys.borrow_mut();
        let (made, keys) = &mut *index;
        debug_assert!(*made <= self.aliases.len(), "an alias was taken back");
        for (j, (key, _, _)) in self.aliases.iter().enumerate().skip(*made) {
            keys.entry(key.clone()).or_default().push(j);
        }
        *made = self.aliases.len();
    }

    /// Every alias the walk has made, resolved to the absolute name it denotes — transitively,
    /// since a formal may be bound to another instance's formal.
    pub(super) fn alias_table(&self) -> BTreeMap<String, String> {
        let mut alias: BTreeMap<String, String> = BTreeMap::new();
        let mut left: Vec<usize> = Vec::new();
        for (j, (abs, r, sc)) in self.aliases.iter().enumerate() {
            match self.reading(&alias, r, sc) {
                Some(to) => {
                    alias.insert(abs.clone(), to);
                }
                None => left.push(j),
            }
        }
        // an alias read through one made after it — a group's member naming a member of the
        // group of an instance its body writes (`margins := {mean: balance.margins.mean}`), whose
        // own group is aliased as that instance is expanded — is read again once those are in,
        // until a pass reads no more; a name another alias already gave keeps that
        while !left.is_empty() {
            let before = left.len();
            left.retain(|&j| {
                let (abs, r, sc) = &self.aliases[j];
                if alias.contains_key(abs) {
                    return false;
                }
                match self.reading(&alias, r, sc) {
                    Some(to) => {
                        alias.insert(abs.clone(), to);
                        false
                    }
                    None => true,
                }
            });
            if left.len() == before {
                break;
            }
        }
        let keys: Vec<String> = alias.keys().cloned().collect();
        for _ in 0..MAX_DEPTH {
            let mut moved = false;
            for k in &keys {
                if let Some(next) = self.moved(&alias, &alias[k]) {
                    alias.insert(k.clone(), next);
                    moved = true;
                }
            }
            if !moved {
                break;
            }
        }
        alias
    }

    /// `kept`, what `alias_table` gave, brought up to the aliases and the names made since, both
    /// only ever added to: those aliases read, with those that named nothing before, and followed
    /// where they land with the ones a name or an alias made since may still move.  What a table
    /// built afresh gives, at the cost of what is new: a round of sets' uses makes a few aliases,
    /// and a table a round was the cost of a chain of sets, squared (#1951).
    pub(super) fn alias_table_on(&self, kept: &mut Tabled) {
        let alias = &mut kept.alias;
        let mut open = std::mem::take(&mut kept.open);
        for (j, (abs, r, sc)) in self.aliases.iter().enumerate().skip(kept.read) {
            match self.reading(&*alias, r, sc) {
                Some(to) => {
                    alias.insert(abs.clone(), to);
                    open.insert(abs.clone());
                }
                None => kept.left.push(j),
            }
        }
        kept.read = self.aliases.len();
        while !kept.left.is_empty() {
            let before = kept.left.len();
            kept.left.retain(|&j| {
                let (abs, r, sc) = &self.aliases[j];
                if alias.contains_key(abs) {
                    return false;
                }
                let Some(to) = self.reading(&*alias, r, sc) else { return true };
                alias.insert(abs.clone(), to);
                open.insert(abs.clone());
                false
            });
            if kept.left.len() == before {
                break;
            }
        }
        for _ in 0..MAX_DEPTH {
            let mut moved = false;
            for k in &open {
                if let Some(next) = self.moved(&*alias, &alias[k]) {
                    alias.insert(k.clone(), next);
                    moved = true;
                }
            }
            if !moved {
                break;
            }
        }
        // (one standing at a name declared is where it ends, `moved`)
        open.retain(|k| !self.names.contains(&alias[k]));
        kept.open = open;
    }

    /// An alias's reference as the table's first pass reads it, through `alias`: the name it
    /// finds and the field path left over, as one name.
    fn reading(&self, alias: &dyn Aliases, r: &Ref, sc: &Scope) -> Option<String> {
        self.found(self.look(alias).raw(r, sc)).map(|(target, rest)| dotted(target, rest))
    }

    /// Where the table's closure moves an alias standing at `v`, through `alias`: `None` where it
    /// stays.
    fn moved(&self, alias: &dyn Aliases, v: &str) -> Option<String> {
        // a declared name is where `alias_target` lands at its first look
        if self.names.contains(v) {
            return None;
        }
        let (root, rest) = self.look(alias).alias_target(v, &[])?;
        Some(dotted(root, rest)).filter(|next| next != v)
    }

    /// What a reference was found to name, unless it is a field of a group or an instance that
    /// nothing under it declares (`d.far` of a group with no `far`): no name at all.
    fn found(&self, f: Option<(String, Vec<String>)>) -> Option<(String, Vec<String>)> {
        f.filter(|(target, rest)| rest.is_empty() || !self.group_names.contains(target))
    }

    /// `name` kept private to the scope that declares it.
    pub(super) fn keep_private(&mut self, name: String, scope: &Scope) {
        std::rc::Rc::make_mut(&mut self.access).private.insert(name, scope.owner.clone());
    }

    /// The scope a set-aside block's chain is looked up in, with the access table the resolve
    /// pass would give it — so a private chain is no more reachable by iterating it.
    pub(super) fn pending_scope(&self, p: &Pending) -> Scope {
        Scope { access: self.access.clone(), ..p.scope.clone() }
    }

    /// The links of one walk a set-aside block runs over, where it can be found yet: a named
    /// chain's, each as the chain wrote it with the scope it was written in, and whether it
    /// closes — or a face's (`face_walk`).  `Err` where the walk is found and cannot be run.
    fn walk_of(
        &self,
        r: &Ref,
        sc: &Scope,
        alias: &dyn Aliases,
    ) -> Option<Result<(Vec<Link>, bool), String>> {
        if let Some((c, csc)) = self.chain_named(alias, r, sc) {
            let links = c.links.iter().map(|l| Link::Edge(l.clone(), csc.clone())).collect();
            return Some(Ok((links, c.closed)));
        }
        let (abs, rest) = self.look(alias).find(r, sc)?;
        if !rest.is_empty() {
            return None;
        }
        let (d, fsc) = self.out.iter().find_map(|(st, _, fsc)| match &st.kind {
            StmtKind::Decl(d) if d.kind == crate::model::EntKind::Face
                && d.name.key().text == abs => Some((d, fsc)),
            _ => None,
        })?;
        self.face_walk(d, fsc, alias).map(|w| w.map(|links| (links, true)))
    }

    /// **A face's walk** (#243 L8): its edges in order, as a block over it runs them — the links
    /// of a chain it is made of, the edges it names, or, for a face of corners (`face(a, b, c,
    /// -> close)`), the straight run from each corner to the next (`Link::Run`), a line the
    /// face owns, drawn once whatever walks it (`keys::run`).  One loop:
    /// a face with holes, an anonymous corner, a trimmed stretch and corners mixed with edges
    /// are refused in words.  `None` while a name it is made of cannot be found yet.
    fn face_walk(
        &self,
        d: &Decl,
        sc: &Scope,
        alias: &dyn Aliases,
    ) -> Option<Result<Vec<Link>, String>> {
        let face = public_path(&d.name.key().text);
        if d.children.get(1).is_some_and(|h| !h.is_empty()) {
            return Some(Err(format!(
                "`{face}` has holes, and a block walks one loop: walk a face of its outline"
            )));
        }
        let (mut edges, mut corners) = (Vec::new(), Vec::new());
        for kid in d.children.first().into_iter().flatten() {
            let r = match kid {
                Kid::Ref(r) => r,
                Kid::Hint(_) => return Some(Err(format!(
                    "`{face}` has a corner with no name, and a block's copies read its corners: \
                     name each"
                ))),
                Kid::Trim { .. } => return Some(Err(format!(
                    "`{face}` holds a stretch of a curve, which a block does not walk yet"
                ))),
                Kid::Face { .. } => return Some(Err(format!(
                    "`{face}` holds a face written in place, which is no edge of a walk"
                ))),
            };
            if let Some((c, csc)) = self.chain_named(alias, r, sc) {
                edges.extend(c.links.iter().map(|l| Link::Edge(l.clone(), csc.clone())));
                continue;
            }
            let (abs, rest) = self.look(alias).find(r, sc)?;
            let declared = |(st, _, _): &(Stmt, Vec<PathStep>, Scope)| match &st.kind {
                StmtKind::Decl(x) if x.name.key().text == abs => Some(x.kind),
                _ => None,
            };
            let kind = rest.is_empty().then(|| self.out.iter().find_map(declared)).flatten();
            // a curve set aside is an edge once it is made (`expand_pending`)
            if kind.is_none() && rest.is_empty() && self.curve_waiting(&abs) {
                return None;
            }
            match kind {
                Some(EntKind::Line | EntKind::Arc | EntKind::Spline | EntKind::Curve
                     | EntKind::Circle) => edges.push(Link::Edge(r.clone(), sc.clone())),
                _ => corners.push(r.clone()),
            }
        }
        if !edges.is_empty() && !corners.is_empty() {
            return Some(Err(format!(
                "`{face}` is written with both corners and edges, and a block walks one or the \
                 other: write it as its corners or as its edges"
            )));
        }
        let n = corners.len();
        let runs = (0..n).map(|k| Link::Run {
            from: corners[k].clone(),
            to: corners[(k + 1) % n].clone(),
            scope: sc.clone(),
            key: keys::run(&d.name.key().text, k),
        });
        Some(Ok(if n > 0 { runs.collect() } else { edges }))
    }

    /// Every walk a set-aside block runs over, where every one can be found yet — or the first
    /// that cannot be run, said at its name.
    fn walks_of(
        &self,
        p: &Pending,
        alias: &dyn Aliases,
    ) -> Option<Result<Vec<(Vec<Link>, bool)>, (Span, String)>> {
        let StmtKind::Block(b) = &p.st.kind else { return None };
        let over = b.over.as_ref()?;
        let sc = self.pending_scope(p);
        let mut all = Vec::new();
        for (_, r) in over.walks() {
            match self.walk_of(r, &sc, alias)? {
                Ok(w) => all.push(w),
                Err(m) => return Some(Err((r.span, m))),
            }
        }
        Some(Ok(all))
    }

    /// Whether the walk declared a solid by this absolute name.
    pub(super) fn solid_named(&self, abs: &str) -> bool {
        self.out.iter().any(|(st, _, _)| matches!(&st.kind,
            StmtKind::Decl(d) if d.kind == crate::model::EntKind::Solid && d.name.key().text == abs))
    }

    /// The faces a path names, by the rule a region's reading of them is (`FacePath::matches`):
    /// each by its absolute name (`pad.boss.near`), where the path is a solid's that the
    /// elaborator has named faces of.
    pub(super) fn faces_named(
        &self,
        r: &Ref,
        sc: &Scope,
        alias: &dyn Aliases,
    ) -> Option<Vec<String>> {
        let (abs, rest) = self.look(alias).find(r, sc)?;
        let list = self.listing(&abs, &rest, sc.prefix())?;
        Some(list.faces.iter().map(|f| format!("{}.{f}", list.solid)).collect())
    }

    /// Whether face `me` (an absolute name) is among those a path names (`faces_named`), looked
    /// up by its name: `None` where the path is no solid's the elaborator has named faces of.
    pub(super) fn among(
        &self,
        me: &str,
        r: &Ref,
        sc: &Scope,
        alias: &dyn Aliases,
    ) -> Option<bool> {
        let (abs, rest) = self.look(alias).find(r, sc)?;
        let rest = self.past_faces(&abs, &rest);
        if self.is_face_set(&abs) {
            if !rest.is_empty() {
                return None;
            }
            let place = |solid: &str, f: &str| self.faces.index.get(solid)?.get(f).copied();
            let (solid, k) = self.face(me).map_or(("", None), |(s, f, ..)| (s, place(s, f)));
            let held = self.in_set(&abs, solid, k)?;
            let set = self.faces.sets.get(&abs)?.as_ref()?;
            return Some(held || self.lies_among(me, &set.solid, set.faces.iter().map(String::as_str), sc.prefix()));
        }
        let listed = self.faces.given.get(&abs)?;
        let face = me.strip_prefix(abs.as_str()).and_then(|f| f.strip_prefix('.'));
        let k = face.and_then(|f| self.faces.index.get(&abs)?.get(f).copied());
        if k.is_some_and(|k| listed.paths[k].listed_by(rest, sc.prefix())) {
            return Some(true);
        }
        let of: Vec<String> = listed.paths.iter().filter(|p| p.listed_by(rest, sc.prefix())).map(|p| p.text()).collect();
        Some(self.lies_among(me, &abs, of.iter().map(String::as_str), sc.prefix()))
    }

    /// The face a path runs on past, as the path has it (`a` of `a.side`): where it names no
    /// face of its solid, eaten or not, and one of its beginnings is a whole face's name (#993).
    pub(super) fn past_a_face(
        &self,
        r: &Ref,
        sc: &Scope,
        alias: &dyn Aliases,
    ) -> Option<String> {
        let (abs, rest) = self.look(alias).find(r, sc)?;
        let paths = &self.faces.given.get(&abs)?.paths;
        // (`a.faces` is the face itself, as a path naming one is the faces it names)
        let rest = self.past_faces(&abs, &rest).to_vec();
        if paths.iter().any(|f| f.matches(&rest)) {
            return None;
        }
        let k = (1..rest.len()).rev().find(|&k| {
            paths.iter().any(|f| f.segments().count() == k && f.matches(&rest[..k]))
        })?;
        let written = crate::syntax::ref_text(r);
        // the steps past the face are the last ones written, whatever a binder stands for; a formal
        // given the whole path writes none of them, and the face is said by its own name
        Some(match written.strip_suffix(&format!(".{}", rest[k..].join("."))) {
            Some(face) => face.to_string(),
            None => format!("{}.{}", crate::program::public_path(&abs), rest[..k].join(".")),
        })
    }

    /// What a name stands for, as one absolute name: the entity or face it resolves to,
    /// through every alias — what two names are compared by when a `when` asks if they are
    /// the same (#267).
    pub(super) fn stands_for(
        &self,
        r: &Ref,
        sc: &Scope,
        alias: &dyn Aliases,
    ) -> Option<String> {
        let (abs, rest) = self.look(alias).find(r, sc)?;
        Some(std::iter::once(abs).chain(rest).collect::<Vec<_>>().join("."))
    }

    /// The faces a set-aside block runs over (#183 F4), where it runs over a solid's (`repeat a
    /// in pad.boss`) and the elaborator has named that solid's: each a reference to the face
    /// (`pad.boss.near`), as `faces_named` lists them.  Which faces it runs over is a set's to
    /// say (#993).  With them the solid, and why there are none where its path names no
    /// face of it (W116, `names_no_face`), as the `Listing` it runs over.
    fn face_links(
        &self,
        p: &Pending,
        alias: &dyn Aliases,
    ) -> Option<(Result<Vec<(Vec<Link>, bool)>, (Span, String)>, super::queries::Listing)> {
        let StmtKind::Block(b) = &p.st.kind else { return None };
        let over = b.over.as_ref().filter(|o| o.zip.is_empty())?;
        let sc = self.pending_scope(p);
        let (abs, rest) = self.look(alias).find(&over.chain, &sc)?;
        let list = self.listing(&abs, &rest, sc.prefix())?;
        let links: Vec<Link> = list.faces.iter().map(|f| {
            let r = Ref::dotted(&format!("{}.{f}", list.solid), over.chain.span);
            // an absolute name, read from the document's root
            Link::Edge(r, Scope::absolute())
        }).collect();
        Some((Ok(vec![(links, false)]), list))
    }

    /// The items of a list a block runs over, where the list is defined and its items name what
    /// is drawn (#882, `fs := [box.near, box.far]`): each a group member that is a reference, so
    /// an alias, `fs.0`, `fs.1`, … (`alias_keys`, which `Lazy` has brought up to date), read by
    /// its absolute name.  A list closes, so a `cycle` runs over it.  One whose member names
    /// nothing was said at the member (`check_bindings`).
    fn listed_links(&self, p: &Pending, alias: &dyn Aliases)
        -> Option<Result<Vec<(Vec<Link>, bool)>, (Span, String)>> {
        let StmtKind::Block(b) = &p.st.kind else { return None };
        let over = super::lists::plain_over(b)?;
        let sc = self.pending_scope(p);
        let (abs, rest) = self.look(alias).find(&over.chain, &sc)?;
        let list = dotted(abs, rest);
        let root = Scope::absolute();
        let keys = self.alias_keys.borrow();
        let links: Vec<Link> = (0..).map(|k| format!("{list}.{k}"))
            .take_while(|k| keys.1.contains_key(k))
            .map(|k| Link::Edge(Ref::dotted(&k, over.chain.span), root.clone()))
            .collect();
        (!links.is_empty()).then(|| Ok(vec![(links, true)]))
    }

    /// Expand every block over a chain's edges (`repeat e in rack.profile { … }`), each where
    /// the walk met it, once its chain can be found.  A copy may itself hold such a block, or
    /// make the instance holding another's chain, so this runs until nothing more resolves; what
    /// is left names no chain, and says so at the reference.
    pub(super) fn expand_pending(&mut self) {
        if self.aside.blocks.is_empty() && self.aside.queries.is_empty()
            && self.aside.claims.is_empty() {
            return;
        }
        while !self.aside.blocks.is_empty() {
            // each set of faces first, which a block's conditions may name (#993)
            self.settle_queries();
            // read only for the names the blocks run over (`Lazy`): a block's copies may set
            // more blocks aside, and a table for each would resolve every alias made so far
            let alias = Lazy::new(self);
            let found = self
                .aside.blocks
                .iter()
                .enumerate()
                .find_map(|(i, p)| {
                    self.walks_of(p, &alias).map(|c| (c, None))
                        .or_else(|| self.face_links(p, &alias).map(|(c, o)| (c, Some(o))))
                        .or_else(|| self.listed_links(p, &alias).map(|c| (c, None)))
                        .map(|c| (i, c))
                });
            let Some((i, (walks, over))) = found else {
                // a face may hold a curve that is waiting itself: a spline through a chain's
                // corners or over points named after it, or a curve's image, made now that every
                // chain is found that is to be
                if !self.curves_waiting() {
                    break;
                }
                self.expand_fits();
                self.expand_sheets();
                continue;
            };
            // a word's block over edges that asks of faces is refused at the use (#1908)
            let edges = match &self.aside.blocks[i] {
                p if over.is_none() => match &p.st.kind {
                    StmtKind::Block(b) => self.edges_asked(b, &self.pending_scope(p), &alias),
                    _ => None,
                },
                _ => None,
            };
            drop(alias);
            let p = self.aside.blocks.remove(i);
            if let Some((at, m)) = edges {
                self.take_placeholder(&p);
                self.once(Code::E103, at, m);
                continue;
            }
            // and what a statement's blocks over faces run over said, as the first is expanded
            if let (Ok(_), Some(o)) = (&walks, &over) {
                if !o.faces.is_empty() && !self.faces.tally.contains_key(&p.at) {
                    let (said, will) = self.tally(&p, &o.solid, &o.faces);
                    crate::progress::during(|| crate::progress::Work::expand(said.clone()), || ());
                    crate::progress::gauge(|| format!("expanding {said}"));
                    self.faces.tally.insert(p.at, Tally { said, will, made: 0, held: 0 });
                }
            }
            if let Some(o) = over {
                // a block over a solid's faces names it however they were named: the
                // elaborator names them again where its solids now give them otherwise ([0.149])
                self.faces.repeats.insert(o.solid.clone());
                match o.nothing {
                    // said at the document's statement it was met under (a round's, not the
                    // word's block), however many copies reach it
                    Some((code, m)) => {
                        self.once(code, p.at, m);
                        self.selecting(&p.by).unsure = true;
                    }
                    // a set chosen under the application stands for what it is chosen of, already
                    // recorded (`make_set`), and each face in it is a copy made
                    None if o.within == Some(p.by.nth) => {
                        self.selecting(&p.by).made += o.faces.len();
                        if let Some(t) = self.faces.tally.get_mut(&p.at) {
                            t.held += o.faces.len();
                        }
                    }
                    // and what it ran over, for what its sets select to be read (#962)
                    None if !o.faces.is_empty() => self.ran_over(&p.by, o),
                    None => {}
                }
            }
            match walks {
                Ok(walks) => {
                    let (at, before) = (p.at, self.emitted());
                    self.expand_edges(p, walks);
                    self.projection(at, self.emitted().saturating_sub(before));
                    if self.overflowed {
                        break;
                    }
                }
                Err((span, m)) => {
                    self.take_placeholder(&p);
                    self.err(Code::E080, span, m);
                }
            }
        }
        self.settle_queries();
        self.last_queries();
        self.claim_faces();
        // an expansion refused before it was made leaves its blocks unexpanded, said once
        if self.overflowed {
            for p in std::mem::take(&mut self.aside.blocks) {
                self.take_placeholder(&p);
            }
            return;
        }
        let alias = self.alias_table();
        for p in std::mem::take(&mut self.aside.blocks) {
            self.take_placeholder(&p);
            let StmtKind::Block(b) = &p.st.kind else { continue };
            let Some(over) = &b.over else { continue };
            let sc = self.pending_scope(&p);
            let r = &over.chain;
            // a path past a set of faces names nothing, whether or not the set is made (#1890)
            let past = over.walks().find_map(|(_, r)| {
                let (abs, rest) = self.look(&alias).find(r, &sc)?;
                Some((r, self.no_faces_past(&abs, &rest)?))
            });
            if let Some((r, why)) = past {
                let r = Ref { span: self.said_at(r.span, p.at), ..r.clone() };
                self.checks.missing.push((r, sc, why));
                continue;
            }
            // a set of faces not made: said there, or waiting on its solid's (#993)
            if self.look(&alias).find(r, &sc).is_some_and(|(abs, _)| self.is_face_set(&abs)) {
                continue;
            }
            // a block over a solid's faces, whose faces the elaborator names once it has built
            // the solid (#183 F4): none made this pass
            if let Some((abs, _)) = self.look(&alias).find(r, &sc)
                .filter(|(abs, _)| self.solid_named(abs))
            {
                self.faces.repeats.insert(abs);
                continue;
            }
            match self.look(&alias).find(r, &sc) {
                Some((abs, _)) => if let Some((at, m)) = self.no_faces(r, &sc, &abs, &alias) {
                    self.once(Code::E103, at, m);
                } else { self.err(
                    Code::E103,
                    r.span,
                    format!(
                        "`{}` is not a named chain, a face nor a list: `{} {} in …` runs over \
                         the edges of a chain written `name := line -> …` or of a face, or the \
                         items of a list, `name := [a, b, …]`",
                        ref_text(r),
                        if b.kind.wraps() { "cycle" } else { "repeat" },
                        over.var.text
                    ),
                ) },
                None => {
                    let why = self.look(&alias).missing(r, &sc);
                    self.checks.missing.push((r.clone(), sc, why));
                }
            }
        }
    }

    /// **An expansion refused before it is made** (#994): a statement whose blocks over a solid's
    /// faces have made `more` statements more, of the copies whose `when` held so far, projected
    /// to the copies its tally says will hold (`Walk::tally`, each pair both ways, each three in
    /// its six orders): where that comes to more than twice `MAX_FLAT` — no expansion a copy's
    /// share of the first ones misjudges by so much is cut short — the one E103 is said at once,
    /// with how far it got and what to do, and nothing more is walked (`overflowed`).  One that
    /// projects nearer the limit is walked, and said as any past it is.
    fn projection(&mut self, at: Span, more: usize) {
        let Some(Tally { will: Some(will), made, held, .. }) = self.faces.tally.get_mut(&at) else {
            return;
        };
        *made += more;
        let (will, made, held) = (*will, *made, *held);
        if self.overflowed || held == 0 || will <= held {
            return;
        }
        let projected = made * will / held;
        if projected <= 2 * MAX_FLAT {
            return;
        }
        self.overflowed = true;
        let t = &self.faces.tally[&at].said;
        let m = format!("{t}, would make about {projected} statements, more than {MAX_FLAT} \
            (its first {held} copies made {made}): the drawing is cut short, and nothing of it is \
            built — {FEWER_FACES}");
        self.err(Code::E103, at, m);
    }

    /// Each name a list written in place gives its copies (#882) that names nothing, said at the
    /// item as any reference to nothing is — whether or not a copy reads it.
    pub(super) fn listed_names(&mut self) {
        let listed = std::mem::take(&mut self.listed);
        if listed.is_empty() {
            return;
        }
        // asked of the names listed alone (`Lazy`), not of a table of every alias
        let alias = Lazy::new(self);
        let missing: Vec<_> = listed.iter()
            .filter(|(r, sc)| self.reading(&alias, r, sc).is_none())
            .map(|(r, sc)| (r.clone(), sc.clone(), self.look(&alias).missing(r, sc)))
            .collect();
        drop(alias);
        self.checks.missing.extend(missing);
    }

    /// Where a set-aside block stands in the walk's output — the block statement itself, at its
    /// own path, which no other statement is — taken out.
    fn take_placeholder(&mut self, p: &Pending) -> Option<usize> {
        let at = self.out.iter().position(|(st, path, _)| {
            st.id == p.st.id && matches!(st.kind, StmtKind::Block(_)) && *path == p.path
        })?;
        self.out.remove(at);
        Some(at)
    }

    /// One block over a chain's edges — or several chains' and faces', in step: a copy per link,
    /// made into a vector of their own and spliced in where the walk met the block, so the
    /// statements stand in source order.
    fn expand_edges(&mut self, p: Pending, walks: Vec<(Vec<Link>, bool)>) {
        let Some(at) = self.take_placeholder(&p) else { return };
        let StmtKind::Block(b) = &p.st.kind else { return };
        let Some(over) = &b.over else { return };
        let named: Vec<(&Name, &Ref)> = over.walks().collect();
        for ((var, chain), (_, closed)) in named.iter().zip(&walks) {
            if b.kind.wraps() && !closed {
                // a solid's faces are a set of names and no walk: nothing about them closes
                let alias = self.alias_table();
                let sc = self.pending_scope(&p);
                if self.look(&alias).find(chain, &sc).is_some_and(|(abs, _)| self.solid_named(&abs)) {
                    let (name, var) = (ref_text(chain), &var.text);
                    self.err(Code::E103, chain.span, format!(
                        "`{name}` is a solid, and its faces stand in no order, so none is another's \
                         `next` and a `cycle` has nothing to close; write `repeat {var} in {name}`"));
                    return;
                }
                self.err(
                    Code::E103,
                    chain.span,
                    format!(
                        "`{}` is an open chain, and a `cycle` closes — its last edge's `next` \
                         would be its first; write `repeat {} in …`",
                        ref_text(chain),
                        var.text
                    ),
                );
                return;
            }
        }
        // a face carried whole (#357): its image, built where the block stood, and no copies
        if let Some(img) = &b.image {
            self.image_face(&p, img, &walks[0].0, at);
            return;
        }
        // walks run in step have a link of each in every copy, so as many links each — said by
        // what each walk is, which a word's formal names only as the word's own
        if let Some(k) = (1..walks.len()).find(|&k| walks[k].0.len() != walks[0].0.len()) {
            let alias = self.alias_table();
            let sc = self.pending_scope(&p);
            let what = |r: &Ref| self.stands_for(r, &sc, &alias)
                .map_or_else(|| ref_text(r), |a| public_path(&a));
            // the shorter walk's cure: a whole circle has no edge to name a point on
            let (short, long) = if walks[k].0.len() < walks[0].0.len() { (k, 0) } else { (0, k) };
            let round = walks[short].0.iter().any(|l| matches!(l, Link::Edge(r, sc)
                if self.named_in_full(&alias, r, sc)
                    .is_some_and(|n| self.edge_names.get(&n) == Some(&EntKind::Circle))));
            let cure = if round {
                format!("draw the whole circle of `{}` as {} arcs, one a link of the other",
                        what(named[short].1), walks[long].0.len())
            } else {
                "name a point on an edge in the shorter walk to split it".to_string()
            };
            let m = format!(
                "`{}` walks {} links and `{}` {}: walks run in step have as many links each — \
                 {cure}",
                what(named[0].1),
                walks[0].0.len(),
                what(named[k].1),
                walks[k].0.len()
            );
            self.err(Code::E080, named[k].1.span, m);
            return;
        }
        // a declaration of the body called what each copy calls its edge would hide it
        if named.iter().any(|(var, _)| self.declares(b, var)) {
            return;
        }
        let outer = std::mem::take(&mut self.out);
        self.aside.held = outer.len();
        // what the copies make is the document's statement's that met the block
        self.faces.at = p.at;
        self.faces.judged = p.by.clone();
        let b = b.clone();
        let vars: Vec<Name> = named.iter().map(|(v, _)| (*v).clone()).collect();
        let edges: Vec<(&Name, &[Link])> =
            vars.iter().zip(&walks).map(|(v, (l, _))| (v, l.as_slice())).collect();
        let n = walks[0].0.len();
        self.copies(&b, &p.st, &p.scope, &p.path, p.depth, n, &edges, None);
        let made = std::mem::replace(&mut self.out, outer);
        self.aside.held = 0;
        self.out.splice(at, made);
    }

    /// **What a name stands for where a block made it**: `e`, declared in a `cycle` or a `repeat`
    /// beside where it is read, is `e[0]`, `e[1]`, … in order, as many as the block made — and
    /// `a.s`, a member of the instances `a` it made, is `a[0].s`, `a[1].s`, … ([0.238]).  `None`
    /// for a name that is found as it stands, or that no block made.
    pub(super) fn copies_of(&self, alias: &BTreeMap<String, String>, r: &Ref, sc: &Scope)
        -> Option<Vec<Ref>> {
        let look = self.look(alias);
        // what is left past an instance is none of what it makes, and none of its copies' either
        let made = |c: &Ref| look.raw(c, sc)
            .is_some_and(|(abs, rest)| rest.is_empty() || !self.group_names.contains(&abs));
        if r.path.iter().any(|g| !matches!(g, Seg::Field(_))) || made(r) {
            return None;
        }
        // the index past the whole name first, then past each name it is a member of
        (0..=r.path.len()).rev().find_map(|at| {
            let copy = |k: usize| {
                let mut c = r.clone();
                c.path.insert(at, Seg::Index(k.to_string()));
                c
            };
            let copies: Vec<Ref> = (0..MAX_FLAT).map(copy).take_while(made).collect();
            (!copies.is_empty()).then_some(copies)
        })
    }

    /// **A face of a block's copies** (#243 L8): `face(e)`, `e` declared in a `cycle` or a
    /// `repeat` beside the face, is the face of `e[0]`, `e[1]`, … in order, as many as the block
    /// made — the count is the block's, never written, so a face over a walk of any length is one
    /// statement (`copies_of`).  A name the face's scope finds as it stands is itself.
    fn faces_of_copies(&mut self, alias: &BTreeMap<String, String>) {
        let mut made: Vec<(usize, usize, Vec<Kid>)> = Vec::new();
        for (i, (st, _, sc)) in self.out.iter().enumerate() {
            let StmtKind::Decl(d) = &st.kind else { continue };
            if d.kind != EntKind::Face {
                continue;
            }
            for (j, kid) in d.children.first().into_iter().flatten().enumerate() {
                let Kid::Ref(r) = kid else { continue };
                if let Some(copies) = self.copies_of(alias, r, sc) {
                    made.push((i, j, copies.into_iter().map(Kid::Ref).collect()));
                }
            }
        }
        // spliced from the last, so an earlier kid's place is not moved by a later one
        for (i, j, copies) in made.into_iter().rev() {
            if let StmtKind::Decl(d) = &mut self.out[i].0.kind {
                d.children[0].splice(j..=j, copies);
            }
        }
    }

    /// Turn every reference into the absolute name of what it denotes.
    pub(super) fn resolve(&mut self) -> (Vec<crate::ir::Statement>, BTreeMap<String, String>) {
        let access = self.access.clone();
        let typed = std::rc::Rc::new(self.typed.clone());
        let scopes = self.out.iter_mut().map(|(_, _, sc)| sc);
        for sc in scopes.chain(self.aliases.iter_mut().map(|(_, _, sc)| sc)) {
            sc.access = access.clone();
            sc.typed = typed.clone();
        }
        // and the readings at an instant the pending blocks walked since the first settling
        self.settle_readings();
        let views = self.handed_views(&self.alias_table());
        if !views.is_empty() {
            std::rc::Rc::make_mut(&mut self.access).views = views;
            let scopes = self.out.iter_mut().map(|(_, _, sc)| sc);
            for sc in scopes.chain(self.aliases.iter_mut().map(|(_, _, sc)| sc)) {
                sc.access = self.access.clone();
            }
        }
        let mut alias = self.alias_table();
        self.faces_of_copies(&alias);
        self.threads(&alias);
        self.drawn_incidences(&alias);
        self.held_in_frames(&alias);
        self.names_as_values(&alias);
        let unturned = self.turned_names(&alias);
        let given: BTreeSet<String> = self.checks.paths.iter().map(|p| p.0.clone()).collect();
        let (failed, past) = self.check_aliases(&alias);
        // (what names no part of what is drawn stands for nothing, and is read as that, #1970)
        past.iter().for_each(|key| {
            alias.remove(key);
        });
        self.missing_walks(&alias, &failed);
        self.set_names(&alias, &failed);
        self.check_bindings(&alias, &failed);
        self.check_given(&alias, &failed);
        // what each instance was given, now that the aliases its arguments made are absolute
        for info in self.instances.iter_mut() {
            for (formal, actual) in info.ents.iter_mut() {
                *actual = alias.get(&format!("{}{formal}", info.prefix)).cloned();
            }
        }
        // and what each closed one is a function of (#566)
        self.bind_closed(&alias);
        let refused = self.refuse_dim_reads(&alias);
        // the names an ordinate's direction word could be read as as well (`shadowed`), and what a
        // sign turns round (#1897)
        let drawn = self.out.iter().filter_map(|(st, ..)| match &st.kind {
            StmtKind::Decl(d) if matches!(d.kind, EntKind::Axis | EntKind::Line) =>
                Some((d.name.key().text.clone(), d.kind)),
            _ => None,
        });
        let directions: BTreeMap<String, EntKind> = drawn.chain(self.given_directions()).collect();
        let opposites = std::cell::RefCell::new(BTreeMap::new());
        let about = self.resolve_rings(&alias, &directions, &opposites, &unturned);
        // what a ring's representative reads, judged once every declaration is resolved (E021),
        // and every circle's centre, which a circle about a ring's is judged by
        let mut judged: Vec<(String, Vec<Seen>)> = Vec::new();
        let mut centres: BTreeMap<String, Option<String>> = BTreeMap::new();
        let out = std::mem::take(&mut self.out);
        // a set drawn as an element is named as the element (#105)
        let sets: BTreeSet<String> =
            self.sets.made.keys().filter(|k| !self.sets.lowered.contains_key(*k)).cloned()
                .collect();
        // (a given body, #993, is one too, declared only once the walk is done: `Given::gives`)
        let solids: BTreeSet<String> = out.iter().filter_map(|(st, ..)| match &st.kind {
            StmtKind::Decl(d) if d.kind == EntKind::Solid => Some(d.name.key().text.clone()),
            _ => None,
        }).collect();
        self.standard.given.settled();
        let turned = super::opposites::Turned { directions: &directions, read: &opposites,
                                                said: &unturned };
        let mut flat = Vec::with_capacity(out.len());
        let (mut left_out, mut traced) = (BTreeSet::new(), false);
        let normals = std::cell::RefCell::new(std::mem::take(&mut self.normals));
        let charts = std::cell::RefCell::new(std::mem::take(&mut self.charts));
        let joints = std::cell::RefCell::new(std::mem::take(&mut self.joints));
        let quiet = std::cell::RefCell::new(std::mem::take(&mut self.quiet));
        let materials: BTreeSet<String> = self.materials.keys().cloned().collect();
        let unmade = self.unmade_by_refusal(&out, &alias, &sets, &solids, &failed, &materials);
        let hit = std::cell::Cell::new(false);
        let state = std::mem::take(&mut self.faces);
        let faces = super::queries::Read::of(&state);
        for (mut st, path, sc) in out.into_held().map(|b| *b) {
            // a refused relation is not emitted; a declaration is (a plane whose fold misspells
            // a name), so the error is the one said and not every reference to it after
            if !matches!(st.kind, StmtKind::Decl(_))
                && refused.iter().any(|r| st.span.lo <= r.lo && r.hi <= st.span.hi)
            {
                continue;
            }
            if let StmtKind::Relation(r) = &st.kind {
                // what a `path` formal was given, named by the formal in its component's body
                let on = |r: &Ref| r.path.is_empty()
                    && given.contains(&format!("{}{}", sc.prefix(), r.root.text));
                if r.form.written().is_some_and(|w| w.contact()
                    && w.ops.iter().any(on)) {
                    self.on_paths.insert((st.id, path.clone()));
                }
            }
            // the body a word acts on, given what has none, is said where the word is used (#1917)
            if let StmtKind::SolidRel(r) = &st.kind {
                let given = [&r.what, &r.body].into_iter()
                    .find_map(|r| self.no_body(r, &sc, &alias));
                if let Some((at, m)) = given {
                    self.once(Code::E103, at, m);
                    continue;
                }
            }
            let mut bad: Vec<(Code, Span, String)> = Vec::new();
            let seen = std::cell::RefCell::new(Vec::new());
            let look = self.look(&alias);
            let arguments = &self.words.arguments;
            let (sets, solids, failed) = (&sets, &solids, &failed);
            let (unresolved, probed) = (std::cell::Cell::new(false), Default::default());
            hit.set(false);
            let known = Known {
                look, sets, solids, failed, said: &self.sets.said, broken: &self.sets.broken,
                arguments, unresolved: &unresolved, normals: &normals, charts: &charts,
                joints: &joints, quiet: &quiet, materials: &materials, unmade: &unmade,
                hit: &hit, probed: Some(&probed), faces: &faces, turned: &turned,
            };
            bad.extend(shadowed(&st, &sc, look, &directions));
            let along = undirected_along(&st, &sc, look);
            if self.sym.is_some() && along.is_some() {
                unresolved.set(true);
            }
            rewrite(&mut st.kind, &sc, known, &mut bad, &seen);
            if let StmtKind::Decl(d) = &st.kind {
                // a centre the circle names, or `None` for one it mints (`c.center`)
                if d.kind == EntKind::Circle {
                    let named = match d.children.first().and_then(|g| g.first()) {
                        Some(Kid::Ref(r)) => Some(ref_text(r)),
                        _ => None,
                    };
                    centres.insert(d.name.key().text.clone(), named);
                }
            }
            if let Some(ring) = sc.block.ring.as_ref().filter(|r| !r.turned) {
                // a seed is no relation: it may start a copy anywhere (Invariant H), and a plane
                // a point is drawn in is a place, not a position
                let mut free = Vec::new();
                if let StmtKind::Decl(d) = &st.kind {
                    if let Some(at) = &d.seed_at {
                        free.extend(std::iter::once(at.what.span).chain(at.toward.iter().chain(&at.along).map(|r| r.span)));
                    }
                    for kid in d.children.iter().flatten() {
                        if let Kid::Hint(crate::syntax::KidSeed { dir: Some(dir), .. }) = kid {
                            free.extend(dir.refs().map(|r| r.span));
                        }
                    }
                    // and a circle's normal seeded off geometry (#363 S6)
                    if let Some(crate::syntax::Normal::Seed(crate::syntax::KidSeed {
                        dir: Some(dir), ..
                    })) = &d.normal {
                        free.extend(dir.refs().map(|r| r.span));
                    }
                    free.extend(d.membership.plane().map(|r| r.span));
                    // and the frames it rides on carry every copy alike (#383)
                    let around = d.membership.rides().iter().chain(d.membership.stands());
                    free.extend(around.map(|r| r.span));
                }
                let mut seen = seen.into_inner();
                seen.retain(|s| !free.contains(&s.span));
                judged.push((ring.prefix.clone(), seen));
            }
            // a seed that reads geometry names it in the scope it was written in, and is read
            // on the sheet, where only absolute names mean anything — so it is rescoped as the
            // statement's references were.  Not in a trace block, whose kept texts are read
            // off the block's own variable table by the formals' names.
            if self.sym.is_none() {
                rescope_seeds(&mut st.kind, &sc, self.look(&alias), &mut bad);
            }
            let clean = bad.is_empty();
            // a relation word's body reading the frame of an instance it was given that has none
            // is said where the word is used, as its other faults are, and not in its definition
            // (#595)
            let used = match &st.kind {
                StmtKind::Relation(r) if r.word.is_some() => r.form.written().map(|w| w.word.span),
                _ => None,
            };
            for (code, span, msg) in bad {
                let inside = st.span.lo <= span.lo && span.hi <= st.span.hi;
                let span = match used {
                    Some(at) if code == Code::E111 && !inside => at,
                    _ => span,
                };
                // (said of an argument already, or of the same words in another copy)
                let diag = Diag::new(code, span, None, msg);
                match self.diagnostics.iter().any(|d| (d.code, d.span) == (code, span)
                                                  && d.message == diag.message) {
                    true => self.sets.errors += 1,
                    false => self.diagnostic(diag),
                }
            }
            // a set read at a point whose statement is not made says nothing of having none: why is
            // said, or its set of faces waits to be made (`some q in ends`, #1974)
            if (unresolved.get() || hit.get()) && !matches!(st.kind, StmtKind::Decl(_)) {
                let read: BTreeSet<String> = probed.into_inner();
                self.sets.refused.extend(read.into_iter().filter(|p| self.sets.probes.contains(p)));
            }
            // a relation reading what was said to name nothing is not stated: stated, it would
            // say so again.  What its number is, is the word's to say whatever it relates, and that
            // its direction is none (#1970)
            if unresolved.get() && !matches!(st.kind, StmtKind::Decl(_)) {
                let written = match &st.kind {
                    StmtKind::Relation(r) => r.form.written(),
                    _ => None,
                };
                for (at, why) in written.map(|w| self.misstated(w)).unwrap_or_default() {
                    self.once(Code::E103, at, why);
                }
                if let Some((code, at, why)) = along {
                    self.once(code, at, why);
                }
                left_out.insert(sc.owner.clone());
                continue;
            }
            // nor is anything a refused file leaves unmade, a declaration among them: what else
            // the statement says wrong of its own is said above (#993 stage 2)
            let named = |d: &Decl| unmade.contains(&d.name.key().text);
            if hit.get() || matches!(&st.kind, StmtKind::Decl(d) if named(d)) {
                continue;
            }
            // a curve of a drawn instance's point: the point's name is absolute now, and the
            // instance it belongs to is the innermost one whose component has the formal
            if let StmtKind::Decl(Decl { curve: Some(c), .. }) = &mut st.kind {
                traced = true;
                // (a face family's side is named by what made it, `Walk::swept_side`)
                let named = c.of.is_some();
                if let (CurveTarget::Drawn(r), true) = (&c.target, clean && !named) {
                    let abs = ref_text(r);
                    let running = self.parameter(&c.swept.text, &sc).map(|p| p.name.clone());
                    match self.owner_of(&abs, &c.swept.text) {
                        Some(of) => c.of = Some(of),
                        // a point of the drawing itself, followed along a declared parameter
                        // (#391 S4), the one its body declares: no instance
                        None if let Some(running) = running => {
                            c.swept.text = running;
                            c.of = Some(crate::syntax::CurveOf { instance: String::new(),
                                                                 point: abs });
                        }
                        None => self.err(
                            Code::E103,
                            r.span,
                            format!(
                                "`{abs}` is not a point of an instance whose component has a \
                                 numeric formal `{}`, and a curve is a point of a component \
                                 as one of its formals runs",
                                c.swept.text
                            ),
                        ),
                    }
                }
            }
            let turned = sc.block.ring.as_ref().is_some_and(|r| r.turned);
            match crate::ir::Statement::lower(st, path) {
                Ok(mut st) => {
                    st.turned = turned;
                    flat.push(st)
                }
                Err(d) => self.diagnostic(d),
            }
        }
        let waiting = faces.waiting();
        self.faces = state;
        if traced {
            self.checks.left_out.extend(left_out);
        }
        self.faces.repeats.extend(waiting.iter().map(|w| w.solid.clone()));
        self.faces.waiting.extend(waiting);
        self.judge_arguments(&alias, &mut judged);
        self.normals = normals.into_inner();
        self.charts = charts.into_inner();
        self.joints = joints.into_inner();
        self.quiet = quiet.into_inner();
        self.judge_rings(&about, judged, &centres);
        self.opposites.extend(opposites.into_inner());
        self.on_chains(&mut flat);
        (flat, alias)
    }

    /// **What a given file the kernel refused leaves unmade** (#993 stage 2): each given module
    /// whose file was refused (said once, at its `use`, E072), and — by what the statements'
    /// references resolve to, never by how they are spelled — every declaration made of one,
    /// and every one made of those in turn: a solid over it, a region solid whose probe's
    /// relation reads it (with its probe).  Nothing of them is stated, so nothing reading them
    /// says more; an unrelated fault in the same statement, or a name a scope cannot see, is
    /// still said.  A declaration over a name already said to name nothing (`failed`) is left
    /// unmade alike (#318), and a curve over an instance given what is no number (#1854).  Empty
    /// where there is none of these, and then nothing is walked.
    #[allow(clippy::too_many_arguments)]
    fn unmade_by_refusal(
        &self,
        out: &super::emitted::Emitted,
        alias: &BTreeMap<String, String>,
        sets: &BTreeSet<String>,
        solids: &BTreeSet<String>,
        failed: &BTreeSet<String>,
        materials: &BTreeSet<String>,
    ) -> BTreeSet<String> {
        let mut unmade = self.standard.given.refused_paths();
        // and what a call not made would have made is not there to read either (#317)
        unmade.extend(self.void_instances());
        unmade.extend(self.sets.unmade.iter().cloned());
        // nor is a set of faces not made, its solid's faces not named (#993)
        let faces = super::queries::Read::of(&self.faces);
        unmade.extend(faces.unmade());
        // nor is a solid over a set read deeper than one is, said where it was cut off (#1951)
        unmade.extend(self.sets.unplaced.iter().cloned());
        if unmade.is_empty() && failed.is_empty() && self.sets.said.is_empty()
            && self.sets.broken.is_empty() && !self.standard.given.any_several()
            && self.checks.unstated.is_empty()
            && !faces.waits_on(out.iter().map(|o| &o.0.kind)) {
            return unmade;
        }
        // each statement read again until nothing more is found unmade, against copies of what a
        // reading notes, so the reading that states the statements notes it once
        let (normals, charts, joints, quiet, opposites) = Default::default();
        // (whether what a sign turns has a direction is said by the reading that states them)
        let (none, said) = Default::default();
        let turned = super::opposites::Turned { directions: &none, read: &opposites, said: &said };
        // (a name two statements declare is left to be said so, E001: what the other makes stands)
        let mut twice = BTreeSet::new();
        let mut once = BTreeSet::new();
        for (st, ..) in out.iter() {
            if let StmtKind::Decl(d) = &st.kind {
                if !once.insert(d.name.key().text.as_str()) {
                    twice.insert(d.name.key().text.clone());
                }
            }
        }
        loop {
            let mut more = BTreeSet::new();
            for (st, _, sc) in out.iter() {
                let own = match &st.kind {
                    StmtKind::Decl(d) => Some(d.name.key().text.clone()),
                    _ => None,
                };
                if own.as_ref().is_some_and(|n| unmade.contains(n)) {
                    continue;
                }
                let (unresolved, hit, probed) = Default::default();
                let known = Known {
                    look: self.look(alias), sets, solids, failed, said: &self.sets.said,
                    broken: &self.sets.broken, arguments: &self.words.arguments,
                    unresolved: &unresolved, normals: &normals, charts: &charts,
                    joints: &joints, quiet: &quiet, materials, unmade: &unmade, hit: &hit,
                    probed: Some(&probed), faces: &faces, turned: &turned,
                };
                let mut kind = st.kind.clone();
                faces.clear();
                rewrite(&mut kind, sc, known, &mut Vec::new(), &Default::default());
                if !hit.get() && !self.over_unread(&kind) {
                    continue;
                }
                let read = probed.into_inner();
                // a point a set is measured at, or one a `some` binds, that a name for nothing
                // left with no place (#1908): what is measured from it is not made either
                if !faces.waited() {
                    more.extend(read.iter().filter(|p| !super::keys::is_probe(p)
                        && self.sets.probes.contains(p)).cloned());
                }
                let owners = read.into_iter()
                    .filter_map(|p| p.strip_suffix(super::keys::probe("").as_str()).map(String::from))
                    // (a solid with a term over its own faces is made without it, and its faces
                    // named so: that term stands on it)
                    .filter(|p| !faces.only_of(p));
                for n in own.into_iter().chain(owners) {
                    more.insert(super::keys::probe(&n));
                    more.insert(n);
                }
            }
            let before = unmade.len();
            // (a set of a file's parts is found to make no one body by being read, #1610)
            unmade.extend(self.standard.given.refused_paths());
            unmade.extend(more.into_iter().filter(|n| !twice.contains(n)));
            if unmade.len() == before {
                return unmade;
            }
        }
    }

    /// Each definition that came to no number and is written as a name alone, said now that every
    /// name is known (#318): one naming what is drawn (`O := std.origin`) says what it named and
    /// that it needs no second name, and any other what was found wrong as it was worked out.
    fn names_as_values(&mut self, alias: &BTreeMap<String, String>) {
        for (name, r, sc, mut said) in std::mem::take(&mut self.checks.named) {
            if let Some((what, own)) = self.link_named(alias, &r, &sc) {
                let write = match own {
                    Some(own) => format!("write `{own}`, its own name, where it is read, or hand \
                        that to a component as an argument"),
                    None => "hand the component that link itself as an argument"
                        .to_string(),
                };
                said.message = format!("`{}` is {what}, and `{name} := …` gives it no second name: \
                    {write}", ref_text(&r));
            } else if let Some(what) = self.what_is(alias, &r, &sc) {
                said.message = format!("`{0}` is {what}, and `{name} := …` gives it no second \
                    name: write `{0}` where it is read, or hand it to a component as an \
                    argument", ref_text(&r));
            } else if let Some((of, path)) = self.look(alias).find(&r, &sc)
                .filter(|(of, path)| !path.is_empty() && self.names_solid(of)) {
                // a path past a solid, which only the elaborator can tell for a face's (#1876)
                self.checks.past.push(super::NamedPast {
                    past: super::FacePast { of, path, at: said.span }, name, written: ref_text(&r),
                });
            }
            if !self.diagnostics.iter().any(|d| d.span == said.span && d.message == said.message) {
                self.diagnostic(said);
            }
        }
    }

    /// Each name a block or a set of faces runs over that names nothing (`Checks::missing`), said
    /// where it is written — but not one reading what is said already (`failed`): a word's operand
    /// is said at the use, and a definition that did not work out where it is defined, never at
    /// the word's own line (#1876).
    fn missing_walks(&mut self, alias: &BTreeMap<String, String>, failed: &BTreeSet<String>) {
        for (r, sc, (code, why)) in std::mem::take(&mut self.checks.missing) {
            if !self.look(alias).through_said(&r, &sc, failed) {
                self.once(code, r.span, why);
            }
        }
    }

    /// What `r`, a path past a chain, names by one of its links (#1908): `loop.r`, the link `r` of
    /// `loop` or a point of it, as a sentence says it, with what it is read by where `r` is
    /// written.  A link is a declaration of its own beside its chain, so that is its own name and no
    /// path past the chain; `None` for one nothing in reach names, a chain a component was given.
    fn link_named(&self, alias: &BTreeMap<String, String>, r: &Ref, sc: &Scope)
        -> Option<(String, Option<String>)> {
        let look = self.look(alias);
        let (abs, rest) = look.find(r, sc)?;
        let (first, part) = rest.split_first()?;
        let link = self.links_of(&abs)?.iter().find_map(|(l, sc)| look.find(l, sc)
            .filter(|(to, past)| past.is_empty() && to.rsplit('.').next() == Some(first)))?.0;
        let what = self.part_kind(&link, part)?.a();
        // beside the chain, by the path the chain is read by
        let written = ref_text(r);
        let chain = written.strip_suffix(&format!(".{}", rest.join(".")))?;
        let beside = chain.rsplit_once('.').map_or(String::new(), |(at, _)| format!("{at}."));
        let own = format!("{beside}{}", rest.join("."));
        let own = Some(own).filter(|n| look.find(&Ref::indexed(n, r.span), sc)
            .is_some_and(|(to, past)| to == link && past == part));
        Some((what.to_string(), own))
    }

    /// What `r` names where it is drawn, as a sentence says it: a set, a chain (#1892), an entity by
    /// its kind, or a point or an axis of one (`l.p1`, `f.u`) — `None` where it names nothing, or a
    /// number.
    pub(super) fn what_is(&self, alias: &BTreeMap<String, String>, r: &Ref, sc: &Scope)
        -> Option<String> {
        let (abs, rest) = self.look(alias).find(r, sc)?;
        if rest.is_empty() && self.is_face_set(&abs) {
            return Some("a set of faces".to_string());
        }
        if rest.is_empty() && self.sets.made.contains_key(&abs) {
            return Some("a set".into());
        }
        let chain = |st: &StmtKind| matches!(st, StmtKind::Chain(c) if c.name.key().text == abs);
        if rest.is_empty() && self.out.iter().any(|(st, ..)| chain(&st.kind)) {
            return Some("a chain".into());
        }
        self.part_kind(&abs, &rest).map(|k| k.a())
    }

    /// The kind of what `rest` reaches from what is declared as `abs`: a point or an axis of it
    /// (`l.p1`, `f.u`), or itself — `None` where it is a number, or nothing is declared so.
    pub(super) fn part_kind(&self, abs: &str, rest: &[String]) -> Option<EntKind> {
        past(self.declared_kind(abs)?, rest).ok()
    }

    /// The kind `abs` is declared as.
    fn declared_kind(&self, abs: &str) -> Option<EntKind> {
        self.out.iter().find_map(|(st, ..)| match &st.kind {
            StmtKind::Decl(d) if d.name.key().text == abs => Some(d.kind),
            _ => None,
        }).or_else(|| self.datum_kind(abs))
    }

    /// The kind of every declaration, by its absolute name: the first of a name.
    pub(super) fn declared_kinds(&self) -> BTreeMap<String, EntKind> {
        let mut kinds = BTreeMap::new();
        for (st, ..) in self.out.iter() {
            if let StmtKind::Decl(d) = &st.kind {
                kinds.entry(d.name.key().text.clone()).or_insert(d.kind);
            }
        }
        kinds
    }

    /// **Why `rest` past `abs`, which `name` reads in `sc`, is no number a dimension reads** (#1934),
    /// the one reading a statement's and a set's are told by: what it is, where it is drawn; that it
    /// is nothing, where what it is read past has no such part; or, of a number there is, that a
    /// traced body alone reads it.  `None` for what nothing here knows the kind of.
    pub(super) fn no_dimension(&self, name: &str, (abs, rest): (&str, &[String]), sc: &Scope,
                               alias: &BTreeMap<String, String>) -> Option<(Code, String)> {
        let is = |what: &str| (Code::E103, format!("`{name}` is {what}, not a number"));
        let nothing = || (Code::E101, super::values::undefined(name));
        if self.group_names.contains(abs) {
            return (!rest.is_empty()).then(nothing);
        }
        let r = Ref::indexed(name, Span::default());
        let Some(first) = rest.first() else {
            return self.what_is(alias, &r, sc).map(|what| is(&what));
        };
        if let Some(why) = self.past_face_set(abs, rest) {
            return Some(why);
        }
        if self.sets.made.contains_key(abs) {
            return Some(match crate::syntax::Member::of(first) {
                Some(m) => is(&format!("the {} of a set", m.word())),
                None => nothing(),
            });
        }
        // (a chain's link, by its own name)
        let link = self.links_of(abs).map(|links| links.iter().find_map(|(l, sc)| {
            self.look(alias).find(l, sc)
                .filter(|(to, past)| past.is_empty() && to.rsplit('.').next() == Some(first))
        }));
        let (abs, rest) = match &link {
            Some(None) => return Some(nothing()),
            Some(Some((to, _))) => (to.as_str(), &rest[1..]),
            None => (abs, rest),
        };
        Some(match self.declared_kind(abs) {
            Some(kind) => no_number_past(name, kind, rest),
            None => of_the_geometry(name),
        })
    }

    /// The names a line or an axis goes by that no statement of the walk declares: each formal
    /// typed one, whatever its call gives it, and the standard datums' own axes.
    fn given_directions(&self) -> Vec<(String, EntKind)> {
        let direction = |k: EntKind| matches!(k, EntKind::Axis | EntKind::Line);
        let formals = self.instances.iter().flat_map(|i| {
            self.prog.components[i.comp].formals.iter()
                .filter_map(|f| match f.ty {
                    Ty::Ent(k) if direction(k) => Some((format!("{}{}", i.prefix, f.name.text), k)),
                    _ => None,
                })
        });
        let datums = self.datums().into_iter().flat_map(|(comp, _)| &comp.body)
            .filter_map(|st| match &st.kind {
                StmtKind::Decl(d) if direction(d.kind) =>
                    Some((format!("std.{}", d.name.key().text), d.kind)),
                _ => None,
            });
        let over = self.formals.iter().filter(|(_, k)| direction(*k)).cloned();
        formals.chain(datums).chain(over).collect()
    }

    /// The kind of a standard datum (`std.origin`), which is declared after the document is walked,
    /// a frame's own by the world's of its name.
    pub(super) fn datum_kind(&self, abs: &str) -> Option<EntKind> {
        let (comp, _) = self.datums()?;
        let own = super::keys::frame_datum(abs).map(|(_, name)| name);
        let name = own.or_else(|| abs.strip_prefix("std."))?;
        comp.body.iter().find_map(|st| match &st.kind {
            StmtKind::Decl(d) if d.name.key().text == name => Some(d.kind),
            _ => None,
        })
    }

    /// Every alias a call or a use made, checked once every name is known: one naming a private
    /// member is E101; one naming nothing, a path past a set of faces (`skin.r`, #1890) among them,
    /// is said at the operand — the names said so (or left to `conform`) are the ones returned,
    /// not said again where a body reads them.
    /// Beside them, those past what is drawn (`past_drawn`).
    fn check_aliases(&mut self, alias: &BTreeMap<String, String>)
        -> (BTreeSet<String>, BTreeSet<String>) {
        // an operand a use wrote that names nothing is said there, once, and not again at every
        // place in the body that reads it (#103)
        // nor is a definition that did not work out, which was said where it is written, nor what a
        // call not made would have made (#317)
        let mut failed: BTreeSet<String> = self.checks.unworked.clone();
        failed.extend(self.void_instances());
        // a group's or a set's argument, and the formal it is given for
        let groups: BTreeMap<String, String> = self.checks.groups.iter()
            .map(|(k, ..)| (k.clone(), k.trim_end_matches(keys::GIVEN).to_string())).collect();
        let members: BTreeSet<String> = self.checks.group_fields.iter()
            .map(|(k, _)| k.clone()).collect();
        let (kinds, mut beyond) = (std::cell::OnceCell::new(), BTreeSet::new());
        let calls: BTreeMap<String, usize> = self.instances.iter().enumerate()
            .map(|(i, info)| (info.prefix.clone(), i)).collect();
        let mut judged = BTreeMap::new();
        for (key, r, sc) in self.aliases.clone() {
            let raw = self.look(alias).raw(&r, &sc);
            // read past what an interface declares (§8.1 [0.84]), as the argument is written
            let past = raw.as_ref().is_some_and(|(t, rest)| !rest.is_empty() && self.typed.contains_key(t));
            match self.found(raw) {
                // (handed on, it is said where it was first given)
                Some(_) if !beyond.is_empty() && read_through(&r, &sc, &beyond) => {
                    failed.insert(key.clone());
                    beyond.insert(key);
                }
                Some((target, rest)) => {
                    if let Some(member) = self.look(alias).private(&r, &sc, &target) {
                        self.once(Code::E101, r.span, format!("`{}` names `{member}`, which the \
                    language made for a statement and no source reads", ref_text(&r)));
                    } else if let Some(why) = self.look(alias).not_given(&r, &sc) {
                        self.once(Code::E101, r.span, why);
                    // a path past a set of faces names nothing (#1890), unless it was said where
                    // the name it is read through was given
                    } else if let Some((code, why)) = self.past_face_set(&target, &rest) {
                        if !self.look(alias).through_said(&r, &sc, &failed) {
                            self.once(code, r.span, why);
                        }
                        self.checks.voided.extend(groups.get(&key).cloned());
                        failed.insert(key);
                    // nor does a path past what is drawn to a part it has not (`ring.nosuch`), and
                    // what is the wrong kind of thing is nothing its call takes: said where it is
                    // given, whether the body reads it or not (#1970)
                    } else if self.words.arguments.contains(&key) || members.contains(&key) {
                        let kinds = kinds.get_or_init(|| self.declared_kinds());
                        let why = self.past_drawn(&key, &r, &sc, (&target, &rest), kinds, alias)
                            .or_else(|| self.unsuited_at(&key, &r, kinds, alias, &calls,
                                                         &mut judged));
                        if let Some((code, why)) = why {
                            self.once(code, r.span, why);
                            // (a group's member leaves the call unmade, as one for nothing does)
                            let whole = keys::given_for(&key).filter(|_| members.contains(&key));
                            self.checks.voided.extend(whole.map(str::to_string));
                            failed.insert(key.clone());
                            beyond.insert(key);
                        }
                    }
                }
                // a member of what is not there, which was said of it (#317), or a definition that did
                // not work out, handed on
                None if read_through(&r, &sc, &failed) => {
                    self.checks.voided.extend(groups.get(&key).cloned());
                    failed.insert(key);
                }
                // a member an interface asks for that its call did not give: said at the call
                // (`conform`), and not again where the body reads it
                None if key.rsplit_once('.').is_some_and(|(group, _)| self.typed.contains_key(group)) => {
                    failed.insert(key);
                }
                None if past || self.words.use_aliases.contains(&key) => {
                    let (code, why) = self.look(alias).missing(&r, &sc);
                    self.once(code, r.span, why);
                    failed.insert(key);
                }
                // a call's entity argument naming nothing is said at the argument, where the
                // fault is, and not at every place in the callee that reads its formal (#253)
                // — and a group's likewise (#317), its call not made at all
                None if self.words.arguments.contains(&key) || groups.contains_key(&key) => {
                    self.checks.voided.extend(groups.get(&key).cloned());
                    let (code, why) = match self.unseen(&key, &r, &sc, alias) {
                        Some(why) => (Code::E101, why),
                        None => self.look(alias).missing(&r, &sc),
                    };
                    self.once(code, r.span, why);
                    failed.insert(key);
                }
                None => {}
            }
        }
        // (and nothing is traced of a call so given)
        let calls = failed.iter().filter(|k| self.words.arguments.contains(*k)
            && !self.words.use_aliases.contains(*k)).cloned();
        self.checks.refused_formals.extend(calls);
        (failed, beyond)
    }

    /// Why `r`, given under `key` to a call, is the wrong kind of thing for the formal it is given
    /// for (`Walk::unsuited`); `calls` each by its prefix, and `judged` what was found of each so
    /// far.
    fn unsuited_at(&self, key: &str, r: &Ref, kinds: &BTreeMap<String, EntKind>,
                   alias: &BTreeMap<String, String>, calls: &BTreeMap<String, usize>,
                   judged: &mut BTreeMap<String, BTreeMap<String, EntKind>>)
        -> Option<(Code, String)> {
        let at = key.rfind('.')? + 1;
        let (prefix, formal) = key.split_at(at);
        if self.words.use_aliases.contains(key) {
            return None;
        }
        let drawn = |f: &str| alias.get(&format!("{prefix}{f}"))
            .and_then(|abs| self.drawn_kind(abs, kinds));
        let call = || calls.get(prefix).map(|i| &self.instances[*i]);
        if !judged.contains_key(prefix) {
            let found = call().map(|info| {
                let comp = &self.prog.components[info.comp];
                let given = comp.formals.iter()
                    .filter_map(|f| Some((f.name.text.clone(), drawn(&f.name.text)?))).collect();
                self.unsuited(comp, &given, &info.values).into_iter().collect()
            });
            judged.insert(prefix.to_string(), found.unwrap_or_default());
        }
        let wants = *judged[prefix].get(formal)?;
        Some((Code::E040, super::set_kinds::unsuited(&ref_text(r), drawn(formal)?, (formal, wants),
                                                 &call()?.component)))
    }

    /// The kind of what `abs` names, a thing drawn or a part of one.
    fn drawn_kind(&self, abs: &str, kinds: &BTreeMap<String, EntKind>) -> Option<EntKind> {
        if self.sets.made.contains_key(abs) {
            return None;
        }
        let ends = std::iter::once(abs.len()).chain(abs.rmatch_indices('.').map(|(at, _)| at));
        let (kind, end) = ends.filter_map(|end| {
            let name = &abs[..end];
            Some((kinds.get(name).copied().or_else(|| self.datum_kind(name))?, end))
        }).next()?;
        let rest: Vec<String> = abs[end..].split('.').skip(1).map(str::to_string).collect();
        past(kind, &rest).ok()
    }

    /// Why `r`, which is found as far as `target` and no further than `rest` of it, names nothing:
    /// that is drawn, and has no such part.  `None` where it may, or `rest` is a number it has and
    /// what it is given for, `key`, may take one; and where no author wrote it: a plane's own `u`,
    /// bound by `tangent(at:)`, is for the relation it was written for to refuse.
    fn past_drawn(&self, key: &str, r: &Ref, sc: &Scope, (target, rest): (&str, &[String]),
                  kinds: &BTreeMap<String, EntKind>, alias: &BTreeMap<String, String>)
        -> Option<(Code, String)> {
        let formal = key.rsplit('.').next().unwrap_or(key);
        if rest.is_empty() || crate::syntax::hidden(formal) {
            return None;
        }
        let kind = kinds.get(target).copied().or_else(|| self.datum_kind(target))?;
        let (k, at) = past(kind, rest).err()?;
        if rest[at] == crate::syntax::OPPOSITE || super::set_kinds::may_have(k, &rest[at]) {
            return None;
        }
        if has_number(k, &rest[at..]) {
            let words = &self.words;
            let entity = words.arguments.contains(key) && !words.use_aliases.contains(key);
            return entity.then(|| (Code::E103, bindings::no_entity(formal, &ref_text(r))));
        }
        Some(match k {
            EntKind::Frame | EntKind::Axis =>
                (Code::E040, crate::program::no_field(k, &rest[at])),
            _ => self.look(alias).missing(r, sc),
        })
    }

    /// The instances not made, each by its absolute name (`Checks::void`).
    pub(super) fn void_instances(&self) -> BTreeSet<String> {
        self.checks.void.iter().filter_map(|k| Some(k.rsplit_once('.')?.0.to_string())).collect()
    }

    /// Why a call's argument `r`, bound under `key`, names nothing where it is written, when that
    /// is because the call stands in a component, closed over its arguments, and the name is
    /// outside it (`std.top`): the component to take it as a formal, and the formal it was for.
    fn unseen(&self, key: &str, r: &Ref, sc: &Scope, alias: &BTreeMap<String, String>)
        -> Option<String> {
        // (what the component itself calls so is not outside it, #1865)
        if !sc.closed || sc.vals.hides(&format!("{}.", r.root.text)) {
            return None;
        }
        let open = Scope { closed: false, ..sc.clone() };
        self.found(self.look(alias).raw(r, &open))?;
        let (callee, formal) = key.rsplit_once('.')?;
        let named = |prefix: &str| self.instances.iter().find(|i| i.prefix == prefix)
            .map(|i| format!("`{}`", i.component));
        let caller = named(&sc.owner).unwrap_or_else(|| "this component".to_string());
        let callee = named(&format!("{callee}.")).unwrap_or_else(|| "the call".to_string());
        let what = ref_text(r);
        Some(format!(
            "{caller} cannot see `{what}`, given to {callee} for `{formal}`: a component is \
             closed over its arguments, so {caller} takes it as a formal of its own and passes \
             that on"
        ))
    }

    /// What each binding asked of what its alias reaches (`Checks`): a group member naming
    /// something, a group or a set formal given one, an interface's members, and a path
    /// formal's kind left for the elaborator (#251).
    fn check_bindings(&mut self, alias: &BTreeMap<String, String>, failed: &BTreeSet<String>) {
        for (key, span) in self.checks.group_fields.clone() {
            if alias.contains_key(&key) || failed.contains(&key) {
                continue;
            }
            // one written where a formal takes it is a member of the formal, and leaves its call
            // unmade as a group that names nothing does (#317)
            self.checks.voided.extend(keys::given_for(&key).map(str::to_string));
            let written = keys::said(&key);
            self.once(Code::E103, span, format!("group member `{written}` names no value or geometry"));
        }
        // a group formal takes a group or an instance, a set formal a set — a named one or a set
        // family's instance, which is both (`s.r` of a sphere) — so a set handed where members
        // are read is said at the call, not as a missing member far from it (#191)
        for (key, span, ty) in self.checks.groups.clone() {
            // one that names nothing is said already
            if failed.contains(&key) {
                continue;
            }
            let target = alias.get(&key);
            if ty == crate::syntax::Ty::Set {
                if !target.is_some_and(|t| self.sets.made.contains_key(t)) {
                    self.once(Code::E103, span, format!("`{}` wants a set", keys::said(&key)));
                    self.checks.voided.insert(key.trim_end_matches(keys::GIVEN).to_string());
                }
            } else if !target.is_some_and(|t| self.group_names.contains(t)) {
                let key = key.trim_end_matches(keys::GIVEN);
                self.once(Code::E103, span, format!(
                    "`{}` wants a group or layout instance", keys::said(key)));
                self.checks.voided.insert(key.to_string());
            }
        }
        // what each interface asks of the group or instance its formal was given (§8.1 [0.84]),
        // where it is one: whatever it is not was said just above
        for (key, span, shape, actual) in std::mem::take(&mut self.checks.interfaces) {
            let Some(target) = alias.get(&key).filter(|t| self.group_names.contains(*t)) else {
                continue;
            };
            self.conform(&shape, &target.clone(), &actual, alias, span);
        }
        // what each path formal was given, for the elaborator to judge by its kind (#251)
        for (key, span, formal) in std::mem::take(&mut self.checks.paths) {
            if let Some(target) = alias.get(&key) {
                self.checks.kinds.push(super::KindAsked {
                    target: target.clone(),
                    span,
                    ty: crate::syntax::Ty::Path,
                    what: formal,
                    asked: None,
                });
            }
        }
    }

    /// The statements refused (by where each read a name): those a name nothing declares
    /// refused as their numbers were settled, and those a dimension reading a number of the
    /// geometry, or a dotted name nothing declares, refuses here.
    fn refuse_dim_reads(&mut self, alias: &BTreeMap<String, String>) -> Vec<Span> {
        // a dimension reading a number of the geometry (`k.r`, `k.center.x`): the longest name
        // its path resolves to is a declaration, not an instance, with a field left over.  A
        // traced body reads one as a column of its curve (§6.5); here the expression graph would
        // mint it a free variable of its own, and a drawn instance and its own trace would
        // disagree about what the component says.  Refused, the statement is not emitted
        let mut refused: Vec<Span> = std::mem::take(&mut self.checks.refused);
        let frames: BTreeSet<String> = match self.checks.dim_reads.is_empty() {
            true => BTreeSet::new(),
            false => self.out.iter().filter_map(|(st, ..)| match &st.kind {
                StmtKind::Decl(d) if d.kind == EntKind::Frame => Some(d.name.key().text.clone()),
                _ => None,
            }).collect(),
        };
        for (name, span, sc, key) in std::mem::take(&mut self.checks.dim_reads) {
            let segs: Vec<&str> = name.split('.').collect();
            let r = Ref {
                root: Name { text: segs[0].to_string(), span },
                path: segs[1..].iter().map(|f| Seg::Field(Name::new(*f))).collect(),
                span,
            };
            // an unknown an instance left — a formal its call did not bind, `u.t.w` — is the one
            // dotted name a dimension may read that is no declaration's
            let known =
                || sc.prefixes.iter().any(|p| self.unknowns.contains_key(&format!("{p}{name}")));
            // a face family's station reads the geometry it was given as a traced body does
            // (#243 L1): held as that geometry stands at each station, never an unknown — but
            // not its own, which its solve moves
            let station = self.in_station(&sc);
            if let Some(why) = self.look(alias).not_given(&r, &sc) {
                refused.push(span);
                self.once(Code::E101, span, why);
                continue;
            }
            let found = self.look(alias).raw(&r, &sc);
            // a joint's value is its frame's movement, and any dimension reads it (#398 D)
            if let Some((abs, rest)) = &found {
                if *rest == [crate::constraints::JOINT_VALUE] && frames.contains(abs) {
                    let read = key.unwrap_or_else(|| format!("{}{name}", sc.instance_prefix()));
                    self.checks.joint_reads.insert(read, abs.clone());
                    continue;
                }
            }
            match found {
                Some((abs, rest)) if !rest.is_empty() && !self.group_names.contains(&abs)
                    && station.is_some() =>
                {
                    let station = station.unwrap();
                    if abs.starts_with(&station) {
                        refused.push(span);
                        self.err(Code::E103, span, format!(
                            "`{name}` is a number of the station's own geometry, which its solve \
                             moves: a station's dimension reads the geometry it was given"));
                    } else {
                        let read = key.unwrap_or_else(|| format!("{}{name}", sc.instance_prefix()));
                        self.held.reads.push((read, abs, rest));
                    }
                }
                // what is there and is no number, or has no such part (#1934): never an unknown of
                // its own making, as a dotted name nothing declares is not either
                Some((abs, rest)) if !rest.is_empty() && !self.group_names.contains(&abs)
                    || !known() =>
                {
                    if let Some((code, why)) = self.no_dimension(&name, (&abs, &rest), &sc, alias) {
                        refused.push(span);
                        self.once(code, span, why);
                    }
                }
                None if !known() => {
                    refused.push(span);
                    self.err(Code::E101, span, super::values::undefined(&name));
                }
                _ => {}
            }
        }
        refused
    }

    /// Each ring's centre, resolved (`Rings::infos`), by the prefix its copies' names start
    /// with.
    fn resolve_rings(&mut self, alias: &BTreeMap<String, String>,
                     directions: &BTreeMap<String, EntKind>,
                     opposites: &RefCell<BTreeMap<String, super::Opposite>>,
                     said: &BTreeSet<String>)
        -> BTreeMap<String, String> {
        // each ring's centre, resolved where the block stands — outside every copy — and the
        // block, by the prefix its copies' names start with
        let mut about: BTreeMap<String, String> = BTreeMap::new();
        for (prefix, r, sc, n, span) in std::mem::take(&mut self.rings.written) {
            let Some((abs, mut rest)) = self.look(alias).find(&r, &sc) else {
                let (code, why) = self.look(alias).missing(&r, &sc);
                self.err(code, r.span, why);
                continue;
            };
            let signs = super::opposites::signs(&mut rest);
            let mut resolved = r.clone();
            resolved.root = Name { text: abs.clone(), span: r.root.span };
            resolved.path = rest.iter().map(|f| Seg::Field(Name::new(f.as_str()))).collect();
            // (its copies read the axis there is, whichever way it is turned about, #1897)
            about.insert(prefix.clone(), ref_text(&resolved));
            if let Some(signs) = signs {
                let turned = super::opposites::Turned { directions, read: opposites, said };
                if let Err(why) = turned.round(&mut resolved, &abs, &rest, signs, &ref_text(&r)) {
                    if let Some((code, why)) = why {
                        self.err(code, r.span, why);
                    }
                    continue;
                }
            }
            let abs = ref_text(&resolved);
            let carried = self.carried_planes.keys().any(|k| abs.starts_with(k.as_str()))
                .then(|| self.prog.span_text(r.span).map_or_else(|| ref_text(&r), str::to_string));
            let n = n as u32;
            self.rings.infos.push(RingInfo { prefix, about: resolved, carried, n, span });
        }
        about
    }

    /// What a ring's representative reads through an argument, as written where the call
    /// stands, added to `judged`.
    fn judge_arguments(
        &self,
        alias: &BTreeMap<String, String>,
        judged: &mut Vec<(String, Vec<Seen>)>,
    ) {
        // an instance's entity argument and a use's operand, as written where the call stands:
        // the body reading it reads the name it is bound to, and is not judged again (#226)
        for (key, r, sc) in &self.aliases {
            let Some(ring) = sc.block.ring.as_ref().filter(|r| !r.turned) else { continue };
            let arguments = &self.words.arguments;
            if !arguments.contains(key) || through_argument(r, sc, arguments) {
                continue;
            }
            let look = self.look(alias);
            if let Some((abs, mut rest)) = look.find(r, sc) {
                // (turned round, it is the axis there is that every copy reads, #1897)
                rest.retain(|s| s != crate::syntax::OPPOSITE);
                // a relation word's operand, written in an instance declared in the ring, that
                // reads the datums of the frame the instance stands in — where the application
                // declares nothing, so it relates and builds nothing on them (#566)
                if self.words.use_aliases.contains(key) && sc.in_instance_of(ring)
                    && !self.words.declaring.iter().any(|p| key.starts_with(p.as_str()))
                    && look.reads_datum(r, sc, &abs, &rest) {
                    continue;
                }
                let seen = Seen { written: ref_text(r), span: r.span, abs: dotted(abs, rest) };
                judged.push((ring.prefix.clone(), vec![seen]));
            }
        }
    }

    /// E021: what a ring's representative reads must be what every turn of it would read alike —
    /// its own ring's entities (its own copy, or a neighbour by `next` and `prev`), the centre, a
    /// circle about the centre — or the copies would not be turns of it.  A value is no
    /// reference, and seeds and planes were set aside.  A relation of an instance declared in
    /// the ring may read the datums of the frame its body stands in (#566): the copy stands in
    /// that frame turned, so what it reads there is the representative's read turned.
    fn judge_rings(
        &mut self,
        about: &BTreeMap<String, String>,
        judged: Vec<(String, Vec<Seen>)>,
        centres: &BTreeMap<String, Option<String>>,
    ) {
        for (prefix, seen) in judged {
            let Some(centre) = about.get(&prefix) else { continue };
            for s in seen {
                if s.abs.starts_with(&prefix) {
                    // a copy reached by index reads the same copy from every turn
                    let by_turn = s.written.starts_with("next.") || s.written.starts_with("prev.");
                    if !by_turn && !s.abs.starts_with(&format!("{prefix}0.")) {
                        self.once(Code::E021, s.span, format!("`{}` is one copy of this `ring`, read \
                            alike from every copy: reach a neighbour by `next` or `prev`", s.written));
                    }
                    continue;
                }
                let invariant = s.abs == *centre
                    || centres.get(&s.abs).is_some_and(|c| c.as_ref() == Some(centre))
                    || centres.contains_key(&s.abs) && *centre == format!("{}.center", s.abs);
                if !invariant {
                    // one read through a frame's value (`flatten::valued`) is said as the source
                    // writes it (#1866)
                    let ring = self.rings.infos.iter().find(|i| i.prefix == prefix);
                    let centre = ring.and_then(|i| i.carried.as_ref()).unwrap_or(centre);
                    let written = match self.prog.span_text(s.span) {
                        Some(text) if s.written.starts_with('#') => text,
                        _ => &s.written,
                    };
                    self.once(Code::E021, s.span, format!("`{written}` is outside the `ring` and \
                        does not turn with it: from inside, only its centre `{centre}`, a circle \
                        about it and values may be read — pass what turns as part of the ring"));
                }
            }
        }
    }

    /// Whether `kind` declares a curve over an instance given what is no number
    /// (`Checks::refused_formals`), or over one whose body gives a call of its own one — unless
    /// for an unknown it reads, which the curve reads as a column and says for itself — or one a
    /// relation was left out of (`Checks::unstated`), or along a parameter of a drawing one was.
    fn over_unread(&self, kind: &StmtKind) -> bool {
        let StmtKind::Decl(Decl { curve: Some(c), .. }) = kind else { return false };
        let of = c.of.clone().or_else(|| match &c.target {
            CurveTarget::Drawn(r) => self.owner_of(&ref_text(r), &c.swept.text),
            CurveTarget::Anon(..) => None,
        });
        // (a point followed along a declared parameter is the whole drawing's, no instance's)
        let whole = of.as_ref().is_none_or(|o| o.instance.is_empty());
        if whole && matches!(c.target, CurveTarget::Drawn(_)) {
            return !self.checks.unstated.is_empty();
        }
        of.is_some_and(|of| !of.instance.is_empty() && (self.checks.refused_formals.iter().any(|n| {
            let formal = n.strip_prefix(&of.instance);
            formal.is_some_and(|f| !f.contains('.') || !self.checks.over_unknown.contains(n))
        }) || self.checks.unstated.iter().any(|n| n.starts_with(&of.instance))))
    }

    /// The instance a curve of the point `abs` is a curve *of*: the innermost drawn instance
    /// whose prefix the name starts with **and whose component declares `swept` as a numeric
    /// formal of its own** — so `o.i.t over u` sweeps `Outer`'s `u` when `Inner` has none, and
    /// `Inner`'s when it does.  One the call hands on as itself, `Inner(…, u: u)`, is `Outer`'s:
    /// run alone it would leave what else `Inner` is given over `u` standing at the drawn place.
    fn owner_of(&self, abs: &str, swept: &str) -> Option<crate::syntax::CurveOf> {
        let mut owners: Vec<&InstanceInfo> =
            self.instances.iter().filter(|i| i.drawn && abs.starts_with(&i.prefix)).collect();
        owners.sort_by_key(|i| std::cmp::Reverse(i.prefix.len()));
        let runs = |i: &InstanceInfo| self.prog.components[i.comp].formals.iter()
            .any(|f| f.name.text == swept && !matches!(f.ty, Ty::Ent(_) | Ty::Path | Ty::Group | Ty::Set));
        let mut at = owners.iter().position(|i| runs(i))?;
        while owners[at].handed.iter().any(|f| f == swept)
            && owners.get(at + 1).is_some_and(|i| runs(i)) {
            at += 1;
        }
        let i = owners[at];
        Some(crate::syntax::CurveOf {
            instance: i.prefix.clone(),
            point: abs[i.prefix.len()..].to_string(),
        })
    }
}

/// Why a block over solid `abs`'s faces (`repeat a in part.pad`) runs over none (W116, #760): its
/// path past the solid, `rest`, names none of the faces it lists (`paths`), eaten or not — said
/// with the steps the faces' names go on by past the longest of its beginnings any names, so a
/// step the document writes otherwise (`joint[0].pad` for `pad`) is shown.  `None` where it names
/// one: a block that lists none of those (a round over its own faces).  A step an index short of a
/// nested copy's is refused (E101).
pub(crate) fn names_no_face(abs: &str, rest: &[String], paths: &[crate::solid::faces::FacePath])
    -> Option<(Code, String)> {
    if paths.is_empty() || paths.iter().any(|f| f.matches(rest)) {
        return None;
    }
    // a nested copy with an index short names nothing, and is refused ([0.322])
    let of = public_path(abs);
    let asked = format!("{of}.{}", rest.join("."));
    let named: Vec<String> = paths.iter().map(|f| format!("{of}.{}", f.text())).collect();
    if let Some(m) = crate::vocab::misindexed(&asked, named.iter().map(String::as_str)) {
        return Some((Code::E101, format!("`{asked}` names no face of `{of}`: {m}")));
    }
    let k = (0..rest.len()).rev().find(|&k| paths.iter().any(|f| f.matches(&rest[..k])))?;
    let next: BTreeSet<&str> = paths.iter().filter(|f| f.matches(&rest[..k]))
        .filter_map(|f| f.segments().nth(k)).collect();
    let shown: Vec<&str> = next.iter().take(8).copied().collect();
    let more = if next.len() > shown.len() { ", …" } else { "" };
    let past: String = rest[..k].iter().map(|s| format!(".{s}")).collect();
    Some((Code::W116, format!("`{abs}.{}` names no face of `{abs}`, so nothing is made over its \
        faces: past `{abs}{past}` they are named by {}{more}", rest.join("."),
        crate::syntax::one_of(&shown))))
}
