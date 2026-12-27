//! **What a file of several solids gives, by name** (#1610): an assembly's parts where the file
//! stands them, or the loose solids of a file that relates none.
//!
//! The module's own name is the set of them all, and each is a name within it: `gearbox.housing`,
//! and through an assembly within the assembly `gearbox.input.gear`, `gearbox.input` being the set
//! of what is in that one.  The names are the file's, made ones the language can write (`spelt`);
//! one that is a path of the language's already, `bolt[0]` or `row[0].pin`, is that path
//! (`path_of`), so what this language wrote reads back by the names it had.  Several of one name
//! within one assembly are its copies, `gearbox.bolt[0]` on, in the file's order, and
//! `gearbox.bolt` the set of those; so are the solids of one product that has more than one, which
//! have no names of their own.  A path here is written as a document writes it.
//!
//! A part is its solid's B-rep moved where the file stands it, made when it is read, and a set of
//! several their union, made when *it* is read (`Given::body`): a file of a thousand parts costs
//! the reading of its solids and no more.

use super::{digest_bytes, Body, Given, Made};
use crate::brep::boolean::{self, Op};
use crate::brep::geom::Rigid;
use crate::brep::step_read;
use crate::brep::topo::Brep;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, OnceLock};

/// A name of a file of several solids: a part, or the set of those it is within or alike.
#[derive(Debug)]
pub struct Part {
    /// Its path within the module, as a document writes it: `input.gear`, `bolt[0]`.
    pub path: String,
    /// What the file calls it, as the file writes it.
    pub written: String,
    /// Whether it is one solid of the file's, and not a set of several.
    pub solid: bool,
    pub given: Arc<Given>,
}

impl Part {
    /// The name it is read by in a document using its module by `module`: a file of loose solids
    /// is indexed itself, `box[0]`.
    pub fn under(&self, module: &str) -> String {
        let dot = if self.path.starts_with('[') { "" } else { "." };
        format!("{module}{dot}{}", self.path)
    }
}

/// What `text` gives: its one solid, as the kernel read it, or each of its solids by name and the
/// set of them; or why it gives none, the kernel's refusal as it says it.
pub(super) fn read(text: &str, digest: u64, len: usize) -> Given {
    let whole = |body, parts| Given { digest, len, body, parts };
    let refused = |why: String| whole(Made::Read(Err(why)), Vec::new());
    if !crate::solid::EVALUATES {
        return refused(crate::solid::UNEVALUATED.into());
    }
    let a = match step_read::assembly(text) {
        Ok(a) => a,
        Err(why) => return refused(why.to_string()),
    };
    let breps: Vec<Arc<Brep>> = a.parts.into_iter().map(|p| Arc::new(p.brep)).collect();
    if let [one] = &a.components[..] {
        if one.uses.is_empty() {
            let body = Body::new(moved(&breps[one.part], &one.motion), digest);
            return whole(Made::Read(Ok(Arc::new(body))), Vec::new());
        }
    }
    let mut root = Node::default();
    // the solids of the root's own shape: by their products' names where those tell them apart
    let loose: BTreeSet<&str> = a.components.iter().filter(|c| c.uses.is_empty())
        .map(|c| c.name.as_str()).collect();
    for (k, c) in a.components.iter().enumerate() {
        let mut at = &mut root;
        for u in &c.uses {
            at = at.under(Key::Use(u.entity), &u.name);
        }
        if c.uses.is_empty() && loose.len() > 1 && !c.name.is_empty() {
            at = at.under(Key::Solid(k), &c.name);
        }
        at.solids.push(k);
    }
    let mut parts = Vec::new();
    let leaf = |k: usize, path: &str| {
        let c = &a.components[k];
        let body = Made::Stood(breps[c.part].clone(), c.motion, OnceLock::new());
        Arc::new(Given { digest: named(digest, path), len, body, parts: Vec::new() })
    };
    let all = root.listed(digest, "", &leaf, &mut parts);
    whole(Made::Union(all, OnceLock::new()), parts)
}

/// The digest a part at `path` is known by: the file's, and which of its bodies.
fn named(digest: u64, path: &str) -> u64 {
    digest_bytes(format!("{digest:016x}:{path}").as_bytes())
}

/// `b` where `by` stands it: the very B-rep, where that is where it is.
pub(super) fn moved(b: &Brep, by: &Rigid) -> Brep {
    if *by == Rigid::identity() { b.clone() } else { b.moved(by) }
}

/// The union of the bodies `of`, each with its path; why there is none names the one that would
/// not join.
pub(super) fn united(of: &[(String, Arc<Given>)], digest: u64) -> Result<Arc<Body>, String> {
    if !crate::solid::EVALUATES {
        return Err(crate::solid::UNEVALUATED.into());
    }
    let read = |g: &Arc<Given>| g.body().clone();
    let Some(((_, first), rest)) = of.split_first() else { return Err("it holds no solid".into()) };
    let first = read(first)?;
    if rest.is_empty() {
        return Ok(first);
    }
    let (mut all, mut known) = (first.brep().as_ref().clone(), None);
    for (path, g) in rest {
        let (joined, seen) = boolean::combined_known(&all, known.as_ref(), read(g)?.brep(), Op::Union, 0.0)
            .map_err(|why| format!("its parts do not make one body, at `{path}`: {why}"))?;
        (all, known) = (joined, Some(seen));
    }
    Ok(Arc::new(Body::new(all, digest)))
}

/// What a level of the file is told from the others beside it by.
#[derive(Clone, PartialEq)]
enum Key {
    /// A use of a product (`step_read::Occurrence::entity`).
    Use(u32),
    /// A solid of the root's own shape, by its place in the file.
    Solid(usize),
    /// A level no use is of, which the names of those in it say (`row` and `row[0]` of
    /// `row[0].pin`).
    Named(String),
}

/// A level of the file: an assembly, a part in one, or the file itself.
#[derive(Default)]
struct Node {
    /// What the file calls it, and what a document does before two of one name are told apart.
    written: String,
    name: String,
    /// The solids it is of itself (`Assembly::components`).
    solids: Vec<usize>,
    kids: Vec<(Key, Node)>,
}

/// The parts of a set, each with its path.
type Members = Vec<(String, Arc<Given>)>;

impl Node {
    /// The level `key` beneath this one, which the file calls `written`: past a level for each step
    /// but the last where that is a path (`path_of`).
    fn under(&mut self, key: Key, written: &str) -> &mut Node {
        let mut steps = path_of(written).unwrap_or_else(|| vec![spelt(written)]);
        let last = steps.pop().unwrap_or_default();
        steps.into_iter().fold(self, |at, s| at.within(Key::Named(s.clone()), &s, s.clone()))
            .within(key, written, last)
    }

    fn within(&mut self, key: Key, written: &str, name: String) -> &mut Node {
        let k = match self.kids.iter().rposition(|(k, _)| *k == key) {
            Some(k) => k,
            None => {
                self.kids.push((key, Node { written: written.to_string(), name, ..Node::default() }));
                self.kids.len() - 1
            }
        };
        &mut self.kids[k].1
    }

    /// **Every name at `path` and within it**, added to `out`, a set before what is in it; and the
    /// solids it comes to.
    fn listed(&self, digest: u64, path: &str, leaf: &dyn Fn(usize, &str) -> Arc<Given>,
              out: &mut Vec<Part>) -> Members {
        // (an index stands on what it is of, and a name past a dot: `bolt[0]`, `input.gear`)
        let under = |name: &str| match path.is_empty() || name.starts_with('[') {
            true => format!("{path}{name}"),
            false => format!("{path}.{name}"),
        };
        let one = |k: usize, path: String, out: &mut Vec<Part>| {
            let given = leaf(k, &path);
            out.push(Part { path: path.clone(), written: self.written.clone(), solid: true,
                            given: given.clone() });
            (path, given)
        };
        // a part of one solid is that solid
        if let ([k], [], false) = (&self.solids[..], &self.kids[..], path.is_empty()) {
            return vec![one(*k, path.to_string(), out)];
        }
        let place = out.len();
        let mut all: Members = self.solids.iter().enumerate()
            .map(|(n, &k)| one(k, under(&format!("[{n}]")), out)).collect();
        // what is beneath, by the name it has here, in the file's order of the first of each
        let mut names: Vec<(String, Vec<&Node>)> = Vec::new();
        let mut at: BTreeMap<String, usize> = BTreeMap::new();
        for (_, n) in &self.kids {
            let name = n.name.clone();
            let k = *at.entry(name.clone()).or_insert_with(|| {
                names.push((name, Vec::new()));
                names.len() - 1
            });
            names[k].1.push(n);
        }
        for (name, alike) in names {
            let path = under(&name);
            if let [n] = alike[..] {
                all.extend(n.listed(digest, &path, leaf, out));
                continue;
            }
            let (place, mut copies) = (out.len(), Members::new());
            for (k, n) in alike.iter().enumerate() {
                copies.extend(n.listed(digest, &format!("{path}[{k}]"), leaf, out));
            }
            out.insert(place, set(digest, path, &alike[0].written, copies.clone()));
            all.extend(copies);
        }
        if !path.is_empty() {
            out.insert(place, set(digest, path.to_string(), &self.written, all.clone()));
        }
        all
    }
}

/// The set of `of` at `path`.
fn set(digest: u64, path: String, written: &str, of: Members) -> Part {
    let given = Given { digest: named(digest, &path), len: 0,
                        body: Made::Union(of, OnceLock::new()), parts: Vec::new() };
    Part { path, written: written.to_string(), solid: false, given: Arc::new(given) }
}

/// What a solid's name has after a dot, that a part's cannot be: a face or a set of them, a
/// measure, or a datum.
pub(crate) const MEMBERS: [&str; 17] = ["faces", "side", "near", "far", "surface", "body", "volume", "area",
    "mass", "moment", "bounds", "centroid", "origin", "normal", "axes", "value", "std"];

/// **The steps of a file's name that is a path as this language writes one**, `peg[0]` or
/// `row[0].pin`, as it names what it writes itself: each name in it (`spelt`), each index a step.
/// `None` of any other, `M6 x 20` or `Part1.1`.
fn path_of(written: &str) -> Option<Vec<String>> {
    let mut steps = Vec::new();
    for field in written.trim().split('.') {
        let (name, mut indices) = field.split_at(field.find('[').unwrap_or(field.len()));
        if !crate::syntax::is_word(name) { return None }
        steps.push(spelt(name));
        while !indices.is_empty() {
            let (k, rest) = indices.strip_prefix('[')?.split_once(']')?;
            // (as the number is written, so no two are one)
            if k.parse::<u32>().ok()?.to_string() != k { return None }
            steps.push(format!("[{k}]"));
            indices = rest;
        }
    }
    Some(steps)
}

/// **A file's name for a part as the language can write it**: each character that no name holds an
/// underscore, one before a digit that would open it, and one after a name that is a word of the
/// language's or a member every solid has (`side` is `side_`).
pub fn spelt(written: &str) -> String {
    let mut s: String = written.trim().chars()
        .map(|c| if c.is_ascii_alphanumeric() || c == '_' { c } else { '_' }).collect();
    if s.is_empty() || s.starts_with(|c: char| c.is_ascii_digit()) {
        s.insert(0, '_');
    }
    let taken = !crate::syntax::is_name(&s) || crate::syntax::reserved_word(&s)
        || crate::constraints::is_operator(&s) || crate::expr::builtin(&s).is_some()
        || MEMBERS.contains(&s.as_str());
    if taken { s.push('_') }
    s
}
