//! **A given body read by its name** (#993 stage 2): `use bracket`, `bracket` a STEP file
//! (`modules::is_step`), contributes one thing, the body the file gives, named by the module's
//! whole path — `bracket`, `vendor.bracket` — and read by a file that `use`s it wherever a solid's
//! name is read.  It is a name of the document's root like a declaration's (`Walk::new` puts it
//! among `names`), read through the one lookup (`Lookup::raw`, which notes each read here), and
//! **what is not read is not there**: the solid is declared (`Walk::given_bodies`, one for each
//! place it stands) only once some statement has read it, so `use bracket` alone makes
//! nothing, and `part := solid(bracket)` one object, `part`, its stock the given body.
//!
//! **Where it stands** (#993 stage 5): its coordinates are read where it is, as a point's are.
//! The file's origin and axes are those of the innermost frame around the read — an `in f { … }`
//! block's, or the one a definition's instance stands in, whose axes `std.x` is there — and the
//! world's where there is none; and in a `ring` each copy's is the representative's turned.  A
//! plane of `std`'s (`in std.top { … }`) moves nothing.  So each place it is read is a body of
//! its own, named under that place (`Lookup::stands`), all of them over the one B-rep.  A set or a
//! body made of it, or one a definition is given, stands where it was made.  Under a drawn plane,
//! which is no frame, it is refused (E106) rather than left behind.
//!
//! A file the kernel refuses is said once, at the `use` (`program::words::given`, E072); its name
//! is still known here, so a read of it says nothing more, and nothing is declared for it.

use super::resolve::Lookup;
use super::{InPlane, Scope, Walk};
use crate::program::Code;
use crate::syntax::{Decl, DeclName, GivenAt, Name, Program, Ref, Span, Stmt, StmtId, StmtKind, Sweep};
use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

/// The given modules a walk reads, and what it has read of them.  Shared by every clone of the
/// lookup's context (`Datums`), so no read is lost.
#[derive(Clone, Default)]
pub(super) struct Given {
    /// Each given module, by path: its index, the files that `use` it, and what its file gave.
    modules: BTreeMap<String, Module>,
    /// Every `in` block of the document and its modules: what each covers of the text, and the
    /// frame as written.  A solid or a claim in one keeps no other word of it.
    blocks: Rc<Vec<(u32, u32, Ref)>>,
    /// Every place a given body has been read at, by the name it has there.
    stood: Rc<RefCell<BTreeMap<String, Stood>>>,
    /// Those the statements read, once they are resolved (`Given::settled`).
    read: Rc<RefCell<BTreeSet<String>>>,
    /// Each read refused (where it is written): the path, and the plane it is under.
    misplaced: Rc<RefCell<BTreeMap<Span, (String, String)>>>,
}

/// A given body where it is read: its module's path, and the frame it stands in (absolute; `None`
/// for the world's).
#[derive(Clone)]
struct Stood {
    path: String,
    frame: Option<String>,
}

#[derive(Clone)]
struct Module {
    k: usize,
    files: BTreeSet<Option<usize>>,
    file: std::sync::Arc<crate::modules::Given>,
}

impl Module {
    /// Whether the kernel refused its file.
    fn refused(&self) -> bool {
        self.file.body.is_err()
    }
}

impl Given {
    /// The given modules of `prog`, and the files that use each: what the walk reads.
    pub(super) fn new(prog: &Program) -> Given {
        let mut modules = BTreeMap::new();
        for (k, m) in prog.modules.iter().enumerate() {
            let Some(g) = &m.given else { continue };
            let files = std::iter::once(None).chain((0..prog.modules.len()).map(Some))
                .filter(|&f| prog.uses_of(f).contains(&m.name.as_str()))
                .collect();
            modules.insert(m.name.clone(), Module { k, files, file: g.clone() });
        }
        if modules.is_empty() {
            return Given::default();
        }
        let blocks = prog.frames.iter()
            .map(|b| (b.header.lo, b.close.hi, b.plane.clone())).collect();
        Given { modules, blocks: Rc::new(blocks), ..Given::default() }
    }

    /// The paths the document's root reads by name: each given module the document `use`s.
    pub(super) fn document_names(&self) -> impl Iterator<Item = &String> {
        self.modules.iter().filter(|(_, m)| m.files.contains(&None)).map(|(p, _)| p)
    }

    /// `segs` read in `sc` where nothing by name answers it — a closed body's — as a given
    /// body its file `use`s: the longest path that is one, and the rest past it.
    pub(super) fn used(&self, segs: &[String], sc: &Scope) -> Option<(String, Vec<String>)> {
        (1..=segs.len()).rev().find_map(|take| {
            let path = segs[..take].join(".");
            let m = self.modules.get(&path)?;
            m.files.contains(&sc.module).then(|| (path, segs[take..].to_vec()))
        })
    }

    /// Whether `r`, read in `sc`, found to name `abs`, is a given module's own path as written: a
    /// formal given a body, or a word's operand, is written otherwise and names the one it was
    /// given.
    pub(super) fn written(&self, abs: &str, r: &Ref, sc: &Scope) -> bool {
        self.modules.get(abs).is_some_and(|m| m.files.contains(&sc.module))
            && super::resolve::under_member(&super::resolve::read_segments(r).join("."), abs)
    }

    /// Whether `name` is a given body's where it has been read, which is then read again.
    pub(super) fn known(&self, name: &str) -> bool {
        let known = self.stood.borrow().contains_key(name);
        if known {
            self.read.borrow_mut().insert(name.to_string());
        }
        known
    }

    /// `name` read: where it is a given module's path, the body as its file has it, at the world.
    pub(super) fn at_home(&self, name: &str) {
        if self.modules.contains_key(name) {
            let home = Stood { path: name.to_string(), frame: None };
            self.stood.borrow_mut().entry(name.to_string()).or_insert(home);
            self.read.borrow_mut().insert(name.to_string());
        }
    }

    /// The names are about to be resolved for good, every frame known: a place noted while the
    /// walk still met them is read only where a statement reads it now.
    pub(super) fn settled(&self) {
        self.read.borrow_mut().clear();
        self.misplaced.borrow_mut().clear();
    }

    /// Whether the document uses a file's body at all.
    pub(super) fn any(&self) -> bool { !self.modules.is_empty() }

    /// Whether `name` is a given body's, its body a solid however its file was read: what a
    /// reading at an instant of it places (`Walk::settle_readings`).
    pub(super) fn gives(&self, name: &str) -> bool {
        self.modules.contains_key(name) || self.stood.borrow().contains_key(name)
    }

    /// The paths of the given modules the walk reads whose file the kernel refused: names a
    /// read of finds, and nothing is declared for (`Walk::unmade_by_refusal`).
    pub(super) fn refused_paths(&self) -> BTreeSet<String> {
        self.modules.iter().filter(|(_, m)| m.refused()).map(|(p, _)| p.clone()).collect()
    }

    /// Whether `path` is a given module whose file the kernel refused: a name known, read
    /// silently, since the refusal is said at the `use`.
    pub(super) fn refused(&self, path: &str) -> bool {
        self.modules.get(path).is_some_and(Module::refused)
    }
}

/// What an `in` around a read is to where a given body stands.
enum Around {
    /// The frame it stands in: named itself, or by a datum of its own (`in f.top`).
    Frame(String),
    /// A plane of the world, or a name said to be nothing: it moves nothing.
    Nothing,
    /// A drawn plane, which has no origin and axes of its own to stand a body by.
    Plane,
}

impl Lookup<'_> {
    /// **A given body read by name where it stands** (`flatten::given`): the module at `path` read
    /// by `r` in `sc`, under the name it has there — its own at the world, else one under the
    /// instance or the `ring`'s copy it is read in, and the `in` block's frame where one is nearer
    /// — noted, so it is declared.
    pub(super) fn stands(&self, path: String, r: &Ref, sc: &Scope) -> String {
        let given = &self.standard.given;
        if given.refused(&path) {
            return path;
        }
        // the `in`s around the read, innermost first: its own text's, then its instance's
        let at = r.span.lo;
        let mut blocks: Vec<_> = given.blocks.iter().filter(|(lo, hi, _)| *lo <= at && at < *hi)
            .collect();
        blocks.sort_by_key(|(lo, hi, _)| hi - lo);
        let outer = sc.stands.as_deref().map_or(&[][..], Vec::as_slice);
        let around = blocks.iter().map(|(.., p)| (p, None))
            .chain(outer.iter().rev().map(|ip| (&ip.plane, Some(ip))));
        let mut stood: Option<(String, bool)> = None;
        for (plane, of) in around {
            match self.around(plane, of, sc) {
                Around::Nothing => {}
                Around::Frame(f) => {
                    stood = Some((f, of.is_none()));
                    break;
                }
                Around::Plane => {
                    given.misplaced.borrow_mut().entry(r.span)
                        .or_insert((path.clone(), crate::syntax::ref_text(plane)));
                    return self.noted(path.clone(), Stood { path, frame: None });
                }
            }
        }
        // the instance whose body it is read in: the outermost scope a closed body sees
        let home = sc.stands.as_ref().and(sc.prefixes.last()).map_or("", String::as_str);
        // a copy of a ring written in this body, else the body's own
        let copy = sc.block.ring.as_ref().filter(|g| g.prefix.starts_with(home)).and_then(|g| {
            sc.prefixes.iter().find(|p| p.strip_prefix(g.prefix.as_str())
                .and_then(|k| k.strip_suffix('.'))
                .is_some_and(|k| !k.is_empty() && k.bytes().all(|b| b.is_ascii_digit())))
        });
        let place = copy.map_or(home, String::as_str);
        let name = match &stood {
            Some((f, true)) => {
                super::keys::stood(place, f.strip_prefix(home).unwrap_or(f), &path)
            }
            _ => format!("{place}{path}"),
        };
        self.noted(name, Stood { path, frame: stood.map(|(f, _)| f) })
    }

    fn noted(&self, name: String, stood: Stood) -> String {
        let given = &self.standard.given;
        given.stood.borrow_mut().insert(name.clone(), stood);
        given.read.borrow_mut().insert(name.clone());
        name
    }

    /// What `in plane` is to a body read under it: written in the body `sc` is in, or, `of`, where
    /// an instance around it was called.
    fn around(&self, plane: &Ref, of: Option<&InPlane>, sc: &Scope) -> Around {
        if plane.root.text == "std" && plane.path.len() == 1 {
            return Around::Nothing;
        }
        let read = match of {
            Some(ip) => self.raw(plane, &Scope { stands: None, ..Scope::written_at(ip, sc) }),
            None => self.raw(plane, sc),
        };
        let Some((abs, _)) = read else { return Around::Nothing };
        if self.frame(&abs) {
            return Around::Frame(abs);
        }
        match super::keys::frame_datum(&abs) {
            Some((f, _)) => Around::Frame(f.to_string()),
            None if abs.starts_with("std.") => Around::Nothing,
            None => Around::Plane,
        }
    }
}

impl Walk<'_> {
    /// **The given bodies read**, declared: one solid for each place one is read at, its
    /// definition the file's reading and the frame and the turns it stands by (`Sweep::Given`),
    /// its statement the document's `use` — and each refused read said where it is written.  Read
    /// once the walk has resolved every reference, so every read is known; what each declaration
    /// reads is absolute already, so it is lowered as it stands.  With them, each read refused, by
    /// where it is read: the body's path (`Expansion::misplaced`).
    pub(super) fn given_bodies(&mut self)
        -> (Vec<crate::ir::Statement>, BTreeMap<Span, String>) {
        let given = self.standard.given.clone();
        let misplaced = std::mem::take(&mut *given.misplaced.borrow_mut());
        let mut refused = BTreeMap::new();
        for (span, (path, plane)) in misplaced {
            self.once(Code::E106, span, format!(
                "`{path}` is the body a file gives, which stands in a frame by its origin and its \
                 axes, and this reads it under `in {plane}`, a plane and no frame: read it in a \
                 frame (`in (f := frame) {{ … }}`), or outside `{plane}`"));
            // declared all the same, so nothing reading it says more than this
            refused.insert(span, path);
        }
        // each ring's turn of the copy a name is under, outermost first: but of one its frame is
        // declared in, whose own turn the frame has
        let mut rings: Vec<&super::RingInfo> = self.rings.infos.iter().collect();
        rings.sort_by_key(|r| r.prefix.len());
        let turns = |name: &str, frame: Option<&str>| -> Vec<(Ref, u32, u32)> {
            rings.iter().filter_map(|r| {
                let (k, _) = name.strip_prefix(&r.prefix)?.split_once('.')?;
                let copy = format!("{}{k}.", r.prefix);
                let k: u32 = k.parse().ok()?;
                (k > 0 && !frame.is_some_and(|f| f.starts_with(&copy)))
                    .then(|| (r.about.clone(), k, r.n))
            }).collect()
        };
        let mut made = Vec::new();
        for (n, name) in given.read.borrow().iter().enumerate() {
            let at = &given.stood.borrow()[name];
            let Some(m) = given.modules.get(&at.path).filter(|m| !m.refused()) else { continue };
            let via = self.prog.modules[m.k].via;
            let frame = at.frame.as_ref().map(|f| Ref {
                root: Name { text: f.clone(), span: via }, path: Vec::new(), span: via });
            let turns = turns(name, at.frame.as_deref());
            let d = Decl {
                kind: crate::model::EntKind::Solid,
                seed: Vec::new(),
                seed_text: Vec::new(),
                sweep: Some(Sweep::Given(Box::new(GivenAt { file: m.file.clone(), frame, turns }))),
                ..Decl::point(DeclName::Written(Name { text: name.clone(), span: via }), [0.0; 2],
                              None)
            };
            // an identity no statement of the document, a module or a set's foot is minted
            let id = StmtId(crate::modules::GIVEN_STMTS + n as u32);
            let st = Stmt { id, kind: StmtKind::Decl(d), span: via, chained: Default::default() };
            made.push(crate::ir::Statement::lower(st, Vec::new()));
        }
        let made = made.into_iter().filter_map(|st| st.map_err(|d| self.diagnostic(d)).ok());
        (made.collect(), refused)
    }
}
