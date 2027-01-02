//! Source text, byte spans, statement identities, and program traversal.

use super::{Chained, Component, InBlock, Ref, Span, Stmt, StmtKind, WordDef};
use crate::constraints::Fixity;
use std::collections::BTreeMap;

/// How long a program may be.  A document is untrusted input and `wasm32-unknown-unknown` aborts
/// rather than unwinding, so the size is checked here rather than left to an allocator.
pub const MAX_TEXT: usize = 1 << 20;

/// How many statements one may hold.
pub const MAX_STMTS: usize = 100_000;

/// 1-based line and column at a byte offset.  Columns count characters, not bytes, because that
/// is what an editor's caret does.
pub fn line_col(text: &str, off: u32) -> (u32, u32) {
    let off = (off as usize).min(text.len());
    let head = &text[..off];
    let line = 1 + head.bytes().filter(|&b| b == b'\n').count() as u32;
    let bol = head.rfind('\n').map(|i| i + 1).unwrap_or(0);
    (line, 1 + text[bol..off].chars().count() as u32)
}

/// A name as it was written, and where.
#[derive(Clone, Debug, PartialEq)]
pub struct Name {
    pub text: String,
    pub span: Span,
}

impl Name {
    pub fn new(text: impl Into<String>) -> Name {
        Name { text: text.into(), span: Span::default() }
    }
}

/// A statement's identity, minted by whoever built it and **preserved by every edit**.  Not a
/// position: inserting a statement above must not renumber one a caller is holding on to, since a
/// selection outlives the elaboration that resolved it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct StmtId(pub u32);

/// A whole program.  It owns its text, and every `Span` in it indexes that text — which is why
/// source edits reparse their result. `render_flat` is a canonical export of the flat subset.
#[derive(Clone, Debug, Default)]
pub struct Program {
    pub(super) text: String,
    /// One, anonymous, in the flat subset; `component` is a parser addition rather than a change
    /// of shape.  A module's components stand here too once `modules::link` has run, before the
    /// root, each saying which module it came from.
    pub components: Vec<Component>,
    /// The `in PLANE { … }` blocks' own text (§6.7).  Their statements are hoisted into the
    /// body at parse, so nothing but the header and the brace is the block's, and this is
    /// where `edit::remove` finds them when the plane goes.
    pub in_blocks: Vec<InBlock>,
    /// Every `in` block, wherever it stands — a component's or a block's among them, and once
    /// `modules::link` has run every module's: what frame a statement's text stands in, for one
    /// that keeps no word of it (a solid, #993: `flatten::given`).
    pub frames: Vec<InBlock>,
    /// Optional file-level `preview { … }`. Its statements join the root solve, but are
    /// omitted when the file is imported. The span includes the keyword and braces.
    pub preview: Option<Span>,
    /// `use engine.crank` — the modules the document asks for (§14.4), in written order.  What a
    /// name resolves to is the host's business (`modules::link`): the core takes text and has
    /// no filesystem.
    pub uses: Vec<Use>,
    /// The relation words defined at the top of a file (`a horizontal b := a level(v) b`, §9.9):
    /// the document's own, then each module's once `modules::link` has run, each saying which
    /// file it was written in.
    pub words: Vec<WordDef>,
    /// The interfaces defined at the top of a file (`interface Gear { … }`, §8.1 [0.84]): the
    /// document's own, then each module's once `modules::link` has run, each saying which file
    /// it was written in.
    pub interfaces: Vec<super::Interface>,
    /// **The imported words whose place in a chain the text does not say** (§9.9), each with the
    /// link before it: after a joint's `->` or its word, and before an element, `-> hz (k :=
    /// line)` and `-> sq (k := line)` read the same, and whether the word states something of the
    /// element or relates it to the link before is its definition's to say.  Read as the
    /// element's own, and settled once the modules are linked (`settle_words`), which leaves none.
    pub(crate) unsettled: Vec<(StmtId, Ref)>,
    /// The modules linked in, in the order they were resolved.  Each one's text is kept, so a
    /// re-parse of the document (`retext`) can link again without asking the host.
    pub modules: Vec<Module>,
    /// The numbers of a file each function's call, written out (#825), reads by a name of that
    /// file (`crate::numbers::Written`).  Empty but in the program `numbers::written_out` makes.
    pub(crate) written: crate::numbers::Written,
    /// Whose each file's plain numbers are, in the program `own_units::said` makes.
    pub(crate) homes: crate::own_units::Homes,
    pub(super) next_stmt: u32,
}

/// `use engine.crank` — a module the document reads its components from — and, in brackets,
/// the names it reads bare: `use std.place (horizontal, vertical)` (§14.4 [0.48]).
#[derive(Clone, Debug)]
pub struct Use {
    /// The dotted name as written, `engine.crank`.
    pub name: String,
    pub span: Span,
    /// The names imported bare, as written; empty for a `use` that imports none.
    pub names: Vec<Name>,
}

/// A linked module. Spans use virtual offsets: document text, then modules separated
/// by one-byte gaps. `Program::source_at` maps an offset to its source.
#[derive(Clone, Debug)]
pub struct Module {
    pub name: String,
    pub text: String,
    /// The offset this module's text starts at in the virtual text.
    pub base: usize,
    /// The `use` in the **document** that brought it in — directly, or through another module —
    /// which is where a diagnostic inside it is shown to a reader of the document.
    pub via: Span,
    /// The module's own top-level body: its `param`s are what its components may read (§6.3).
    /// Nothing else in it is drawn — a module's drawing is its own.
    pub root: Component,
    /// The modules this one `use`s, whose params its file reads in turn, and the names each
    /// imports bare.
    pub uses: Vec<Use>,
    /// Whether the file has a `preview { … }`: a drawing of its own, where the dimensions its
    /// components state are drawn rather than in a document using them (`Constraint::elsewhere`).
    pub previewed: bool,
    /// **What was read from a given module's file** (#993 stage 2, `modules::is_step`): `None` for
    /// a Solvent module.  A given module's `text` is empty, its `root` and `uses` too; what its
    /// file gave is here, shared with every program linked from it, and its file's text is the
    /// host's.
    pub given: Option<std::sync::Arc<crate::modules::Given>>,
    /// The unit the file's plain numbers are in (`own_units::file`); `None` for a given module,
    /// and a file of `std` that names none.
    pub unit: Option<String>,
}

impl Program {
    pub fn new() -> Program {
        Program {
            text: String::new(),
            components: vec![Component::default()],
            in_blocks: Vec::new(),
            frames: Vec::new(),
            preview: None,
            uses: Vec::new(),
            words: Vec::new(),
            interfaces: Vec::new(),
            unsettled: Vec::new(),
            modules: Vec::new(),
            written: Default::default(),
            homes: Default::default(),
            next_stmt: 0,
        }
    }

    /// The id the next statement minted into this program takes — what a module's statements
    /// are numbered from, so no two statements in one program share an id.
    pub fn next_stmt(&self) -> u32 {
        self.next_stmt
    }

    pub(crate) fn set_next_stmt(&mut self, n: u32) {
        self.next_stmt = n;
    }

    /// Where the virtual text ends: the offset the next module linked in starts at.
    pub fn virtual_len(&self) -> usize {
        match self.modules.last() {
            Some(m) => m.base + m.text.len() + 1,
            None => self.text.len() + 1,
        }
    }

    /// Which text an offset is in — the document (`None`) or a module — and the offset in it.
    pub fn source_at(&self, off: usize) -> (Option<usize>, usize) {
        // the modules stand in the order of their bases: the last that starts by `off`, or none
        let k = self.modules.partition_point(|m| m.base <= off).checked_sub(1);
        match k.map(|k| (k, &self.modules[k])) {
            Some((k, m)) if off <= m.base + m.text.len() => (Some(k), off - m.base),
            _ => (None, off.min(self.text.len())),
        }
    }

    /// The characters a span covers, in whichever text it is in: the document's or a module's.
    pub fn span_text(&self, span: Span) -> Option<&str> {
        let (lo, hi) = (span.lo as usize, span.hi as usize);
        match self.source_at(lo) {
            (Some(k), at) => self.modules[k].text.get(at..at + hi.checked_sub(lo)?),
            (None, _) => self.text.get(lo..hi),
        }
    }

    /// Whether a span is in the document's own text — what a splice may touch.
    pub fn owns(&self, span: Span) -> bool {
        span.hi as usize <= self.text.len()
    }

    /// 1-based line and column of an offset, in whichever text it is in.
    pub fn line_col(&self, off: usize) -> (u32, u32) {
        match self.source_at(off) {
            (Some(k), local) => line_col(&self.modules[k].text, local as u32),
            (None, local) => line_col(&self.text, local as u32),
        }
    }

    /// A Solvent module's text by name, for a re-parse that links again without asking the host.
    /// A given module's file is the host's, which the program keeps no copy of (#993 stage 2):
    /// `relink` hands its reading on instead.
    pub fn module_text(&self, name: &str) -> Option<String> {
        let m = self.modules.iter().find(|m| m.name == name && m.given.is_none())?;
        Some(m.text.clone())
    }

    /// The text this program was last rendered or parsed from.  Every `Span` indexes it.
    pub fn text(&self) -> &str {
        &self.text
    }

    /// The root component — the one the drawing is.  The flat subset has exactly one.
    pub fn root(&self) -> &Component {
        self.components.last().expect("a program has a root")
    }

    pub fn root_mut(&mut self) -> &mut Component {
        self.components.last_mut().expect("a program has a root")
    }

    /// A fresh statement identity.  Monotonic, and never reused, so a caller holding one can only
    /// find the statement it named or nothing at all.
    pub fn mint(&mut self) -> StmtId {
        self.next_stmt += 1;
        StmtId(self.next_stmt)
    }

    pub fn push(&mut self, kind: StmtKind) -> StmtId {
        let id = self.mint();
        let st = Stmt { id, kind, span: Span::default(), chained: Chained::No };
        self.root_mut().body.push(st);
        id
    }

    /// The document's own component of that name — not one a module defines, which is reached
    /// by its qualified name (`resolve_component`).
    pub fn component(&self, name: &str) -> Option<&Component> {
        self.component_in(None, name)
    }

    /// The component `name` defined in `module` (`None`: the document's own).
    pub fn component_in(&self, module: Option<usize>, name: &str) -> Option<&Component> {
        self.components
            .iter()
            .find(|c| c.module == module && c.name.as_ref().is_some_and(|n| n.text == name))
    }

    /// The interface `name` defined in `module` (`None`: the document's own).
    pub fn interface_in(&self, module: Option<usize>, name: &str) -> Option<&super::Interface> {
        self.interfaces.iter().find(|f| f.module == module && f.name.text == name)
    }

    /// The modules a body read `from` the document (`None`) or a module may name: exactly the
    /// ones its own file `use`s (§14.4) — a module brought in by another is that one's business.
    pub fn uses_of(&self, from: Option<usize>) -> Vec<&str> {
        self.use_stmts(from).iter().map(|u| u.name.as_str()).collect()
    }

    /// The `use` statements of the document (`None`) or a module, as written.
    pub fn use_stmts(&self, from: Option<usize>) -> &[Use] {
        match from {
            None => &self.uses,
            Some(k) => self.modules.get(k).map_or(&[], |m| &m.uses),
        }
    }

    /// **The module a bare name is imported from** in the file `from` (§14.4 [0.48]): the first
    /// `use` whose brackets name it, and only a module that was linked.  Two imports of one name
    /// are refused where the second is written (`words::check`), so the first is the answer.
    pub fn imported(&self, name: &str, from: Option<usize>) -> Option<usize> {
        let u = self.use_stmts(from).iter().find(|u| u.names.iter().any(|n| n.text == name))?;
        self.module_named(&u.name)
    }

    /// The linked module of that path (`engine.parts`), by index.
    pub fn module_named(&self, path: &str) -> Option<usize> {
        self.modules.iter().position(|m| m.name == path)
    }

    /// The relation word `word` of that fixity defined in `module` (`None`: the document's own),
    /// by index into `words`.
    pub fn word_in(&self, module: Option<usize>, word: &str, fixity: Fixity) -> Option<usize> {
        self.words
            .iter()
            .position(|d| d.module == module && d.fixity == fixity && d.word.text == word)
    }

    /// **The relation word a statement writes, from where it is written** (§9.9): one its own
    /// file defines, else one a `use` of the file imports by name — of the same fixity, since an
    /// infix word and a prefix one of the same spelling are two words.  The index into `words`.
    pub fn resolve_word(&self, word: &str, fixity: Fixity, from: Option<usize>) -> Option<usize> {
        let find = |module| self.word_in(module, word, fixity);
        find(from).or_else(|| self.imported(word, from).and_then(|m| find(Some(m))))
    }

    /// **Whether an imported word relates two links or stands before the second** (§9.9), settled
    /// once what the files import is linked (`Program::unsettled`).  One defined both ways stands
    /// before the link, as a word of the language's that opens a link does; and past one that
    /// does, the rest of the link's words do too.
    pub(crate) fn settle_words(&mut self) {
        let table: BTreeMap<StmtId, Ref> = std::mem::take(&mut self.unsettled).into_iter().collect();
        if table.is_empty() {
            return;
        }
        let mut components = std::mem::take(&mut self.components);
        for c in &mut components {
            self.settle_body(&mut c.body, c.module, &table);
        }
        self.components = components;
        for k in 0..self.words.len() {
            let mut body = std::mem::take(&mut self.words[k].body);
            self.settle_body(&mut body, self.words[k].module, &table);
            self.words[k].body = body;
        }
    }

    fn settle_body(
        &self,
        body: &mut Vec<Stmt>,
        from: Option<usize>,
        table: &BTreeMap<StmtId, Ref>,
    ) {
        // the link whose own words have begun
        let mut begun: Option<String> = None;
        crate::archive::Wire::each(body, &mut |v| {
            let Some(st) = v.downcast_mut::<Stmt>() else { return };
            let Some(before) = table.get(&st.id) else { return };
            let StmtKind::Relation(r) = &mut st.kind else { return };
            let Some(w) = r.form.written_mut() else { return };
            let own = w.ops.first().map(super::ref_text);
            let stands = |f| self.resolve_word(&w.word.text, f, from).is_some();
            if begun != own && !stands(Fixity::Prefix) && stands(Fixity::Infix) {
                w.fixity = Fixity::Infix;
                w.ops.insert(0, before.clone());
            } else {
                begun = own;
            }
        });
    }

    /// **The component a call names, from where it is written** (§14.4): a bare name is one its
    /// own file defines, and a module's is reached only by its full path, `engine.parts.Crank`,
    /// through a `use` of that file.  The index into `components`, or why there is none.
    pub fn resolve_component(&self, name: &str, from: Option<usize>) -> Result<usize, String> {
        let find = |module: Option<usize>, base: &str| {
            self.components.iter().position(|c| {
                c.module == module && c.name.as_ref().is_some_and(|n| n.text == base)
            })
        };
        self.resolve_named(name, from, "component", find)
            .map_err(|e| e.unwrap_or_else(|| format!("no component named `{name}`")))
    }

    /// **The interface a type names, from where it is written** (§8.1 [0.84]): resolved as a
    /// component's name is.  The index into `interfaces`, or why there is none.
    pub fn resolve_interface(&self, name: &str, from: Option<usize>) -> Result<usize, String> {
        let find = |module: Option<usize>, base: &str| {
            self.interfaces.iter().position(|i| i.module == module && i.name.text == base)
        };
        self.resolve_named(name, from, "interface", find).map_err(|e| {
            e.unwrap_or_else(|| format!("`{name}` is not a type, nor an interface defined here"))
        })
    }

    /// A name read from the file `from` (§14.4): one its own file defines, one a `use` imports
    /// bare, or a module's by its full path.  `find` looks a bare name up in one file; an `Err`
    /// says why where there is more to say than that nothing is so named (`None`).
    fn resolve_named(
        &self,
        name: &str,
        from: Option<usize>,
        noun: &str,
        find: impl Fn(Option<usize>, &str) -> Option<usize>,
    ) -> Result<usize, Option<String>> {
        let uses = self.uses_of(from);
        if let Some((path, base)) = name.rsplit_once('.') {
            if !uses.contains(&path) {
                return Err(Some(format!("no module `{path}` is used here: write `use {path}`")));
            }
            let m = self.module_named(path);
            return find(m, base).ok_or_else(|| {
                let none = format!("`{path}` defines no {noun} `{base}`");
                Some(match (crate::library::retired(path, base), crate::library::home(path, base)) {
                    (Some(now), _) => format!("`{path}.{base}` is retired: write {now}"),
                    // `std.Sphere`, from before the library's names moved into its modules
                    (None, Some(home)) => {
                        format!("{none}: it is `{home}.{base}`, under `use {home}`")
                    }
                    (None, None) => none,
                })
            });
        }
        if let Some(i) = find(from, name) {
            return Ok(i);
        }
        // a name the file imports bare (`use engine.parts (Crank)`)
        if let Some(i) = self.imported(name, from).and_then(|m| find(Some(m), name)) {
            return Ok(i);
        }
        // a module this file uses defines it: the one mistake worth naming the fix for
        for path in uses {
            let m = self.module_named(path);
            if m.is_some() && find(m, name).is_some() {
                return Err(Some(format!("no {noun} named `{name}` here: `{path}` defines one, \
                                         written `{path}.{name}`, or imported `use {path} ({name})`")));
            }
        }
        Err(None)
    }

    /// A component's identity across the whole program: its module's path in front of its name
    /// (`engine.parts.Crank`), and its bare name where the document defines it.
    pub fn component_id(&self, i: usize) -> String {
        let c = &self.components[i];
        self.qualified(c.module, c.name.as_ref().map_or("", |n| n.text.as_str()))
    }

    /// An interface's identity across the whole program, as a component's.
    pub fn interface_id(&self, i: usize) -> String {
        let f = &self.interfaces[i];
        self.qualified(f.module, &f.name.text)
    }

    /// A name defined in `module` (`None`: the document) as the whole program reads it.
    fn qualified(&self, module: Option<usize>, name: &str) -> String {
        match module.and_then(|k| self.modules.get(k)) {
            Some(m) => format!("{}.{name}", m.name),
            None => name.to_string(),
        }
    }

    pub fn stmt(&self, id: StmtId) -> Option<&Stmt> {
        Self::stmt_among(self.components.iter(), id)
    }

    /// **The call a component's number comes through** (#143): for a dimension that is the bare
    /// name `text` in the body of the instance `path` ends at, the document's own call of it and
    /// the formal `text` names.  `None` where the body states anything else (a number, a formula
    /// over its formals), and where no one call of the root gives it: an instance inside another,
    /// or one of a block's copies.
    pub(crate) fn calling<'a>(&'a self, path: &[crate::ir::PathStep], text: &str)
        -> Option<(&'a crate::syntax::Instance, &'a crate::syntax::Formal)> {
        let [crate::ir::PathStep::Instance(id)] = path else { return None };
        let StmtKind::Instance(inst) = &self.root().body.iter().find(|s| s.id == *id)?.kind else {
            return None;
        };
        let k = self.resolve_component(&inst.component.text, None).ok()?;
        let formal = self.components[k].formals.iter().find(|f| f.name.text == text.trim())?;
        Some((inst, formal))
    }

    /// Statement `id` where the document itself wrote it: `None` for a module's, whose span
    /// indexes that module's text and not the document's.
    pub fn document_stmt(&self, id: StmtId) -> Option<&Stmt> {
        Self::stmt_among(self.components.iter().filter(|c| c.module.is_none()), id)
    }

    fn stmt_among<'a>(
        mut among: impl Iterator<Item = &'a Component>,
        id: StmtId,
    ) -> Option<&'a Stmt> {
        fn find(st: &Stmt, id: StmtId) -> Option<&Stmt> {
            if st.id == id {
                return Some(st);
            }
            match &st.kind {
                StmtKind::Block(b) => b.stmts().find_map(|inner| find(inner, id)),
                StmtKind::ClaimOver(c) => c.body.iter().find_map(|inner| find(inner, id)),
                _ => None,
            }
        }
        among.find_map(|c| c.body.iter().find_map(|st| find(st, id)))
    }

    /// Visit all statements, including nested blocks, in source order.
    pub fn stmts(&self) -> impl Iterator<Item = &Stmt> {
        fn walk<'a>(st: &'a Stmt, out: &mut Vec<&'a Stmt>) {
            out.push(st);
            match &st.kind {
                StmtKind::Block(b) => {
                    for inner in b.stmts() {
                        walk(inner, out);
                    }
                }
                StmtKind::ClaimOver(c) => {
                    for inner in &c.body {
                        walk(inner, out);
                    }
                }
                StmtKind::Set(s) => {
                    for inner in &s.lit.body {
                        walk(inner, out);
                    }
                }
                _ => {}
            }
        }
        let mut out = Vec::new();
        for c in self.components.iter() {
            for st in c.body.iter().chain(c.set.iter().flat_map(|s| &s.body)) {
                walk(st, &mut out);
            }
        }
        out.into_iter()
    }
}

/// What the parser could not make of the text.  A code and a span, so it lands in the same
/// gutter as everything elaboration and the solver have to say — see `program::Diag`, which this
/// becomes.
#[derive(Clone, Debug)]
pub struct SynErr {
    pub span: Span,
    pub message: String,
}
