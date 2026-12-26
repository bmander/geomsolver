//! Adding: where an appended statement goes, the names it may take, and an appended text held
//! to the elaborator.

use super::*;

/* -- adding ------------------------------------------------------------------------ */

/// Where a new statement goes: the end of the root component's body.
///
/// The *end of its last statement*, not the end of the file — a program may have a trailing
/// comment, and a drawing tool should not write past it.
pub(super) fn append_at(prog: &Program) -> (Span, String) {
    let root = prog.root();
    // past the statement, or past the `in` block it was hoisted out of: what goes back into a
    // block is `appending`'s to say
    let after = |st: &syntax::Stmt| {
        let hi = block_of(prog, st).map_or(st.span.hi, |b| b.close.hi) as usize;
        (Span::new(hi, hi), "\n".to_string())
    };
    if let Some(preview) = prog.preview {
        if let Some(st) = root.body.iter().rev().find(|st| preview.contains(st.span.lo)) {
            return after(st);
        }
        let close = preview.hi as usize - 1;
        return (Span::new(close, close), "\n".into());
    }
    match root.body.last() {
        Some(st) => after(st),
        None => {
            let n = prog.text().len();
            let lead = if prog.text().ends_with('\n') || n == 0 { "" } else { "\n" };
            (Span::new(n, n), lead.to_string())
        }
    }
}

/// A name nothing has taken, in the kind's own alphabet: `p0`, `l1`, `c0`.
pub fn mint(prog: &Program, kind: EntKind) -> String {
    next_name(&mut taken_names(prog), kind)
}

/// Every name a statement in the program already binds — declarations, values, instances and
/// groups, component bodies included, and the `#a…` keys anonymous declarations carry among them.  What "already spoken for" means, said
/// once, beside the loop that consumes it.
pub(super) fn taken_names(prog: &Program) -> std::collections::BTreeSet<String> {
    prog.stmts().filter_map(|s| s.kind.bound_name().map(|n| n.text.clone())).collect()
}

/// The next name `taken` does not hold, in the kind's own alphabet — and now taken.  The one
/// spelling of the fresh-name rule: `mint` asks it for a caller, and `reconcile` asks it for a
/// new entity and again for an anonymous declaration a statement is about to reference.
pub(super) fn next_name(taken: &mut std::collections::BTreeSet<String>, kind: EntKind) -> String {
    let c = syntax::kind_initial(kind);
    let name = (0..)
        .map(|i| format!("{c}{i}"))
        .find(|n| !taken.contains(n))
        .expect("an unbounded sequence always holds a fresh name");
    taken.insert(name.clone());
    name
}

/// Append one statement, whatever it is.
pub(super) fn append(prog: &Program, kind: StmtKind, names: Vec<String>) -> Edit {
    match appended(prog, &[kind]) {
        Ok((text, _)) => Edit { text, kind: Kind::Structural, names, refused: None, unkept: None, kept: 0 },
        Err(e) => Edit::none(prog, Some(e)),
    }
}

/// The text with statements appended, one splice, and where in it they went.
fn appended(prog: &Program, stmts: &[StmtKind]) -> Result<(String, Span), String> {
    let (text, landed) = splice_landing(prog.text(), vec![appending(prog, stmts)?]);
    Ok((text, landed[0].ok_or("the end of the document is no place in it")?))
}

/// The splice appending statements, a line each, where `append_at` says.
///
/// **What is drawn in a plane is written in its block** (§6.7): a run of declarations in one
/// plane is `in P { … }`, each without the clause the block says once, and the relations among
/// them inside it; a run starting in the plane of the `in` block the document ends with goes on
/// in that block, so drawing on a plane keeps one block of it.  A statement in no plane, or in
/// another, closes the block.
pub(super) fn appending(prog: &Program, stmts: &[StmtKind]) -> Result<Splice, String> {
    let (mut at, mut lead) = append_at(prog);
    let mut lines: Vec<String> = Vec::new();
    // the plane of the block open, and how its body is indented: two in a block written here,
    // as it is in one the document wrote
    let mut open: Option<syntax::Ref> = None;
    let mut indent = "  ".to_string();
    let same = |a: &syntax::Ref, b: &syntax::Ref| syntax::ref_text(a) == syntax::ref_text(b);
    // the document's last block goes on where the first statement is drawn in its plane: the
    // lines replace its brace, and close it again
    if let (Some((b, written)), Some(Home::In(p))) =
        (trailing_block(prog, at), stmts.first().map(home))
    {
        if same(&b.plane, &p) {
            at = b.close;
            lead.clear();
            open = Some(p);
            indent = written;
        }
    }
    for k in stmts {
        match home(k) {
            Home::In(p) if open.as_ref().is_some_and(|q| same(q, &p)) => {}
            Home::In(p) => {
                if open.take().is_some() { lines.push("}".into()); }
                lines.push(format!("in {} {{", syntax::ref_text(&p)));
                open = Some(p);
                indent = "  ".into();
            }
            Home::Neutral => {}
            Home::Out => {
                if open.take().is_some() { lines.push("}".into()); }
            }
        }
        let mut text = String::new();
        match &open {
            Some(plane) => {
                syntax::write_stmt_to(&mut text, &in_its_block(k, plane))
                    .map_err(|e| e.to_string())?;
                lines.extend(text.lines().map(|l| format!("{indent}{l}")));
            }
            None => {
                syntax::write_stmt_to(&mut text, k).map_err(|e| e.to_string())?;
                lines.push(text);
            }
        }
    }
    if open.is_some() { lines.push("}".into()); }
    Ok(Splice { at, with: lead + &lines.join("\n") })
}

/// Which plane an appended statement is drawn in, for its block (`appending`).
enum Home {
    /// Declared in one plane by its own clause.
    In(syntax::Ref),
    /// A relation: in the block that is open, if one is.
    Neutral,
    /// Anything else: in no block.
    Out,
}

fn home(k: &StmtKind) -> Home {
    let m = match k {
        StmtKind::Decl(d) => &d.membership,
        StmtKind::Instance(i) => &i.membership,
        StmtKind::Relation(_) => return Home::Neutral,
        _ => return Home::Out,
    };
    match m.written() {
        Some(p) if m.also().is_empty() && m.rides().is_empty() => Home::In(p.clone()),
        _ => Home::Out,
    }
}

/// A statement as it is written inside the `in` block of `plane`: its own clause left to the
/// block.
fn in_its_block(k: &StmtKind, plane: &syntax::Ref) -> StmtKind {
    let mut k = k.clone();
    let from_block = || {
        let mut m = syntax::Membership::default();
        m.join(plane, syntax::Source::Block);
        m
    };
    match &mut k {
        StmtKind::Decl(d) if d.membership.written().is_some() => d.membership = from_block(),
        StmtKind::Instance(i) if i.membership.written().is_some() => i.membership = from_block(),
        _ => {}
    }
    k
}

/// The `in` block a statement was written in, if one was.
fn block_of<'a>(prog: &'a Program, st: &syntax::Stmt) -> Option<&'a syntax::InBlock> {
    prog.in_blocks.iter().find(|b| b.header.lo <= st.span.lo && st.span.hi <= b.close.hi)
}

/// The `in` block the document ends with, where appending goes at `at` past its brace — one at
/// the top level that declares no frame, outside a preview — and how its last statement is
/// indented.
fn trailing_block(prog: &Program, at: Span) -> Option<(&syntax::InBlock, String)> {
    if prog.preview.is_some() {
        return None;
    }
    let last = prog.root().body.last()?;
    let b = block_of(prog, last).filter(|b| !b.declares && b.close.hi == at.lo)?;
    let text = prog.text();
    let lo = last.span.lo as usize;
    let lead = &text[line_start(text, lo)..lo];
    // a statement sharing its line with the header (`in P { a := … }`) has no indent to copy
    let indent = if lead.trim().is_empty() { lead.to_string() } else { "  ".to_string() };
    Some((b, indent))
}

/// `use NAME`, so the document reaches a module it did not — the workspace adds `use std` when
/// something is first drawn on one of the standard planes.  A line of its own, after the last
/// `use` the document writes, or else before its first statement (below a heading comment and
/// `unit`); nothing when the document already says it.
pub fn add_use(prog: &Program, name: &str) -> Edit {
    if prog.uses.iter().any(|u| u.name == name) {
        return Edit::none(prog, None);
    }
    Edit {
        text: splice(prog.text(), vec![use_line(prog, &format!("use {name}"))]),
        kind: Kind::Structural,
        names: Vec::new(),
        refused: None,
        unkept: None,
        kept: 0,
    }
}

/// A `use` line written where `add_use` puts one: after the last `use` the document writes, or
/// else before its first statement (below a heading comment and `unit`).
/// The `use` of `module` naming `words` bare (§14.4): a line of its own where the document has
/// none (where `add_use` would put one), the names it lacks added to one it has (`use std.solids`
/// grows `(cut)`, `use std.rounds (round)` grows `, chamfer`), nothing where it names them all.
pub(super) fn imported(prog: &Program, module: &str, words: &[&str]) -> Splice {
    let text = prog.text();
    let Some(u) = prog.uses.iter().find(|u| u.name == module && (u.span.hi as usize) <= text.len())
    else {
        let list = match words {
            [] => String::new(),
            _ => format!(" ({})", words.join(", ")),
        };
        return use_line(prog, &format!("use {module}{list}"));
    };
    let lacking: Vec<&str> = words.iter().copied()
        .filter(|w| !u.names.iter().any(|n| n.text == *w))
        .collect();
    let (lo, hi) = (u.span.lo as usize, u.span.hi as usize);
    let at = match (lacking.is_empty(), u.names.last()) {
        (true, _) => hi,
        (false, Some(n)) => n.span.hi as usize,
        (false, None) => lo + text[lo..hi].trim_end().len(),
    };
    let with = match (lacking.is_empty(), u.names.is_empty()) {
        (true, _) => String::new(),
        (false, false) => format!(", {}", lacking.join(", ")),
        (false, true) => format!(" ({})", lacking.join(", ")),
    };
    Splice::within(text, u.span, Span::new(at, at), &with)
}

pub(super) fn use_line(prog: &Program, line: &str) -> Splice {
    let text = prog.text();
    let at = match prog.uses.iter().map(|u| u.span.hi as usize).filter(|&hi| hi <= text.len()).max() {
        // the end of the last `use`'s line
        Some(hi) => match text[hi..].find('\n') {
            Some(k) => hi + k + 1,
            None => text.len(),
        },
        // the start of the line the first statement or component definition begins on — not
        // `unit`, which a `use` reads after, and not the document's own anonymous root, which is
        // a component spanning the whole text
        None => {
            let root = prog.root();
            let first = root.body.iter()
                .filter(|st| !matches!(st.kind, StmtKind::Unit(_)))
                .map(|st| st.span.lo as usize)
                .chain(prog.components.iter().filter(|c| !std::ptr::eq(*c, root)).map(|c| c.span.lo as usize))
                .chain(prog.words.iter().filter(|d| d.module.is_none()).map(|d| d.span.lo as usize))
                .filter(|&lo| lo <= text.len())
                .min();
            match first {
                Some(lo) => line_start(text, lo),
                None => text.len(),
            }
        }
    };
    let lead = if at == text.len() && !text.is_empty() && !text.ends_with('\n') { "\n" } else { "" };
    Splice { at: Span::new(at, at), with: format!("{lead}{line}\n") }
}

/// Append several statements as one splice, then hold the result to the elaborator: the edit is
/// refused, with the elaborator's words, when anything it appended is an error.  An error
/// elsewhere in the document was there before the gesture and is not its fault.
pub(super) fn append_checked(prog: &Program, stmts: &[StmtKind], names: Vec<String>)
    -> Result<Edit, String> {
    let (text, ours) = appended(prog, stmts)?;
    checked(prog, text, ours, names)
}

/// A spliced text held to the elaborator: refused, in its words, for a parse error or an error
/// the elaborator raises inside `ours` (or at a statement that starts there) — the text the edit
/// wrote.  An error elsewhere was there before the edit and is not its fault.
pub(super) fn checked(prog: &Program, text: String, ours: Span, names: Vec<String>)
    -> Result<Edit, String> {
    checked_in(prog, text, &[ours], names)
}

/// `checked` over an edit that wrote in several places: refused for an error inside any of them.
pub(super) fn checked_in(prog: &Program, text: String, regions: &[Span], names: Vec<String>)
    -> Result<Edit, String> {
    let ours = |lo: u32| regions.iter().any(|r| r.contains(lo));
    let (mut next, errs) = syntax::parse(&text);
    if let Some(e) = errs.iter().find(|e| ours(e.span.lo)) {
        return Err(e.message.clone());
    }
    crate::modules::relink(&mut next, prog);
    let e = crate::program::elaborate(&next);
    let in_ours = |d: &crate::program::Diag| {
        ours(d.span.lo) || d.stmt.is_some_and(|id| {
            next.stmts().find(|s| s.id == id).is_some_and(|s| ours(s.span.lo))
        })
    };
    let refused = e.errors().find(|d| in_ours(d)).map(|d| d.message.clone());
    match refused {
        Some(why) => Err(why),
        None => Ok(Edit { text, kind: Kind::Structural, names, refused: None, unkept: None, kept: 0 }),
    }
}
