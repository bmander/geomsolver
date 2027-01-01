//! Editing a number: a dimension's text, or the value it reads.

use super::*;

/* -- editing a number -------------------------------------------------------------- */

/// Write a dimension's text — a number, or an expression somebody typed.
///
/// `Kind::Numeric` when the text is a plain number and was one before: the topology cannot have
/// moved, so a compiled plan survives.  A text that names anything is `Structural`, because the
/// name may be an unknown, and that *is* a column.  A number typed over a dimension that reads a
/// `param` (`distance(w)`) is written into the param's own line, and one over a component's
/// dimension that is a formal of it (`radius(r) k`) where the call gives the formal (#143).  One
/// typed over a number with limits is what is stated of it, and the limits stay (#1898): taking them
/// off is an edit of the source, or the whole of `20mm +/- 0.1mm` typed over with a formula.
pub fn set_dimension(e: &Elaborated, prog: &Program, cid: u32, attr: &str, text: &str) -> Edit {
    let Some(site) = e.map.of_constraint.get(&cid) else {
        return Edit::none(prog, Some("no such constraint".into()));
    };
    let inside = "that dimension is written inside a component";
    let at_root = site.path.0.is_empty() && in_root(prog, site.stmt);
    if !at_root && !matches!(site.path.0[..], [crate::ir::PathStep::Instance(_)]) {
        return Edit::none(prog, Some(inside.into()));
    }
    let Some(st) = prog.stmt(site.stmt) else { return Edit::none(prog, None) };
    // the number a statement states is the unlabelled thing in its operator's parentheses
    // (spec §9.1), which is where a *written* statement carries it — and a set drawn as a circle
    // states its radius as its body's distance (#105): written in place, the body's number; a
    // family's instance, the number its call gives the formal the body reads
    let dim = match &st.kind {
        StmtKind::Relation(rel) => match &rel.form {
            syntax::RelationForm::Written(w) if w.is_step() => step_dimension(e, site.stmt, cid, w),
            syntax::RelationForm::Written(w) => w.args.iter().find_map(|a| match a {
                syntax::OpArg::Dim(text, span) => Some((*span, text.clone())),
                _ => None,
            }).or_else(|| word_dimension(prog, w)),
            syntax::RelationForm::Canonical { kind, args, .. } => kind
                .spec()
                .iter()
                .position(|(n, _)| *n == attr)
                .and_then(|i| args.get(i).and_then(|a| a.as_ref()))
                .and_then(|a| match a {
                    syntax::Arg::Dim { span, text } => Some((*span, text.clone())),
                    _ => None,
                }),
        },
        StmtKind::Set(set) => crate::lowering::shape(&set.lit)
            .map(|Shape::Circle { radius, .. }| (radius.span, radius.text.to_string())),
        StmtKind::Instance(inst) => prog.resolve_component(&inst.component.text, None).ok()
            .and_then(|k| prog.components[k].set.as_ref())
            .and_then(crate::lowering::shape)
            .and_then(|Shape::Circle { radius, .. }| radius.at(Some(inst)))
            .map(|at| (at, at.slice(prog.text()).to_string())),
        _ => None,
    };
    let Some((mut span, mut was)) = dim else {
        return Edit::none(prog, Some("that argument is not a dimension".into()));
    };
    // a body's number is the component's, and the instance's only where it is a formal: then it
    // is the call's argument, one call's whatever others the component has
    if !at_root {
        let Some((inst, formal)) = prog.calling(&site.path.0, &was) else {
            return Edit::none(prog, Some(format!("{inside}, as `{}`", was.trim())));
        };
        let Some(at) = inst.given(&formal.name.text) else {
            return Edit::none(prog, Some(format!(
                "that dimension is `{}`, which the call of `{}` does not give",
                formal.name.text, inst.component.text)));
        };
        (span, was) = (at, at.slice(prog.text()).to_string());
    }
    let was = was.as_str();
    // a dimension that reads a `param` (`distance(w)`) is edited where the number is: a plain
    // number typed over it is the param's new value, and every dimension reading it follows
    if writable_seed(text) {
        let param = prog.root().body.iter().find_map(|st| match &st.kind {
            StmtKind::Param(p) if p.name.text == was.trim() && p.bound() => Some(p),
            _ => None,
        });
        if let Some(p) = param {
            let with = match keeping_limits(p.span.slice(prog.text()), text) {
                Ok(t) => t,
                Err(why) => return Edit::none(prog, Some(why)),
            };
            let value = Splice { at: p.span, with };
            return Edit::spliced(prog, vec![value], Kind::Structural);
        }
    }
    // a call's argument may be read for more than this number (a count, a `when`)
    let plain = at_root && crate::expr::literal(text).is_some() && crate::expr::literal(was).is_some();
    let with = match keeping_limits(was, text) {
        Ok(t) => t,
        Err(why) => return Edit::none(prog, Some(why)),
    };
    let number = Splice { at: span, with };
    Edit::spliced(prog, vec![number], if plain { Kind::Numeric } else { Kind::Structural })
}

/// `text`, typed over `was`: a plain number over one with limits keeps them.
fn keeping_limits(was: &str, text: &str) -> Result<String, String> {
    use crate::expr::limits::SPELLED;
    let text = text.trim();
    let Some((stated, limits)) = was.split_once(SPELLED).filter(|_| writable_seed(text)) else {
        return Ok(text.to_string());
    };
    let open = |s: &str| s.matches('(').count() as i64 - s.matches(')').count() as i64;
    if open(stated) != 0 || limits.contains(SPELLED) {
        return Err(format!("`{}` has limits inside it: write the whole of it, or edit the source",
                           was.trim()));
    }
    Ok(format!("{text} {SPELLED} {}", limits.trim()))
}

/// **A step's number, where the statement wrote it** (#330): a step states one relation along
/// each axis of its frame, `u` then `v` (`flatten::steps`), so the constraint's place among the
/// statement's says whose argument it is — `u` or `du`, `v` or `dv`.  An ordinate a step keeps,
/// or one it puts back on the frame's axis, is a level and has no number to edit.
fn step_dimension(e: &Elaborated, stmt: syntax::StmtId, cid: u32, w: &syntax::Written)
    -> Option<(Span, String)> {
    let k = e.map.made_by(stmt).iter()
        .filter_map(|m| match m {
            crate::program::Made::Con(id) => Some(*id),
            _ => None,
        })
        .position(|id| id == cid)?;
    let (abs, rel) = crate::constraints::STEP_AXES.get(k).copied()?;
    w.args.iter().find_map(|a| match a {
        syntax::OpArg::Named(n, syntax::Arg::Dim { text, span })
            if n.text == abs || n.text == rel => Some((*span, text.clone())),
        _ => None,
    })
}

/// **A defined word's number, where the statement wrote it** (§9.9): where the word's body
/// states its dimension as one of its parameters (`a above(d) b := b distance(d, along: v) a`),
/// the argument the statement gave that parameter (`r above(d: 7) q`'s `7`, or `r above(7) q`'s
/// for a word of one parameter) — the text the callout draws, so the text an edit of it writes.
fn word_dimension(prog: &Program, w: &syntax::Written) -> Option<(Span, String)> {
    let k = prog.resolve_word(&w.word.text, w.fixity, None)?;
    let param = prog.words[k].body.iter().find_map(|st| match &st.kind {
        StmtKind::Relation(r) => r.form.written()?.args.iter().find_map(|a| match a {
            syntax::OpArg::Dim(t, _) => Some(t.trim()),
            _ => None,
        }),
        _ => None,
    })?;
    w.args.iter().find_map(|a| match a {
        syntax::OpArg::Named(n, syntax::Arg::Dim { text, span }) if n.text == param => {
            Some((*span, text.clone()))
        }
        // a word of one parameter given it bare
        syntax::OpArg::Dim(text, span)
            if matches!(prog.words[k].params.as_slice(), [p] if p.text == param) =>
        {
            Some((*span, text.clone()))
        }
        _ => None,
    })
}
