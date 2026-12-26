//! What a gesture let go leaves out of the source, and why (#61 §3): a seed is written where one
//! place in the source draws the thing, and where none does the drawing stays as it was left and
//! the reader is told that reading the document again will not put it back.

use super::*;
use crate::constraints::Arg;

/// How far a number moves before it is said to have, to the size of the drawing: past what solving
/// it again where it stands moves it.
const MOVED: f64 = 1e-6;

/// A gesture's release: the solve written back (`commit_seeds`), and in `Edit::unkept` one
/// sentence for what moved since `was` — every parameter of the drawing where the gesture took
/// hold of it — that the source so written does not bring back.
///
/// That is a number no seed records **and** the constraints leave free once those a seed does
/// record are held: a point drawn six times over that follows one written point is read back
/// where it stood, and nothing is said of it.  Failing such a number, it is a contact that reading
/// starts at another of the places it can hold (`elsewhere`).
pub fn let_go(e: &Elaborated, sk: &Sketch, was: &[f64]) -> Edit {
    let mut kept = BTreeSet::new();
    let mut edit = commit(e, sk, &e.program, &mut kept);
    if sk.standing.is_none() {
        edit.unkept = unkept(e, sk, was, &kept).or_else(|| elsewhere(e, sk, was));
    }
    edit
}

fn unkept(e: &Elaborated, sk: &Sketch, was: &[f64], kept: &BTreeSet<u32>) -> Option<String> {
    let size = sk.extent();
    let off = |p: u32| was.get(p as usize)
        .map_or(0.0, |v| (sk.params[p as usize].value - v).abs());
    let drawn: BTreeMap<u32, EntRef> = e.map.of_entity.keys()
        .flat_map(|&r| sk.own_params(r).into_iter().map(move |p| (p, r)))
        .collect();
    let mut lost: Vec<u32> = drawn.keys().copied()
        .filter(|&p| !kept.contains(&p) && !sk.params[p as usize].fixed && off(p) > MOVED * size)
        .collect();
    if lost.is_empty() {
        return None;
    }
    let mut read = sk.clone();
    for &p in kept {
        read.params[p as usize].fixed = true;
    }
    let free: BTreeSet<u32> =
        crate::diagnose::movable(&mut read, crate::diagnose::NUMERIC_MAX).into_iter().collect();
    lost.retain(|p| free.contains(p));
    // one statement however many of its copies moved, the one that moved furthest said
    let mut statements: BTreeMap<syntax::StmtId, (f64, EntRef)> = BTreeMap::new();
    for p in lost {
        let r = drawn[&p];
        let site = e.map.site_of(r)?;
        let at = statements.entry(site.stmt).or_insert((0.0, r));
        if off(p) > at.0 {
            *at = (off(p), r);
        }
    }
    let (_, r) = statements.values().copied().reduce(|a, b| if b.0 > a.0 { b } else { a })?;
    let rest = match statements.len() - 1 {
        0 => String::new(),
        1 => ", nor where one other statement's was".to_string(),
        n => format!(", nor where {n} other statements' were"),
    };
    Some(format!("{}: where it was dragged is not kept{rest}", why(e, r)?))
}

/// A curve is touched in more places than one, and a contact starts at the nearest when it is read
/// (`constraints::seed_param`), which after a drag may not be the one it was dragged along: the
/// drawing solved from there, and where that is another, the contact that came to it said.
fn elsewhere(e: &Elaborated, sk: &Sketch, was: &[f64]) -> Option<String> {
    let mut read = sk.clone();
    let mut moved = Vec::new();
    for c in sk.constraints.iter().filter(|c| c.acts()) {
        for (i, _) in c.kind.param_slots() {
            let Some(&Arg::Param(p)) = c.args.get(i) else { continue };
            let (p, now) = (p as usize, sk.params[p as usize].value);
            if sk.params[p].fixed || was.get(p).is_none_or(|v| (v - now).abs() <= MOVED) {
                continue;
            }
            let start = crate::constraints::seed_param(sk, c.kind, &c.args, i);
            if start.is_finite() && (start - now).abs() > MOVED {
                read.params[p].value = start;
                moved.push((c.id, p));
            }
        }
    }
    if moved.is_empty() || !crate::solve::solve(&mut read, Default::default()).success {
        return None;
    }
    let off = |p: usize| (read.params[p].value - sk.params[p].value).abs();
    let size = sk.extent();
    let apart = e.map.of_entity.keys().flat_map(|&r| sk.own_params(r))
        .any(|p| off(p as usize) > MOVED * size);
    let (id, _) = moved.into_iter().filter(|_| apart)
        .reduce(|a, b| if off(b.1) > off(a.1) { b } else { a })?;
    let site = e.map.site_of_constraint(id)?;
    Some(format!("`{}` holds in more places than one, and the source does not say which: where it \
                  was dragged is not kept", said(e, e.program.stmt(site.stmt)?)))
}

/// A statement that names nothing, known by what it says: its first line, cut where it runs on.
fn said(e: &Elaborated, st: &Stmt) -> String {
    let (module, at) = e.program.source_at(st.span.lo as usize);
    let text = module.map_or(e.text(), |k| &e.program.modules[k].text);
    let line = text.get(at..).unwrap_or_default().get(..(st.span.hi - st.span.lo) as usize)
        .unwrap_or_default().lines().next().unwrap_or_default().trim();
    match line.char_indices().nth(40) {
        Some((cut, _)) => format!("{}…", line[..cut].trim_end()),
        None => line.to_string(),
    }
}

/// The statement that drew `r`, named as the source names it, and why no seed of it records where
/// `r` stands.
fn why(e: &Elaborated, r: EntRef) -> Option<String> {
    let site = e.map.site_of(r)?;
    let st = e.program.stmt(site.stmt);
    let decl = st.and_then(|st| match &st.kind {
        StmtKind::Decl(d) => Some(d),
        _ => None,
    });
    let name = match decl.and_then(|d| d.name.shown()) {
        Some(n) => n.text.clone(),
        None => match st {
            Some(st) => said(e, st),
            None => e.map.said(r)?,
        },
    };
    if let (Some(k), _) = e.program.source_at(site.span.lo as usize) {
        return Some(format!("`{name}` is written in `{}`, which is not this document's to change",
                            e.program.modules[k].name));
    }
    let paths: BTreeSet<_> = e.map.ents_made_by(site.stmt)
        .filter_map(|r| Some(&e.map.site_of(r)?.path)).collect();
    let copied = site.path.0.iter().any(|s| matches!(s, crate::ir::PathStep::Copy { .. }));
    Some(match (paths.len(), copied) {
        (n, true) if n > 1 => format!("`{name}` is one statement of {n} copies"),
        (n, _) if n > 1 => format!("`{name}` is one statement of {n} instances"),
        (_, true) => format!("`{name}` is written in a block, for any number of copies"),
        _ if decl.is_some_and(|d| d.seed_at.is_some()) => {
            format!("`{name}` starts at a place its `hint(at: …)` names")
        }
        _ if decl.is_some_and(|d| d.seed_text.iter().flatten().any(|t| !writable_seed(t))) => {
            format!("`{name}` starts where an expression puts it")
        }
        _ if decl.is_some() => format!("`{name}` is given no number of its own to start at"),
        _ => format!("`{name}` draws it, and says nowhere where it starts"),
    })
}
