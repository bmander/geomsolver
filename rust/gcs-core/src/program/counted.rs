//! **Counts that measure the solved drawing** (#1056): `repeat ceil(length(rafter) / 7in) as i
//! { … }`, and a `when length(wall) > 96in { … }`, counted one or none.  The drawing is solved without the block's copies, the count read there and the document
//! elaborated again with that many (`program::elaborate`, `flatten::Counted`) — then read once more
//! where that drawing solves, since a count its own copies change is no count of anything.

use super::{claimed, Code, Diag, Elaborated};
use crate::expr::{self, Aff};
use crate::flatten::{Count, Counted, Head};
use crate::model::Sketch;
use std::collections::{BTreeMap, BTreeSet};

/// What reading the counts again came to (`read_again`).
pub(super) enum Again {
    /// Each count is what it was made with.
    Stands,
    /// Some came to another number, now in the counts: the document is expanded again.
    Read,
    /// A count that depends on its own copies.
    Refused(Vec<Diag>),
}

/// How many times counts may be read before a document whose blocks keep making more of them
/// (a component instantiating itself under one) is refused.
const DEEPEST: usize = 64;

/// The drawing of `e` where it solves, and whether it settled there: one that does not is read
/// where it stopped, and says itself that it does not solve.
pub(super) fn solved(e: &Elaborated) -> (Sketch, bool) {
    let mut sk = e.sketch.clone();
    let settled = crate::solve::solve(&mut sk, crate::solve::SolveOpts::default()).settled();
    (sk, settled)
}

/// The count of `c` on the drawing `sk`: a whole number, or within the solve's tolerance of one
/// (`expr::whole`).
fn count(sk: &Sketch, e: &Elaborated, c: &Counted) -> Count {
    let measure = |m, args: &[String]| {
        let (value, dim) = claimed::solved_measure(sk, &e.map, &c.prefixes, m, args)?;
        Ok(Aff::of_dim(value, dim))
    };
    let said = |code, m: String| (code, format!("`{}`: {m}", c.text));
    let count = match &c.head {
        Head::Count(count) => count,
        Head::When(cond) => return expr::decide_measured(cond, &c.env, &measure)
            .map(usize::from).map_err(|e| said(Code::E101, e.message)),
    };
    let v = expr::eval_measured(count, &c.env, &measure)
        .map_err(|e| said(Code::E101, e.message))?
        .number().unwrap_or(f64::NAN);
    expr::whole(v).filter(|&n| n >= 0.0).map(|n| n as usize)
        .ok_or_else(|| (Code::E103, format!("`{}` is {v}, which is not a count", c.text)))
}

/// **Read each count no pass has** into `counts`, where the drawing of `e` solves without its
/// copies: whether there was one.  One that measures what another block has yet to make waits for
/// it; where every one left does, each is refused.  `passes`: how many times it has been asked.
pub(super) fn unread(e: &Elaborated, counts: &mut BTreeMap<String, Count>, passes: usize) -> bool {
    let left: Vec<&Counted> = e.map.counted.iter().filter(|c| c.made.is_none()).collect();
    if left.is_empty() {
        return false;
    }
    let (sk, _) = solved(e);
    let read: Vec<(&Counted, Count)> = left.into_iter().map(|c| (c, count(&sk, e, c))).collect();
    let any = read.iter().any(|(_, n)| n.is_ok());
    for (c, n) in read {
        if passes >= DEEPEST {
            counts.insert(c.key.clone(), Err((Code::E103, format!(
                "`{}`: the blocks its copies make never end", c.text))));
        } else if n.is_ok() || !any {
            counts.insert(c.key.clone(), n);
        }
    }
    true
}

/// **Read each count again where the drawing of `e` solves with its copies**: each that comes to
/// another number put right in `counts`, or — once the counts have been read again as often as one
/// block can wait on another, `reread` — refused, since it changes with its own copies.
pub(super) fn read_again(e: &Elaborated, counts: &mut BTreeMap<String, Count>, reread: usize)
    -> Again
{
    if e.map.counted.is_empty() {
        return Again::Stands;
    }
    let (sk, settled) = solved(e);
    if !settled {
        return Again::Stands;
    }
    let turned: Vec<(&Counted, usize, usize)> = e.map.counted.iter()
        .filter_map(|c| Some((c, c.made?, count(&sk, e, c).ok()?)))
        .filter(|(_, made, now)| made != now).collect();
    if turned.is_empty() {
        return Again::Stands;
    }
    let blocks: BTreeSet<_> = e.map.counted.iter().map(|c| c.span).collect();
    if reread + 1 < blocks.len() {
        counts.extend(turned.into_iter().map(|(c, _, now)| (c.key.clone(), Ok(now))));
        return Again::Read;
    }
    // what a statement refused elsewhere leaves out may be all that moved it
    if !e.ok() {
        return Again::Stands;
    }
    let mut said = BTreeSet::new();
    Again::Refused(turned.into_iter().filter(|(c, ..)| said.insert(c.span)).map(|(c, made, now)| {
        if let Head::When(_) = c.head {
            let holds = |n| if n == 0 { "does not hold" } else { "holds" };
            return Diag::new(Code::E107, c.span, None, format!(
                "`{}` {} where the drawing solves without its block and {} with it: a `when` that \
                 depends on its own block decides nothing — measure what the block does not move",
                c.text, holds(made), holds(now)));
        }
        Diag::new(Code::E107, c.span, None, format!(
            "`{}` is {made} where the drawing solves without its copies and {now} with them: a \
             count that depends on its own copies counts nothing — measure what the copies do not \
             move", c.text))
    }).collect())
}
