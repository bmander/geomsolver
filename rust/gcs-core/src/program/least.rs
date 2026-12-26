//! `least L` (§9.13, #74), lowered: one `Least` constraint naming the declared unknown.  It states
//! no row until the drawing is solved (`gcs_solve::least`).

use super::refused::Placing;
use super::{Code, Diag, Made, SourceMap};
use crate::constraints::{Arg, CKind, Constraint};
use crate::ir::Statement;
use crate::model::Sketch;
use crate::syntax::Name;

/// **A least that takes nothing** (W125): the rest of the drawing settles its number already, read
/// off a drawing that solved.
pub(super) fn unmoved(sk: &Sketch, map: &SourceMap, place: &Placing) -> Vec<Diag> {
    // a drawing loaded where it stands was solved elsewhere, and carries none (a page's worker)
    let mut there = None;
    let sk = if sk.leasts.is_empty() && !crate::least::stated(sk).is_empty() {
        let there = there.insert(sk.clone());
        crate::least::read(there);
        &*there
    } else {
        sk
    };
    sk.leasts.iter().filter(|s| s.verdict == crate::least::Verdict::Unmoved).filter_map(|s| {
        let of = crate::least::name_of(sk, s.cid);
        let site = map.site_of_constraint(s.cid)?;
        let (span, stmt, message) = place.said(Some(site), format!(
            "nothing moves `{of}`: the rest of the drawing settles it, and `least {of}` takes \
             nothing"));
        Some(Diag::new(Code::W125, span, stmt, message))
    }).collect()
}

pub(super) fn state(
    sk: &mut Sketch,
    of: &Name,
    st: &Statement,
    map: &mut SourceMap,
    diags: &mut Vec<Diag>,
) {
    let name = &of.text;
    if !sk.declared.contains_key(name) {
        let why = if sk.parameters.contains_key(name) {
            format!("`{name}` runs: `least` is of one number the whole drawing settles")
        } else {
            format!("`least` is of a number the drawing finds: declare `param {name}: Length` with \
                     no value, and say what it measures (`length({name}) l`)")
        };
        diags.push(Diag::within(Code::E040, of.span, st.id, why));
        return;
    }
    let twice = |c: &Constraint| c.kind == CKind::Least && c.args == [Arg::Str(name.clone())];
    if sk.constraints.iter().any(twice) {
        diags.push(Diag::within(Code::E040, of.span, st.id,
                                format!("`least {name}` is stated already")));
        return;
    }
    let id = sk.add_quiet(Constraint::new(CKind::Least, vec![Arg::Str(name.clone())]));
    map.record(st, Made::Con(id));
}
