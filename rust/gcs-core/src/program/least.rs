//! `least L` (§9.13, #74), lowered: one `Least` constraint naming the declared unknown.  It states
//! no row until the drawing is solved (`gcs_solve::least`).

use super::{Code, Diag, Made, SourceMap};
use crate::constraints::{Arg, CKind, Constraint};
use crate::ir::Statement;
use crate::model::Sketch;
use crate::syntax::Name;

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
