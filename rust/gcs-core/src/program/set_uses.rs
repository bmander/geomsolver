//! **What puts a point on a set** (§6.21, #106), gathered as the relations its body made are
//! stated: each use's rows and turns, into `Sketch::set_uses`, which `set_trace` draws the set
//! from.  What a body says that is neither is kept as why the set is not those alone.

use super::elaborate::Elab;
use crate::ir::Relation;
use crate::model::{EntKind, EntRef, SetUse};

/// What a relation that states no row came to.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) enum CameTo {
    /// A statement of something else, or nothing.
    #[default]
    Other,
    /// Nothing to state: the drawing draws the point there.
    Drawn,
    /// Which way three points turn, `true` anticlockwise.
    Turn([usize; 3], bool),
}

/// The relation `r`, stated as the row `id` or as `cx.came_to`, recorded against the set's use its
/// body stated it for.  A point a solid's set is read at is no point of the drawing, and a curve laid
/// on a face (#1394) puts none of its points on a set: the curve is what the statement draws.
pub(super) fn record(cx: &mut Elab<'_>, r: &Relation, id: Option<u32>) {
    let laid = r.word.as_ref().is_some_and(|w| w.laid.is_some());
    let Some(u) = r.used.as_ref().filter(|_| !r.claim && !r.initially && !laid) else {
        return;
    };
    let Some(p) = cx.res.entity(&cx.sk, &u.point).filter(|e| e.kind == EntKind::Point) else {
        return;
    };
    if cx.probes.holds(p.i()) || crate::flatten::is_probe(&u.point.root.text) {
        return;
    }
    let i = *cx.set_uses.entry(u.key.clone()).or_insert_with(|| {
        let unread = u.beside.then(|| "its body states more than relations of its point".into());
        let (set, point) = (u.set.clone(), p.idx);
        cx.sk.set_uses.push(SetUse { set, point, rows: Vec::new(), turns: Vec::new(), made: Vec::new(),
                                  unread });
        cx.sk.set_uses.len() - 1
    });
    let came_to = cx.came_to;
    let of = &mut cx.sk.set_uses[i];
    match (id, came_to) {
        (Some(id), _) => of.rows.push(id),
        (None, CameTo::Turn(t, ccw)) => of.turns.push((t.map(|p| p as u32), ccw)),
        (None, CameTo::Drawn) => {}
        // a derivative of what nothing there moves
        (None, CameTo::Other) if r.along.is_some() => {}
        (None, CameTo::Other) => {
            let word = r.form.written().map_or("a relation", |w| w.word.text.as_str());
            of.unread.get_or_insert_with(|| {
                format!("its body says `{word}`, which is no equation of the point and no side")
            });
        }
    }
}

/// Once everything is stated and held: what each use's body made that the solve moves, which goes
/// where the point does — a point or a circle; anything else has rows of its own no statement
/// wrote, and is why the set is not read.
pub(super) fn settle(cx: &mut Elab<'_>) {
    for (key, &i) in &cx.set_uses {
        let point = EntRef::point(cx.sk.set_uses[i].point as usize);
        let made = cx.map.ents_under(key).into_iter().filter(|&e| e != point)
            .filter(|&e| cx.sk.own_params(e).iter().any(|&p| !cx.sk.params[p as usize].fixed));
        for e in made.collect::<Vec<_>>() {
            if matches!(e.kind, EntKind::Point | EntKind::Circle) {
                cx.sk.set_uses[i].made.push(e);
                continue;
            }
            let name = cx.map.name_of(e).map(|n| n.rsplit('.').next().unwrap_or(n).to_string());
            let name = name.unwrap_or_else(|| crate::model::entity_name(e));
            cx.sk.set_uses[i].unread.get_or_insert_with(|| {
                format!("its body makes `{name}`, {} of its own", e.kind.a())
            });
        }
    }
}
