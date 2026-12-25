//! **A sweep distributes over union** (#684 C, #586): under one motion over one roll,
//! `sweep(A ∪ B) = sweep(A) ∪ sweep(B)`, so a body cutting the sweep of a union cuts the sweep of
//! each member, and `blank − sweep(A ∪ B)` is `blank − sweep(A) − sweep(B)`. A body that cuts such
//! a sweep is built from a copy of the drawing with that cut written as its members' cuts
//! (`lowered`): one sweep a member, under the union's motion, over the union's roll
//! (`Sketch::distributed` sends the roll and the cutter's face routes back to the union), each
//! placement of the union's sweep a placement of every member's. Each member's sweep is then
//! whatever it is alone — a ball's tube (`canal`), a sweep of the generating or the constant-twist
//! class, admitted by its own rows and refused by them naming the member — and the body is built
//! and judged as any body cutting several sweeps is. Nothing here reads geometry but whether a union
//! is swept whole (`whole`): the copy's field is the drawing's, member by member, and the export
//! holds what it builds to the drawing's own field of the union.
//!
//! A union is its members where it is the whole tool, a union within a union or a placement of
//! one (each member placed as the union is). Not distributed is one solid under a constant
//! twist whose B-rep the kernel reads (`whole`, #721 F1d): the walk ends a characteristic at the
//! concave corners where its members meet, so it is swept whole, as its set; a union of separate
//! solids, or one under any other motion, is still its members'. A tool of prisms under a motion keeping their plane is
//! not distributed either: the planar subtraction class reads the union's swept region whole
//! (`planar_subtraction::asks`).
//!
//! **A union within an intersection or a cut** (#699 A) distributes first: `(A ∪ B) ∩ C` is
//! `(A ∩ C) ∪ (B ∩ C)` and `(A ∪ B) − C` is `(A − C) ∪ (B − C)`, each member the body cut and
//! bounded as the drawing cuts and bounds the union (`Tree::Within`). It is read whole by its B-rep
//! where a class admits it so, and by its members only where none does and each member's sweep is
//! admitted (`parts`): a member alone shows corners the others cover, so it may be refused where
//! the whole is not.
use crate::model::{Sketch, SolidDef};

/// A member of a union, as the copy writes it: a solid of the drawing; a placement `like` of a
/// member; or the body `like` with a member where it has a union, cut and bounded as it is.
#[derive(Clone)]
enum Tree {
    Leaf(u32),
    Placed { like: u32, of: Box<Tree> },
    Within { like: u32, stock: Box<Tree>, through: Vec<u32>, bound: Vec<Tree> },
}

/// The members of solid `id` in the order the body rule writes them (the stock, then what is put
/// on it), a union among them its own members, each placed as it is: itself alone where it is no
/// union. A body that is also cut or bounded is one only where `within` reads it so: each member
/// of what it puts together cut and bounded as it is, and by each member of what bounds it where
/// that is a union.
fn members(sk: &Sketch, id: usize, within: bool) -> Vec<Tree> {
    let like = id as u32;
    let of = |&o: &u32| members(sk, o as usize, within);
    match &sk.solids[id].def {
        SolidDef::Placed { source, .. } => match of(source) {
            one if one.len() == 1 => vec![Tree::Leaf(like)],
            many => many.into_iter().map(|m| Tree::Placed { like, of: Box::new(m) }).collect(),
        },
        SolidDef::Body { stock, on, through, bound } => {
            let put: Vec<Tree> = std::iter::once(stock).chain(on).flat_map(of).collect();
            if through.is_empty() && bound.is_empty() {
                // (a body of its stock alone is what its stock is, a union only as one within a body)
                return if on.is_empty() && (!within || put.len() == 1) { vec![Tree::Leaf(like)] } else { put };
            }
            if !within {
                return vec![Tree::Leaf(like)];
            }
            let mut bounds: Vec<Vec<Tree>> = vec![Vec::new()];
            for b in bound {
                let each = of(b);
                bounds = bounds.iter().flat_map(|had| each.iter().map(|m| {
                    had.iter().chain(std::iter::once(m)).cloned().collect()
                })).collect();
            }
            if put.len() * bounds.len() == 1 {
                return vec![Tree::Leaf(like)];
            }
            put.iter().flat_map(|m| bounds.iter().map(|b| Tree::Within {
                like, stock: Box::new(m.clone()), through: through.clone(), bound: b.clone(),
            })).collect()
        }
        _ => vec![Tree::Leaf(like)],
    }
}

/// Cut `c` and the solids it places, the outermost first: a sweep's last.
fn chain(sk: &Sketch, c: u32) -> Vec<u32> {
    let mut chain = vec![c];
    while let SolidDef::Placed { source, .. } = sk.solids[chain[chain.len() - 1] as usize].def {
        chain.push(source);
    }
    chain
}

/// The cuts of `body` that are sweeps of unions this distributes (`members`), each by its place in
/// the body's cuts and the chain of placements it stands the sweep at: the cut operand first, the
/// sweep last.
fn union_cuts(sk: &Sketch, body: usize) -> Vec<(usize, Vec<u32>)> {
    let Some(SolidDef::Body { through, .. }) = sk.solids.get(body).map(|s| &s.def) else {
        return Vec::new();
    };
    through.iter().enumerate().filter_map(|(k, &c)| {
        let chain = chain(sk, c);
        let p = *chain.last()? as usize;
        let SolidDef::Swept { source, .. } = sk.solids[p].def else { return None };
        let source = source as usize;
        let distributed = members(sk, source, true).len() > 1
            && !super::planar_subtraction::asks(sk, p) && !whole(sk, p)
            && (members(sk, source, false).len() > 1 || parts(sk, body, k, p));
        distributed.then_some((k, chain))
    }).collect()
}

/// Whether union sweep `p` is read whole, as its set (#721 F1d): one solid, its B-rep's faces all
/// joined by the edges they share, swept by a constant twist — a screw, a turn or a slide — whose
/// walk ends a characteristic at the concave corners where its members meet and trims the sheets
/// that meet there, wherever the kernel reads that B-rep. A union of separate solids is its
/// members' sweeps (its characteristic would part into a stretch a member, S2), and so is one under
/// any other motion (the generating class refuses a concave corner carried through the blank, T2).
fn whole(sk: &Sketch, p: usize) -> bool {
    let SolidDef::Swept { motion, .. } = sk.solids[p].def else { return false };
    let twisted = crate::motion::Family::read(sk, motion as usize).is_ok_and(|f| f.twist().is_some());
    twisted && super::cad::tool_brep(sk, p).is_ok_and(|b| connected(&b)
        && crate::brep::swept::tool::Tool::read(&b, super::cad::millimetres(sk)).is_ok())
}

/// Whether sweep `p` of a union within an intersection or a cut, `body`'s cut `k`, is read by the
/// union's members (#699 A): where the class it is asked whole refuses it, and each member's sweep
/// is admitted. Asked of the body cutting that sweep alone; remembered (`Caches::parts`).
fn parts(sk: &Sketch, body: usize, k: usize, p: usize) -> bool {
    sk.caches.parts.get_or(p, super::MemoKey::of(sk, body), || {
        let mut alone = sk.clone();
        let SolidDef::Body { through, .. } = &mut alone.solids[body].def else { return false };
        let kept = |c: u32| !super::cad::contains_sweep(sk, c as usize);
        let cut = through[k];
        let place = through[..k].iter().filter(|&&c| kept(c)).count();
        through.retain(|&c| kept(c));
        through.insert(place, cut);
        let options = super::admission::Options::default();
        let asked = |sk: &Sketch| super::admission::admit_written(sk, body, &options);
        if !matches!(asked(&alone), Err(super::admission::Error::Refused(_))) {
            return false;
        }
        let members = written(&alone, body, vec![(place, chain(sk, cut))]);
        !super::cad::contains_sweep(&members, body) || asked(&members).is_ok()
    })
}

/// Whether `b`'s faces are one solid's, each joined to the next by the edges they share.
fn connected(b: &crate::brep::topo::Brep) -> bool {
    let mut joined = crate::graph::UnionFind::new(b.faces().len());
    for uses in b.uses() {
        for w in uses.windows(2) { joined.union(w[0].face.index(), w[1].face.index()) }
    }
    !b.faces().is_empty() && joined.labels().1 == 1
}

/// `def` in `out` under the name and the rest of `sk`'s solid `like`: its index.
fn mint(sk: &Sketch, out: &mut Sketch, like: u32, def: SolidDef) -> u32 {
    out.solids.push(crate::model::SolidE { def, ..sk.solids[like as usize].clone() });
    (out.solids.len() - 1) as u32
}

/// Placement `like` minted again over solid `of`.
fn place(sk: &Sketch, out: &mut Sketch, like: u32, of: u32) -> u32 {
    let SolidDef::Placed { motion, at, .. } = &sk.solids[like as usize].def else {
        unreachable!("a placement")
    };
    mint(sk, out, like, SolidDef::Placed { source: of, motion: *motion, at: at.clone() })
}

/// The solid member `m` is, minted in `out` where the drawing has none.
fn plant(sk: &Sketch, out: &mut Sketch, m: &Tree) -> u32 {
    match m {
        Tree::Leaf(o) => *o,
        Tree::Placed { like, of } => {
            let of = plant(sk, out, of);
            place(sk, out, *like, of)
        }
        Tree::Within { like, stock, through, bound } => {
            let stock = plant(sk, out, stock);
            let bound = bound.iter().map(|b| plant(sk, out, b)).collect();
            let def = SolidDef::Body { stock, on: Vec::new(), through: through.clone(), bound };
            mint(sk, out, *like, def)
        }
    }
}

/// Whether nothing is left of solid `id`: its boundary built, and of no face.
fn nothing(sk: &Sketch, id: u32) -> bool {
    super::cad::recipe(sk, id as usize).ok()
        .and_then(|r| crate::brep::recipe::build(&r).ok())
        .is_some_and(|b| b.faces().is_empty())
}

/// Whether `body` cuts the sweep of a union this distributes, so that it is built from `lowered`.
pub fn lowers(sk: &Sketch, body: usize) -> bool {
    !union_cuts(sk, body).is_empty()
}

/// `sk` with each cut of `body` that is a union's sweep, or a placement of one, written as one cut
/// a member, in its place in the body's cuts: each member's sweep minted once however many
/// placements cut the union's, under the union's motion and over its roll, and each placement
/// minted again over it; `None` where `body` cuts no such sweep. Every solid minted keeps the name
/// of the one it copies, so what the body reads, reports and names is the document's; each
/// member's sweep is recorded in `Sketch::distributed` against the union's.
pub fn lowered(sk: &Sketch, body: usize) -> Option<Sketch> {
    let cuts = union_cuts(sk, body);
    if cuts.is_empty() {
        return None;
    }
    Some(written(sk, body, cuts))
}

/// `lowered` with those of `body`'s cuts that `cuts` lists (`union_cuts`).
fn written(sk: &Sketch, body: usize, cuts: Vec<(usize, Vec<u32>)>) -> Sketch {
    // each union's roll found on the drawing, so the copy reads it and does not march it again
    for (_, chain) in &cuts {
        let _ = super::roll::interval(sk, *chain.last().expect("a chain ends in its sweep") as usize);
    }
    let mut out = sk.clone();
    // each union's sweep's members' sweeps, minted once however many placements cut it
    let mut sweeps: std::collections::BTreeMap<u32, Vec<u32>> = Default::default();
    let mut written: Vec<(usize, Vec<u32>)> = Vec::new();
    for (k, chain) in cuts {
        let p = *chain.last().expect("a chain ends in its sweep");
        let swept = sweeps.entry(p).or_insert_with(|| {
            let SolidDef::Swept { source, motion, roll } = &sk.solids[p as usize].def else {
                unreachable!("a union's cut is a sweep")
            };
            members(sk, *source as usize, true).iter().filter_map(|m| {
                let tool = plant(sk, &mut out, m);
                // (what bounds or cuts a union may leave nothing of a member)
                if matches!(m, Tree::Within { .. }) && nothing(&out, tool) {
                    return None;
                }
                let def = SolidDef::Swept { source: tool, motion: *motion, roll: roll.clone() };
                let i = mint(sk, &mut out, p, def);
                out.distributed.insert(i, p);
                Some(i)
            }).collect()
        }).clone();
        // the placements between the body and the sweep, over each member's
        let between = &chain[..chain.len() - 1];
        written.push((k, swept.into_iter().map(|top| {
            between.iter().rev().fold(top, |top, &q| place(sk, &mut out, q, top))
        }).collect()));
    }
    let SolidDef::Body { through, .. } = &mut out.solids[body].def else {
        unreachable!("a body's cuts")
    };
    // from the last, so each cut's place is where the document wrote it
    for (k, tops) in written.into_iter().rev() {
        through.splice(k..=k, tops);
    }
    out
}

/// The sweep `swept` stands for: the union's whose member it sweeps (`lowered`), else itself.
pub fn union_of(sk: &Sketch, swept: usize) -> usize {
    sk.distributed.get(&(swept as u32)).map_or(swept, |&p| p as usize)
}
