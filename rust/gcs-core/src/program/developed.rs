//! **Developable panels, built** (#645): what the flattener recognised (`flatten::developable`)
//! made into the drawing — a band's term at its region solid's probe (`RegionShape::Sheet`), and a
//! development's laid rails, `a` and `b`, curves drawn in its plane over its home ruling's ends
//! (`model::Developed`).

use super::elaborate::Elab;
use super::{Code, Diag, Made};
use crate::flatten::developable::{DevelopedInfo, EnclosedInfo, MemberInfo, RailInfo, SheetInfo};
use crate::model::{EntKind, EntRef, Rail};

/// A rail by the entities the drawing built for its names, or the name that names none.
fn rail(cx: &Elab<'_>, r: &RailInfo) -> Result<Rail, String> {
    let links = r.links.iter().map(|n| {
        cx.res.of.get(n).copied().filter(|e| matches!(e.kind,
            EntKind::Line | EntKind::Arc | EntKind::Circle | EntKind::Spline | EntKind::Curve
            | EntKind::Traced)).ok_or_else(|| format!("`{}` is no path a panel runs along",
                crate::program::public_path(n)))
    }).collect::<Result<Vec<EntRef>, String>>()?;
    Ok(Rail { links, chain: r.chain, closed: r.closed, reversed: r.reversed })
}

/// A panel's two rails, or why one names no path.
fn rails(cx: &Elab<'_>, r: &[RailInfo; 2]) -> Result<[Rail; 2], String> {
    Ok([rail(cx, &r[0])?, rail(cx, &r[1])?])
}

/// **Each closed shell's inside at its probe** (#953): its members — each panel by its rails,
/// each face of the drawing by its entity — the probe's term, as a band's is.
pub(super) fn enclosed(cx: &mut Elab<'_>, shells: &[EnclosedInfo]) {
    for s in shells {
        let Some(p) = cx.res.of.get(&s.probe).copied() else { continue };
        let members = s.members.iter().map(|m| Ok(match m {
            MemberInfo::Sheet { rails: r, name } => {
                crate::model::Member::Sheet { rails: Box::new(rails(cx, r)?), name: name.clone() }
            }
            MemberInfo::Face { face, name } => {
                let f = cx.res.of.get(face).copied().filter(|e| e.kind == EntKind::Face)
                    .ok_or_else(|| format!("`{name}` is no panel and no face of the drawing: a \
                        closed shell is panels and faces"))?;
                crate::model::Member::Face { face: f.i() as u32, name: name.clone() }
            }
        })).collect::<Result<Vec<_>, String>>();
        let members = match members {
            Ok(m) => m,
            Err(m) => {
                cx.diags.push(Diag::new(Code::E040, s.span, None, m));
                continue;
            }
        };
        let term = crate::model::RegionTerm {
            shape: crate::model::RegionShape::Enclosed { members },
            cmp: crate::vocab::Cmp::Le,
            lo: crate::model::TermNumber::stated(0.0),
            hi: None,
            grow: None,
            through: Vec::new(),
            name: crate::program::public_path(&s.name),
        };
        cx.probes.terms.entry(p.i()).or_default().push(term);
    }
}

/// **Each band's term at its probe** (#645): the panel's rails and the band's side and thickness,
/// once the probes are known — its region solid takes it as it takes every term of its probe.
pub(super) fn sheets(cx: &mut Elab<'_>, sheets: &[SheetInfo]) {
    for s in sheets {
        let Some(p) = cx.res.of.get(&s.probe).copied() else { continue };
        let rails = match rails(cx, &s.rails) {
            Ok(r) => r,
            Err(m) => {
                cx.diags.push(Diag::new(Code::E040, s.span, None, m));
                continue;
            }
        };
        let term = crate::model::RegionTerm {
            shape: crate::model::RegionShape::Sheet { rails: Box::new(rails), side: s.side },
            cmp: crate::vocab::Cmp::Le,
            lo: crate::model::TermNumber::stated(s.d),
            hi: None,
            grow: None,
            through: Vec::new(),
            name: crate::program::public_path(&s.name),
        };
        cx.probes.terms.entry(p.i()).or_default().push(term);
    }
}

/// **Each panel the document names** (#645), by its name and its rails, for the report: a rail
/// that names no path is said where the panel is used, so it is passed by here.
pub(super) fn panels(cx: &mut Elab<'_>, panels: &[(String, [RailInfo; 2])]) {
    for (name, info) in panels {
        if let Ok(rails) = rails(cx, info) {
            cx.sk.panels.push(crate::model::Panel { name: crate::program::public_path(name), rails });
        }
    }
}

/// **Each development's laid rails** (#645), once the geometry is built and before a relation
/// reads them: `{flat}.a` and `{flat}.b`, curves over its home ruling's ends `f` and `g`, the
/// panel built between the rails and laid from the home point (`model::Developed`).
pub(super) fn developments(cx: &mut Elab<'_>, developed: &[DevelopedInfo],
                           stmts: &[&crate::ir::Statement]) {
    for dv in developed {
        let at = |cx: &mut Elab<'_>, m: String| {
            cx.diags.push(Diag::new(Code::E040, dv.span, None, m));
        };
        let point = |cx: &Elab<'_>, n: &str| cx.res.of.get(n).copied()
            .filter(|e| e.kind == EntKind::Point);
        let (Some(f), Some(g)) = (point(cx, &format!("{}f", dv.prefix)),
                                  point(cx, &format!("{}g", dv.prefix))) else { continue };
        // its rails are curves of a plane: with none, its ends are points in space, which no laid
        // rail runs between
        if [f, g].iter().any(|p| cx.sk.plane_of(p.i()).is_none()) {
            at(cx, "a development is laid flat in a plane: write it `in` one".to_string());
            continue;
        }
        let Some(s) = point(cx, &dv.home) else {
            at(cx, format!("`{}` is no point to lay a panel from", crate::program::public_path(&dv.home)));
            continue;
        };
        let rails = match rails(cx, &dv.rails) {
            Ok(r) => r,
            Err(m) => {
                at(cx, m);
                continue;
            }
        };
        // the constants' width, the same for either rail's image
        let probe = crate::model::Developed { rails: rails.clone(), s: s.idx, d: dv.d, which: 0,
                                              n_const: 0 };
        let n_const = match probe.consts(&cx.sk) {
            Ok(k) => k.len(),
            Err(m) => {
                at(cx, m);
                continue;
            }
        };
        // the statement the instance was written as: what the curves are recorded against
        let st = stmts.iter().find(|st| st.span == dv.span).copied();
        for (which, name) in ["a", "b"].into_iter().enumerate() {
            let dev = crate::model::Developed { which: which as u8, n_const, ..probe.clone() };
            let key = format!("{}{name}", dv.prefix);
            cx.sk.curve_defs.push(crate::model::developed_def(format!("developed:{key}"), dev));
            cx.sk.curves.push(crate::model::CurveE {
                def: (cx.sk.curve_defs.len() - 1) as u32,
                args: vec![f, g],
                unknowns: Vec::new(),
                values: Vec::new(),
                over: crate::model::Running::new("t", crate::units::Dim::SCALAR, 0.0, 1.0),
                home: crate::model::Home::At(0.0),
                pose: Vec::new(),
                class: Default::default(),
                trim: None,
                extrusion: false,
                length: None,
                turns: None,
                pegs: Vec::new(),
                slides: Vec::new(),
            });
            let e = EntRef::new(EntKind::Curve, cx.sk.curves.len() - 1);
            // the home ruling's image as long as the ruling: one row, the first rail's, which its
            // body implies (`Owner::Developed`)
            cx.sk.derive(crate::model::Owner::Developed(e.idx));
            cx.res.of.insert(key.clone(), e);
            cx.map.bind(&key, e, crate::syntax::Named::Written);
            if let Some(st) = st {
                cx.map.record(st, Made::Ent(e));
            }
        }
    }
}
