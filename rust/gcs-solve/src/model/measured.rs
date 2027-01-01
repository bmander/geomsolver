//! **An equation of integrals the drawing states** (§6.25, #953): `integral(density(p) over p in
//! boat) == M`, `claim integral(1 over p in web) <= 42cm^3` — each side arithmetic over integrals,
//! numbers and the unknowns the drawing declares, each integral a body over a point `p` of a set
//! (a solid, a face of one or one drawn, a beam or a line one is drawn on, an instance's bodies) by the set's
//! own measure.  Stated, it is a row of the drawing (`CKind::Integral`) the solve holds; claimed,
//! it is judged on the solved drawing.  The words a document writes it in — `mass`, `volume`,
//! `area`, `moment`, `centroid`, `centerofmass` — are `std.measures`'s.  Pure data, set by
//! elaboration and carried by the Solvent source alone.

use super::scenario::Applied;
use super::{EntKind, EntRef};
use crate::expr::{Ast, Cmp};
use crate::units::Dim;

/// **What an integral is over**: a beam, a line a beam is drawn on, a solid, a face of one or
/// a face drawn in a plane (`Applied::Ent`) — or every body under an instance, each once.
#[derive(Clone, Debug, PartialEq)]
pub enum Domain {
    Of(Applied),
    Bodies(Vec<usize>),
}

impl Domain {
    /// The solids it is over: its bodies, or the solid it is or is a face of.
    pub fn solids(&self) -> Vec<usize> {
        match self {
            Domain::Of(a) => a.solid().into_iter().collect(),
            Domain::Bodies(b) => b.clone(),
        }
    }

    /// The face of a solid it is over, where it is one.
    pub fn face(&self) -> Option<&super::FaceRef> {
        match self {
            Domain::Of(Applied::Face(f)) => Some(f),
            _ => None,
        }
    }

    /// The face drawn in a plane it is over, where it is one: a region of its plane, of no solid
    /// (#312).
    pub fn drawn(&self) -> Option<usize> {
        match self {
            Domain::Of(Applied::Ent(e)) if e.kind == EntKind::Face => Some(e.i()),
            _ => None,
        }
    }

    /// Whether its own measure is an area: a face of a solid, or a face drawn.
    pub fn flat(&self) -> bool { self.face().is_some() || self.drawn().is_some() }
}

/// **What an integrand reads besides its point**, as numbers of the drawing the solve may move:
/// a point (three), a direction made unit (three: a line's, an axis's, a plane's normal), or a
/// line whole (six: its first point, then its direction).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Reading {
    Point(usize),
    Direction(EntRef),
    Line(EntRef),
}

impl Reading {
    /// How many of the integrand's variables it is.
    pub fn width(self) -> usize {
        match self {
            Reading::Line(_) => 6,
            _ => 3,
        }
    }

    /// **Where reading `x`'s numbers start among `reads`'**, each reading read once: its place,
    /// pushed where it is new — how the elaborator numbers a body's `#r` variables and the
    /// evaluator an equation's.
    pub fn slot(reads: &mut Vec<Reading>, x: Reading) -> usize {
        let k = reads.iter().position(|q| *q == x).unwrap_or_else(|| {
            reads.push(x);
            reads.len() - 1
        });
        reads[..k].iter().map(|q| q.width()).sum()
    }
}

/// The integrand's variables before its readings': the point's three numbers and the density
/// there.
pub const POINT_VARS: usize = 4;

/// **The name of the integrand's variable `k`**: `#x`, `#y`, `#z`, `#rho`, then each reading's
/// numbers `#r0`, `#r1`, … — names no document can spell.
pub fn integrand_var(k: usize) -> String {
    match k {
        0 => "#x".into(),
        1 => "#y".into(),
        2 => "#z".into(),
        3 => "#rho".into(),
        k => format!("#r{}", k - POINT_VARS),
    }
}

/// **The name of a side's variable for integral `j`**: `#0`, `#1`, … — before the unknowns, each
/// by its own name.
pub fn integral_var(j: usize) -> String {
    format!("#{j}")
}

/// **One integral**: over what (`over`), its body (`integrand`, over `integrand_var`s), and what
/// the body reads (`reads`, in the order its variables run).
#[derive(Clone, Debug, PartialEq)]
pub struct Integral {
    pub over: Domain,
    pub integrand: Ast,
    pub reads: Vec<Reading>,
}

impl Integral {
    /// The integrand's variables, its point's and its readings'.
    pub fn vars(&self) -> Vec<String> {
        let n = POINT_VARS + self.reads.iter().map(|r| r.width()).sum::<usize>();
        (0..n).map(integrand_var).collect()
    }

    /// Whether its body reads its point or anything of the drawing: an integral that does not
    /// is a number times its set's volume or mass, read as a whole over any set (a beam's, a
    /// prism's).
    pub fn local(&self) -> bool {
        let names = self.integrand.deps();
        !self.reads.is_empty() || ["#x", "#y", "#z"].iter().any(|v| names.contains(*v))
    }

    /// **Whether its body is a polynomial of degree two or less in its point** — a volume, a
    /// first moment, a second — read then through the ten moments of where it is taken, exactly.
    pub fn quadratic(&self) -> bool {
        degree(&self.integrand).is_some_and(|d| d <= 2)
    }
}

/// An expression's degree in the integral's point (`#x`, `#y`, `#z`): `None` where it is no
/// polynomial in it — a root, a quotient by it, a function of it, a power it varies.
fn degree(a: &Ast) -> Option<u32> {
    let point = |v: &str| ["#x", "#y", "#z"].contains(&v);
    match a {
        Ast::Num(..) | Ast::Off(_) => Some(0),
        Ast::Var(v) => Some(u32::from(point(v))),
        Ast::Neg(x) | Ast::As(_, _, x) | Ast::Of(_, _, x) | Ast::Within(x, ..) => degree(x),
        Ast::Bin(op, x, y) => {
            let (dx, dy) = (degree(x)?, degree(y)?);
            match op {
                crate::expr::Op::Add | crate::expr::Op::Sub => Some(dx.max(dy)),
                crate::expr::Op::Mul => Some(dx + dy),
                crate::expr::Op::Div => (dy == 0).then_some(dx),
                crate::expr::Op::Pow => match &**y {
                    Ast::Num(k, _) if *k >= 0.0 && k.fract() == 0.0 && *k <= 8.0 => {
                        Some(dx * *k as u32)
                    }
                    _ => (dx == 0 && dy == 0).then_some(0),
                },
            }
        }
        Ast::Call(_, args) => args.iter().all(|x| degree(x) == Some(0)).then_some(0),
        Ast::Measure(..) | Ast::If(..) => None,
    }
}

/// **An equation the drawing states** (§6.25): its integrals, its two sides over them (`lhs`,
/// `rhs`, each over `integral_var`s and then the `unknowns` by name), how they compare (`==`
/// stated or claimed; `<=` and `>=` claimed alone), whether it is claimed, and what its sides
/// are.
#[derive(Clone, Debug, PartialEq)]
pub struct Measured {
    pub integrals: Vec<Integral>,
    pub lhs: Ast,
    pub rhs: Ast,
    pub unknowns: Vec<String>,
    pub compare: Cmp,
    pub claim: bool,
    pub dim: Dim,
}

impl Measured {
    /// The sides' variables: each integral's, then each unknown's.
    pub fn vars(&self) -> Vec<String> {
        (0..self.integrals.len()).map(integral_var).chain(self.unknowns.iter().cloned()).collect()
    }

    /// Every solid any of its integrals is over, each once, in the order first named.
    pub fn solids(&self) -> Vec<usize> {
        let mut out: Vec<usize> = Vec::new();
        for s in self.integrals.iter().flat_map(|i| i.over.solids()) {
            if !out.contains(&s) {
                out.push(s);
            }
        }
        out
    }
}

// Object file schema.
crate::choice!(Domain { Of(a0), Bodies(a0) });
crate::record!(Integral { over, integrand, reads });
crate::record!(Measured { integrals, lhs, rhs, unknowns, compare, claim, dim });
crate::choice!(Reading { Point(a0), Direction(a0), Line(a0) });
