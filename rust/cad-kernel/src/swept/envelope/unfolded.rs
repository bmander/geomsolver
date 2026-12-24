//! **Whether a surface's contact folds, proved** (#1119 §2; Adsul, Machchhar and Sohoni, *Local and
//! Global Analysis of Parametric Solid Sweeps*, Theorem 33): where `F″`, the second rate by the roll
//! of a fixed point's distance from the tool, is above nought at every contact of a tool whose
//! faces meet smoothly, the roll can be cut into stretches each of whose sweeps is simple — every
//! sheet of its boundary an immersion, no fold to cut at. Where it is less than nought at one
//! contact the tool at the instants beside holds that point within it, and the sheet is past a fold.
//!
//! `F″` is a closed form (`smooth::second_rate`) and continuous, so it is bounded over a box of the
//! surface's parameters and the roll, as `n · v` is (`contact_fold`, over Taylor models), and not
//! read at points a fold can pass between.
use super::{Cell,contact_fold,field,middle,valid,variables};
use crate::{KernelError,Surface,Trajectory,Twist,V};
use crate::jets::{self,S};
use crate::swept::smooth;

/// What `folds` proves of a surface's contact over a stretch of the roll.
#[derive(Clone,Debug,PartialEq)]
pub enum Folds {
    /// No contact at or past a fold: over boxes covering all of it, each holds no contact or `F″`
    /// above nought at every point.
    None,
    /// A contact past a fold: its `(u, v)` and the instant, `n · v` nought there to the rounding,
    /// and `F″` there, less than nought by more than its own rounding.
    Past { uvt: V,rate: f64 },
    /// Neither, the work spent: the boxes `[u, v, roll]` left, one of which holds whatever fold there
    /// is. Never read as no fold.
    Undecided(Vec<[[f64;2];3]>),
}

/// The smallest box halved, as a part of the whole each way: past it a box is left undecided.
const FLOOR: f64 = 1e-6;

/// **Whether `surface`'s contact folds under `path` over `roll`** (`Folds`), its parameters over
/// `domain`, `reversed` where the tool lies on the side its normal `Su × Sv` points to: the box
/// halved, longest way first, until each piece holds no contact or no fold, or a contact past one is
/// found, or `boxes` of them are read. The surface's own breaks part it first.
///
/// It is the surface's whole patch it is asked of, not a trimmed face of it: no fold of the one is
/// none of the other, and a contact past a fold is a place to ask of the face. An edge's fan is not
/// asked: its `F″` is unbounded above. A plane that slides in itself has `F″` nought all along its
/// contact and is undecided, as is a pole, where the normal is not defined.
pub fn folds(surface: &Surface,path: &Trajectory,domain: [[f64;2];2],roll: [f64;2],reversed: bool,boxes: usize) -> Result<Folds,KernelError> {
    let roll = [roll[0].min(roll[1]),roll[0].max(roll[1])];
    if !domain.iter().copied().all(valid) || !valid(roll) || boxes == 0 {
        return Err(KernelError::failed("a fold is asked over finite, nonempty spans and at least one box"))
    }
    let side = if reversed { -1. } else { 1. };
    let pieces = |k: usize| -> Vec<[f64;2]> {
        let mut at = vec![domain[k][0]];
        at.extend(surface.breaks(k,domain[k]));
        at.push(domain[k][1]);
        at.windows(2).map(|w| [w[0],w[1]]).filter(|&w| valid(w)).collect()
    };
    let whole: Cell = [domain[0],domain[1],roll];
    let size = whole.map(|[a,b]| b-a);
    let mut queue: std::collections::VecDeque<Cell> = pieces(0).into_iter().flat_map(|u| pieces(1).into_iter().map(move |v| [u,v,roll])).collect();
    let mut left = Vec::new();
    let mut read = 0;
    while let Some(cell) = queue.pop_front() {
        if read >= boxes { left.push(cell); continue }
        read += 1;
        let [u,v,t] = variables(cell);
        let x = jets::surface(surface,S::var(0,u),S::var(1,v)).ok_or_else(||
            KernelError::refused("the surface has no analytic derivatives to bound a fold by"))?;
        let bounded = jets::twist(path,t,2).map(|(w,b)| contact_fold(x,w,b));
        if let Some((g,h,_)) = bounded {
            if !g.value().range().has_zero() { continue }
            // (`H` is `F″` along `Su × Sv` times the partials' Gram determinant and the normal's length)
            let h = h.value().range();
            if side > 0. && h.lo() > 0. || side < 0. && h.hi() < 0. { continue }
        }
        if let Some((uvt,rate)) = past(surface,path,cell,side) { return Ok(Folds::Past {uvt,rate}) }
        let part = |k: usize| (cell[k][1]-cell[k][0])/size[k];
        let k = (0..3).max_by(|&i,&j| part(i).total_cmp(&part(j))).unwrap();
        let m = middle(cell[k]);
        if part(k) <= FLOOR || !(cell[k][0] < m && m < cell[k][1]) { left.push(cell); continue }
        let (mut a,mut b) = (cell,cell);
        a[k][1] = m;
        b[k][0] = m;
        queue.extend([a,b]);
    }
    Ok(if left.is_empty() { Folds::None } else { Folds::Undecided(left) })
}

/// A contact in `cell` past a fold, sought from its middle down `n · v`'s own rates: its place, and
/// `F″` there toward the outside.
fn past(surface: &Surface,path: &Trajectory,cell: Cell,side: f64) -> Option<(V,f64)> {
    let mut q = cell.map(middle);
    let half = cell.map(|[a,b]| 0.5*(b-a));
    for _ in 0..8 {
        let (g,_) = field(surface,path,q)?;
        // (each parameter's rate by the part of the box it runs, so no one of them carries the step
        // out of it)
        let d: V = std::array::from_fn(|k| g.d(k)*half[k]);
        let dd: f64 = d.iter().map(|x| x*x).sum();
        if !(dd > 0.) { return None }
        for k in 0..3 { q[k] -= g.value()*d[k]/dd*half[k] }
        if (0..3).any(|k| !(q[k] >= cell[k][0] && q[k] <= cell[k][1])) { return None }
    }
    // (the twist and its rate, in closed form off the same jet)
    let (omega,v0) = jets::twist(path,q[2],2)?;
    let w = Twist {omega:omega.map(|c| c.value()),v0:v0.map(|c| c.value())};
    let dw = Twist {omega:omega.map(|c| c.d(2)),v0:v0.map(|c| c.d(2))};
    let uv = [q[0],q[1]];
    let (x,su,sv) = surface.d1(uv);
    let n = crate::util::space::normalised(crate::util::space::cross(su,sv))?;
    let v = w.velocity(x);
    if !(crate::util::space::dot(n,v).abs() <= 1e-12*crate::util::space::norm(v)) { return None }
    let (rate,terms) = smooth::second_rate(surface,uv,&w,&dw)?;
    let rate = side*rate;
    (rate < -PAST*terms).then_some((q,rate))
}

/// How much of the terms `F″` is made of it is less than nought by, for a contact to be past a fold.
const PAST: f64 = 1e-9;
