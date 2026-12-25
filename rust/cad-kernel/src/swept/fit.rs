//! **A run of sheets fitted through exact points** (the rack's road's, `generated`, and the smooth
//! tool's, `smooth`): each sheet of a run read on one grid along them all, its rows interpolated
//! through exact points and its grid halved only where a point between two sites misses, two
//! neighbours sharing one rail.
use crate::nurbs::{interpolate,BSpline,Net};
use crate::util::space::distance;
use super::closed::Unbuilt;

type V = [f64;3];

/// The refusal of a run's sheet not fitted.
fn unfitted(why: &str) -> Unbuilt { Unbuilt::failed(format!("a run's fitted sheets: {why}")) }

/// The degree the sheets are fitted at, both ways.
pub(crate) const DEGREE: usize = 5;

/// **A way a run's sheets are charted** (`fitted`): one row read at each site along, `s` from nought
/// to one (`row`: the readings every point of it shares, read once), and each element's point of it
/// at `w` across, from nought to one.
pub(crate) trait Chart: Sync {
    type Row: Send+Sync;
    fn row(&self,s: f64) -> Result<Self::Row,Unbuilt>;
    fn point(&self,row: &Self::Row,e: usize,w: f64) -> Result<V,Unbuilt>;
}

/// **A run's sheets fitted on one grid along them** (`chart`'s: the thread's slices or its turn's,
/// `generated`; the contact's roll, `smooth`), each
/// within `tol`: each element's rows across it interpolated at every site of the grid, through its
/// exact points (its rails the corners' points, shared with its neighbours), then their poles along
/// it (`nurbs::net_of_rows`). Each element's sites across it, and the run's sites along it, start
/// as few as the degree takes and are halved only where a point between two of them misses, halfway
/// or, where every middle holds, by whole turns lost beside it (`refined`): a sheet bends harder in some places than others — a flank over the turn hardest at
/// the window's ends, where its miss at the middle of a span stood five orders of magnitude over
/// the miss at the window's middle, so a grid doubled all over to fit its ends (64 × 256, 108 MB
/// of STEP) carried eight times the poles one halved where it misses does (27 × 72). Each two
/// neighbours' shared rail is then one curve, laid as both nets' edge row.
pub(crate) fn fitted<C: Chart>(run: &[impl std::fmt::Debug],chart: &C,tol: f64) -> Result<Vec<Net>,Unbuilt> {
    let even = |n: usize| -> Vec<f64> { (0..=n).map(|i| i as f64/n as f64).collect() };
    let mut across: Vec<Vec<f64>> = vec![even(DEGREE);run.len()];
    let mut along = even(DEGREE);
    // every row read, by its site's bits: a site kept from one round to the next is the same
    // number, so each row is read once over all the rounds
    let mut read_rows: std::collections::BTreeMap<u64,C::Row> = std::collections::BTreeMap::new();
    loop {
        // every site along and halfway between each two (the misses along read there)
        let halves: Vec<f64> = along.windows(2).flat_map(|w| [w[0],0.5*(w[0]+w[1])]).chain(along.last().copied()).collect();
        let new: Vec<f64> = halves.iter().copied().filter(|s| !read_rows.contains_key(&s.to_bits())).collect();
        for (s,row) in new.iter().zip(crate::util::par::map(&new,|&s| chart.row(s))) { read_rows.insert(s.to_bits(),row?); }
        let rows: Vec<&C::Row> = halves.iter().map(|s| &read_rows[&s.to_bits()]).collect();
        let mut nets = Vec::with_capacity(run.len());
        // (each element's most miss at the middles, across it and along)
        let mut middles = Vec::with_capacity(run.len());
        let mut grown = false;
        let mut missed_along = vec![false;along.len()-1];
        for (e,el) in run.iter().enumerate() {
            let tu = &across[e];
            let lines: Vec<BSpline> = crate::util::par::indices(along.len(),|i| {
                let pts = tu.iter().map(|&w| chart.point(rows[2*i],e,w)).collect::<Result<Vec<V>,_>>()?;
                interpolate(&pts,tu,DEGREE).ok_or_else(|| unfitted("a row not interpolated"))
            }).into_iter().collect::<Result<_,_>>()?;
            let net = crate::nurbs::net_of_rows(&lines,&along,DEGREE).ok_or_else(|| unfitted("a column not interpolated"))?;
            let off = |u: f64,j: usize| -> Result<f64,Unbuilt> { Ok(distance(net.point(u,halves[j]),chart.point(rows[j],e,u)?)) };
            // across: at the middle of each span of its sites, at every site along; along: at every
            // site across, halfway between each two sites along
            let read: Vec<(Vec<f64>,Vec<f64>)> = crate::util::par::indices(halves.len(),|j| -> Result<_,Unbuilt> {
                if j%2 == 0 { Ok((tu.windows(2).map(|w| off(0.5*(w[0]+w[1]),j)).collect::<Result<_,_>>()?,Vec::new())) }
                else { Ok((Vec::new(),tu.iter().map(|&u| off(u,j)).collect::<Result<_,_>>()?)) }
            }).into_iter().collect::<Result<_,_>>()?;
            let mut missed_across = vec![false;tu.len()-1];
            let (mut most_across,mut most_along) = (0f64,0f64);
            let mut worst = (0.,0.);
            for (j,(a,b)) in read.iter().enumerate() {
                for (i,&miss) in a.iter().enumerate() {
                    if miss > most_across { worst = (halves[j],0.5*(tu[i]+tu[i+1])) }
                    most_across = most_across.max(miss); missed_across[i] |= miss > tol;
                }
                for &miss in b { most_along = most_along.max(miss); missed_along[j/2] |= miss > tol; }
            }
            if crate::debug() { eprintln!("fit: {el:?} on {} × {}: misses {most_across:.2e} across (worst at {:.6} along, {:.4} across), {most_along:.2e} along",
                tu.len()-1,along.len()-1,worst.0,worst.1) }
            if missed_across.iter().any(|&m| m) {
                across[e] = refined(tu,&missed_across);
                if across[e].len() > 513 { return Err(unfitted("a sheet not fitted across within the tolerance")) }
                grown = true;
            }
            nets.push(net);
            middles.push([most_across,most_along]);
        }
        if missed_along.iter().any(|&m| m) {
            along = refined(&along,&missed_along);
            if along.len() > 1025 { return Err(unfitted("a sheet not fitted along within the tolerance")) }
            grown = true;
        }
        if grown { continue }
        // **a run whose middles hold is read beside them for whole turns lost before it is kept**
        // (`nurbs::BESIDE`): sites and middles alike stand on a sheet that winds whole turns more a
        // span than its fit, off it beside them by far more than at them (`nurbs::wound`)
        for w in crate::nurbs::BESIDE {
            let between: Vec<f64> = along.windows(2).map(|s| s[0]+w*(s[1]-s[0])).collect();
            let beside: Vec<C::Row> = crate::util::par::map(&between,|&s| chart.row(s)).into_iter().collect::<Result<_,_>>()?;
            for (e,net) in nets.iter().enumerate() {
                let tu = &across[e];
                let miss = |u: f64,s: f64,row: &C::Row,middle: f64| -> Result<bool,Unbuilt> {
                    Ok(crate::nurbs::wound(distance(net.point(u,s),chart.point(row,e,u)?),middle,tol)) };
                for (j,m) in crate::util::par::indices(between.len(),|j| -> Result<bool,Unbuilt> {
                    for &u in tu { if miss(u,between[j],&beside[j],middles[e][1])? { return Ok(true) } }
                    Ok(false)
                }).into_iter().enumerate() { missed_along[j] |= m? }
                let missed: Vec<bool> = crate::util::par::indices(tu.len()-1,|i| -> Result<bool,Unbuilt> {
                    let u = tu[i]+w*(tu[i+1]-tu[i]);
                    for (j,&s) in along.iter().enumerate() { if miss(u,s,rows[2*j],middles[e][0])? { return Ok(true) } }
                    Ok(false)
                }).into_iter().collect::<Result<_,_>>()?;
                if missed.iter().any(|&m| m) {
                    across[e] = refined(tu,&missed);
                    if across[e].len() > 513 { return Err(unfitted("a sheet not fitted across within the tolerance")) }
                    grown = true;
                }
            }
            if missed_along.iter().any(|&m| m) {
                along = refined(&along,&missed_along);
                if along.len() > 1025 { return Err(unfitted("a sheet not fitted along within the tolerance")) }
                grown = true;
            }
            if grown { break }
        }
        if grown { continue }
        // each shared rail one curve, the edge row of both its nets
        for r in 1..run.len() {
            let rail = nets[r-1].poles.last().expect("a row of poles").clone();
            nets[r].poles[0] = rail;
            nets[r].forget();
        }
        return Ok(nets)
    }
}

/// **Interpolation sites halved where they miss** (`fitted`): each span of `sites` that `missed`
/// halved, then any span more than twice as long as a neighbour halved too, until none is — an
/// interpolant through sites crowded beside sparse ones sways between the sparse ones.
fn refined(sites: &[f64],missed: &[bool]) -> Vec<f64> {
    let mut out: Vec<f64> = vec![sites[0]];
    for (w,&m) in sites.windows(2).zip(missed) {
        if m { out.push(0.5*(w[0]+w[1])) }
        out.push(w[1]);
    }
    loop {
        let span = |k: usize,o: &[f64]| o[k+1]-o[k];
        let n = out.len()-1;
        let wide: Vec<usize> = (0..n).filter(|&k| (k > 0 && span(k,&out) > 2.*span(k-1,&out)*(1.+1e-12))
            || (k+1 < n && span(k,&out) > 2.*span(k+1,&out)*(1.+1e-12))).collect();
        if wide.is_empty() { return out }
        for &k in wide.iter().rev() { let m = 0.5*(out[k]+out[k+1]); out.insert(k+1,m) }
    }
}
