//! NOT FOR MERGING (#1804): each built sweep's edges and fine mesh vertices read against the moving tool, at
//! the end of `closed::judge`, one line each to the file `FLAP` names. `least` finds the instant on the tool's
//! mesh: where that is coarse (`pieces`, sag 0.025) it reports points of balls some 0.01 outside that lie on the
//! sweep to rounding, and marks them WRONG. Mesh the tool finer there before believing it.
use super::member::{Solid,Swept};
use crate::query::{Located,Place};
use crate::topo::Brep;
use std::io::Write;
#[allow(unused_imports)]
use crate::util::fmath::Det;
type V = [f64;3];

fn sd(tool: &Solid,p: V,exact: bool) -> f64 {
    let (d,inside) = if exact { let x = tool.near_exact(p); (x.0,x.1) } else { tool.signed_near(p) };
    if inside { -d } else { d }
}

/// The least signed distance of the tool from `p` over the roll, and when.
pub fn least(swept: &Swept,p: V,scale: f64) -> (f64,f64) {
    let [a,b] = swept.roll;
    let speed = crate::util::interval::Interval::new(a.min(b),a.max(b)).ok()
        .and_then(|d| swept.path.inverse_point_speed_bound(p,d).ok()).unwrap_or(0.);
    let n = ((speed*(b-a).abs()/(0.02*scale)).ceil() as usize).clamp(300,6000);
    let h = (b-a)/n as f64;
    let at = |t: f64,x: bool| swept.path.pose(t).map_or(f64::INFINITY,|m| sd(swept.tool,m.inverse().point(p),x));
    let v: Vec<f64> = (0..=n).map(|k| at(a+h*k as f64,false)).collect();
    let mut low: Vec<usize> = (0..=n).filter(|&k| (k == 0 || v[k] <= v[k-1]) && (k == n || v[k] <= v[k+1])).collect();
    low.sort_by(|&i,&j| v[i].total_cmp(&v[j]));
    let m0 = v[low[0]];
    let mut best = (f64::INFINITY,a);
    for &k in low.iter().take(5) {
        if v[k] > m0+(speed*h.abs()).max(4.*swept.tool.sag) { break }
        let (mut l,mut r) = (a+h*k.saturating_sub(1) as f64,a+h*(k+1).min(n) as f64);
        for i in 0..42 {
            let x = i >= 8;
            let (c,d) = (r-0.618034*(r-l),l+0.618034*(r-l));
            if at(c,x) < at(d,x) { r = d } else { l = c }
        }
        for t in [a+h*k as f64,l,0.5*(l+r),r] { let d = at(t,true); if d < best.0 { best = (d,t) } }
    }
    best
}

/// Read `built`; one line to the file `FLAP` names.
pub fn read(label: &str,built: &Brep,swept: &Swept,domain: Option<&Brep>,cut: bool,tol: f64) {
    let Ok(file) = std::env::var("FLAP") else { return };
    let clock = std::time::Instant::now();
    let size = built.size();
    let bar = (2e-5*size).max(4.*tol);
    let mut pts: Vec<(V,usize,bool)> = Vec::new();
    for (i,e) in built.edges().iter().enumerate() {
        let Some(u) = built.uses()[i].first() else { continue };
        for k in 0..=32 { pts.push((e.point(e.t[0]+(e.t[1]-e.t[0])*(k as f64+0.013*(k%7) as f64*((k<32) as u8 as f64))/32.,built.vertices()),u.face.index(),true)) }
    }
    let mut unmeshed = 0;
    for fi in 0..built.faces().len() {
        let Ok(m) = crate::mesh::mesh_faces(built,bar,0.05,&|i| i == fi) else { unmeshed += 1; continue };
        let mut q: Vec<[u64;3]> = m.tris.iter().flatten().map(|&i| m.pts[i as usize].map(f64::to_bits)).collect();
        q.sort(); q.dedup();
        let step = q.len().div_ceil(1200).max(1);
        pts.extend(q.into_iter().step_by(step).map(|c| (c.map(f64::from_bits),fi,false)));
    }
    let step = pts.len().div_ceil(24_000).max(1);
    let pts: Vec<_> = pts.into_iter().enumerate().filter(|(i,_)| i%step == 0).map(|x| x.1).collect();
    let domain = domain.map(|d| (Located::new(d,tol),crate::geom::tolerance(d.size()).max(tol)));
    let toolsize = { let (lo,hi) = (swept.tool.mesh_box().0,swept.tool.mesh_box().1); crate::util::space::distance(lo,hi) };
    let read = crate::util::par::indices(pts.len(),|i| -> Option<(f64,f64)> {
        let (p,..) = pts[i];
        let near = match &domain { None => false,Some((d,t)) => {
            if d.solid_place(p) != Place::In { true } else { d.nearest_unsigned(p,64.*t).is_some() } } };
        if near && !cut { return None }
        let (d,t) = least(swept,p,toolsize);
        // (on the blank's own boundary, clear of the sweep: held)
        if near && d > 0. { return Some((0.,t)) }
        Some((d,t))
    });
    let (mut inside,mut outside) = ((0.,0,f64::NAN),(0.,0,f64::NAN));
    let (mut n,mut past) = (0,std::collections::BTreeMap::<usize,usize>::new());
    let wrong = 1e-5*size;
    for (i,r) in read.iter().enumerate() { if let Some((d,t)) = *r {
        n += 1;
        if d < inside.0 { inside = (d,i,t) } if d > outside.0 { outside = (d,i,t) }
        if d.abs() > wrong { *past.entry(pts[i].1).or_default() += 1 }
    } }
    let say = |x: (f64,usize,f64)| if x.0 == 0. { "0".to_string() } else { let q = pts[x.1];
        format!("{:.2e} at {:?} face {} {} {} t {}",x.0,q.0,q.1,built.faces()[q.1].surface.kind(),if q.2 {"edge"} else {"mesh"},x.2) };
    let rel = inside.0.abs().max(outside.0)/size;
    let mark = if past.is_empty() { "ok" } else { "WRONG" };
    let line = format!("{mark} rel {rel:.1e} | {} | {label} | faces {} size {size:.4} tol {tol:.1e} toolsag {:.1e} pts {n}/{} unmeshed {unmeshed} | inside {} | outside {} | past {:?} | {:.0?}\n",
        std::thread::current().name().unwrap_or("?"),built.faces().len(),swept.tool.sag,pts.len(),say(inside),say(outside),past,clock.elapsed());
    if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(file) { let _ = f.write_all(line.as_bytes()); }
}

/// For an example: a build read against its tool, no domain.
pub fn whole(label: &str,built: &Brep,tool: &Brep,path: &crate::trajectory::Trajectory,roll: [f64;2],tol: f64) {
    let solid = Solid::new(tool,1e-4*tool.size(),1.).unwrap();
    read(label,built,&Swept::new(&solid,path,roll),None,false,tol)
}
