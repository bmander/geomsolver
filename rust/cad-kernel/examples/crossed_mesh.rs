//! **The crossed tumbling tori's Booleans meshed** (#880, brep-bench's
//! `swept/tumbling-torus-crossed-*`): the pair built as the bench builds them (`closed::ring` at
//! the tube's r/250 and r/50000), one Boolean of them at the members' tolerance, its `check` at
//! that and at the kernel's own (`geom::tolerance`), and its mesh at the bench runner's bar — each
//! side of the mesh not used once each way, by its points' ids, with the faces that use it, and each
//! face with triangles drawn twice, its loop's edges. `FACE_LINE=fi,u0,v0,u1,v1` reads face `fi`'s
//! box by its pcurves and its surface's point and normal along a line of its parameters.
//!
//! `cargo run --release -p cad-kernel --example crossed_mesh -- union|cut|common`
use cad_kernel::boolean::{combined,Op};
#[path = "support/bench.rs"]
mod bench;
use std::collections::BTreeMap;
use std::time::Instant;

fn main() {
    // (what the kernel says and where it writes, as this process's environment asks: #1082)
    let _ = cad_kernel::Context::from_vars(|k| std::env::var_os(k)).set_default();
    let op = match std::env::args().nth(1).as_deref() { Some("cut") => Op::Cut,Some("common") => Op::Common,_ => Op::Union };
    let (tube_r,roll) = (0.22,[-100f64.to_radians(),100f64.to_radians()]);
    let tol = tube_r/50_000.;
    let built = |obs: f64| {
        let (tool,path) = bench::tumbling([3.,0.,2.],2.,tube_r,0.7,45.,20.,0.7071,obs);
        cad_kernel::swept::closed::ring(&tool,&path,roll,tube_r/250.,tol).unwrap()
    };
    let clock = Instant::now();
    let (a,b) = (built(1.),built(-1.));
    println!("members in {:?}",clock.elapsed());
    let clock = Instant::now();
    let s = combined(&a,&b,op,tol).unwrap();
    println!("{op:?}: {} faces, volume {:.10} in {:?}",s.faces().len(),cad_kernel::props::volume(&s),clock.elapsed());
    println!("check at {tol:e}: {:?}",s.check(tol).err());
    let own = cad_kernel::geom::tolerance(s.size());
    println!("check at the kernel's {own:e}: {:?}",s.check(own).err());
    let area: f64 = s.faces().iter().map(|f| cad_kernel::props::area(&s,f)).sum();
    let thickness = cad_kernel::props::volume(&s)/area;
    let bar = (1e-4*s.size()).min(5e-3*thickness);
    let clock = Instant::now();
    let m = cad_kernel::mesh::mesh(&s,bar,0.1).unwrap();
    println!("mesh at {bar:e}: {} points, {} triangles, sag {:e}, turned {}, in {:?}",m.pts.len(),m.tris.len(),m.sag,m.turned,clock.elapsed());
    // (`FACE_LINE=fi,u0,v0,u1,v1`: face fi's box by its pcurves, and its surface's point and
    // S_u × S_v along the line between two places of its parameters)
    if let Ok(at) = std::env::var("FACE_LINE") {
        let v: Vec<f64> = at.split(',').map(|x| x.parse().unwrap()).collect();
        let fi = v[0] as usize;
        let f = &s.faces()[fi];
        let (mut lo,mut hi) = ([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
        for c in f.loops.iter().flatten() {
            let e = &s.edges()[c.edge.index()];
            for j in 0..=64 { let uv = c.pcurve.at(e.t[0]+(e.t[1]-e.t[0])*j as f64/64.,e,&f.surface,s.vertices());
                for k in 0..2 { lo[k] = lo[k].min(uv[k]); hi[k] = hi[k].max(uv[k]); } }
        }
        println!("face {fi} ({}): box {lo:?} {hi:?}",f.name);
        for k in 0..=32 {
            let x = k as f64/32.;
            let uv = [v[1]+(v[3]-v[1])*x,v[2]+(v[4]-v[2])*x];
            let (p,su,sv) = f.surface.d1(uv);
            let n = cad_kernel::util::space::cross(su,sv);
            println!("  {uv:?}: {p:?} normal {n:?}");
        }
    }
    let mut uses: BTreeMap<(u32,u32),Vec<usize>> = BTreeMap::new();
    for (ti,t) in m.tris.iter().enumerate() { for k in 0..3 { uses.entry((t[k],t[(k+1)%3])).or_default().push(ti); } }
    let mut bad = 0;
    for (&(p,q),ts) in &uses {
        let back = uses.get(&(q,p)).map_or(0,Vec::len);
        if ts.len() == 1 && back == 1 { continue }
        bad += 1;
        if bad > 60 { continue }
        let faces: Vec<u32> = ts.iter().map(|&t| m.of[t]).collect();
        let backs: Vec<u32> = uses.get(&(q,p)).map(|v| v.iter().map(|&t| m.of[t]).collect()).unwrap_or_default();
        println!("side {p}-{q} {:?} -> {:?}: {} way, {} back; faces {faces:?} back {backs:?}",m.pts[p as usize],m.pts[q as usize],ts.len(),back);
    }
    println!("{bad} sides not used once each way");
    // each face's triangles drawn twice or more (one corner triple, either winding)
    let mut by: BTreeMap<(u32,[u32;3]),usize> = BTreeMap::new();
    for (ti,t) in m.tris.iter().enumerate() { let mut k = *t; k.sort(); *by.entry((m.of[ti],k)).or_default() += 1; }
    let mut per: BTreeMap<u32,(usize,usize)> = BTreeMap::new();
    for ((f,_),n) in &by { let e = per.entry(*f).or_default(); e.0 += 1; if *n > 1 { e.1 += n-1 } }
    for (f,(tris,dup)) in per { if dup > 0 {
        let face = &s.faces()[f as usize];
        println!("face {f} ({}, {}): {tris} triangles, {dup} drawn again; loops {:?}",face.surface.kind(),face.name,face.loops.iter().map(Vec::len).collect::<Vec<_>>());
        for c in face.loops.iter().flatten() {
            let e = &s.edges()[c.edge.index()];
            println!("  edge {} reversed {} vertices {:?} {:?} {:?} over {:?}",c.edge,c.reversed,e.v,s.vertices()[e.v[0].index()].p,s.vertices()[e.v[1].index()].p,e.t);
        }
    } }
}
