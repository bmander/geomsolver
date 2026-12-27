#[path="../tests/common/bench.rs"] #[allow(dead_code)] mod bench;
fn main() {
    let _ = cad_kernel::util::context::Context::set_default(cad_kernel::util::context::Context::from_vars(|v| std::env::var_os(v)));
    let a: Vec<u64> = std::env::args().skip(1).map(|x| x.parse().unwrap()).collect();
    for seed in a[0]..a[1] {
        let mut s = seed.wrapping_mul(0x9E3779B97F4A7C15)^0xABCDEF;
        let mut u = |lo: f64,hi: f64| { s ^= s<<13; s ^= s>>7; s ^= s<<17; lo+(hi-lo)*((s>>11) as f64/(1u64<<53) as f64) };
        let t = bench::Tumble {centre:[u(2.,4.),u(-0.5,0.5),u(1.,3.)],hub:u(1.,3.),tube:u(0.15,0.6),ratio:u(0.2,1.),lean:u(20.,70.),
            heading:u(0.,50.),height:u(0.3,1.2),observer:if u(0.,1.)<0.5 {1.} else {-1.},roll:[-90.,90.]};
        let t = if seed == 1000 { bench::Tumble {centre:[3.08,0.,2.],hub:2.08,heading:19.3,..bench::Tumble::crossed(-1.)} } else { t };
        let clock = std::time::Instant::now();
        if std::env::var_os("MESH").is_some() { match t.ring() { Err(_) => {},Ok(b) => {
            println!("R {seed} {:?} {:?} {:?} {:?} {:?} {:?} {:?} {:?} {:?} {:?}",t.centre,t.hub,t.tube,t.ratio,t.lean,t.heading,t.height,t.observer,t.roll,b.faces().len());
            for fi in 0..b.faces().len() { let m = cad_kernel::mesh::mesh_faces(&b,4e-5,0.05,&|i| i == fi).unwrap();
                let mut q: Vec<[u64;3]> = m.triangles().chunks(3).map(|c| [c[0].to_bits(),c[1].to_bits(),c[2].to_bits()]).collect(); q.sort(); q.dedup();
                for c in q { let c = c.map(f64::from_bits); println!("Q {fi} {:?} {:?} {:?}",c[0],c[1],c[2]) } }
        } } continue }
        match t.ring() { Ok(b) => { if let Some(n) = std::env::var("PTS").ok().and_then(|n| n.parse::<usize>().ok()) { points(&b,t.tube/50_000.,n) } println!("{seed} tube {:.3} built {} faces volume {:.10} check {:?} in {:.0?}",t.tube,b.faces().len(),cad_kernel::props::volume(&b),b.check(t.tube/50_000.).is_ok(),clock.elapsed()) }
            Err(e) => println!("{seed} tube {:.3} refused {} in {:.0?}",t.tube,format!("{e:?}").chars().take(230).collect::<String>(),clock.elapsed()) }
    }
}

// PTS=n: points of every face, an n by n grid over its parameters
fn points(b: &cad_kernel::Brep,tol: f64,n: usize) {
    use cad_kernel::query::{Located,Place};
    let l = Located::new(b,tol);
    if std::env::var_os("EDGES").is_some() {
        for bar in [1e-3] { match cad_kernel::mesh::mesh(b,bar,0.1) { Err(e) => println!("mesh {bar:e}: {e}"),Ok(m) => {
            let t = m.triangles();
            let v: f64 = t.chunks(9).map(|c| (c[0]*(c[4]*c[8]-c[5]*c[7])-c[1]*(c[3]*c[8]-c[5]*c[6])+c[2]*(c[3]*c[7]-c[4]*c[6]))/6.).sum();
            println!("mesh {bar:e}: {} triangles volume {v:.8}",t.len()/9); }
        } }
        println!("V {:?}",cad_kernel::props::volume(b));
        let flux = cad_kernel::props::fluxes(b);
        for fi in 0..b.faces().len() {
            let v: Vec<f64> = [4e-4,1e-4].iter().map(|&bar| { let m = cad_kernel::mesh::mesh_faces(b,bar,0.1,&|i| i == fi).unwrap(); let t = m.triangles();
                t.chunks(9).map(|c| (c[0]*(c[4]*c[8]-c[5]*c[7])-c[1]*(c[3]*c[8]-c[5]*c[6])+c[2]*(c[3]*c[7]-c[4]*c[6]))/2.).sum::<f64>() }).collect();
            let x = v[1]+(v[1]-v[0])/3.;
            println!("F {fi} {} props {:.7} mesh {:.7} {:.7} off {:+.1e}",b.faces()[fi].surface.kind(),flux[fi],v[1],x,flux[fi]-x);
        }
        if let Some(fi) = std::env::var("FACE").ok().and_then(|n| n.parse::<usize>().ok()) {
            let f = &b.faces()[fi];
            println!("L domain {:?}",cad_kernel::boolean::face_parameters(b,fi));
            if let cad_kernel::geom::Surface::BSpline(_,n) = &f.surface { println!("L knots {:?} {:?}",f.surface.breaks(0,[0.,1.]).len(),f.surface.breaks(1,[0.,1.]).len()) }
            println!("L terms {:?}",cad_kernel::props::terms(b,fi));
            for (li,l) in f.loops.iter().enumerate() { for c in l {
                let e = &b[c.edge];
                let uv: Vec<_> = (0..=8).map(|k| c.pcurve.at(e.t[0]+(e.t[1]-e.t[0])*k as f64/8.,e,&f.surface,b.vertices())).collect();
                println!("L {li} edge {} rev {} {:.7?}",c.edge.index(),c.reversed,uv);
            } }
        }
        for (i,e) in b.edges().iter().enumerate() {
            let q = |f: f64| e.point(e.t[0]+(e.t[1]-e.t[0])*f,b.vertices());
            println!("E {i} {:?} tol {:.1e} ends {:.4?} {:.4?} faces {:?}",e.v,e.tol(),q(0.),q(1.),b.uses()[i].iter().map(|u| u.face.index()).collect::<Vec<_>>());
            for k in 0..=200 { let p = q(k as f64/200.); println!("P {i} {} 0 {} {} {}",k as f64/200.,p[0],p[1],p[2]) }
        }
        return
    }
    for fi in 0..b.faces().len() {
        let [[u0,u1],[v0,v1]] = cad_kernel::boolean::face_parameters(b,fi);
        for i in 0..n { for j in 0..n {
            let (u,v) = (u0+(u1-u0)*(i as f64+0.5)/n as f64,v0+(v1-v0)*(j as f64+0.5)/n as f64);
            let p = b.faces()[fi].surface.point([u,v]);
            if l.face_place(fi,p) == Place::In { println!("P {fi} {u} {v} {} {} {}",p[0],p[1],p[2]) }
        } }
    }
}
