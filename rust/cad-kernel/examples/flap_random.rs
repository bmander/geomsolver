// THROWAWAY (#1804): random sweeps of each road, read by swept::flap (FLAP=file).
use cad_kernel::build::*;
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Piece,Pose,Screw,Trajectory};
use cad_kernel::util::space::{norm,sub};
use std::f64::consts::{FRAC_PI_2,PI,TAU};
fn unit(v: V) -> V { let l = norm(v); v.map(|x| x/l) }
fn poly(n: usize,c: V,r: f64,normal: V,mut turn: impl FnMut(usize) -> f64,h: f64) -> Brep {
    let f = Frame::about(c,normal);
    let p: Vec<V> = (0..n).map(|k| { let a = TAU*(k as f64+0.3*turn(k))/n as f64; f.at([r*a.cos(),r*a.sin(),0.]) }).collect();
    let e = (0..n).map(|k| ProfileEdge::Line {a:p[k],b:p[(k+1)%n]}).collect();
    prism(&Profile {names:vec![],origin:c,normal,loops:vec![e]},0.,h).unwrap()
}
fn mill(tip: V,ball: bool) -> Brep {
    let at = |x: f64,z: f64| [tip[0]+x,tip[1],tip[2]+z];
    let line = |a,b| ProfileEdge::Line {a,b};
    let r = if ball { 3. } else { 1. };
    let mut edges = vec![ProfileEdge::Arc {frame:Frame::new(at(3.-r,r),[0.,-1.,0.],[1.,0.,0.]),r,span:Some([-FRAC_PI_2,0.])},
        line(at(3.,r),at(3.,30.)),line(at(3.,30.),at(0.,30.)),line(at(0.,30.),at(0.,0.))];
    if !ball { edges.push(line(at(0.,0.),at(2.,0.))) }
    revolve(&Profile {origin:tip,normal:[0.,1.,0.],loops:vec![edges],names:vec![]},tip,[0.,0.,1.],TAU).unwrap()
}
fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (from,to): (u64,u64) = (a[1].parse().unwrap(),a[2].parse().unwrap());
    for seed in from..to {
        let mut s = seed.wrapping_mul(0x9E3779B97F4A7C15)^0x5EED;
        let mut u = move |lo: f64,hi: f64| { s ^= s<<13; s ^= s>>7; s ^= s<<17; lo+(hi-lo)*((s>>11) as f64/(1u64<<53) as f64) };
        for _ in 0..4 { u(0.,1.); }
        let label = format!("{} {seed}",a[0]);
        let name = label.clone();
        let kind = a[0].clone();
        let h = std::thread::Builder::new().name(name).stack_size(64<<20).spawn(move || {
            let tool = |u: &mut dyn FnMut(f64,f64) -> f64,c: V| -> Brep {
                let n = unit([u(-1.,1.),u(-1.,1.),u(0.2,1.)]);
                match u(0.,5.) as usize {
                    0 => { let (m,r,h) = (3+u(0.,4.) as usize,u(0.4,1.),u(0.4,1.5)); poly(m,c,r,n,|_| u(-1.,1.),h) }
                    1 => cone(c,n,u(0.4,0.9),u(0.1,0.4),u(0.5,1.5)).unwrap(),
                    2 => prism(&disc(c,n,u(0.3,0.8)),0.,u(0.4,1.5)).unwrap(),
                    3 => torus(c,n,u(0.7,1.),u(0.1,0.4)).unwrap(),
                    _ => poly(4,c,u(0.4,1.),n,|_| 0.,u(0.4,1.5)),
                }
            };
            let clock = std::time::Instant::now();
            let (t,path,roll,out);
            match kind.as_str() {
                "shadow" => { let c0 = [u(1.5,3.),u(-0.5,0.5),0.]; t = tool(&mut u,c0); let n = unit([u(-0.4,0.4),u(-0.4,0.4),1.]);
                    path = Trajectory::Twist(Screw {origin:[0.;3],axis:n,ratio:1.,advance:0.}); roll = [0.,TAU];
                    out = cad_kernel::swept::door::whole(&t,&path,roll,tolerance(6.)) }
                "closed" => { let c0 = [u(1.5,3.),u(-0.5,0.5),0.]; t = tool(&mut u,c0); let n = unit([u(-0.6,0.6),u(-0.6,0.6),1.]);
                    path = Trajectory::Twist(Screw {origin:[0.;3],axis:n,ratio:1.,advance:u(-4.,4.)}); roll = [0.,u(0.5,5.)];
                    out = cad_kernel::swept::door::whole(&t,&path,roll,tolerance(6.)) }
                "planar" => { let c = [u(1.,2.5),u(-0.5,0.5),0.]; let up = [0.,0.,1.];
                    t = match u(0.,3.) as usize { 0 => { let (m,r) = (3+u(0.,4.) as usize,u(0.4,1.)); poly(m,c,r,up,|_| u(-1.,1.),1.) }1 => prism(&disc(c,up,u(0.3,0.8)),0.,1.).unwrap(),_ => cone(c,up,u(0.4,0.8),u(0.1,0.4),1.).unwrap() };
                    let tw = |o: V,r: f64| Box::new(Trajectory::Twist(Screw {origin:o,axis:up,ratio:r,advance:0.}));
                    path = Trajectory::Relative {source:tw([u(0.5,2.),0.,0.],u(-3.,3.)),observer:tw([0.;3],1.)}; roll = [0.,u(0.8,4.)];
                    out = cad_kernel::swept::door::whole(&t,&path,roll,tolerance(6.)) }
                _ => { let n = 3+u(0.,4.) as usize; let tips: Vec<V> = (0..n).map(|_| [u(20.,80.),u(20.,60.),u(-12.,-2.)]).collect();
                    let flat = u(0.,1.) < 0.5; let tips: Vec<V> = tips.iter().map(|p| if flat { [p[0],p[1],-6.] } else { *p }).collect();
                    t = mill(tips[0],!flat); let blank = block([0.,0.,-20.],[100.,80.,0.]).unwrap();
                    let (mut pose,mut r,mut pieces) = (Pose {r:[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],p:[0.;3]},0.,vec![]);
                    for w in tips.windows(2) { let d = sub(w[1],w[0]); let l = norm(d);
                        let twist = Screw {origin:[0.;3],axis:d.map(|x| x/l),ratio:0.,advance:TAU};
                        pieces.push(Piece {over:[r,r+l],path:Trajectory::Placed {twist,at:pose.then(twist.pose(-r))}});
                        (r,pose) = (r+l,pose.then(twist.pose(l))); }
                    path = Trajectory::pieces(pieces,1e-9,100.).unwrap(); roll = [0.,r];
                    out = cad_kernel::sweeps::cut_from(&blank,&t,&path,roll,0.03,tolerance(blank.size()));
                    println!("{label} {n} tips flat {flat}: {} in {:.0?}",match &out { Ok(b) => format!("built {}",b.faces().len()),Err(e) => format!("refused {e:?}").chars().take(140).collect() },clock.elapsed());
                    return }
            }
            match out { Ok(b) => { println!("{label} built {} in {:.0?}",b.faces().len(),clock.elapsed()); cad_kernel::swept::flap::whole("whole",&b,&t,&path,roll,tolerance(6.)) }
                Err(e) => println!("{label} refused {} in {:.0?}",format!("{e:?}").chars().take(140).collect::<String>(),clock.elapsed()) }
        }).unwrap();
        if h.join().is_err() { println!("{} {seed} panicked",a[0]) }
    }
    let _ = PI;
}
