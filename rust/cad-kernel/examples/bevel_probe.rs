//! A probe of brep-bench's straight bevel gear cut by its pinion (#1040): `candidates DEG` reads the
//! general road's candidates over ±DEG (within the shell about O the blank lies in where
//! `SHELL_REACH` is set, as `graph::cut_from` reads them), `cut [DEG]` cuts the blank over ±DEG (60
//! by default), timed apart from its measures.
use cad_kernel::build::{kept,prism,revolve,Profile,ProfileEdge};
use cad_kernel::geom::{Rigid,V};
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Trajectory};
use cad_kernel::util::space::{add,cross,dot,scale,unit};

fn polygon(points: &[V]) -> Profile {
    let n = points.len();
    let normal = (0..n).fold([0.;3],|s,k| add(s,cross(points[k],points[(k+1)%n])));
    let edges = (0..n).map(|k| ProfileEdge::Line {a:points[k],b:points[(k+1)%n]}).collect();
    Profile {origin:points[0],normal:unit(normal),loops:vec![edges],names:Vec::new()}
}

fn frame() -> (V,V,f64) { let s5 = 5f64.sqrt(); ([2./s5,0.,1./s5],[-1./s5,0.,2./s5],15.*s5) }

fn tooth() -> Brep {
    let ((g,d,ae),y) = (frame(),[0.,1.,0.]);
    let (inner,outer) = (ae-12.,ae+2.);
    let w = |u: f64| std::f64::consts::FRAC_PI_2-u*20f64.to_radians().tan();
    let corners: Vec<V> = [(2.5,-w(2.5)),(-2.5,-w(-2.5)),(-2.5,w(-2.5)),(2.5,w(2.5))].iter()
        .map(|&(u,w)| add(add(scale(g,ae),scale(d,u)),scale(y,w))).collect();
    let wide: Vec<V> = corners.iter().map(|&c| {
        let c = scale(add(scale(g,ae),scale(add(c,scale(g,-ae)),1.2)),outer/ae);
        add(c,scale(g,inner-dot(c,g)))
    }).collect();
    let section = polygon(&wide);
    let mut tooth = if dot(section.normal,g) > 0. { prism(&section,0.,outer-inner).unwrap() } else { prism(&section,-(outer-inner),0.).unwrap() };
    for k in 0..4 {
        let n = unit(cross(corners[k],corners[(k+1)%4]));
        tooth = kept(&tooth,[0.;3],if dot(n,g) > 0. { n } else { scale(n,-1.) },0.).unwrap();
    }
    tooth
}

fn blank() -> Brep {
    let (g,d,ae) = frame();
    let ai = ae-10.;
    let at = |s: f64,u: f64| add(scale(g,s),scale(d,u));
    revolve(&polygon(&[at(ae,-2.),at(ae,6.),at(ai,6.),at(ai,-2.*ai/ae)]),[0.;3],[0.,0.,1.],std::f64::consts::TAU).unwrap()
}

fn main() {
    // (what the kernel says and where it writes, as this process's environment asks: #1082)
    let _ = cad_kernel::Context::from_vars(|k| std::env::var_os(k)).set_default();
    let args: Vec<String> = std::env::args().collect();
    let hypoid = std::env::var_os("HYPOID").is_some();
    let (tooth,pinion,ratio) = if hypoid {
        let phi = (24./(75.-5.*5f64.sqrt())).asin();
        (tooth().moved(&Rigid::turn([0.;3],[0.,0.,1.],phi)),[0.,12.,0.],-7./15.)
    } else { (tooth(),[0.;3],-0.5) };
    let path = Trajectory::Relative {source:Box::new(Trajectory::Twist(Screw {origin:pinion,axis:[1.,0.,0.],ratio:1.,advance:0.})),
        observer:Box::new(Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio,advance:0.}))};
    let blank = blank();
    let tol = cad_kernel::geom::tolerance(blank.size());
    let deg: f64 = args.get(2).and_then(|x| x.parse().ok()).unwrap_or(if hypoid { 70. } else { 60. });
    let lo: f64 = args.get(3).and_then(|x| x.parse().ok()).unwrap_or(-deg);
    let roll = [lo.to_radians(),deg.to_radians()];
    let t = std::time::Instant::now();
    match args.get(1).map(|s| s.as_str()) {
        Some("candidates") => {
            // (within the shell about O the blank lies in, `closed::shell_reach`'s, where SHELL_REACH is set)
            let around = std::env::var_os("SHELL_REACH").is_some()
                .then_some(cad_kernel::swept::general::Within::Shell {o:[0.;3],inner:23.44,r:34.2});
            let r = cad_kernel::swept::general::candidates_within(&tooth,&path,roll,tol,around);
            println!("{:?} in {:?}",r.as_ref().map(|x| (x.0.len(),x.1.len())),t.elapsed());
        }
        _ => {
            let r = cad_kernel::graph::cut_from(&blank,&tooth,&path,roll,0.01,tol);
            match r {
                Ok(b) => {
                    let built = t.elapsed();
                    let check = b.check(tol);
                    let v = cad_kernel::props::volume(&b);
                    let a: f64 = b.faces().iter().map(|f| cad_kernel::props::area(&b,f)).sum();
                    println!("built in {built:?} (measured in {:?}): check {:?}, volume {v:.12} area {a:.12} (cadrs 11803.804464511666 / 5510.103282296842: {:.3e} {:.3e})",
                        t.elapsed()-built,check.err(),v/11803.804464511666-1.,a/5510.103282296842-1.);
                }
                Err(e) => println!("refused in {:?}: {e:?}",t.elapsed()),
            }
        }
    }
}
