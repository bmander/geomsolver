//! **A probe, not a gate** (it asserts nothing): `Surface::inverse` on the lip round of the hull at
//! `well_foot` 1.3 mm and 1.3000001 mm, against a 401 by 21 grid of the sheet's own points. Each
//! `foot_query/*.net`: the degrees and counts of poles; then every number as its bits in hex, the
//! u knots, the v knots, and pole by pole (rows along u) x, y, z and the weight.
use cad_kernel::geom::{Frame,Surface};
use cad_kernel::nurbs::Net;
use std::sync::Arc;
fn load(f: &str) -> Net {
    let t = std::fs::read_to_string(f).unwrap(); let mut l = t.lines();
    let h: Vec<usize> = l.next().unwrap().split(' ').map(|x| x.parse().unwrap()).collect();
    let x: Vec<f64> = l.next().unwrap().split_whitespace().map(|x| f64::from_bits(u64::from_str_radix(x,16).unwrap())).collect();
    let (nu,nv) = (h[2]+h[0]+1,h[3]+h[1]+1);
    let q = &x[nu+nv..];
    let at = |i: usize,j: usize| &q[4*(i*h[3]+j)..];
    Net::of(h[0],h[1],x[..nu].to_vec(),x[nu..nu+nv].to_vec(),(0..h[2]).map(|i| (0..h[3]).map(|j| [at(i,j)[0],at(i,j)[1],at(i,j)[2]]).collect()).collect(),
        Some((0..h[2]).map(|i| (0..h[3]).map(|j| at(i,j)[3]).collect()).collect()))
}
fn dist(a: [f64;3],b: [f64;3]) -> f64 { (0..3).map(|k| (a[k]-b[k]).powi(2)).sum::<f64>().sqrt() }
#[test]
fn probe() {
    for f in ["1.3mm","1.3000001mm"] {
        let sf = Surface::BSpline(Frame::about([0.;3],[0.,0.,1.]),Arc::new(load(&format!("{}/tests/foot_query/{f}.net",env!("CARGO_MANIFEST_DIR")))));
        let pts: Vec<_> = (0..=400).flat_map(|i| (0..=20).map(move |j| [i as f64/400.,j as f64/20.])).map(|w| sf.point(w)).collect();
        let near = |p: [f64;3]| pts.iter().map(|&x| dist(x,p)).fold(f64::INFINITY,f64::min);
        let p = [50.68548311526185,12.780496850444072,11.183099204664956];
        let uv = sf.inverse(p);
        eprintln!("ZN {f}: the point: foot {uv:?} {:.9}, grid {:.9}",dist(sf.point(uv),p),near(p));
        let mut x = 0x2545F4914F6CDD1Du64;
        let mut r = || { x ^= x<<13; x ^= x>>7; x ^= x<<17; (x>>11) as f64/(1u64<<53) as f64 };
        for (reach,c) in [(2.,[67.5,0.,13.]),(10.,[67.5,0.,13.]),(30.,[67.5,0.,13.])] {
            let (mut wrong,mut worst) = (0,(0f64,[0.;3]));
            const N: usize = 4000;
            for _ in 0..N {
                let p = [c[0]+reach*(2.*r()-1.),c[1]+reach*(2.*r()-1.),c[2]+reach*(2.*r()-1.)];
                // cold: another sheet's foot is asked by nobody here, so the last point's is the start
                let over = dist(sf.point(sf.inverse(p)),p)-near(p);
                if over > 1e-3 { wrong += 1; if over > worst.0 { worst = (over,p) } }
            }
            eprintln!("ZN {f}: within {reach}: {wrong} of {N} farther than the grid's nearest by over 1e-3, worst {worst:?}");
        }
    }
}
