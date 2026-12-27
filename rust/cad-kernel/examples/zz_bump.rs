use std::f64::consts::PI;
use cad_kernel::build::*;use cad_kernel::nurbs::*;use cad_kernel::props::*;use cad_kernel::sew::sewn;
fn main(){
 for (d,i,j) in [(2usize,1usize,1usize),(3,1,2),(5,2,1),(12,1,1),(20,1,1),(20,1,10),(20,10,1),(24,3,3)] { for w in [1.,1e2,1e3,1e4,1e6,1e8]{
  let g=|k:usize|k as f64*10./d as f64;
  let kn:Vec<f64>=(0..2*d+2).map(|k|if k<=d{0.}else{1.}).collect();
  let poles:Vec<Vec<[f64;3]>>=(0..=d).map(|a|(0..=d).map(|b|[g(a),g(b),if (a,b)==(i,j){9.}else{4.}]).collect()).collect();
  let ws:Vec<Vec<f64>>=(0..=d).map(|a|(0..=d).map(|b|if (a,b)==(i,j){w}else{1.}).collect()).collect();
  let net=Net::of(d,d,kn.clone(),kn.clone(),poles,Some(ws));
  // truth: volume under the sheet, graded toward the four edges
  let n=net.clone();
  let mut at:Vec<f64>=(1..34).map(|k|0.5f64.powi(k)).collect();at.push(0.);let up:Vec<f64>=at.iter().map(|x|1.-x).collect();at.extend(up);at.sort_by(f64::total_cmp);at.dedup();
  let nodes:Vec<(f64,f64)>=at.windows(2).flat_map(|q|{let(m,h)=((q[0]+q[1])/2.,(q[1]-q[0])/2.);(0..2).flat_map(move|s|{let c=m+h*(s as f64-0.5);let r=gauss_legendre(12);r.into_iter().map(move|(x,ww)|(c+0.5*h*x,ww*0.5*h)).collect::<Vec<_>>()}).collect::<Vec<_>>()}).collect();
  let (mut v,mut ar)=(0.,0.);for &(a,wa) in &nodes{for &(b,wb) in &nodes{let(x,p,q)=n.d1(a,b);let c=[p[1]*q[2]-p[2]*q[1],p[2]*q[0]-p[0]*q[2],p[0]*q[1]-p[1]*q[0]];ar+=wa*wb*(c[0]*c[0]+c[1]*c[1]+c[2]*c[2]).sqrt();v+=wa*wb*x[2]*c[2];}}
  let quad=|p:[[f64;3];4]|{let c:Vec<_>=(0..4).map(|k|ProfileEdge::Line{a:p[k],b:p[(k+1)%4]}).collect();let e=|a:[f64;3],b:[f64;3]|[b[0]-a[0],b[1]-a[1],b[2]-a[2]];let(s,t)=(e(p[0],p[1]),e(p[1],p[2]));let m=[s[1]*t[2]-s[2]*t[1],s[2]*t[0]-s[0]*t[2],s[0]*t[1]-s[1]*t[0]];let l=(m[0]*m[0]+m[1]*m[1]+m[2]*m[2]).sqrt();Profile{names:vec![],origin:p[0],normal:m.map(|x|x/l),loops:vec![c]}};
  let c=[[0.,0.],[10.,0.],[10.,10.],[0.,10.]];let z=|k:usize,h:f64|[c[k%4][0],c[k%4][1],h];
  let r=(||{let mut f=vec![sheet(net)?,face(&quad([z(3,0.),z(2,0.),z(1,0.),z(0,0.)]))?];
   for k in 0..4{f.push(face(&quad([z(k,0.),z(k+1,0.),z(k+1,4.),z(k,4.)]))?)}
   let b=sewn(&f,1e-6)?;let(q,o)=volume_within(&b);let f=b.faces().iter().find(|f|matches!(f.surface,cad_kernel::geom::Surface::BSpline(..))).unwrap();let(a,ao)=(area(&b,f),0.);Ok::<_,cad_kernel::KernelError>((q/v-1.,o/v,a/ar-1.,ao/ar))})();
  println!("degree {d} pole {i},{j} weight {w:e}: {}",match r{Ok(r)=>format!("volume off {:.1e} said {:.1e}  area off {:.1e} said {:.1e}",r.0,r.1,r.2,r.3),Err(e)=>e.to_string()});
 }}}
pub fn gauss_legendre(n: usize) -> Vec<(f64, f64)> {
    (0..n).map(|i| {
        let mut x = (PI * (i as f64 + 0.75) / (n as f64 + 0.5)).cos();
        let mut dp = 0.0;
        for _ in 0..100 {
            let (mut p0, mut p1) = (1.0, x);
            for k in 2..=n {
                let p2 = ((2 * k - 1) as f64 * x * p1 - (k - 1) as f64 * p0) / k as f64;
                p0 = p1;
                p1 = p2;
            }
            dp = n as f64 * (x * p1 - p0) / (x * x - 1.0);
            let dx = p1 / dp;
            x -= dx;
            if dx.abs() < 1e-16 { break; }
        }
        (x, 2.0 / ((1.0 - x * x) * dp * dp))
    }).collect()
}
