use cad_kernel::build::*;use cad_kernel::nurbs::*;use cad_kernel::props::*;use cad_kernel::sew::sewn;use std::sync::Arc;
fn main(){
 for a in std::env::args().skip(1){ if let Ok(r)=std::fs::read_to_string(&a){ if let Ok(g)=cad_kernel::step_read::read(&r){ for g in g { let b=&g.brep;
   let s=std::time::Instant::now();let v0=volume(b);let t0=s.elapsed();let s=std::time::Instant::now();let(v,o)=volume_within(b);println!("{} {} faces {v:.6e} said {:.2e} in {t0:?} then {:?} {}",a.rsplit('/').next().unwrap(),b.faces().len(),o/v,s.elapsed(),v0==v);}}}}
 if std::env::args().len()>1{return}
let p=[[5.,0.],[15.,0.],[15.,10.]];
 for w in [1.,5.,30.,100.,1e3,1e4,1e5,1e6]{ for h in [0.5,20.,300.]{
  let r=(||{
  let at=|z:f64|p.iter().map(|q|[q[0],q[1],z]).collect::<Vec<_>>();
  let net=Net::of(2,1,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.],p.iter().map(|q|vec![[q[0],q[1],0.],[q[0],q[1],h]]).collect(),Some(vec![vec![1.;2],vec![w;2],vec![1.;2]]));
  let cap=|z:f64|{let q=at(z);let c=BSpline::of(2,vec![0.,0.,0.,1.,1.,1.],q.clone(),Some(vec![1.,w,1.]),false);
    Profile{names:vec![],origin:q[0],normal:[0.,0.,1.],loops:vec![vec![ProfileEdge::Spline(Arc::new(c)),ProfileEdge::Line{a:q[2],b:q[0]}]]}};
  let (a,b)=(at(0.),at(h));let s=0.5f64.sqrt();
  let back=Profile{names:vec![],origin:a[0],normal:[s,-s,0.],loops:vec![vec![ProfileEdge::Line{a:a[0],b:a[2]},ProfileEdge::Line{a:a[2],b:b[2]},ProfileEdge::Line{a:b[2],b:b[0]},ProfileEdge::Line{a:b[0],b:a[0]}]]};
  let b=sewn(&[sheet(net)?,face(&cap(0.))?,face(&cap(h))?,face(&back)?],1e-6)?;
  let q=prism(&cap(0.),0.,h)?;
  let _ar=|b:&cad_kernel::topo::Brep|b.faces().iter().map(|f|area(b,f)).fold(0.,f64::max);
  {let(v,o)=volume_within(&b);Ok::<_,cad_kernel::KernelError>((v/volume(&q)-1.,o/v,b.check(1e-6).is_ok()))}})();
  match r{Ok(r)=>println!("{w:e} {h}: vol {:.2e} said {:.2e} check {}",r.0,r.1,r.2),Err(e)=>println!("{w:e} {h}: {e}")}
 }}}
