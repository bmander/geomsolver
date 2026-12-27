// Mesh points of a built sweep against the moving torus, own motion code: no kernel.
use std::io::BufRead;
type V=[f64;3];
fn main(){
  let mut p:Vec<f64>=vec![]; let mut head=String::new(); let mut worst:std::collections::BTreeMap<usize,(f64,V,f64,V,usize,usize)>=Default::default();
  let mut f:Box<dyn Fn(V,f64)->f64>=Box::new(|_,_|0.);
  let bar:f64=std::env::args().nth(1).unwrap().parse().unwrap();
  let done=|head:&str,w:&std::collections::BTreeMap<usize,(f64,V,f64,V,usize,usize)>|{ if head.is_empty(){return}
    let lo=w.values().map(|x|x.0).fold(0.,f64::min); let hi=w.values().map(|x|x.2).fold(0.,f64::max); let n:usize=w.values().map(|x|x.4).sum();
    println!("{head} points {n} inside {lo:.2e} outside {hi:.2e}{}",if lo< -bar||hi>bar {" WRONG"} else {""});
    for (i,x) in w { if x.0< -bar||x.2>bar { println!("    face {i}: {} of {} past the bar, inside {:.2e} at {:.4?}, outside {:.2e} at {:.4?}",x.5,x.4,x.0,x.1,x.2,x.3) } } };
  for l in std::io::stdin().lock().lines(){ let l=l.unwrap(); let c=l.as_bytes()[0];
    if c==b'R'{ done(&head,&worst); worst.clear();
      p=l[2..].replace(['[',']',','],"").split_whitespace().map(|x|x.parse().unwrap()).collect(); head=format!("{} faces {}",p[0],p[13]);
      let (cx,cy,cz,hub,tube,ra,le,he,h,ob)=(p[1],p[2],p[3],p[4],p[5],p[6],p[7].to_radians(),p[8].to_radians(),p[9],p[10]);
      let ax=[he.cos(),he.sin()*le.cos(),he.sin()*le.sin()]; let o=[0.,h*le.cos(),h*le.sin()];
      f=Box::new(move |x,t|{ let v=[x[0]-o[0],x[1]-o[1],x[2]-o[2]]; let (s,c)=(ob*t).sin_cos(); let d=(1.-c)*(ax[0]*v[0]+ax[1]*v[1]+ax[2]*v[2]);
        let y=[v[0]*c+(ax[1]*v[2]-ax[2]*v[1])*s+ax[0]*d+o[0],v[1]*c+(ax[2]*v[0]-ax[0]*v[2])*s+ax[1]*d+o[1],v[2]*c+(ax[0]*v[1]-ax[1]*v[0])*s+ax[2]*d+o[2]];
        let (s,c)=(-ra*t).sin_cos(); let u=y[0]-hub; let (a,b)=(u*c-y[1]*s+hub,u*s+y[1]*c); ((a-cx).hypot(b-cy)-1.).hypot(y[2]-cz)-tube });
    } else { let q:Vec<&str>=l.split(' ').collect(); let fi:usize=q[1].parse().unwrap(); let x:V=std::array::from_fn(|k|q[2+k].parse().unwrap());
      let (a,b)=(p[11].to_radians(),p[12].to_radians());
      let n=300; let h=(b-a)/n as f64; let v:Vec<f64>=(0..=n).map(|k|f(x,a+h*k as f64)).collect(); let mut m=v.iter().cloned().fold(f64::MAX,f64::min); let m0=m;
      for k in 0..=n { if (k==0||v[k]<=v[k-1])&&(k==n||v[k]<=v[k+1])&&v[k]<m0+0.02 { // golden
        let (mut l,mut r)=((a+h*(k as f64-1.)).max(a),(a+h*(k as f64+1.)).min(b)); for _ in 0..34 { let (c,d)=(r-0.618034*(r-l),l+0.618034*(r-l)); if f(x,c)<f(x,d){r=d}else{l=c} } m=m.min(f(x,0.5*(l+r))).min(f(x,l)).min(f(x,r)); } }
      let e=worst.entry(fi).or_insert((0.,x,0.,x,0,0)); e.4+=1; if m.abs()>bar{e.5+=1} if m<e.0{e.0=m;e.1=x} if m>e.2{e.2=m;e.3=x} }
  }
  done(&head,&worst);
}
