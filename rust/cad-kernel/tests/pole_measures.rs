//! What is measured of a solid cut beside a pole of one of its faces (geomsolver #1977): a ball, a cone,
//! a turned spline and a torus whose tube reaches its axis, cut by planes that pass their poles nearer
//! and farther than the tolerance, each held to its closed form. A cut a hair beside a pole swings half
//! a turn round it in a billionth of its edge, and a face gathered along the meridians read twice its
//! area where no node fell in the swing.
use cad_kernel::affine::Affine;
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,cone,revolve,sphere,Profile,ProfileEdge};
use cad_kernel::geom::{Frame,Rigid,Surface,V};
use cad_kernel::nurbs::BSpline;
use cad_kernel::props::{area,face_moments,moments,volume};
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{cross,unit};
use std::f64::consts::{PI,TAU};

/// The half space `n · x ≥ d`, as far as a solid of `size` about the origin reaches.
fn half(n: V,d: f64,size: f64) -> Brep {
    let l = 3.*size;
    let slab = block([d,-l,-l],[2.*l,l,l]).unwrap();
    let y = unit(cross(if n[2].abs() < 0.9 { [0.,0.,1.] } else { [1.,0.,0.] },n));
    let z = cross(n,y);
    slab.moved(&Rigid {r:std::array::from_fn(|i| [n[i],y[i],z[i]]),t:[0.;3]})
}

/// Offsets from a pole either way, from well under a cut's tolerance to well over it.
fn offsets(per_decade: &[f64]) -> Vec<f64> {
    let mut out = vec![0.];
    for d in -10..=-4 { for m in per_decade { let x = m*10f64.powi(d); out.extend([x,-x]) } }
    out.extend([1e-3,-1e-3]);
    out
}

/// The area of a piece's turned faces, those of `b` on no plane.
fn round_area(b: &Brep) -> f64 { b.faces().iter().filter(|f| !matches!(f.surface,Surface::Plane(_))).map(|f| area(b,f)).sum() }

/// The ten moments of a body, or of a surface, alike all round the unit `n`: its measure `w`, its first
/// moment along `n`, and its second along it and across.
fn about(n: V,w: f64,first: f64,along: f64,across: f64) -> [f64;10] {
    let t = |i: usize,j: usize| (along-across)*n[i]*n[j]+if i == j { across } else { 0. };
    [w,first*n[0],first*n[1],first*n[2],t(0,0),t(1,1),t(2,2),t(0,1),t(0,2),t(1,2)]
}

/// The part of the ball of radius `r` about the origin where `n · x ≥ d`, over `r³` and `r²`: the moments
/// of its volume and those of its piece of the sphere.
fn cap(n: V,d: f64,r: f64) -> ([f64;10],[f64;10]) {
    let x = d/r;
    let (i0,i2,i4) = (1.-x,(1.-x.powi(3))/3.,(1.-x.powi(5))/5.);
    let s = 1.-x*x;
    (about(n,PI*(i0-i2),PI*s*s/4.,PI*(i2-i4),PI/4.*(i0-2.*i2+i4)),about(n,TAU*i0,PI*s,TAU*i2,PI*(i0-i2)))
}

/// What a sweep of cuts came to: how many pieces were measured, how many cuts were refused (which
/// measure nothing, and are no case here), and what was read wrong.
#[derive(Default)]
struct Swept { read: usize,refused: usize,wrong: Vec<String> }

impl Swept {
    fn cut(&mut self,a: &Brep,b: &Brep,op: Op) -> Option<Brep> {
        let piece = combined(a,b,op,0.).ok();
        if piece.is_some() { self.read += 1 } else { self.refused += 1 }
        piece
    }
    fn hold(&mut self,what: &dyn Fn() -> String,got: f64,want: f64,bar: f64) {
        if !((got-want).abs() <= bar) { self.wrong.push(format!("{}: {got}, not {want}",what())) }
    }
    /// Nothing read wrong, and no more than one cut in ten refused.
    fn right(self) {
        assert!(self.read > 0 && self.refused*10 <= self.read,"{} read, {} refused",self.read,self.refused);
        assert!(self.wrong.is_empty(),"{} wrong of {}, the first {}",self.wrong.len(),self.read,self.wrong[0]);
    }
}

/// Each side of `ball` cut by the plane `n · x = d` measured against the cap it is, to a millionth of the
/// ball (a cut moved by its tolerance moves one by a hundredth of that), its moments too where `whole`.
fn held(out: &mut Swept,ball: &Brep,r: f64,n: V,d: f64,whole: bool) {
    for (op,m,e) in [(Op::Common,n,d),(Op::Cut,n.map(|x| -x),-d)] {
        let Some(piece) = out.cut(ball,&half(n,d,r),op) else { continue };
        let (body,round) = cap(m,e,r);
        let mut hold = |what: &str,got: f64,want: f64| out.hold(&|| format!("r {r}, n {n:?}, {d:e}, {op:?}, {what}"),got,want,4e-6*PI);
        hold("volume",volume(&piece)/r.powi(3),body[0]);
        hold("area",round_area(&piece)/r.powi(2),round[0]);
        if !whole { continue }
        let got = moments(&piece,[0.;3],r,[true;10]);
        for k in 0..10 { hold(&format!("moment {k}"),got[k]/r.powi(3),body[k]) }
        let mut got = [0.;10];
        for f in piece.faces().iter().filter(|f| matches!(f.surface,Surface::Sphere(..))) {
            let m = face_moments(&piece,f,[0.;3],r,[true;10]);
            for k in 0..10 { got[k] += m[k] }
        }
        for k in 0..10 { hold(&format!("the sphere's moment {k}"),got[k]/r.powi(2),round[k]) }
    }
}

/// **A ball halved a hair off its axis is half a ball at every offset**, its volume and its area, either
/// side kept, square to `x` and to `y` and between, whatever its size.
#[test]
fn a_ball_halved_beside_its_poles_measures_half_a_ball() {
    let mut out = Swept::default();
    for r in [0.5,8.,500.] {
        let ball = sphere([0.;3],[0.,0.,1.],r).unwrap();
        for a in [0f64,90.,17.,201.] {
            let (s,c) = a.to_radians().sin_cos();
            let n = if a == 90. { [0.,1.,0.] } else { [c,s,0.] };
            for d in offsets(&[1.,1.7,4.]) { held(&mut out,&ball,r,n,d,false) }
        }
    }
    out.right();
}

/// **And every moment of it**, of its volume and of its sphere, where the cut passes inside the tolerance.
#[test]
fn a_ball_halved_beside_its_poles_has_its_moments() {
    let ball = sphere([0.;3],[0.,0.,1.],8.).unwrap();
    let mut out = Swept::default();
    for d in [-1e-8,4e-8,1.5e-7] { held(&mut out,&ball,8.,[1.,0.,0.],d,true) }
    out.right();
}

/// **A cut that passes one pole without the axis**, leaning across the ball or all but grazing it: among
/// them one whose pole edge ran farther along `v` than along `u`.
#[test]
fn a_cut_past_one_pole_of_a_ball_measures_its_cap() {
    let r = 8.;
    let ball = sphere([0.;3],[0.,0.,1.],r).unwrap();
    let mut out = Swept::default();
    for lean in [1.2f64,0.5,-0.8,0.1] {
        let n = unit([lean.sin()*0.8,lean.sin()*0.6,lean.cos()]);
        for d in offsets(&[1.,3.]) { held(&mut out,&ball,r,n,n[2]*r+d,false) }
    }
    let (s,c) = f64::to_radians(30.).sin_cos();
    held(&mut out,&ball,r,unit([c,0.,s]),s*r+1e-7,false);
    out.right();
}

/// **An ellipsoid so cut is its ball's piece stretched**: a surface that is an affine map's image is read
/// by its preimage's poles.
#[test]
fn an_ellipsoid_halved_beside_its_poles_measures_half_of_it() {
    let map = Affine::new([[1.5,0.,0.],[0.,1.,0.],[0.,0.,0.7]],[0.;3]).unwrap();
    let egg = sphere([0.;3],[0.,0.,1.],8.).unwrap().mapped(&map);
    let mut out = Swept::default();
    for d in offsets(&[1.,1.7,4.]) {
        let Some(piece) = out.cut(&egg,&half([1.,0.,0.],d,12.),Op::Common) else { continue };
        let x = d/12.;
        let of = PI*12.*8.*5.6;
        out.hold(&|| format!("{d:e}"),volume(&piece),of*(2./3.-x+x.powi(3)/3.),1e-6*of);
    }
    out.right();
}

/// **A spline turned about its axis and halved beside it**: no kind of surface with a pole of its own
/// name. (Cut from its far side the turned spline's common is empty at any offset, which is the cut's
/// fault and no measure's: it is not asked here.)
#[test]
fn a_turned_spline_halved_beside_its_poles_measures_its_half() {
    let side = BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],vec![[0.,0.,-8.],[6.,0.,-8.],[6.,0.,8.],[0.,0.,8.]]).unwrap();
    let loops = vec![vec![ProfileEdge::Spline(std::sync::Arc::new(side)),ProfileEdge::Line {a:[0.,0.,8.],b:[0.,0.,-8.]}]];
    let egg = revolve(&Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],loops},[0.;3],[0.,0.,1.],TAU).unwrap();
    let (v,a) = (volume(&egg),round_area(&egg));
    let mut out = Swept::default();
    for d in [3e-9,1e-8,3e-8,1e-6,3e-6,1e-5] {
        let Some(piece) = out.cut(&egg,&half([1.,0.,0.],d,8.),Op::Common) else { continue };
        out.hold(&|| format!("{d:e}, volume"),volume(&piece),v/2.,1e-5*v);
        out.hold(&|| format!("{d:e}, area"),round_area(&piece),a/2.,1e-5*a);
    }
    out.right();
}

/// **A cone cut beside its tip is its half less a slab**: the slab's volume `∫ A` of the hyperbolas'
/// segments, and its flank what its shadow on the base says.
#[test]
fn a_cone_halved_beside_its_tip_measures_its_half() {
    let mut out = Swept::default();
    for (r,h) in [(4f64,8.),(0.5,1.)] {
        let whole = cone([0.,0.,-h],[0.,0.,1.],r,0.,h).unwrap();
        let k = r/h;
        // the cone's section by the plane `t` off its axis: `∫ 2√(k²z² − t²) dz` from `t / k` to `h`
        let section = |t: f64| if t == 0. { r*r/k } else { (r*(r*r-t*t).sqrt()-t*t*(r/t).acosh())/k };
        for n in [[1.,0.,0.],[0.,1.,0.],[0.6,0.8,0.]] { for d in offsets(&[1.,1.7,4.]) {
            let Some(piece) = out.cut(&whole,&half(n,d,h),Op::Common) else { continue };
            let slab: f64 = (0..64).map(|i| section((i as f64+0.5)/64.*d.abs())*d/64.).sum();
            let (v,a) = (PI*r*r*h/6.-slab,(r*r*(d/r).acos()-d*(r*r-d*d).sqrt())*(1.+k*k).sqrt()/k);
            out.hold(&|| format!("r {r}, n {n:?}, {d:e}, volume"),volume(&piece),v,1e-6*v);
            out.hold(&|| format!("r {r}, n {n:?}, {d:e}, area"),round_area(&piece),a,1e-6*a);
        } }
    }
    out.right();
}

/// **A horn torus cut beside its middle**, where its tube reaches its axis, is its half less a slab: its
/// section through the axis is two circles, square to which its surface stands. At one offset, both
/// pieces: farther out its section is traced, and a piece takes seconds to measure.
#[test]
fn a_horn_torus_halved_beside_its_middle_measures_its_half() {
    let r: f64 = 2.;
    let tube = ProfileEdge::Arc {frame:Frame::new([r,0.,0.],[0.,-1.,0.],[1.,0.,0.]),r,span:Some([-PI,PI])};
    let whole = revolve(&Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],loops:vec![vec![tube]]},[0.;3],[0.,0.,1.],TAU).unwrap();
    let (v,a) = (2.*PI*PI*r.powi(3),4.*PI*PI*r*r);
    let mut out = Swept::default();
    for (op,way) in [(Op::Common,1.),(Op::Cut,-1.)] {
        let d = 1e-7;
        let Some(piece) = out.cut(&whole,&half([1.,0.,0.],d,2.*r),op) else { continue };
        out.hold(&|| format!("{op:?}, volume"),volume(&piece),v/2.-way*d*2.*PI*r*r,1e-9*v);
        out.hold(&|| format!("{op:?}, area"),round_area(&piece),a/2.-way*d*4.*PI*r,1e-9*a);
    }
    out.right();
}
