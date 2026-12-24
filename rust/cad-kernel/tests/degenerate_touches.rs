//! **A trace never runs through a touch it cannot read as one curve** (#717): the sheet
//! `z = y (q y + g(x))` over `[−1, 1]²` meets the plane `z = 0` along `y = 0` and `y = −g(x) / q`
//! (`q` nought: along `y = 0` and each `x` where `g` is nought), the two touching wherever both
//! hold. `g` is level but for a step or a dip about `x = 0`, far narrower than a march's step on
//! the sheet's own scale. Where `g` crosses nought steeply the touch is of the second order, two
//! branches crossing, a vertex of the meeting; where it only comes to nought, or crosses it level,
//! the branches are tangent to one another there, and the trace says so and refuses.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,face,sheet,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Curve,Frame,Surface,V};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::props::volume;
use cad_kernel::sew::sewn;
use cad_kernel::topo::Brep;
use cad_kernel::util::space::distance;
use std::sync::Arc;

/// `g`: `left` up to `−e`, `right` from `e` on, `middle` at nought, each step between them the
/// quintic `10 u³ − 15 u⁴ + 6 u⁵`, level to second order at both its ends.
#[derive(Clone,Copy,Debug)]
struct Step { e: f64,left: f64,middle: f64,right: f64 }

impl Step {
    fn at(&self,x: f64) -> f64 {
        let u = (x.abs()/self.e).min(1.);
        let to = if x < 0. { self.left } else { self.right };
        self.middle+(to-self.middle)*u*u*u*(10.-15.*u+6.*u*u)
    }

    /// Its knots over [−1, 1] and its poles, of degree 5.
    fn spline(&self) -> (Vec<f64>,Vec<f64>) {
        let (l,m,r) = (self.left,self.middle,self.right);
        let knots = [(-1.,6),(-self.e,5),(0.,5),(self.e,5),(1.,6)].iter().flat_map(|&(x,n)| vec![x;n]).collect();
        (knots,vec![l,l,l,l,l,l,l,l,m,m,m,m,m,r,r,r,r,r,r,r,r])
    }

    /// Where the dip crosses nought, right of the middle.
    fn root(&self) -> f64 {
        let (mut a,mut b) = (0.,self.e);
        for _ in 0..80 { let m = 0.5*(a+b); if self.at(m) < 0. { a = m } else { b = m } }
        a
    }

    /// `∫ h(g(x)) dx` over [−1, 1], for `h` smooth between `g`'s breaks and roots.
    fn integral(&self,h: &dyn Fn(f64) -> f64) -> f64 {
        let r = if self.middle < 0. { self.root() } else { 0.5*self.e };
        let breaks = [-1.,-self.e,-r,0.,r,self.e,1.];
        breaks.windows(2).map(|w| {
            let (n,d) = (400,w[1]-w[0]);
            // Simpson's rule
            (0..=n).map(|i| {
                let k = if i == 0 || i == n { 1. } else if i%2 == 1 { 4. } else { 2. };
                k*h(self.at(w[0]+d*i as f64/n as f64))
            }).sum::<f64>()*d/(3*n) as f64
        }).sum()
    }
}

/// The sheet's net.
fn net(g: Step,q: f64) -> Net {
    let (knots,poles) = g.spline();
    let rows = (0..poles.len()).map(|i| {
        let x = knots[i+1..i+6].iter().sum::<f64>()/5.;
        // `y²`'s poles 1, −1, 1 and `y`'s −1, 0, 1
        [(-1.,1.),(0.,-1.),(1.,1.)].map(|(y,yy)| [x,y,q*yy+poles[i]*y]).to_vec()
    }).collect();
    let net = Net::of(5,2,knots,vec![0.,0.,0.,1.,1.,1.],rows,None);
    net.check().unwrap();
    net
}

/// The meeting of the sheet and the plane traced from `seeds`, given either way round.
fn traced(g: Step,q: f64,seeds: &[V]) -> [Result<Vec<Curve>,cad_kernel::ssi::Shallow>;2] {
    let plane = Surface::Plane(Frame::WORLD);
    let s = Surface::BSpline(Frame::WORLD,Arc::new(net(g,q)));
    let trace = |a: &Surface,b: &Surface| cad_kernel::ssi::trace(a,b,seeds,[-1.;3],[1.;3],1e-8);
    [trace(&plane,&s),trace(&s,&plane)]
}

/// A traced curve's two ends.
fn ends(c: &Curve) -> [V;2] {
    let [t0,t1] = match c { Curve::BSpline(s) => s.domain(),Curve::Traced(t) => [0.,(t.pts.len()-1) as f64],c => panic!("a {}",c.kind()) };
    [c.point(t0),c.point(t1)]
}

/// **Two branches tangent to one another where they meet**: `g` crossing nought level (`x³`'s
/// contact), and coming to it and going back (`x²`'s, where `∇a × ∇b` comes to nothing and does not
/// turn). Refused as nearly touching, at a point beside the touch; before, the march ran through, or
/// ended at a touch read beside the true one with a stub of a branch leaving it.
#[test]
fn branches_tangent_at_a_touch_are_refused_not_run_through() {
    for (e,left) in [(0.02,-0.5),(0.01,-0.5),(0.005,-0.5),(0.02,0.5),(0.01,0.5)] {
        for refused in traced(Step {e,left,middle:0.,right:0.5},0.3,&[[-1.,0.,0.]]) {
            let Err(s) = refused else { panic!("e {e}, from {left}: {} curves",refused.unwrap().len()) };
            assert!(s.osculating && distance(s.at,[0.;3]) < e,"e {e}, from {left}: {s}");
        }
    }
}

/// **Two touches within a step**: `g` dips through nought and back within a twentieth of the sheet
/// down to a two-hundred-and-fiftieth of it, so `∇a × ∇b` turns twice in one step of the march along
/// `y = 0` or in two. Traced from where the meeting leaves the sheet, it is the seven curves the two
/// touches part it into, whichever of its marches met which.
#[test]
fn two_touches_within_a_step_part_the_meeting() {
    for (e,middle) in [(0.05,-0.1),(0.05,-0.3),(0.03,-0.1),(0.02,-0.2),(0.004,-0.5)] {
        let g = Step {e,left:0.5,middle,right:0.5};
        let x = g.root();
        let out = [[-1.,0.,0.],[1.,0.,0.],[x,1.,0.],[x,-1.,0.],[-x,1.,0.],[-x,-1.,0.]];
        for curves in traced(g,0.,&out) {
            let curves = curves.unwrap();
            let all: Vec<V> = curves.iter().flat_map(ends).collect();
            let at = |p: V| all.iter().filter(|q| distance(**q,p) <= 1e-7).count();
            assert_eq!(curves.len(),7,"e {e}, to {middle}: {all:?}");
            assert_eq!([at([x,0.,0.]),at([-x,0.,0.])],[4,4],"e {e}, to {middle}: {all:?}");
            assert!(out.iter().all(|&p| at(p) == 1),"e {e}, to {middle}: {all:?}");
        }
    }
}

/// **A march ended at a touch stays there**: from one seed, the curve along `y = 0` ends at the
/// first of two touches, not carried on to the second, within its reach and the way it was going.
#[test]
fn a_curve_ending_at_a_touch_is_not_carried_on_to_the_next() {
    for (e,middle) in [(0.05,-0.1),(0.03,-0.1)] {
        let g = Step {e,left:0.5,middle,right:0.5};
        for curves in traced(g,0.,&[[-1.,0.,0.]]) {
            let curves = curves.unwrap();
            let from = curves.iter().map(ends).find(|e| e.iter().any(|&p| distance(p,[-1.,0.,0.]) <= 1e-7)).unwrap();
            assert!(from.iter().any(|&p| distance(p,[-g.root(),0.,0.]) <= 1e-7),"{from:?}");
        }
    }
}

/// The block under the sheet down to z = −1.
fn under(g: Step,q: f64) -> Brep {
    let (knots,poles) = g.spline();
    let net = net(g,q);
    let side = |a: V,b: V,row: BSpline,normal: V| {
        let [t0,t1] = row.domain();
        let (p,q) = (row.point(t0),row.point(t1));
        face(&Profile {names:vec![],origin:a,normal,loops:vec![vec![ProfileEdge::Line {a,b},ProfileEdge::Line {a:b,b:q},
            ProfileEdge::Spline(Arc::new(row)),ProfileEdge::Line {a:p,b:a}]]}).unwrap()
    };
    let along = |j: usize| BSpline::new(5,knots.clone(),(0..poles.len()).map(|i| net.poles[i][j]).collect()).unwrap();
    let across = |i: usize| BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],net.poles[i].clone()).unwrap();
    let floor: [V;4] = [[-1.,-1.,-1.],[-1.,1.,-1.],[1.,1.,-1.],[1.,-1.,-1.]];
    let faces = [sheet(net.clone()).unwrap(),
        side(floor[0],floor[3],along(0),[0.,-1.,0.]),side(floor[1],floor[2],along(2),[0.,1.,0.]),
        side(floor[0],floor[1],across(0),[-1.,0.,0.]),side(floor[3],floor[2],across(poles.len()-1),[1.,0.,0.]),
        face(&Profile {names:vec![],origin:floor[0],normal:[0.,0.,-1.],
            loops:vec![(0..4).map(|i| ProfileEdge::Line {a:floor[i],b:floor[(i+1)%4]}).collect()]}).unwrap()];
    sewn(&faces,tolerance(2.)).unwrap()
}

/// **The Booleans over them are right, or refused for the touch**: what of the block under the
/// sheet is under z = 0 has the volume `4 + ∫∫ min(0, z)` — over crossing branches `−½ ∫ |g|`, over
/// tangent ones `−∫ |g|³ / 6 q²`. The marches past the refusal in both surfaces' parameters read
/// some of the tangent branches right; where they do not, the arrangement does not close, and the
/// refusal is the touch's, not "a bspline's pieces do not close".
#[test]
fn a_block_under_the_sheet_cut_level_is_right_or_refused_for_the_touch() {
    let base = block([-1.,-1.,-1.],[1.,1.,0.]).unwrap();
    for (g,q) in [(Step {e:0.05,left:0.5,middle:-0.1,right:0.5},0.),(Step {e:0.2,left:-0.2,middle:0.,right:0.2},0.3),
        (Step {e:0.2,left:-0.2,middle:0.,right:0.2},0.),(Step {e:0.02,left:0.2,middle:0.,right:0.2},0.3)] {
        let want = 4.-if q == 0. { 0.5*g.integral(&f64::abs) } else { g.integral(&|x| x.abs().powi(3))/(6.*q*q) };
        match combined(&under(g,q),&base,Op::Common,0.) {
            Ok(r) => {
                r.check(1e-8).unwrap();
                assert!((volume(&r)-want).abs() <= 1e-8*want,"{g:?}, q {q}: {} against {want}",volume(&r));
            }
            Err(e) => {
                assert!(g.middle == 0.,"{g:?}: two touches of the second order refused: {e}");
                assert!(e.to_string().contains("touch beside") && e.to_string().contains("higher order"),"{g:?}, q {q}: {e}");
            }
        }
    }
}
