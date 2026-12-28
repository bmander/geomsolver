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

/// **Two touches, or a tangent one, between two places the surfaces meet level at** (#717): the one
/// seed is where the curve along `y = 0` enters the sheet, and no other march meets the dip, a
/// twentieth of the sheet wide down to a five-hundredth of it, which the march's step passes whole:
/// its knots say it is there. The seven curves are traced from the one, the two touches found in
/// turn; and a dip that only comes to nought is refused as the touch of a higher order it is.
#[test]
fn a_dip_a_step_passes_over_is_seen_from_its_knots() {
    for e in [0.05,0.02,0.01,0.004] {
        for middle in [-0.1,-0.5] {
            let g = Step {e,left:0.5,middle,right:0.5};
            let x = g.root();
            for curves in traced(g,0.,&[[-1.,0.,0.]]) {
                let curves = curves.unwrap_or_else(|s| panic!("e {e}, to {middle}: {s}"));
                let all: Vec<V> = curves.iter().flat_map(ends).collect();
                let at = |p: V| all.iter().filter(|q| distance(**q,p) <= 1e-7).count();
                assert_eq!((curves.len(),at([x,0.,0.]),at([-x,0.,0.])),(7,4,4),"e {e}, to {middle}: {all:?}");
            }
        }
        for refused in traced(Step {e,left:0.5,middle:0.,right:0.5},0.3,&[[-1.,0.,0.]]) {
            let Err(s) = refused else { panic!("e {e}: {} curves",refused.unwrap().len()) };
            assert!(s.osculating && distance(s.at,[0.;3]) < e,"e {e}: {s}");
        }
    }
}

/// **A touch along a curve that a step crosses** (#717): with `q` nought and `g` only coming to nought,
/// or crossing it level, the two are tangent all along `x = 0`, square to the march along `y = 0`. The
/// step that crosses it passes the one knot there, the surfaces meeting level at both its ends, and
/// ran on as one curve from side to side. Parted at the touch, both curves and each way along them,
/// or refused beside it; from either end, or both.
#[test]
fn a_touch_along_a_curve_is_not_stepped_over() {
    for e in [0.2,0.05,0.02,0.01,0.005,0.001] { for left in [-0.5,0.2,0.5,1.] {
        for seeds in [&[[-1.,0.,0.]][..],&[[1.,0.,0.]],&[[-1.,0.,0.],[1.,0.,0.]]] {
            for (k,r) in traced(Step {e,left,middle:0.,right:0.5},0.,seeds).into_iter().enumerate() {
                let what = format!("e {e}, from {left}, seeds {seeds:?}, way {k}");
                match r {
                    Ok(curves) => {
                        let ends: Vec<_> = curves.iter().map(ends).collect();
                        assert!(ends.len() == 4 && ends.iter().all(|e| e.iter().any(|&p| distance(p,[0.;3]) <= 1e-5)),"{what}: {ends:?}");
                        for far in [[-1.,0.,0.],[1.,0.,0.],[0.,-1.,0.],[0.,1.,0.]] {
                            assert!(ends.iter().flatten().any(|&p| distance(p,far) <= 1e-6),"{what}: none to {far:?}: {ends:?}");
                        }
                    }
                    Err(s) => assert!(distance(s.at,[0.;3]) <= e,"{what}: {s}"),
                }
            }
        }
    } }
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

/// **A tangent turned about at a crease is no touch**: the roof `z = −s |x|`, creased along its ridge,
/// cut by a plane all but level is a hairpin about the ridge, its two arms all but opposite and the
/// two surfaces meeting there at `atan s` still. The march goes on past it; it was refused as nearly
/// touching, two in three of these.
#[test]
fn a_march_round_a_hairpin_on_a_crease_is_not_refused_as_a_touch() {
    for slope in [0.5f64,0.8,1.] { for n in [1usize,3] { for tilt in [0.02f64,0.05,0.2] {
        let knots = [(-1.,n+1),(0.,n),(1.,n+1)].iter().flat_map(|&(x,m)| vec![x;m]).collect();
        let rows = (0..=2*n).map(|i| { let x = i as f64/n as f64-1.; [-1.,1.].map(|y| [x,y,-slope*x.abs()]).to_vec() }).collect();
        let roof = Net::of(n,1,knots,vec![-1.,-1.,1.,1.],rows,None);
        roof.check().unwrap();
        let roof = Surface::BSpline(Frame::WORLD,Arc::new(roof));
        // the plane z = tilt y, through the ridge at the origin
        let l = 1f64.hypot(tilt);
        let level = Surface::Plane(Frame {o:[0.;3],x:[1.,0.,0.],y:[0.,1./l,tilt/l],z:[0.,-tilt/l,1./l]});
        let arm = [0.7*tilt/slope,-0.7,-0.7*tilt];
        let arms = cad_kernel::ssi::trace(&roof,&level,&[arm,[-arm[0],arm[1],arm[2]]],[-1.;3],[1.;3],1e-7)
            .unwrap_or_else(|e| panic!("slope {slope}, degree {n}, tilt {tilt}: {e}"));
        for x in [arm[0],-arm[0]] {
            let p = [x,arm[1],arm[2]];
            assert!(arms.iter().any(|c| distance(c.point(c.inverse(p)),p) <= 1e-6),"slope {slope}, degree {n}, tilt {tilt}: no arm by {p:?}");
        }
    } } }
}

/// **A trace that runs on past another's end does not lie on it** (`boolean::lies_on`), however far
/// a shallow meeting is placed across itself: beside a touch that is no bound, and the piece past the
/// end is the one that reaches the touch. The rule itself, on the crossed tori's lengths; their
/// Booleans are its slow gate (`swept_tube::the_crossed_members_combine`).
#[test]
fn a_trace_running_on_past_anothers_end_does_not_lie_on_it() {
    let line = |from: f64,to: f64,y: f64| Curve::BSpline(Arc::new(BSpline::new(1,vec![0.,0.,1.,1.],vec![[from,y,0.],[to,y,0.]]).unwrap()));
    let lies = |c: &Curve,k: &Curve,reach: f64| cad_kernel::boolean::lies_on(c,k,&|_| reach,1e-6);
    let (short,whole) = (line(0.015,1.,0.),line(0.,1.,0.));
    assert!(!lies(&whole,&short,0.35),"the trace to the touch lies on one stopped short of it");
    assert!(lies(&short,&whole,0.35) && lies(&whole,&whole,0.35));
    // across itself the reach still holds, and nothing past it
    assert!(lies(&line(0.1,0.9,1e-3),&whole,2e-3) && !lies(&line(0.1,0.9,3e-3),&whole,2e-3));
}

/// **A long trace lying on another is told so in one walk along it** (`boolean::lies_on`): two that go
/// round one circle fifty times in ten thousand places each, set out a third of a turn apart, and one
/// of them bent off the other a turn from its end. Each place's foot is sought from the last, not
/// from among every turn.
#[test]
fn a_long_trace_lying_on_another_is_told_in_one_walk() {
    let round = |from: f64,bent: f64| {
        let n = 10_000;
        let poles = (0..=n).map(|i| {
            let (s,c) = (from+0.01*std::f64::consts::PI*i as f64).sin_cos();
            [3.*c,3.*s,if i == n-200 { bent } else { 0. }]
        }).collect();
        let knots = std::iter::once(0.).chain((0..=n).map(|i| i as f64)).chain([n as f64]).collect();
        Curve::BSpline(Arc::new(BSpline::new(1,knots,poles).unwrap()))
    };
    let lies = |c: &Curve,k: &Curve| cad_kernel::boolean::lies_on(c,k,&|_| 1e-2,1e-6);
    let k = round(0.,0.);
    assert!(lies(&round(2.1,0.),&k));
    assert!(!lies(&round(2.1,0.1),&k),"a trace that leaves the other lies on it");
}
