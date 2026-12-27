//! **Where a surface is a double cone**: a cone's apex, and a spindle torus's poles, where its
//! lemon and its outer sheet meet on the axis — the tips of a lemon, at the corners of the
//! Meissner bodies, and the cones of the normals a grown Meissner body's corners and edges sweep.
//! Each found by brep-bench's Meissner cases built at other sizes, turns and placings: the
//! lemons' tips on each other and on the planes of their wedges, the tip cones about one apex,
//! and the tip cones and the edges' wedges tangent along a generator, each refused as nearly
//! touching or untraced at one placing in six or so and built at the rest. And each read one way
//! (#1172): a march ends at a lemon's tip as at a cone's apex, and two double cones at one point are
//! apart where, and only where, the closed form lays no generator they cross along.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,cone,disc,prism,revolve,sphere};
use cad_kernel::geom::{curve_domain,Curve,Frame,Rigid,Surface,V};
use cad_kernel::props::volume;
use cad_kernel::query::{curve_surface,Meets};
use cad_kernel::ssi::{cones_apart,intersect,trace,Ssi};
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
use cad_kernel::{Profile,ProfileEdge};
use std::f64::consts::{PI,TAU};
use crate::brep::rod;
use crate::common::{cut_whole,simpson,touching,united};

/// `v` turned by `angle` about `axis`.
fn turned(v: V,axis: V,angle: f64) -> V { Rigid::turn([0.;3],axis,angle).vector(v) }

/// The `k`th of a few turns and places, a direction and the axis's partner by it.
fn placed(k: usize) -> (V,V) {
    let k = k as f64;
    (turned([0.,0.,1.],[0.3*k,1.,0.2*k-0.5],0.7*k),[0.3*k-1.,0.5,-0.2*k])
}

/// The lemon with its tips at `x` and `y`, each leaving at `beta` to the line between them: the
/// arc through both about the centre `R = h / tan β` off the line's middle on `side`'s side (`h`
/// half the tips' distance), bulging the other way, turned about the line — a spindle torus's
/// inner sheet, of `R` and `r = h / sin β`.
fn lemon(x: V,y: V,side: V,beta: f64) -> Brep {
    let along = unit(sub(y,x));
    let mid = scale(add(x,y),0.5);
    let h = 0.5*distance(x,y);
    let toward = unit(sub(side,scale(along,dot(side,along))));
    let (big,r) = (h/beta.tan(),h/beta.sin());
    let normal = unit(cross(along,toward));
    let arc = ProfileEdge::Arc {frame:Frame::new(add(mid,scale(toward,big)),normal,scale(toward,-1.)),r,span:Some([-beta,beta])};
    let section = Profile {origin:x,normal,loops:vec![vec![ProfileEdge::Line {a:x,b:y},arc]],names:Vec::new()};
    revolve(&section,x,along,TAU).unwrap()
}

/// The area of the unit sphere within `a` of one direction and within `b` of another `g` from it.
fn lens(a: f64,b: f64,g: f64) -> f64 {
    2.*PI-2.*a.cos()*((b.cos()-a.cos()*g.cos())/(a.sin()*g.sin())).acos()
        -2.*b.cos()*((a.cos()-b.cos()*g.cos())/(b.sin()*g.sin())).acos()
        -2.*((g.cos()-a.cos()*b.cos())/(a.sin()*b.sin())).acos()
}

/// **Two cones with one apex touching along a generator meet along it as well**: two of 60° about
/// axes 60° apart, the one's sheet touching the other's other sheet (the corner of a grown
/// Meissner body where three rounded edges end, its tip cones' common part), at eight turns —
/// their common part, and the ball about the apex in it, `R³/3` the lens of their caps.
#[test]
fn two_cones_at_one_apex_touching_along_a_generator() {
    let (r,h,alpha) = (1.5,3.,PI/3.);
    for k in 0..8 {
        let (a,o) = placed(k);
        let b = turned(a,cross(a,[0.3,0.5,0.8]),PI/3.);
        let solid = |axis: V| cone(o,axis,0.,h*alpha.tan(),h).unwrap();
        let both = combined(&solid(a),&solid(b),Op::Common,0.).unwrap_or_else(|m| panic!("{k}: {m}"));
        both.check(1e-8).unwrap_or_else(|m| panic!("{k}: {m}"));
        let within = combined(&both,&sphere(o,[0.,0.,1.],r).unwrap(),Op::Common,0.).unwrap_or_else(|m| panic!("{k}, ball: {m}"));
        let (v,want) = (volume(&within),r.powi(3)/3.*lens(alpha,alpha,PI/3.));
        assert!((v/want-1.).abs() <= 1e-9,"{k}: {v} against {want}");
    }
}

/// **A lemon's tip on a plane leaning off it is a point met alone**: a lemon of 30° stood on its
/// tip on a block's top, its axis leaning by 0° to 55° (35.26° is the Meissner body's, a lemon's tip
/// on the plane of its neighbour's wedge) at four bearings.
#[test]
fn a_lemons_tip_on_a_block_touches_it_there_alone() {
    let stock = block([-12.,-12.,-4.],[12.,12.,0.]).unwrap();
    for lean in [0f64,20.,35.26,55.] {
        for k in 0..4 {
            let bearing = k as f64*TAU/4.+0.3;
            let l = lean.to_radians();
            let axis = [l.sin()*bearing.cos(),l.sin()*bearing.sin(),l.cos()];
            let tip = lemon([0.;3],scale(axis,10.),[bearing.cos()+0.2,0.7,0.1],PI/6.);
            touching(&tip,&stock,&format!("lean {lean}°, bearing {bearing:.2}"));
        }
    }
}

/// Two lemons with one tip at `o`, along `a` and the direction `apart` from it, of half-angles
/// `alpha` and `beta` there.
fn tip_to_tip(k: usize,alpha: f64,beta: f64,apart: f64) -> (Brep,Brep) {
    let (a,o) = placed(k);
    let b = turned(a,cross(a,[0.3,0.5,0.8]),apart.to_radians());
    let side = cross(a,b);
    (lemon(o,add(o,scale(a,10.)),side,alpha.to_radians()),lemon(o,add(o,scale(b,8.)),scale(side,-1.),beta.to_radians()))
}

/// **Two lemons tip to tip whose tangent cones touch along a generator meet at the tip alone**: two
/// of 30° about axes 60° apart, the Meissner body's corner (their outer sheets crossing there, which
/// no face of theirs holds), every Boolean either way round, and their union at two more placings.
#[test]
fn two_lemons_tip_to_tip_at_a_meissner_corner_touch_there_alone() {
    let (one,two) = tip_to_tip(0,30.,30.,60.);
    touching(&one,&two,"placing 0");
    for k in [3,6] {
        let (one,two) = tip_to_tip(k,30.,30.,60.);
        united(&one,&two,&format!("placing {k}"));
    }
}

/// Two lemons tip to tip of other half-angles touching along a generator, and of axes farther apart
/// than their half-angles, their sheets clear but the one's lemon and the other's outer sheet,
/// which touch.
#[test]
fn two_lemons_tip_to_tip_apart_touch_there_alone() {
    for (alpha,beta,apart) in [(20.,40.,60.),(30.,30.,90.),(30.,30.,120.)] {
        for k in [1,5] {
            let (one,two) = tip_to_tip(k,alpha,beta,apart);
            united(&one,&two,&format!("{alpha}° and {beta}° tips {apart}° apart, placing {k}"));
        }
    }
}

/// A sector of the cone of 60° with apex `p` about the unit `axis`, `h` high, turned by `turn` from
/// the meridian holding the unit generator `g`.
fn sector(p: V,axis: V,g: V,h: f64,turn: f64) -> Brep {
    let (top,rim) = (add(p,scale(axis,h)),add(p,scale(g,h/dot(g,axis))));
    let edges = vec![ProfileEdge::Line {a:p,b:top},ProfileEdge::Line {a:top,b:rim},ProfileEdge::Line {a:rim,b:p}];
    let section = Profile {origin:p,normal:unit(cross(axis,g)),loops:vec![edges],names:Vec::new()};
    revolve(&section,p,axis,turn).unwrap()
}

/// **A touch on an edge two faces touch along has no branch along it**: the cones a grown Meissner
/// body's rounded edge's tip and its sharp edge's wedge sweep — of 60° about a regular
/// tetrahedron's edges from a corner `c`, the one from the corner `w` toward `c`, the other from `x`
/// away from it — tangent along the generator through `w` and `x`, each a sector from the meridian
/// holding it, so both faces' edges lie along it; each turned either way, at six placings: their
/// union the two whole, the first cut by the second the union less the second.
#[test]
fn two_cones_tangent_along_a_generator_both_faces_end_on() {
    let (s,r3) = (10.,3f64.sqrt());
    for k in 0..6 {
        let axis = [0.3*k as f64,1.,0.2*(k as f64)-0.5];
        let place = |p: V| add(turned(p,axis,0.9*k as f64),[k as f64,-1.,2.]);
        let (c,x,w) = (place([0.;3]),place([s/2.,s*r3/2.,0.]),place([s/2.,s*r3/6.,s*(2f64/3.).sqrt()]));
        let g = unit(sub(x,w));
        for (ta,tb) in [(1.,1.),(1.,-1.),(-1.,1.),(-1.,-1.)] {
            let (a,b) = (sector(w,unit(sub(c,w)),g,2.*s,2.*ta),sector(x,unit(sub(x,c)),g,s,2.*tb));
            let what = format!("placing {k}, turns {ta} and {tb}");
            united(&a,&b,&what);
            cut_whole(&a,&b,&what,1e-10);
        }
    }
}

/// The same two sectors read with no closed form for the pair (`Recognised::AlongAGenerator`
/// bypassed), by the general road every other two surfaces tangent along a line take: a touch read
/// on the line has no branch a few degrees off it (`ssi::touch`), so nothing is marched along it.
#[test]
fn two_cones_tangent_along_a_generator_by_the_general_road() {
    use cad_kernel::ssi::{bypassing,Recognised};
    bypassing(&[Recognised::AlongAGenerator],two_cones_tangent_along_a_generator_both_faces_end_on)
}

/// A whole round tangent along the line `x` in the frame `(x, h)` of the plane its axis and that
/// line lie in.
trait Along {
    /// The side of the line it is on, along `h`.
    fn side(&self) -> f64;
    /// The solid, its line through `o` along `g`, `n` the way `h` runs.
    fn solid(&self,o: V,g: V,n: V) -> Brep;
    fn whole(&self) -> f64;
    /// Its section by the plane of the axes, convex.
    fn section(&self) -> Vec<[f64;2]>;
    /// The square of its half-width at `(x, h)`, square to that plane.
    fn width2(&self,p: [f64;2]) -> f64;
    /// The volume of it standing over the polygon `poly` of that plane: twice its half-width,
    /// integrated.
    fn over(&self,poly: &[[f64;2]]) -> f64;
}

/// The integral of `f` from `a` to `b` by Gauss and Legendre.
fn gauss(a: f64,b: f64,f: impl Fn(f64) -> f64) -> f64 {
    const NODES: [(f64,f64);5] = [(0.,0.568888888888888889),(0.538469310105683091,0.478628670499366468),(-0.538469310105683091,0.478628670499366468),
        (0.906179845938663993,0.236926885056189088),(-0.906179845938663993,0.236926885056189088)];
    let panels = 64;
    let w = (b-a)/panels as f64;
    (0..panels).map(|k| NODES.iter().map(|&(z,weight)| 0.5*w*weight*f(a+w*(k as f64+0.5*(1.+z)))).sum::<f64>()).sum()
}

/// A cylinder along the line from `x = s`, `length` long, of radius `r`, on the side `side` of it.
struct Rod { s: f64,length: f64,side: f64,r: f64 }

impl Along for Rod {
    fn side(&self) -> f64 { self.side }
    fn solid(&self,o: V,g: V,n: V) -> Brep {
        prism(&disc(add(o,add(scale(g,self.s),scale(n,self.side*self.r))),g,self.r),0.,self.length).unwrap()
    }
    fn whole(&self) -> f64 { PI*self.r*self.r*self.length }
    fn section(&self) -> Vec<[f64;2]> {
        let (a,b,h) = (self.s,self.s+self.length,2.*self.r*self.side);
        vec![[a,0.],[b,0.],[b,h],[a,h]]
    }
    fn width2(&self,p: [f64;2]) -> f64 { 2.*self.r*self.side*p[1]-p[1]*p[1] }
    /// By its edges, `∮ 2 x √(r² − (h − r)²) dh`, in `ψ` where `h = r + r sin ψ`.
    fn over(&self,poly: &[[f64;2]]) -> f64 {
        let r = self.r;
        (0..poly.len()).map(|i| {
            let (a,b) = (poly[i],poly[(i+1)%poly.len()]);
            if (b[1]-a[1]).abs() <= 1e-12 { return 0. }
            let psi = |p: [f64;2]| (p[1]*self.side/r-1.).clamp(-1.,1.).asin();
            gauss(psi(a),psi(b),|t| {
                let h = self.side*(r+r*t.sin());
                2.*(a[0]+(h-a[1])*(b[0]-a[0])/(b[1]-a[1]))*(r*t.cos()).powi(2)
            })
        }).sum::<f64>().abs()
    }
}

/// A cone with its apex at `x = s`, opening the way `dir` along the line on the side `side` of it,
/// of half-angle `alpha`, `height` high.
struct Tip { s: f64,dir: f64,side: f64,alpha: f64,height: f64 }

impl Tip {
    fn axis(&self) -> [f64;2] { [self.dir*self.alpha.cos(),self.side*self.alpha.sin()] }
}

impl Along for Tip {
    fn side(&self) -> f64 { self.side }
    fn solid(&self,o: V,g: V,n: V) -> Brep {
        let [x,h] = self.axis();
        cone(add(o,scale(g,self.s)),add(scale(g,x),scale(n,h)),0.,self.height*self.alpha.tan(),self.height).unwrap()
    }
    fn whole(&self) -> f64 { PI/3.*(self.height*self.alpha.tan()).powi(2)*self.height }
    /// The apex and the rim's two points there.
    fn section(&self) -> Vec<[f64;2]> {
        let ([x,h],r) = (self.axis(),self.height*self.alpha.tan());
        let (cx,ch) = (self.s+self.height*x,self.height*h);
        vec![[self.s,0.],[cx-r*h,ch+r*x],[cx+r*h,ch-r*x]]
    }
    /// `ρ² tan²α` less the square of the way off its axis.
    fn width2(&self,p: [f64;2]) -> f64 {
        let ([x,h],q) = (self.axis(),[p[0]-self.s,p[1]]);
        ((q[0]*x+q[1]*h)*self.alpha.tan()).powi(2)-(q[1]*x-q[0]*h).powi(2)
    }
    /// From the apex, at `θ` off the axis, the half-width is `r √(cos²θ tan²α − sin²θ)`, so each edge of
    /// the polygon, `R(θ)` off the apex, takes `⅔ ∫ R³ √(cos²θ tan²α − sin²θ) dθ`, smooth in `ψ`
    /// where `tan θ = tan α sin ψ`.
    fn over(&self,poly: &[[f64;2]]) -> f64 {
        let ([x,h],t) = (self.axis(),self.alpha.tan());
        let local = |p: [f64;2]| { let q = [p[0]-self.s,p[1]]; [q[0]*x+q[1]*h,q[1]*x-q[0]*h] };
        (0..poly.len()).map(|i| {
            let (a,b) = (local(poly[i]),local(poly[(i+1)%poly.len()]));
            let turn = a[0]*b[1]-a[1]*b[0];
            // an edge along a generator, or at the apex, sweeps nothing
            if turn.abs() <= 1e-12 { return 0. }
            let psi = |p: [f64;2]| (p[1]/(p[0]*t)).clamp(-1.,1.).asin();
            gauss(psi(a),psi(b),|p| {
                let theta = (t*p.sin()).atan();
                let far = turn/((b[1]-a[1])*theta.cos()-(b[0]-a[0])*theta.sin());
                2./3.*far.powi(3)*theta.cos()*t*p.cos()*theta.cos().powi(2)*t*p.cos()
            })
        }).sum::<f64>().abs()
    }
}

/// The part of the convex `poly` where `f`, linear, is no less than nothing.
fn clipped(poly: &[[f64;2]],f: &dyn Fn([f64;2]) -> f64) -> Vec<[f64;2]> {
    let mut out = Vec::new();
    for i in 0..poly.len() {
        let (a,b) = (poly[i],poly[(i+1)%poly.len()]);
        let (fa,fb) = (f(a),f(b));
        if fa >= 0. { out.push(a) }
        if (fa < 0.) != (fb < 0.) { let t = fa/(fa-fb); out.push([a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1])]) }
    }
    out
}

/// The volume two such rounds share, by quadrature: over the part of their sections both cover, the
/// narrower of the two, which changes over across one line there (their half-widths' squares differ
/// by `h` times a linear function, the plane of the conic they cross in).
fn shared(a: &dyn Along,b: &dyn Along) -> f64 {
    let mut both = a.section();
    let other = b.section();
    let turn = |p: [f64;2],q: [f64;2],r: [f64;2]| (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0]);
    let sense = turn(other[0],other[1],other[2]).signum();
    for i in 0..other.len() { both = clipped(&both,&|p| sense*turn(other[i],other[(i+1)%other.len()],p)); }
    if both.len() < 3 { return 0. }
    // the linear function, read off its values a unit off the line
    let g = |x: f64,h: f64| (a.width2([x,h])-b.width2([x,h]))/h;
    let (at,dx,dh) = (g(0.,1.),g(1.,1.)-g(0.,1.),g(0.,2.)-g(0.,1.));
    let wider = |p: [f64;2]| (at+dx*p[0]+dh*(p[1]-1.))*a.side();
    let over = |c: &dyn Along,poly: Vec<[f64;2]>| if poly.len() < 3 { 0. } else { c.over(&poly) };
    over(b,clipped(&both,&wider))+over(a,clipped(&both,&|p| -wider(p)))
}

/// Every Boolean of the two is valid and against the quadrature (`shared`), at several placings.
fn combined_along(what: &str,a: &dyn Along,b: &dyn Along) {
    let both = shared(a,b);
    for k in 0..3 {
        let (g,o) = placed(k);
        let n = unit(cross(g,[0.3,0.5,0.8]));
        let (sa,sb) = (a.solid(o,g,n),b.solid(o,g,n));
        let (va,vb) = (a.whole(),b.whole());
        for (x,y,op,name,want) in [(&sa,&sb,Op::Common,"common",both),(&sa,&sb,Op::Union,"union",va+vb-both),
            (&sa,&sb,Op::Cut,"the first cut",va-both),(&sb,&sa,Op::Cut,"the second cut",vb-both)] {
            let made = match combined(x,y,op,0.) {
                Ok(made) => made,
                // (nothing left may be refused as nothing, never as a meeting not read)
                Err(e) if want.abs() <= 1e-9*va && !e.msg.contains("not built yet") => continue,
                Err(e) => panic!("{what}, placing {k}, {name}: {e}"),
            };
            made.check(1e-8).unwrap_or_else(|m| panic!("{what}, placing {k}, {name}: {m}"));
            let v = volume(&made);
            assert!((v-want).abs() <= 1e-9*va.max(vb),"{what}, placing {k}, {name}: {v} against {want}");
        }
    }
}

fn tip(s: f64,dir: f64,side: f64,degrees: f64,height: f64) -> Tip { Tip {s,dir,side,alpha:degrees.to_radians(),height} }

/// **Two whole cones tangent along a generator that is no edge of either** (#1170) meet in that line
/// twice over and a conic (`ssi::along_a_generator`), an ellipse, a parabola or a hyperbola as their
/// half-angles say: here either side of their shared tangent plane or one within the other, touching
/// along the line alone, the conic no part of either's boundary.
#[test]
fn two_whole_cones_tangent_along_a_generator() {
    for (what,a,b) in [
        ("either side, end to end",tip(0.,1.,1.,60.,4.),tip(10.,-1.,-1.,60.,4.)),
        ("either side, of two half-angles",tip(0.,1.,1.,30.,7.),tip(10.,-1.,-1.,45.,6.)),
        ("either side, alike",tip(0.,1.,1.,30.,8.),tip(3.,1.,-1.,40.,6.)),
        ("a Meissner body's corner",tip(0.,1.,1.,60.,10.),tip(10.,1.,-1.,60.,5.)),
        ("one within the other",tip(0.,1.,1.,35.,9.),tip(3.,1.,1.,20.,5.)),
    ] { combined_along(what,&a,&b) }
}

/// **And on one side of their shared tangent plane** they cross in the conic through the line, from
/// either end of it or alike.
#[test]
fn two_whole_cones_tangent_along_a_generator_crossing() {
    for (what,a,b) in [
        ("in an ellipse",tip(0.,1.,1.,30.,8.),tip(10.,-1.,1.,30.,8.)),
        ("in an ellipse, of two half-angles",tip(0.,1.,1.,30.,8.),tip(10.,-1.,1.,20.,8.)),
        ("in an ellipse, alike",tip(0.,1.,1.,20.,9.),tip(3.,1.,1.,35.,5.)),
        ("in a parabola",tip(0.,1.,1.,30.,7.),tip(10.,-1.,1.,60.,4.)),
        ("in a hyperbola",tip(0.,1.,1.,60.,4.),tip(10.,-1.,1.,60.,4.)),
        ("in a hyperbola, of two half-angles",tip(0.,1.,1.,50.,5.),tip(10.,-1.,1.,65.,3.5)),
    ] { combined_along(what,&a,&b) }
}

/// **A cone lying along a cylinder's side** (#1170) meets it in the line it lies along, twice over,
/// and an ellipse through it (`ssi::along_a_generator`): against its side from without, within it,
/// and crossing it, the cone past the cylinder's far side and the cylinder's ends within the cone.
#[test]
fn a_cone_lying_along_a_cylinder() {
    let rod = |s: f64,length: f64,side: f64,r: f64| Rod {s,length,side,r};
    for (what,a,b) in [
        ("against its side",tip(0.,1.,1.,30.,7.),rod(1.,9.,-1.,2.)),
        ("against its side, past the apex",tip(0.,1.,1.,55.,4.),rod(-3.,8.,-1.,1.5)),
        ("within it",tip(0.,1.,1.,20.,6.),rod(-1.,9.,1.,3.)),
        ("crossing it",tip(0.,1.,1.,30.,7.),rod(-1.,10.,1.,2.)),
        ("crossing it, its ends within the cone",tip(0.,1.,1.,30.,9.),rod(4.,3.,1.,1.5)),
        ("crossing it, turned about",tip(10.,-1.,1.,40.,6.),rod(0.,12.,1.,1.5)),
    ] { combined_along(what,&a,&b) }
}

/// **Two surfaces tangent along a line that is no edge of either, their pair read with no closed
/// form** (#1183): the line by its ridge, from one cone's tip to the other's or on to a rim, and the
/// conic marched down to where it crosses the line, where the two curve alike across it
/// (`boolean::arriving`) — each case above with `Recognised::AlongAGenerator` bypassed. A ridge
/// stepped by a cone's radius at its frame's origin, nought at the apex, ran out of steps half a unit
/// on, or stopped a step short of a tip; and the march down the conic was refused at a degree, or
/// ended 5e-5 beside the line.
#[test]
fn whole_cones_touching_along_a_generator_by_the_general_road() {
    generally(two_whole_cones_tangent_along_a_generator)
}

/// As above, the pairs crossing in the conic.
#[test]
fn whole_cones_crossing_along_a_generator_by_the_general_road() {
    generally(two_whole_cones_tangent_along_a_generator_crossing)
}

/// **Where a branch crosses a touch is sought once a point** (#948, `boolean::crossing_near`): two
/// cones of the case above, whose marches do land on that crossing, ask for it from a point one way
/// and then the other, and the second is answered by the first.
#[test]
fn a_crossing_of_a_touch_is_sought_once_a_point() {
    let counted = cad_kernel::Context::new();
    let (g,o) = placed(0);
    let n = unit(cross(g,[0.3,0.5,0.8]));
    let (one,other) = (tip(0.,1.,1.,30.,8.).solid(o,g,n),tip(10.,-1.,1.,30.,8.).solid(o,g,n));
    let bypassed = [cad_kernel::ssi::Recognised::AlongAGenerator];
    counted.run(|| cad_kernel::ssi::bypassing(&bypassed,|| combined(&one,&other,Op::Common,0.))).unwrap();
    let [asked,sought] = counted.counts().crossings();
    eprintln!("{asked} asked, {sought} sought");
    assert!(sought > 0 && sought < asked,"{asked} asked, {sought} sought");
}

/// As above, a cone and a cylinder.
#[test]
fn a_cone_lying_along_a_cylinder_by_the_general_road() { generally(a_cone_lying_along_a_cylinder) }

fn generally(of: fn()) { cad_kernel::ssi::bypassing(&[cad_kernel::ssi::Recognised::AlongAGenerator],of) }

/// **A line along a generator of a cone is read by its sheets**: along the cone's other sheet, past
/// its apex, it meets the cone nowhere (the wedge's edge a grown Meissner body's corner was cut
/// with, refused once its search had read more boxes than any may, the quadratic of both sheets
/// nought all along it) or at the apex, at an end of its stretch; along its own sheet it lies in
/// it.
#[test]
fn a_line_along_a_cones_generator_is_read_by_its_sheets() {
    let f = Frame {o:[0.015132391515856639,-0.10763366684428957,0.18068111624077932],x:[0.6452809090192676,0.46865369727171524,0.6033044509108308],
        y:[-0.6186710069851218,-0.1427149403069067,0.7725792068967502],z:[0.4481726604460418,-0.8717775850793296,0.19785122840652125]};
    let cone = Surface::Cone(f,0.,PI/3.);
    // as the grown Meissner body's corner met it
    let line = Curve::Line {p:[-2.549032173769168,-0.009304647191412288,-1.854503418204487],d:[0.7829159900108219,-0.03002278512485751,0.6214025949082619]};
    let met = curve_surface(&line,[2.9968950749414613,3.0000000000000004],&cone,1.0906830420498679e-8);
    assert!(matches!(&met,Meets::At(r) if r.is_empty()),"as found: {met:?}");
    // from the apex along a generator of the other sheet, and back along the own sheet
    let d = f.dir([(PI/3.).sin()*0.6f64.cos(),(PI/3.).sin()*0.6f64.sin(),-(PI/3.).cos()]);
    let line = Curve::Line {p:f.o,d};
    let cases: [([f64;2],&str,&dyn Fn(&Meets) -> bool);3] = [
        ([0.5,3.],"nowhere",&|m| matches!(m,Meets::At(r) if r.is_empty())),
        ([0.,3.],"at the apex",&|m| matches!(m,Meets::At(r) if r.len() == 1 && r[0].0.abs() <= 1e-9)),
        ([-3.,-0.5],"along it",&|m| matches!(m,Meets::Along)),
    ];
    for (t,want,holds) in cases {
        let met = curve_surface(&line,t,&cone,1e-9);
        assert!(holds(&met),"{t:?}: {met:?}, not {want}");
    }
}

/// **A march along a lemon ends at its tips**: the meeting of a lemon with a plane through its axis,
/// marched from a point of it a third of the way up (`trace`, past the closed form `intersect` reads
/// it by), is the meridian's arc from tip to tip, its ends the tips themselves, of tips from 10° to
/// 75° at three placings and six turns of the plane. Read without the tips, the march stepped across
/// one onto the arc on the axis's other side: it stopped 5e-7 short of a narrow tip, went round both
/// arcs as one closed curve through a wide one, and between them hooked back in a curve whose fit
/// ran as far as 1e11 off.
#[test]
fn a_march_along_a_lemon_ends_at_its_tips() {
    let h = 5.;
    for beta in [10f64,30.,35.26,60.,75.] {
        let beta = beta.to_radians();
        let (big,r) = (h/beta.tan(),h/beta.sin());
        for k in 0..3 {
            let (a,o) = placed(k);
            let f = Frame::about(o,a);
            let lemon = Surface::Torus(f,-big,r);
            for j in 0..6 {
                let what = format!("tip {:.0}°, placing {k}, turn {j}",beta.to_degrees());
                let u = j as f64*TAU/6.+0.05;
                let w = add(scale(f.x,u.cos()),scale(f.y,u.sin()));
                let normal = unit(cross(a,w));
                // the arc's centre, across the axis from it
                let centre = sub(o,scale(w,big));
                let seed = add(add(centre,scale(w,(r*r-1.5*1.5).sqrt())),scale(a,1.5));
                let met = trace(&lemon,&Surface::Plane(Frame::about(o,normal)),&[seed],sub(o,[8.;3]),add(o,[8.;3]),1e-8)
                    .unwrap_or_else(|e| panic!("{what}: {e:?}"));
                assert_eq!(met.len(),1,"{what}");
                let [t0,t1] = curve_domain(&met[0]).unwrap();
                let ends = [met[0].point(t0),met[0].point(t1)];
                for tip in [add(o,scale(a,h)),sub(o,scale(a,h))] {
                    assert!(ends.iter().any(|&e| distance(e,tip) <= 1e-12),"{what}: ends {ends:?}, not {tip:?}");
                }
                for i in 0..=500 {
                    let p = met[0].point(t0+(t1-t0)*i as f64/500.);
                    let off = (distance(p,centre)-r).abs().max(dot(sub(p,o),normal).abs()).max(-dot(sub(p,o),w));
                    assert!(off <= 1e-8,"{what}: {off:e} off the arc at {p:?}");
                }
            }
        }
    }
}

/// **A lemon along a rod's wall**: a lemon of 30° tips 10 long with its axis on the wall of a rod of
/// radius 4, so its meeting with the wall runs through both tips — both within the rod's height, and
/// the upper on the rod's top rim with the lower under its floor — at three bearings from
/// the rod's seam, as `pinch_points::a_cone_along_a_rods_wall` stands a cone. The common part is the
/// lens of the two circles at each height. Marched past a tip, five of the nine were refused ("a shell of the
/// arrangement is kept on one side of a cylinder and dropped on another").
#[test]
fn a_lemon_along_a_rods_wall() {
    let (h,wide,beta) = (5.,4.,PI/6.);
    let (big,r) = (h/beta.tan(),h/beta.sin());
    let across = |z: f64| {
        let rho = (r*r-z*z).sqrt()-big;
        if rho > 1e-9 { crate::common::lens(rho,wide,wide) } else { 0. }
    };
    for (z0,z1) in [(-8f64,8f64),(0.,5.),(-3.,5.)] {
        let rod = rod([0.;3],wide,[z0,z1]);
        let want = simpson(&across,z0.max(-h),z1.min(h),1e-11);
        for t in [0f64,0.7,3.6] {
            let foot = [wide*t.cos(),wide*t.sin(),0.];
            let lemon = lemon(add(foot,[0.,0.,-h]),add(foot,[0.,0.,h]),[1.,0.2,0.],beta);
            let (vr,vl) = (volume(&rod),volume(&lemon));
            for (op,v) in [(Op::Common,want),(Op::Cut,vr-want),(Op::Union,vr+vl-want)] {
                let what = format!("the rod from {z0} to {z1}, the lemon at {t}, {op:?}");
                let got = combined(&rod,&lemon,op,0.).unwrap_or_else(|m| panic!("{what}: {m}"));
                got.check(1e-7).unwrap_or_else(|m| panic!("{what}: {m}"));
                assert!((volume(&got)-v).abs() <= 1e-9*v,"{what}: {} against {v}",volume(&got));
            }
        }
    }
}

/// **Two double cones are apart where the closed form lays no generator they cross along, and only
/// there** (`cones_apart` against `cones_at_one_apex`, asked through `intersect`): pairs of
/// half-angles, their axes turned through `|α − β|` and `α + β`, where sheets touch, and through the
/// same angles of the one's other sheet, by nothing and by 1e-6 to 0.1 either side. Two cones cross
/// strictly between the two angles and nowhere else; a generator is one they cross along where their
/// normals part on it, and one they touch along at the angles themselves.
#[test]
fn two_cones_are_apart_where_they_cross_along_no_generator() {
    let (mut apart,mut crossing,mut touching) = (0,0,0);
    for (alpha,beta) in [(30f64,30f64),(20.,40.),(40.,20.),(35.26,60.),(50.,55.),(10.,75.)] {
        let (alpha,beta) = (alpha.to_radians(),beta.to_radians());
        let (low,high) = ((alpha-beta).abs(),alpha+beta);
        // (the lesser angle between the axes' lines, about which the other sheets are `π −` it)
        let line = |t: f64| t.min(PI-t);
        for at in [low,high,PI-low,PI-high] {
            for off in [0.,1e-6,1e-4,1e-3,0.01,0.1] {
                for theta in [at-off,at+off] {
                    // axes along one line are the meridians' reading, no lines of this one's
                    if line(theta) < 1e-9 { continue }
                    let k = (apart+crossing)%4;
                    let (a,o) = placed(k);
                    let b = turned(a,cross(a,[0.3,0.5,0.8]),theta);
                    let (f,g) = (Frame::about(o,a),Frame::about(o,b));
                    let (x,y) = (Surface::Cone(f,0.,alpha),Surface::Cone(g,0.,beta));
                    let what = format!("{:.2}° and {:.2}°, axes {theta} apart ({off:e} off {at})",alpha.to_degrees(),beta.to_degrees());
                    let Ssi::Curves(lines) = intersect(&x,&y,1e-9) else { panic!("{what}: no closed form") };
                    let crossed = lines.iter().filter(|c| {
                        let Curve::Line {p,d} = c else { panic!("{what}: {c:?}") };
                        // each cone's normal on the generator, off its axis by the generator's lean
                        let normal = |axis: V| { let d = unit(*d); unit(sub(axis,scale(d,dot(axis,d)))) };
                        assert!(distance(*p,o) <= 1e-9,"{what}: a line from {p:?}");
                        // (parallel to rounding where they touch; two cones all but one, their axes
                        // 1e-6 apart, cross at no more than that)
                        norm(cross(normal(a),normal(b))) > 1e-7
                    }).count();
                    let cross_there = [theta,PI-theta].iter().any(|&t| t > low+1e-9 && t < high-1e-9);
                    assert_eq!(crossed > 0,cross_there,"{what}: {crossed} of {} crossed",lines.len());
                    assert_eq!(cones_apart((&f,alpha),(&g,beta)),!cross_there,"{what}");
                    assert_eq!(cones_apart((&g,beta),(&f,alpha)),!cross_there,"{what}, the other way round");
                    if cross_there { crossing += 1 } else { apart += 1 }
                    touching += usize::from(lines.len() > crossed);
                }
            }
        }
    }
    assert!(apart > 50 && crossing > 50 && touching > 20,"{apart} apart, {crossing} crossing, {touching} touching");
    // about one line: one cone where the half-angles are alike, and else apart
    let (a,o) = placed(1);
    let (f,g) = (Frame::about(o,a),Frame::about(o,scale(a,-1.)));
    for other in [&f,&g] {
        assert!(!cones_apart((&f,0.5),(other,0.5)));
        assert!(cones_apart((&f,0.5),(other,0.6)));
    }
}

/// **Two lemons tip to tip whose sheets cross there meet along the crossing**: the one's tip partly in
/// the other's, about axes nearer than their half-angles' sum — by 2°, where a crossing within a
/// degree of a touch was once read as one, and by more — and at and past the least angle they cross
/// at. The common part is `∫ min(ρ₁, ρ₂)³ / 3` over the directions from the tip, `ρ = 2r sin(β − ψ)`
/// a lemon's reach at `ψ` to its axis, by quadrature to 1e-14. Read as apart, the lemons 58° apart
/// had no common part, and those 20.5° apart the whole of the second.
#[test]
fn two_lemons_tip_to_tip_crossing_have_their_common_part() {
    for (alpha,beta,apart,want) in [(30.,30.,58.,9.8733404418e-6),(20.,40.,40.,0.235077019692193),
        (20.,40.,22.,3.34321700788765),(20.,40.,20.,4.06798622734333)] {
        for k in [0,3] {
            let (one,two) = tip_to_tip(k,alpha,beta,apart);
            let what = format!("{alpha}° and {beta}° tips {apart}° apart, placing {k}");
            let both = combined(&one,&two,Op::Common,0.).unwrap_or_else(|m| panic!("{what}: {m}"));
            both.check(1e-7).unwrap_or_else(|m| panic!("{what}: {m}"));
            let v = volume(&both);
            assert!((v-want).abs() <= 1e-9*want.max(10.),"{what}: {v} against {want}");
        }
    }
}

/// A rod as `Rod`, its side an extruded spline: the circle's four rational quadratic arcs raised to
/// quartics, a surface with no closed form.
struct Extruded(Rod);

impl Along for Extruded {
    fn side(&self) -> f64 { self.0.side }
    fn solid(&self,o: V,g: V,n: V) -> Brep {
        let c = add(o,add(scale(g,self.0.s),scale(n,self.0.side*self.0.r)));
        // (its seam off the line)
        let x = unit(add(n,scale(cross(g,n),0.3)));
        let y = cross(g,x);
        let at = |a: f64,b: f64| add(c,add(scale(x,a*self.0.r),scale(y,b*self.0.r)));
        let poles = [(1.,0.),(1.,1.),(0.,1.),(-1.,1.),(-1.,0.),(-1.,-1.),(0.,-1.),(1.,-1.),(1.,0.)].map(|(a,b)| at(a,b)).to_vec();
        let w = 0.5f64.sqrt();
        let round = cad_kernel::nurbs::BSpline::rational(2,vec![0.,0.,0.,1.,1.,2.,2.,3.,3.,4.,4.,4.],poles,vec![1.,w,1.,w,1.,w,1.,w,1.]).unwrap();
        prism(&Profile {names:vec![],origin:c,normal:g,
            loops:vec![vec![ProfileEdge::Spline(std::sync::Arc::new(round.elevated(2).unwrap()))]]},0.,self.0.length).unwrap()
    }
    fn whole(&self) -> f64 { self.0.whole() }
    fn section(&self) -> Vec<[f64;2]> { self.0.section() }
    fn width2(&self,p: [f64;2]) -> f64 { self.0.width2(p) }
    fn over(&self,poly: &[[f64;2]]) -> f64 { self.0.over(poly) }
}

/// **A cone lying along a side that has no closed form with it** (#1183), within it and crossing it:
/// the two united against the quadrature, at three placings.
#[test]
fn a_cone_lying_along_an_extruded_spline() {
    for (what,a,b) in [
        ("within it",tip(0.,1.,1.,20.,6.),Extruded(Rod {s:-1.,length:9.,side:1.,r:3.})),
        ("crossing it",tip(0.,1.,1.,30.,7.),Extruded(Rod {s:-1.,length:10.,side:1.,r:2.})),
    ] {
        let want = a.whole()+b.whole()-shared(&a,&b);
        for k in 0..3 {
            let (g,o) = placed(k);
            let n = unit(cross(g,[0.3,0.5,0.8]));
            let made = combined(&a.solid(o,g,n),&b.solid(o,g,n),Op::Union,0.).unwrap_or_else(|e| panic!("{what}, placing {k}: {e}"));
            made.check(1e-8).unwrap_or_else(|m| panic!("{what}, placing {k}: {m}"));
            assert!((volume(&made)-want).abs() <= 1e-9*want,"{what}, placing {k}: {} against {want}",volume(&made));
        }
    }
}

/// A wedge of a lemon thin about its axis: a line through it crosses the torus's other sheet
/// beside the tips, and no point of that is in the wedge's face.
#[test]
fn a_point_of_a_spindle_toruss_other_sheet_is_in_no_face_of_this_one() {
    use cad_kernel::query::{Located,Place};
    let (d,r,wide) = (0.0745f64,1.9f64,0.94f64);
    let half = (d/r).acos();
    let tip = r*half.sin();
    let arc = ProfileEdge::Arc {frame:Frame::new([-d,0.,0.],[0.,-1.,0.],[1.,0.,0.]),r,span:Some([-half,half])};
    let profile = Profile {origin:[0.;3],normal:[0.,1.,0.],names:vec![],
        loops:vec![vec![arc,ProfileEdge::Line {a:[0.,0.,tip],b:[0.,0.,-tip]}]]};
    let lemon = revolve(&profile,[0.;3],[0.,0.,1.],wide).unwrap();
    let located = Located::new(&lemon,1e-7);
    let mut rng = cad_kernel::util::rng::Rng::new(47);
    let (mut inside,mut outside) = (0,0);
    for _ in 0..4000 {
        // about the tip, as wide as the lemon is there
        let z = tip-rng.uniform(-0.02,0.2);
        let (rho,angle) = (rng.uniform(0.,1.5*(tip-z).max(0.01)),rng.uniform(-PI,PI));
        let p = [rho*angle.cos(),rho*angle.sin(),z];
        let deep = (r-(rho+d).hypot(z)).min(rho*angle.sin()).min(rho*(wide-angle).sin());
        if deep.abs() < 1e-5 { continue }
        let held = deep > 0.;
        assert_eq!(located.solid_place(p),if held { Place::In } else { Place::Out },"{p:?}, {deep:e} deep");
        if held { inside += 1 } else { outside += 1 }
    }
    assert!(inside > 50 && outside > 1000,"{inside} in and {outside} out");
}

/// Two cones about parallel lines, one opening down and the other up, touch along the generator
/// their apices share: both are there between the two apices alone, wherever their frames stand.
#[test]
fn a_cone_opening_down_onto_one_opening_up_touches_it_along_a_line() {
    for k in 0..6 {
        let (axis,by) = placed(k);
        let z = unit(axis);
        let x = Frame::about(by,z).x;
        for half in [0.05f64,0.31,1.2] {
            // the one's apex, and the other's a way down the line from it
            let line = add(scale(z,-half.cos()),scale(x,half.sin()));
            let (top,low) = (by,add(by,scale(line,7.)));
            for (h,m) in [(3.,2.),(40.,0.),(9.,55.)] {
                let down = Surface::Cone(Frame::about(sub(top,scale(z,h)),z),h*half.tan(),-half);
                let up = Surface::Cone(Frame::about(add(low,scale(z,m)),z),m*half.tan(),half);
                for (a,b) in [(&down,&up),(&up,&down)] {
                    let Ssi::Curves(curves) = intersect(a,b,1e-7) else { panic!("{a:?} and {b:?}") };
                    let [Curve::Line {p,d}] = curves[..] else { panic!("{curves:?}") };
                    assert!(norm(cross(d,line)) < 1e-9 && norm(cross(sub(p,top),line)) < 1e-7,"{p:?} {d:?}");
                }
            }
        }
    }
}
