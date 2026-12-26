//! A face family's wall over a line or a whole spline is written on its own net: the
//! edge's knots and poles along `u`, each piece's quintic in Bernstein form along `s` — exact,
//! where a net fitted across a spline rail's knots stood 3e-6 mm off a hull lofted through its
//! waterlines.
use cad_kernel::family::{Run,Sheet,Stations,NODES};
use cad_kernel::geom::{Curve,Rigid};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::step::family_net;
use cad_kernel::util::space::{distance,normalised};
use cad_kernel::SurfaceDefinition;
use std::f64::consts::TAU;
use std::sync::Arc;

/// The edge's knots: a cubic of two spans.
const UKNOTS: [f64;9] = [0.,0.,0.,0.,0.4,1.,1.,1.,1.];

/// A tensor-product net of five poles along the edge and five along `s`, a cubic each way with an
/// interior knot along `s` at 0.6: each pole of the edge runs along `s` on a rail of its own.
fn rails() -> Vec<BSpline> {
    (0..5).map(|i| {
        let x = 5.*i as f64;
        let poles = (0..5).map(|j| {
            let z = 3.*j as f64;
            [x+0.4*(i*j) as f64-z*0.2,(1.5*i as f64).sin()*2.+0.3*j as f64*(i%2) as f64,z]
        }).collect();
        BSpline::new(3,vec![0.,0.,0.,0.,0.6,1.,1.,1.,1.],poles).unwrap()
    }).collect()
}

/// The tensor product's point at `(u, s)`: the edge's cubic on the rails' points at `s`.
fn product(u: f64,s: f64,reversed: bool) -> [f64;3] {
    let poles = rails().iter().map(|r| r.point(s)).collect();
    let t = if reversed { 1.-u } else { u };
    BSpline::new(3,UKNOTS.to_vec(),poles).unwrap().point(t)
}

/// The wall over `spans`, its edge walked from its first pole to its last or the other way round:
/// its numbers at each piece's nodes are the rails' points there, then the span of the edge's
/// parameter.
fn wall(spans: &[[f64;2]],reversed: bool) -> Sheet {
    let at: Vec<[f64;6]> = spans.iter().map(|sp| NODES.map(|t| sp[0]+(sp[1]-sp[0])*(t+1.)/2.)).collect();
    let nodes = at.iter().flatten().map(|&s| {
        let mut n: Vec<f64> = rails().iter().flat_map(|r| r.point(s)).collect();
        n.extend(if reversed { [1.,0.] } else { [0.,1.] });
        n
    }).collect();
    let run = Run::Spline {degree:3,knots:UKNOTS.to_vec(),weights:None};
    Sheet::new(run,Arc::new(Stations::new(spans.to_vec(),at).unwrap()),nodes,false).unwrap()
}

/// How far the net stands from `want` on a grid of 41 × 41, and the net's size.
fn miss(net: &Net,want: &dyn Fn(f64,f64) -> [f64;3]) -> (f64,f64) {
    let size = net.poles.iter().flatten().map(|&p| distance(p,net.poles[0][0])).fold(0.,f64::max);
    let mut most = 0f64;
    for a in 0..=40 {
        for b in 0..=40 {
            let (u,s) = (a as f64/40.,b as f64/40.);
            most = most.max(distance(net.point(u,s),want(u,s)));
        }
    }
    (most,size)
}

/// Pieces that break where the rails do are the rails' own polynomials, so the net written on the
/// wall's own knots and poles is the tensor product itself: written with no fit, along `u` the
/// edge's knots, along `s` quintic pieces.
#[test]
fn a_wall_over_spline_rails_is_written_as_their_tensor_product() {
    for reversed in [false,true] {
        let w = wall(&[[0.,0.3],[0.3,0.6],[0.6,1.]],reversed);
        let (net,fit) = family_net(&w).unwrap();
        assert_eq!(fit,0.,"a spline wall's net is its own");
        assert_eq!((net.du,net.dv,net.poles.len(),net.poles[0].len()),(3,5,5,16),"the edge's five poles, three quintic pieces");
        let knots: Vec<f64> = if reversed { UKNOTS.iter().rev().map(|k| 1.-k).collect() } else { UKNOTS.to_vec() };
        assert_eq!(net.uknots,knots,"along the edge, its own knots in the way it is walked");
        let (most,size) = miss(&net,&|u,s| product(u,s,reversed));
        assert!(most <= 1e-13*size,"the net stands {most:e} off the tensor product (reversed: {reversed})");
        let (own,_) = miss(&net,&|u,s| w.d1([u,s]).0);
        assert!(own <= 1e-13*size,"the net stands {own:e} off the wall");
    }
}

/// A piece across a rail's knot is no longer the rails' polynomial, but the net is still the wall
/// the kernel reads, exactly: what is written is what was built.
#[test]
fn a_wall_is_written_as_it_is_read_wherever_its_pieces_break() {
    let w = wall(&[[0.,0.5],[0.5,1.]],false);
    let (net,fit) = family_net(&w).unwrap();
    assert_eq!(fit,0.);
    let (own,size) = miss(&net,&|u,s| w.d1([u,s]).0);
    assert!(own <= 1e-13*size,"the net stands {own:e} off the wall");
}

/// A line's wall is a net of two rows along `u`, each end's path along `s`.
#[test]
fn a_line_wall_is_written_on_its_ends() {
    let spans = [[0.,0.6],[0.6,1.]];
    let at: Vec<[f64;6]> = spans.iter().map(|sp| NODES.map(|t| sp[0]+(sp[1]-sp[0])*(t+1.)/2.)).collect();
    let r = rails();
    let nodes = at.iter().flatten().map(|&s| [r[0].point(s),r[4].point(s)].concat()).collect();
    let w = Sheet::new(Run::Line,Arc::new(Stations::new(spans.to_vec(),at).unwrap()),nodes,false).unwrap();
    let (net,fit) = family_net(&w).unwrap();
    assert_eq!((fit,net.du,net.poles.len()),(0.,1,2));
    let (most,size) = miss(&net,&|u,s| {
        let (a,b) = (r[0].point(s),r[4].point(s));
        std::array::from_fn(|k| a[k]+u*(b[k]-a[k]))
    });
    assert!(most <= 1e-13*size,"the net stands {most:e} off the ruled wall");
}

/// **Newton's method walks to the one foot of a flat wall from wherever it starts** (#1041): the
/// wall a parallelogram, its edges at 16° to each other, the nearest point of it to any point is one
/// point, on its inside, a rim or a rail, or at a corner, and no start stops short of it. Started
/// inside, a full step was held at both its bounds, and the corner it was held at was kept for the
/// foot of a point whose foot stands a tenth of the rim along from it. The foot is said here by the
/// parallelogram's own sides: its foot in the plane where that is inside, else the nearest of its
/// four edges' feet.
#[test]
fn a_flat_walls_foot_is_found_from_every_start() {
    use cad_kernel::util::space::{add,dot,scale,sub};
    let (across,along) = ([1.,0.,0.],[0.96,0.28,0.]);
    let nodes = NODES.iter().map(|t| { let a = scale(along,(t+1.)/2.); [a,add(a,across)].concat() }).collect();
    let stations = Stations::new(vec![[0.,1.]],vec![NODES.map(|t| (t+1.)/2.)]).unwrap();
    let wall = Sheet::new(Run::Line,Arc::new(stations),nodes,false).unwrap();
    let at = |[u,s]: [f64;2]| add(scale(across,u),scale(along,s));
    let on_edge = |p: [f64;3],o: [f64;3],d: [f64;3]| add(o,scale(d,(dot(sub(p,o),d)/dot(d,d)).clamp(0.,1.)));
    let mut off_a_corner = 0;
    for i in 0..=12 { for j in 0..=12 {
        let p = [-1.+4.*i as f64/12.,-0.6+1.5*j as f64/12.,0.2];
        let inside = { let s = p[1]/along[1]; let u = p[0]-s*along[0]; (0. ..=1.).contains(&u) && (0. ..=1.).contains(&s) };
        let foot = if inside { [p[0],p[1],0.] } else {
            [on_edge(p,[0.;3],across),on_edge(p,along,across),on_edge(p,[0.;3],along),on_edge(p,across,along)].into_iter()
                .min_by(|a,b| distance(*a,p).total_cmp(&distance(*b,p))).unwrap()
        };
        for a in 0..=8 { for b in 0..=8 {
            let start = [a as f64/8.,b as f64/8.];
            let found = at(wall.newton(p,start));
            // (as near as a distance's own rounding fixes a foot)
            assert!(distance(found,foot) < 1e-7,"{p:?} from {start:?}: {found:?}, its foot {foot:?}");
        } }
        off_a_corner += (!inside) as usize;
    } }
    assert!(off_a_corner > 100,"{off_a_corner}");
}

/// **Newton's method runs to the foot however near the wall's centre of curvature the point
/// stands** (#1041): a step that leaves the wall's curvature out comes nearer the foot by the
/// distance over the radius a step, so a point nineteen twentieths of the way to the axis was left
/// a twentieth of its way short after the sixty steps there were. Two quarter cylinders of radius
/// two and length three: one's arc its edge (`Run::Round`), the other's its rails, read to the
/// stations' quintic. The foot of a point within the quarter is the point of the wall at its own
/// angle.
#[test]
fn a_foot_near_the_walls_centre_of_curvature_is_reached() {
    use std::f64::consts::FRAC_PI_2;
    let (radius,length) = (2.,3.);
    let stations = |n: usize| {
        let spans: Vec<[f64;2]> = (0..n).map(|j| [j as f64/n as f64,(j+1) as f64/n as f64]).collect();
        let at = spans.iter().map(|sp| NODES.map(|t| sp[0]+(sp[1]-sp[0])*(t+1.)/2.)).collect::<Vec<[f64;6]>>();
        (Arc::new(Stations::new(spans,at.clone()).unwrap()),at)
    };
    let round = {
        let (st,at) = stations(1);
        let nodes = at.iter().flatten().map(|&s| vec![0.,0.,length*s,radius,0.,0.,0.,radius,0.,FRAC_PI_2]).collect();
        Sheet::new(Run::Round,st,nodes,false).unwrap()
    };
    let turned = {
        let (st,at) = stations(8);
        let nodes = at.iter().flatten().map(|&s| {
            let (y,x) = (s*FRAC_PI_2).sin_cos();
            vec![radius*x,radius*y,0.,radius*x,radius*y,length]
        }).collect();
        Sheet::new(Run::Line,st,nodes,false).unwrap()
    };
    let mut worst = [0f64;2];
    for part in [0.5,0.9,0.95,0.99,0.999] { for i in 1..=5 { for z in [0.6,2.1] {
        let angle = FRAC_PI_2*i as f64/6.;
        let (sn,cs) = angle.sin_cos();
        let p = [(1.-part)*radius*cs,(1.-part)*radius*sn,z];
        for a in 0..=6 { for b in 0..=6 {
            let start = [a as f64/6.,b as f64/6.];
            let [u,s] = round.newton(p,start);
            let [v,t] = turned.newton(p,start);
            // the turned wall's angle and height the other way about
            for (k,(at,h)) in [(u*FRAC_PI_2,s*length),(t*FRAC_PI_2,v*length)].into_iter().enumerate() {
                let off = ((at-angle)*radius).hypot(h-z);
                // (a distance fixes its foot to the root of its rounding, wider by the curvature's share)
                assert!(off < 1e-7/(1.-part),"wall {k}, {part} of the way in at {angle}, from {start:?}: {off:e} off its foot");
                worst[k] = worst[k].max(off);
            }
        } }
    } } }
    eprintln!("the farthest off its foot: {worst:?}");
}

/// A wall of a line or a cubic edge over three pieces, its numbers cubics of the station thrown at
/// random: twisted, and folded back near itself.
fn thrown(rng: &mut dyn FnMut() -> f64,spline: bool) -> Sheet {
    let spans = [[0.,0.3],[0.3,0.6],[0.6,1.]];
    let at: Vec<[f64;6]> = spans.iter().map(|sp| NODES.map(|t| sp[0]+(sp[1]-sp[0])*(t+1.)/2.)).collect();
    let rails: Vec<[[f64;3];4]> = (0..if spline { 5 } else { 2 }).map(|i| std::array::from_fn(|j|
        [4.*i as f64+6.*rng()-3.,3.*j as f64+8.*rng()-4.,8.*rng()-4.])).collect();
    let nodes = at.iter().flatten().map(|&s| {
        let t = 1.-s;
        let b = [t*t*t,3.*t*t*s,3.*t*s*s,s*s*s];
        let mut n: Vec<f64> = rails.iter().flat_map(|r| -> [f64;3] {
            std::array::from_fn(|k| (0..4).map(|j| b[j]*r[j][k]).sum())
        }).collect();
        if spline { n.extend([0.,1.]) }
        n
    }).collect();
    let run = if spline { Run::Spline {degree:3,knots:UKNOTS.to_vec(),weights:None} } else { Run::Line };
    Sheet::new(run,Arc::new(Stations::new(spans.to_vec(),at).unwrap()),nodes,false).unwrap()
}

/// A wall of an arc whose centre, two radius vectors and sweep are cubics of the station thrown at
/// random, `whole` a closed round's.
fn thrown_round(rng: &mut dyn FnMut() -> f64,whole: bool) -> Sheet {
    let rail = |rng: &mut dyn FnMut() -> f64,at: [f64;3],by: f64| -> [[f64;3];4] {
        std::array::from_fn(|_| std::array::from_fn(|k| at[k]+by*(2.*rng()-1.)))
    };
    let mut centre = rail(rng,[0.;3],4.);
    for (j,c) in centre.iter_mut().enumerate() { c[1] += 3.*j as f64; }
    let (r0,r9) = (rail(rng,[5.,0.,0.],3.),rail(rng,[0.,0.,5.],3.));
    let sweep: [f64;4] = std::array::from_fn(|_| if whole { TAU } else { 1.+4.5*rng() });
    over_thirds(Run::Round,whole,|s| {
        let b = cubic(s);
        let mut n: Vec<f64> = [&centre,&r0,&r9].into_iter()
            .flat_map(|r| -> [f64;3] { std::array::from_fn(|k| (0..4).map(|j| b[j]*r[j][k]).sum()) }).collect();
        n.push(if whole { TAU } else { (0..4).map(|j| b[j]*sweep[j]).sum() });
        n
    })
}

/// A wall of a cubic curve posed: turned about a leaning axis by up to a turn as its origin runs a
/// cubic thrown at random.
fn thrown_carried(rng: &mut dyn FnMut() -> f64) -> Sheet {
    let poles = (0..5).map(|i| [3.*i as f64+4.*rng(),8.*rng()-4.,8.*rng()-4.]).collect();
    let curve = Curve::BSpline(Arc::new(BSpline::of(3,UKNOTS.to_vec(),poles,None,false)));
    let way: [[f64;3];4] = std::array::from_fn(|_| std::array::from_fn(|_| 12.*rng()-6.));
    let (axis,turn) = (normalised([rng()-0.5,rng()-0.5,rng()-0.5]).unwrap(),TAU*rng());
    over_thirds(Run::Carried(curve),false,|s| {
        let b = cubic(s);
        let m = Rigid::turn([0.;3],axis,turn*s);
        let mut n: Vec<f64> = (0..3).map(|k| (0..4).map(|j| b[j]*way[j][k]).sum()).collect();
        n.extend((0..2).flat_map(|c| [m.r[0][c],m.r[1][c],m.r[2][c]]));
        n.extend([0.,1.]);
        n
    })
}

/// The cubic Bernstein polynomials at `s`.
fn cubic(s: f64) -> [f64;4] { let t = 1.-s; [t*t*t,3.*t*t*s,3.*t*s*s,s*s*s] }

/// The wall over three pieces of `[0, 1]` whose edge has the numbers `n(s)`.
fn over_thirds(run: Run,closed: bool,n: impl Fn(f64) -> Vec<f64>) -> Sheet {
    let spans = [[0.,0.3],[0.3,0.6],[0.6,1.]];
    let at: Vec<[f64;6]> = spans.iter().map(|sp| NODES.map(|t| sp[0]+(sp[1]-sp[0])*(t+1.)/2.)).collect();
    let nodes = at.iter().flatten().map(|&s| n(s)).collect();
    Sheet::new(run,Arc::new(Stations::new(spans.to_vec(),at).unwrap()),nodes,closed).unwrap()
}

/// **A wall's foot is the nearest of its feet** (#1104): of points about walls that come back near
/// themselves, asked one after another so the last foot is a start for the next, and cold, none has a
/// place of the wall nearer by a billionth of its size than the one given, by every least point of a
/// grid of 61 × 91 walked to its foot. Points stand a hundredth of the size off and, every third, a
/// quarter: a ball's radius out, and well past the walls' bends.
#[test]
fn a_walls_foot_is_the_nearest_of_its_feet() {
    let mut x = 0x9e37_79b9_7f4a_7c15u64;
    let mut rng = move || { x ^= x<<13; x ^= x>>7; x ^= x<<17; (x>>11) as f64/(1u64<<53) as f64 };
    for kind in ["line","spline","round","whole round","carried"] {
        let (mut off,mut worst,mut asked) = (Vec::new(),0f64,0);
        for k in 0..12 {
            let w = match kind {
                "line" | "spline" => thrown(&mut rng,kind == "spline"),
                "carried" => thrown_carried(&mut rng),
                _ => thrown_round(&mut rng,kind == "whole round"),
            };
            const M: usize = 60; const N: usize = 90;
            let place = |i: usize,j: usize| [i as f64/M as f64,j as f64/N as f64];
            let grid: Vec<Vec<[f64;3]>> = (0..=M).map(|i| (0..=N).map(|j| w.d1(place(i,j)).0).collect()).collect();
            let size = grid.iter().flatten().map(|&p| distance(p,grid[0][0])).fold(0.,f64::max);
            let mut uv = [rng(),rng()];
            for q in 0..150 {
                uv = uv.map(|x| (x+0.1*(rng()-0.5)).clamp(0.,1.));
                let near = w.d1(uv).0;
                let by = if q%3 == 2 { 0.5 } else { 0.02 };
                let p: [f64;3] = std::array::from_fn(|c| near[c]+by*size*(rng()-0.5));
                let far: Vec<Vec<f64>> = grid.iter().map(|r| r.iter().map(|&q| distance(p,q)).collect()).collect();
                let mut best = f64::INFINITY;
                for i in 0..=M { for j in 0..=N {
                    let beside = |a: usize| far[a][j.saturating_sub(1)..=(j+1).min(N)].iter().all(|&d| d >= far[i][j]);
                    if !(i.saturating_sub(1)..=(i+1).min(M)).all(beside) { continue }
                    best = best.min(distance(p,w.d1(w.newton(p,place(i,j))).0));
                } }
                for (how,foot) in [("after another",w.inverse(p)),("cold",SurfaceDefinition::inverse_cold(&w,p))] {
                    let d = distance(p,w.d1(foot).0);
                    asked += 1;
                    if d > best+1e-9*size {
                        worst = worst.max((d-best)/size);
                        off.push(format!("wall {k}, {how}: {p:?} at {d}, not {best}"))
                    }
                }
            }
        }
        eprintln!("{kind}: {} of {asked} feet not the nearest, by up to {worst:.1e} of the size",off.len());
        assert!(off.is_empty(),"{kind}: {:#?}",&off[..off.len().min(6)]);
    }
}

/// **Of two layers a hair apart, a point on one has its foot on it** (#1104): a wall doubled back on
/// itself, its layers from 3e-8 to 3e-6 of its size apart, each asked right after the other, so the
/// last foot found stands on the wrong one. A foot within a millionth of the size of the point is
/// no nearest by that.
#[test]
fn of_two_layers_a_hair_apart_the_points_own_is_read() {
    for gap in [3e-7,3e-6,3e-5] {
        let spans = [[0.,0.5],[0.5,1.]];
        let at: Vec<[f64;6]> = spans.iter().map(|sp| NODES.map(|t| sp[0]+(sp[1]-sp[0])*(t+1.)/2.)).collect();
        let nodes = at.iter().flatten()
            .map(|&s| vec![0.,10.*s,0.,10.,10.*s,0.,10.,10.*s,gap,0.,10.*s,gap,0.,1.]).collect();
        let run = Run::Spline {degree:3,knots:vec![0.,0.,0.,0.,1.,1.,1.,1.],weights:None};
        let w = Sheet::new(run,Arc::new(Stations::new(spans.to_vec(),at).unwrap()),nodes,false).unwrap();
        for i in 1..=8 { for j in 1..=9 { for u in [0.02*i as f64,1.-0.02*i as f64] {
            let p = w.d1([u,0.1*j as f64]).0;
            for (how,foot) in [("after another",w.inverse(p)),("cold",SurfaceDefinition::inverse_cold(&w,p))] {
                let d = distance(p,w.d1(foot).0);
                assert!(d <= 1.5e-8,"layers {gap:e} apart, {how}: {p:?} read {d:e} off, at {foot:?} for {u}");
            }
        } } }
    }
}

/// **A foot asked for from a wall's fold is walked off it** (#880): the lines tangent to a cubic, run
/// on both ways from it, fold along the cubic, where the wall's two rates are parallel. There a
/// point of either sheet beside it stands square to both, no foot but a saddle, and the walk ended
/// on it, short by the square of the way left. The walk goes on both ways: the two sheets part by the
/// cube of it, and a point of one has a foot on the other too.
#[test]
fn a_foot_beside_a_fold_is_walked_off_it() {
    // (the cubic, and its tangent)
    let c = |s: f64| [10.*s,8.*s*s,5.*s*s*s];
    let d = |s: f64| [10.,16.*s,15.*s*s];
    let w = over_thirds(Run::Line,false,|s| [-1.,1.].iter().flat_map(|&u| -> [f64;3] { std::array::from_fn(|k| c(s)[k]+u*d(s)[k]) }).collect());
    for s in [0.2,0.45,0.8] {
        for h in [-3e-3,-1e-3,-1e-4,-1e-5,-1e-6,1e-6,1e-5,1e-4,1e-3,3e-3] {
            // (a place `h` along the line of `s − h`, at the fold beside `s`'s place on it)
            let p = w.d1([0.5+h/2.,s-h]).0;
            let foot = SurfaceDefinition::newton(&w,p,[0.5,s]);
            let off = distance(w.d1(foot).0,p);
            assert!(off <= 1e-13,"s {s}, {h} along: {foot:?} stands {off} off, from {} off",distance(w.d1([0.5,s]).0,p));
        }
    }
}
