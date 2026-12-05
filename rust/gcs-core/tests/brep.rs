//! The Rust B-rep kernel's primitives (docs/rust-kernel-plan.md, rung 1), held to arithmetic:
//! every prism and revolution a valid closed boundary, and its volume — read off its loops by
//! Green's theorem, nothing meshed — the closed form to rounding.
use gcs_core::brep::build::{prism,revolve,Profile,ProfileEdge};
use gcs_core::brep::geom::{Frame,Rigid,V};
use gcs_core::brep::props::volume;
use std::f64::consts::{PI,TAU};

fn line(a: V,b: V) -> ProfileEdge { ProfileEdge::Line {a,b} }
/// An arc in the plane with normal `n`, turning about it from `a0` to `a1`, angles from `x`.
fn arc(c: V,r: f64,n: V,x: V,span: Option<[f64;2]>) -> ProfileEdge {
    ProfileEdge::Arc {frame:Frame::new(c,n,x),r,span}
}
pub(crate) fn poly(pts: &[V]) -> Vec<ProfileEdge> { (0..pts.len()).map(|i| line(pts[i],pts[(i+1)%pts.len()])).collect() }

fn close(a: f64,b: f64) { assert!((a-b).abs() <= 1e-11*b.abs().max(1.),"{a} against {b} ({:e})",(a-b)/b); }

const XY: V = [0.,0.,1.];
/// The plane of x and z, seen from +y: an angle about it turns x toward −z.
const XZ: V = [0.,1.,0.];

fn scale3(a: V,s: f64) -> V { [a[0]*s,a[1]*s,a[2]*s] }

pub(crate) fn block(lo: V,hi: V) -> gcs_core::brep::topo::Brep {
    let p = Profile {names:vec![],origin:[0.,0.,0.],normal:XY,loops:vec![poly(&[[lo[0],lo[1],0.],[hi[0],lo[1],0.],[hi[0],hi[1],0.],[lo[0],hi[1],0.]])]};
    prism(&p,lo[2],hi[2]).unwrap()
}
/// An upright rod of radius `r` about `(c[0], c[1])`, over the heights `z`.
pub(crate) fn rod(c: V,r: f64,z: [f64;2]) -> gcs_core::brep::topo::Brep {
    prism(&Profile {names:vec![],origin:[0.,0.,0.],normal:XY,loops:vec![vec![arc([c[0],c[1],0.],r,XY,[1.,0.,0.],None)]]},z[0],z[1]).unwrap()
}
fn ball(c: V,r: f64) -> gcs_core::brep::topo::Brep {
    let p = Profile {names:vec![],origin:c,normal:XZ,loops:vec![vec![arc(c,r,XZ,[1.,0.,0.],Some([-PI/2.,PI/2.])),
        line([c[0],c[1],c[2]-r],[c[0],c[1],c[2]+r])]]};
    revolve(&p,c,[0.,0.,1.],TAU).unwrap()
}

#[test]
fn a_flush_boss_tangent_to_a_blocks_side_builds_as_the_block() {
    // the issue's document (#597): a screw boss in a block's corner, flush with its wall
    let e = crate::common::text::solved("\
unit mm
use std
use std.solids (union)
use std.shapes
in std.top {
  c := point hint((0, 0))
  fix((0mm, 0mm)) c
  sq := std.shapes.CenteredRectangle(c, w: 40mm, h: 40mm)
  o := point hint((-16, 0))
  c distance(-16mm, along: u) o
  c level(v) o
  rim := radius(4mm) circle(center: o)
}
box := solid(std.solids.Prism(face(sq.loop), from: 0mm, to: 10mm))
boss := solid(std.solids.Prism(face(rim), from: 0mm, to: 10mm))
part := solid(box)
boss union part
");
    let x = e.sketch.exact_solid(crate::common::ent(&e,"part").i()).unwrap_or_else(|m| panic!("`part`: {m}"));
    x.brep.check(1e-8).unwrap();
    let v = volume(&x.brep);
    assert!((v-16000.).abs() <= 1e-9*16000.,"{v}");
    gcs_core::brep::mesh::mesh(&x.brep,1e-2,0.1).unwrap();
}

/// `∫_a^b f` by Simpson's rule on `n` (even) steps.
pub(crate) fn simpson(a: f64,b: f64,n: usize,f: impl Fn(f64) -> f64) -> f64 {
    let h = (b-a)/n as f64;
    (0..=n).map(|i| f(a+h*i as f64)*if i == 0 || i == n { 1. } else if i%2 == 1 { 4. } else { 2. }).sum::<f64>()*h/3.
}

/// The volume a mesh encloses: the signed tetrahedra from the origin to each triangle.
pub(crate) fn mesh_volume(m: &gcs_core::brep::mesh::Mesh) -> f64 {
    m.tris.iter().map(|t| {
        let [a,b,c] = t.map(|i| m.pts[i as usize]);
        (a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0]))/6.
    }).sum()
}

#[test]
fn meshes_are_closed_and_within_their_sag() {
    use gcs_core::brep::boolean::{boolean,Op};
    use gcs_core::brep::mesh::mesh;
    let across = prism(&Profile {names:vec![],origin:[0.;3],normal:[1.,0.,0.],loops:vec![vec![arc([0.,2.,2.],1.,[1.,0.,0.],[0.,1.,0.],None)]]},-1.,5.).unwrap();
    let a = block([0.,0.,0.],[4.,4.,4.]);
    let solids: Vec<(&str,gcs_core::brep::topo::Brep)> = vec![
        ("block",a.clone()),
        ("plate with four holes",{
            let mut loops = vec![poly(&[[-33.,-21.,0.],[33.,-21.,0.],[33.,21.,0.],[-33.,21.,0.]])];
            for c in [[-24.,-14.],[28.,-14.],[28.,14.],[-24.,14.]] { loops.push(vec![arc([c[0],c[1],0.],3.,XY,[1.,0.,0.],None)]); }
            prism(&Profile {names:vec![],origin:[0.;3],normal:XY,loops},0.,5.).unwrap()
        }),
        ("rod",rod([0.,0.,0.],2.,[0.,3.])),
        ("ball",ball([1.,2.,3.],2.)),
        ("torus",revolve(&Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![vec![arc([3.,0.,1.],1.,XZ,[1.,0.,0.],None)]]},[0.;3],[0.,0.,1.],TAU).unwrap()),
        ("quarter ball",revolve(&Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![vec![arc([0.,0.,0.],2.,XZ,[1.,0.,0.],Some([-PI/2.,PI/2.])),
            line([0.,0.,-2.],[0.,0.,2.])]]},[0.;3],[0.,0.,1.],PI/2.).unwrap()),
        ("cone",revolve(&Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![poly(&[[0.,0.,0.],[2.,0.,0.],[0.,0.,3.]])]},[0.;3],[0.,0.,1.],TAU).unwrap()),
        ("bored block",boolean(&a,&rod([2.,2.,0.],1.,[-1.,5.]),Op::Cut,1e-9).unwrap()),
        ("cross bored",boolean(&boolean(&a,&rod([2.,2.,0.],1.5,[-1.,5.]),Op::Cut,1e-9).unwrap(),&across,Op::Cut,1e-9).unwrap()),
        ("pierced ball",boolean(&ball([0.,0.,0.],3.),&rod([1.5,0.,0.],1.,[-4.,4.]),Op::Cut,1e-9).unwrap()),
    ];
    for (what,s) in solids {
        for bar in [0.01,0.001] {
            let m = mesh(&s,bar,0.2).unwrap_or_else(|e| panic!("{what}: {e}"));
            let stl = gcs_core::mesh::stl_of(&m.triangles(),what);
            gcs_core::mesh::stl_shells(&stl).unwrap_or_else(|e| panic!("{what} at {bar}: {e}"));
            assert!(m.sag <= bar,"{what}: sags {} against {bar}",m.sag);
            assert_eq!(m.turned,0,"{what}: triangles facing against their surfaces");
            let (v,w) = (mesh_volume(&m),volume(&s));
            // a chord's sag loses at most its area times itself: well within the bar over the size
            assert!((v-w).abs() <= 4.*bar*w.abs().powf(2./3.)*6.,"{what} at {bar}: {v} against {w}");
            eprintln!("{what} at {bar}: {} triangles, sag {:.2e}, volume {v:.6} against {w:.6}",m.tris.len(),m.sag);
        }
    }
}

fn dump(b: &gcs_core::brep::topo::Brep) {
    use gcs_core::brep::topo::EdgeCurve;
    for (i,f) in b.faces().iter().enumerate() {
        eprintln!("  face {i} {} rev {}: {:?}",f.surface.kind(),f.reversed,f.loops.iter().map(|l| l.iter()
            .map(|c| format!("{}{}",if c.reversed { "-" } else { "+" },c.edge)).collect::<Vec<_>>()).collect::<Vec<_>>());
    }
    for (i,e) in b.edges().iter().enumerate() {
        let kind = match &e.curve { EdgeCurve::Curve(c) => c.kind(),_ => "pole" };
        eprintln!("  edge {i}: {kind} {:?} from {:?} to {:?}",e.t,b.vertices()[e.v[0] as usize].p,b.vertices()[e.v[1] as usize].p);
    }
}

/// A B-spline of degree three over `knots`' interior (clamped at 0 and 1) through `poles`.
fn cubic(poles: &[V],interior: &[f64]) -> std::sync::Arc<gcs_core::brep::geom::BSpline> {
    let mut knots = vec![0.;4];
    knots.extend(interior);
    knots.extend([1.;4]);
    std::sync::Arc::new(gcs_core::brep::geom::BSpline::new(3,knots,poles.to_vec()).unwrap())
}
/// `∫ f` over each knot span of `s` by ten-point Gauss–Legendre (exact on a polynomial of degree
/// nineteen or less, which every integrand here is between knots).
fn over_spans(s: &gcs_core::brep::geom::BSpline,[a,b]: [f64;2],f: impl Fn(f64) -> f64) -> f64 {
    const G: [(f64,f64);5] = [(0.1488743389816312,0.2955242247147529),(0.4333953941292472,0.2692667193099963),
        (0.6794095682990244,0.2190863625159820),(0.8650633666889845,0.1494513491505806),(0.9739065285171717,0.0666713443086881)];
    let mut cuts = vec![a];
    cuts.extend(s.breaks([a,b]));
    cuts.push(b);
    cuts.windows(2).map(|w| {
        let (m,h) = ((w[0]+w[1])/2.,(w[1]-w[0])/2.);
        G.iter().map(|&(x,wt)| wt*(f(m-h*x)+f(m+h*x))).sum::<f64>()*h
    }).sum()
}

#[test]
fn splines_swept_and_turned_are_their_closed_forms() {
    use gcs_core::brep::boolean::{boolean,Op};
    use gcs_core::brep::mesh::mesh;
    let spline = |s: &std::sync::Arc<gcs_core::brep::geom::BSpline>| ProfileEdge::Spline(s.clone());
    // a plate: a base, a spline of two spans round to the back, and the back
    let lobe = cubic(&[[10.,0.,0.],[12.,8.,0.],[9.,13.,0.],[6.,14.,0.],[0.,10.,0.]],&[0.4]);
    let plate = Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![vec![line([0.,0.,0.],[10.,0.,0.]),spline(&lobe),line([0.,10.,0.],[0.,0.,0.])]]};
    // its area by Green's theorem: the lines through the origin enclose nothing
    let area = over_spans(&lobe,[0.,1.],|t| { let (p,d,_) = lobe.d2(t); (p[0]*d[1]-p[1]*d[0])/2. });
    let b = prism(&plate,0.,3.).unwrap();
    b.check(1e-9).unwrap();
    assert_eq!(b.faces().iter().filter(|f| f.surface.kind() == "extrusion").count(),1);
    close(volume(&b),3.*area);
    // sliced level with its caps, where the plane meets the extrusion in its spline, traced
    let r = boolean(&b,&block([-5.,-5.,1.],[20.,20.,5.]),Op::Cut,1e-9).unwrap();
    if let Err(e) = r.check(1e-8) { dump(&r); panic!("{e}") }
    // (a traced edge is integrated to its central difference's ~1e-10 of its speed)
    assert!((volume(&r)-area).abs() <= 1e-8*area,"{} against {area}",volume(&r));
    // two prisms of the plate overlapping in depth share their spline side, one surface
    let (lower,upper) = (prism(&plate,0.,3.).unwrap(),prism(&plate,2.,5.).unwrap());
    for (op,want) in [(Op::Union,5.*area),(Op::Common,area),(Op::Cut,2.*area)] {
        let r = boolean(&lower,&upper,op,1e-9).unwrap_or_else(|e| panic!("{op:?}: {e}"));
        r.check(1e-8).unwrap_or_else(|e| panic!("{op:?}: {e}"));
        close(volume(&r),want);
    }
    // a rod standing on the spline edge: the disk's share of the plate, by Green's theorem round
    // the spline inside the disk and the circle's arc inside the plate
    let (c,rr) = { let p = lobe.point(0.5); ([p[0],p[1]],1.5) };
    let off = |t: f64| { let p = lobe.point(t); (p[0]-c[0]).hypot(p[1]-c[1])-rr };
    let root = |mut lo: f64,mut hi: f64| { for _ in 0..200 { let m = (lo+hi)/2.; if (off(m) < 0.) == (off(lo) < 0.) { lo = m } else { hi = m } } (lo+hi)/2. };
    let (t1,t2) = (root(0.,0.5),root(0.5,1.));
    let along = over_spans(&lobe,[t1,t2],|t| { let (p,d,_) = lobe.d2(t); (p[0]*d[1]-p[1]*d[0])/2. });
    let angle = |t: f64| { let p = lobe.point(t); (p[1]-c[1]).atan2(p[0]-c[0]) };
    // from where the spline leaves the disk round (counter-clockwise, the plate's side) to where it entered
    let (a2,mut a1) = (angle(t2),angle(t1));
    while a1 < a2 { a1 += TAU; }
    let arc = (rr*rr*(a1-a2)+rr*c[0]*(a1.sin()-a2.sin())-rr*c[1]*(a1.cos()-a2.cos()))/2.;
    let r = boolean(&b,&rod([c[0],c[1],0.],rr,[-1.,4.]),Op::Common,1e-9).unwrap();
    r.check(1e-8).unwrap();
    let want = 3.*(along+arc);
    assert!((volume(&r)-want).abs() <= 1e-8*want,"{} against {want}",volume(&r));
    // a vase: a foot, a spline wall and a rim, turned about z
    let wall = cubic(&[[12.,0.,0.],[20.,0.,12.],[2.,0.,24.],[10.,0.,36.]],&[]);
    let vase = Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![vec![line([0.,0.,0.],[12.,0.,0.]),spline(&wall),
        line([10.,0.,36.],[0.,0.,36.]),line([0.,0.,36.],[0.,0.,0.])]]};
    let v = revolve(&vase,[0.;3],[0.,0.,1.],TAU).unwrap();
    v.check(1e-9).unwrap();
    // Pappus, as π ∮ ρ² dz: only the wall climbs
    let pappus = |b: f64| PI*over_spans(&wall,[0.,b],|t| { let (p,d,_) = wall.d2(t); p[0]*p[0]*d[2] });
    close(volume(&v),pappus(1.));
    // a quarter turn is a quarter of it
    close(volume(&revolve(&vase,[0.;3],[0.,0.,1.],PI/2.).unwrap()),pappus(1.)/4.);
    // cut level at half height, where the wall's parameter is a half: a plane square to the axis
    // meets it in a circle, found where the meridian crosses the plane's level
    let r = boolean(&v,&block([-30.,-30.,18.],[30.,30.,40.]),Op::Cut,1e-9).unwrap();
    r.check(1e-8).unwrap();
    assert!(r.edges().iter().any(|e| matches!(&e.curve,gcs_core::brep::topo::EdgeCurve::Curve(c) if c.kind() == "circle")));
    close(volume(&r),pappus(0.5));
    // halved by a plane through its axis, which meets it in its own meridians
    let r = boolean(&v,&block([0.,-30.,-5.],[30.,30.,40.]),Op::Common,1e-9).unwrap();
    r.check(1e-8).unwrap();
    assert!((volume(&r)-pappus(1.)/2.).abs() <= 1e-8*pappus(1.),"{} against {}",volume(&r),pappus(1.)/2.);
    // a prism and a copy of it moved along its depth share their spline side: one surface,
    // though the copy's curve stands elsewhere
    let raised = b.moved(&Rigid {r:Rigid::identity().r,t:[0.,0.,2.]});
    let r = boolean(&b,&raised,Op::Union,1e-9).unwrap();
    r.check(1e-8).unwrap();
    close(volume(&r),5.*area);
    // a blend whose edges run opposite ways at the same pace has no u-tangent halfway along it:
    // its side there is still a number and a direction, never a panic
    let (p,q) = ([0.,0.,0.],[4.,0.,0.]);
    let flat = gcs_core::brep::geom::Blend {a:gcs_core::brep::geom::Curve::Line {p,d:[1.,0.,0.]},ta:[0.,4.],
        b:gcs_core::brep::geom::Curve::Line {p,d:[1.,0.,0.]},tb:[4.,0.],
        carry:gcs_core::brep::geom::Carry::Line {delta:[0.,0.,2.]},closed:false};
    let surface = gcs_core::brep::geom::Surface::Blend(Frame::about([0.;3],[0.,0.,1.]),std::sync::Arc::new(flat));
    for probe in [[2.,0.5,1.],[1.,0.,1.],q] {
        assert!(surface.implicit(probe).is_finite() && surface.gradient(probe).iter().all(|x| x.is_finite()));
    }
    // meshed closed, within the bar, enclosing the same volume to the bar's order
    for (what,s) in [("plate",&b),("vase",&v)] {
        let m = mesh(s,0.01,0.2).unwrap_or_else(|e| panic!("{what}: {e}"));
        assert!(m.sag <= 0.01,"{what}: sags {}",m.sag);
        assert_eq!(m.turned,0,"{what}: triangles facing against their surfaces");
        gcs_core::mesh::stl_shells(&gcs_core::mesh::stl_of(&m.triangles(),what)).unwrap_or_else(|e| panic!("{what}: {e}"));
        assert!((mesh_volume(&m)-volume(s)).abs() <= 2e-3*volume(s),"{what}: {} against {}",mesh_volume(&m),volume(s));
    }
}

/// A sector turned into its copies by identity (`brep::pattern`, phase 2): a torus and a triangle's
/// revolution (three cones) revolved through a pitch and patterned are the whole revolutions — one
/// ring a face of the sector's, each closed on a seam, the volume Pappus's, the mesh made of the
/// sector's turned closed.
#[test]
fn a_sector_patterned_is_its_whole_revolution() {
    use gcs_core::brep::pattern::pattern;
    let torus = vec![vec![arc([3.,0.,1.],1.,XZ,[1.,0.,0.],None)]];
    let triangle = poly(&[[2.,0.,0.],[4.,0.,1.],[2.5,0.,3.]]);
    let pappus = 2.75*TAU*8.5/3.;
    for (loops,whole,rings) in [(torus,TAU*PI*3.,1),(vec![triangle],pappus,3)] {
        for n in [3,6,7] {
            let sector = revolve(&Profile {names:vec![],origin:[0.;3],normal:XZ,loops:loops.clone()},[0.;3],[0.,0.,1.],TAU/n as f64).unwrap();
            let built = pattern(&sector,[0.;3],[0.,0.,1.],n,1e-9).unwrap_or_else(|e| panic!("{n} copies: {e}"));
            let b = &built.solid;
            b.check(1e-9).unwrap_or_else(|e| panic!("{n} copies: {e}"));
            assert_eq!(b.faces().len(),rings,"{n} copies: a face a ring");
            close(volume(b),whole);
            close(volume(b),n as f64*volume(&sector));
            let m = built.mesh(0.01,0.2).unwrap();
            assert!(m.sag <= 0.01 && m.turned == 0,"{n} copies: sag {} with {} turned",m.sag,m.turned);
            gcs_core::mesh::stl_shells(&gcs_core::mesh::stl_of(&m.triangles(),"ring")).unwrap_or_else(|e| panic!("{n} copies: {e}"));
        }
    }
}

/// The standard biquadratic NURBS sphere of radius 5 about the origin, a 9 × 5 rational net closed
/// round onto two poles, cut by `build::grid_sheet` two round and two up.
pub(crate) fn nurbs_ball() -> gcs_core::brep::topo::Brep {
    use gcs_core::brep::nurbs::Net;
    let (r,h) = (5.,std::f64::consts::FRAC_1_SQRT_2);
    let circle = [[1.,0.],[1.,1.],[0.,1.],[-1.,1.],[-1.,0.],[-1.,-1.],[0.,-1.],[1.,-1.],[1.,0.]];
    let circle_w = [1.,h,1.,h,1.,h,1.,h,1.];
    let meridian = [[0.,-r],[r,-r],[r,0.],[r,r],[0.,r]];
    let meridian_w = [1.,h,1.,h,1.];
    let net = Net {du:2,dv:2,uknots:vec![0.,0.,0.,0.25,0.25,0.5,0.5,0.75,0.75,1.,1.,1.],vknots:vec![0.,0.,0.,0.5,0.5,1.,1.,1.],
        poles:circle.iter().map(|c| meridian.iter().map(|m| [m[0]*c[0],m[0]*c[1],m[1]]).collect()).collect(),
        weights:Some(circle_w.iter().map(|wi| meridian_w.iter().map(|wj| wi*wj).collect()).collect())};
    gcs_core::brep::build::grid_sheet(&net,&[0.,0.5,1.],&[0.,0.5,1.],&["east".into(),"west".into()],[true,false]).unwrap()
}

/// The volume a ball about `c` of radius `r` shares with the torus about z of radii `big`, `tube`:
/// over the ball's disk seen from above, the overlap of the two vertical chords.
fn ball_in_torus(c: V,r: f64,big: f64,tube: f64) -> f64 {
    simpson(0.,1.,800,|s: f64| simpson(0.,TAU,800,|th: f64| {
        // s² spaced radially, so the integrand is smooth at the disk's rim
        let d = r*(1.-(1.-s)*(1.-s));
        let (x,y) = (c[0]+d*th.cos(),c[1]+d*th.sin());
        let ball = (r*r-d*d).max(0.).sqrt();
        let rho = x.hypot(y);
        let ring = (tube*tube-(rho-big)*(rho-big)).max(0.).sqrt();
        let chord = ((c[2]+ball).min(ring)-(c[2]-ball).max(-ring)).max(0.);
        chord*d*r*2.*(1.-s)
    }))
}

#[test]
fn the_dimpled_ring_example_is_the_ring_less_the_ball_it_shares() {
    // examples/solid_dimpled_ring.sv: the same pocket at ten times the size, written in Solvent,
    // the ball's seam above the ring
    let src = include_str!("../../examples/solid_dimpled_ring.sv");
    let (prog,errs,_) = gcs_core::library::parse_linked(src);
    assert!(errs.is_empty(),"{errs:?}");
    let mut e = gcs_core::program::elaborate(&prog);
    assert!(e.ok(),"{:?}",e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
    assert!(gcs_core::solve::solve(&mut e.sketch,gcs_core::solve::SolveOpts::default()).success);
    let part = e.map.ent_named("part").unwrap().i();
    let b = gcs_core::brep::recipe::build(&gcs_core::solid::cad::recipe(&e.sketch,part).unwrap()).unwrap();
    b.check(1e-6).unwrap();
    let at = 30./2f64.sqrt();
    let want = 2.*PI*PI*30.*100.-ball_in_torus([at,at,11.],2.,30.,10.);
    assert!((volume(&b)-want).abs() <= 1e-6*4./3.*PI*8.,"{} against {want}",volume(&b));
}

/// The area of every face of `b`.
pub(crate) fn total_area(b: &gcs_core::brep::topo::Brep) -> f64 { b.faces().iter().map(|f| gcs_core::brep::props::area(b,f)).sum() }

/// **Two spherical sectors sharing their apex** (#797, brep-bench's singular/sectors-sharing-an-apex):
/// of radius `R = 10` and half-angle `α = 45°`, one about z and one about z turned `γ = 60°` about y.
/// Their cones meet in two generators through the apex, exactly (`ssi`'s `cones_at_one_apex`), and
/// each cone's piece passes through the apex, its loop closed along the pole there by a degenerate
/// edge (`Brep::close_poles`). Their common is the cone over the lens two caps of angular radius
/// `α` with centres `γ` apart cut from the sphere: by Gauss–Bonnet its solid angle is `Ω = 2ψ −
/// 4θ cos α`, `ψ = π − δ` the lens's corner (`cos δ = (cos γ − cos² α)/sin² α`) and `2θ` the arc each
/// cap's circle turns about its centre (`cos θ = tan(γ/2)/tan α`): a volume `R³Ω/3`, the spheres'
/// area `R²Ω` and each cone's `R² θ sin α`. Traced, the meeting crowded its steps toward the apex,
/// 36 000 knots a curve, and each loop jumped across the pole in its last use's last instant: the
/// measures took seconds and the pieces' triangles overlapped, 265 triangle sides not shared by two.
#[test]
fn two_sectors_sharing_an_apex_meet_in_lines_and_mesh_closed() {
    use gcs_core::brep::boolean::{combined,Op};
    use gcs_core::brep::geom::{Curve,Surface};
    use gcs_core::brep::ssi::{intersect,Ssi};
    use gcs_core::brep::topo::EdgeCurve;
    use std::f64::consts::FRAC_PI_4;
    let (apex,r) = ([0.,0.,0.],10.);
    let rim = [r*FRAC_PI_4.sin(),0.,r*FRAC_PI_4.cos()];
    let frame = Frame::new(apex,[0.,-1.,0.],[0.,0.,1.]);
    let edges = vec![line(apex,rim),ProfileEdge::Arc {frame,r,span:Some([-FRAC_PI_4,0.])},line([0.,0.,r],apex)];
    let a = revolve(&Profile {origin:apex,normal:[0.,-1.,0.],loops:vec![edges],names:vec![]},apex,[0.,0.,1.],TAU).unwrap();
    let b = a.moved(&Rigid::turn([0.;3],[0.,1.,0.],60f64.to_radians()));
    // the two cones' meeting: lines through the apex, each on both
    let cone = |s: &gcs_core::brep::topo::Brep| s.faces().iter().find(|f| matches!(f.surface,Surface::Cone(..))).unwrap().surface.clone();
    let (ca,cb) = (cone(&a),cone(&b));
    let Ssi::Curves(lines) = intersect(&ca,&cb,1e-9) else { panic!("two cones at one apex are met in closed form") };
    // (`A + R cos(u − φ) = cos β` twice; its other nappe, `−cos β`, is out of the first's reach)
    assert_eq!(lines.len(),2,"two generators: {lines:?}");
    for l in &lines {
        let Curve::Line {p,d} = l else { panic!("{l:?} is no line") };
        assert!(gcs_core::space::norm(*p) <= 1e-12,"through the apex: {p:?}");
        for t in [1.,3.,10.] {
            let q = gcs_core::space::add(*p,scale3(*d,t));
            for s in [&ca,&cb] { assert!(gcs_core::space::distance(s.point(s.inverse(q)),q) <= 1e-12,"{q:?} off a cone"); }
        }
    }
    let common = combined(&a,&b,Op::Common,0.).unwrap();
    common.check(1e-9).unwrap();
    let (alpha,gamma) = (FRAC_PI_4,PI/3.);
    let delta = ((gamma.cos()-alpha.cos().powi(2))/alpha.sin().powi(2)).acos();
    let theta = ((gamma/2.).tan()/alpha.tan()).acos();
    let omega = 2.*(PI-delta)-4.*theta*alpha.cos();
    close(volume(&common),r.powi(3)*omega/3.);
    let area = |kind: &str| common.faces().iter().filter(|f| f.surface.kind() == kind).map(|f| gcs_core::brep::props::area(&common,f)).sum::<f64>();
    close(area("sphere"),r*r*omega);
    close(area("cone"),2.*r*r*theta*alpha.sin());
    // the generators are edges, straight; each cone's piece through the apex closed along its pole
    let straight = common.edges().iter().filter(|e| matches!(&e.curve,EdgeCurve::Curve(Curve::Line {..}))).count();
    assert_eq!(straight,3,"the seam and the two generators the cones meet in: {straight} lines");
    for f in common.faces().iter().filter(|f| matches!(f.surface,Surface::Cone(..))) {
        let poles = f.loops.iter().flatten().filter(|c| matches!(common.edges()[c.edge as usize].curve,EdgeCurve::Degenerate)).count();
        assert_eq!(poles,1,"a cone's piece through the apex has one pole edge");
    }
    held_to_the_bench(&common,r.powi(3)*omega/3.,r*r*omega+2.*r*r*theta*alpha.sin());
}

/// A solid held to brep-bench's bar for a case it has closed forms for: a valid closed boundary,
/// its volume and area to `1e-9` of theirs, and meshed to the bench's sag (a ten-thousandth of
/// its size, or a two-hundredth of its thickness) a closed mesh holding its volume.
fn held_to_the_bench(b: &gcs_core::brep::topo::Brep,v: f64,a: f64) {
    use gcs_core::brep::mesh::mesh;
    b.check(1e-9).unwrap();
    let near = |x: f64,y: f64,what: &str| assert!((x-y).abs() <= 1e-9*y,"{what} {x} against {y} ({:e})",(x-y)/y);
    near(volume(b),v,"volume");
    near(total_area(b),a,"area");
    // brep-bench's bar: a ten-thousandth of the size, or a two-hundredth of the thickness
    let bar = (1e-4*b.size()).min(5e-3*v/a);
    let m = mesh(b,bar,0.1).unwrap();
    let mut sides: std::collections::BTreeMap<(u32,u32),usize> = Default::default();
    for t in &m.tris { for k in 0..3 { let (p,q) = (t[k],t[(k+1)%3]); *sides.entry((p.min(q),p.max(q))).or_default() += 1; } }
    let open = sides.values().filter(|&&n| n != 2).count();
    assert_eq!(open,0,"{open} of {} triangle sides not shared by two triangles",sides.len());
    gcs_core::mesh::stl_shells(&gcs_core::mesh::stl_of(&m.triangles(),"bench")).unwrap();
    assert!(m.sag <= bar,"sags {} against {bar}",m.sag);
    assert_eq!(m.turned,0);
    let w = mesh_volume(&m);
    assert!((w-v).abs() <= 1e-3*v,"the mesh holds {w} against {v}");
}

/// The degenerate edges of the faces on a surface of kind `kind`: one for each time a face's loop
/// passes through a pole.
fn poles_of(b: &gcs_core::brep::topo::Brep,kind: &str) -> usize {
    use gcs_core::brep::topo::EdgeCurve;
    b.faces().iter().filter(|f| f.surface.kind() == kind).flat_map(|f| f.loops.iter().flatten())
        .filter(|c| matches!(b.edges()[c.edge as usize].curve,EdgeCurve::Degenerate)).count()
}

/// **A ball cut through its poles** (brep-bench's singular/ball-halved-through-its-poles and
/// singular/ball-cut-aslant-through-a-pole): a meeting running through a pole arrives on it at the
/// value of `u` it runs along (`topo::leaving_pole`), not where the sphere's inverse reads the pole,
/// and the pole's degenerate edge is cut there (`boolean::poles_cut`), so the sphere is split along
/// the meeting and each piece's loop closed along the pole (`Brep::close_poles`). Read at the pole,
/// the meridian of the halving plane ran aslant across the sphere's parameters from one pole to the
/// other, the pole edges were whole, and the sphere came out one piece the meridians only slit: its
/// sides in two cells at once, the Boolean refused ("two of its cells joined round an edge").
#[test]
fn a_ball_cut_through_its_poles_is_its_part() {
    use gcs_core::brep::build::{kept,sphere};
    let r = 5f64;
    let ball = sphere([0.;3],[0.,0.,1.],r).unwrap();
    // halved by the yz plane, which holds both poles: half the sphere and the disc of radius 5
    let half = kept(&ball,[0.;3],[1.,0.,0.],0.).unwrap();
    held_to_the_bench(&half,2.*PI*r.powi(3)/3.,3.*PI*r*r);
    // the half the plane keeps is on both sides of the sphere's seam: two pieces of it, each with
    // both poles
    assert_eq!(half.faces().iter().filter(|f| f.surface.kind() == "sphere").count(),2);
    assert_eq!(poles_of(&half,"sphere"),4);
    // cut aslant by x + z = 5, which passes through the pole (0, 0, 5) crossing every meridian
    let s = 0.5f64.sqrt();
    let rest = kept(&ball,[0.,0.,r],[-s,0.,-s],0.).unwrap();
    let h = r*(1.-s);
    held_to_the_bench(&rest,4.*PI*r.powi(3)/3.-PI*h*h*(3.*r-h)/3.,4.*PI*r*r-2.*PI*r*h+PI*r*r/2.);
}

/// **Balls meeting through their poles** (brep-bench's singular/balls-meeting-through-a-pole and
/// singular/napkin-ring-poles-on-its-rims): a circle where two balls meet passes through a pole of
/// each, and a napkin ring's rims through its ball's poles. Each sphere is split along the circle
/// through its pole as a ball cut through it is (`a_ball_cut_through_its_poles_is_its_part`).
#[test]
fn meetings_through_a_balls_pole_split_it() {
    use gcs_core::brep::boolean::{combined,Op};
    use gcs_core::brep::build::{disc,sphere};
    let r = 5f64;
    // two balls 6 apart, their poles on the verticals through their centres: the circle of radius
    // 4 they meet in passes through (0, 0, 5) and (4.8, 0, −1.4)
    let a = sphere([0.;3],[0.,0.,1.],r).unwrap();
    let b = sphere([4.8,0.,3.6],[0.,0.,1.],r).unwrap();
    let both = combined(&a,&b,Op::Union,0.).unwrap();
    let h = r-3.;
    held_to_the_bench(&both,8.*PI*r.powi(3)/3.-2.*PI*h*h*(3.*r-h)/3.,8.*PI*r*r-4.*PI*r*h);
    // a ball bored through along z by a hole of radius 3, its poles at (3, 0, 4) and (−3, 0, −4),
    // one on each rim of the hole
    let ball = sphere([0.;3],[3.,0.,4.],r).unwrap();
    let drill = prism(&disc([0.,0.,-2.*r],[0.,0.,1.],3.),0.,4.*r).unwrap();
    let ring = combined(&ball,&drill,Op::Cut,0.).unwrap();
    held_to_the_bench(&ring,PI*512./6.,2.*PI*(r+3.)*8.);
    // and its poles a little under a degree outside the rims (singular/napkin-ring-poles-near-its-rims),
    // which no meeting reaches: built as it was
    let ball = sphere([0.;3],[3.1,0.,4.],r).unwrap();
    let ring = combined(&ball,&drill,Op::Cut,0.).unwrap();
    held_to_the_bench(&ring,PI*512./6.,2.*PI*(r+3.)*8.);
}

/// **A cone cut through its apex** (brep-bench's singular/cone-halved-through-its-apex and
/// singular/cone-cut-aslant-through-its-apex): a plane through the apex meets the cone in the two
/// generators it holds, exactly (`ssi`'s `plane_through_apex`; the plane through the axis as before),
/// each arriving at the apex at its own `u`, where the apex's pole edge is cut. Traced, the
/// aslant plane's meeting crowded its steps toward the apex past a hundred thousand points and was
/// refused there as a near touch; read at the apex, the halving plane's generators left the cone's
/// side one piece, and the Boolean was refused.
#[test]
fn a_cone_cut_through_its_apex_is_its_part() {
    use gcs_core::brep::build::{cone,kept};
    use gcs_core::brep::geom::{Curve,Surface};
    use gcs_core::brep::ssi::{intersect,Ssi};
    use gcs_core::brep::topo::EdgeCurve;
    let (r,h) = (5f64,10f64);
    let solid = cone([0.;3],[0.,0.,1.],r,0.,h).unwrap();
    // halved by the yz plane, through its axis: half the side, half the base, and the triangle
    let half = kept(&solid,[0.;3],[1.,0.,0.],0.).unwrap();
    held_to_the_bench(&half,PI*r*r*h/6.,PI*r*(r*r+h*h).sqrt()/2.+PI*r*r/2.+r*h);
    // cut by 4x + z = 10, through the apex and the chord x = 2.5 of the base
    let n = gcs_core::space::unit([4.,0.,1.]);
    let side = solid.faces().iter().find(|f| matches!(f.surface,Surface::Cone(..))).unwrap().surface.clone();
    let plane = Surface::Plane(Frame::new([0.,0.,h],n,[0.,1.,0.]));
    let Ssi::Curves(lines) = intersect(&plane,&side,1e-9) else { panic!("a plane through the apex is met in closed form") };
    assert_eq!(lines.len(),2,"two generators: {lines:?}");
    for l in &lines {
        let Curve::Line {p,d} = l else { panic!("{l:?} is no line") };
        // (on the nappe the cone's surface is: below the apex)
        let down = if d[2] < 0. { 1. } else { -1. };
        for t in [1.,3.,7.] {
            let q = gcs_core::space::add(*p,scale3(*d,down*t));
            for s in [&plane,&side] { assert!(gcs_core::space::distance(s.point(s.inverse(q)),q) <= 1e-12,"{q:?} off a surface"); }
        }
    }
    let rest = kept(&solid,[0.,0.,h],scale3(n,-1.),0.).unwrap();
    let segment = r*r*(2.*PI/3.-3f64.sqrt()/2.)/2.;
    let base = PI*r*r-segment;
    held_to_the_bench(&rest,base*h/3.,base+2.*PI*r*(r*r+h*h).sqrt()/3.+r*3f64.sqrt()*(h*h+r*r/4.).sqrt()/2.);
    let straight = rest.edges().iter().filter(|e| matches!(&e.curve,EdgeCurve::Curve(Curve::Line {..}))).count();
    // (the cone's seam, along +x, is in the part cut away)
    assert_eq!(straight,3,"the chord and the two generators: {straight} lines");
}
