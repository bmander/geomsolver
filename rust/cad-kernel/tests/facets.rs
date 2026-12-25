//! **A mesh's facets held to their surfaces, proved** (#61, `facets`): the bound of how far the
//! surface over a facet stands from it, against the surface sampled densely, on every kind of
//! surface; the kinds that have no proved bound named; and the mesh it is read off the one `mesh`
//! makes.
use cad_kernel::facets::{stray,strays,Stray};
use cad_kernel::geom::{Curve,DefinedSurface,Frame,Surface,Traced};
use cad_kernel::util::rng::Rng;
use cad_kernel::util::space::{closest_on_triangle,distance};
use std::sync::Arc;

type V = [f64;3];
type Uv = [f64;2];

/// How far the surface is found from the nearest of the triangles `near`, over `n` steps each way
/// of the triangle `uv` of its parameters, whose own facet is the first of them.
fn sampled(s: &Surface,uv: [Uv;3],near: &[[V;3]],n: usize) -> f64 {
    let mut worst = 0f64;
    for i in 0..=n { for j in 0..=n-i {
        let (x,y) = (i as f64/n as f64,j as f64/n as f64);
        let p = s.point(std::array::from_fn(|k| uv[0][k]+x*(uv[1][k]-uv[0][k])+y*(uv[2][k]-uv[0][k])));
        // (from the facet's own point there too, where a thin triangle's nearest is read badly)
        let t = near[0];
        let own = distance(p,std::array::from_fn(|k| t[0][k]+x*(t[1][k]-t[0][k])+y*(t[2][k]-t[0][k])));
        worst = worst.max(near.iter().map(|t| distance(p,closest_on_triangle(p,t[0],t[1],t[2]).0)).fold(own,f64::min));
    } }
    worst
}

/// The surfaces the enclosures are gated on and the two they are gated on apart: a sheet's offset,
/// and a cylinder over a trace whose curvature is bounded.
fn proved_surfaces() -> Vec<(&'static str,Surface,[[f64;2];2])> {
    let mut all = crate::enclosures::surfaces();
    let net = |what: &str| all.iter().find(|x| x.0 == what).map(|x| x.1.clone()).unwrap();
    let Surface::BSpline(f,n) = net("a quintic net") else { panic!("a net") };
    all.push(("a net's offset",Surface::Offset(f,n,0.3),[[0.,1.],[0.,1.]]));
    all
}

/// **A facet's bound is never under what is sampled**: on every kind of surface, over triangles of
/// its parameters from the whole of its domain to a ten-thousandth of it, thin ones among them, the
/// bound is proved and no sample of the surface over the triangle stands farther; and once a facet
/// is small beside the surface's bends the bound is within a third as much again as the farthest sample.
#[test]
fn a_facets_bound_is_never_under_what_is_sampled() {
    for (what,s,over) in proved_surfaces() {
        let mut rng = Rng::new(61);
        let (mut loosest,mut read) = (0f64,0);
        for i in 0..160 {
            let size = 10f64.powf(-rng.uniform(0.,4.));
            let place: Uv = over.map(|[a,b]| rng.uniform(a,b));
            let thin = if i%4 == 0 { 0.02 } else { 1. };
            let uv: [Uv;3] = std::array::from_fn(|_| std::array::from_fn(|k| {
                let [a,b] = over[k];
                let w = size*(b-a)*if k == 0 { thin } else { 1. };
                (place[k]+w*rng.uniform(-0.5,0.5)).clamp(a,b)
            }));
            let at = uv.map(|p| s.point(p));
            let (bound,_) = stray(&s,uv,&[at],0.);
            let Stray::Proved(d) = bound else { panic!("{what} over {uv:?}: no bound") };
            let found = sampled(&s,uv,&[at],24);
            // (the sample itself is read to a rounding)
            assert!(found <= d+1e-12,"{what} over {uv:?}: {found} sampled, {d} said");
            // (a facet a rounding thick has a rounding's bound)
            if size < 0.02 && found > 1e-9 { loosest = loosest.max(d/found); read += 1; }
        }
        println!("{what}: at most {loosest:.3} times the farthest sample, over {read} small facets");
        assert!(loosest < 1.3,"{what}: {loosest} times the farthest sample");
    }
}

/// **A kind with no proved bound says so by its name**: a cylinder over a trace that comes to a
/// touch, a contact's wall (its root and its rates are held by a miss measured) and a pipe about a curve that
/// is no conic have none, whatever their facet.
#[test]
fn a_surface_with_no_proved_enclosure_is_named() {
    let spline = crate::enclosures::surfaces().into_iter().find_map(|(what,s,_)| match s {
        Surface::Extrusion(_,c) if what == "an extrusion" => Some(c),_ => None }).unwrap();
    // two equal cylinders crossing: their trace runs through the points they touch at,
    // the first of them its first (the facets each reach it)
    let ring: Vec<V> = (0..=48).map(|k| { let t = std::f64::consts::TAU*k as f64/48.; [2.*t.cos(),2.*t.sin(),2.*t.sin()] }).collect();
    let across = Frame::about([0.,0.,0.],[0.,1.,0.]);
    let traced = Traced::new(Surface::Cylinder(Frame::WORLD,2.),Surface::Cylinder(across,2.),ring,true);
    assert!(traced.pts.iter().all(|&p| traced.a.implicit(p).abs() < 1e-12 && traced.b.implicit(p).abs() < 1e-12));
    for (what,s,kind) in [
        ("a pipe about a spline",Surface::Tube(Frame::WORLD,spline,0.1),"tube"),
        ("a contact's wall",Surface::Defined(Frame::WORLD,DefinedSurface::new(crate::exact_runs::contact_wall())),"family"),
        ("a trace that touches",Surface::Extrusion(Frame::about([0.,0.,0.],[0.,0.,1.]),Arc::new(Curve::Traced(Arc::new(traced)))),"extrusion"),
    ] {
        let uv = [[0.,0.],[0.4,0.],[0.2,0.3]];
        assert_eq!(stray(&s,uv,&[uv.map(|p| s.point(p))],0.).0,Stray::Open(kind),"{what}");
    }
}

/// **Which kinds a bound is proved for**: every kind of `Surface` has an arm here, and those with
/// none are named, so a kind added is placed on one side or the other.
#[test]
fn every_kind_is_proved_or_named() {
    let kind = |s: &Surface| match s {
        Surface::Plane(..) => "plane",Surface::Cylinder(..) => "cylinder",Surface::Cone(..) => "cone",
        Surface::Sphere(..) => "sphere",Surface::Torus(..) => "torus",Surface::Extrusion(..) => "extrusion",
        Surface::Revolution(..) => "revolution",Surface::BSpline(..) => "b-spline",Surface::Affine(..) => "affine",
        Surface::Offset(..) => "offset",Surface::Tube(..) => "tube",Surface::Defined(_,d) => d.kind(),
    };
    let held: std::collections::BTreeSet<&str> = proved_surfaces().iter().map(|(_,s,_)| kind(s)).collect();
    assert_eq!(held.into_iter().collect::<Vec<_>>(),["affine","b-spline","blend","cone","cylinder","extrusion","family","offset",
        "plane","revolution","sphere","torus","tube"]);
}

/// **The mesh the bounds are read off is `mesh`'s**, point for point, its measured sag and all; each
/// of its facets is held, no sample of the surface over it past its bound; and at a pole the
/// facets the mesh leaves out are held too.
#[test]
fn a_meshs_facets_are_held_and_the_mesh_is_the_one_made() {
    use cad_kernel::boolean::combined;
    use cad_kernel::{disc,ellipsoid,prism,sphere,square,torus,Op};
    let block = prism(&square([0.,0.,0.],[0.,0.,1.],3.),0.,4.).unwrap();
    let pin = prism(&disc([0.5,0.,-1.],[0.,0.,1.],1.2),0.,7.).unwrap();
    let solids = [
        ("a drilled block",combined(&block,&pin,Op::Cut,0.).unwrap()),
        ("a ball",sphere([0.,0.,0.],[0.,0.,1.],2.).unwrap()),
        ("a ring",torus([0.,0.,0.],[0.,0.,1.],3.,1.).unwrap()),
        ("an ellipsoid",ellipsoid([0.3,-0.2,0.1],[0.2,0.1,1.],[1.,0.,0.],[6.,4.,3.]).unwrap()),
    ];
    for (what,b) in solids {
        for bar in [0.1,0.004] {
            let (m,s) = strays(&b,bar,0.35).unwrap();
            let plain = cad_kernel::mesh(&b,bar,0.35).unwrap();
            assert_eq!((&m.pts,&m.tris,&m.of,m.sag),(&plain.pts,&plain.tris,&plain.of,plain.sag),"{what}");
            assert_eq!(s.of.len(),m.tris.len());
            let most = s.of.iter().chain(s.dropped.iter().map(|x| &x.1)).map(|x| x.proved().expect("a bound")).fold(0.,f64::max);
            println!("{what} at {bar}: sag {} bound {most}, {} facets, {} dropped, {} pieces",m.sag,m.tris.len(),s.dropped.len(),s.pieces);
            // every facet against the whole mesh, sampled
            let all: Vec<[V;3]> = m.tris.iter().map(|t| t.map(|i| m.pts[i as usize])).collect();
            if all.len() < 1100 { for (i,uv) in s.uv.iter().enumerate() {
                let near: Vec<[V;3]> = std::iter::once(all[i]).chain(all.iter().copied()).collect();
                let found = sampled(&b.faces()[m.of[i] as usize].surface,*uv,&near,5);
                let said = s.of[i].proved().unwrap();
                assert!(found <= said+1e-12,"{what}: facet {i}: {found} sampled, {said} said");
            } }
            // (a pole's facets among them, whose surface lies along others')
            assert!(most <= 1.5*m.sag,"{what}: the bound {most} is loose beside the measured sag {}",m.sag);
            assert!(m.sag <= most*(1.+1e-9),"{what}: the bound {most} is under the measured sag {}",m.sag);
        }
    }
}

/// **A chart that runs unevenly along a wall costs its bound nothing**: an epitrochoid's wall (the
/// wankel's chamber), 84 high in one run of facets whose diagonals the surface slides 0.018 past, is
/// bounded within half as much again as it is sampled, facet by facet, its nearly flat stretches
/// too.
#[test]
fn a_wall_that_slides_past_its_facets_sides_is_bounded_by_its_sag() {
    use cad_kernel::trochoid::{Term,Trochoid};
    let (big,e) = (105.,15.);
    let turn = std::f64::consts::PI/180.;
    let terms = vec![Term {a:[big,0.],b:[0.,0.],w:turn/3.},Term {a:[e,0.],b:[0.,0.],w:turn}];
    let c = Trochoid::of(Frame::WORLD,terms,[0.,1080.],[0.,0.]).curve();
    let wall = Surface::Extrusion(Frame::WORLD,Arc::new(c));
    let mut worst = (0f64,0.,0.);
    for k in 0..128 {
        let (u0,u1) = (1080.*k as f64/128.,1080.*(k+1) as f64/128.);
        let uv = [[[u0,0.],[u1,0.],[u1,84.]],[[u0,0.],[u1,84.],[u0,84.]]];
        let near = uv.map(|t| t.map(|p| wall.point(p)));
        for (t,near) in [(uv[0],[near[0],near[1]]),(uv[1],[near[1],near[0]])] {
            let Stray::Proved(d) = stray(&wall,t,&near,0.).0 else { panic!("no bound") };
            let found = sampled(&wall,t,&near,24);
            assert!(found <= d+1e-12,"{found} sampled, {d} said");
            if d/found > worst.0 { worst = (d/found,d,found) }
        }
    }
    println!("a trochoid's wall: at most {:.3} times the farthest sample",worst.0);
    assert!(worst.0 <= 1.5,"{} said, {} sampled",worst.1,worst.2);
}
