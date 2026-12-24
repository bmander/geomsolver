//! **Touch curves found generally** (#778, #777 M3): a meeting's critical set classified by rank
//! (T1), its ridges traced and the touches along them returned as branches (T2), the crossings
//! beside a ridge built however shallow (T3), the Boolean reading them where its march finds two
//! surfaces nearly touching (T4), and each closed form for a touch held to the general method with
//! the closed forms bypassed (T5). Held on brep-bench's vault (a block under a rational barrel
//! vault of radius 15, crown z = 16, cut at and a hair below its crown and by planes through the
//! crown tilted), as a prism of the arc and as a rational B-spline sheet, each to its closed form.
use cad_kernel::build::{kept,lofted,prism,Profile,ProfileEdge};
use cad_kernel::geom::{Curve,Frame,Surface,V};
use cad_kernel::meeting::{critical_set,meet_with,Contact};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::props::{area,volume};
use cad_kernel::topo::{Brep,FaceId};
use cad_kernel::util::space::{cross,distance,dot,norm,unit};
use std::f64::consts::{FRAC_PI_4,TAU};
use std::sync::Arc;

const R: f64 = 15.;

/// Where `SOLVENT_SWEEP_PROFILE` is set, a meter counting the test's work until what is returned
/// is dropped, its profile printed then — what a meeting's analysis spends (#777 V4; #780 R4 cites
/// it before and after); else nothing.
fn profiled(what: &'static str) -> Option<impl Drop> {
    use cad_kernel::util::meter::{self as meter,Budget,Meter};
    struct Printed { what: &'static str,m: std::sync::Arc<Meter>,clock: std::time::Instant,_on: meter::Installed }
    impl Drop for Printed { fn drop(&mut self) { eprintln!("{}: {}  took {:?}",self.what,self.m.report(),self.clock.elapsed()) } }
    if std::env::var_os("SOLVENT_SWEEP_PROFILE").is_none() { return None }
    let m = Meter::new(Budget::UNLIMITED);
    let _on = meter::installed(&m);
    Some(Printed {what,m,clock:std::time::Instant::now(),_on})
}

/// The vault's arc in the plane `x`: the rational quadratic through (y, z) = (−12, 10), (0, 26),
/// (12, 10), weights 1, 3/5, 1 — a circle of radius 15 about (y, z) = (0, 1).
fn arch(x: f64) -> BSpline {
    BSpline::rational(2,vec![0.,0.,0.,1.,1.,1.],vec![[x,-12.,10.],[x,0.,26.],[x,12.,10.]],vec![1.,0.6,1.]).unwrap()
}

/// The block under the vault, as the case's implementation builds it: the section at x = −12 (its
/// floor, its sides and the arc) swept to x = 12. The arc is raised to a quartic, the same curve and
/// not read as its circle (#718), so that the vault is a sheet: its touches are the general method's.
fn vault_prism() -> Brep {
    let at = |y: f64,z: f64| [-12.,y,z];
    let section = Profile {origin:at(0.,0.),normal:[1.,0.,0.],names:Vec::new(),loops:vec![vec![
        ProfileEdge::Line {a:at(-12.,0.),b:at(12.,0.)},ProfileEdge::Line {a:at(12.,0.),b:at(12.,10.)},
        ProfileEdge::Spline(Arc::new(arch(-12.).elevated(2).unwrap())),ProfileEdge::Line {a:at(-12.,10.),b:at(-12.,0.)}]]};
    prism(&section,0.,24.).unwrap()
}

/// The block under the vault with its top the rational B-spline **sheet** the case describes,
/// degree 1 along x and 2 along y (`build::lofted`, each face a net running round the section and
/// along x).
fn vault_sheet() -> Brep {
    let clamped = |d: usize| [vec![0.;d+1],vec![1.;d+1]].concat();
    let line = |rows: [[V;2];2]| Net::of(1,1,clamped(1),clamped(1),rows.iter().map(|r| r.to_vec()).collect(),None);
    let p = |x: f64,y: f64,z: f64| [x,y,z];
    let top = Net::of(2,1,clamped(2),clamped(1),vec![vec![p(-12.,12.,10.),p(12.,12.,10.)],vec![p(-12.,0.,26.),p(12.,0.,26.)],vec![p(-12.,-12.,10.),p(12.,-12.,10.)]],Some(vec![vec![1.,1.],vec![0.6,0.6],vec![1.,1.]]));
    let nets = vec![
        line([[p(-12.,-12.,0.),p(12.,-12.,0.)],[p(-12.,12.,0.),p(12.,12.,0.)]]),
        line([[p(-12.,12.,0.),p(12.,12.,0.)],[p(-12.,12.,10.),p(12.,12.,10.)]]),
        top,
        line([[p(-12.,-12.,10.),p(12.,-12.,10.)],[p(-12.,-12.,0.),p(12.,-12.,0.)]]),
    ];
    lofted([-12.,0.,0.],[1.,0.,0.],[0.,24.],vec![nets]).unwrap()
}

/// The vault block's volume: `24 ∫₋₁₂¹² (1 + √(225 − y²)) dy = 3168 + 5400 asin(4/5)`.
fn whole() -> f64 { 3168.+5400.*(0.8f64).asin() }

/// The circular segment of the vault's section a plane `δ` below the crown cuts off:
/// `r² acos((r − δ)/r) − (r − δ) √(2rδ − δ²)`.
fn seg(delta: f64) -> f64 { R*R*((R-delta)/R).acos()-(R-delta)*(2.*R*delta-delta*delta).max(0.).sqrt() }

/// **The vault's crown on the plane z = 16 reads as a critical curve** (#778 T1's gate): the
/// plane's distance over the vault's parameters, and the vault's over the plane's, is critical
/// along the crown with a Hessian of rank 1, its null way along x — for the vault as an extrusion
/// of the arc and as the rational sheet. Two vaults crossed (#715) still read rank 2 at their crown.
#[test]
fn a_vaults_crown_on_its_tangent_plane_reads_as_a_critical_curve() {
    let _profile = profiled("the crown's critical curve");
    let plane = Surface::Plane(Frame::about([0.,0.,16.],[0.,0.,1.]));
    let extrusion = Surface::Extrusion(Frame::new([-12.,0.,0.],[1.,0.,0.],[0.,1.,0.]),Arc::new(Curve::BSpline(Arc::new(arch(-12.)))));
    let sheet = vault_sheet().faces().iter().find(|f| matches!(&f.surface,Surface::BSpline(_,n) if n.is_rational())).unwrap().surface.clone();
    let along_x = |s: &Surface,uv: [f64;2],e: [f64;2]| {
        let (_,su,sv) = s.d1(uv);
        let k = [norm(su),norm(sv)];
        let w = [e[0]/k[0],e[1]/k[1]];
        unit([su[0]*w[0]+sv[0]*w[1],su[1]*w[0]+sv[1]*w[1],su[2]*w[0]+sv[2]*w[1]])[0].abs()
    };
    for (what,vault,d) in [("the extrusion",&extrusion,[[0.,1.],[0.,24.]]),("the sheet",&sheet,[[0.,1.],[0.,1.]])] {
        let found = critical_set(vault,d,&plane,1e-7);
        let crown: Vec<_> = found.iter().filter(|c| c.value.abs() <= 1e-9).collect();
        assert!(!crown.is_empty(),"{what}: no critical point on the crown among {found:?}");
        for c in &crown {
            assert_eq!(c.rank,1,"{what}: {c:?}");
            assert!(along_x(vault,c.uv,c.e) > 0.999,"{what}: the null way {:?} is not along x",c.e);
        }
        // and from the plane's side
        let other = critical_set(&plane,[[-12.,12.],[-12.,12.]],vault,1e-7);
        assert!(other.iter().any(|c| c.value.abs() <= 1e-9 && c.rank == 1),"{what}, from the plane: {other:?}");
    }
    // two vaults crossed, each along its own axis, crown on crown: rank 2 at the crown
    let across = Surface::Extrusion(Frame::new([0.,-12.,0.],[0.,1.,0.],[-1.,0.,0.]),Arc::new(Curve::BSpline(Arc::new(
        BSpline::rational(2,vec![0.,0.,0.,1.,1.,1.],vec![[12.,-12.,10.],[0.,-12.,26.],[-12.,-12.,10.]],vec![1.,0.6,1.]).unwrap()))));
    let found = critical_set(&extrusion,[[0.,1.],[0.,24.]],&across,1e-7);
    assert!(found.iter().any(|c| c.value.abs() <= 1e-9 && c.rank == 2),"two vaults crossed: {found:?}");
}

/// The vault `block` with everything past the plane through `o` along `out` cut away.
fn cut(block: &Brep,o: V,out: V) -> Result<Brep,cad_kernel::KernelError> { kept(block,o,[-out[0],-out[1],-out[2]],0.) }

/// **The vault cut at and a hair below its crown is the vault less its segment** (#778 T2, T3's
/// gate): the block, as a prism of the arc and as the rational sheet, less everything above z = 16 −
/// δ, for δ from 0 (the plane on the crown, touching it all along) to a tenth — the plane crossing
/// the vault at under a degree and more. Each is `V₀ − 24·seg(δ)`, the closed forms apart from the
/// kernel, to 1e-9; each valid.
#[test]
fn a_vault_cut_at_and_below_its_crown_is_the_vault_less_its_segment() {
    let _profile = profiled("the vault cut below its crown");
    for (what,block) in [("the prism",vault_prism()),("the sheet",vault_sheet())] {
        assert!((volume(&block)-whole()).abs() <= 1e-9*whole(),"{what}: {} against {}",volume(&block),whole());
        for delta in [0.,1e-9,1e-7,1e-5,1e-3,1e-2,1e-1] {
            let kept = cut(&block,[0.,0.,16.-delta],[0.,0.,1.]).unwrap_or_else(|e| panic!("{what} at δ {delta:e}: {e}"));
            kept.check(1e-6).unwrap_or_else(|e| panic!("{what} at δ {delta:e}: {}",e.msg));
            let expected = whole()-24.*seg(delta);
            assert!((volume(&kept)-expected).abs() <= 1e-9*whole(),"{what} at δ {delta:e}: {} against {expected}",volume(&kept));
        }
    }
}

/// **The vault cut by a plane through its crown, tilted, is the vault less the wedge it cuts**
/// (#778 T3's gate): the plane through (0, 0, 16) leaning `α` about y, for α of 0.001°, 0.1° and 1°,
/// touches the crown where it crosses it and crosses the vault beside it ever more steeply. Apart
/// from the kernel, at each x the plane stands `−x tan α` below the crown (above it for x > 0), so
/// the cut takes `∫₋₁₂⁰ seg(−x tan α) dx`, by Gauss–Legendre. To 1e-9, both vaults.
#[test]
fn a_vault_cut_by_a_tilted_plane_through_its_crown_is_the_vault_less_its_wedge() {
    let _profile = profiled("the vault cut tilted");
    let nodes = [(-0.906179845938664,0.236926885056189),(-0.538469310105683,0.478628670499366),(0.,0.568888888888889),
        (0.538469310105683,0.478628670499366),(0.906179845938664,0.236926885056189)];
    let mut failed: Vec<String> = Vec::new();
    for (what,block) in [("the prism",vault_prism()),("the sheet",vault_sheet())] {
        for degrees in [0.001f64,0.1,1.] {
            let a = degrees.to_radians();
            // the plane's normal leant from z toward x: it stands below the crown where x < 0
            let out = [a.sin(),0.,a.cos()];
            let kept = match cut(&block,[0.,0.,16.],out) { Ok(k) => k,Err(e) => { failed.push(format!("{what} at {degrees}°: {e}")); continue } };
            if let Err(e) = kept.check(1e-6) { failed.push(format!("{what} at {degrees}°: {}",e.msg)); continue }
            let panels = 400;
            let mut wedge = 0.;
            for k in 0..panels {
                let (x0,x1) = (-12.+12.*k as f64/panels as f64,-12.+12.*(k+1) as f64/panels as f64);
                for (t,w) in nodes { let x = 0.5*(x0+x1)+0.5*(x1-x0)*t; wedge += 0.5*(x1-x0)*w*seg(-x*a.tan()) }
            }
            let expected = whole()-wedge;
            if (volume(&kept)-expected).abs() > 1e-9*whole() { failed.push(format!("{what} at {degrees}°: {} against {expected}",volume(&kept))) }
        }
    }
    assert!(failed.is_empty(),"{}",failed.join("\n"));
}

/// **A fitted sheet touching a plane along a wavy curve keeps whole below it** (#778 T2's gate: a
/// touch curve no closed form knows): the block under `z = 16 − (y − 0.2 sin x)² / 30`, fitted as a
/// bicubic sheet (`nurbs::fit_net`), cut by the plane z = 16, which touches it along `y = 0.2 sin x`.
/// Kept below the plane, the block is whole: its volume and its area to 1e-9.
#[test]
fn a_fitted_sheet_touching_a_plane_along_a_wavy_curve_keeps_whole_below_it() {
    let _profile = profiled("the wavy touch");
    let (x0,x1,y0,y1) = (-6.,6.,-4.,4.);
    let top = |u: f64,v: f64| { let (y,x) = (y1+(y0-y1)*u,x0+(x1-x0)*v); let w = y-0.2*x.sin(); [x,y,16.-w*w/30.] };
    let (net,_) = cad_kernel::nurbs::fit_net(&top,3,3,16,16,1e-10).unwrap();
    // the floor and the two sides from the sheet's own boundary rows, its x and y linear in its poles
    let row = |i: usize| net.poles[i].clone();
    let flat = |r: &[V]| r.iter().map(|p| [p[0],p[1],0.]).collect::<Vec<V>>();
    let clamped1 = vec![0.,0.,1.,1.];
    let side = |a: Vec<V>,b: Vec<V>| Net::of(1,net.dv,clamped1.clone(),net.vknots.clone(),vec![a,b],None);
    let last = net.poles.len()-1;
    let nets = vec![side(flat(&row(last)),flat(&row(0))),side(flat(&row(0)),row(0)),net.clone(),side(row(last),flat(&row(last)))];
    let block = lofted([x0,0.,0.],[1.,0.,0.],[0.,x1-x0],vec![nets]).unwrap();
    let kept = cut(&block,[0.,0.,16.],[0.,0.,1.]).unwrap();
    kept.check(1e-6).unwrap_or_else(|e| panic!("{}",e.msg));
    let (v,a) = (volume(&block),block.faces().iter().map(|f| area(&block,f)).sum::<f64>());
    let (kv,ka) = (volume(&kept),kept.faces().iter().map(|f| area(&kept,f)).sum::<f64>());
    assert!((kv-v).abs() <= 1e-9*v,"volume {kv} against {v}");
    assert!((ka-a).abs() <= 1e-9*a,"area {ka} against {a}");
}

/// **Each closed form for a touch is held to the general method** (#778 T5): the meeting met with
/// the closed forms bypassed (`meeting::meet_with`, an argument, not a switch) finds, from the
/// critical set alone, a touch branch along the closed form's — two cones on parallel axes
/// (`parallel_touch`), a ball in a torus's tube (`ball_in_tube`), a cylinder round a torus's
/// equator (`tube_along_torus`), two tori round a meridian (`tori_touching`), a ball at a pipe's
/// end (`pipe_end`), a screwed rim's sheet and the cylinder of its farthest reach
/// (`screwed_circle_round`), a plane on a cylinder's side (`plane_cylinder`'s touch) and a cone's
/// contact ruling under a screw, screwed into a patch the cone touches along it
/// (`screwed_line_cone`'s held ruling, #780 C2) — every
/// point of it within 1e-5 of the closed form's touch: a touch is a double root, its general
/// reading `∂f/∂n = 0` by differences, so it is placed only to their rounding (a ball at a pipe's
/// end, on the sheet's rim, within 2e-5), which is why each closed form stays as the exact road; and
/// each is measured, and said.
#[test]
fn each_closed_form_for_a_touch_is_held_to_the_general_method() {
    let _profile = profiled("the closed forms held");
    use cad_kernel::ssi::{intersect,Ssi};
    let z = [0.,0.,1.];
    let about = |o: V| Frame::about(o,z);
    let lean = 0.2f64.atan();
    let rim = cad_kernel::build::screwed(&cad_kernel::build::disc([3.,0.,1.],z,1.),[0.;3],z,1.5,2./TAU).unwrap();
    let rim_sheet = rim.faces().iter().find(|f| f.surface.kind() == "blend").unwrap().surface.clone();
    let n = unit([0.,10.,0.5]);
    let pipe = cad_kernel::build::screwed(&cad_kernel::build::disc([10.,0.,0.],n,1.),[0.;3],z,1.5,0.75).unwrap();
    let pipe_sheet = pipe.faces().iter().find(|f| f.surface.kind() == "blend").unwrap().surface.clone();
    // a frustum's contact ruling under a screw (#780 C2), screwed from a tenth of the roll before
    // the frustum's pose to past it: its patch touches the frustum's cone along the ruling
    let (turn,lift) = (1.5,2./TAU*1.5);
    // (where the side's normal, `ρ̂ + 0.6 ẑ`, is square to the velocity:
    // `3 turn sin u + 0.6 lift = 0`)
    let contact = (-(0.6*lift)/(3.*turn)).asin();
    let ruling = { let (sn,cs) = contact.sin_cos(); ([3.+cs,sn,0.],[3.+0.4*cs,0.4*sn,1.]) };
    let back = cad_kernel::geom::Rigid::turn([0.;3],z,-0.1*turn).then(&cad_kernel::geom::Rigid {t:[0.,0.,-0.1*lift],..cad_kernel::geom::Rigid::identity()});
    let (p0,q0) = (back.point(ruling.0),back.point(ruling.1));
    let across = cad_kernel::util::space::scale(unit(cross(cad_kernel::util::space::sub(q0,p0),z)),0.5);
    let corners = [p0,q0,cad_kernel::util::space::add(p0,across)];
    let triangle = Profile {origin:p0,normal:unit(cross(cad_kernel::util::space::sub(q0,p0),across)),names:vec![vec!["sheet".into(),String::new(),String::new()]],
        loops:vec![(0..3).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%3]}).collect()]};
    let patch = cad_kernel::build::screwed(&triangle,[0.;3],z,1.2*turn,1.2*lift).unwrap().faces().iter().find(|f| f.name == "sheet").unwrap().surface.clone();
    let frustum = cad_kernel::build::cone([3.,0.,0.],z,1.,0.4,1.).unwrap().faces().iter().find(|f| f.surface.kind() == "cone").unwrap().surface.clone();
    let full = [0.,TAU];
    let cases: Vec<(&str,Surface,[[f64;2];2],Surface,[[f64;2];2])> = vec![
        ("a cone's contact ruling screwed and the cone",frustum.clone(),[full,[0.,1.2]],patch,[[0.,1.],[0.,1.]]),
        ("two cones on parallel axes",Surface::Cone(about([0.;3]),1.,lean),[full,[-2.,2.]],Surface::Cone(about([3.,0.,0.]),2.,-lean),[full,[-2.,2.]]),
        ("a ball in a torus's tube",Surface::Torus(about([0.;3]),2.,0.3),[full,full],Surface::Sphere(about([2.,0.,0.]),0.3),[full,[-1.5,1.5]]),
        ("a cylinder round a torus's equator",Surface::Cylinder(about([0.;3]),2.3),[full,[-1.,1.]],Surface::Torus(about([0.;3]),2.,0.3),[full,full]),
        ("two tori round a meridian",Surface::Torus(about([10.,0.,0.]),1.,0.3),[full,full],Surface::Torus(about([0.;3]),11.,0.3),[full,full]),
        ("a ball at a pipe's end",Surface::Sphere(Frame::about([10.,0.,0.],n),1.),[full,[-1.5,1.5]],pipe_sheet,[[0.,1.],[0.,1.]]),
        ("a screwed rim and its farthest cylinder",Surface::Cylinder(about([0.;3]),4.),[full,[0.,3.]],rim_sheet,[[0.,1.],[0.,1.]]),
        ("a plane on a cylinder's side",Surface::Cylinder(about([0.;3]),1.),[full,[-2.,2.]],Surface::Plane(Frame::about([1.,0.,0.],[1.,0.,0.])),[[-3.,3.],[-3.,3.]]),
    ];
    let tol = 1e-7;
    for (what,a,da,b,db) in cases {
        let clock = std::time::Instant::now();
        let Ssi::Curves(curves) = intersect(&a,&b,tol) else { panic!("{what}: no closed form") };
        let closed_form = clock.elapsed();
        let parallel = |p: V| norm(cross(unit(a.gradient(p)),unit(b.gradient(p))));
        let on = |c: &Curve| (1..16).map(|k| c.point(match c { Curve::Line {..} => -1.+k as f64/8.,_ if c.defined::<cad_kernel::blend::Iso>().is_some() => k as f64/16.,_ => k as f64*TAU/16. }))
            .all(|p| parallel(p) <= 1e-5 && a.implicit(p).abs() <= 1e-6);
        let touch = curves.iter().find(|c| on(c)).unwrap_or_else(|| panic!("{what}: no touch among the closed form's"));
        let clock = std::time::Instant::now();
        let general = meet_with(&a,da,&b,db,tol,false).unwrap_or_else(|e| panic!("{what}: the general method: {e}"));
        let searched = clock.elapsed();
        let touches: Vec<_> = general.branches.iter().filter(|br| br.contact == Contact::Touching).collect();
        assert!(!touches.is_empty(),"{what}: the general method found no touch among {} branches",general.branches.len());
        let mut read = 0;
        for br in touches {
            let Curve::BSpline(s) = &br.curve else { continue };
            let [t0,t1] = s.domain();
            for k in 0..=32 {
                let p = br.curve.point(t0+(t1-t0)*k as f64/32.);
                let off = distance(touch.point(touch.inverse(p)),p);
                // (on a sheet's rim, the one case read through a swept sheet's own parameters there, 2e-5)
                let within = if what.contains("pipe") { 2e-5 } else { 1e-5 };
                assert!(off <= within,"{what}: the general touch at {p:?} stands {off:e} off the closed form's");
                read += 1;
            }
        }
        assert!(read > 0,"{what}");
        eprintln!("{what}: in closed form {closed_form:?}, by the general method {searched:?}");
        let _ = dot;
    }
}

/// **The Boolean reads a touch and a shallow crossing through each of its roads** (#778 T4's
/// gate): the vault, as the prism and as the sheet, at its crown, a ten-thousandth and a tenth
/// below, and under a plane through its crown tilted a tenth of a degree, cut through
/// `boolean::combined` (less a block above the plane), `build::kept` (kept below it) and
/// `boolean::split` (parted by the plane's square, the piece below kept): each valid, the three
/// alike in volume to 1e-9, and the faces each gives as stated: six at the crown, eight below it,
/// seven tilted.
#[test]
fn the_boolean_reads_touches_and_shallow_crossings_through_each_road() {
    let _profile = profiled("the Boolean's roads");
    use cad_kernel::boolean::{combined,split,Op};
    use cad_kernel::build::square;
    let mut counts: Vec<String> = Vec::new();
    for (what,block) in [("the prism",vault_prism()),("the sheet",vault_sheet())] {
        for (case,o,out) in [("at the crown",[0.,0.,16.],[0.,0.,1.]),("1e-4 below",[0.,0.,16.-1e-4],[0.,0.,1.]),
            ("0.1 below",[0.,0.,15.9],[0.,0.,1.]),("tilted 0.1°",[0.,0.,16.],[0.1f64.to_radians().sin(),0.,0.1f64.to_radians().cos()])] {
            let by_kept = cut(&block,o,out).unwrap_or_else(|e| panic!("{what} {case}, kept: {e}"));
            let above = prism(&square(o,out,40.),0.,40.).unwrap();
            let by_combined = combined(&block,&above,Op::Cut,0.).unwrap_or_else(|e| panic!("{what} {case}, combined: {}",e.msg));
            let sheet = { let s = prism(&square(o,out,40.),0.,1.).unwrap(); let base = s.faces().iter().position(|f| {
                let n = f.outward(o).unwrap_or([0.;3]); f.surface.implicit(o).abs() < 1e-9 && dot(n,out) < 0. }).unwrap();
                s.sub(&[FaceId::new(base)]) };
            let pieces = split(&block,&sheet,1e-7).unwrap_or_else(|e| panic!("{what} {case}, split: {e}"));
            // the piece below: the one with the block's floor
            let below = pieces.iter().find(|p| p.bounds().0[2] < 1.).unwrap_or_else(|| panic!("{what} {case}: no piece below"));
            for (road,b) in [("kept",&by_kept),("combined",&by_combined),("split",below)] {
                b.check(1e-6).unwrap_or_else(|e| panic!("{what} {case}, {road}: {}",e.msg));
                assert!((volume(b)-volume(&by_kept)).abs() <= 1e-9*whole(),"{what} {case}, {road}: {} against kept's {}",volume(b),volume(&by_kept));
            }
            // its face counts: at the crown the block's own six (the touch laid and healed out of
            // them), cut below eight (the vault parted in two and the plane's face), tilted seven
            let faces = match case { "at the crown" => 6,"tilted 0.1°" => 7,_ => 8 };
            for (road,b) in [("kept",&by_kept),("combined",&by_combined),("split",below)] {
                if b.faces().len() != faces { counts.push(format!("{what} {case}, {road}: {} faces, not {faces}",b.faces().len())) }
            }
        }
    }
    assert!(counts.is_empty(),"{}",counts.join("\n"));
}

/// **A march refused as shallow says so by its type** (#780 R3, `ssi::Shallow`): a plane on a
/// cylinder's side touches it along a ruling, and a trace seeded there has no tangent to march along
/// and no touch at a point to end at (`ssi::touch`'s `Q` is singular along a ruling): refused, by
/// the surfaces' kinds, the angle they meet at and the point — what `meeting::marched` reads the
/// meeting's ridges and level curves for, by its type and never by its words — and said, where it
/// stands, as before.
#[test]
fn a_march_refused_as_shallow_says_so_by_its_type() {
    let _profile = profiled("the shallow refusal's type");
    use cad_kernel::ssi::{trace,Shallow};
    let plane = Surface::Plane(Frame::about([0.,0.,1.],[0.,0.,1.]));
    let cylinder = Surface::Cylinder(Frame::new([0.;3],[1.,0.,0.],[0.,1.,0.]),1.);
    let seed = [0.3,0.,1.];
    let refused = trace(&plane,&cylinder,&[seed],[-2.;3],[2.;3],1e-9).unwrap_err();
    let Shallow {a,b,degrees,at,osculating} = refused.clone();
    assert!(!osculating);
    assert_eq!((a,b),("plane","cylinder"));
    assert!(degrees.abs() < 1e-6 && distance(at,seed) <= 1e-9,"{refused:?}");
    let said = String::from(refused);
    assert!(said.starts_with("a plane and a cylinder meet at 0.00°") && said.contains("nearly touching: their meeting is ill-conditioned"),
        "{said}");
}

/// A wall `x = 0` standing on the floor `z = 0` (material on `x < 0`, a run `run` long below the
/// seam `y = 0`) going on through a concave blend of radius `big` about the upright line through
/// `(big, 0)` into a shelf `y = big`, `height` tall; and a rim's bar along the wall's foot from
/// `y = −run − 1` to `y = past`: the box `r` square less the cylinder of radius `r` about the line
/// through `(−r, ·, r)` along `y`, what a round of radius `r` takes of the foot. Each turned by
/// `turn` about the upright through the seam's foot and, where `mirrored`, reflected through the
/// plane `y = 0` after. The bar's cylinder and the blend's touch at `(0, 0, r)` from either side of
/// the wall, crossed square, and meet nowhere else.
fn wall_blend_and_rim(big: f64,run: f64,height: f64,r: f64,past: f64,turn: f64,mirrored: bool) -> (Brep,Brep) {
    use cad_kernel::geom::Rigid;
    let (w,shelf,beyond) = (10.,6.,4.);
    let z = [0.,0.,1.];
    let at = |x: f64,y: f64| [x,y,0.];
    // the blend's arc from the wall's foot (0, 0) to the shelf's (big, big), about (big, 0)
    let arc = ProfileEdge::Arc {frame:Frame::new(at(big,0.),[0.,0.,-1.],[-1.,0.,0.]),r:big,span:Some([0.,TAU/4.])};
    let corners = [at(-w,-run),at(0.,-run),at(0.,0.),at(big,big),at(big+beyond,big),at(big+beyond,big+shelf),at(-w,big+shelf)];
    let mut edges: Vec<ProfileEdge> = (0..corners.len()).filter(|&k| k != 2).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%corners.len()]}).collect();
    edges.push(arc);
    let body = prism(&Profile {origin:at(0.,0.),normal:z,names:Vec::new(),loops:vec![edges]},0.,height).unwrap();
    let (y0,y1) = (-run-1.,past);
    let bar = cad_kernel::build::block([-r,y0,0.],[0.,y1,r]).unwrap();
    let tool = prism(&cad_kernel::build::disc([-r,y0-1.,r],[0.,1.,0.],r),0.,y1-y0+2.).unwrap();
    let bar = cad_kernel::boolean::combined(&bar,&tool,cad_kernel::boolean::Op::Cut,0.).unwrap();
    let placed = |b: &Brep| {
        let b = b.moved(&Rigid::turn([0.;3],z,turn));
        if mirrored { b.reflected(&Rigid {r:[[1.,0.,0.],[0.,-1.,0.],[0.,0.,1.]],t:[0.;3]}).unwrap() } else { b }
    };
    (placed(&body),placed(&bar))
}

/// **A rim's round crossing a blend's foot touches it at a point alone, however small its face**
/// (#996 §3; `Touches::alone`, `ssi::alone_over`): a convex round along a wall's foot and a concave
/// blend tangent to the wall are cylinders crossed square touching from either side of it at the
/// point where the blend's foot crosses the round's tangent line — a definite touch, the two apart
/// everywhere else — within `2 SHALLOW · big` of which a trace cannot follow them. Read alone only
/// where that radius was a twentieth of the smaller face, a bar 4 long under a blend of 8 (an R2
/// rim on a lug's neck, CADGenBench fixture 104) was refused, "a cylinder and a cylinder meet …
/// where no edge crosses, in a curve that could not be traced". Cut from the wall, the blend 8, 20
/// and 40, the round 1, 2 and 3, the bar ending at the seam and past it (the touch on its edge and
/// inside its face), the whole turned and mirrored: each valid, its volume the body's less the
/// bar's inside it, `r² (1 − π/4)` along it, to 1e-9.
#[test]
fn a_rims_round_crossing_a_blends_foot_touches_it_at_a_point_alone() {
    use cad_kernel::boolean::{combined,Op};
    let height = 8.;
    let mut failed: Vec<String> = Vec::new();
    for big in [8.,20.,40.] { for r in [1.,2.,3.] { for (run,past) in [(2.5,0.),(2.5,1.5),(6.,0.5)] {
        for (turn,mirrored) in [(0.,false),(0.7,false),(-2.,true)] {
            let what = format!("blend {big}, round {r}, run {run} to {past}, turned {turn}{}",if mirrored { ", mirrored" } else { "" });
            let (body,bar) = wall_blend_and_rim(big,run,height,r,past,turn,mirrored);
            let (w,shelf,beyond) = (10.,6.,4.);
            let section = w*(run+big+shelf)+(big+beyond)*shelf+big*big*(1.-FRAC_PI_4);
            let taken = r*r*(1.-FRAC_PI_4)*(run+past);
            match combined(&body,&bar,Op::Cut,0.) {
                Err(e) => failed.push(format!("{what}: {}",e.msg)),
                Ok(cut) => {
                    if let Err(e) = cut.check(1e-6) { failed.push(format!("{what}: {}",e.msg)); continue }
                    let (got,want) = (volume(&cut),height*section-taken);
                    if (got-want).abs() > 1e-9*want { failed.push(format!("{what}: a volume of {got}, not {want}")) }
                }
            }
        }
    } } }
    assert!(failed.is_empty(),"{}",failed.join("\n"));
}

/// **A loop no edge crosses, too shallow to march, is marched in both surfaces' parameters**
/// (brep-bench's `tangent/crossed-cylinders-a-hair-deep-*`): the cylinder of radius 2 along `x`
/// and the one of radius 5.5 along `y` whose axis stands `depth` nearer than the sum of their radii
/// meet in one small loop about `(0, 0, 2)` inside both walls, at under a fifth of a degree for a
/// depth of 3e-5 or less. The search inside both faces finds a point of it and the march along
/// `∇a × ∇b` is refused there, with no ridge and no edge's seed to read past it: the point the
/// march was refused at is the fallback's seed (`meeting::marched`). And a march in both
/// parameters turns through no more than the trace's few degrees a step: bounded by its length
/// alone it went round the loop twice, and each wall's hole was cut from its area twice. Union,
/// cut and common, each to its closed form: the lateral areas less the hole's `A_k`, and the common
/// part's volume, each a quadrature over the angle (or height) where its root is real.
#[test]
fn two_cylinders_crossed_a_hair_deep_meet_in_their_one_shallow_loop() {
    use crate::common::rounds::{composite,gauss_legendre,rods_shared};
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::build::disc;
    use std::f64::consts::{FRAC_PI_2,PI};
    let (r1,r2,half) = (2.,5.5,13.);
    // `∫ f` over `[m − w, m + w]` where `f` has a square root's end at each, by `m + w sin φ`
    let rooted = |f: &dyn Fn(f64) -> f64,m: f64,w: f64|
        composite(&gauss_legendre(8),-FRAC_PI_2,FRAC_PI_2,400,&|p| f(m+w*p.sin())*w*p.cos());
    for depth in [3e-4,3e-5,5e-6,1e-6] {
        let c = r1+r2-depth;
        let along_x = prism(&disc([-half,0.,0.],[1.,0.,0.],r1),0.,2.*half).unwrap();
        let along_y = prism(&disc([0.,-half,c],[0.,1.,0.],r2),0.,2.*half).unwrap();
        // the wall of each inside the other, over its own angle: the other's chord through it
        let (w1,w2) = ((1.-depth/r1).acos(),(1.-depth/r2).acos());
        let a1 = rooted(&|t: f64| 2.*r1*(r2*r2-(r1*t.sin()-c).powi(2)).max(0.).sqrt(),FRAC_PI_2,w1);
        let a2 = rooted(&|u: f64| 2.*r2*(r1*r1-(c+r2*u.sin()).powi(2)).max(0.).sqrt(),-FRAC_PI_2,w2);
        let common = rods_shared(r1,r2,FRAC_PI_2,c);
        let (lateral,ends) = ([2.*PI*r1*2.*half,2.*PI*r2*2.*half],[PI*r1*r1,PI*r2*r2]);
        let whole = [ends[0]*2.*half,ends[1]*2.*half];
        let cases = [
            (Op::Union,whole[0]+whole[1]-common,lateral[0]+lateral[1]+2.*(ends[0]+ends[1])-a1-a2),
            (Op::Cut,whole[0]-common,lateral[0]+2.*ends[0]-a1+a2),
            (Op::Common,common,a1+a2),
        ];
        for (op,v,a) in cases {
            let s = combined(&along_x,&along_y,op,0.).unwrap_or_else(|e| panic!("{depth:e} {op:?}: {e}"));
            let got = s.faces().iter().map(|f| area(&s,f)).sum::<f64>();
            // (the holes are a ten-thousandth or less: held to a thousandth of them)
            assert!((got-a).abs() <= 1e-3*a1.min(a2),"{depth:e} {op:?}: area {got} against {a}, the holes {a1:e} and {a2:e}");
            // (the common part, under a millionth, to a thousandth of itself)
            let vol = volume(&s);
            let room = if op == Op::Common { 1e-3*v } else { 1e-9*v };
            assert!((vol-v).abs() <= room,"{depth:e} {op:?}: volume {vol} against {v}");
            s.check(1e-7).unwrap_or_else(|e| panic!("{depth:e} {op:?}: {}",e.msg));
        }
    }
}
