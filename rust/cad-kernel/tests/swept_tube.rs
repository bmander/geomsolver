//! **The tube road** (#880 T1f, `swept::tube`): a torus's sweep read as the offset of the surface
//! its core circle sweeps — two sheets, each one smooth map over the whole `(θ, t)` rectangle, their
//! cuspidal edges and swallowtail points, and the depth over each.

use cad_kernel::swept::depth::Reading;
use cad_kernel::swept::rings::{Ring,changes,fitted_over};
use cad_kernel::swept::tube::{Chart,Tube,edges,swallowtails};
use std::f64::consts::TAU;
use crate::common::bench::tumbling;

/// **The half turn's two sheets are maps over the whole rectangle** (#880 T1f): each `X±` fitted by
/// `nurbs::fit_net` (quintic, no fold check: a map's net) to a tenth of the tolerance over
/// `θ ∈ [0, 2π]` and the whole roll; the sheet `+` has no cuspidal edge, the sheet `−` one, crossing
/// `θ ≡ 0` from the roll's end back to it, with one swallowtail point on it — the ring road's
/// swallowtail point (`rings::fitted_over`'s apex) to the rounding of its own reading. And `J`'s
/// sign is the reading's: on a grid over each sheet, inside the roll, every point with `J > 0` is
/// read kept or covered by another instant, and every point with `J ≤ 0` held by its neighbours.
#[test]
fn the_half_turns_sheets_are_maps_with_one_cuspidal_edge_and_the_ring_roads_swallowtail_point() {
    let (tool,path,roll,tol) = tumbling(90.);
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    let [a,b] = roll;
    for side in [1.,-1.] {
        let f = |u: f64,v: f64| tube.point(side,u*TAU,a+v*(b-a)).unwrap().x;
        let (_,err) = cad_kernel::nurbs::fit_net(&f,5,5,32,32,0.1*tol).unwrap();
        assert!(err <= 0.1*tol,"the sheet {side}: fitted {err:e} off");
        for j in 1..16 {
            let t = a+(b-a)*j as f64/16.;
            for i in 0..32 {
                let th = TAU*(i as f64+0.5)/32.;
                let jac = tube.jacobian(side,th,t).unwrap();
                let near = matches!(tube.reading(side,th,t,tol),Some(Reading::Near));
                assert_eq!(jac > 0.,!near,"the sheet {side} at ({th}, {t}): J {jac}, held by its neighbours {near}");
            }
        }
    }
    let (plus,_) = edges(&tube,Chart::Sheet(1.),tol,0.25*ring.thickness).unwrap();
    assert!(plus.is_empty(),"the sheet + folds: {plus:?}");
    let (minus,_) = edges(&tube,Chart::Sheet(-1.),tol,0.25*ring.thickness).unwrap();
    assert_eq!(minus.len(),2,"the sheet −'s cuspidal edge, cut at θ 0: {minus:?}");
    let tails: Vec<[f64;2]> = minus.iter().flat_map(|p| swallowtails(&tube,-1.,&p.uv)).collect();
    let [tail] = tails[..] else { panic!("one swallowtail point: {tails:?}") };
    // (the ring road's, read on its stretch from the fold pair's birth)
    let (scale,cuts) = changes(&ring,&path,roll).unwrap();
    let fit = fitted_over(&ring,&path,roll,[cuts[0]+1e-9*(b-a),b],scale,0.1*tol).unwrap();
    let [apex] = fit.apexes[..] else { panic!("one swallowtail point on the ring road: {:?}",fit.apexes) };
    let (th,t) = (apex.at.0.rem_euclid(TAU),apex.at.1);
    assert!((tail[0]-th).abs() < 1e-6 && (tail[1]-t).abs() < 1e-6,"the swallowtail point at {tail:?}, the ring road's at ({th}, {t})");
}

/// **The motion's rate bounds hold** (#880 T1f, `Trajectory::point_jet_bound_over`): for the half
/// turn's motion (a turn seen from a turn), at points about the tool the acceleration of
/// `M(t)⁻¹ x` read by second differences over the roll never passes its bound, and the bound is
/// within a few times what is read (no bound so loose the cover's steps stall); at the core
/// circle's points the acceleration, jerk and fourth rate of `M(t) x` read by differences never pass
/// the circle's (`Tube::rates`); a path evaluated gives no bound.
#[test]
fn the_motions_rate_bounds_hold() {
    use cad_kernel::util::interval::Interval;
    let (tool,path,[a,b],_) = tumbling(90.);
    let domain = Interval::new(a,b).unwrap();
    let mut rng = cad_kernel::util::rng::Rng::new(880);
    for _ in 0..32 {
        let x: [f64;3] = std::array::from_fn(|_| rng.uniform(-5.,5.));
        let bound = path.inverse_point_acceleration_bound(x,domain).unwrap();
        let h = 1e-4;
        let q = |t: f64| path.pose(t).unwrap().inverse().point(x);
        let mut most = 0f64;
        for k in 1..400 {
            let t = a+(b-a)*k as f64/400.;
            let (l,m,r) = (q(t-h),q(t),q(t+h));
            let acc = (0..3).map(|i| ((l[i]-2.*m[i]+r[i])/(h*h)).powi(2)).sum::<f64>().sqrt();
            most = most.max(acc);
        }
        assert!(most <= bound*(1.+1e-5),"at {x:?}: an acceleration of {most} read, the bound {bound}");
        assert!(bound <= 4.*most,"at {x:?}: the bound {bound}, the most read {most}");
    }
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,[a,b]).unwrap();
    let rates = tube.rates.unwrap();
    let f = &ring.frame;
    let h = 1e-2;
    let mut most = [0f64;3];
    for i in 0..16 {
        let (s,c) = (TAU*i as f64/16.).sin_cos();
        let x = f.at([tube.radius*c,tube.radius*s,tube.height]);
        let p = |t: f64| path.pose(t).unwrap().point(x);
        for k in 2..198 {
            let t = a+(b-a)*k as f64/200.;
            let v: Vec<[f64;3]> = (-2..=2).map(|j| p(t+h*j as f64)).collect();
            let n = |w: [f64;3]| (w[0]*w[0]+w[1]*w[1]+w[2]*w[2]).sqrt();
            let d2 = n(std::array::from_fn(|i| (v[1][i]-2.*v[2][i]+v[3][i])/(h*h)));
            let d3 = n(std::array::from_fn(|i| (v[4][i]-2.*v[3][i]+2.*v[1][i]-v[0][i])/(2.*h*h*h)));
            let d4 = n(std::array::from_fn(|i| (v[4][i]-4.*v[3][i]+6.*v[2][i]-4.*v[1][i]+v[0][i])/(h*h*h*h)));
            for (m,d) in most.iter_mut().zip([d2,d3,d4]) { *m = m.max(d) }
        }
    }
    for k in 0..3 { assert!(most[k] <= rates.jet[k+1]*1.01,"the circle's rate {}: {} read, the bound {}",k+2,most[k],rates.jet[k+1]) }
    let evaluated = cad_kernel::trajectory::Trajectory::General(std::sync::Arc::new(Evaluated(path.clone())));
    assert!(evaluated.inverse_point_acceleration_bound([1.,2.,3.],domain).is_err());
}

/// A motion read only by evaluating it.
#[derive(Debug)]
struct Evaluated(cad_kernel::trajectory::Trajectory);
impl cad_kernel::trajectory::Path for Evaluated {
    fn at(&self,t: f64) -> Result<cad_kernel::trajectory::Motion,cad_kernel::KernelError> { self.0.at(t) }
}

/// **The tube's certified cover reads as `depth::cover` does** (#880 T1f, `Tube::cover`): on a grid
/// over both sheets of the half turn, a point held by its neighbours is held by both readings; where
/// both read a far cover its depth agrees to the tolerance; and where `depth::cover`'s march reads
/// the point alone the tube's reads it alone or a far cover not below nought — its march, finer
/// about the top of the point's own contact, finds a fall past it the sampled march stepped over.
#[test]
fn the_tubes_cover_reads_as_the_depths() {
    use cad_kernel::swept::depth::cover;
    let (tool,path,roll,tol) = tumbling(90.);
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    let [a,b] = roll;
    let (mut far,mut alone) = (0,0);
    for side in [1.,-1.] {
        for j in 0..=12 { for i in 0..24 {
            let (th,t) = (TAU*(i as f64+0.5)/24.,a+(b-a)*j as f64/12.);
            let Some(p) = tube.point(side,th,t) else { continue };
            let new = tube.cover(p.x,t,tol).unwrap();
            let old = cover(&ring,&path,roll,p.x,t,0.,tol).unwrap();
            match (new,old) {
                (Reading::Far(n),Reading::Far(o)) => {
                    assert!((n.depth-o.depth).abs() <= tol,"({th}, {t}) on {side}: {} against {}",n.depth,o.depth);
                    far += 1;
                }
                (Reading::Near,Reading::Near) => {}
                (Reading::Alone,Reading::Alone) => alone += 1,
                (Reading::Far(n),Reading::Alone) => assert!(n.depth >= 0.,"({th}, {t}) on {side}: a cover {} the march read alone",n.depth),
                (n,o) => panic!("({th}, {t}) on {side}: {n:?} against {o:?}"),
            }
        } }
    }
    assert!(far >= 100 && alone >= 10,"{far} far covers, {alone} alone");
    // one such point, the depth sampled densely as the oracle: on the sheet `+` its own contact
    // climbs to a top 2.2120598518 at τ 1.568359, inside the roll's last stretch, then falls
    // 2.96e-6 — less than the tolerance, more than the rounding — to the end pose's 2.2120568897.
    // `depth::cover`'s march steps from below the top to the roll's end and reads no fall (`Alone`),
    // within its contract (no stretch held more than the tolerance deep is stepped over); the tube's
    // reads the far cover at the end. Both read it uncovered, by more than two units: no decision of
    // the old road on the sign of a cover reads it otherwise.
    let (th,t) = (TAU*12.5/48.,a+(b-a)*5./24.);
    let x = tube.point(1.,th,t).unwrap().x;
    let n = 200_000;
    let ds: Vec<(f64,f64)> = (0..=n).map(|k| { let s = t+(b-t)*k as f64/n as f64; (s,tube.depth_at(x,s).unwrap().0) }).collect();
    let top = ds.iter().cloned().fold((0.,f64::NEG_INFINITY),|m,p| if p.1 > m.1 { p } else { m });
    let fall = top.1-ds[n].1;
    assert!(top.0 < b && fall > 1e-12 && fall < tol,"the top {top:?}, the fall {fall:e} to the end");
    assert!(matches!(cover(&ring,&path,roll,x,t,0.,tol).unwrap(),Reading::Alone));
    let Reading::Far(c) = tube.cover(x,t,tol).unwrap() else { panic!("the tube's cover reads no far cover") };
    assert!(c.at == b && (c.depth-ds[n].1).abs() <= 1e-12,"{c:?} against the end's {}",ds[n].1);
}

/// **The charts' sides are proved over cells** (#880 T1f, `Tube::jacobian_bound` and
/// `Tube::contact_bound`, the bounds of `tube::edges`'s search): over the half turn's two sheets cut
/// into 256 × 128 cells and its end poses into 64 × 64, every enclosure a bound gives holds the side
/// (`Tube::side`) read at nine points of its cell and proves its sign, and most cells are proved —
/// on the sheets all but those about the sheet `−`'s cuspidal edge and where the spine's two rates
/// stand near parallel, on the end poses all but those about the contact circles.
#[test]
fn the_charts_sides_are_bounded_over_cells() {
    let (tool,path,roll,_) = tumbling(90.);
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    for (chart,(nu,nv),least) in [(Chart::Sheet(1.),(256,128),0.8),(Chart::Sheet(-1.),(256,128),0.7),
        (Chart::End(0),(64,64),0.8),(Chart::End(1),(64,64),0.8)] {
        let r = tube.rect(chart);
        let mut proved = 0;
        for i in 0..nu { for j in 0..nv {
            let at = |k: usize,f: f64| r[k][0]+(r[k][1]-r[k][0])*f;
            let c = [[at(0,i as f64/nu as f64),at(0,(i+1) as f64/nu as f64)],[at(1,j as f64/nv as f64),at(1,(j+1) as f64/nv as f64)]];
            let bound = match chart { Chart::Sheet(side) => tube.jacobian_bound(side,c),Chart::End(k) => tube.contact_bound(k,c),Chart::Collar | Chart::Band(..) => None };
            let Some(bound) = bound else { continue };
            proved += 1;
            let [lo,hi] = bound.value.bounds().unwrap();
            assert!(lo > 0. || hi < 0.,"{chart:?} over {c:?}: [{lo}, {hi}] proves no sign");
            for p in 0..3 { for q in 0..3 {
                let uv = [c[0][0]+(c[0][1]-c[0][0])*p as f64/2.,c[1][0]+(c[1][1]-c[1][0])*q as f64/2.];
                let side = tube.side(chart,uv).unwrap();
                assert!(side >= lo && side <= hi,"{chart:?} at {uv:?}: its side {side} outside [{lo}, {hi}]");
            } }
        } }
        assert!(proved as f64 >= least*(nu*nv) as f64,"{chart:?}: {proved} of {} cells proved",nu*nv);
    }
}

/// **A far cover continued into the point's own contact ends** (#880 T1f, `Depth::along`): on the
/// full turn's sheet `−`, beside its second swallowtail point, the double curve's two instants meet
/// (2.226 against the point's own 2.246); past there a cover continued from an instant beside the
/// point's own finds its least at the stretch's cut toward that instant, the own contact's slope —
/// no basin of another instant. Read on, each corrector's pass halved the way again and the cover
/// slid into the own contact, nought everywhere on the sheet: a phantom branch along `t` = 2.246 to
/// the cut `θ = π`, where the true depth is 1.28. Now it ends there (none read), and the point's
/// least is its true far cover, clear above nought.
#[test]
fn a_far_cover_continued_into_the_points_own_contact_ends() {
    use cad_kernel::swept::depth::Cover;
    use cad_kernel::swept::tube::Depth;
    use cad_kernel::zero_set::Field;
    let (tool,path,roll,tol) = tumbling(180.);
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    let field = Depth {tube:&tube,chart:Chart::Sheet(-1.),within:tol,holes:&[]};
    let uv = [2.690779,2.245987];
    let from = Cover {depth:0.,at:2.2459,point:[0.;3],piece:0};
    let along = field.along(uv,&from);
    assert!(along.is_none(),"a cover continued into the own contact: {:?}",along.map(|v| (v.f,v.at.at)));
    let least = field.least(uv).unwrap();
    assert!(least.f > 0.9,"the far cover there {} at {}",least.f,least.at.at);
}

/// **The half turn's seams traced from the depth on every chart** (#880 T1f, `tube::seams`): on the
/// sheet `−`, about its swallowtail point, a disc of radius 0.01 (halved from the feature until every
/// far cover on its rim is within the tolerance) cut from the depth's domain; its double curve's two
/// preimages each run from the disc's rim (to the tolerance in space on the sheet, where the march
/// measures it) — one across `θ ≡ 0` to the roll's end, one to where its
/// cover passes to the end pose — and the end pose's one seam crosses `θ ≡ 0` too, leaving its
/// contact circle where the first preimage leaves the sheet's rim — the same crossing, but each
/// chart's read on its own: 1.64e-5 apart, five tolerances, the end pose touching the sheet along
/// that rim so a crossing of it is ill-conditioned along it (the face structure finds such a vertex
/// once, on the shared rim: not yet built). Nothing on the sheet `+` nor on the start pose.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the half turn's seams on four charts, ~60 s")]
fn the_half_turns_seams_are_traced_from_the_depth_on_every_chart() {
    use cad_kernel::swept::tube::seams;
    use cad_kernel::zero_set::End;
    let (tool,path,roll,tol) = tumbling(90.);
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    let feature = 0.25*ring.thickness;
    let [_,b] = roll;
    let (plus,_,_) = seams(&tube,Chart::Sheet(1.),&[],&[],&[],tol,feature).unwrap();
    assert!(plus.is_empty(),"seams on the sheet +: {}",plus.len());
    let (folds,_) = edges(&tube,Chart::Sheet(-1.),tol,feature).unwrap();
    let folds: Vec<Vec<[f64;2]>> = folds.into_iter().map(|p| p.uv).collect();
    let tails: Vec<[f64;2]> = folds.iter().flat_map(|f| swallowtails(&tube,-1.,f)).collect();
    let (minus,_,discs) = seams(&tube,Chart::Sheet(-1.),&folds,&tails,&[],tol,feature).unwrap();
    let [disc] = discs[..] else { panic!("one disc: {discs:?}") };
    assert!((disc.radius-0.01).abs() < 1e-12,"the disc's radius {}",disc.radius);
    assert_eq!(minus.len(),3,"the sheet −'s seams: {:?}",minus.iter().map(|p| (p.uv[0],p.uv[p.uv.len()-1],p.ends)).collect::<Vec<_>>());
    // (an end on an inner edge named by that edge, the part's runs numbered folds first; the disc's
    // rim read in space on the sheet, the march's own measure: beside the fold the sheet's metric
    // all but loses its kernel, and an end within the tolerance of the rim in space stands
    // 2.5e-4 and 3.5e-4 off it in the spine's metric, the disc's own — read near the end in the
    // parameters, the sheet passing through itself along the double curve)
    let gap = |q: [f64;2]| -> f64 {
        let x = tube.at(Chart::Sheet(-1.),q).unwrap().x;
        let apart = |f: f64| { let y = tube.at(Chart::Sheet(-1.),disc.rim(f)).unwrap().x;
            ((x[0]-y[0]).powi(2)+(x[1]-y[1]).powi(2)+(x[2]-y[2]).powi(2)).sqrt() };
        let near = |f: f64| { let r = disc.rim(f); (r[0]-q[0]).hypot(r[1]-q[1]) };
        let n = 4096;
        let f = (0..n).map(|k| k as f64/n as f64).min_by(|a,b| near(*a).total_cmp(&near(*b))).unwrap();
        let (mut lo,mut hi) = (f-1./64.,f+1./64.);
        let g = 0.5*(5f64.sqrt()-1.);
        while hi-lo > 1e-12 { let (a,b) = (hi-g*(hi-lo),lo+g*(hi-lo)); if apart(a) < apart(b) { hi = b } else { lo = a } }
        apart(0.5*(lo+hi))
    };
    let on_disc = |p: &cad_kernel::zero_set::Piece<_>| [(p.ends[0],p.uv[0]),(p.ends[1],p.uv[p.uv.len()-1])].iter()
        .any(|(e,q)| matches!(e,End::Edge(_)) && gap(*q) <= tol);
    assert_eq!(minus.iter().filter(|p| on_disc(p)).count(),2,"two pieces from the disc's rim: {:?}",
        minus.iter().map(|p| (p.ends,gap(p.uv[0]),gap(p.uv[p.uv.len()-1]))).collect::<Vec<_>>());
    for k in 0..2 {
        let (circles,_) = edges(&tube,Chart::End(k),tol,feature).unwrap();
        assert_eq!(circles.len(),8,"the end {k}'s contact circles, in quarters");
    }
    let (start,_,_) = seams(&tube,Chart::End(0),&[],&[],&[],tol,feature).unwrap();
    assert!(start.is_empty(),"seams on the start pose: {}",start.len());
    // (the end pose's seam leaves its contact circle where the sheet's leaves its rim at the roll's end)
    let circles: Vec<Vec<[f64;2]>> = edges(&tube,Chart::End(1),tol,feature).unwrap().0.into_iter().map(|p| p.uv).collect();
    let (end,_,_) = seams(&tube,Chart::End(1),&circles,&[],&[],tol,feature).unwrap();
    assert_eq!(end.len(),2,"the end pose's seam, cut at θ 0");
    let on_rim: Vec<[f64;2]> = minus.iter().flat_map(|p| [p.uv[0],p.uv[p.uv.len()-1]]).filter(|q| q[1] == b).collect();
    let [rim] = on_rim[..] else { panic!("one seam leaving the sheet's rim at the roll's end: {on_rim:?}") };
    let x = tube.at(Chart::Sheet(-1.),rim).unwrap().x;
    let near = end.iter().flat_map(|p| [p.uv[0],p.uv[p.uv.len()-1]]).map(|q| {
        let y = tube.at(Chart::End(1),q).unwrap().x;
        ((x[0]-y[0]).powi(2)+(x[1]-y[1]).powi(2)+(x[2]-y[2]).powi(2)).sqrt()
    }).fold(f64::INFINITY,f64::min);
    assert!(near <= 8.*tol,"the end pose's seam {near:e} from the sheet's at the rim");
}

/// **The half turn built by the tube road** (#880 T1f, `tube::faces::solid`): its sheets' trims
/// traced, each run's ends the events they meet found exactly — the double curve of the sheet `−`
/// from its rim crossing (solved on the rim) joined to its swallowtail point along the normal form,
/// its partner switching to the end pose where the crossing's cover passes there, and that run
/// joined straight to the corner where the cuspidal edge reaches the roll's end — and the charts'
/// kept parts sewn: a closed solid passing `check` at the call's tolerance, its volume the old
/// road's within 1e-7 of itself and its mesh's within the mesh's bar, and twenty thousand seeded
/// points over its box each a member of the solid exactly where the depth (the least over the roll
/// of the distance to the posed core circle, less the tube) is below nought — read where either
/// stands clear of the boundary: the depth sampled over the roll and settled about its least
/// sample, a point outside only where every instant between the samples stands clear by the
/// point's speed over half a step.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the half turn built by the tube road, ~60 s")]
fn the_half_turn_builds_by_the_tube_road() {
    use cad_kernel::swept::tube::faces;
    let (tool,path,roll,tol) = tumbling(90.);
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    let solid = faces::solid(&tube,tol).unwrap();
    solid.check(tol).unwrap();
    let v = cad_kernel::props::volume(&solid);
    eprintln!("the half turn by the tube road: {} faces, volume {v:.10}",solid.faces().len());
    assert!((v/12.2377154283-1.).abs() <= 1e-7,"the volume {v}, the old road's 12.2377154283");
    held(&solid,&tube,&path,roll,v);
}

/// **The full turn built by the tube road** (#880 T1f): a double curve's far cover continued until
/// its instant closes on the point's own ends there (`Depth::along`, no phantom branch along the own
/// contact); a preimage seeded across a cut traced though its other preimage stands on it in space
/// (`zero_set`'s near test read in the chart); a switch whose sheet-covered side is the run kept,
/// its rim crossing solved on its partner's rim; the two end poses' meeting read as the start
/// pose's trims against the end pose (`depth::ends_met`'s two short arcs), each between two rim
/// crossings standing on both poses; the cut from a swallowtail point ended at the first trim it
/// meets, that trim split there; and an island of a window a hole of the face about it. 14 faces,
/// `check`, its volume the old road's 23.6738852531 within 1e-7 of itself (23.6738858153 read),
/// held to its mesh and to membership by the depth.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the full turn built by the tube road, ~90 s")]
fn the_full_turn_builds_by_the_tube_road() {
    use cad_kernel::swept::tube::faces;
    let (tool,path,roll,tol) = tumbling(180.);
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    let solid = faces::solid(&tube,tol).unwrap();
    solid.check(tol).unwrap();
    let v = cad_kernel::props::volume(&solid);
    eprintln!("the full turn by the tube road: {} faces, volume {v:.10}",solid.faces().len());
    assert_eq!(solid.faces().len(),14);
    assert!((v/23.6738852531-1.).abs() <= 1e-7,"the volume {v}, the old road's 23.6738852531");
    held(&solid,&tube,&path,roll,v);
}

/// **The thin built by the tube road** (#880 T1f, brep-bench's `tumbling-torus-thin`, tube 0.015): its
/// sheet `−`'s depth crosses its rim at the roll's end shallowly, so the trace's rim root, read
/// through the certified cover to its tolerance, changed sign twice about the one crossing — a
/// way from one reading leaving at once onto the other, a two-point piece along the rim that the
/// run joined and doubled back on past its crossing (misfit 3.3e-7 against 3e-8); now no piece
/// (`zero_set`: a way's two points on the one side it started on are that side's crossing read
/// twice). 10 faces, `check`, its volume the old road's 0.6963027896 within 1e-7 of itself
/// (0.6963027945 read), held to its mesh and to membership by the depth.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the thin built by the tube road, ~300 s")]
fn the_thin_builds_by_the_tube_road() {
    use cad_kernel::swept::tube::faces;
    let (tool,path,roll,tol) = crate::common::bench::thin();
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    let solid = faces::solid(&tube,tol).unwrap();
    solid.check(tol).unwrap();
    let v = cad_kernel::props::volume(&solid);
    eprintln!("the thin by the tube road: {} faces, volume {v:.10}",solid.faces().len());
    assert_eq!(solid.faces().len(),10);
    assert!((v/0.6963027896-1.).abs() <= 1e-7,"the volume {v}, the old road's 0.6963027896");
    // (a tube of 0.015 fills a part in a hundred of its box: read at enough points for a thousand
    // members)
    held_at(&solid,&tube,&path,roll,v,160_000);
}

/// **The bench's tumbling torus built by the tube road** (#880 T1f, `tumbling-torus`, tube 0.5): its
/// sheet `−`'s double curve with the end pose runs into a corner where the two stand within 1e-12
/// of one another, its zero set the very edge of where the end pose is a cover past the point's own
/// contact (no cover at all beyond: its basin merged into the own contact); the march ends there
/// (`zero_set::End::Undefined`) and the run is joined straight to the corner, every point of the
/// join within the tolerance of the end pose. Its trims on the sheet `−` run over 2.5 of a turn's
/// angle and their partners on the end pose over the rest, so each chart has its own windows. 8
/// faces, `check`, its volume the one made apart (`swept_rings`'s bench spelling, 25.2750727653)
/// within 1e-7 of itself, held to its mesh and to membership by
/// the depth. The old road used to return 25.2750392926 with part of
/// its boundary buried. The membership check now rejects this build
/// with a witness inside the sweep. Check that witness independently.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the tumbling torus built by both roads, ~120 s")]
fn the_tumbling_torus_builds_by_the_tube_road() {
    use cad_kernel::swept::tube::faces;
    let (tool,path,roll,tol) = crate::common::bench::tumbling_torus();
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    let solid = faces::solid(&tube,tol).unwrap();
    solid.check(tol).unwrap();
    let v = cad_kernel::props::volume(&solid);
    eprintln!("the tumbling torus by the tube road: {} faces, volume {v:.10}",solid.faces().len());
    assert_eq!(solid.faces().len(),8);
    assert!((v/25.2750727653-1.).abs() <= 1e-7,"the volume {v}, the one made apart 25.2750727653");
    held(&solid,&tube,&path,roll,v);
    // the boundary's points under other instants: the tube road's none; the old road's, at this
    // spelling of the motion, some, deep
    let (n,_) = covered(&solid,&tube,roll,tol);
    assert_eq!(n,0,"the tube road's boundary covered deeper than the tolerance at {n} points");
    // Exercise the contact sheets directly. Automatic selection can
    // otherwise choose the same tube we just measured.
    let entered = cad_kernel::swept::closed::ring_entered(&tool,&path,roll,tol).unwrap();
    let old = cad_kernel::swept::closed::ring_from(&tool,&path,roll,0.5/250.,tol,entered);
    let Err(cad_kernel::swept::closed::Unbuilt::Wrong {at,held:false}) = old else {
        panic!("expected the old contact sheets to miss an interior point")
    };
    let [a,b] = roll;
    let depth = (0..=4096).filter_map(|i| tube.depth_at(at,a+(b-a)*i as f64/4096.))
        .map(|v| v.0).fold(f64::INFINITY,f64::min);
    assert!(depth < -100.*tol,"the rejected point {at:?} has depth {depth}");
}

/// **How many points of a solid's boundary lie under other instants**, and the deepest: its mesh at
/// 0.003 read by the depth (the least over the roll of the distance to the posed core circle less
/// the tube, sampled at 512 instants and settled by golden section about each sampled basin), a
/// point counted where it stands deeper than the tolerance.
fn covered(solid: &cad_kernel::topo::Brep,tube: &Tube,roll: [f64;2],tol: f64) -> (usize,f64) {
    mesh_depths(solid,tube,roll,tol).into_iter().map(|(d,_)| d)
        .filter(|&d| d < -tol).fold((0,0f64),|(n,w),d| (n+1,w.min(d)))
}

/// Depth at each boundary sample and whether it lies on a shared trim.
pub(crate) fn mesh_depths(solid: &cad_kernel::topo::Brep,tube: &Tube,roll: [f64;2],tol: f64) -> Vec<(f64,bool)> {
    use cad_kernel::query::{Feature,Located,Place};
    let bar = 0.003;
    let m = cad_kernel::mesh::mesh(solid,bar,0.2).unwrap();
    let located = Located::new(solid,tol);
    let mut owner = vec![None;m.pts.len()];
    for (t,&f) in m.tris.iter().zip(&m.of) {
        for &i in t {
            let first = owner[i as usize].get_or_insert(f);
            if *first != f { *first = u32::MAX }
        }
    }
    let depth = |x| pose_depth(tube,roll,x);
    let sample = |x,f| {
        let d = depth(x);
        if d.abs() <= tol { return d }
        // An interior mesh vertex can lie between a trim and its chord,
        // on the underlying sheet but outside the actual face. Only in
        // that case, check the nearest B-rep boundary within the mesh
        // sag at the original depth tolerance. Keep shared edges as is.
        if f == u32::MAX || located.face_place(f as usize,x) != Place::Out { return d }
        let near = located.nearest_feature(x,bar).expect("mesh vertex beyond the trim by more than the sag");
        let Feature::Edge {edge,..} = near.feature else { return d };
        if !solid.faces()[f as usize].loops.iter().flatten().any(|c| c.edge.index() == edge) { return d }
        depth(near.at)
    };
    m.pts.iter().zip(owner).map(|(&x,f)| {
        let f = f.unwrap();
        (sample(x,f),f == u32::MAX)
    }).collect()
}

/// Full poses and a separate basin search, independent of the trim bounds.
fn pose_depth(tube: &Tube,[a,b]: [f64;2],x: [f64;3]) -> f64 {
    let d = |t: f64| tube.depth_at(x,t).map_or(f64::INFINITY,|r| r.0);
    let n = 512;
    let step = (b-a)/n as f64;
    let s: Vec<f64> = (0..=n).map(|i| d(a+step*i as f64)).collect();
    let mut best = f64::INFINITY;
    for i in 0..=n {
        if i > 0 && i < n && !(s[i] <= s[i-1] && s[i] <= s[i+1]) { continue }
        let (mut l,mut h) = ((a+step*i as f64-step).max(a),(a+step*i as f64+step).min(b));
        let g = 0.5*(5f64.sqrt()-1.);
        while h-l > 1e-13 { let (x1,x2) = (h-g*(h-l),l+g*(h-l)); if d(x1) < d(x2) { h = x2 } else { l = x1 } }
        best = best.min(d(0.5*(l+h))).min(s[i]);
    }
    best
}

/// **The 80° torus built by the tube road** (#880 T1f): the sheet `−`'s cuspidal edges run the whole
/// roll with no swallowtail point, each meeting the roll's ends at corners. 8 faces, `check`, its
/// volume the old road's 10.9393141414 within 1e-7 of itself (10.9393141712 read), held to its mesh
/// and to membership by the depth.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, membership read at twenty thousand points, ~30 s")]
fn the_eighty_degree_torus_builds_by_the_tube_road() {
    use cad_kernel::swept::tube::faces;
    let (tool,path,roll,tol) = tumbling(80.);
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    let solid = faces::solid(&tube,tol).unwrap();
    solid.check(tol).unwrap();
    let v = cad_kernel::props::volume(&solid);
    eprintln!("the 80° torus by the tube road: {} faces, volume {v:.10}",solid.faces().len());
    assert_eq!(solid.faces().len(),8);
    assert!((v/10.9393141414-1.).abs() <= 1e-7,"the volume {v}, the old road's 10.9393141414");
    held(&solid,&tube,&path,roll,v);
}

/// A tube road's solid held to its mesh's volume and to membership by the depth: twenty thousand
/// seeded points over its box, each read where the solid or the depth stands clear of the
/// boundary (`the_half_turn_builds_by_the_tube_road`'s reading).
fn held(solid: &cad_kernel::topo::Brep,tube: &Tube,path: &cad_kernel::trajectory::Trajectory,roll: [f64;2],v: f64) {
    held_at(solid,tube,path,roll,v,20_000)
}

/// `held` at `count` seeded points, three quarters of them read clear of the boundary and a
/// thousand of those members: a thin body fills little of its box, and is read at more.
fn held_at(solid: &cad_kernel::topo::Brep,tube: &Tube,path: &cad_kernel::trajectory::Trajectory,roll: [f64;2],v: f64,count: usize) {
    let bar = 1e-3;
    let m = cad_kernel::mesh::mesh(solid,bar,0.2).unwrap();
    let w = crate::brep::mesh_volume(&m);
    assert!((w-v).abs() <= 4.*bar*v.powf(2./3.)*6.,"the mesh's volume {w}, the solid's {v}");
    // membership by the solid and by the depth
    let body = cad_kernel::swept::member::Solid::new(solid,bar,1.).unwrap();
    let (lo,hi) = solid.bounds();
    let [a,b] = roll;
    let n = 256;
    let domain = cad_kernel::util::interval::Interval::new(a,b).unwrap();
    let depth = |x: [f64;3]| -> Option<bool> {
        let d = |t: f64| tube.depth_at(x,t).map_or(f64::INFINITY,|r| r.0);
        let samples: Vec<f64> = (0..=n).map(|i| d(a+(b-a)*i as f64/n as f64)).collect();
        let (i,&least) = samples.iter().enumerate().min_by(|p,q| p.1.total_cmp(q.1)).unwrap();
        // (settled by golden section between the samples beside the least)
        let step = (b-a)/n as f64;
        let (mut l,mut h) = ((a+step*i as f64-step).max(a),(a+step*i as f64+step).min(b));
        let g = 0.5*(5f64.sqrt()-1.);
        while h-l > 1e-12 { let (x1,x2) = (h-g*(h-l),l+g*(h-l)); if d(x1) < d(x2) { h = x2 } else { l = x1 } }
        let settled = d(0.5*(l+h)).min(least);
        let speed = path.inverse_point_speed_bound(x,domain).unwrap();
        let margin = 10.*bar;
        if settled < -margin { Some(true) } else if least-0.5*speed*step > margin { Some(false) } else { None }
    };
    let mut rng = cad_kernel::util::rng::Rng::new(880);
    let (mut read,mut members) = (0,0);
    for _ in 0..count {
        let p: [f64;3] = std::array::from_fn(|k| rng.uniform(lo[k],hi[k]));
        let Some(inside) = depth(p) else { continue };
        let s = body.signed_distance(p);
        assert_eq!(inside,s < 0.,"at {p:?}: a member by the depth {inside}, the solid's distance {s}");
        read += 1;
        if inside { members += 1 }
    }
    eprintln!("{read} of {count} points read clear of the boundary, {members} members");
    assert!(4*read >= 3*count && members >= 1_000,"{read} of {count} read, {members} members");
}

/// **The crossed reverse member, its roll's end at 5°, built by the tube road** (#880 T1f): no pinch
/// and no cuspidal edge reaching a seam; the old road misclassifies a cell and refuses it (`Wrong`).
/// No volume is known apart, so it is held to its mesh and to membership by the depth: a closed
/// solid passing `check`, of 8 faces.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, membership read at twenty thousand points, ~20 s")]
fn the_crossed_reverse_member_at_five_degrees_builds_by_the_tube_road() {
    use cad_kernel::swept::tube::faces;
    let (tool,path,_,tol) = crate::common::bench::crossed(-1.);
    let roll = [-5f64.to_radians(),5f64.to_radians()];
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    let solid = faces::solid(&tube,tol).unwrap();
    solid.check(tol).unwrap();
    let v = cad_kernel::props::volume(&solid);
    eprintln!("the crossed reverse member at 5° by the tube road: {} faces, volume {v:.10}",solid.faces().len());
    assert_eq!(solid.faces().len(),8);
    held(&solid,&tube,&path,roll,v);
}

/// **No depth decision reads the stand-in** (#880 T1f, `Tube::net_point`, `Pinch::deep`): inside
/// the pinch's rim a sheet's net is fitted through a made-up surface where `|(A, B)|` is under
/// `ρ₀/2`, smooth through the pinch, and the tracer's metric is read off it there; what the depth
/// decides is read off the sheet itself. On each crossed member's sheets, at places of the collar
/// inside the rim: deep in the hole the sheet has no side and no reading (`Tube::side`,
/// `Depth::reading`, the field's least: none — the collar's); between there and the rim the
/// stand-in is the sheet to the bit, and the reading's point is the sheet's own. The faces' side:
/// no point of either member's mesh lies under another instant (`crossed_held`'s `covered`), as
/// the stand-in's would, inside the tube at its own instant by `r (1 − |(A, B)|/h)`.
#[test]
fn no_depth_decision_reads_the_stand_in() {
    use cad_kernel::swept::tube::Depth;
    use cad_kernel::zero_set::Field;
    for observer in [1.,-1.] {
        let (tool,path,roll,tol) = crate::common::bench::crossed(observer);
        let ring = Ring::read(&tool).unwrap();
        let tube = Tube::pinched(&ring,&path,roll,tol,0.25*ring.thickness).unwrap();
        let pinch = tube.pinch.as_ref().expect("a pinch");
        let (mut deep,mut rimmed) = (0,0);
        for i in 0..48 {
            let psi = TAU*i as f64/48.;
            for f in [0.1,0.3,0.45,0.55,0.7,0.9] {
                for side in [1.,-1.] {
                    let uv = pinch.collar.place(psi,side*f*pinch.rho).unwrap();
                    let field = Depth {tube:&tube,chart:Chart::Sheet(side),within:tol,holes:&[]};
                    if pinch.deep(uv) {
                        deep += 1;
                        assert!(tube.side(Chart::Sheet(side),uv).is_none(),"a side deep in the hole at ψ {psi}, {f} ρ₀");
                        assert!(field.reading(uv).is_none() && field.least(uv).is_none(),"a reading deep in the hole at ψ {psi}, {f} ρ₀");
                    } else {
                        rimmed += 1;
                        let own = tube.point(side,uv[0],uv[1]).unwrap().x;
                        assert_eq!(tube.net_point(side,uv[0],uv[1]).unwrap(),own,"the stand-in off the sheet at ψ {psi}, {f} ρ₀");
                        if let Some((p,_)) = field.reading(uv) { assert_eq!(p.x,own,"a reading off the sheet at ψ {psi}, {f} ρ₀") }
                    }
                }
            }
        }
        assert!(deep > 0 && rimmed > 0,"deep {deep}, inside the rim {rimmed}");
    }
}

/// **The collar charts the pinch of each crossed member** (#880 T1f, `Tube::pinched`,
/// `Chart::Collar`): where an instant touches a meridian whole the core circle's sweep is singular
/// and the collar `(ψ, ρ)` charts both sheets about it. `ρ₀` by its rule — half the least of the
/// collar's reach (the terms' scale halved until its rim is read whole) and the `|ρ|` of the
/// swallowtail points on the collar's own cuspidal edges inside it: forward the reach 0.1742 holds
/// the two at `ρ` 0.0710 and 0.087, so `ρ₀` 0.0355; reverse the reach 0.1091 holds none, so
/// 0.0545. The collar is the sheets: at its rims each of its points is the sheet's point at its
/// place (`ρ > 0` the sheet `+`), its side the sheet's `J` in sign; and its depth's zero set is
/// what the old road's collar reading measured, trims crossing it rim to rim at `ψ` 175.5° and
/// 337.9° reverse (175.333° and 337.210° on the meridian) and at 72.83° forward (72.883°), each
/// with its covering instant past its own on the strip's side. And the sheets read up to the
/// hole's rim: their depth stops there, their runs ending on it where the collar's begin (reverse,
/// own instants 0.867 and 0.970 on both).
#[test]
fn the_collar_charts_the_crossed_members_pinch() {
    use cad_kernel::swept::tube::seams;
    for (observer,rho0,psis) in [(1.,0.0355,vec![72.83]),(-1.,0.0545,vec![175.5,337.9])] {
        let (tool,path,roll,tol) = crate::common::bench::crossed(observer);
        let ring = Ring::read(&tool).unwrap();
        let feature = 0.25*ring.thickness;
        let tube = Tube::pinched(&ring,&path,roll,tol,feature).unwrap();
        let pinch = tube.pinch.as_ref().expect("a pinch");
        eprintln!("observer {observer}: ρ₀ {}, at {:?}",pinch.rho,pinch.collar.at);
        assert!((pinch.rho-rho0).abs() < 1e-3*rho0.max(0.05),"ρ₀ {} against {rho0}",pinch.rho);
        // the collar is the sheets at its rims, and its side is their J in sign
        for i in 0..24 {
            let psi = TAU*i as f64/24.;
            for side in [1.,-1.] {
                let rho = side*pinch.rho;
                let p = tube.at(Chart::Collar,[psi,rho]).unwrap();
                let [th,t] = pinch.rim(side,psi).unwrap();
                let q = tube.point(side,th,t).unwrap();
                assert!(cad_kernel::util::space::distance(p.x,q.x) < 1e-12,"the collar off the sheet {side} at ψ {psi}");
                let (j,s) = (tube.jacobian(side,th,t).unwrap(),tube.side(Chart::Collar,[psi,rho]).unwrap());
                assert!(j.abs() < 1e-6 || (j > 0.) == (s > 0.),"the collar's side {s} against J {j} at ψ {psi}, ρ {rho}");
            }
        }
        // the collar's trims, rim to rim
        let (folds,_) = edges(&tube,Chart::Collar,tol,feature).unwrap();
        let lines: Vec<Vec<[f64;2]>> = folds.into_iter().map(|p| p.uv).collect();
        let (pieces,_,_) = seams(&tube,Chart::Collar,&lines,&[],&[],tol,feature).unwrap();
        for &want in &psis {
            let p = pieces.iter().find(|p| (p.uv[0][0].to_degrees()-want).abs() < 1.).unwrap_or_else(|| panic!("no trim at ψ {want}°"));
            let n = p.uv.len();
            assert_eq!(p.uv[0][1].abs(),pinch.rho);
            assert_eq!(p.uv[n-1][1].abs(),pinch.rho);
            assert!(p.uv[0][1]*p.uv[n-1][1] < 0.,"a trim at ψ {want}° not across the collar");
        }
    }
}

/// **The crossed reverse's sheet `−` holds a closed cuspidal edge folded beside its fold loop**
/// (#880 T1f): beside the near-pinch at `(θ, t)` (1.076, 0.461) the spine doubles back, and a lobe
/// of the sheet where `J` stands below nought (θ 1.02 to 1.44, t 0.16 to 0.44) lies within 2e-3 to
/// 5e-2 of the fold loop through `(0.535, 0.873)` in space, under the feature: the search answered
/// its cells beside that loop and never traced it, and the double curve ending on it at its two
/// swallowtail points ran to `Undefined` ends with no event there. Now both closed edges are traced
/// (`zero_set`'s beside reads the sign), and the lobe's two swallowtail points are where the
/// double curve's runs end, (1.0201, 0.3481) and (1.4383, 0.1616).
#[test]
fn the_crossed_reverse_sheets_lobe_beside_its_fold_loop_is_traced() {
    let (tool,path,roll,tol) = crate::common::bench::crossed(-1.);
    let ring = Ring::read(&tool).unwrap();
    let feature = 0.25*ring.thickness;
    let tube = Tube::pinched(&ring,&path,roll,tol,feature).unwrap();
    let (folds,_) = edges(&tube,Chart::Sheet(-1.),tol,feature).unwrap();
    let closed: Vec<_> = folds.iter().filter(|p| p.closed()).collect();
    assert_eq!(closed.len(),2,"two closed cuspidal edges: {:?}",folds.iter().map(|p| (p.ends,p.uv[0])).collect::<Vec<_>>());
    let lobe = closed.iter().find(|p| p.uv.iter().all(|q| q[1] < 0.47)).expect("the lobe below the near-pinch");
    let tails = swallowtails(&tube,-1.,&lobe.uv);
    assert_eq!(tails.len(),2,"the lobe's swallowtail points {tails:?}");
    for want in [[1.0201,0.3481],[1.4383,0.1616]] {
        assert!(tails.iter().any(|q| (q[0]-want[0]).abs() < 1e-3 && (q[1]-want[1]).abs() < 1e-3),"no swallowtail point at {want:?}: {tails:?}");
    }
}

/// **A crossed member built by the tube road, held** (#880 T1f): the bench's exact call
/// (`closed::ring` over the bench's roll, its bar the tube's 250th and its tolerance the 50 000th,
/// which the old road's refusal at the pinch sends to the tube road), `check`, its volume within
/// 1e-5 of the peer kernel cadrs's (`want`), held to its mesh and to membership by the depth, none
/// of its mesh's points covered, its boundary audited by the depth (`audited`), no misfit at the
/// size's tolerance; and built again with the observer's origin moved by one ulp
/// and by 1e-6, each to the same volume within 1e-5. The faces' count and the volume returned.
fn crossed_held(observer: f64,want: f64) -> (usize,f64) {
    let build = |moved: &dyn Fn(f64) -> f64| {
        let (tool,path,roll,tol) = crate::common::bench::crossed_moved(observer,|o| o.map(moved));
        let solid = cad_kernel::sweeps::ring(&tool,&path,roll,0.22/250.,tol).unwrap();
        solid.check(tol).unwrap();
        (cad_kernel::props::volume(&solid),solid,tool,path,roll,tol)
    };
    let clock = std::time::Instant::now();
    let (v,solid,tool,path,roll,tol) = build(&|x| x);
    eprintln!("the crossed member {observer:+}: {} faces, volume {v:.10} (cadrs {want}) in {:?}",solid.faces().len(),clock.elapsed());
    assert!((v/want-1.).abs() <= 1e-5,"the volume {v}, cadrs's {want}");
    let (lo,hi) = solid.bounds();
    let size = (0..3).map(|k| (hi[k]-lo[k]).powi(2)).sum::<f64>().sqrt();
    let misfits = solid.misfits(cad_kernel::geom::tolerance(size));
    assert!(misfits.is_empty(),"misfits: {misfits:?}");
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::pinched(&ring,&path,roll,tol,0.25*ring.thickness).unwrap();
    held(&solid,&tube,&path,roll,v);
    let (n,worst) = covered(&solid,&tube,roll,tol);
    assert_eq!(n,0,"the boundary covered deeper than the tolerance at {n} points, the deepest {worst:e}");
    for delta in [2e-5,2.*tol] { audited(&solid,&tube,roll,delta,tol) }
    for (what,moved) in [("one ulp",&(|x: f64| x.next_up()) as &dyn Fn(f64) -> f64),("1e-6",&|x: f64| x+1e-6)] {
        let (w,..) = build(moved);
        eprintln!("  the observer's origin moved by {what}: volume {w:.10}");
        assert!((w/v-1.).abs() <= 1e-5,"moved by {what}: the volume {w} against {v}");
    }
    (solid.faces().len(),v)
}

/// **A solid's boundary audited by the depth alone** (#880 T1f): each point of its mesh at 1e-3
/// stepped `delta` out along its face's normal (its mesh's way out) stands outside the sweep by the depth, stepped
/// in, inside — read where the step stays clear of every other face, the point farther than
/// `8 delta` from its face's edges. A region of a chart kept though another instant covers it,
/// or a face missing over a region kept beside it, reads apart here; a mesh's membership
/// (`member::Solid`, its sag the bar's) cannot read a step below its bar, and read the crossed
/// forward member's boundary apart at 2e-5 where it was right.
fn audited(solid: &cad_kernel::topo::Brep,tube: &Tube,[a,b]: [f64;2],delta: f64,tol: f64) {
    use cad_kernel::util::space::{add,cross,dot,norm,scale,sub};
    let m = cad_kernel::mesh::mesh(solid,1e-3,0.2).unwrap();
    let mut normal = vec![[0f64;3];m.pts.len()];
    let mut face = vec![u32::MAX;m.pts.len()];
    // (each face's own edges: its triangles' sides used once among them)
    let mut sides: std::collections::BTreeMap<(u32,u32,u32),usize> = std::collections::BTreeMap::new();
    for (t,&f) in m.tris.iter().zip(&m.of) {
        let [p,q,r] = t.map(|i| m.pts[i as usize]);
        let n = cross(sub(q,p),sub(r,p));
        for &i in t { for k in 0..3 { normal[i as usize][k] += n[k] } face[i as usize] = f }
        for (i,j) in [(t[0],t[1]),(t[1],t[2]),(t[2],t[0])] { *sides.entry((f,i.min(j),i.max(j))).or_insert(0) += 1 }
    }
    let edges: Vec<([f64;3],[f64;3])> = sides.iter().filter(|(_,&n)| n == 1).map(|(&(_,i,j),_)| (m.pts[i as usize],m.pts[j as usize])).collect();
    let clear = |x: [f64;3]| edges.iter().all(|&(p,q)| {
        let d = sub(q,p);
        let s = (dot(sub(x,p),d)/dot(d,d)).clamp(0.,1.);
        norm(sub(x,add(p,scale(d,s)))) > 8.*delta
    });
    let depth = |x| pose_depth(tube,[a,b],x);
    let (mut read,mut turned,mut apart) = (0,0,Vec::new());
    for (i,&x) in m.pts.iter().enumerate() {
        let l = norm(normal[i]);
        if !(l > 0.) || !clear(x) { continue }
        // (the face's own normal at the point, out of the solid: a mesh's turns sharply beside a
        // swallowtail point, where the sheet's fold bends it at the scale of the step)
        // (where the surface's inverse stands back at the point within the tolerance: a net over a
        // window holding the pinch's hole folds over it, and its inverse can land on the other leaf)
        let f = &solid.faces()[face[i] as usize];
        let uv = f.surface.inverse(x);
        let Some(n) = f.surface.normal(uv) else { continue };
        if !(norm(sub(f.surface.point(uv),x)) <= tol) { continue }
        let n = scale(n,if f.reversed { -1. } else { 1. });
        if !(dot(n,normal[i]) > 0.) { turned += 1; continue }
        for sign in [1.,-1.] {
            let d = depth(add(x,scale(n,sign*delta)));
            read += 1;
            if !(sign*d > 0.) { apart.push((face[i],x,sign,d)) }
        }
    }
    eprintln!("  the boundary audited at {delta:e}: {read} steps read of {} points, {turned} turned from the mesh, {} apart",m.pts.len(),apart.len());
    assert!(read >= m.pts.len() && 100*turned <= m.pts.len() && apart.is_empty(),"at {delta:e}, {read} read, apart (face, point, way, depth): {:?}",&apart[..apart.len().min(8)]);
}

/// **The crossed forward member built by the tube road** (#880 T1f): its pinch charted by the
/// collar at `(t*, θ*)` (1.3264, 5.9712), sheet `−`'s two double curves with itself ending at
/// swallowtail points. 14 faces, volume 16.6109997932 against cadrs's 16.6109997999 — once its
/// flux was read cut at each pcurve's crossings of its graded net's knot lines (`props`; read
/// whole, 16.6116290673, the face holding the pinch's hole 6.6e-4 off). About 15 s a build.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the crossed forward built three times, ~2 min")]
fn the_crossed_forward_member_builds_by_the_tube_road() {
    let (faces,v) = crossed_held(1.,16.610999799920087);
    assert_eq!(faces,14);
    assert!((v-16.6109997932).abs() <= 1e-9,"the volume {v}, pinned 16.6109997932");
}

/// **The crossed reverse member built by the tube road** (#880 T1f): its pinch charted by the
/// collar, the closed cuspidal edge beside its fold loop traced (the lobe below the near-pinch), the
/// double curves ending at its swallowtail points joined there. The
/// aligned fit gives volume 13.7898473096 against cadrs's 13.7898472784.
/// The original fit is pinned separately. Built again with the observer's
/// origin one ulp off, its trim against the end pose ran on to the rim beside the corner where it
/// had stopped at the cuspidal edge (a rounding's), and fitted only to 1.2e-5: such a run's end is
/// the corner, its tail the straight join.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the crossed reverse built three times, ~4 min")]
fn the_crossed_reverse_member_builds_by_the_tube_road() {
    let (faces,v) = crossed_held(-1.,13.789847278416222);
    assert_eq!(faces,15);
    assert!((v-13.7898473096).abs() <= 1e-9,"the volume {v}, pinned 13.7898473096");
}

/// **The crossed members combine** (#1013): brep-bench's union, difference and intersection of the
/// crossed tumbling tori, each member built as the bench's runner builds it (`closed::ring`, its
/// bar the tube's 250th and its tolerance the 50 000th) and combined at that tolerance
/// (`boolean::combined`, as the runner asks). Each result `check`s, its mesh at the bench's bar holds
/// its volume within a thousandth and closes — every side used once each way, no triangle drawn
/// twice, no facet off the surface by more than the bar (the union's face on the reverse member's
/// sheet `−` once folded its triangulation on itself, 1124 triangles drawn again and 70 sides
/// unmatched: a boundary chord whose side in the face's parameters twists past the bar, refined
/// against until a middle rounded onto the side; `mesh::mesh_with` now halves such a chord) — and
/// the three agree with the members' volumes:
/// `|A ∪ B| + |A ∩ B| = |A| + |B|` and `|A − B| = |A| − |A ∩ B|` to 1e-7, the union's volume
/// 25.7842683 to 1e-6. Refused before #1013's rules: a march round a swallowtail beside a cap's
/// torus lapped for 780 s; the sheets' touch at the shared pose settled twice, 8.4e-6 apart, and a
/// fourth branch stopped 4.8e-3 short of the touch the others leave; a meeting carried across B's
/// sheet's fold beside its near-singular point, fitted 7e-4 off it; a rim's gap stated smaller
/// than it stands. In 0.38.3 a projection near a fold jumped from one
/// branch to the next, doubling a cut back over itself. Check the
/// intersection against the last working release as well as the identities.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, two crossed members and their three Booleans, ~4 min")]
fn the_crossed_members_combine() {
    let ctx = cad_kernel::Context::new();
    ctx.run(crossed_booleans);
    assert!(ctx.counts().continuation()[2] > 0);
}

#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, crossed Booleans with certified continuation")]
fn certified_crossed_members_combine() {
    let ctx = cad_kernel::Context::new().certifying_intersections(true);
    ctx.run(crossed_booleans);
    let [attempts,steps,handoffs] = ctx.counts().continuation();
    let [trials,long,projected] = ctx.counts().continuation_work();
    assert!(trials >= long && long > 0 && projected > 0);
    assert!(steps > handoffs && handoffs >= long);
    assert!(attempts >= steps+projected+(trials-long));
}

fn crossed_booleans() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::props::volume;
    let member = |observer: f64| {
        let (tool,path,roll,tol) = crate::common::bench::crossed(observer);
        (cad_kernel::sweeps::ring(&tool,&path,roll,0.22/250.,tol).unwrap(),tol)
    };
    let ((a,tol),(b,_)) = (member(1.),member(-1.));
    // Pin the public path as well as the isolated sheet fitter. All
    // faces sharing either large net must see the compact fit.
    let largest = b.faces().iter().filter_map(|f| match &f.surface {
        cad_kernel::geom::Surface::BSpline(_,n) => Some(n.poles.len()*n.poles[0].len()),
        _ => None,
    }).max().unwrap();
    assert!(largest < 120_000,"unexpected dense sheet with {largest} poles");
    let (va,vb) = (volume(&a),volume(&b));
    // The individual sweep tests pin each member's volume. Here always
    // exercise the arrangement, even when a trim changes the last digits.
    let mut v = [0.;3];
    for (k,op) in [Op::Union,Op::Cut,Op::Common].into_iter().enumerate() {
        let clock = std::time::Instant::now();
        let s = combined(&a,&b,op,tol).unwrap_or_else(|e| panic!("{op:?}: {e:?}"));
        v[k] = volume(&s);
        eprintln!("{op:?}: {} faces, volume {:.10} in {:?}",s.faces().len(),v[k],clock.elapsed());
        s.check(tol).unwrap_or_else(|e| panic!("{op:?}: {e:?}"));
        let bar = (1e-4*s.size()).min(1e-3);
        let m = cad_kernel::mesh::mesh(&s,bar,0.1).unwrap();
        let mv: f64 = m.tris.iter().map(|t| { let [p,q,r] = t.map(|i| m.pts[i as usize]);
            (p[0]*(q[1]*r[2]-q[2]*r[1])+p[1]*(q[2]*r[0]-q[0]*r[2])+p[2]*(q[0]*r[1]-q[1]*r[0]))/6. }).sum();
        assert!((mv/v[k]-1.).abs() <= 1e-3,"{op:?}: its mesh's volume {mv} against {}",v[k]);
        let open = crate::brep::open_sides(&m);
        let mut drawn: std::collections::BTreeSet<[u32;3]> = std::collections::BTreeSet::new();
        let again = m.tris.iter().filter(|t| { let mut c = **t; c.sort(); !drawn.insert(c) }).count();
        eprintln!("{op:?}: its mesh {} triangles, sag {:e} at the bar {bar:e}, {open} sides open, {again} drawn again",m.tris.len(),m.sag);
        assert!(open == 0 && again == 0,"{op:?}: its mesh is not closed: {open} sides not used once each way, {again} triangles drawn again");
        assert!(m.sag <= bar,"{op:?}: its mesh stands {:e} off its surface, past the bar {bar:e}",m.sag);
    }
    let [u,d,i] = v;
    assert!((i-4.6165787293).abs() <= 1e-6,"the intersection's volume {i}");
    assert!((u+i-va-vb).abs() <= 1e-7,"|A ∪ B| + |A ∩ B| − |A| − |B| = {:e}",u+i-va-vb);
    assert!((d-va+i).abs() <= 1e-7,"|A − B| − |A| + |A ∩ B| = {:e}",d-va+i);
    assert!((u-25.7842683).abs() <= 1e-6,"the union's volume {u}");
}

/// **The band charts the crossed reverse member's near miss of a whole-touch** (#880 T1f,
/// `tube::band`): beside its pinch the reverse member all but touches a meridian whole a second
/// time — `|(A, B)|` 3.05e-4 of the terms' scale at its least, `(θ, t)` (1.0725, 0.4627), the turn
/// of the sheets' normal 5.4e-4 wide there — and the band is found there and nowhere else (the
/// forward member has none). Its chart is the sheets' own map read over `(τ, η)`: its place reads
/// back (`chart_of`), its point is the sheet's at the place, its rates the chain rule's (held to
/// differences), its side the sheet's `J`; its seam holds the least, its rectangle stays inside the
/// roll; and each sheet over the whole chart is fitted quintic to a tenth of the tolerance within
/// 257 × 129 poles — where the window's net graded in `(θ, t)` asks 944 × 849.
#[test]
fn the_band_charts_the_crossed_reverse_members_near_miss() {
    let (tool,path,roll,tol) = crate::common::bench::crossed(1.);
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::pinched(&ring,&path,roll,tol,0.25*ring.thickness).unwrap();
    assert!(tube.bands().unwrap().is_empty(),"the forward member all but touches no meridian");
    let (tool,path,roll,tol) = crate::common::bench::crossed(-1.);
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::pinched(&ring,&path,roll,tol,0.25*ring.thickness).unwrap();
    let bands = tube.bands().unwrap();
    assert_eq!(bands.len(),1,"one near miss: {bands:?}");
    let band = &bands[0];
    eprintln!("the band at {:?}: least {:e}, turn {:e}, τ ±{}, η {:?}",band.at,band.least,band.w,band.tau,band.eta);
    assert!((band.at[0]-1.0725).abs() < 1e-3 && (band.at[1]-0.4627).abs() < 1e-3,"the least at {:?}",band.at);
    assert!((band.least/3.05e-4-1.).abs() < 0.02,"the least {}",band.least);
    assert!((band.w/5.43e-4-1.).abs() < 0.02,"the turn's width {}",band.w);
    assert!(band.seam(band.chart_of(band.at)) < 0.,"the seam holds the least");
    let [[t0,t1],[e0,e1]] = band.rect();
    assert!(e0 < band.eta[0] && band.eta[1] < e1 && t1 > band.tau);
    for i in 0..=8 { for j in 0..=8 {
        let q = [t0+(t1-t0)*i as f64/8.,e0+(e1-e0)*j as f64/8.];
        let p = band.place(q);
        assert!(p[1] > roll[0] && p[1] < roll[1],"the chart inside the roll at {q:?}");
        let back = band.chart_of(p);
        assert!((back[0]-q[0]).abs() < 1e-11 && (back[1]-q[1]).abs() < 1e-11,"{q:?} read back as {back:?}");
        for side in [1.,-1.] {
            let x = tube.band_at(band,side,q).unwrap();
            assert_eq!(x.x,tube.point(side,p[0],p[1]).unwrap().x);
            let h = 1e-6;
            let d = |k: usize| { let (mut a,mut b) = (q,q); a[k] += h; b[k] -= h;
                let (pa,pb) = (tube.band_at(band,side,a).unwrap().x,tube.band_at(band,side,b).unwrap().x);
                std::array::from_fn::<f64,3,_>(|c| (pa[c]-pb[c])/(2.*h)) };
            for (k,rate) in [x.x_th,x.x_t].into_iter().enumerate() {
                let fd = d(k);
                let scale = rate.iter().map(|v| v.abs()).fold(1.,f64::max);
                assert!((0..3).all(|c| (rate[c]-fd[c]).abs() < 1e-5*scale),"side {side} at {q:?}: the rate {k} {rate:?} against {fd:?}");
            }
            assert_eq!(tube.band_side(band,side,q),tube.jacobian(side,p[0],p[1]));
        }
    } }
    for side in [1.,-1.] {
        let f = |u: f64,v: f64| tube.band_at(band,side,[t0+(t1-t0)*u,e0+(e1-e0)*v]).map_or([f64::NAN;3],|p| p.x);
        let (net,err) = cad_kernel::nurbs::fit_net(&f,5,5,16,16,0.1*tol).expect("the band's net");
        eprintln!("the sheet {side} over the band: {} × {} poles, to {err:e}",net.poles.len(),net.poles[0].len());
        assert!(net.poles.len() <= 257 && net.poles[0].len() <= 129,"the band's net {} × {}",net.poles.len(),net.poles[0].len());
    }
}

/// **The band's seam is the sheets' hole** (#880 T1f, `Tube::banded`; not yet the road's): on the
/// crossed reverse member each sheet's hole is the pinch's rim and the band's seam (`Tube::hole`,
/// `hole_side` nought along each); deep inside the seam no sheet is read (`Tube::side`), and its
/// stand-in fills it for the nets (`Tube::net_point`), the very sheet on the seam and beyond. A window
/// holding the band is fitted, its stand-in held to the bar inside the seam as the sheet outside, in
/// at most 400 × 320 poles where the window graded in `(θ, t)` asked 942 × 853; and the sheet `−`'s
/// depth is traced up to the seam — none of its seams deep inside, some ending on it, where the
/// boundary runs on into the band.
#[test]
fn the_bands_seam_is_the_sheets_hole() {
    use cad_kernel::swept::tube::{seams,faces::sheet_net};
    let (tool,path,roll,tol) = crate::common::bench::crossed(-1.);
    let ring = Ring::read(&tool).unwrap();
    let feature = 0.25*ring.thickness;
    let tube = Tube::banded(&ring,&path,roll,tol,feature).unwrap();
    assert_eq!(tube.bands.len(),1);
    let band = &tube.bands[0];
    for side in [1.,-1.] {
        let rims = tube.hole(Chart::Sheet(side)).unwrap();
        assert_eq!(rims.len(),2,"the pinch's rim and the band's seam");
        for q in &rims[1] { assert!(tube.hole_side(Chart::Sheet(side),1,*q).abs() < 1e-9,"the seam's rim off it at {q:?}") }
        // deep inside no sheet is read, and the stand-in is the sheet on the seam and beyond
        assert!(tube.side(Chart::Sheet(side),band.at).is_none(),"the sheet read deep in the band");
        for i in 0..64 {
            let q = band.seam_at(i as f64/64.);
            for k in [1.,1.1] {
                let p = band.place([q[0]*k,q[1]]);
                let (a,b) = (tube.net_point(side,p[0],p[1]).unwrap(),tube.point(side,p[0],p[1]).unwrap().x);
                assert!(cad_kernel::util::space::distance(a,b) < 1e-13,"the stand-in off the sheet {side} at {p:?}");
            }
        }
    }
    // the window holding the band, fitted with the stand-in held inside the seam
    let (w0,w1) = (5.507489549754588,10.570919415858736);
    let clock = std::time::Instant::now();
    let net = sheet_net(&tube,-1.,(w0,w1),0.1*tol,&[]).unwrap();
    eprintln!("the sheet − over its window: {} × {} poles in {:?}",net.poles.len(),net.poles[0].len(),clock.elapsed());
    assert!(net.poles.len() <= 400 && net.poles[0].len() <= 320,"{} × {}",net.poles.len(),net.poles[0].len());
    let mut inside = 0;
    for i in 0..200 { for j in 0..200 {
        let (u,v) = ((i as f64+0.5)/200.,(j as f64+0.5)/200.);
        let (th,t) = (w0+(w1-w0)*u,roll[0]+(roll[1]-roll[0])*v);
        if tube.band_holding([th,t]).is_none() { continue }
        inside += 1;
        let d = cad_kernel::util::space::distance(net.point(u,v),tube.net_point(-1.,th,t).unwrap());
        assert!(d < 5.*0.1*tol,"the net off the stand-in by {d:e} at {:?}",[th,t]);
    } }
    assert!(inside > 100,"the seam holds {inside} samples");
    // the sheet −'s depth traced up to the seam
    let (folds,_) = edges(&tube,Chart::Sheet(-1.),tol,feature).unwrap();
    let lines: Vec<Vec<[f64;2]>> = folds.into_iter().map(|p| p.uv).collect();
    let tails: Vec<[f64;2]> = lines.iter().flat_map(|f| swallowtails(&tube,-1.,f)).collect();
    let deep = |q: &[f64;2]| tube.band_holding(*q).is_some_and(|(b,x)| b.deep(x));
    assert!(!lines.iter().flatten().any(deep),"a fold deep in the band");
    let (pieces,_,_) = seams(&tube,Chart::Sheet(-1.),&lines,&tails,&[],tol,feature).unwrap();
    assert!(!pieces.iter().flat_map(|p| p.uv.iter()).any(deep),"a seam deep in the band");
    let on = pieces.iter().flat_map(|p| [p.uv[0],p.uv[p.uv.len()-1]]).filter(|q| tube.hole_side(Chart::Sheet(-1.),1,*q).abs() < 1e-6).count();
    eprintln!("the sheet −: {} seams, {on} ends on the band's seam",pieces.len());
    assert!(on > 0,"no seam ends on the band's seam");
}

/// **The band's chart traced** (#880 T1f, `Chart::Band`; not yet the road's): on the crossed reverse
/// member each sheet read over the band — inside its seam alone, the seam its inner edge — has its
/// cuspidal edges and depth traced as any chart's, the search settling every cell (in a second or
/// so: read a layer past the seam, or with its depth bounded over cells wider than one of `τ`, it
/// halved cells to 2⁻¹⁷ without end, or cleared the whole chart at once). The sheet `+` has two folds
/// there and no seam; the sheet `−` two folds, two swallowtail points and four seams, each from the
/// seam to a swallowtail point's disc, two at each — its disc half as wide on a band's chart
/// (`tube::disc`), the seam grazing the band's seam at (6.92, 0.27) is reached from the point at
/// (6.61, 0.027), where the wider disc swallowed it — and of the sheet `−`'s own seams that end on
/// the band's, at least two end where one of the band's does, to 1e-12 in space: the one crossing
/// read from both charts. (Not yet: the band's at the seam's tip, where the sheet folds back at once.)
#[test]
fn the_bands_chart_is_traced() {
    use cad_kernel::swept::tube::{seams,swallowtails_on};
    let (tool,path,roll,tol) = crate::common::bench::crossed(-1.);
    let ring = Ring::read(&tool).unwrap();
    let feature = 0.25*ring.thickness;
    let tube = Tube::banded(&ring,&path,roll,tol,feature).unwrap();
    let band = &tube.bands[0];
    let mut traced = Vec::new();
    for (side,want) in [(1.,0),(-1.,4)] {
        let chart = Chart::Band(0,side);
        let (folds,_) = edges(&tube,chart,tol,feature).unwrap();
        let lines: Vec<Vec<[f64;2]>> = folds.into_iter().map(|p| p.uv).collect();
        assert_eq!(lines.len(),2,"the sheet {side}'s folds over the band");
        let tails: Vec<[f64;2]> = lines.iter().flat_map(|f| swallowtails_on(&tube,chart,f)).collect();
        let clock = std::time::Instant::now();
        let (pieces,searches,_) = seams(&tube,chart,&lines,&tails,&[],tol,feature).unwrap();
        eprintln!("the sheet {side} over the band: {} swallowtail points, {} seams in {:?}",tails.len(),pieces.len(),clock.elapsed());
        assert!(searches.iter().all(|s| s.unresolved.is_empty()),"the band's search left cells unsettled");
        assert_eq!(pieces.len(),want,"the sheet {side}'s seams over the band");
        assert!(pieces.iter().all(|p| p.uv.iter().all(|q| !band.beyond(*q))),"a seam read beyond the band's seam");
        traced.push(pieces);
    }
    // the sheet −'s crossings of the seam, read from the sheet and from the band
    let band_ends: Vec<[f64;3]> = traced[1].iter().flat_map(|p| [p.uv[0],p.uv[p.uv.len()-1]]).filter(|q| band.seam(*q).abs() < 1e-9)
        .map(|q| tube.at(Chart::Band(0,-1.),q).unwrap().x).collect();
    let (folds,_) = edges(&tube,Chart::Sheet(-1.),tol,feature).unwrap();
    let lines: Vec<Vec<[f64;2]>> = folds.into_iter().map(|p| p.uv).collect();
    let tails: Vec<[f64;2]> = lines.iter().flat_map(|f| swallowtails(&tube,-1.,f)).collect();
    let (pieces,_,_) = seams(&tube,Chart::Sheet(-1.),&lines,&tails,&[],tol,feature).unwrap();
    let shared = pieces.iter().flat_map(|p| [p.uv[0],p.uv[p.uv.len()-1]]).filter(|q| tube.hole_side(Chart::Sheet(-1.),1,*q).abs() < 1e-9)
        .filter(|q| { let x = tube.point(-1.,q[0],q[1]).unwrap().x; band_ends.iter().any(|y| cad_kernel::util::space::distance(x,*y) < 1e-12) }).count();
    eprintln!("the sheet −'s crossings of the seam read from both charts: {shared}");
    assert!(shared >= 2,"{shared} crossings read from both charts");
}

/// **A sheet's nets stretched across a near miss's line** (`Band::stretch`, `Tube::stretched`): the
/// map from a net's parameters to the sheet's place moves a point across the line from `x′` to
/// `x′ + β (w sinh(x′/λ) − x′)`, `w sinh(X/λ) = X` at the reach `X`, `β` a smooth bump — a smooth map
/// of the plane onto itself, the identity outside the band. On a straight band as the crossed
/// reverse member's (its turn 5.4e-4 wide, its reach 0.28): `unstretch` undoes `stretch` to the
/// rounding over a grid holding the band and beyond; the stretch rises across the line at every
/// `η`, within the band and past its ends; it is the identity beyond the reach and past the ends'
/// room; and about the line it reads the turn's width `w` stretched to `λ` (`w sinh(x′/λ)`).
#[test]
fn a_bands_stretch_is_a_smooth_map_of_the_plane_onto_itself() {
    use cad_kernel::swept::tube::band::Band;
    let (at,ex,w,reach,eta) = ([1.07,0.46],[0.8,0.6],5.4e-4,0.28,[-0.35,0.47]);
    let b = Band::straight(at,ex,w,reach,eta);
    let ey = [-ex[1],ex[0]];
    let place = |x: f64,e: f64| [at[0]+x*ex[0]+e*ey[0],at[1]+x*ex[1]+e*ey[1]];
    let across = |p: [f64;2]| (p[0]-at[0])*ex[0]+(p[1]-at[1])*ex[1];
    let mut worst = 0f64;
    for i in 0..=60 {
        for j in 0..=60 {
            let p = place(-0.4+0.8*i as f64/60.,-0.5+1.1*j as f64/60.);
            let q = b.unstretch(b.stretch(p));
            worst = worst.max((q[0]-p[0]).hypot(q[1]-p[1]));
        }
    }
    assert!(worst <= 1e-12,"unstretch undoes stretch to {worst:e}");
    for e in [-0.44,-0.35,0.,0.3,0.47,0.52] {
        let mut last = f64::NEG_INFINITY;
        for k in 0..=4000 {
            let x = across(b.stretch(place(-0.35+0.7*k as f64/4000.,e)));
            assert!(x > last,"at η {e} the stretch turns back at {k}: {x} after {last}");
            last = x;
        }
    }
    let room = 0.125*(eta[1]-eta[0]);
    for p in [place(0.29,0.),place(-0.3,0.2),place(0.1,eta[0]-room-1e-3),place(0.,eta[1]+room+1e-3)] {
        assert_eq!(b.stretch(p),p,"moved outside the band");
    }
    let l = reach/(reach/w).asinh();
    for x1 in [0.,0.2*l,l,3.*l] {
        let x = across(b.stretch(place(x1,0.1)));
        assert!((x-w*(x1/l).sinh()).abs() <= 1e-12*reach,"at x′ {x1}: {x}, w sinh(x′/λ) {}",w*(x1/l).sinh());
    }
}

/// Check between fitting sites against the differential offset S ± r N,
/// independently of the body-frame contact evaluator. Include a thin
/// section, an oblique observer and a trial with a tilted source axis.
#[test]
fn regular_torus_nets_follow_both_normal_branches() {
    use cad_kernel::swept::tube::faces::sheet_net;
    use cad_kernel::trajectory::Trajectory;
    use cad_kernel::util::space::distance;
    let mut tilted = tumbling(50.);
    let Trajectory::Relative {source,..} = &mut tilted.1 else { unreachable!() };
    let Trajectory::Twist(turn) = source.as_mut() else { unreachable!() };
    turn.axis = [0.,0.6,0.8];
    for (tool,path,roll,tol) in [crate::common::bench::tumbling_torus(),crate::common::bench::thin(),tilted] {
        let ring = Ring::read(&tool).unwrap();
        let tube = Tube::new(&ring,&path,roll).unwrap();
        for side in [1.,-1.] {
            let net = sheet_net(&tube,side,(0.,TAU),0.1*tol,&[]).unwrap();
            for i in 0..73 { for j in 0..41 {
                let u = (i as f64+0.31)/73.;
                let v = (j as f64+0.73)/41.;
                let t = roll[0]+v*(roll[1]-roll[0]);
                let x = net.point(u,v);
                let p = tube.point(side,TAU*u,t).unwrap();
                assert!(distance(x,p.x) < tol,"{side} at {u} {v}: {x:?} vs {:?}",p.x);
                assert!(tube.depth_at(x,t).unwrap().0.abs() < tol);
            } }
        }
    }
}

/// A placed identity gives the same motion through the general pose
/// evaluator. Compare local depth minima, including clipped brackets,
/// at several roll lengths and with the observer running either way.
#[test]
fn torus_orbit_minima_agree_with_the_pose_search() {
    use cad_kernel::swept::depth::Cover;
    use cad_kernel::swept::tube::Depth;
    use cad_kernel::trajectory::{Trajectory,Pose};
    use cad_kernel::zero_set::Field;
    let identity = Pose {r:[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],p:[0.;3]};
    for (tool,path,roll,tol) in [tumbling(90.),tumbling(180.),crate::common::bench::crossed(-1.),
            crate::common::bench::tumbling_torus()] {
        let ring = Ring::read(&tool).unwrap();
        let mut placed = path.clone();
        let Trajectory::Relative {source,..} = &mut placed else { unreachable!() };
        **source = Trajectory::Placed {twist:source.screw().unwrap(),at:identity};
        let fast = Tube::new(&ring,&path,roll).unwrap();
        let slow = Tube::new(&ring,&placed,roll).unwrap();
        let [a,b] = roll;
        let mut interior = 0;
        for side in [-1.,1.] {
            let chart = Chart::Sheet(side);
            let field = Depth {tube:&fast,chart,within:tol,holes:&[]};
            let reference = Depth {tube:&slow,chart,within:tol,holes:&[]};
            for i in 0..19 { for j in 0..9 {
                let uv = [TAU*(i as f64+0.25)/19.,a+(b-a)*(j as f64+0.3)/9.];
                let Some((_,Reading::Far(c))) = field.reading(uv) else { continue };
                let from = Cover {at:(c.at+0.001*(b-a)).min(b),..c};
                let x = field.along(uv,&from);
                let y = reference.along(uv,&from);
                assert_eq!(x.is_some(),y.is_some());
                if let (Some(x),Some(y)) = (x,y) {
                    assert!((x.f-y.f).abs() < 1e-4*tol,"{uv:?} {} vs {}",x.f,y.f);
                    if x.at.at > a && x.at.at < b { interior += 1 }
                }
            } }
        }
        assert!(interior > 0);
    }
}

/// A sample below the surface is an independent witness of coverage.
/// Check the entire roll, including its stops. Use the full poses as
/// the oracle even for the two-turn reduction, and also exercise a
/// moving circle normal (no harmonic reduction).
#[test]
fn torus_global_trim_keeps_remote_contacts() {
    use cad_kernel::trajectory::Trajectory;
    use crate::common::bench::{crossed,tumbling_torus};
    let mut tilted = tumbling(73.);
    let Trajectory::Relative {source,..} = &mut tilted.1 else { unreachable!() };
    let Trajectory::Twist(turn) = source.as_mut() else { unreachable!() };
    turn.axis = [0.,0.6,0.8];
    let (mut held,mut free) = (0,0);
    for (tool,path,roll,tol) in [tumbling_torus(),crossed(-1.),tumbling(180.),tilted] {
        let ring = Ring::read(&tool).unwrap();
        let tube = Tube::new(&ring,&path,roll).unwrap();
        let [a,b] = roll;
        for side in [-1.,1.] {
            for i in 0..17 { for j in 0..7 {
                let (th,t) = (TAU*(i as f64+0.37)/17.,a+(b-a)*j as f64/6.);
                if tube.jacobian(side,th,t).is_none_or(|v| v <= 0.) { continue }
                let x = tube.point(side,th,t).unwrap().x;
                let best = match tube.cover(x,t,tol).unwrap() {
                    Reading::Far(c) => {
                        assert!((tube.depth_at(x,c.at).unwrap().0-c.depth).abs() < 1e-12);
                        c.depth.min(0.)
                    }
                    Reading::Alone => 0.,
                    Reading::Near => panic!("regular contact read as held at {th} {t}"),
                };
                let sample = (0..=1024).map(|k| {
                    tube.depth_at(x,a+(b-a)*k as f64/1024.).unwrap().0
                }).fold(0.,f64::min);
                assert!(best <= sample+tol,"{side} at {th} {t}: {best} misses {sample}");
                if sample < -tol { held += 1 }
                if best == 0. { free += 1 }
            } }
        }
    }
    assert!(held > 50 && free > 50,"{held} covered and {free} clear");
}

/// Read a window across the pinch on both sheets. The special fill
/// inside the hole must not change the boundary or the regular rows.
/// Check a grid independent of the fit and points right on the rim.
#[test]
fn graded_sheet_rows_agree_with_the_offset_at_a_pinch() {
    use cad_kernel::swept::tube::faces::sheet_net;
    use cad_kernel::util::space::distance;

    let (tool,path,roll,tol) = crate::common::bench::crossed(1.);
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::pinched(&ring,&path,roll,tol,0.25*ring.thickness).unwrap();
    let pinch = tube.pinch.as_ref().unwrap();
    let (_,theta) = pinch.collar.at;
    let (lo,hi) = (theta-1.,theta+1.);
    for side in [-1.,1.] {
        let net = sheet_net(&tube,side,(lo,hi),0.1*tol,&[]).unwrap();
        let check = |[th,t]: [f64;2]| {
            let u = (th-lo)/(hi-lo);
            let v = (t-roll[0])/(roll[1]-roll[0]);
            assert!((0. ..=1.).contains(&u) && (0. ..=1.).contains(&v));
            let x = tube.point(side,th,t).unwrap().x;
            let gap = distance(net.point(u,v),x);
            assert!(gap < tol,"sheet {side} at {th}, {t} missed by {gap:e}");
        };
        for i in 0..64 {
            let [th,t] = pinch.rim(side,TAU*i as f64/64.).unwrap();
            check([theta+(th-theta+0.5*TAU).rem_euclid(TAU)-0.5*TAU,t]);
        }
        for i in 0..39 {
            for j in 0..31 {
                let q = [lo+(hi-lo)*(i as f64+0.4)/39.,roll[0]+(roll[1]-roll[0])*(j as f64+0.3)/31.];
                if pinch.side(q) >= 0. { check(q) }
            }
        }
    }
}


#[test]
fn aligned_rows_are_monotone_periodic_and_reversible() {
    use cad_kernel::swept::tube::band::Band;
    let band = Band::straight([0.1,0.2],[0.6,0.8],0.001,0.2,[-0.4,0.4]);
    assert!(band.clone().aligned(1.,1.).is_none());
    assert!(band.clone().aligned(4.,0.2).is_none());
    assert!(band.clone().aligned(1.,0.).is_none());
    let shift = band.aligned(1.,0.74).unwrap();
    for j in -10i32..=10 {
        let t = 0.2+j as f64*0.08;
        let mut last = f64::NEG_INFINITY;
        for i in -300i32..=300 {
            let th = 0.1+i as f64/200.;
            let q = shift.stretch([th,t]);
            assert_eq!(q[1],t);
            assert!(q[0]-last >= 0.375/200.);
            last = q[0];
            assert!((shift.unstretch(q)[0]-th).abs() < 1e-13);
            assert!((shift.stretch([th+TAU,t])[0]-TAU-q[0]).abs() < 1e-13);
            if i.abs() > 200 || j.abs() == 10 { assert_eq!(q,[th,t]) }
        }
    }
}

#[test]
fn aligned_rows_resolve_both_the_near_miss_and_the_collar() {
    use cad_kernel::swept::tube::faces::sheet_net;
    use cad_kernel::util::space::distance;
    let (tool,path,roll,tol) = crate::common::bench::crossed(-1.);
    let ring = Ring::read(&tool).unwrap();
    let mut tube = Tube::pinched(&ring,&path,roll,tol,0.25*ring.thickness).unwrap();
    tube.align_rows().unwrap();
    let [shift] = tube.stretches.as_slice() else { panic!("one near miss") };
    let pinch = tube.pinch.as_ref().unwrap();
    for (side,lo,hi) in [(1.,4.865201483931013,10.31616571226748),(-1.,5.5074895497538705,10.570919415856686)] {
        let net = sheet_net(&tube,side,(lo,hi),0.1*tol,&[shift]).unwrap();
        assert!(net.poles.len()*net.poles[0].len() < 120_000);
        let check = |[th,t]: [f64;2]| {
            let x = tube.point(side,th,t).unwrap().x;
            let [theta,_] = shift.unstretch([th,t]);
            let u = (theta-lo).rem_euclid(TAU)/(hi-lo);
            let v = (t-roll[0])/(roll[1]-roll[0]);
            assert!((0. ..=1.).contains(&u) && (0. ..=1.).contains(&v));
            let gap = distance(net.point(u,v),x);
            assert!(gap < tol,"sheet {side} at {th}, {t} missed by {gap:e}");
        };
        for i in 0..2048 { check(pinch.rim(side,TAU*i as f64/2048.).unwrap()) }
        for i in -32..=32 { for j in -24..=24 {
            check(shift.place([i as f64/8.,j as f64/64.]));
        }}
    }
}

#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, original crossed reverse fit")]
fn original_reverse_grid_remains_available() {
    // (one of its edges stands 1.56e-5 off its faces, and `props::volume` closes a gap over 1e-5: left
    // open the same solid reads 13.7898471313, closed nearer cadrs's 13.7898472784)
    let (tool,path,roll,tol) = crate::common::bench::crossed(-1.);
    let solid = cad_kernel::Context::new().aligning_sweep_rows(false).run(||
        cad_kernel::sweeps::ring(&tool,&path,roll,0.22/250.,tol).unwrap());
    solid.check(tol).unwrap();
    let v = cad_kernel::props::volume(&solid);
    assert_eq!(solid.faces().len(),15);
    assert!((v-13.7898471992).abs() <= 1e-9,"the volume {v}, pinned 13.7898471992");
}

#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, aligned members with projection only")]
fn aligned_crossed_members_combine_with_projection() {
    let ctx = cad_kernel::Context::new().certifying_intersections(false);
    ctx.run(crossed_booleans);
    assert_eq!(ctx.counts().continuation(),[0;3]);
}
