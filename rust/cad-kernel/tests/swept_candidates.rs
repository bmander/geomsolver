//! The sheets before any burial queries (#1121 §2).
use cad_kernel::build::{block,disc,prism};
use cad_kernel::geom::{Surface,tolerance};
use cad_kernel::swept::{smooth::Smooth,strips::{candidate_sheets,Image}};
use cad_kernel::trajectory::{Screw,Trajectory,Twist};
use cad_kernel::util::space::distance;
use crate::swept_folds::{thread,in_mesh};
use std::f64::consts::TAU;

#[test]
fn a_chain_touch_between_looks_is_a_root() {
    let tool = prism(&disc([0.;3],[0.,0.,1.],1.),0.,1.).unwrap();
    let read = Smooth::read(&tool,tolerance(tool.size())).unwrap();
    let group = read.chains[0].groups.into_iter().find(|&g| matches!(tool.faces()[read.groups[g].faces[0]].surface,Surface::Plane(_))).unwrap();
    // On the cap g is ±(1 - cos(t - angle)). Neither neighbour changes sign.
    let p = read.chain_at(0,0.371);
    let w = Twist {omega:[-p[1],p[0],0.],v0:[0.,0.,1.]};
    for i in 0..=16 {
        assert!(read.chain_g(0,group,i as f64/16.,&w).unwrap().abs() > 1e-5);
    }
    let roots = read.certified_roots(0,&w).unwrap();
    assert_eq!(roots,read.roots(0,&w,16));
    let hits: Vec<_> = roots.iter().filter(|r| r.0 == group).collect();
    assert_eq!(hits.len(),1,"{roots:?}");
    assert!((hits[0].1.number()-0.371).abs() < 1e-9,"{roots:?}");
    // Lowering the constant splits this touch into two crossings in the
    // same gap. Raising it clears the chain.
    for (dz,count) in [(-1e-7,2),(1e-7,0)] {
        let w = Twist {v0:[0.,0.,1.+dz],..w};
        let roots = read.certified_roots(0,&w).unwrap();
        assert_eq!(roots.iter().filter(|r| r.0 == group).count(),count);
    }
}

#[test]
fn a_plane_contact_line_sweeps_a_cylinder() {
    let tool = block([-2.,-1.,-1.],[2.,1.,1.]).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.});
    let tol = tolerance(tool.size());
    let (sheets,meetings) = candidate_sheets(&tool,&path,[TAU,0.],tol).unwrap();
    let mut planes = 0;
    for (i,b) in sheets.iter().enumerate().skip(2) {
        let face = &b.faces()[0];
        if !face.name.face.starts_with("plane wall") { continue }
        planes += 1;
        let radius = |[x,y,_]: [f64;3]| (x*x+y*y).sqrt();
        let r = radius(face.surface.point([0.5,0.]));
        assert!((r-1.).abs().min((r-2.).abs()) < tol);
        for uv in [[0.1,0.04],[0.4,0.21],[0.9,0.3]] {
            assert!((radius(face.surface.point(uv))-r).abs() < tol);
        }
        let rails: Vec<_> = meetings.iter().filter(|m| m.name.starts_with("end rail") && m.uses[0].face == (i,0)).collect();
        assert_eq!(rails.len(),2);
        for m in rails {
            assert_eq!(m.uses.len(),2);
            for (j,u) in m.uses.iter().enumerate() {
                let surface = &sheets[u.face.0].faces()[0].surface;
                for t in [0.,1.2,4.9,TAU] {
                    assert!(distance(m.curve.point(t),surface.point(m.uv(j,t,&sheets))) < tol);
                }
            }
        }
    }
    assert_eq!(planes,4);
}

/// Replay one interior witness from each of the 14 group-3 cuts of #1121.
/// Traced at 1ef0c9f7 with the 8×8 lattice, 512 roll steps and bar 0.01.
/// Each row is ([fraction across, witness instant], world point), followed
/// by the cut index in that run. The current tracer splits cuts differently.
fn cone_flank_witnesses(sheets: &[cad_kernel::topo::Brep],tol: f64) {
    let witnesses: [([f64;2],[f64;3]);14] = [
        ([0.75328061825597, 3.34676321585745], [37.810659313599, 25.462869063538, 12.521347175284]), // 14
        ([0.30766870507673, 0.00000000552681], [30.715300783061, 29.480449083187, -0.165388331366]), // 49
        ([0.23956676650560, 0.00000008945082], [31.054095138478, 29.483600194591, -0.195397008986]), // 50
        ([0.16254104636024, 0.00000006081967], [31.437260070692, 29.487083059148, -0.229322975346]), // 51
        ([0.09075482283766, 0.00000005915886], [31.794339339722, 29.490253934510, -0.260927528267]), // 52
        ([0.24181801630489, 0.00000007084789], [31.042895910265, 29.483497136227, -0.194405212823]), // 58
        ([0.29801951193423, 3.68002491202152], [40.000000000000, 24.819468452539, 12.690882923828]), // 78
        ([0.42331163280236, 2.91428798805841], [36.221057516967, 26.114647449149, -0.413290188871]), // 162
        ([0.00000043208741, 0.00798080260538], [32.245585738380, 29.485517414562, -0.300157268128]), // 208
        ([0.00000011078491, 0.64384948135918], [32.225815813550, 28.803606634540, -0.243752033369]), // 209
        ([0.00000142718559, 2.80490794953075], [41.599687504202, 25.770777695965, 12.897920796639]), // 221
        ([0.07238871397981, 3.41344159187277], [34.918854797780, 25.691671050342, 12.259316532065]), // 312
        ([0.94174796278517, 4.44951005749804], [42.915802380920, 23.457504376377, 12.894945574802]), // 331
        ([0.02514520252379, 5.34427900474908], [43.969868708134, 22.102236984068, -0.928342315800]), // 376
    ];
    for (uv,p) in witnesses {
        assert!(sheets.iter().skip(2).any(|b| {
            let face = &b.faces()[0];
            if !face.name.face.ends_with("on group 3") { return false }
            let [a,b] = b.edges()[1].t;
            (a..=b).contains(&uv[1]) && distance(face.surface.point(uv),p) <= tol
        }),"no cone flank at {uv:?} through {p:?}");
    }
}

/// **The thread's candidates in mesh over `roll`, each sheet's boundary closed**: every tool edge
/// posed at an end is a meeting on each face it bounds, every meeting lies on each face it is used
/// on (its samples and its ends), and each side of every swept sheet's square is covered once, end
/// to end, by the meetings laid on it. The sheets, how many are fans, and the end rails and folds
/// among the meetings, counted.
fn closed_boundaries(roll: [f64;2]) -> (usize,usize,usize,usize) {
    let tool = thread();
    let tol = tolerance(tool.size());
    let (sheets,meetings) = candidate_sheets(&tool,&in_mesh(),roll,tol).unwrap();
    if roll == [0.,TAU] { cone_flank_witnesses(&sheets,tol) }
    assert_eq!(sheets[0].faces().len(),20);
    assert_eq!(sheets[1].faces().len(),20);
    let fans = sheets.iter().skip(2).filter(|s| s.faces()[0].name.face.starts_with("fan")).count();
    // The end poses retain the two uses of every tool edge.
    for end in 0..2 {
        for (i,face) in sheets[end].faces().iter().enumerate() {
            for co in face.loops.iter().flatten() {
                assert!(meetings.iter().flat_map(|m| &m.uses).any(|u| u.face == (end,i) &&
                    matches!(u.image,Image::Edge {edge,..} if edge == co.edge.index())));
            }
        }
    }
    let (mut ends,mut folds,mut sides) = (0,0,0);
    for m in &meetings {
        if m.name.starts_with("end rail") { assert_eq!(m.uses.len(),2); ends += 1 }
        if m.side {
            folds += 1;
            assert!(matches!(m.uses[0].image,Image::Fitted {..}));
            let surface = &sheets[m.uses[0].face.0].faces()[m.uses[0].face.1].surface;
            for span in m.ts.windows(2) {
                let t = 0.5*(span[0]+span[1]);
                let gap = distance(surface.point(m.uv(0,t,&sheets)),m.curve.point(t));
                assert!(gap <= tol,"{} at {t} misses by {gap}",m.name);
            }
            let [p,q] = m.span.map(|t| m.uv(0,t,&sheets));
            assert_eq!([p[1],q[1]],sheets[m.uses[0].face.0].edges()[1].t);
        }
        for (j,u) in m.uses.iter().enumerate() {
            let face = &sheets[u.face.0].faces()[u.face.1];
            if let Image::Samples(samples) = &u.image {
                if face.name.face.starts_with("fan") && m.name.starts_with("rail") { sides += 1 }
                for &(t,uv) in samples {
                    let miss = distance(face.surface.point(uv),m.curve.point(t));
                    assert!(miss <= tol,"{} on {:?} at {t} misses by {miss}",m.name,u.face);
                }
            }
            for t in u.span {
                let miss = distance(face.surface.point(m.uv(j,t,&sheets)),m.curve.point(t));
                assert!(miss <= tol,"{} on {:?} at {t} misses by {miss}",m.name,u.face);
            }
        }
    }
    assert!(ends > 0 && sides > 0);
    for (i,b) in sheets.iter().enumerate().skip(2) {
        let mut sides = [Vec::new(),Vec::new(),Vec::new(),Vec::new()];
        let [a,z] = b.edges()[1].t;
        for m in &meetings {
            for (j,u) in m.uses.iter().enumerate().filter(|(_,u)| u.face == (i,0)) {
                let [p,q] = u.span.map(|t| m.uv(j,t,&sheets));
                for (k,c) in [0.,1.,a,z].into_iter().enumerate() {
                    let d = k/2;
                    if p[d] == c && q[d] == c {
                        let (x,y) = (p[1-d],q[1-d]);
                        sides[k].push((x.min(y),x.max(y)));
                    }
                }
            }
        }
        for (k,side) in sides.iter_mut().enumerate() {
            let [mut x,y] = if k < 2 { [a,z] } else { [0.,1.] };
            side.sort_by(|p,q| p.0.total_cmp(&q.0));
            for &(l,h) in side.iter() {
                assert_eq!(l,x,"sheet {i}, side {k}: {side:?}");
                x = h;
            }
            assert_eq!(x,y,"sheet {i}, side {k}: {side:?}");
        }
    }
    (sheets.len(),fans,ends,folds)
}

/// **Over 0.3 rad every candidate's boundary closes** (`closed_boundaries`): the two end poses, 17
/// walls and 11 fans; the four walls of the flank each folded once along the roll.
#[test]
fn every_candidate_has_a_closed_boundary() {
    let (sheets,fans,_,folds) = closed_boundaries([0.,0.3]);
    assert_eq!((sheets,fans,folds),(2+17+11,11,4));
}

/// **A wall's rim at an end of the roll has an image on every patch it crosses** (#1121): the worm's
/// flank is one helicoid in four faces, and a wall's rim at an end lies on them posed there. Read at
/// places along it by each patch's own foot of its point, every patch holding it there has an image
/// of the rim over that place. A rim crossing from one patch onto the next had none on the second,
/// and one ending a look short of the first's edge, so the posed faces were not parted along it.
#[test]
fn a_walls_rim_is_imaged_across_the_patches_it_crosses() {
    const PLACES: usize = 400;
    let tool = thread();
    let tol = tolerance(tool.size());
    let (sheets,meetings) = candidate_sheets(&tool,&in_mesh(),[0.,0.3],tol).unwrap();
    let mut crossing = 0;
    for (end,at) in ["rim at 0 of","rim at 0.3 of"].into_iter().enumerate() {
        for m in meetings.iter().filter(|m| m.name.starts_with(at)) {
            let mut crossed = 0;
            for (i,face) in sheets[end].faces().iter().enumerate() {
                let held: Vec<f64> = (1..PLACES).map(|k| k as f64/PLACES as f64).filter(|&t| {
                    let p = m.curve.point(t);
                    distance(face.surface.point(face.surface.inverse(p)),p) <= 0.1*tol
                }).collect();
                // (a face it only passes through holds it at a place or none)
                if held.len() < 3 { continue }
                crossed += 1;
                for t in held {
                    assert!(m.uses.iter().any(|u| u.face == (end,i) && u.span[0] <= t && t <= u.span[1]),
                        "{} lies on face {i} posed at {end} at {t}, with no image there",m.name);
                }
            }
            if crossed > 1 { crossing += 1 }
        }
    }
    assert!(crossing >= 2,"{crossing} rims cross from one patch onto another");
}

/// **Over a whole turn every candidate's boundary closes** (`closed_boundaries`): every
/// within-reach wall is built, including those whose stations read buried — 25 of them, with 12
/// fans — and six of them folded.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the candidates and their boundaries over a whole turn")]
fn every_candidate_has_a_closed_boundary_over_a_whole_turn() {
    let (sheets,fans,_,folds) = closed_boundaries([0.,TAU]);
    assert_eq!((sheets,fans,folds),(2+25+12,12,6));
}
