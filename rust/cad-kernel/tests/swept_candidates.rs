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

/// **The thread's candidates in mesh over `roll`, each sheet's boundary closed**: every tool edge
/// posed at an end is a meeting on each face it bounds, every meeting lies on each face it is used
/// on (its samples and its ends), and each side of every swept sheet's square is covered once, end
/// to end, by the meetings laid on it. The sheets, how many are fans, and the end rails and folds
/// among the meetings, counted.
fn closed_boundaries(roll: [f64;2]) -> (usize,usize,usize,usize) {
    let tool = thread();
    let tol = tolerance(tool.size());
    let (sheets,meetings) = candidate_sheets(&tool,&in_mesh(),roll,tol).unwrap();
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

/// **Over a whole turn every candidate's boundary closes** (`closed_boundaries`): every
/// within-reach wall is built, including those whose stations read buried — 25 of them, with 12
/// fans — and six of them folded.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the candidates and their boundaries over a whole turn")]
fn every_candidate_has_a_closed_boundary_over_a_whole_turn() {
    let (sheets,fans,_,folds) = closed_boundaries([0.,TAU]);
    assert_eq!((sheets,fans,folds),(2+25+12,12,6));
}
