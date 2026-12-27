use cad_kernel::{
    build,
    swept::degree::{Envelope, Generator, Seam},
    trajectory::{Trajectory, Twist},
    util::space::{add, dot, norm, scale, sub},
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

fn slide() -> Trajectory {
    Trajectory::bezier_tumble(
        [0.; 3],
        [[0.; 3], [2., 0., 0.], [4., 0., 0.], [6., 0., 0.]],
        [0.; 3],
    )
    .unwrap()
}

#[test]
fn analytic_velocity_derivative() {
    let path = Trajectory::bezier_tumble(
        [0., 0., 15.],
        [
            [0., 0., 15.],
            [80., 0., 15.],
            [120., 80., 75.],
            [200., 80., 75.],
        ],
        [TAU, PI, FRAC_PI_2],
    )
    .unwrap();
    let p = [-7., 3., 23.];
    let velocity = |t| Twist::body(path.at(t).unwrap()).velocity(p);
    let h = 1e-6;
    for i in 0..=40 {
        let t = i as f64 / 40.;
        let fd = scale(sub(velocity(t + h), velocity(t - h)), 0.5 / h);
        assert!(norm(sub(fd, path.body_velocity_rate(t, p).unwrap())) < 2e-6);
    }
}

#[test]
fn caps_and_edges() {
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    let v = env.section([-5., 0.12, 0.32], [3., 0., 0.]).unwrap();
    assert_eq!(v.len(), 2);
    assert!(matches!(v[0].generator, Generator::Start(_)));
    assert!(matches!(v[1].generator, Generator::End(_)));
    assert!((v[0].distance - 4.).abs() < 1e-10 && (v[1].distance - 12.).abs() < 1e-10);
    let v = env.section([3.4, 0., 0.37], [0., 1., 0.]).unwrap();
    assert_eq!(v.len(), 2);
    for h in v {
        assert!(matches!(h.generator, Generator::Edge(_)));
        assert!((h.distance.abs() - 1.).abs() < 1e-10);
        assert!(env.patch(h).eval([0.08, -0.02]).unwrap().is_some());
    }
    assert!(env.section([0.; 3], [0.; 3]).is_err());
}

#[test]
fn contact_sheet_and_derivatives() {
    let tool = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 13).unwrap();
    let v = env.section([3.2, 0., 0.2], [0., 1., 0.]).unwrap();
    assert_eq!(v.len(), 2);
    for h in v {
        assert!(matches!(h.generator, Generator::Face(_)));
        assert!((h.args[2] - 3.2 / 6.).abs() < 1e-11);
        assert!((h.distance.abs() - 0.96f64.sqrt()).abs() < 1e-11);
        let patch = env.patch(h);
        let s = patch.eval([0.11, 0.23]).unwrap().unwrap();
        assert!(dot(s.du, s.hit.normal).abs() < 1e-12 && dot(s.dv, s.hit.normal).abs() < 1e-12);
        let d = 1e-5;
        let at = |u| patch.eval([u, 0.23]).unwrap().unwrap().hit.point;
        assert!(norm(sub(s.du, scale(sub(at(0.11 + d), at(0.11 - d)), 0.5 / d))) < 1e-8);
    }
}

#[test]
fn shared_seam_on_overlapping_sweeps() {
    let ball = |p| build::sphere(p, [0., 0., 1.], 1.).unwrap();
    // The balls are disjoint. Their swept cylinders meet along two
    // lines at y=0, z=±0.8 in the overlap of the two time intervals.
    let tool = ball([0., -0.6, 0.]).joined(&ball([3., 0.6, 0.]));
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 17).unwrap();
    let top = |y| {
        *env.section([4., y, 0.], [0., 0., 1.])
            .unwrap()
            .last()
            .unwrap()
    };
    let a = top(-0.1);
    let b = top(0.1);
    assert_ne!(a.generator, b.generator);
    let mut s = env.intersect([a, b], [4., 0., 0.84]).unwrap().unwrap();
    for _ in 0..8 {
        assert!(norm(sub(s.sides[0].point, s.sides[1].point)) < 1e-9);
        assert!(s.point[1].abs() < 1e-10 && (s.point[2] - 0.8).abs() < 1e-10);
        assert!((s.sides[0].args[2] - s.sides[1].args[2] - 0.5).abs() < 1e-10);
        s = env.advance(s, 0.1).unwrap().unwrap();
    }
    assert!(((s.point[0] - 4.).abs() - 0.8).abs() < 1e-10);
}

#[test]
fn reconcile_opposite_halves_of_a_double_visit() {
    use cad_kernel::swept::degree::{EndUse, Junction, Network};
    let ball = |p| build::sphere(p, [0., 0., 1.], 1.).unwrap();
    let tool = ball([0., -0.6, 0.]).joined(&ball([3., 0.6, 0.]));
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 17).unwrap();
    let top = |y| {
        *env.section([4., y, 0.], [0., 0., 1.])
            .unwrap()
            .last()
            .unwrap()
    };
    let seed = [top(-0.1), top(0.1)];
    let sample = |x| env.intersect(seed, [x, 0., 0.84]).unwrap().unwrap();
    for overlap in [true, false] {
        // Adjacent pieces fix the outer stars. Inside, use different
        // sampling phases, reverse one path and exchange its sides.
        let mut a = vec![sample(3.5), sample(3.6), sample(3.7), sample(3.8)];
        let mut b = vec![sample(4.4), sample(4.3), sample(4.2), sample(4.1)];
        if overlap {
            a.extend([sample(3.9), sample(4.), sample(4.12)]);
            b.extend([sample(3.95), sample(3.85), sample(3.75)]);
        }
        for s in a.iter_mut().chain(&mut b) {
            if s.tangent[0] < 0. {
                s.tangent = scale(s.tangent, -1.);
            }
        }
        let endpoints = [a[0], b[0]];
        for s in &mut b {
            s.sides.swap(0, 1);
            s.tangent = scale(s.tangent, -1.);
        }
        let mut paths = vec![
            a,
            b,
            vec![sample(3.4), endpoints[0]],
            vec![endpoints[1], sample(4.5)],
        ];
        let mut net = Network {
            vertices: vec![],
            ends: vec![[None; 2]; 4],
            wires: vec![],
        };
        for (k, s) in endpoints.iter().enumerate() {
            net.vertices.push((
                Junction {
                    point: s.point,
                    sectors: s.sides.to_vec(),
                    gap: 0.,
                },
                vec![
                    EndUse {
                        arc: k,
                        last: false,
                        side: k,
                    },
                    EndUse {
                        arc: k + 2,
                        last: k == 0,
                        side: 1,
                    },
                ],
            ));
            net.ends[k][0] = Some(k);
            net.ends[k + 2][1 - k] = Some(k);
        }
        let n = env.resolve_branch_order(&mut paths, net).unwrap();
        assert_eq!(paths.len(), if overlap { 3 } else { 4 });
        if overlap {
            assert_eq!(n.ends[0], [Some(0), Some(1)]);
            assert!(paths[0].windows(2).all(|s| s[0].point[0] < s[1].point[0]));
        }
        assert!(n.clipped(&paths).is_ok());
    }
}

#[test]
fn tangent_join_of_tilted_cylinder_sweep() {
    let tool = build::prism(&build::disc([0.; 3], [0., 0., 1.], 1.), -1., 1.).unwrap();
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        [[0.; 3], [2., 0., 1.], [4., 0., 2.], [6., 0., 3.]],
        [0.; 3],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 20).unwrap();
    let top = |z| {
        *env.section([3., 0., z], [0., 1., 0.])
            .unwrap()
            .last()
            .unwrap()
    };
    let (edge, face) = (top(2.55), top(2.45));
    assert!(matches!(edge.generator, Generator::Edge(_)));
    assert!(matches!(face.generator, Generator::Face(_)));
    let s = env.join(edge, face, [3., 1., 2.5]).unwrap().unwrap();
    assert!(norm(sub(s.point, [3., 1., 2.5])) < 1e-9);
    let q = env.advance(s, 0.1).unwrap().unwrap();
    assert!((norm(sub(q.point, s.point)) - 0.1).abs() < 1e-10);
    assert!((q.point[2] - q.point[0] * 0.5 - 1.).abs() < 1e-10);
}

/// The foot of a post on a wider one is a concave edge: where the contact of
/// either face beside it reaches it, the source goes on past it and covers
/// the point a moment before or after. While the edge slides along itself the
/// sheet that shows it is within a small part of a cell, and a line that
/// misses it balances all the same.
#[test]
fn a_contact_on_a_concave_edge_is_no_trim() {
    use cad_kernel::{boolean::{combined, Op}, swept::degree::Hit, topo::EdgeCurve, util::space::cross};
    let disc = |r, over: [f64; 2]| build::prism(&build::disc([0.; 3], [0., 0., 1.], r), over[0], over[1]).unwrap();
    let tool = combined(&disc(1.295, [-4., 0.]), &disc(1.285, [-1., 4.]), Op::Union, 0.).unwrap();
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        [[0.; 3], [20., 0., 0.], [30., 20., 15.], [50., 20., 15.]],
        [TAU, PI, FRAC_PI_2],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 192).unwrap();
    let mut asked = 0;
    for id in tool.edge_ids() {
        let e = tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else { continue };
        let foot = c.point(e.t[0]);
        if foot[2].abs() > 1e-9 || (foot[0].hypot(foot[1]) - 1.285).abs() > 1e-9 {
            continue;
        }
        for i in 0..240 {
            let u = e.t[0] + (e.t[1] - e.t[0]) * (i as f64 + 0.5) / 240.;
            let (p, d) = c.d1(u);
            let slides = |k: usize| {
                let m = path.at(k as f64 / 400.).unwrap();
                let v = m.velocity(p);
                norm(cross(m.vector(d), v)) / (norm(d) * norm(v))
            };
            for k in 1..400 {
                if slides(k) > slides(k - 1).min(slides(k + 1)).min(0.1) {
                    continue;
                }
                for t in [-1e-3, -3e-4, -1e-4, 0., 1e-4, 3e-4, 1e-3].map(|h| k as f64 / 400. + h) {
                    let point = path.at(t).unwrap().point(p);
                    let hit = |generator| Hit { generator, args: [u, 0., t], normal: [0., 0., 1.], point, distance: 0. };
                    for s in tool.edge_uses(id) {
                        asked += 1;
                        let (edge, face) = (Generator::Edge(id.index()), Generator::Face(s.face.index()));
                        if let Some(s) = env.join(hit(edge), hit(face), point).unwrap() {
                            panic!("a trim on the foot: {:?}", s.sides);
                        }
                    }
                }
            }
        }
    }
    assert!(asked > 0);
}

#[test]
fn original_vertex_and_cap_trim() {
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    let top = |x| {
        *env.section([x, 0.9, 0.], [0., 0., 1.])
            .unwrap()
            .last()
            .unwrap()
    };
    let side = *env
        .section([3.1, 0., 0.9], [0., 1., 0.])
        .unwrap()
        .last()
        .unwrap();
    let end = *env
        .section([0., 0.9, 0.9], [1., 0., 0.])
        .unwrap()
        .last()
        .unwrap();
    let vertex = env
        .boundary([top(3.1), side], [3.1, 1., 1.])
        .unwrap()
        .unwrap();
    assert!(env.intersect(vertex.sides, vertex.point).unwrap().is_none());
    let s = env.advance(vertex, 0.2).unwrap().unwrap();
    assert!(norm(sub(s.point, [3.3, 1., 1.])) < 1e-10);
    let cap = env
        .boundary([top(6.9), end], [7., 0.9, 1.])
        .unwrap()
        .unwrap();
    assert!(norm(sub(cap.point, [7., 0.9, 1.])) < 1e-10);
    assert!(env.intersect(cap.sides, cap.point).unwrap().is_none());

    // Lift back onto the exact chart after a simultaneous corner
    // correction. Even roundoff in a singleton coordinate is outside
    // the chart used to seed continuation.
    let corner = env
        .boundary([side, top(3.1)], [6.99, 1., 1.])
        .unwrap()
        .unwrap();
    let other = env.boundary([end, side], [7., 1., 0.97]).unwrap().unwrap();
    let mut fan = [corner, cap, other];
    for s in &mut fan {
        for h in &mut s.sides {
            match h.generator {
                Generator::Edge(_) => h.args[1] = 1e-18,
                Generator::End(_) => h.args[2] = 1. - 1e-15,
                _ => unreachable!(),
            }
        }
    }
    let joint = env.junction(&fan, 0.15).unwrap();
    assert!(norm(sub(joint.point, [7., 1., 1.])) < 1e-10);
    for h in joint.sectors {
        match h.generator {
            Generator::Edge(_) => assert_eq!(h.args[1], 0.),
            Generator::End(_) => assert_eq!(h.args[2], 1.),
            _ => unreachable!(),
        }
    }
    assert!(env.with_source_uncertainty(-1.).is_err());
}

#[test]
fn hidden_contact_cannot_be_lifted_as_boundary() {
    let sphere = |p| build::sphere(p, [0., 0., 1.], 1.).unwrap();
    let tool = sphere([0., -0.6, 0.]).joined(&sphere([3., 0.6, 0.]));
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
    let p = [4., 0.11, 0.1];
    let d = [0., 0., 1.];
    assert!(env.contains(p).unwrap());
    assert!(!env.contains([4., 0.11, 2.]).unwrap());
    let events = env.events(p, d).unwrap();
    assert_eq!(events.len(), 4);
    assert_eq!(env.section(p, d).unwrap().len(), 2);
    for &event in &events[1..3] {
        assert!(env.patch(event).eval([0.; 2]).unwrap().is_none());
    }
}

#[test]
fn smooth_cap_trim() {
    let tool = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    let cap = env.section([-0.1, 0., 0.], [0., 1., 0.]).unwrap()[1];
    let seam = env.cap_contact(cap, [0., 1., 0.]).unwrap().unwrap();
    assert!(norm(sub(seam.point, [0., 1., 0.])) < 1e-9);
    let s = env.advance(seam, 0.1).unwrap().unwrap();
    assert!(s.point[0].abs() < 1e-9 && (norm(s.point) - 1.).abs() < 1e-9);
}

/// The contact on the top of a box that turns as it slides ends on the
/// top's edge, where a corner solved for it falls to either side by a
/// rounding.
#[test]
fn a_contact_starts_from_the_edge_of_its_face_on_either_side_of_a_rounding() {
    use cad_kernel::swept::degree::Hit;
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let track = [0., 2., 4., 6.].map(|x| [x, 0., 0.]);
    let path = Trajectory::bezier_tumble([0.; 3], track, [0., 0., 0.5]).unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    let end = [0., 1., 1.];
    let top = |f: &cad_kernel::topo::Face| f.surface.frame().z[1].abs() > 0.99 && f.surface.frame().o[1] > 0.5;
    let j = tool.faces().iter().position(top).unwrap();
    let surface = &tool.faces()[j].surface;
    let (corner, middle) = (surface.inverse(end), surface.inverse([0., 1., 0.]));
    let k = (0..2).find(|&k| (corner[k] - middle[k]).abs() > 0.5).unwrap();
    let from = |off: f64| {
        let mut args = [corner[0], corner[1], 0.];
        args[k] += off;
        let cap = Hit { generator: Generator::Start(j), args, normal: [0., 1., 0.], point: end, distance: 0. };
        env.cap_contact(cap, [0., 1., 0.4]).unwrap()
    };
    for off in [-1e-15, 0., 1e-15] {
        assert!(from(off).is_some_and(|s| norm(sub(s.point, [0., 1., 0.4])) < 1e-9), "{off:e}");
    }
    assert!(from(1e-3).is_none() && from(-2.001).is_none());
}

#[test]
fn closed_fans_require_shared_source_incidence() {
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let path = Trajectory::bezier_tumble([0.; 3], [[0.; 3]; 4], [0.; 3]).unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 1).unwrap();
    let mut paths = vec![];
    for k in 0..3 {
        let (a, b) = ((k + 1) % 3, (k + 2) % 3);
        for l in [-1., 1.] {
            for r in [-1., 1.] {
                let mut x = [0.; 3];
                x[a] = l;
                x[b] = r;
                let get = |axis: usize| {
                    let mut d = [0.; 3];
                    d[axis] = x[axis];
                    let mut p = scale(x, 0.8);
                    p[axis] = 0.;
                    env.section(p, d).unwrap()[1]
                };
                let pair = [get(a), get(b)];
                let mut path = vec![];
                // No endpoints are equal. All three incident coedges
                // must solve to the original corner.
                for t in [-0.999, 0., 0.999] {
                    x[k] = t;
                    path.push(env.boundary(pair, x).unwrap().unwrap());
                }
                paths.push(path);
            }
        }
    }
    let net = env.sew(&paths, 0.005).unwrap();
    assert_eq!(net.vertices.len(), 8);
    assert!(net.vertices.iter().all(|(j, fan)| j.gap < 1e-11
        && fan.len() == 3
        && j.point.iter().all(|x| (x.abs() - 1.).abs() < 1e-11)));
    assert_eq!(net.wires.len(), 6);
    assert!(net.wires.iter().all(|w| w.closed && w.uses.len() == 4));
    assert!(net.ends.iter().flatten().all(Option::is_some));
    let mut uses = vec![[None; 2]; paths.len()];
    for w in &net.wires {
        for u in &w.uses {
            assert!(uses[u.arc][u.side].replace(u.last).is_none());
        }
    }
    assert!(uses
        .iter()
        .all(|p| matches!(p, [Some(false), Some(true)] | [Some(true), Some(false)])));
    let clipped = net.clipped(&paths).unwrap();
    for w in &net.wires {
        for (a, b) in w.uses.iter().zip(w.uses.iter().cycle().skip(1)) {
            let end = |id: usize, last| {
                if last {
                    clipped[id].last().unwrap().point
                } else {
                    clipped[id][0].point
                }
            };
            assert_eq!(end(a.arc, !a.last), end(b.arc, b.last));
        }
    }
    // Rechecking an ordinary closed fan must preserve both the
    // vertex labels and the directed permutation. Invalid input
    // cannot be used as a seed for inserting a return.
    let mut ordinary = clipped.clone();
    let baseline = env.sew(&ordinary, 0.005).unwrap();
    let endpoints = baseline.ends.clone();
    let ordered = env.resolve_branch_order(&mut ordinary, baseline).unwrap();
    assert_eq!(ordered.ends, endpoints);
    assert_eq!(ordinary.len(), clipped.len());
    assert!(ordered
        .wires
        .iter()
        .zip(&net.wires)
        .all(|(a, b)| a.uses == b.uses));
    ordinary[0].truncate(1);
    assert!(env.resolve_branch_order(&mut ordinary, ordered).is_err());

    // The independent tracing can number and orient all arcs differently.
    // Two missing stars on this tracing should be replaced together.
    let mut other = paths.clone();
    other.reverse();
    for p in &mut other {
        p.reverse();
        for s in p {
            s.tangent = s.tangent.map(|v| -v);
        }
    }
    let alt = env.sew(&other, 0.005).unwrap();
    let mut open = paths[..11].to_vec();
    let partial = env.sew(&open, 0.005).unwrap();
    let joined = env.reconcile(&mut open, partial, &other, &alt).unwrap();
    assert_eq!(open.len(), 12);
    assert_eq!(joined.vertices.len(), 8);
    assert_eq!(joined.wires.len(), 6);
    assert!(joined.wires.iter().all(|w| w.closed && w.uses.len() == 4));
    joined.clipped(&open).unwrap();
    // A missing or incompatible alternate trace cannot consume a port.
    let before = open.len();
    assert!(env.reconcile(&mut open, joined, &other[1..], &alt).is_err());
    assert_eq!(open.len(), before);
    paths.pop();
    assert!(net.clipped(&paths).is_err());
    let net = env.sew(&paths, 0.005).unwrap();
    assert_eq!(net.vertices.len(), 6);
    assert!(net.wires.iter().any(|w| !w.closed));
    assert_eq!(net.wires.iter().map(|w| w.uses.len()).sum::<usize>(), 22);
    let net = env.bridge_short_trims(&mut paths, net, 0.005).unwrap();
    assert_eq!(paths.len(), 11);
    let net = env.bridge_short_trims(&mut paths, net, 2.01).unwrap();
    assert_eq!(paths.len(), 12);
    assert_eq!(net.vertices.len(), 8);
    assert!(net.wires.iter().all(|w| w.closed && w.uses.len() == 4));
    let restored = paths.last().unwrap();
    assert!(restored
        .iter()
        .all(|s| (s.point[0].abs() - 1.).abs() < 1e-10 && (s.point[1].abs() - 1.).abs() < 1e-10));
    assert!(restored[2].point[2].abs() < 1e-10);
}

#[test]
fn across_a_smooth_source_split() {
    let p = [
        [0., 0., -1.],
        [1., 0., -1.],
        [1., 0., 0.],
        [1., 0., 1.],
        [0., 0., 1.],
    ];
    let profile = build::Profile {
        origin: p[0],
        normal: [0., -1., 0.],
        names: vec![],
        loops: vec![(0..5)
            .map(|i| build::ProfileEdge::Line {
                a: p[i],
                b: p[(i + 1) % 5],
            })
            .collect()],
    };
    let tool = build::revolve(&profile, [0.; 3], [0., 0., 1.], TAU).unwrap();
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 10).unwrap();
    let sample = |z| env.section([3., 0., z], [0., 1., 0.]).unwrap()[1];
    let s = env
        .smooth([sample(-0.01), sample(0.01)], [3., 1., 0.])
        .unwrap()
        .unwrap();
    assert_ne!(s.sides[0].generator, s.sides[1].generator);
    assert!(norm(sub(s.sides[0].point, s.sides[1].point)) < 1e-10);
    let q = env.advance(s, 0.25).unwrap().unwrap();
    assert!((norm(sub(q.point, s.point)) - 0.25).abs() < 1e-9);
    assert!((q.point[1] - 1.).abs() < 1e-10 && q.point[2].abs() < 1e-10);
}

#[test]
fn self_intersection_of_a_rotating_edge_ends_at_a_pinch() {
    use cad_kernel::swept::degree;
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    // Rotate about Z and translate in Z by (t - 1/2)^2. At equal
    // heights the preimages on y=z=1 have x=±tan(t-1/2).
    let c = [0.25, -1. / 12., -1. / 12., 0.25].map(|z| [0., 0., z]);
    let path = Trajectory::bezier_tumble([0.; 3], c, [0., 0., 1.]).unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
    let (i, e) = tool
        .edges()
        .iter()
        .enumerate()
        .find(|(_, e)| {
            e.v.iter().all(|&v| {
                let [_, y, z] = tool.vertex(v).point();
                y == 1. && z == 1.
            })
        })
        .unwrap();
    let at = |h: f64| {
        let [l, r] = e.t.map(|u| e.point(u, tool.vertices())[0]);
        let u = e.t[0] + (e.t[1] - e.t[0]) * (h.tan() - l) / (r - l);
        let t = 0.5 + h;
        let point = path.at(t).unwrap().point(e.point(u, tool.vertices()));
        degree::Hit {
            generator: Generator::Edge(i),
            point,
            normal: [0., 0., 1.],
            args: [u, 0., t],
            distance: 0.,
        }
    };
    let sides = [at(-0.02), at(0.02)];
    assert!(norm(sub(sides[0].point, sides[1].point)) < 1e-12);
    let seam = degree::Seam {
        sides,
        point: sides[0].point,
        tangent: [0., 0., 1.],
        kind: degree::SeamKind::Crossing,
    };
    let j = env.pinch(seam, 0.001).unwrap();
    assert!(norm(sub(j.point, at(0.).point)) < 1e-12);
    assert!(env.pinch(seam, 1e-6).is_none());
    assert!(env
        .pinch(
            degree::Seam {
                sides: [at(0.01), at(0.02)],
                ..seam
            },
            0.1
        )
        .is_none());
}

#[test]
fn edge_return_at_a_fold() {
    use cad_kernel::swept::degree;
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    // About Y, translated by (0,t,A(t)), A=-(t-1/2)^2/(2 cos(1/2)).
    // On z=1, g=cos(t) A'(t)-x. At t=1/2, x=0, the null
    // direction (-1,-1,1) also annihilates dg.
    let c = 0.5_f64.cos();
    let controls = [0.25, -1. / 12., -1. / 12., 0.25];
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        std::array::from_fn(|i| [0., i as f64 / 3., -controls[i] / (2. * c)]),
        [0., 1., 0.],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
    let (i, e) = tool
        .edges()
        .iter()
        .enumerate()
        .find(|(_, e)| {
            e.v.iter().all(|&v| {
                let [_, y, z] = tool.vertex(v).point();
                y == 1. && z == 1.
            })
        })
        .unwrap();
    let (j, f) = tool
        .faces()
        .iter()
        .enumerate()
        .find(|(_, f)| f.surface.frame().z[2].abs() == 1. && f.surface.frame().o[2] == 1.)
        .unwrap();
    let pair = |s: f64, t: f64| {
        let p = [-s.cos() * (s - 0.5) / c, 1. + t - s, 1.];
        let m = path.at(s).unwrap();
        let point = m.point(p);
        let normal = m.vector([0., 0., 1.]);
        let [u, v] = f.surface.inverse(p);
        let face = degree::Hit {
            generator: Generator::Face(j),
            point,
            normal,
            args: [u, v, s],
            distance: 0.,
        };
        let x = path.at(t).unwrap().inverse().point(point)[0];
        let [l, r] = e.t.map(|u| e.point(u, tool.vertices())[0]);
        let param = e.t[0] + (x - l) * (e.t[1] - e.t[0]) / (r - l);
        let edge = degree::Hit {
            generator: Generator::Edge(i),
            args: [param, 0., t],
            ..face
        };
        degree::Seam {
            kind: if s == t {
                degree::SeamKind::Tangent
            } else {
                degree::SeamKind::Crossing
            },
            sides: if s == t { [edge, face] } else { [face, edge] },
            point,
            tangent: [0., 1., 0.],
        }
    };
    // Invert the later face contact to the edge at t=s+d.
    let returning = |d: f64| {
        let residual = |s: f64| {
            let m = path.at(s + d).unwrap().inverse();
            m.point(pair(s, s + d).point)[2] - 1.
        };
        let (mut l, mut r) = (0.48, 0.52);
        assert!(residual(l) * residual(r) < 0.);
        for _ in 0..40 {
            let s = (l + r) * 0.5;
            if residual(s) * residual(l) > 0. {
                l = s
            } else {
                r = s
            }
        }
        pair(r, r + d)
    };
    let crossing = returning(-0.006);
    let tangent = pair(0.501, 0.501);
    let joint = env.junction(&[crossing, tangent], 0.01).unwrap();
    assert!(norm(sub(joint.point, pair(0.5, 0.5).point)) < 1e-9);
    assert!(env.junction(&[crossing, tangent], 1e-6).is_none());
    assert!(env.junction(&[tangent, tangent], 0.01).is_none());

    let paths = vec![
        vec![returning(-0.03), crossing],
        vec![tangent, pair(0.52, 0.52)],
    ];
    let net = env.sew_with_returns(&paths, 1e-4, 0.01).unwrap();
    assert_eq!(net.vertices.len(), 1);
    let clipped = net.clipped(&paths).unwrap();
    assert_eq!(clipped[0][1].point, clipped[1][0].point);
    assert!(norm(sub(clipped[0][1].point, pair(0.5, 0.5).point)) < 1e-9);
}

#[test]
fn a_closed_contact_keeps_just_one_winding() {
    check_contact_circuit(false);
}

#[test]
fn a_bore_exposes_the_double_visit_hidden_in_a_solid_cylinder() {
    check_contact_circuit(true);
}

fn check_contact_circuit(bore: bool) {
    use cad_kernel::swept::degree;
    let disc = |r| build::disc([0.; 3], [0., 0., 1.], r);
    let mut profile = disc(1.);
    if bore {
        let mut annulus = disc(5.);
        annulus.loops.extend(profile.loops);
        profile = annulus;
    }
    let tool = build::prism(&profile, -1., 1.).unwrap();
    // The upper cap reaches its maximum height at t=1/2.
    let z = [-0.25, 1. / 12., 1. / 12., -0.25];
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        std::array::from_fn(|i| [4. * (i as f64 / 3. - 0.5), 0., z[i]]),
        [0.; 3],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 24).unwrap();
    let (i, e) = tool
        .edges()
        .iter()
        .enumerate()
        .find(|(_, e)| {
            e.closed()
                && e.point(e.t[0], tool.vertices())[2] > 0.
                && norm(e.point(e.t[0], tool.vertices())) < 2.
        })
        .unwrap();
    let j = tool
        .faces()
        .iter()
        .position(|f| f.surface.kind() == "plane" && f.surface.frame().o[2] > 0.)
        .unwrap();
    let mut trace = Vec::new();
    for k in 0..60 {
        let u = e.t[0] + (e.t[1] - e.t[0]) * ((k as f64 + 0.5) / 32.).fract();
        let p = e.point(u, tool.vertices());
        let edge = degree::Hit {
            generator: Generator::Edge(i),
            point: p,
            args: [u, 0., 0.5],
            normal: [0., 0., 1.],
            distance: 0.,
        };
        let face = degree::Hit {
            generator: Generator::Face(j),
            ..edge
        };
        trace.push(env.join(edge, face, p).unwrap().unwrap());
    }
    assert_eq!(env.circuit_end(&trace[..32]), None);
    assert_eq!(env.circuit_end(&trace), Some(32));
    trace.truncate(32);
    trace.push(trace[0]);
    if dot(trace[0].tangent, sub(trace[1].point, trace[0].point)) < 0. {
        trace.reverse();
    }
    let net = env.sew(std::slice::from_ref(&trace), 0.001).unwrap();
    assert_eq!(net.vertices.len(), 1);
    assert_eq!(net.wires.len(), 2);
    assert!(net.wires.iter().all(|w| w.closed));
    let mut automatic = vec![trace.clone()];
    let recovered = env.complete_circles(&mut automatic, net).unwrap();
    if bore {
        assert_eq!(automatic.len(), 3);
        assert_eq!(recovered.vertices.len(), 2);
        assert!(recovered
            .wires
            .iter()
            .all(|w| w.closed && w.uses.len() == 2));
        for s in &recovered.clipped(&automatic).unwrap()[1] {
            let [x, y, z] = s.point;
            assert!(x.abs() < 1e-9 && (z - 1. + (1. - y * y) / 16.).abs() < 1e-9);
        }
        return;
    }
    // The solid cylinder covers the return at the middle pose.
    assert_eq!(automatic.len(), 1);
    // x=4(t-1/2), z=-(t-1/2)^2. The two rim visits with source
    // x=±sqrt(1-y²) meet at world x=0, z=1-(1-y²)/16.
    let point = |u| e.point(u, tool.vertices());
    let [l, h] = e.t;
    let x = point(l);
    let y = point(l + (h - l) * 0.25);
    let mut crossing = Vec::new();
    for k in 0..=32 {
        let angle = -FRAC_PI_2 + 0.01 + (PI - 0.02) * k as f64 / 32.;
        let sides = [angle, PI - angle].map(|a| {
            let p = [a.cos(), a.sin(), 0.];
            let u = l + (h - l) * dot(p, y).atan2(dot(p, x)).rem_euclid(TAU) / TAU;
            let t = 0.5 - p[0] / 4.;
            degree::Hit {
                generator: Generator::Edge(i),
                args: [u, 0., t],
                normal: [0., 0., 1.],
                point: path.at(t).unwrap().point(point(u)),
                distance: 0.,
            }
        });
        assert!(norm(sub(sides[0].point, sides[1].point)) < 1e-12);
        crossing.push(degree::Seam {
            kind: degree::SeamKind::Crossing,
            sides,
            point: sides[0].point,
            tangent: [0., 1., angle.sin() / 8.],
        });
    }
    // Remove one interval of the rim trace. Both pinches are still
    // interior to the remaining contact. Their cuts close one edge
    // interval while leaving the other one genuinely open.
    let mut partial = vec![trace[..32].to_vec(), crossing.clone()];
    let net = env.sew(&partial, 0.001).unwrap();
    let net = env.split_circuits(&mut partial, net).unwrap();
    assert_eq!(partial.len(), 4);
    assert_eq!(net.wires.iter().filter(|w| w.closed).count(), 1);
    assert_eq!(net.wires.iter().filter(|w| !w.closed).count(), 2);
    assert_eq!(net.ends.iter().flatten().filter(|v| v.is_none()).count(), 2);
    net.clipped(&partial).unwrap();
    let mut paths = vec![trace, crossing];
    let net = env.sew(&paths, 0.001).unwrap();
    let net = env.split_circuits(&mut paths, net).unwrap();
    assert_eq!(paths.len(), 3);
    assert_eq!(net.vertices.len(), 2);
    assert!(net
        .vertices
        .iter()
        .all(|(v, fan)| fan.len() == 3 && v.gap < 1e-12));
    assert_eq!(net.wires.len(), 3);
    assert!(net.wires.iter().all(|w| w.closed && w.uses.len() == 2));
    net.clipped(&paths).unwrap();
}

#[test]
fn tumble_preserves_fixed_axis_composition() {
    use cad_kernel::trajectory::Motion;
    let pivot = [3.5, -1.25, 7.];
    let controls = [[0., 1., 2.], [3., -4., 5.], [6., 7., 1.], [9., -2., -1.]];
    for rates in [[0.; 3], [TAU, PI, FRAC_PI_2], [-4., 0.75, 1.2]] {
        let path = Trajectory::bezier_tumble(pivot, controls, rates).unwrap();
        for k in -10..111 {
            let t = k as f64 / 100.;
            let s = 1. - t;
            let combine =
                |a: [f64; 4]| std::array::from_fn(|j| (0..4).map(|i| a[i] * controls[i][j]).sum());
            let c = combine([s * s * s, 3. * s * s * t, 3. * s * t * t, t * t * t]);
            let dc = combine([
                -3. * s * s,
                3. * s * (s - 2. * t),
                3. * t * (2. * s - t),
                3. * t * t,
            ]);
            let mut old = Motion::translation(scale(pivot, -1.), [0.; 3]).unwrap();
            for (i, r) in rates.into_iter().enumerate() {
                let mut axis = [0.; 3];
                axis[i] = 1.;
                old = old.then(Motion::rotation(axis, r * t, r).unwrap());
            }
            old = old.then(Motion::translation(c, dc).unwrap());
            let m = path.at(t).unwrap();
            for p in [[0.; 3], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]] {
                assert_eq!(old.point(p), m.point(p));
                assert_eq!(old.velocity(p), m.velocity(p));
            }
        }
    }
}

#[test]
fn recover_a_four_sector_cap_corner() {
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let path =
        Trajectory::bezier_tumble([0.; 3], [[0.; 3], [1.; 3], [2.; 3], [3.; 3]], [0.; 3]).unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
    let hit = |p, d| *env.section(p, d).unwrap().last().unwrap();
    let x = hit([-1., -0.9, 0.9], [-1., 0., 0.]);
    let y = hit([-0.9, -1., 0.9], [0., -1., 0.]);
    let xz = hit([-0.9, -0.8, 1.1], [-1., 0., 1.]);
    let yz = hit([-0.8, -0.9, 1.1], [0., -1., 1.]);
    let mut paths = vec![];
    for (pair, d) in [
        ([x, xz], [0., 1., 0.]),
        ([xz, yz], [1.; 3]),
        ([yz, y], [1., 0., 0.]),
    ] {
        paths.push(
            [0.001, 0.1]
                .map(|t| {
                    env.boundary(pair, [-1. + d[0] * t, -1. + d[1] * t, 1. + d[2] * t])
                        .unwrap()
                        .unwrap()
                })
                .to_vec(),
        );
    }
    let net = env.sew(&paths, 0.01).unwrap();
    let missing = env.departures(&paths, &net, 0.01);
    let absent = missing
        .iter()
        .find(|s| {
            s.sides.iter().any(|h| h.generator == x.generator)
                && s.sides.iter().any(|h| h.generator == y.generator)
        })
        .unwrap();
    assert!(absent.point[2] < 1.);
    assert!(env.intersect(absent.sides, absent.point).unwrap().is_none());
    paths.push(vec![
        *absent,
        env.boundary(absent.sides, [-1., -1., 0.9])
            .unwrap()
            .unwrap(),
    ]);
    let net = env.sew(&paths, 0.01).unwrap();
    assert_eq!(net.vertices.len(), 1);
    assert_eq!(net.vertices[0].1.len(), 4);
    assert!(norm(sub(net.vertices[0].0.point, [-1., -1., 1.])) < 1e-9);
}

#[test]
fn cap_contains_the_extrema_of_an_off_axis_rim() {
    use cad_kernel::geom::Frame;
    let z = [0., 0., 1.];
    let mut profile = build::disc([0.; 3], z, 1.);
    // Put the parameter seam close to a coordinate maximum. The
    // midpoint of the last interval misses the turn on the rim.
    let a = 0.0123_f64;
    profile.loops[0][0] = build::ProfileEdge::Arc {
        frame: Frame::new([0.; 3], z, [a.cos(), a.sin(), 0.]),
        r: 1.,
        span: None,
    };
    let tool = build::prism(&profile, 0., 1.).unwrap();
    let path =
        Trajectory::bezier_tumble([0.; 3], [[0.; 3], z, scale(z, 2.), scale(z, 3.)], [0.; 3])
            .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    for d in [[1., 0., 0.], [-1., 0., 0.], [0., 1., 0.], [0., -1., 0.]] {
        let hits = env.section(scale(d, 1. - 1e-6), z).unwrap();
        assert_eq!(hits.len(), 2);
        assert!((hits[0].distance).abs() < 1e-9);
        assert!((hits[1].distance - 4.).abs() < 1e-9);
        assert!(env.section(scale(d, 1. + 1e-6), z).unwrap().is_empty());
    }
}

#[test]
fn crossing_contacts_exchange_times_on_the_common_edge() {
    use cad_kernel::swept::degree;
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let center = [0., 1., 1.];
    let z = [0.25, -1. / 12., -1. / 12., 0.25];
    let path = Trajectory::bezier_tumble(
        center,
        std::array::from_fn(|i| [i as f64 / 3., 1. + z[i], 1. + z[i]]),
        [0., 0., 1.],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    // The z=1 contact has time 1/2. On y=1, g=0 gives
    // x=sin(t)-2(t-1/2)cos(t). Their intersection reaches the
    // common edge at x=sin(1/2), with both times equal.
    let at = |dt: f64| {
        let t = 0.5 + dt;
        let p = [t.sin() - 2. * dt * t.cos(), 1., 1. - dt * dt];
        let point = path.at(t).unwrap().point(p);
        let sides = [(1, t), (2, 0.5)].map(|(axis, time)| {
            let m = path.at(time).unwrap();
            let p = m.inverse().point(point);
            let (i, f) = tool
                .faces()
                .iter()
                .enumerate()
                .find(|(_, f)| {
                    let a = f.surface.frame();
                    a.z[axis].abs() > 0.99 && (a.o[axis] - 1.).abs() < 1e-10
                })
                .unwrap();
            let frame = f.surface.frame();
            let [u, v, w] = frame.local(p);
            assert!(w.abs() < 1e-12);
            degree::Hit {
                generator: Generator::Face(i),
                point,
                args: [u, v, time],
                normal: m.vector(frame.z),
                distance: 0.,
            }
        });
        degree::Seam {
            kind: degree::SeamKind::Crossing,
            sides,
            point,
            tangent: [1., 0., 0.],
        }
    };
    let reversed = |mut s: degree::Seam| {
        s.sides.swap(0, 1);
        s
    };
    let joint = env
        .junction(&[at(-0.001), reversed(at(0.001))], 0.01)
        .unwrap();
    let expected = path.at(0.5).unwrap().point([0.5_f64.sin(), 1., 1.]);
    assert!(norm(sub(expected, joint.point)) < 1e-9);
    assert!(joint.sectors.iter().all(|s| (s.args[2] - 0.5).abs() < 1e-9));
    assert!(env
        .junction(&[at(0.001), reversed(at(0.002))], 0.01)
        .is_none());
}

#[test]
fn double_contact_of_a_tumbling_plane() {
    use cad_kernel::swept::degree;
    let (s, c) = 0.5_f64.sin_cos();
    let n = [-s, 0., c];
    let tool = build::prism(&build::disc([0.; 3], n, 2.), 0., 1.).unwrap();
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        [0.25, -1. / 12., -1. / 12., 0.25].map(|v| [-s * v, c * v, 0.]),
        [0., 1., 1.],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    let (i, f) = tool
        .faces()
        .iter()
        .enumerate()
        .find(|(_, f)| f.surface.kind() == "plane" && norm(f.surface.frame().o) < 1e-10)
        .unwrap();
    // In coordinates rotated back by half a radian about z, the
    // normal is (sin h cos h, sin² h, cos h) and origin (0,h²,0).
    // Requiring double contact at ±h determines y and z. They tend
    // to zero as the two stationary plane visits coalesce.
    let h = 0.004_f64;
    let (u, v) = h.sin_cos();
    let d = 2. * h * u * u / (2. * u * v + u * u * u / v);
    let y = h * h + d;
    let point = [-s * y, c * y, -d * u * u / v];
    let sides = [0.5 - h, 0.5 + h].map(|t| {
        let m = path.at(t).unwrap();
        let [a, b, z] = f.surface.frame().local(m.inverse().point(point));
        assert!(z.abs() < 1e-12);
        degree::Hit {
            generator: Generator::Face(i),
            point,
            normal: m.vector(n),
            distance: 0.,
            args: [a, b, t],
        }
    });
    let seam = degree::Seam {
        kind: degree::SeamKind::Crossing,
        point,
        tangent: [-s, c, 0.],
        sides,
    };
    let j = env.pinch(seam, 0.001).unwrap();
    assert!(norm(j.point) < 1e-9);
    assert!((j.sectors[0].args[2] - 0.5).abs() < 1e-9);
    assert!(env.pinch(seam, 1e-6).is_none());
}

#[test]
fn a_return_at_a_one_sided_fold() {
    use cad_kernel::swept::degree;
    use cad_kernel::{
        build::ProfileEdge::{Arc, Line},
        geom::{Frame, Surface},
    };
    let normal = [0., -1., 0.];
    let a = [0., 0., -1.];
    let b = [1., 0., -1.];
    let profile = build::Profile {
        origin: a,
        normal,
        names: vec![],
        loops: vec![vec![
            Line { a, b },
            Line {
                a: b,
                b: [1., 0., 0.],
            },
            Arc {
                frame: Frame::new([0.; 3], normal, [1., 0., 0.]),
                r: 1.,
                span: Some([0., FRAC_PI_2]),
            },
            Line {
                a: [0., 0., 1.],
                b: a,
            },
        ]],
    };
    let tool = build::revolve(&profile, [0.; 3], [0., 0., 1.], TAU).unwrap();
    // Translation (s,s²-s³,s), s=t-1/2. At the equator point
    // (0,1,0) the normal acceleration is 2. The sphere's curvature
    // term is 2 and the cylinder's is 1. Only the sphere folds.
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        [
            [-0.5, 3. / 8., -0.5],
            [-1. / 6., -5. / 24., -1. / 6.],
            [1. / 6., 1. / 24., 1. / 6.],
            [0.5, 1. / 8., 0.5],
        ],
        [0.; 3],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
    let station = |c: f64, s: f64, kind| {
        // Cylinder contact fixes x,y. The second visit's contact
        // equation fixes z. Verify both inverse images independently.
        let m = |t: f64| 3. * t * t - 2. * t;
        let r = |t: f64| t * t - t * t * t;
        let y = 1. / m(c).hypot(1.);
        let x = m(c) * y + c;
        let y = y + r(c);
        let point = [x, y, s + m(s) * (y - r(s)) - (x - s)];
        let sides = [(false, c), (true, s)].map(|(ball, t)| {
            let (i, f) = tool
                .faces()
                .iter()
                .enumerate()
                .find(|(_, f)| {
                    matches!(
                        (&f.surface, ball),
                        (Surface::Sphere(..), true) | (Surface::Cylinder(..), false)
                    )
                })
                .unwrap();
            let p = path.at(t + 0.5).unwrap().inverse().point(point);
            let [u, v] = f.surface.inverse(p);
            assert!(norm(sub(f.surface.point([u, v]), p)) < 1e-11);
            assert!(if ball { p[2] >= -1e-12 } else { p[2] <= 1e-12 });
            let n = [p[0], p[1], if ball { p[2] } else { 0. }];
            assert!(dot(n, [1., -m(t), 1.]).abs() < 1e-11);
            degree::Hit {
                generator: Generator::Face(i),
                point,
                args: [u, v, t + 0.5],
                normal: n,
                distance: 0.,
            }
        });
        degree::Seam {
            kind,
            sides,
            point,
            tangent: [1., 0., 0.],
        }
    };
    let cross = station(0.001, -0.000500120072648, degree::SeamKind::Crossing);
    let join = |s| {
        let mut q = station(s, s, degree::SeamKind::Smooth);
        q.sides.swap(0, 1);
        q
    };
    for fan in [[cross, join(0.001)], [join(0.001), cross]] {
        let j = env.junction(&fan, 0.01).unwrap();
        assert!(norm(sub(j.point, [0., 1., 0.])) < 1e-9);
    }
    assert!(env.junction(&[cross, join(-0.001)], 0.01).is_none());
}

#[test]
fn acute_cap_wedge_uses_a_bounded_visibility_probe() {
    // A triangle of slope .01 translated at slope .03 exposes
    // the initial base and the trajectory of the sharp tip.
    // A fixed transverse offset needs ~67 times its length in depth.
    let p = [[0.; 3], [2., 0., 0.], [2., 0.02, 0.]];
    let profile = build::Profile {
        origin: p[0],
        normal: [0., 0., 1.],
        names: vec![],
        loops: vec![(0..3)
            .map(|i| build::ProfileEdge::Line {
                a: p[i],
                b: p[(i + 1) % 3],
            })
            .collect()],
    };
    let tool = build::prism(&profile, -1., 1.).unwrap();
    for slope in [0.03, 0.06] {
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            std::array::from_fn(|i| [i as f64, i as f64 * slope, 0.]),
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
        let starts = env.cap_seeds(&[]);
        let seam = starts.iter().find(|s| norm(s.point) < 1e-10).unwrap();
        let [edge, cap] = seam.sides;
        assert!(matches!(edge.generator, Generator::Edge(_)));
        assert!(matches!(cap.generator, Generator::Start(_)));
        assert!(dot(edge.normal, cap.normal) < -0.998);
        assert!((seam.tangent[2].abs() - 1.).abs() < 1e-10);
        for step in [-0.5, 0.5] {
            let q = env.advance(*seam, step).unwrap().unwrap();
            assert!(norm(sub(q.point, scale(seam.tangent, step))) < 1e-10);
        }
    }
}

#[test]
fn two_returns_on_a_cusp_at_the_start_of_a_tumble() {
    use cad_kernel::swept::degree;
    use cad_kernel::{
        build::ProfileEdge::{Arc, Line},
        geom::Frame,
    };
    let a = [0.; 3];
    let b = [1., 0., 0.];
    let profile = build::Profile {
        origin: a,
        normal: [0., 0., 1.],
        names: vec![],
        loops: vec![vec![
            Line { a, b },
            Line {
                a: b,
                b: [1., 1., 0.],
            },
            Arc {
                frame: Frame::new([0., 1., 0.], [0., 0., -1.], [1., 0., 0.]),
                r: 1.,
                span: Some([0., FRAC_PI_2]),
            },
        ]],
    };
    let tool = build::prism(&profile, -1., 1.).unwrap();
    // Rotate about x and translate by (t,-t²/4,0). The swept tip
    // (t,-t²/4-z sin(t),z cos(t)) intersects both cap faces. Their
    // two equal-time limits at t=0 meet where normal speed vanishes.
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        [
            a,
            [1. / 3., 0., 0.],
            [2. / 3., -1. / 12., 0.],
            [1., -0.25, 0.],
        ],
        [1., 0., 0.],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
    let seeds = env.cap_seeds(&[]);
    let tip = |z: f64| {
        let s = seeds
            .iter()
            .find(|s| {
                s.point[0].abs() < 1e-9
                    && s.point[2] * z > 0.
                    && matches!(s.sides[1].generator, Generator::Start(_))
            })
            .unwrap();
        env.boundary(s.sides, [0., 0., z]).unwrap().unwrap()
    };
    let bottom = tip(-0.001);
    let top = tip(0.001);
    let crossing = |cap: degree::Seam, edge: degree::Seam, y: f64, t: f64| {
        let z = (-0.25 * t * t - y) / t.sin();
        let point = [t, y, z * t.cos()];
        let mut e = edge.sides[0];
        let mut f = cap.sides[1];
        let Generator::Start(i) = f.generator else {
            unreachable!()
        };
        let face = &tool.faces()[i];
        let uv = face.surface.inverse_near(point, [f.args[0], f.args[1]]);
        f.args = [uv[0], uv[1], 0.];
        f.point = face.surface.point(uv);
        f.normal = face.outward(point).unwrap();
        e.args = [z, 0., t];
        let m = path.at(t).unwrap();
        e.point = m.point([0., 0., z]);
        let n = cad_kernel::util::space::cross(m.vector([0., 0., 1.]), m.velocity([0., 0., z]));
        e.normal = scale(n, dot(n, e.normal).signum() / norm(n));
        assert!(norm(sub(point, e.point)) < 1e-10 && norm(sub(point, f.point)) < 1e-10);
        degree::Seam {
            kind: degree::SeamKind::Crossing,
            sides: [f, e],
            point,
            tangent: [1., 0., 0.],
        }
    };
    let t = 0.002_f64;
    let mut fan = [
        bottom,
        crossing(bottom, top, 0., t),
        top,
        crossing(top, bottom, 1. - (1. - t * t).sqrt(), t),
    ];
    for _ in 0..4 {
        let q = env.junction(&fan, 0.01).unwrap();
        assert!(norm(q.point) < 1e-9 && q.gap < 1e-9);
        fan.rotate_left(1);
    }
}

#[test]
fn material_cap_starts_require_two_exposed_sides() {
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let path =
        Trajectory::bezier_tumble([0.; 3], [[0.; 3], [1.; 3], [2.; 3], [3.; 3]], [0.; 3]).unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    let seeds = env.cap_seeds(&[]);
    // Three back faces point against the motion and three front
    // faces point along it. Each triple has three common edges.
    for end in [false, true] {
        let count = seeds
            .iter()
            .filter(|s| {
                s.sides.iter().all(|h| match h.generator {
                    Generator::Start(_) => !end,
                    Generator::End(_) => end,
                    _ => false,
                })
            })
            .count();
        assert_eq!(count, 3);
    }
    // Followed along the whole of its edge, two long, a rim starts nothing.
    let known = seeds
        .iter()
        .map(|s| {
            [-2., 0., 2.].map(|x| Seam { point: add(s.point, scale(s.tangent, x)), ..*s }).to_vec()
        })
        .collect::<Vec<_>>();
    assert!(env.cap_seeds(&known).is_empty());
}

#[test]
fn touching_pieces_share_a_line_only_with_material_identity() {
    let a = build::block([-1., -1., -1.], [0., 0., 1.]).unwrap();
    let b = build::block([0., 0., -1.], [1., 1., 1.]).unwrap();
    let tool = a.joined(&b);
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        std::array::from_fn(|i| [i as f64, -(i as f64), 0.]),
        [0.; 3],
    )
    .unwrap();
    let contacts = |tool: &cad_kernel::topo::Brep| {
        let env = Envelope::new(tool, &path, [0., 1.], 12).unwrap();
        // Between two caps: one of a piece also meets its own moving edge.
        env.cap_seeds(&[])
            .into_iter()
            .filter(|s| s.point[0].hypot(s.point[1]) < 1e-10)
            .filter(|s| s.sides.iter().all(|h| matches!(h.generator, Generator::Start(_))))
            .count()
    };
    // The moving pieces leave an exposed crease between two start
    // faces on the z-axis. Independent ids cannot establish adjacency.
    assert_eq!(contacts(&tool), 0);
    let mut ids = std::collections::BTreeMap::new();
    let mut editor = tool.clone().edit();
    for id in tool.edge_ids() {
        let v = tool.edge(id).v.map(|v| {
            let [x, y, z] = tool.vertex(v).p;
            if x == 0. && y == 0. {
                *ids.entry(z.to_bits()).or_insert(v)
            } else {
                v
            }
        });
        editor.set_edge_ends(id, v);
    }
    let joined = editor.finish();
    assert_eq!(contacts(&joined), 1);
    // The carried line is interior at t=0.49. The two records have
    // opposite jumps at the same (u,t). Only the identified line
    // permits cancellation independently of the section direction.
    let events = |b: &cad_kernel::topo::Brep| {
        let e = Envelope::new(b, &path, [0., 1.], 12).unwrap();
        e.events([1.47, -1.47, 0.], [1., 1., 0.])
            .unwrap()
            .into_iter()
            .filter(|h| h.distance.abs() < 1e-10)
            .count()
    };
    assert_eq!(events(&tool), 2);
    assert_eq!(events(&joined), 0);

    // The same cancellation must hold over the whole origin box,
    // even where the numerical classifier is never called.
    let select = |b: &cad_kernel::topo::Brep| {
        let env = Envelope::new(b, &path, [0., 1.], 12).unwrap();
        let index = env.section_index(7).unwrap();
        let cover = index
            .isolate_adaptive(
                [1.47, -1.47, 0.13],
                [1.471, -1.469, 0.131],
                [1., 1., 0.],
                0,
                50000,
            )
            .unwrap();
        cover.select_regions(0, 0).pop().unwrap().visits
    };
    assert!(matches!(
        select(&tool),
        Err(cad_kernel::swept::degree::SelectionIssue::Depth(_))
    ));
    let stack = select(&joined).unwrap();
    assert_eq!(stack.len(), 2);
    assert!(stack.iter().all(|v| v.exposed()));
}

#[test]
fn an_intermediate_tool_hides_part_of_an_existing_seam() {
    hidden_interval(0.03, false);
}

#[test]
fn a_short_hidden_interval_splits_a_previously_sewn_trace() {
    // Cut separation is 96 source tolerances. The interior probes
    // lie less than 20 source tolerances from the corners.
    hidden_interval(0.000024, true);
}

fn hidden_interval(r: f64, narrow: bool) {
    // The forward block's start cap x=0 and the trailing block's
    // swept side y=0 intersect on the z axis. Between two exposed
    // samples the swept ball covers exactly -r < z < r.

    let tool = build::block([0., -1., -1.], [1., 1., 1.])
        .unwrap()
        .joined(&build::block([-4., -1., -1.], [-3., 0., 1.]).unwrap())
        .joined(&build::sphere([-2., 0., 0.], [0., 1., 0.], r).unwrap());
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
    let env = env.with_source_uncertainty(5e-7).unwrap();
    let cap = env.section([0., 0.3, 0.15], [1., 0., 0.]).unwrap()[0];
    let side = *env
        .section([-0.6, 0., 0.15], [0., 1., 0.])
        .unwrap()
        .last()
        .unwrap();
    let mut paths = vec![[-0.15, 0.15]
        .map(|z| env.intersect([cap, side], [0., 0., z]).unwrap().unwrap())
        .to_vec()];
    for sign in [-1., 1.] {
        let ball = *env
            .section([-0.2, r / 30., 0.], [0., 0., sign])
            .unwrap()
            .last()
            .unwrap();
        for (other, dir) in [(cap, [0., 1., 0.]), (side, [-1., 0., 0.])] {
            let mut arc = [r * 0.1, r / 300.].map(|d| {
                let p = [dir[0] * d, dir[1] * d, sign * r];
                env.intersect([other, ball], p).unwrap().unwrap()
            });
            if dot(arc[0].tangent, dir) > 0. {
                arc.reverse()
            }
            paths.push(arc.to_vec());
        }
    }
    let net = env.sew(&paths, r / 30.).unwrap();
    let net = env.bridge_short_trims(&mut paths, net, 0.001).unwrap();
    let net = if narrow {
        assert_eq!(paths.len(), 5);
        env.close_intervals(&mut paths, net, 0.001).unwrap()
    } else {
        net
    };
    assert_eq!(paths.len(), 6);
    let clipped = net.clipped(&paths).unwrap();
    assert!((clipped[0].last().unwrap().point[2] + r).abs() < 1e-9);
    assert!((clipped[5][0].point[2] - r).abs() < 1e-9);
    assert_eq!(
        net.vertices
            .iter()
            .filter(|(_, fan)| fan.len() == 3)
            .count(),
        2
    );
}

#[test]
fn cylinder_return_meets_the_time_boundary_at_a_fold() {
    use cad_kernel::geom::Surface;
    use cad_kernel::swept::degree;
    let b = build::prism(&build::disc([0.; 3], [0., 0., 1.], 1.), -1., 1.).unwrap();
    let (i, f) = b
        .faces()
        .iter()
        .enumerate()
        .find(|(_, f)| matches!(f.surface, Surface::Cylinder(..)))
        .unwrap();
    let p = [0., 1., 0.];
    // Pivot displacement (t+t²/2,t²/2,0), turn by t around X.
    // At t=0 contact along the cylinder requires x-yz=0.
    // At its top the normal acceleration and the curvature term
    // agree. The tangential acceleration makes this a simple root.
    let motion = Trajectory::bezier_tumble(
        p,
        [
            [0., 1., 0.],
            [1. / 3., 1., 0.],
            [5. / 6., 7. / 6., 0.],
            [1.5, 1.5, 0.],
        ],
        [1., 0., 0.],
    )
    .unwrap();
    let env = Envelope::new(&b, &motion, [0., 1.], 16).unwrap();
    let seed = |x: f64, generator| {
        let y = (1. - x * x).sqrt();
        let point = [x, y, x / y];
        let [u, v] = f.surface.inverse(point);
        degree::Hit {
            generator,
            point,
            args: [u, v, 0.],
            normal: [x, y, 0.],
            distance: 0.,
        }
    };
    let arc = |x, kind| {
        let a = seed(x, Generator::Start(i));
        let b = seed(x, Generator::Face(i));
        degree::Seam {
            kind,
            point: a.point,
            sides: if kind == degree::SeamKind::Cap {
                [b, a]
            } else {
                [a, b]
            },
            tangent: [0.; 3],
        }
    };
    let x = arc(0.001, degree::SeamKind::Crossing);
    let y = arc(-0.002, degree::SeamKind::Cap);
    let r = env.junction(&[x, y], 0.01).unwrap();
    assert!(norm(sub(r.point, p)) < 1e-9);
    assert!(env.junction(&[x, y], 1e-5).is_none());
}

#[test]
fn axial_sections_of_an_annular_sweep_respect_both_trim_loops() {
    let disc = |r| build::disc([0.; 3], [0., 0., 1.], r);
    let mut profile = disc(5.);
    profile.loops.extend(disc(2.).loops);
    let tool = build::prism(&profile, -1., 1.).unwrap();
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        std::array::from_fn(|i| [0., 0., i as f64]),
        [0.; 3],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    // Cross the cap through the bore, the annulus and the exterior.
    // Include both signed zeros at the circle seam and the exact
    // ordinates of the two extrema of the bore, away from its rim.
    for y in [-2., -1e-12, -0., 0., 1e-12, 2., 3.] {
        for x in [-5.1, -4.1, -2.1, -1.9, -0.5, 0.5, 1.9, 2.1, 4.1, 5.1] {
            let r2 = x * x + y * y;
            let hits = env.section([x, y, -3.], [0., 0., 1.]).unwrap();
            if 4. < r2 && r2 < 25. {
                assert_eq!(hits.len(), 2, "{x} {y}");
                assert!((hits[0].distance - 2.).abs() < 1e-9);
                assert!((hits[1].distance - 7.).abs() < 1e-9);
            } else {
                assert!(hits.is_empty(), "{x} {y}");
            }
        }
    }
}

#[test]
fn oblique_sections_recover_cap_and_moving_edge_in_either_order() {
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let path = slide();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    // At the moving edge x = 1 + 6t, y = 1. The oblique line
    // changes both the source coordinate and the time parameter.
    let start = [-1., -0.2, 0.6];
    let side = [4., 1., -0.3];
    for direction in [1., -1.] {
        let ray = scale(sub(side, start), direction);
        let hits = env.section([1.5, 0.4, 0.15], ray).unwrap();
        assert_eq!(hits.len(), 2);
        let cap = usize::from(direction < 0.);
        assert!(matches!(hits[cap].generator, Generator::Start(_)));
        assert!(norm(sub(hits[cap].point, start)) < 1e-10);
        let edge = hits[1 - cap];
        assert!(matches!(edge.generator, Generator::Edge(_)));
        assert!(norm(sub(edge.point, side)) < 1e-10);
        assert!((edge.args[2] - 0.5).abs() < 1e-10);
    }
}

#[test]
fn contact_row_reused_across_oblique_lines() {
    let tool = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
    let path = slide();
    for intervals in [7, 16] {
        let env = Envelope::new(&tool, &path, [0.125, 0.875], intervals).unwrap();
        for (x, z) in [(2.75, 0.2), (3.2, -0.31)] {
            for dx in [-0.4, 0., 0.37] {
                let hits = env.section([x, 0., z], [dx, 1., 0.]).unwrap();
                assert_eq!(hits.len(), 2);
                for (h, sign) in hits.iter().zip([-1., 1.]) {
                    assert!(matches!(h.generator, Generator::Face(_)));
                    let y = sign * (1. - z * z).sqrt();
                    let px = x + dx * y;
                    assert!(norm(sub(h.point, [px, y, z])) < 1e-9);
                    assert!((h.args[2] - px / 6.).abs() < 1e-9);
                }
            }
        }
    }
}

#[test]
fn two_exit_visibility_distinguishes_distant_and_covering_components() {
    // At x=4 the two unit balls have separate material times. Their
    // swept cylinders intersect at y=0, z=0.8. The third ball either
    // adds a disjoint interval above the seam or covers it.
    let ball = |x, y, z, r| build::sphere([x, y, z], [0., 0., 1.], r).unwrap();
    let pair = ball(0., -0.6, 0., 1.).joined(&ball(3., 0.6, 0., 1.));
    let path = slide();
    // With the polar axis parallel to the bisector, the two hits
    // of the third sphere can both be singular in UV.
    for axis in [[0., 1., 0.], [0., 0., 1.]] {
        for z in [2., 0.8] {
            let tool = pair.joined(&build::sphere([1.5, 0., z], axis, 0.15).unwrap());
            for intervals in [13, 24] {
                let env = Envelope::new(&tool, &path, [0., 1.], intervals).unwrap();
                for x in [3.6, 4., 5.5] {
                    let top = |y| {
                        *env.section([x, y, 0.], [0., 0., 1.])
                            .unwrap()
                            .last()
                            .unwrap()
                    };
                    let (a, b) = (top(-0.25), top(0.25));
                    for order in [[a, b], [b, a]] {
                        let seam = env.intersect(order, [x, 0., 0.81]).unwrap();
                        assert_eq!(seam.is_some(), z > 1.);
                        if let Some(s) = seam {
                            assert!(norm(sub(s.point, [x, 0., 0.8])) < 1e-9);
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn a_disjoint_layer_above_two_edge_sweeps_does_not_hide_their_crossing() {
    // The first block contributes the top, the next the right side.
    // Their outward bisector passes through the third block in both
    // cases, but only one of those intervals covers the crossing.
    let block = |lo, hi| build::block(lo, hi).unwrap();
    let pair = block([0., -1.4, -1.], [0.5, 1., 0.]).joined(&block([3., -1., -1.3], [3.5, 0., 1.]));
    let path = slide();
    for y in [-0.1, 0.5] {
        let tool = pair.joined(&block([1., y, y - 0.05], [1.5, y + 0.12, y + 0.2]));
        let env = Envelope::new(&tool, &path, [0., 1.], 17).unwrap();
        let exit = |p, d| *env.section(p, d).unwrap().last().unwrap();
        let top = exit([4., 0.3, -0.2], [0., 0., 1.]);
        let side = exit([4., -0.2, 0.3], [0., 1., 0.]);
        for order in [[top, side], [side, top]] {
            let seam = env.intersect(order, [4., 0.01, 0.01]).unwrap();
            assert_eq!(seam.is_some(), y > 0.);
            if let Some(s) = seam {
                assert!(norm(sub(s.point, [4., 0., 0.])) < 1e-9);
            }
        }
    }
}

#[test]
fn default_sweep_builds_periodic_solids_and_preserves_the_bore() {
    use cad_kernel::{sweeps::sweep, volume, Located, Place};
    // Strongly nonuniform speed can obscure the cap minima. Replacing
    // the pacing must preserve the original pivot and endpoints.
    let path = Trajectory::bezier_tumble(
        [-2., 5., -1.],
        [0., 0.75, 2.25, 3.].map(|x| [x - 2., 5., -1.]),
        [0.; 3],
    )
    .unwrap();
    let axis = [1., 0., 0.];
    let ball = |x| build::sphere([x, 0., 0.], axis, 1.).unwrap();
    let pair = ball(0.).joined(&ball(4.));
    let ring = build::torus([0.; 3], axis, 2., 1.).unwrap();
    // The two capsules have a spherical lens in common. The ring
    // keeps both cylindrical walls for the entire stroke.
    for (source, span, faces, expected, middle) in [
        (
            &pair,
            [0., 1.],
            6,
            2. * PI * (3. + 4. / 3.) - 5. * PI / 12.,
            Place::In,
        ),
        (&ring, [1., 0.], 4, 4. * PI * PI + 24. * PI, Place::Out),
    ] {
        let solid = sweep(source, &path, span, 1e-8).unwrap().built().unwrap();
        solid.check(1e-8).unwrap();
        assert_eq!(solid.faces().len(), faces);
        assert_eq!(solid.lumps().len(), 1);
        assert!((volume(&solid) - expected).abs() < 1e-9);
        let query = Located::new(&solid, 1e-8);
        assert_eq!(query.solid_place([1.5, 0., 0.]), middle);
    }
}

#[test]
fn default_sweep_preserves_proved_pinches_and_the_work_budget() {
    use cad_kernel::{
        swept::closed::{closed_within, Unbuilt, BUDGET},
        util::meter::{Budget, Stage},
        Kind, Witness,
    };
    let ball = |x| build::sphere([x, 0., 0.], [1., 0., 0.], 1.).unwrap();
    let pair = ball(0.).joined(&ball(8.));
    let path = slide();
    let run = |budget| closed_within(&pair, &path, [0., 1.], 0.001, 1e-8, budget);
    let Err(Unbuilt::Failed(error)) = run(BUDGET) else {
        panic!("expected a point pinch");
    };
    assert_eq!(error.kind, Kind::NotManifold);
    assert!(matches!(error.witness, Some(Witness::Point([7., 0., 0.]))));
    let mut limits = BUDGET.0;
    limits[Stage::Judge as usize] = 0;
    assert!(matches!(
        run(Budget(limits)),
        Err(Unbuilt::Budget {
            stage: Stage::Judge,
            ..
        })
    ));
}
