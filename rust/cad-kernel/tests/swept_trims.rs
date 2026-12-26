//! How the trims of a sweep are searched again where they stay open, and
//! what is contracted once they close.
use cad_kernel::{
    swept::degree::{
        tracing::{canonicalize, improves, same_lift, score, Region},
        EndUse,
        Generator::{Edge, Face},
        Hit, Junction, Network, Seam, SeamKind, Wire,
    },
    util::space::add,
};
use std::f64::consts::TAU;

#[test]
fn local_search_follows_distant_neighbors_and_allows_new_pairs_near_tips() {
    let hit = |i| Hit {
        generator: Face(i),
        args: [0.; 3],
        normal: [0., 1., 0.],
        point: [0.; 3],
        distance: 0.,
    };
    let arm = |i| {
        let q = Seam {
            point: [10. * i as f64, 0., 0.],
            tangent: [1., 0., 0.],
            kind: SeamKind::Crossing,
            sides: [hit(i), hit(i + 1)],
        };
        vec![
            q,
            Seam {
                point: add(q.point, [10., 0., 0.]),
                ..q
            },
        ]
    };
    let paths = (0..4).map(arm).collect();
    let vertices = (0..4)
        .map(|arc| {
            let joint = Junction {
                point: [10. * (arc + 1) as f64, 0., 0.],
                gap: 0.,
                sectors: vec![],
            };
            let mut fan = vec![EndUse {
                arc,
                last: true,
                side: 0,
            }];
            if arc < 3 {
                fan.push(EndUse {
                    arc: arc + 1,
                    last: false,
                    side: 0,
                });
            }
            (joint, fan)
        })
        .collect();
    let mut trace = (
        paths,
        Network {
            vertices,
            ends: vec![
                [None, Some(0)],
                [Some(0), Some(1)],
                [Some(1), Some(2)],
                [Some(2), Some(3)],
            ],
            wires: vec![],
        },
    );
    let region = Region::around_open_ends(&trace).unwrap();
    assert!(region.contains([30., 0., 0.], [hit(3), hit(2)]));
    assert!(!region.contains([30., 0., 0.], [hit(3), hit(4)]));
    assert!(region.contains([0.01, 0., 0.], [hit(8), hit(9)]));
    trace.1.ends[0][0] = Some(3);
    assert!(Region::around_open_ends(&trace).is_none());
}

#[test]
fn collapsed_edge_loop_preserves_the_continuing_sector() {
    let hit = |generator| Hit {
        generator,
        args: [0., 0., 1.],
        normal: [0., 0., 1.],
        point: [0.; 3],
        distance: 0.,
    };
    let (edge, f, g) = (hit(Edge(1)), hit(Face(2)), hit(Face(3)));
    let seam = |a, b| Seam {
        kind: SeamKind::Tangent,
        sides: [a, b],
        point: [0.; 3],
        tangent: [1., 0., 0.],
    };
    let end = |arc, last, side| EndUse { arc, last, side };
    let fan = vec![
        end(0, true, 1),
        end(0, false, 0),
        end(1, false, 0),
        end(2, true, 0),
    ];
    let vertex = Junction {
        sectors: vec![f, edge, f, g],
        point: [0.; 3],
        gap: 0.,
    };
    let net = Network {
        vertices: vec![(vertex, fan)],
        ends: vec![[Some(0); 2], [Some(0), None], [None, Some(0)]],
        wires: vec![
            Wire {
                generator: Edge(1),
                closed: true,
                uses: vec![end(0, false, 0)],
            },
            Wire {
                generator: Face(2),
                closed: false,
                uses: vec![end(1, true, 0), end(0, false, 1), end(2, true, 1)],
            },
            Wire {
                generator: Face(3),
                closed: false,
                uses: vec![end(2, false, 0), end(1, false, 1)],
            },
        ],
    };
    let paths = vec![
        vec![seam(edge, f); 2],
        vec![seam(f, g); 2],
        vec![seam(g, f); 2],
    ];
    for interior in [false, true] {
        let mut p = paths.clone();
        if interior {
            p[0].insert(1, seam(edge, f));
        } else {
            p[0][0].sides[0].args[0] += TAU;
        }
        let (kept, _) = canonicalize((p, net.clone())).unwrap();
        assert_eq!(kept.len(), 3);
    }
    // The face was solved for at each end, to a tolerance.
    let mut paths = paths;
    paths[0][1].sides[1].args[0] += 1.2e-12;
    let (p, n) = canonicalize((paths, net)).unwrap();
    assert_eq!(p.len(), 2);
    assert_eq!(n.vertices[0].1, vec![end(0, false, 0), end(1, true, 0)]);
    assert_eq!(n.wires.len(), 2);
    assert_eq!(n.wires[0].uses, vec![end(0, true, 0), end(1, true, 1)]);
    assert_eq!(score(&n), (2, 2));
    assert!(!same_lift(f, g));
    assert!(!same_lift(
        f,
        Hit {
            args: [TAU, 0., 1.],
            ..f
        }
    ));
}

#[test]
fn closure_is_scored_after_ordering_with_a_stable_tie_break() {
    // The old grid exchange improved the intermediate count
    // (179 -> 140) but regressed final closure (31 -> 45).
    let network = |ends, open| Network {
        vertices: vec![],
        ends: (0..ends).map(|_| [None, Some(0)]).collect(),
        wires: (0..open)
            .map(|_| Wire {
                generator: Face(0),
                closed: false,
                uses: vec![],
            })
            .collect(),
    };
    let best = network(31, 31);
    assert!(!improves(&best, &network(45, 45)));
    assert!(!improves(&best, &network(31, 31)));
    assert!(improves(&best, &network(31, 30)));
    assert!(improves(&best, &network(30, 31)));
    assert_ne!(score(&network(0, 1)), (0, 0));
}

#[test]
fn a_crossing_of_no_length_is_contracted_among_five_sectors() {
    let hit = |generator| Hit {
        generator,
        args: [0., 0., 1.],
        normal: [0., 0., 1.],
        point: [0.; 3],
        distance: 0.,
    };
    let (edge, f, g, h) = (hit(Edge(1)), hit(Face(2)), hit(Face(3)), hit(Face(4)));
    let seam = |kind, a, b| Seam { kind, sides: [a, b], point: [0.; 3], tangent: [1., 0., 0.] };
    let end = |arc, last, side| EndUse { arc, last, side };
    let paths = vec![
        vec![seam(SeamKind::Crossing, f, edge); 2],
        vec![seam(SeamKind::Crossing, f, g); 2],
        vec![seam(SeamKind::Crossing, g, h); 2],
        vec![seam(SeamKind::Crossing, h, f); 2],
    ];
    let fan = vec![
        end(1, false, 0),
        end(2, false, 0),
        end(3, false, 0),
        end(0, false, 0),
        end(0, true, 1),
    ];
    let sectors = vec![f, g, h, f, edge];
    let wire = |generator, closed, uses| Wire { generator, closed, uses };
    let net = Network {
        vertices: vec![(Junction { sectors, point: [0.; 3], gap: 0. }, fan)],
        ends: vec![[Some(0); 2], [Some(0), None], [Some(0), None], [Some(0), None]],
        wires: vec![
            wire(Edge(1), true, vec![end(0, false, 1)]),
            wire(Face(2), false, vec![end(1, true, 0), end(0, false, 0), end(3, false, 1)]),
            wire(Face(3), false, vec![end(2, true, 0), end(1, false, 1)]),
            wire(Face(4), false, vec![end(3, true, 0), end(2, false, 1)]),
        ],
    };
    let (p, n) = canonicalize((paths, net)).unwrap();
    assert_eq!(p.len(), 3);
    let (v, uses) = &n.vertices[0];
    assert_eq!(uses.len(), 3);
    assert_eq!(v.sectors.len(), 3);
    assert!(v.sectors.iter().all(|s| s.generator != Edge(1)));
    assert!(n.wires.iter().all(|w| w.generator != Edge(1)));
}
