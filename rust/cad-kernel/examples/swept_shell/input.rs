//! Read a traced network saved by the analytical example.
use cad_kernel::{
    swept::degree::{Generator, Hit, Seam, SeamKind},
    V,
};
use std::collections::BTreeMap;

pub struct Traced {
    pub arcs: Vec<Vec<Seam>>,
    /// Per wire, its generator and directed uses (arc, side, reversed).
    pub wires: Vec<(Generator, Vec<(usize, usize, bool)>)>,
    /// Vertex id at the first and last station of each arc.
    pub ends: Vec<[usize; 2]>,
    pub points: Vec<V>,
}

fn generator(s: &str) -> Generator {
    let (name, rest) = s.trim_matches('"').split_once('(').unwrap();
    let i = rest.trim_end_matches(')').parse().unwrap();
    match name {
        "Start" => Generator::Start(i),
        "End" => Generator::End(i),
        "Edge" => Generator::Edge(i),
        "Face" => Generator::Face(i),
        _ => panic!("unexpected generator {s}"),
    }
}

pub fn read(dir: &str) -> Traced {
    let text = |name: &str| std::fs::read_to_string(format!("{dir}/{name}")).unwrap();
    let mut arcs: Vec<Vec<Seam>> = vec![];
    for line in text("traces.csv").lines().skip(1) {
        let c: Vec<&str> = line.split(',').collect();
        let n = |i: usize| c[i].parse::<f64>().unwrap();
        let v = |i: usize| [n(i), n(i + 1), n(i + 2)];
        let i: usize = c[0].parse().unwrap();
        while arcs.len() <= i {
            arcs.push(vec![]);
        }
        let point = v(2);
        let hit = |g: usize, uv: usize, normal: usize| Hit {
            generator: generator(c[g]),
            args: [n(uv), n(uv + 1), n(g + 1)],
            normal: v(normal),
            point,
            distance: 0.,
        };
        arcs[i].push(Seam {
            kind: match c[1] {
                "Crossing" => SeamKind::Crossing,
                "Tangent" => SeamKind::Tangent,
                "Smooth" => SeamKind::Smooth,
                "Cap" => SeamKind::Cap,
                "Boundary" => SeamKind::Boundary,
                x => panic!("{x}"),
            },
            sides: [hit(5, 10, 14), hit(7, 12, 17)],
            point,
            tangent: v(20),
        });
    }
    let mut wires: BTreeMap<usize, (Generator, Vec<_>)> = BTreeMap::new();
    for line in text("wires.csv").lines().skip(1) {
        let c: Vec<&str> = line.split(',').collect();
        assert_eq!(c[2], "true", "open wire");
        wires
            .entry(c[0].parse().unwrap())
            .or_insert_with(|| (generator(c[1]), vec![]))
            .1
            .push((c[3].parse().unwrap(), c[4].parse().unwrap(), c[5] == "true"));
    }
    let mut ends = vec![[usize::MAX; 2]; arcs.len()];
    let mut points = vec![];
    for line in text("vertices.csv").lines().skip(1) {
        let c: Vec<&str> = line.split(',').collect();
        let i: usize = c[0].parse().unwrap();
        let n = |i: usize| c[i].parse::<f64>().unwrap();
        while points.len() <= i {
            points.push([0.; 3]);
        }
        points[i] = [n(1), n(2), n(3)];
        ends[c[5].parse::<usize>().unwrap()][usize::from(c[6] == "true")] = i;
    }
    Traced { arcs, wires: wires.into_values().collect(), ends, points }
}
