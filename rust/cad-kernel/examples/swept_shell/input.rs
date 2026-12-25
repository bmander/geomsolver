//! Read a traced network saved by the prototype (brep-bench 6aa39812).
use cad_kernel::{
    swept::degree::{EndUse, Generator, Hit, Network, Seam, SeamKind, Wire},
};
use std::collections::BTreeMap;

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

pub fn read(dir: &str) -> (Vec<Vec<Seam>>, Network) {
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
    let mut wires: BTreeMap<usize, Wire> = BTreeMap::new();
    for line in text("wires.csv").lines().skip(1) {
        let c: Vec<&str> = line.split(',').collect();
        wires
            .entry(c[0].parse().unwrap())
            .or_insert_with(|| Wire { generator: generator(c[1]), closed: c[2] == "true", uses: vec![] })
            .uses
            .push(EndUse { arc: c[3].parse().unwrap(), side: c[4].parse().unwrap(), last: c[5] == "true" });
    }
    (arcs, Network { vertices: vec![], ends: vec![], wires: wires.into_values().collect() })
}
