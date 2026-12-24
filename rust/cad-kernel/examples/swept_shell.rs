//! Construct the boundary of a sweep from its traced trim network.
//! cargo run --release --example swept_shell -- NETWORK_DIR
#[path = "swept_shell/chart.rs"]
mod chart;
#[path = "swept_shell/input.rs"]
mod input;
#[path = "swept_shell/piece.rs"]
mod piece;
#[path = "swept_shell/refine.rs"]
mod refine;
#[path = "swept_shell/region.rs"]
mod region;
#[path = "swept_shell/shell.rs"]
mod shell;
#[path = "swept_shell/source.rs"]
mod source;
#[path = "swept_shell/spline.rs"]
mod spline;
#[path = "swept_shell/tensor.rs"]
mod tensor;
use cad_kernel::{swept::degree::Generator, trajectory::Trajectory, util};
use piece::*;
use std::{collections::BTreeMap, f64::consts::*, time::Instant};

fn main() -> Result<(), String> {
    let dir = std::env::args().nth(1).unwrap();
    let only: Option<String> = std::env::args().nth(2);
    let now = Instant::now();
    let text = std::fs::read_to_string(format!("{dir}/boat.json")).unwrap();
    let boat = cad_kernel::swept::dump::read(&text)?;
    let path = Trajectory::bezier_tumble(
        [0., 0., 15.],
        [[0., 0., 15.], [80., 0., 15.], [120., 80., 75.], [200., 80., 75.]],
        [TAU, PI, FRAC_PI_2],
    )?;
    let mut net = input::read(&dir);
    eprintln!("read {} arcs {} wires {:?}", net.arcs.len(), net.wires.len(), now.elapsed());
    let src = source::Source::new(&boat, &path);
    let start = Instant::now();
    // A ring that takes a stretch twice is cut from its pinch, which
    // may lie closer to the far side than the tracer's stations.
    let mut least = vec![0; net.arcs.len()];
    for (_, uses) in &net.wires {
        let mut seen: Vec<usize> = uses.iter().map(|u| u.0).collect();
        seen.sort();
        if seen.windows(2).any(|w| w[0] == w[1]) {
            seen.iter().for_each(|&i| least[i] = 100);
        }
    }
    let refined = util::par::indices(net.arcs.len(), |i| refine::arc(&src, &net.arcs[i], 1e-4, least[i]));
    let before: usize = net.arcs.iter().map(|a| a.len()).sum();
    net.arcs = refined.iter().map(|r| r.0.clone()).collect();
    eprintln!(
        "stations {before} to {} in {:?}, worst residual {:.2e}",
        net.arcs.iter().map(|a| a.len()).sum::<usize>(),
        start.elapsed(),
        refined.iter().map(|r| r.1).fold(0., f64::max)
    );
    if std::env::var_os("GAPS").is_some() {
        let mut v: Vec<_> = refined.iter().enumerate().map(|(i, r)| (r.1, i, r.0.len(), r.2)).collect();
        v.sort_by(|a, b| b.0.total_cmp(&a.0));
        for (e, i, n, start) in v.iter().take(30) {
            let l = &net.arcs[*i];
            println!("{e:.2e} start {start:.2e} arc {i} {n} {:?} {:?} {:?}", l[0].kind, l[0].sides[0].generator, l[0].sides[1].generator);
        }
        return Ok(());
    }
    let start = Instant::now();
    let mut wires: Vec<(Generator, Ring)> = net
        .wires
        .iter()
        .map(|(g, uses)| {
            let one = |&(arc, side, reversed)| Use { arc, side, reversed, lo: 0, hi: net.arcs[arc].len() - 1 };
            (*g, uses.iter().map(one).collect())
        })
        .collect();
    let shells = shell::orient(&src, &net.arcs, &mut wires);
    let mut count: BTreeMap<usize, usize> = BTreeMap::new();
    shells.iter().for_each(|s| *count.entry(*s).or_default() += 1);
    eprintln!("shells of {:?} rings", count.values().collect::<Vec<_>>());
    let mut by: BTreeMap<String, (Generator, Vec<Ring>)> = BTreeMap::new();
    for (g, ring) in wires {
        by.entry(format!("{g:?}")).or_insert((g, vec![])).1.push(ring);
    }
    let all: Vec<_> = by.into_iter().filter(|(k, _)| only.as_ref().is_none_or(|o| o == k)).map(|x| x.1).collect();
    let grouped = util::par::indices(all.len(), |i| {
        let (g, rings) = all[i].clone();
        shell::pieces(&src, &net.arcs, g, rings).ok_or_else(|| format!("{g:?}: cannot place its holes"))
    });
    let mut pieces = vec![];
    for g in grouped {
        match g {
            Ok(p) => pieces.extend(p),
            Err(e) => eprintln!("FAILED {e}"),
        }
    }
    eprintln!(
        "{} regions, {} with holes ({}) in {:?}",
        pieces.len(),
        pieces.iter().filter(|p| p.rings.len() > 1).count(),
        pieces.iter().map(|p| p.rings.len() - 1).sum::<usize>(),
        start.elapsed()
    );
    if std::env::var_os("GROUP").is_some() {
        return Ok(());
    }
    let curved: Vec<usize> =
        (0..pieces.len()).filter(|&i| matches!(pieces[i].generator, Generator::Face(_) | Generator::Edge(_))).collect();
    let start = Instant::now();
    let out = util::par::indices(curved.len(), |k| {
        let piece = pieces[curved[k]].clone();
        let begin = Instant::now();
        let mut m = Material::new(&src, piece.generator);
        let mut arcs = Arcs { traced: &net.arcs, cuts: vec![] };
        m.side = side(&m, &arcs, &piece);
        let r = shell::solve(&m, &mut arcs, piece, 4e-4, 9);
        (r, begin.elapsed())
    });
    let mut cpu = std::time::Duration::ZERO;
    let mut lines = vec![];
    let mut total = [0; 2];
    let mut faces = 0;
    for (k, (r, time)) in out.iter().enumerate() {
        cpu += *time;
        let g = pieces[curved[k]].generator;
        match r {
            Ok(leaves) => {
                let n: usize = leaves.iter().map(|l| l.fit.active.iter().filter(|a| **a).count()).sum();
                total[usize::from(matches!(g, Generator::Face(_)))] += n;
                faces += leaves.len();
                lines.push((n, format!("{n} {g:?} {} faces {time:.1?} {:?}", leaves.len(), leaves.iter().map(|l| (l.fit.bases[0].len(), l.fit.bases[1].len())).collect::<Vec<_>>())));
            }
            Err(e) => eprintln!("FAILED {e} {time:.1?}"),
        }
    }
    lines.sort();
    lines.iter().rev().for_each(|l| println!("{}", l.1));
    eprintln!("{faces} faces, controls: edges {} contacts {}, cpu {cpu:.1?}, wall {:.1?}", total[0], total[1], start.elapsed());
    Ok(())
}
