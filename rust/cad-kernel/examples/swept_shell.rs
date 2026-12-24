//! Construct the boundary of a sweep from its traced trim network.
//! cargo run --release --example swept_shell -- NETWORK_DIR
#[path = "swept_shell/assemble.rs"]
mod assemble;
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
#[path = "swept_shell/spur.rs"]
mod spur;
#[path = "swept_shell/tensor.rs"]
mod tensor;
#[path = "swept_shell/widen.rs"]
mod widen;
use cad_kernel::{swept::degree::Generator, trajectory::Trajectory, util};
use piece::*;
use std::{collections::BTreeMap, f64::consts::*, time::Instant};

fn main() -> Result<(), String> {
    let dir = std::env::args().nth(1).unwrap();
    if let Ok(file) = std::env::var("BODY") {
        let body = cad_kernel::swept::dump::read(&std::fs::read_to_string(&file).unwrap())?;
        let mut off = body.misfits(4e-4);
        off.sort_by(|a, b| b.1.total_cmp(&a.1));
        eprintln!("{} misfits", off.len());
        off.iter().take(40).for_each(|m| eprintln!("{:.2e} {}", m.1, m.0));
        let mut tol: Vec<(f64, usize)> = body.edges().iter().enumerate().map(|(i, e)| (e.tol(), i)).collect();
        tol.sort_by(|a, b| b.0.total_cmp(&a.0));
        eprintln!("edge gaps {:.1e} {:.1e} {:.1e} {:.1e}", tol[0].0, tol[10].0, tol[100].0, tol[1000].0);
        for (e, i) in tol.iter().take(25) {
            let edge = &body.edges()[*i];
            let users: Vec<_> = body.faces().iter().enumerate().filter(|f| f.1.loops.iter().flatten().any(|c| c.edge.index() == *i)).map(|f| format!("{} {}", f.0, f.1.name)).collect();
            eprintln!("{e:.1e} edge {i} span {:.4} from {:.3?} {users:?}", edge.t[1], edge.point(edge.t[0], body.vertices()));
        }
        let flux = cad_kernel::props::fluxes(&body);
        for s in body.connected_shells() {
            let mut b = cad_kernel::geom::EMPTY;
            for c in s.iter().flat_map(|&f| body[f].loops.iter().flatten()) {
                let e = &body[c.edge];
                for k in 0..=8 {
                    let p = e.point(e.t[0] + (e.t[1] - e.t[0]) * k as f64 / 8., body.vertices());
                    for i in 0..3 {
                        b.0[i] = b.0[i].min(p[i]);
                        b.1[i] = b.1[i].max(p[i]);
                    }
                }
            }
            eprintln!("shell of {} faces from {} volume {:.6} box {:.3?}", s.len(), s[0].index(), s.iter().map(|f| flux[f.index()]).sum::<f64>(), b);
        }
        return report(&body, &dir);
    }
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
    let found = util::par::indices(net.arcs.len(), |i| {
        [0, 1].into_iter().find_map(|s| spur::find(&src, &net.arcs[i], s).map(|f| (s, f)))
    });
    for (i, (s, f)) in found.into_iter().enumerate().filter_map(|(i, f)| Some((i, f?))) {
        let l = &f.crossing;
        eprintln!("arc {i} steps over a fold of {:?} from {:.5?} to {:.5?}", l[0].sides[0].generator, l[0].point, l[l.len() - 1].point);
        let (tail, cross) = (net.arcs.len(), net.arcs.len() + 1);
        net.arcs[i] = f.first;
        net.arcs.extend([f.second, f.crossing]);
        for (_, uses) in &mut net.wires {
            *uses = uses
                .iter()
                .flat_map(|&(arc, side, back)| {
                    if arc != i {
                        return vec![(arc, side, back)];
                    }
                    let mut parts = vec![(i, side, false), (tail, side, false)];
                    if side == s {
                        parts.splice(1..1, [(cross, 0, false), (cross, 1, true)]);
                    }
                    if back {
                        parts.reverse();
                        parts.iter_mut().for_each(|p| p.2 = !p.2);
                    }
                    parts
                })
                .collect();
        }
    }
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
    if std::env::var_os("JUMPS").is_some() {
        use cad_kernel::util::space::*;
        for (i, l) in net.arcs.iter().enumerate() {
            for s in 0..2 {
                let m = Material::new(&src, l[0].sides[s].generator);
                let size = m.size(&l.iter().map(|z| z.sides[s].args).collect::<Vec<_>>());
                for k in 1..l.len() {
                    let d = [0, 1, 2].map(|c| (l[k].sides[s].args[c] - l[k - 1].sides[s].args[c]) * size[c]);
                    let w = distance(l[k].point, l[k - 1].point);
                    let around = |j: usize| {
                        let d = [0, 1, 2].map(|c| (l[j].sides[s].args[c] - l[j - 1].sides[s].args[c]) * size[c]);
                        norm(d) / distance(l[j].point, l[j - 1].point).max(1e-9)
                    };
                    let near = [k - 1, k + 1].into_iter().filter(|&j| j > 0 && j < l.len()).map(around).fold(0., f64::max);
                    if norm(d) > 1e-3 && norm(d) > 6. * near * w {
                        println!("arc {i} {:?} {:?} at {k} of {}: {:.4?} to {:.4?} world {w:.1e} args {:.3}", l[0].kind, m.generator, l.len(), l[k - 1].sides[s].args, l[k].sides[s].args, norm(d));
                    }
                }
            }
        }
        return Ok(());
    }
    if let Ok(q) = std::env::var("CONTACT") {
        // Face, then the box u0 u1 v0 v1 at t: the sign of its contact.
        let q: Vec<f64> = q.split_whitespace().map(|x| x.parse().unwrap()).collect();
        let m = piece::Material::new(&src, Generator::Face(q[0] as usize));
        for j in 0..=24 {
            let v = q[4] + (q[3] - q[4]) * j as f64 / 24.;
            let row: String = (0..=70)
                .map(|i| m.jet([q[1] + (q[2] - q[1]) * i as f64 / 70., v, q[5]]).map_or('?', |j| if j.2 > 0. { '+' } else { '.' }))
                .collect();
            println!("{v:.5} {row}");
        }
        return Ok(());
    }
    if let Ok(i) = std::env::var("ARC") {
        let l = &net.arcs[i.parse::<usize>().unwrap()];
        let mut s = 0.;
        for (k, z) in l.iter().enumerate() {
            s += if k > 0 { cad_kernel::util::space::distance(z.point, l[k - 1].point) } else { 0. };
            println!("{k} {s:.4} {:.5?} {:.10?} {:.10?}", z.point, z.sides[0].args, z.sides[1].args);
        }
        return Ok(());
    }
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
    let start = Instant::now();
    let out = util::par::indices(pieces.len(), |k| {
        let piece = pieces[k].clone();
        let begin = Instant::now();
        let mut m = Material::new(&src, piece.generator);
        let mut arcs = Arcs { traced: &net.arcs, cuts: vec![] };
        m.side = side(&m, &arcs, &piece);
        let r = shell::solve(&m, &mut arcs, piece, 3e-4, shell::DEPTH);
        (r.map(|r| (r, arcs.cuts, m.side)), begin.elapsed())
    });
    let mut cpu = std::time::Duration::ZERO;
    let mut lines = vec![];
    let mut total = [0; 3];
    let mut faces = 0;
    for (k, (r, time)) in out.iter().enumerate() {
        cpu += *time;
        let g = pieces[k].generator;
        match r {
            Ok((leaves, ..)) => {
                let n: usize = leaves.iter().map(|l| l.controls()).sum();
                total[match g { Generator::Face(_) => 1, Generator::Edge(_) => 0, _ => 2 }] += n;
                faces += leaves.len();
                lines.push((n, format!("{n} {g:?} {} faces {time:.1?} {:?}", leaves.len(), leaves.iter().map(|l| l.controls()).collect::<Vec<_>>())));
            }
            Err(e) => eprintln!("FAILED {e} {time:.1?}"),
        }
    }
    lines.sort();
    lines.iter().rev().for_each(|l| println!("{}", l.1));
    eprintln!("{faces} faces, controls: edges {} contacts {} caps {}, cpu {cpu:.1?}, wall {:.1?}", total[0], total[1], total[2], start.elapsed());
    if only.is_some() || out.iter().any(|r| r.0.is_err()) {
        return Ok(());
    }
    let start = Instant::now();
    let solved = out.into_iter().filter_map(|r| r.0.ok()).collect();
    let body = assemble::brep(&src, &net.arcs, solved, 1.5e-4)?;
    eprintln!("{} faces {} edges {} vertices in {:.1?}", body.faces().len(), body.edges().len(), body.vertices().len(), start.elapsed());
    let to = std::env::var("OUT").unwrap_or(format!("{dir}/../native"));
    std::fs::create_dir_all(&to).unwrap();
    std::fs::write(format!("{to}/shell.json"), cad_kernel::swept::dump::write(&body)?).unwrap();
    report(&body, &to)
}

/// Check and export a body.
fn report(body: &cad_kernel::topo::Brep, to: &str) -> Result<(), String> {
    let start = Instant::now();
    match body.check(1e-3) {
        Ok(()) => eprintln!("checked in {:.1?}", start.elapsed()),
        Err(e) => eprintln!("CHECK {e} in {:.1?}", start.elapsed()),
    }
    let start = Instant::now();
    let (text, held, lumps) = cad_kernel::step::write_stating(body, "Tumbling benchy", 1e-3, cad_kernel::step::Fit::Exact)?;
    eprintln!("STEP {:.1} MB states {held:.1e}, {} lumps, in {:.1?}", text.len() as f64 / 1e6, lumps.len(), start.elapsed());
    std::fs::write(format!("{to}/shell.step"), text).unwrap();
    Ok(())
}
