//! Compare the sampled and interval searches on the analytical Benchy
//! runner's primary grid. Supply a source B-rep written by swept::dump.
use cad_kernel::{
    swept::{
        degree::{Envelope, Generator, Hit},
        dump,
    },
    Trajectory,
};
use std::{f64::consts::*, time::Instant};

fn same(a: &Hit, b: &Hit, axis: usize) -> bool {
    a.generator == b.generator
        && a.normal[axis] * b.normal[axis] > 0.
        && (a.args[2] - b.args[2]).abs() < 1e-7
        && (a.distance - b.distance).abs() < 1e-6
}
fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let b = dump::read(
        &std::fs::read_to_string(args.next().ok_or("expected a source dump")?)
            .map_err(|e| e.to_string())?,
    )?;
    let count: usize = args
        .next()
        .map_or(Ok(32), |s| s.parse())
        .map_err(|_| "bad count")?;
    let yaw: f64 = args
        .next()
        .map_or(Ok(80.), |s| s.parse())
        .map_err(|_| "bad yaw")?;
    let bins: usize = args
        .next()
        .map_or(Ok(96), |s| s.parse())
        .map_err(|_| "bad bin count")?;
    let full_grid = match args.next().as_deref() {
        None => false,
        Some("grid") => true,
        _ => return Err("expected grid or no sampling mode".into()),
    };
    if count == 0 {
        return Err("expected a positive sample count".into());
    }
    let path = Trajectory::bezier_tumble(
        [0., 0., 15.],
        [
            [0., 0., 15.],
            [80., 0., 15.],
            [120., 80., 75.],
            [200., 80., 75.],
        ],
        [TAU, PI, yaw.to_radians()],
    )?;
    let env = Envelope::new(&b, &path, [0., 1.], 192)?.with_source_uncertainty(5e-7)?;
    let now = Instant::now();
    let index = env.section_index(bins)?;
    eprintln!("yaw {yaw} bins {bins} index {:?}", now.elapsed());
    let mut sample = Vec::new();
    for axis in 0..3 {
        let mut dir = [0.; 3];
        dir[axis] = 1.;
        let (j, k) = ((axis + 1) % 3, (axis + 2) % 3);
        let n = [256, 160, 132];
        let mut selected = 0;
        for i in 0..n[j] * n[k] {
            let id = (i * 7919 + if full_grid { 8923 } else { 1327 }) % (n[j] * n[k]);
            let mut p = [-35., -40., -10.];
            p[j] += (id % n[j]) as f64 + 0.413;
            p[k] += (id / n[j]) as f64 + 0.637;
            if full_grid || !env.events(p, dir)?.is_empty() {
                sample.push((axis, id, p, dir));
                selected += 1;
                if selected >= count {
                    break;
                }
            }
        }
    }
    let now = Instant::now();
    let sampled = sample
        .iter()
        .map(|&(_, _, o, d)| env.events(o, d))
        .collect::<Result<Vec<_>, _>>()?;
    eprintln!("sampled {} lines {:?}", sample.len(), now.elapsed());
    let now = Instant::now();
    println!("axis,id,old,support,accepted,matched,open_edge,open_other,tests");
    for ((axis, id, o, d), old) in sample.into_iter().zip(sampled) {
        let audit = index.isolate(o, d, 50000)?;
        for q in audit.unresolved.iter().take(5) {
            eprintln!("unresolved {axis} {id} {q:?}");
        }
        let mut hits: Vec<_> = audit.roots.iter().filter_map(|q| q.hit).collect();
        let accepted = hits.len();
        let mut matched = 0;
        for h in &old {
            if let Some(i) = hits.iter().position(|q| same(q, h, axis)) {
                hits.swap_remove(i);
                matched += 1;
            } else {
                eprintln!("sample only {axis} {id} {:?} {:?}", h.generator, h.args);
            }
        }
        for h in &hits {
            eprintln!("interval only {axis} {id} {:?} {:?}", h.generator, h.args);
        }
        let edges = audit
            .unresolved
            .iter()
            .filter(|c| matches!(c.generator, Generator::Edge(_)))
            .count();
        println!(
            "{axis},{id},{},{},{accepted},{matched},{edges},{},{}",
            old.len(),
            audit.roots.len(),
            audit.unresolved.len() - edges,
            audit.tested
        );
    }
    eprintln!("audit {:?}", now.elapsed());
    Ok(())
}
