//! Compare the sampled and interval searches on the analytical Benchy
//! runner's primary grid. Supply a source B-rep written by swept::dump.
use cad_kernel::{
    swept::{
        degree::{Envelope, Generator, Hit, SectionIndex, SectionReport},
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
    let mode = args.next();
    let full_grid = match mode.as_deref() {
        None => false,
        Some("grid") => true,
        Some("tiles" | "regions") => false,
        _ => return Err("expected regions, tiles, grid or no sampling mode".into()),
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
    if matches!(mode.as_deref(), Some("tiles" | "regions")) {
        return tiles(&env, &index, count, mode.as_deref() == Some("regions"));
    }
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

fn matches(axis: usize, old: &[Hit], result: &SectionReport) -> bool {
    let mut hits: Vec<_> = result.roots.iter().filter_map(|q| q.hit).collect();
    for a in old {
        let Some(i) = hits.iter().position(|b| same(a, b, axis)) else {
            return false;
        };
        hits.swap_remove(i);
    }
    hits.is_empty()
}
// Check the raw parameter-space enclosures as well as the clipped hits.
fn compatible(a: &SectionReport, b: &SectionReport) -> bool {
    let mut rest: Vec<_> = b.roots.iter().collect();
    for x in &a.roots {
        let Some(i) = rest.iter().position(|y| {
            x.unique.generator == y.unique.generator
                && x.unique.on_sheet == y.unique.on_sheet
                && (0..3)
                    .all(|k| x.within[k][0] <= y.within[k][1] && y.within[k][0] <= x.within[k][1])
        }) else {
            return false;
        };
        rest.swap_remove(i);
    }
    rest.is_empty()
}

fn tiles(env: &Envelope, index: &SectionIndex, count: usize, regions: bool) -> Result<(), String> {
    if regions {
        println!("axis,tile,width_mm,isolated,unresolved,tests,ms");
    } else {
        println!("axis,tile,events,roots,baseline_boxes,bundle_boxes,shared,open_single,open_batch,different_roots,different_hits,production_ms,single_ms,batch_ms,branches,covered,max_lines");
    }
    for tile in 0..count {
        // Sample equally spaced interior pivot times. The line grid
        // itself is the original one millimetre grid, including phase.
        let t = (tile + 1) as f64 / (count + 1) as f64;
        let f = t * t * (3. - 2. * t);
        let center = [
            240. * t * (1. - t) * (1. - t) + 360. * t * t * (1. - t) + 200. * t * t * t,
            80. * f,
            15. + 60. * f,
        ];
        for axis in 0..3 {
            let mut d = [0.; 3];
            d[axis] = 1.;
            let (j, k) = ((axis + 1) % 3, (axis + 2) % 3);
            let origins: Vec<_> = (0..64)
                .map(|i| {
                    let mut o = [-35., -40., -10.];
                    o[j] = center[j].floor() - 4. + (i % 8) as f64 + 0.413;
                    o[k] = center[k].floor() - 4. + (i / 8) as f64 + 0.637;
                    o
                })
                .collect();
            if regions {
                for width in [0., 1e-6, 1e-3, 1.] {
                    let mut lo = origins[36];
                    let mut hi = lo;
                    for l in [j, k] {
                        lo[l] -= width * 0.5;
                        hi[l] += width * 0.5;
                    }
                    let start = Instant::now();
                    let audit = index.isolate_region(lo, hi, d, 50000)?;
                    println!(
                        "{axis},{tile},{width},{},{},{},{:.3}",
                        audit.roots.len(),
                        audit.unresolved.len(),
                        audit.tested,
                        start.elapsed().as_secs_f64() * 1000.
                    );
                }
                continue;
            }
            let start = Instant::now();
            let events = origins
                .iter()
                .map(|&o| env.events(o, d))
                .collect::<Result<Vec<_>, _>>()?;
            let production = start.elapsed().as_secs_f64() * 1000.;
            let start = Instant::now();
            let single = origins
                .iter()
                .map(|&o| index.isolate(o, d, 50000))
                .collect::<Result<Vec<_>, _>>()?;
            let separate = start.elapsed().as_secs_f64() * 1000.;
            let start = Instant::now();
            let batch = index.isolate_parallel(&origins, d, 50000)?;
            let together = start.elapsed().as_secs_f64() * 1000.;
            let mut different = 0;
            let mut hits = 0;
            for ((a, b), old) in single.iter().zip(&batch.sections).zip(&events) {
                if !compatible(a, b) {
                    different += 1
                }
                if !matches(axis, old, a) || !matches(axis, old, b) {
                    hits += 1
                }
            }
            println!("{axis},{tile},{},{},{},{},{},{},{},{different},{hits},{production:.3},{separate:.3},{together:.3},{},{},{}",
            events.iter().map(Vec::len).sum::<usize>(),batch.sections.iter().map(|a|a.roots.len()).sum::<usize>(),
            single.iter().map(|a|a.tested).sum::<usize>(),batch.tested,batch.shared,
            single.iter().map(|a|a.unresolved.len()).sum::<usize>(),batch.sections.iter().map(|a|a.unresolved.len()).sum::<usize>(),
            batch.branches.len(),batch.branches.iter().map(|b|b.origins.len()).sum::<usize>(),
            batch.branches.iter().map(|b|b.origins.len()).max().unwrap_or(0));
        }
    }
    Ok(())
}
