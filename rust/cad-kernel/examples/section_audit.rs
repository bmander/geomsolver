//! Compare the sampled and interval searches on the analytical Benchy
//! runner's primary grid. Supply a source B-rep written by swept::dump.
use cad_kernel::{
    swept::{
        degree::{
            BoundaryEvent, CriticalKind, CriticalStop, Envelope, EventBox, Generator, Hit,
            ProjectionTest, RegionOrder, RegionVisit, RootBox, RunCut, SearchBox, SectionIndex,
            SectionReport, SelectionIssue, SourceCover, SourceMap, StripSeam,
        },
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
        Some("isolate" | "critical" | "tiles" | "regions" | "adaptive" | "continue" | "events" | "atlas" | "selection" | "views" | "coverage") => false,
        _ => return Err(
            "expected isolate, critical, coverage, views, selection, atlas, events, continue, adaptive, regions, tiles, grid or no sampling mode"
                .into(),
        ),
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
    let mut args = args.peekable();
    let refine = matches!(mode.as_deref(), Some("critical" | "isolate"))
        && args.next_if(|s| s == "refine").is_some();
    // With "cover", selection checks every reported stack against
    // the unmodified input, including original generator identities.
    let cover = match args.next().as_deref() {
        None => None,
        Some("cover") if matches!(mode.as_deref(), Some("selection" | "views" | "coverage")) => {
            let start = Instant::now();
            let c = SourceCover::new(&b, 5e-7)?;
            eprintln!(
                "source cover {:?} faces {} -> {} edges {} -> {}",
                start.elapsed(),
                b.faces().len(),
                c.tool.faces().len(),
                b.edges().len(),
                c.tool.edges().len()
            );
            eprintln!("preserved source pinches {:?}", c.map.pinches);
            for (i, patch) in c
                .map
                .patches
                .iter()
                .enumerate()
                .filter(|(_, p)| !p.cuts.is_empty())
            {
                eprintln!("patch {i} sources {:?} cuts {:?}", patch.faces, patch.cuts);
            }
            Some(c)
        }
        _ => return Err("optional cover requires selection, views or coverage".into()),
    };
    let original = if cover.is_some() && mode.as_deref() == Some("selection") {
        Some(Envelope::new(&b, &path, [0., 1.], 192)?.with_source_uncertainty(5e-7)?)
    } else {
        None
    };
    let raw = original
        .as_ref()
        .map(|env| env.section_index(bins))
        .transpose()?;
    let comparison = raw.as_ref().zip(cover.as_ref().map(|c| &c.map));
    let setup = Instant::now();
    let env = Envelope::new(cover.as_ref().map_or(&b, |c| &c.tool), &path, [0., 1.], 192)?
        .with_source_uncertainty(5e-7)?;
    if mode.as_deref() == Some("isolate") {
        let index = env.section_index(1)?;
        let setup_s = setup.elapsed().as_secs_f64();
        let start = Instant::now();
        let cover = index.isolate_critical_times(bins, count)?;
        let seconds = start.elapsed().as_secs_f64();
        let mut counts = [0usize; 5];
        for e in &cover.events {
            counts[match e.kind {
                CriticalKind::Minimum => 0,
                CriticalKind::Maximum => 1,
                CriticalKind::Saddle => 2,
                CriticalKind::Concave => 3,
                CriticalKind::Convex => 4,
            }] += 1;
        }
        let [min, max, saddle, concave, convex] = counts;
        let reference = env.critical_times(64, 192)?;
        let traced_events = cover
            .events
            .iter()
            .filter(|q| q.trace_angle.is_some())
            .count();
        if refine {
            let fine =
                index.isolate_critical_times(bins.saturating_mul(2), count.saturating_mul(2))?;
            let mut extra: Vec<_> = fine
                .events
                .iter()
                .filter(|e| e.trace_angle.is_some())
                .collect();
            let mut shared = 0;
            for q in cover.events.iter().filter(|e| e.trace_angle.is_some()) {
                if let Some(i) = extra.iter().position(|e| q.same_root(e)) {
                    if extra.swap_remove(i).kind != q.kind {
                        return Err("inconsistent traced root classification".into());
                    }
                    shared += 1;
                }
            }
            eprintln!(
                "traced yaw={yaw} shared={shared} coarse_only={} fine_only={} fine_complete={}",
                traced_events - shared,
                extra.len(),
                fine.traced_complete
            );
        }
        let mut remaining = cover.events;
        let mut common = 0;
        let mut interior = 0;
        let mut pending = 0;
        for event in &reference.events {
            if let Some(i) = remaining.iter().position(|q| q.same_root(event)) {
                let other = remaining.swap_remove(i);
                if (event.kind, event.negative_theta) != (other.kind, other.negative_theta) {
                    return Err("inconsistent isolated event".into());
                }
                common += 1;
                interior += usize::from(event.side.is_none());
                continue;
            }
            let overlap = |a: [f64; 2], b: [f64; 2]| a[0] <= b[1] && b[0] <= a[1];
            if cover.pending.iter().any(|p| {
                p.face == event.face
                    && p.side == event.side
                    && p.trace_angle == event.trace_angle
                    && overlap(p.time, event.within[3])
                    && if p.side.is_some() {
                        overlap(p.source[0], event.within[2])
                    } else {
                        (0..2).all(|i| overlap(p.source[i], event.within[i]))
                    }
            }) {
                pending += 1;
            } else {
                return Err(format!(
                    "reference root missing from critical cover {event:?}"
                ));
            }
        }
        let mut open = std::collections::BTreeSet::new();
        let mut unsupported = 0;
        let mut trace_budget = std::collections::BTreeSet::new();
        let mut trace_resolution = std::collections::BTreeSet::new();
        for p in &cover.pending {
            open.insert((p.face, p.side));
            if p.trace_angle.is_some() {
                match p.reason {
                    CriticalStop::Budget => {
                        trace_budget.insert((p.face, p.side));
                    }
                    CriticalStop::Resolution => {
                        trace_resolution.insert((p.face, p.side));
                    }
                    CriticalStop::Unsupported => {
                        return Err("unsupported chart carrying a trace angle".into())
                    }
                }
            }
            unsupported += usize::from(p.reason == CriticalStop::Unsupported);
        }
        assert_eq!(cover.affine + cover.complete + open.len(), cover.charts);
        println!("yaw,budget,bins,setup_s,search_s,charts,affine,complete,tested,excluded,open_boxes,min,max,saddle,concave,convex,matched,pending_reference,open_charts,unsupported,unmatched_supports,local,matched_interior,traced,traced_complete,traced_events,trace_budget,trace_resolution");
        println!("{yaw},{count},{bins},{setup_s:.6},{seconds:.6},{},{},{},{},{},{},{min},{max},{saddle},{concave},{convex},{common},{pending},{},{unsupported},{},{},{interior},{},{},{traced_events},{},{}",
            cover.charts,cover.affine,cover.complete,cover.tested,cover.excluded,cover.pending.len(),open.len(),remaining.len(),cover.local,cover.traced,cover.traced_complete,trace_budget.len(),trace_resolution.len());
        return Ok(());
    }
    if mode.as_deref() == Some("critical") {
        let setup_s = setup.elapsed().as_secs_f64();
        let start = Instant::now();
        let report = env.critical_times(count, bins)?;
        let seconds = start.elapsed().as_secs_f64();
        let mut counts = [0; 5];
        let mut negative = 0;
        for e in &report.events {
            counts[match e.kind {
                CriticalKind::Minimum => 0,
                CriticalKind::Maximum => 1,
                CriticalKind::Saddle => 2,
                CriticalKind::Concave => 3,
                CriticalKind::Convex => 4,
            }] += 1;
            negative += usize::from(e.negative_theta == Some(true));
        }
        let [min, max, saddle, concave, convex] = counts;
        println!("yaw,grid,bins,faces,setup_s,search_s,starts,unresolved_starts,outside_trim,unsupported_sides,min,max,saddle,concave,convex,negative_theta");
        println!("{yaw},{count},{bins},{},{setup_s:.6},{seconds:.6},{},{},{},{},{min},{max},{saddle},{concave},{convex},{negative}",
                 b.faces().len(), report.starts, report.unresolved, report.outside_trim, report.unsupported_sides);
        if refine {
            let start = Instant::now();
            let fine = env.critical_times(2 * count, 2 * bins)?;
            let elapsed = start.elapsed().as_secs_f64();
            let mut remaining = fine.events;
            let mut common = 0;
            for event in &report.events {
                if let Some(i) = remaining.iter().position(|e| event.same_root(e)) {
                    let other = remaining.swap_remove(i);
                    if (event.kind, event.negative_theta) != (other.kind, other.negative_theta) {
                        return Err("inconsistent critical point classification".into());
                    }
                    common += 1;
                }
            }
            eprintln!("refined yaw {yaw} search {elapsed:.6}s shared {common} coarse_only {} fine_only {} unresolved starts {}",
                report.events.len()-common,remaining.len(),fine.unresolved);
        }
        return Ok(());
    }
    let now = Instant::now();
    let index = env.section_index(bins)?;
    eprintln!("yaw {yaw} bins {bins} index {:?}", now.elapsed());
    if matches!(
        mode.as_deref(),
        Some(
            "tiles"
                | "regions"
                | "adaptive"
                | "continue"
                | "events"
                | "atlas"
                | "selection"
                | "views"
                | "coverage"
        )
    ) {
        return tiles(&env, &index, count, mode.as_deref().unwrap(), comparison);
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

fn tiles(
    env: &Envelope,
    index: &SectionIndex,
    count: usize,
    mode: &str,
    comparison: Option<(&SectionIndex, &SourceMap)>,
) -> Result<(), String> {
    if mode == "coverage" {
        println!("axis,tile,width_mm,leaves,tests,ms,regular,buried_events,exposed_events,support,enclosure,trim,flow,orientation,depth,coverage_error,bounded_exterior,bound_ms,bound_matches,bound_open,bound_different,regular_matches,regular_open,regular_different");
    } else if mode == "views" {
        println!("axis,tile,width_mm,target_axis,source_pending,exposed,matched,reversed,tangent,target_support,target_trim,target_flow,target_depth,target_other,ambiguous,missing,counts,budget,tests,local,leaves,walls,open_walls,ms");
    } else if mode == "selection" {
        println!("axis,tile,width_mm,regions,selected,support,enclosure,trim,flow,orientation,depth,coverage,visits,visible,ms,reference_matches,reference_open,reference_different,exchanges,exposed_exchanges,pending_before_recovery,recovery_tests,cap_transitions,vertex_transitions,regular_covers,extra_tests");
    } else if mode == "atlas" {
        println!("axis,tile,build_ms,atlas_ms,strips,scan_links,cross_links,parameter_links,reference,definite,row_matches,row_empty,row_regular,row_fold,row_unknown,row_corner,row_tangent,empty,regular,fold,unknown,corner,tangent,components,charted");
    } else if mode == "events" {
        println!(
            "axis,tile,depth,extra,tests,ms,charted,open,branches,reference,isolated,point_tests,runs,region_links,split_links,source_ends,open_ends,row_pending,row_matched,row_ms,row_tests"
        );
    } else if mode == "continue" {
        println!("axis,tile,depth,initial_tests,tree_ms,continuation_tests,continuation_ms,open_before,branches,graphed,traces,open_after,uniform_before,uniform_after,regular,charted,reference_roots,isolated_before,isolated_after,point_tests,point_open,point_different,traced_samples,narrow_samples");
    } else if mode == "adaptive" {
        println!("axis,tile,depth,nodes,tests,ms,stored,roots_per_line,open_per_line,complete,samples,isolated,pending,missing,extra,reference_tests,refine_tests,refine_ms,refine_open,refine_different");
    } else if mode == "regions" {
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
            if mode == "coverage" {
                coverage(index, axis, tile, origins[36], d)?;
                continue;
            }
            if mode == "views" {
                views(index, axis, tile, origins[36], d)?;
                continue;
            }
            if mode == "selection" {
                selection(index, axis, tile, origins[36], d, comparison)?;
                continue;
            }
            if matches!(mode, "adaptive" | "continue" | "events" | "atlas") {
                adaptive(index, axis, tile, origins[36], d, mode)?;
                continue;
            }
            if mode == "regions" {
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

// Numerical hits on implicit edges carry an edge parameter, while
// support boxes from both searches use spline UV. Compare UV boxes
// directly and still check numerical time, depth and orientation.
fn hit_inside(r: &RootBox, h: &Hit, domain: SearchBox, tol: f64) -> bool {
    h.generator == domain.generator
        && r.unique.on_sheet == domain.on_sheet
        && (0..3).all(|k| {
            let [lo, hi] = if r.unique.on_sheet && k < 2 {
                r.within[k]
            } else {
                [h.args[k]; 2]
            };
            domain.args[k][0] - tol <= hi && lo <= domain.args[k][1] + tol
        })
}

// Compare the complete stack (including buried visits) against a
// separate point search with the original numerical clipping rules.
// A balanced pair missing on either side must count as a difference.
fn stack_matches(axis: usize, stack: &[RegionVisit], reference: &SectionReport) -> bool {
    compare_stack(axis, stack, reference, false)
}

fn compare_stack(
    axis: usize,
    stack: &[RegionVisit],
    reference: &SectionReport,
    exterior: bool,
) -> bool {
    let mut hits: Vec<_> = reference
        .roots
        .iter()
        .filter_map(|r| Some((r, r.hit?)))
        .collect();
    hits.sort_by(|(_, a), (_, b)| a.distance.total_cmp(&b.distance));
    if exterior {
        let mut n = 0isize;
        let mut valid = true;
        hits.retain(|(_, h)| {
            let before = n;
            n += if h.normal[axis] < 0. { 1 } else { -1 };
            valid &= n >= 0;
            (before == 0) != (n == 0)
        });
        if !valid || n != 0 {
            return false;
        }
    }
    hits.len() == stack.len()
        && hits.iter().zip(stack).all(|((r, h), v)| {
            hit_inside(
                r,
                h,
                SearchBox {
                    args: v.root.within,
                    ..v.root.unique
                },
                1e-7,
            ) && (h.normal[axis] < 0.) == (v.after > v.before)
                && v.depth[0] - 1e-6 <= h.point[axis]
                && h.point[axis] <= v.depth[1] + 1e-6
        })
}

fn sample_origin(mut center: [f64; 3], j: usize, k: usize, i: usize) -> [f64; 3] {
    center[j] = (center[j] - 0.5) + ((i % 4) as f64 + 0.37) / 4.;
    center[k] = (center[k] - 0.5) + ((i / 4) as f64 + 0.59) / 4.;
    center
}

// Account for a continuous source chart at increasing scales. Each
// leaf contributes its area once, including unresolved leaves. This
// measures arrangement, before projection transfer or surface sewing.
fn coverage(
    index: &SectionIndex,
    axis: usize,
    tile: usize,
    center: [f64; 3],
    dir: [f64; 3],
) -> Result<(), String> {
    let (j, k) = ((axis + 1) % 3, (axis + 2) % 3);
    let area = |lo: [f64; 3], hi: [f64; 3]| (hi[j] - lo[j]) * (hi[k] - lo[k]);
    for width in [0.001, 0.01, 0.1, 1.] {
        let (mut lo, mut hi) = (center, center);
        for a in [j, k] {
            lo[a] -= 0.5 * width;
            hi[a] += 0.5 * width;
        }
        let now = Instant::now();
        let mut cover = index.isolate_adaptive(lo, hi, dir, 6, 100_000)?;
        cover.recover_support(100_000usize.saturating_sub(cover.tested()));
        let cells = cover.arrange_regions(4, 64);
        let ms = now.elapsed().as_secs_f64() * 1000.;
        let mut fractions = [0.; 10];
        let mut bounded = 0.;
        let mut bound_ms = 0.;
        // Independent point searches are regressions only, excluded
        // from both timers. Regular cells must match buried visits too.
        let mut checks = [[0usize; 3]; 2];
        for cell in &cells {
            let mut check = |visits: &[RegionVisit], exterior: bool| -> Result<(), String> {
                let mid = [0, 1, 2].map(|k| 0.5 * (cell.lo[k] + cell.hi[k]));
                let reference = index.isolate(mid, dir, 100_000)?;
                let result = if !reference.unresolved.is_empty() {
                    eprintln!("open point {axis} {mid:?}");
                    1
                } else if compare_stack(axis, visits, &reference, exterior) {
                    0
                } else {
                    eprintln!("different point {axis} {mid:?}");
                    2
                };
                checks[usize::from(!exterior)][result] += 1;
                Ok(())
            };
            use SelectionIssue::*;
            let bin = match &cell.order {
                Ok(RegionOrder::Regular(visits)) => {
                    check(visits, false)?;
                    0
                }
                Ok(RegionOrder::Vertex(x)) => 1 + usize::from(x.exposed()),
                Ok(RegionOrder::Transition(x)) => 1 + usize::from(x.exposed()),
                Ok(RegionOrder::Exchange(x)) => 1 + usize::from(x.exposed()),
                Err(issue) => {
                    let start = Instant::now();
                    let result = match issue {
                        Unbalanced(_) | NegativeCoverage(_) => None,
                        _ => cover.bound_exterior_with_poses(cell.lo, cell.hi, 8),
                    };
                    bound_ms += start.elapsed().as_secs_f64() * 1000.;
                    if let Some(ref visits) = result {
                        bounded += area(cell.lo, cell.hi) / area(lo, hi);
                        check(visits, true)?;
                        eprintln!(
                            "bounded axis {axis} tile {tile} width {width} {:?} {:?} visits {}",
                            cell.lo,
                            cell.hi,
                            visits.len()
                        );
                    }
                    eprintln!(
                        "axis {axis} tile {tile} width {width} {:?} {:?} {issue:?}",
                        cell.lo, cell.hi
                    );
                    match issue {
                        Support(_) => 3,
                        Enclosure(_) => 4,
                        SourceTrim(_) => 5,
                        Flow(_) => 6,
                        Orientation(_) => 7,
                        Depth(_) => 8,
                        Unbalanced(_) | NegativeCoverage(_) => 9,
                    }
                }
            };
            fractions[bin] += area(cell.lo, cell.hi) / area(lo, hi);
        }
        let [[matched, open, different], [rm, ro, rd]] = checks;
        let shares = fractions.map(|v| v.to_string()).join(",");
        println!(
            "{axis},{tile},{width},{},{},{ms:.3},{shares},{bounded},{bound_ms:.3},{matched},{open},{different},{rm},{ro},{rd}",
            cells.len(),
            cover.tested()
        );
    }
    Ok(())
}

fn views(
    index: &SectionIndex,
    axis: usize,
    tile: usize,
    center: [f64; 3],
    dir: [f64; 3],
) -> Result<(), String> {
    use cad_kernel::swept::degree::ViewIssue::*;
    let (j, k) = ((axis + 1) % 3, (axis + 2) % 3);
    for width in [0., 0.001] {
        let mut rows = [[0usize; 19]; 2];
        let mut times = [0.; 2];
        for i in 0..16 {
            let origin = sample_origin(center, j, k, i);
            let (mut lo, mut hi) = (origin, origin);
            for a in [j, k] {
                lo[a] -= width * 0.5;
                hi[a] += width * 0.5;
            }
            let mut cover = index.isolate_adaptive(lo, hi, dir, 0, 100_000)?;
            cover.recover_support(100_000usize.saturating_sub(cover.tested()));
            // Reuse the selection audit's subcover policy for unresolved
            // source supports. Charge these tests separately from projection.
            let mut retry = false;
            if width > 0.
                && matches!(
                    cover.arrange_regions(0, 0)[0].order,
                    Err(SelectionIssue::Support(_))
                )
            {
                let remaining = 100_000usize.saturating_sub(cover.tested());
                cover = index.isolate_adaptive(lo, hi, dir, 6, remaining)?;
                cover.recover_support(remaining.saturating_sub(cover.tested()));
                retry = true;
            }
            for (id, target) in [j, k].into_iter().enumerate() {
                let mut d = [0.; 3];
                d[target] = 1.;
                let now = Instant::now();
                let report = cover.cross_exposed(d, 8, if retry { 1_000_000 } else { 200_000 })?;
                times[id] += now.elapsed().as_secs_f64() * 1000.;
                let row = &mut rows[id];
                row[14] += report.tested;
                row[16] += report.regions.len();
                if width > 0. {
                    let walls = report.walls.ok_or("expected a rectangular view")?;
                    row[17] += walls.len();
                    for wall in walls.iter().filter(|w| !w.matched) {
                        row[18] += 1;
                        eprintln!("axis {axis} target {target} tile {tile} sample {i} width {width} open {wall:?}");
                    }
                }
                for cell in report.regions {
                    let Ok(checks) = cell.checks else {
                        row[0] += 1;
                        continue;
                    };
                    for check in checks {
                        row[1] += 1;
                        row[match check.target {
                            Ok(q) => {
                                row[3] += usize::from(q.reversed);
                                row[15] += usize::from(q.local);
                                2
                            }
                            Err(e) => {
                                eprintln!("axis {axis} target {target} tile {tile} sample {i} width {width} {:?} {e:?}",check.visit.root.unique.generator);
                                match e {
                                    Transversality => 4,
                                    Target(SelectionIssue::Support(_)) => 5,
                                    Target(SelectionIssue::SourceTrim(_)) => 6,
                                    Target(SelectionIssue::Flow(_)) => 7,
                                    Target(SelectionIssue::Depth(_)) => 8,
                                    Target(_) | Enclosure => 9,
                                    Ambiguous => 10,
                                    Missing => 11,
                                    Counts { .. } => 12,
                                    Budget => 13,
                                }
                            }
                        }] += 1;
                    }
                }
            }
        }
        for (id, target) in [j, k].into_iter().enumerate() {
            let stats = rows[id].map(|v| v.to_string()).join(",");
            println!("{axis},{tile},{width},{target},{stats},{:.3}", times[id]);
        }
    }
    Ok(())
}

// Use the same reference lines as the strip audit, first as points
// and then as small regions. Count each region once, by the first
// unmet obligation. This is a diagnostic, not a swept-area estimate.
fn selection(
    index: &SectionIndex,
    axis: usize,
    tile: usize,
    center: [f64; 3],
    dir: [f64; 3],
    comparison: Option<(&SectionIndex, &SourceMap)>,
) -> Result<(), String> {
    let (j, k) = ((axis + 1) % 3, (axis + 2) % 3);
    let mut references = Vec::new();
    for i in 0..16 {
        let p = sample_origin(center, j, k, i);
        let mut reference = match comparison {
            Some((raw, _)) => raw.isolate(p, dir, 100_000)?,
            None => index.isolate(p, dir, 100_000)?,
        };
        if let Some((_, map)) = comparison {
            for root in &mut reference.roots {
                if let Some(h) = &mut root.hit {
                    h.generator = map
                        .project(h.generator)
                        .ok_or("active visit lost on a cancelled edge")?;
                }
            }
        }
        references.push((p, reference));
    }
    for width in [0., 0.001] {
        let start = Instant::now();
        let mut counts = [0; 8];
        let (mut visits, mut visible) = (0, 0);
        let (mut pending, mut recovery) = (0, 0);
        let mut transitions = 0;
        let mut vertices = 0;
        let (mut regular_covers, mut extra_tests) = (0, 0);
        let (mut exchanges, mut exposed) = (0, 0);
        let (mut matched, mut open, mut different) = (0, 0, 0);
        for (i, &(p, ref reference)) in references.iter().enumerate() {
            let (mut lo, mut hi) = (p, p);
            for a in [j, k] {
                lo[a] -= width * 0.5;
                hi[a] += width * 0.5;
            }
            let mut cover = index.isolate_adaptive(lo, hi, dir, 0, 100_000)?;
            pending += usize::from(!cover.nodes()[0].unresolved.is_empty());
            recovery += cover.recover_support(100_000usize.saturating_sub(cover.tested()));
            for cell in cover.select_regions(0, 0) {
                use SelectionIssue::*;
                if let Err(issue) = &cell.visits {
                    eprintln!(
                        "axis {axis} tile {tile} sample {i} width {width} origin {p:?} {issue:?}"
                    );
                }
                counts[match cell.visits {
                    Ok(stack) => {
                        if !reference.unresolved.is_empty() {
                            open += 1;
                        } else if stack_matches(axis, &stack, reference) {
                            matched += 1;
                        } else {
                            different += 1;
                            eprintln!("different selection axis {axis} tile {tile} sample {i} width {width} origin {p:?}");
                        }
                        visits += stack.len();
                        visible += stack.iter().filter(|v| v.exposed()).count();
                        0
                    }
                    Err(Support(_)) => {
                        // Preserve the regular-only counters. A transition
                        // discharges a pending time limit in arrangement.
                        let arrangement = cover.arrange_regions(0, 0);
                        if let Ok(RegionOrder::Vertex(c)) = &arrangement[0].order {
                            vertices += 1;
                            eprintln!("vertex axis {axis} tile {tile} sample {i} width {width} {:?} {:?} {:?} at {:?} counts {} {} gap {}",c.vertex,c.kind,c.parts.map(|b|b.generator),c.ends,c.before,c.after,c.endpoint_gap);
                        }
                        if let Ok(RegionOrder::Transition(c)) = &arrangement[0].order {
                            transitions += 1;
                            eprintln!("transition axis {axis} tile {tile} sample {i} width {width} cap {:?} transverse {} span {:?} ends {:?} exposed {}",c.cap.unique.generator,c.axis,c.span,c.ends,c.exposed());
                        }
                        // A failed uniform support enclosure need not be an
                        // event. Spend only the remaining support budget.
                        let remaining = 100_000usize.saturating_sub(cover.tested());
                        if arrangement[0].order.is_err() && width > 0. && remaining > 0 {
                            let mut sub = index.isolate_adaptive(lo, hi, dir, 6, remaining)?;
                            sub.recover_support(remaining.saturating_sub(sub.tested()));
                            extra_tests += sub.tested();
                            let children = sub.select_regions(6, 255);
                            let mut centers = 0;
                            let mut regular =
                                !children.is_empty() && reference.unresolved.is_empty();
                            for r in &children {
                                let Ok(branches) = &r.visits else {
                                    regular = false;
                                    continue;
                                };
                                if (0..3).all(|k| r.lo[k] <= p[k] && p[k] <= r.hi[k]) {
                                    centers += 1;
                                    regular &= stack_matches(axis, branches, reference);
                                }
                            }
                            let accepted = regular && centers > 0;
                            regular_covers += usize::from(accepted);
                            eprintln!("subcover axis {axis} tile {tile} sample {i} width {width} children {} pending {} centre checks {centers} tests {} accepted {accepted}",children.len(),children.iter().filter(|r|r.visits.is_err()).count(),sub.tested());
                        }
                        1
                    }
                    Err(Enclosure(_)) => 2,
                    Err(SourceTrim(_)) => 3,
                    Err(Flow(_)) => 4,
                    Err(Orientation(_)) => 5,
                    Err(Depth(pair)) => {
                        // Keep the regular-only count comparable with prior
                        // runs. Reuse the same complete support tree.
                        if let Ok(RegionOrder::Exchange(c)) = &cover.arrange_regions(0, 0)[0].order
                        {
                            exchanges += 1;
                            exposed += usize::from(c.exposed());
                            eprintln!("exchange axis {axis} tile {tile} sample {i} width {width} transverse {} span {:?} ends {:?} free {:?} exposed {}",c.axis,c.span,c.ends,c.free_ends,c.exposed());
                        } else if width > 0. {
                            // Distinguish a real order reversal from wide
                            // enclosures. Corners are diagnostics only.
                            for (u, v) in [
                                (lo[j], lo[k]),
                                (hi[j], lo[k]),
                                (hi[j], hi[k]),
                                (lo[j], hi[k]),
                            ] {
                                let mut point = p;
                                point[j] = u;
                                point[k] = v;
                                let check = index.isolate(point, dir, 100_000)?;
                                let depth = |root: &RootBox| {
                                    let mut hits = check.roots.iter().filter_map(|r| {
                                        let h = r.hit?;
                                        hit_inside(r, &h, root.unique, 0.).then_some(h)
                                    });
                                    let t = hits.next()?.point[axis];
                                    hits.next().is_none().then_some(t)
                                };
                                let gap = depth(&pair[0]).zip(depth(&pair[1])).map(|(a, b)| b - a);
                                eprintln!(
                                    "corner {point:?} depth gap {gap:?} pending {}",
                                    check.unresolved.len()
                                );
                            }
                            let mut tally = [0; 5];
                            let mut area = [0.; 5];
                            for piece in cover.arrange_regions(8, 255) {
                                let bin = match piece.order {
                                    Ok(RegionOrder::Regular(_)) => 0,
                                    Ok(RegionOrder::Transition(_) | RegionOrder::Vertex(_)) => 4,
                                    Ok(RegionOrder::Exchange(c)) => 1 + usize::from(c.exposed()),
                                    Err(_) => 3,
                                };
                                tally[bin] += 1;
                                area[bin] += (piece.hi[j] - piece.lo[j])
                                    * (piece.hi[k] - piece.lo[k])
                                    / (width * width);
                            }
                            eprintln!("refined axis {axis} tile {tile} sample {i} regular/buried/exposed/pending/transition {tally:?} area fractions {area:?}");
                        }
                        6
                    }
                    Err(NegativeCoverage(_) | Unbalanced(_)) => 7,
                }] += 1;
            }
        }
        let ms = start.elapsed().as_secs_f64() * 1000.;
        let stats = counts.map(|v| v.to_string()).join(",");
        println!("{axis},{tile},{width},16,{stats},{visits},{visible},{ms:.3},{matched},{open},{different},{exchanges},{exposed},{pending},{recovery},{transitions},{vertices},{regular_covers},{extra_tests}");
    }
    Ok(())
}

fn adaptive(
    index: &SectionIndex,
    axis: usize,
    tile: usize,
    center: [f64; 3],
    dir: [f64; 3],
    mode: &str,
) -> Result<(), String> {
    let (j, k) = ((axis + 1) % 3, (axis + 2) % 3);
    let (mut lo, mut hi) = (center, center);
    for i in [j, k] {
        lo[i] -= 0.5;
        hi[i] += 0.5;
    }
    let mut checks = Vec::new();
    for i in 0..16 {
        let mut point = lo;
        point[j] += ((i % 4) as f64 + 0.37) / 4.;
        point[k] += ((i / 4) as f64 + 0.59) / 4.;
        let q = index.isolate(point, dir, 100000)?;
        if !q.unresolved.is_empty() {
            return Err("reference section incomplete".into());
        }
        checks.push((point, q));
    }
    if mode == "atlas" {
        let start = Instant::now();
        let mut cover = index
            .isolate_adaptive(lo, hi, dir, 12, 4_000_000)?
            .continue_boundaries(4_000_000);
        for _ in 0..2 {
            cover.refine_events(2, 1_000_000)?;
        }
        let build_ms = start.elapsed().as_secs_f64() * 1e3;
        let start = Instant::now();
        let atlas = cover.atlas([j, k], 1, 4096).ok_or("invalid atlas axes")?;
        let labels = atlas.components();
        let components = labels.iter().enumerate().filter(|&(i, &c)| i == c).count();
        let atlas_ms = start.elapsed().as_secs_f64() * 1e3;
        let mut charted = 0.;
        if cover.nodes()[0].unresolved.is_empty() {
            for (i, n) in cover.nodes().iter().enumerate() {
                if n.split.is_none()
                    && n.unresolved.is_empty()
                    && cover.branches(i).iter().all(|b| b.graphed())
                {
                    charted += (n.hi[j] - n.lo[j]) * (n.hi[k] - n.lo[k]);
                }
            }
        }
        let (mut scan, mut cross, mut parameter) = (0, 0, 0);
        for link in &atlas.links {
            let [a, b] = link.strips;
            assert_eq!(labels[a], labels[b]);
            let (s, t) = (&atlas.strips[a], &atlas.strips[b]);
            assert_eq!(s.run.support.generator, t.run.support.generator);
            assert!(link.span[0] < link.span[1] && a != b);
            match link.seam {
                StripSeam::Plane { axis, value } if axis == j => {
                    scan += 1;
                    assert_eq!(s.run.ends[1].position, [value; 2]);
                    assert_eq!(t.run.ends[0].position, [value; 2]);
                }
                StripSeam::Plane { axis, value } => {
                    cross += 1;
                    assert_eq!(axis, k);
                    assert_eq!(s.transverse[1], value);
                    assert_eq!(t.transverse[0], value);
                }
                StripSeam::Parameter { .. } => parameter += 1,
            }
        }
        let (mut reference, mut definite, mut row_count) = (0, 0, 0);
        let mut events = Vec::new();
        for group in checks.chunks_exact(4) {
            let (row, pending) = cover.event_row(group[0].0, [j, k], 6, 5000).unwrap();
            assert_eq!(row.unresolved.len(), pending.len());
            events.extend(pending);
            for (p, q) in group {
                let mut rest = q.roots.iter().collect::<Vec<_>>();
                let f = cover.refine_at(*p, 100000).unwrap();
                if !f.unresolved.is_empty() || !compatible(q, &f) {
                    return Err("point refinement mismatch".into());
                }
                reference += rest.len();
                let mut row_rest = rest.clone();
                let overlaps = |r: &RootBox, c: SearchBox| {
                    r.unique.generator == c.generator
                        && r.unique.on_sheet == c.on_sheet
                        && (0..3).all(|a| {
                            r.within[a][1] >= c.args[a][0] && r.within[a][0] <= c.args[a][1]
                        })
                };
                for r in &row.runs {
                    if r.ends[0].position[1] < p[j] && p[j] < r.ends[1].position[0] {
                        let id = row_rest
                            .iter()
                            .position(|r0| overlaps(r0, r.support))
                            .ok_or("extra row root")?;
                        row_rest.swap_remove(id);
                        row_count += 1;
                    }
                }
                let mut edges = Vec::new();
                for s in &atlas.strips {
                    let [a, b] = s.transverse;
                    if p[k] < a || p[k] > b {
                        continue;
                    }
                    let [l, h] = s.run.ends;
                    if p[j] < l.position[0] || p[j] > h.position[1] {
                        continue;
                    }
                    if p[k] == a || p[k] == b || p[j] <= l.position[1] || p[j] >= h.position[0] {
                        edges.push(s.run.support);
                        continue;
                    }
                    let id = rest
                        .iter()
                        .position(|r| overlaps(r, s.run.support))
                        .ok_or("extra strip root")?;
                    rest.swap_remove(id);
                    definite += 1;
                }
                for r in rest {
                    if !edges.iter().any(|c| overlaps(r, *c))
                        && !atlas.pending.iter().any(|e| {
                            !matches!(e.test, ProjectionTest::Empty)
                                && (e.scan[0]..=e.scan[1]).contains(&p[j])
                                && (e.transverse[0]..=e.transverse[1]).contains(&p[k])
                                && overlaps(r, e.support)
                        })
                    {
                        return Err("lost strip root".into());
                    }
                }
            }
        }
        let stats = |list: &[EventBox]| {
            let mut counts = [0usize; 6];
            for e in list {
                counts[match e.test {
                    ProjectionTest::Empty => 0,
                    ProjectionTest::Regular => 1,
                    ProjectionTest::Fold { .. } => 2,
                    ProjectionTest::Unknown => 3,
                }] += 1;
                for b in &e.boundaries {
                    counts[match b {
                        BoundaryEvent::Corner { .. } => 4,
                        BoundaryEvent::Tangency { .. } => 5,
                    }] += 1;
                }
            }
            counts.map(|v| v.to_string()).join(",")
        };
        println!("{axis},{tile},{build_ms:.3},{atlas_ms:.3},{},{scan},{cross},{parameter},{reference},{definite},{row_count},{},{},{components},{charted:.9}",atlas.strips.len(),stats(&events),stats(&atlas.pending));
        return Ok(());
    }
    if mode == "events" {
        for depth in [12, 16] {
            let start = Instant::now();
            let mut cover = index
                .isolate_adaptive(lo, hi, dir, depth, 4_000_000)?
                .continue_boundaries(4_000_000);
            let mut ms = start.elapsed().as_secs_f64() * 1e3;
            for extra in [0, 2, 4, 6] {
                let start = Instant::now();
                if extra != 0 {
                    cover.refine_events(2, 1_000_000)?;
                }
                ms += start.elapsed().as_secs_f64() * 1e3;
                let mut area = 0.;
                let (mut open, mut branches) = (0, 0);
                for (i, n) in cover.nodes().iter().enumerate() {
                    branches += cover.branches(i).len();
                    open += n.unresolved.len();
                    if n.split.is_none()
                        && n.unresolved.is_empty()
                        && cover.nodes()[0].unresolved.is_empty()
                        && cover.branches(i).iter().all(|b| b.graphed())
                    {
                        area += (n.hi[j] - n.lo[j]) * (n.hi[k] - n.lo[k]);
                    }
                }
                let (mut reference, mut found, mut tests) = (0, 0, 0);
                for (p, q) in &checks {
                    reference += q.roots.len();
                    found += cover.at(*p).unwrap().roots.len();
                    let f = cover.refine_at(*p, 100000).unwrap();
                    tests += f.tested;
                    if !f.unresolved.is_empty() || !compatible(q, &f) {
                        return Err("event refinement mismatch".into());
                    }
                }
                let start = Instant::now();
                let (
                    mut runs,
                    mut regions,
                    mut splits,
                    mut source,
                    mut unmatched,
                    mut pending,
                    mut matched,
                ) = (0, 0, 0, 0, 0, 0, 0);
                let mut row_tests = 0;
                for group in checks.chunks_exact(4) {
                    let row = cover.refine_row(group[0].0, j, 6, 5000).unwrap();
                    row_tests += row.tested;
                    runs += row.runs.len();
                    pending += row.unresolved.len();
                    for (id, r) in row.runs.iter().enumerate() {
                        for (side, e) in r.ends.iter().enumerate() {
                            if let Some(next) = e.neighbor {
                                assert_eq!(row.runs[next].ends[1 - side].neighbor, Some(id));
                                if side == 1 {
                                    match e.cut {
                                        RunCut::Region => regions += 1,
                                        RunCut::Split { .. } => splits += 1,
                                        RunCut::Support { .. } => {
                                            return Err("joined source boundary".into())
                                        }
                                    }
                                }
                            } else if matches!(e.cut, RunCut::Support { .. }) {
                                source += 1;
                            } else if e.position[0] != lo[j] && e.position[1] != hi[j] {
                                unmatched += 1;
                            }
                        }
                    }
                    for (p, q) in group {
                        let t = p[j];
                        let mut rest = q.roots.iter().collect::<Vec<_>>();
                        let overlaps = |r: &RootBox, c: SearchBox| {
                            r.unique.generator == c.generator
                                && r.unique.on_sheet == c.on_sheet
                                && (0..3).all(|a| {
                                    r.within[a][1] >= c.args[a][0] && r.within[a][0] <= c.args[a][1]
                                })
                        };
                        for r in &row.runs {
                            if r.ends[0].position[1] < t && t < r.ends[1].position[0] {
                                let id = rest
                                    .iter()
                                    .position(|q| overlaps(q, r.support))
                                    .ok_or("extra row root")?;
                                rest.swap_remove(id);
                                matched += 1;
                            }
                        }
                        for q in rest {
                            if !row
                                .unresolved
                                .iter()
                                .any(|([a, b], cell)| *a <= t && t <= *b && overlaps(q, *cell))
                                && !row.runs.iter().any(|r| {
                                    r.ends
                                        .iter()
                                        .any(|e| (e.position[0]..=e.position[1]).contains(&t))
                                        && overlaps(q, r.support)
                                })
                            {
                                return Err("lost row root".into());
                            }
                        }
                    }
                }
                let row_ms = start.elapsed().as_secs_f64() * 1e3;
                println!("{axis},{tile},{depth},{extra},{},{ms:.3},{area:.9},{open},{branches},{reference},{found},{tests},{runs},{regions},{splits},{source},{unmatched},{pending},{matched},{row_ms:.3},{row_tests}",cover.tested());
            }
        }
        return Ok(());
    }
    if mode == "continue" {
        for depth in [4, 8, 12, 16] {
            let start = Instant::now();
            let tree = index.isolate_adaptive(lo, hi, dir, depth, 4_000_000)?;
            let ms = start.elapsed().as_secs_f64() * 1000.;
            let before = tree.tested();
            let open: usize = tree.nodes().iter().map(|n| n.unresolved.len()).sum();
            let area = |a: [f64; 3], b: [f64; 3]| (b[j] - a[j]) * (b[k] - a[k]);
            let uniform: f64 = tree
                .nodes()
                .iter()
                .filter(|n| {
                    n.split.is_none()
                        && n.unresolved.is_empty()
                        && tree.nodes()[0].unresolved.is_empty()
                })
                .map(|n| area(n.lo, n.hi))
                .sum();
            let found: usize = checks
                .iter()
                .map(|(p, _)| tree.at(*p).unwrap().roots.len())
                .sum();
            let start = Instant::now();
            let cover = tree.continue_boundaries(4_000_000);
            let elapsed = start.elapsed().as_secs_f64() * 1000.;
            let (mut samples, mut narrow) = (0, 0);
            let (mut count, mut graphs, mut traces, mut left) = (0, 0, 0, 0);
            let (mut regular, mut charted, mut full) = (0., 0., 0.);
            for (i, n) in cover.nodes().iter().enumerate() {
                left += n.unresolved.len();
                let branches = cover.branches(i);
                count += branches.len();
                let mut all = true;
                let mid = std::array::from_fn(|l| (n.lo[l] + n.hi[l]) * 0.5);
                for (branch, b) in branches.iter().enumerate() {
                    if b.graphed() {
                        graphs += 1;
                    } else {
                        all = false;
                    }
                    let cuts = b.crossings(mid);
                    traces += cuts.len();
                    // Sample a bounded number of possible crossings at the
                    // transverse midpoint. Width measures interval precision.
                    if samples < 128 && !cuts.is_empty() {
                        let tight = cover.trace(i, branch, mid, 10).unwrap();
                        for (coarse, cut) in cuts.iter().zip(tight) {
                            let [l, h] = cut.position;
                            if l < coarse.position[0] || h > coarse.position[1] {
                                return Err("trace enclosure did not tighten".into());
                            }
                            if samples < 128 && l <= n.hi[cut.axis] && h >= n.lo[cut.axis] {
                                samples += 1;
                                if h - l < 1e-6 {
                                    narrow += 1;
                                }
                            }
                        }
                    }
                }
                if n.split.is_none()
                    && n.unresolved.is_empty()
                    && cover.nodes()[0].unresolved.is_empty()
                {
                    let a = area(n.lo, n.hi);
                    regular += a;
                    if all {
                        charted += a;
                    }
                    if branches.is_empty() {
                        full += a;
                    }
                }
            }
            let (mut reference, mut classified, mut tests, mut pending, mut different) =
                (0, 0, 0, 0, 0);
            for (p, q) in &checks {
                reference += q.roots.len();
                classified += cover.at(*p).unwrap().roots.len();
                let f = cover.refine_at(*p, 100000).unwrap();
                tests += f.tested;
                pending += f.unresolved.len();
                if !compatible(q, &f) {
                    different += 1;
                }
            }
            println!("{axis},{tile},{depth},{before},{ms:.3},{},{elapsed:.3},{open},{count},{graphs},{traces},{left},{uniform:.6},{full:.6},{regular:.6},{charted:.6},{reference},{found},{classified},{tests},{pending},{different},{samples},{narrow}",cover.tested()-before);
            if different != 0 || pending != 0 {
                return Err("continuation reference check failed".into());
            }
        }
        return Ok(());
    }
    // Compute the same 4 by 4 cover from scratch for a cost baseline.
    let start = Instant::now();
    let mut tests = 0;
    let mut roots = 0;
    let mut open = 0;
    for i in 0..16 {
        let mut a = lo;
        a[j] += (i % 4) as f64 * 0.25;
        a[k] += (i / 4) as f64 * 0.25;
        let mut b = a;
        b[j] += 0.25;
        b[k] += 0.25;
        let report = index.isolate_region(a, b, dir, 100_000)?;
        tests += report.tested;
        roots += report.roots.len();
        open += report.unresolved.len();
    }
    eprintln!(
        "uniform axis {axis} tile {tile} tests {tests} roots {roots} open {open} ms {:.3}",
        start.elapsed().as_secs_f64() * 1000.
    );
    for depth in [0, 4, 8, 12, 16] {
        let start = Instant::now();
        let tree = index.isolate_adaptive(lo, hi, dir, depth, 4_000_000)?;
        let ms = start.elapsed().as_secs_f64() * 1000.;
        let (mut stored, mut roots, mut open, mut complete) = (0, 0., 0., 0.);
        for n in tree.nodes() {
            stored += n.roots.len();
            let area = (n.hi[j] - n.lo[j]) * (n.hi[k] - n.lo[k]);
            roots += n.roots.len() as f64 * area;
            open += n.unresolved.len() as f64 * area;
            if n.split.is_none() && tree.at(n.lo).unwrap().unresolved.is_empty() {
                complete += area;
            }
        }
        let start = Instant::now();
        let refined: Vec<_> = checks
            .iter()
            .map(|(point, _)| tree.refine_at(*point, 100_000).unwrap())
            .collect();
        let refine_ms = start.elapsed().as_secs_f64() * 1000.;
        let reference_tests: usize = checks.iter().map(|(_, q)| q.tested).sum();
        let refine_tests: usize = refined.iter().map(|q| q.tested).sum();
        let refine_open: usize = refined.iter().map(|q| q.unresolved.len()).sum();
        let refine_different = checks
            .iter()
            .zip(&refined)
            .filter(|((_, q), r)| !compatible(q, r))
            .count();
        let (mut isolated, mut pending, mut missing, mut extra) = (0, 0, 0, 0);
        for (point, q) in &checks {
            let mut r = tree.at(*point).unwrap();
            for root in &q.roots {
                let same = |g: &SearchBox, b: [[f64; 2]; 3]| {
                    g.generator == root.unique.generator
                        && g.on_sheet == root.unique.on_sheet
                        && (0..3)
                            .all(|i| root.within[i][0] <= b[i][1] && b[i][0] <= root.within[i][1])
                };
                if let Some(i) = r.roots.iter().position(|a| same(&a.unique, a.within)) {
                    isolated += 1;
                    r.roots.swap_remove(i);
                } else if r.unresolved.iter().any(|a| same(a, a.args)) {
                    pending += 1;
                } else {
                    missing += 1;
                }
            }
            extra += r.roots.len();
        }
        println!("{axis},{tile},{depth},{},{},{ms:.3},{stored},{roots:.4},{open:.4},{complete:.6},{},{isolated},{pending},{missing},{extra},{reference_tests},{refine_tests},{refine_ms:.3},{refine_open},{refine_different}",tree.nodes().len(),tree.tested(),checks.len());
        if missing != 0 || extra != 0 || (refine_open == 0 && refine_different != 0) {
            return Err(format!(
                "adaptive cover disagrees with reference at axis {axis}, depth {depth}"
            ));
        }
    }
    Ok(())
}
