//! **The swept solid, closed** (#721 X6, `brep::swept::closed`, docs/swept-solid-design.md): a
//! polyhedral tool under a slide or a turn, built as one B-rep by the design's pipeline — the
//! candidate faces (faces at the end poses, silhouette edges and contact lines swept), a box split
//! by them, each cell kept by the kernel's membership — or, turned whole, as its solid of
//! revolution. Under a turn each is held to the volume its slices sweep (`turned_volume`). Held to
//! what is known apart from it: a
//! box slid on a slant is a zonotope, its volume `lx ly lz + |Dx| ly lz + |Dy| lx lz + |Dz| lx ly`;
//! an L-shaped prism's sweep is its two blocks' sweeps united (`sweep(A ∪ B) = sweep(A) ∪
//! sweep(B)`), each built alone; and every built solid's points agree with membership at seeded
//! points. Sampled where it samples.
use crate::brep::simpson;
use crate::common::block;
use gcs_core::brep::boolean::{Op,combined};
use gcs_core::brep::props::volume;
use gcs_core::brep::swept::closed::closed;
use gcs_core::brep::swept::member::{Solid,Swept};
use gcs_core::brep::topo::Brep;
use gcs_core::brep::trajectory::{Screw,Trajectory};
use gcs_core::space::{norm,unit};

/// The slide carrying a tool by `d` over the roll `[0, 1]`.
pub(crate) fn slide(d: [f64;3]) -> Trajectory {
    Trajectory::Twist(Screw {origin:[0.;3],axis:unit(d),ratio:0.,advance:norm(d)*std::f64::consts::TAU})
}

/// `built`, the closed sweep of `tool` under `path`, read against membership at seeded points of
/// its box: every settled point inside it a member, every one outside not.
pub(crate) fn agrees(built: &Brep,tool: &Brep,path: &Trajectory) { agrees_over(built,tool,path,[0.,1.]) }

/// `agrees` over the roll `roll`.
pub(crate) fn agrees_over(built: &Brep,tool: &Brep,path: &Trajectory,roll: [f64;2]) {
    let (solid,body) = (Solid::new(tool,0.002,1.).unwrap(),Solid::new(built,0.002,1.).unwrap());
    let swept = Swept::new(&solid,path,roll);
    let (lo,hi) = built.bounds();
    let mut rng = gcs_core::rng::Rng::new(6);
    let mut held = 0;
    for _ in 0..200 {
        let p: [f64;3] = std::array::from_fn(|k| rng.uniform(lo[k]-0.2,hi[k]+0.2));
        let d = body.signed_distance(p);
        if d.abs() < 0.01 { continue }
        let Ok(member) = swept.member(p) else { continue };
        assert_eq!(member,d < 0.,"at {p:?}: membership {member}, the built solid's distance {d}");
        held += 1;
    }
    assert!(held > 150,"{held} points held");
}

/// The turn about the line through `o` along `axis` by `angle` radians over the roll `[0, 1]`.
pub(crate) fn turn(o: [f64;3],axis: [f64;3],angle: f64) -> Trajectory {
    Trajectory::Twist(Screw {origin:o,axis:unit(axis),ratio:angle,advance:0.})
}

/// **A block leaning to a screw's axis closes into its helical sweep** (#777 M5's gate: the leaning
/// block under a screw, docs/swept-solid-design.md's "tried and set aside, for a leaning edge under
/// a screw"): its leaning edges, and its leaning faces' contact lines (where a face's normal is
/// square to the screw's velocity), each screw into a patch of a ruled helicoid bounded inside the
/// domain, its rim standing in a cell just past the candidates that seal it, its meetings stopping
/// partway across the faces it meets. Held to its volume apart from the build
/// (`leaning_sweep_volume`) to 1e-6, and to membership at seeded points.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, #777 M5: the leaning block's build takes minutes")]
fn a_block_leaning_to_a_screws_axis_closes_into_its_helical_sweep() {
    let (lean,off) = (0.35,3.);
    let tool = leaning(lean,off);
    let (theta,advance) = (1.,2.);
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:theta,advance});
    let expected = leaning_sweep_volume(lean,off,theta,advance/std::f64::consts::TAU/theta);
    eprintln!("a block leaning to a screw's axis: its sweep {expected} apart from the build");
    let built = closed(&tool,&path,[0.,1.],0.002,1e-6).unwrap();
    assert!((volume(&built)-expected).abs() <= 1e-6*expected,"{} against {expected}",volume(&built));
    agrees(&built,&tool,&path);
}

/// **The volume a block leaning to a screw's axis sweeps** (`leaning(lean, off)`, turned `Θ` about
/// the world's `z` and climbing `k` a radian), apart from the kernel. In helical coordinates
/// `(ρ, ψ, ζ = z − kψ)`, volume `ρ dρ dψ dζ`, the screw is a shift of `ψ` by `[0, Θ]`, so the sweep's
/// slice by the cylinder of radius `ρ` is the block's slice `S_ρ` stretched along `ψ` — its area
/// read line by line of constant `ψ'`: there the sweep holds `ζ` where some `ψ ∈ [ψ' − Θ, ψ']` does,
/// and on each run of `ψ` where the vertical line meets the block (between `z_lo(ψ)` and
/// `z_hi(ψ)`, clipped exactly) that is the interval from the least `z_lo − kψ` to the greatest
/// `z_hi − kψ`, read at the window's ends and at the run's interior extremes. The runs are where a
/// line meets the block at all — two of them at some radii, which is why a helix can meet the block
/// twice and the sweep is less than its own volume and `Θ ∫ ρ L(ρ) dρ`. The section is smooth
/// between the run ends and extremes and those shifted by `Θ`, integrated by Gauss–Legendre on
/// those pieces, and `ρ` likewise between the radii of the block's corners and of its edges'
/// points nearest the axis.
fn leaning_sweep_volume(lean: f64,off: f64,theta: f64,k: f64) -> f64 {
    let (sn,cs) = lean.sin_cos();
    // the vertical line at (x, y): the block's bottom and top along it, and how far it is from
    // missing the block (positive where it meets it); local (x − off, c y + s z, −s y + c z)
    let line = |x: f64,y: f64| -> (f64,f64,f64) {
        let (mut lo,mut hi) = (f64::NEG_INFINITY,f64::INFINITY);
        for (a,b,h) in [(cs*y,sn,0.5),(-sn*y,cs,0.75)] {
            let (z0,z1) = ((-h-a)/b,(h-a)/b);
            lo = lo.max(z0.min(z1));
            hi = hi.min(z0.max(z1));
        }
        (lo,hi,(x-off).min(1.-(x-off)).min(hi-lo))
    };
    let corners: Vec<[f64;3]> = (0..8).map(|i| {
        let (x,y,z) = (off+(i&1) as f64,if i&2 == 0 { -0.5 } else { 0.5 },if i&4 == 0 { -0.75 } else { 0.75 });
        [x,cs*y-sn*z,sn*y+cs*z]
    }).collect();
    let pieces = |breaks: &[f64],n: usize,f: &dyn Fn(f64) -> f64| -> f64 {
        let mut sum = 0.;
        for w in breaks.windows(2) { for j in 0..n {
            let (a,b) = (w[0]+(w[1]-w[0])*j as f64/n as f64,w[0]+(w[1]-w[0])*(j+1) as f64/n as f64);
            for (x,g) in gcs_core::integral::GAUSS8 { sum += 0.5*(b-a)*g*f(0.5*(a+b)+0.5*(b-a)*x) }
        } }
        sum
    };
    // ρ from the block's face nearest the axis to its farthest corner, broken at the corners' radii
    // and at each edge's point nearest the axis
    let radius = |p: [f64;3]| p[0].hypot(p[1]);
    let mut radii: Vec<f64> = corners.iter().map(|&p| radius(p)).collect();
    radii.push(off);
    for i in 0..8usize { for j in 0..8usize { if (i^j).count_ones() == 1 && i < j {
        let (a,b) = (corners[i],corners[j]);
        let (dx,dy) = (b[0]-a[0],b[1]-a[1]);
        let q = dx*dx+dy*dy;
        if q <= 1e-24 { continue }
        let t = -(a[0]*dx+a[1]*dy)/q;
        if 0. < t && t < 1. { radii.push((a[0]+t*dx).hypot(a[1]+t*dy)) }
    } } }
    let far = radii.iter().copied().fold(0.,f64::max);
    radii.retain(|&r| r >= off);
    radii.sort_by(f64::total_cmp);
    radii.dedup_by(|a,b| (*a-*b).abs() <= 1e-12);
    debug_assert!(radii.last() == Some(&far));
    pieces(&radii,64,&|rho| rho*helical_section_area(&line,[-0.7,0.7],&[],rho,theta,k))
}

/// **The area of the slice by the cylinder of radius `rho` about the world's `z` axis of what a
/// tool sweeps screwed `Θ` about it, climbing `k` a radian**, in helical coordinates
/// `(ψ, ζ = z − kψ)`: the leaning block's method (`leaning_sweep_volume`), for any tool read by
/// `line(x, y)`, the tool's bottom and top along the vertical line at `(x, y)` and how far that
/// line is from missing it (positive where it meets it), whose angles at that radius all lie within
/// `[p_lo, p_hi]`. The runs of `ψ` where the line meets the tool are found between samples, and the
/// sweep's section at `ψ'` is the union of each run's interval of `ζ` over the window
/// `[ψ' − Θ, ψ']`, smooth between the runs' ends and extremes, the angles `kinks` where the tool's
/// bottom or top turns a corner, and those shifted by `Θ`.
fn helical_section_area(line: &dyn Fn(f64,f64) -> (f64,f64,f64),[p_lo,p_hi]: [f64;2],kinks: &[f64],rho: f64,theta: f64,k: f64) -> f64 {
    let root = |f: &dyn Fn(f64) -> f64,mut a: f64,mut b: f64| {
        let fa = f(a) > 0.;
        for _ in 0..100 { let m = 0.5*(a+b); if (f(m) > 0.) == fa { a = m } else { b = m } }
        0.5*(a+b)
    };
    let least = |f: &dyn Fn(f64) -> f64,mut a: f64,mut b: f64| {
        for _ in 0..100 { let (m1,m2) = (a+(b-a)*0.381966,a+(b-a)*0.618034); if f(m1) < f(m2) { b = m2 } else { a = m1 } }
        0.5*(a+b)
    };
    let at = |p: f64| line(rho*p.cos(),rho*p.sin());
    let gap = |p: f64| at(p).2;
    // the runs of ψ where the line meets the block, a run between samples found at its gap's
    // greatest
    let n = 1000;
    let ps: Vec<f64> = (0..=n).map(|i| p_lo+(p_hi-p_lo)*i as f64/n as f64).collect();
    let g: Vec<f64> = ps.iter().map(|&p| gap(p)).collect();
    let mut runs = vec![];
    let mut start = None;
    for i in 0..=n {
        if g[i] > 0. && start.is_none() { start = Some(if i > 0 { root(&gap,ps[i-1],ps[i]) } else { ps[0] }) }
        if g[i] > 0. && (i == n || g[i+1] <= 0.) {
            runs.push((start.take().unwrap(),if i < n { root(&gap,ps[i],ps[i+1]) } else { ps[n] }));
        }
        if i > 0 && i < n && g[i] <= 0. && g[i] >= g[i-1] && g[i] >= g[i+1] {
            let p = least(&|q| -gap(q),ps[i-1],ps[i+1]);
            if gap(p) > 0. { runs.push((root(&gap,ps[i-1],p),root(&gap,ps[i+1],p))) }
        }
    }
    if runs.is_empty() { return 0. }
    // `z_lo − kψ` and `−(z_hi − kψ)`, each least at a run's ends and its interior minima
    let bottom = |p: f64| at(p).0-k*p;
    let top = |p: f64| -(at(p).1-k*p);
    let ends: [&dyn Fn(f64) -> f64;2] = [&bottom,&top];
    let minima: Vec<[Vec<(f64,f64)>;2]> = runs.iter().map(|&(a,b)| ends.map(|f| {
        let m = 200;
        let qs: Vec<f64> = (0..=m).map(|t| a+(b-a)*t as f64/m as f64).collect();
        let v: Vec<f64> = qs.iter().map(|&q| f(q)).collect();
        (1..m).filter(|&t| v[t] <= v[t-1] && v[t] <= v[t+1])
            .map(|t| { let q = least(f,qs[t-1],qs[t+1]); (q,f(q)) }).collect()
    })).collect();
    // the sweep's section at ψ': the union of each run's interval over the window
    let section = |pp: f64| -> f64 {
        let mut spans: Vec<(f64,f64)> = vec![];
        for (&(a,b),mins) in runs.iter().zip(&minima) {
            let (u,v) = (a.max(pp-theta),b.min(pp));
            if u > v { continue }
            let low = |j: usize| mins[j].iter().filter(|&&(q,_)| u < q && q < v).map(|&(_,f)| f)
                .fold(ends[j](u).min(ends[j](v)),f64::min);
            spans.push((low(0),-low(1)));
        }
        spans.sort_by(|x,y| x.0.total_cmp(&y.0));
        let (mut length,mut current) = (0.,None::<(f64,f64)>);
        for (x,y) in spans {
            current = match current {
                Some((c0,c1)) if x <= c1 => Some((c0,c1.max(y))),
                Some((c0,c1)) => { length += c1-c0; Some((x,y)) }
                None => Some((x,y)),
            };
        }
        length+current.map_or(0.,|(c0,c1)| c1-c0)
    };
    let mut breaks: Vec<f64> = runs.iter().zip(&minima).flat_map(|(&(a,b),mins)|
        [a,b].into_iter().chain(mins.iter().flatten().map(|&(q,_)| q)).collect::<Vec<_>>())
        .chain(kinks.iter().copied().filter(|&q| runs.iter().any(|&(a,b)| a < q && q < b)))
        .flat_map(|q| [q,q+theta]).collect();
    breaks.sort_by(f64::total_cmp);
    breaks.dedup();
    cos_pieces(&breaks,4,&section)
}

/// `∫ f` over each window between `breaks`, each in `n` pieces of Gauss–Legendre after the map
/// `x = a + (b − a)(1 − cos t)/2`, which takes the square roots a round side brings at a window's
/// ends (where a run of the slice starts or ends, or a rim begins to be reached).
fn cos_pieces(breaks: &[f64],n: usize,f: &dyn Fn(f64) -> f64) -> f64 {
    let mut sum = 0.;
    for w in breaks.windows(2) { for j in 0..n {
        let (a,b) = (std::f64::consts::PI*j as f64/n as f64,std::f64::consts::PI*(j+1) as f64/n as f64);
        for (x,g) in gcs_core::integral::GAUSS8 {
            let t = 0.5*(a+b)+0.5*(b-a)*x;
            sum += 0.5*(b-a)*g*f(w[0]+(w[1]-w[0])*0.5*(1.-t.cos()))*(w[1]-w[0])*0.5*t.sin();
        }
    } }
    sum
}

/// A block leaning to the axis: `block` turned `lean` about the world's `x` and moved out `off`.
fn leaning(lean: f64,off: f64) -> Brep {
    let m = gcs_core::brep::geom::Rigid::turn([0.;3],[1.,0.,0.],lean).then(&gcs_core::brep::geom::Rigid {t:[off,0.,0.],..gcs_core::brep::geom::Rigid::identity()});
    block([0.,-0.5,-0.75],[1.,0.5,0.75]).moved(&m)
}

/// The radii a convex tool's slice at height `z` spans about the world's `z` axis: the nearest of
/// it and the farthest, its edges cut by the slice.
fn spans(tool: &Brep,z: f64) -> Option<(f64,f64)> {
    let ring = slice(tool,z)?;
    let far = ring.iter().map(|p| p[0].hypot(p[1])).fold(0.,f64::max);
    // the slice holds the axis where the origin is left of every side of the ring
    let holds = (0..ring.len()).all(|k| {
        let (a,b) = (ring[k],ring[(k+1)%ring.len()]);
        (b[0]-a[0])*(-a[1])-(b[1]-a[1])*(-a[0]) >= 0.
    });
    if holds { return Some((0.,far)) }
    let near = (0..ring.len()).map(|k| {
        let (a,b) = (ring[k],ring[(k+1)%ring.len()]);
        let (dx,dy) = (b[0]-a[0],b[1]-a[1]);
        let t = (-(a[0]*dx+a[1]*dy)/(dx*dx+dy*dy)).clamp(0.,1.);
        (a[0]+t*dx).hypot(a[1]+t*dy)
    }).fold(f64::INFINITY,f64::min);
    Some((near,far))
}

/// The volume of a convex `tool`'s solid of revolution about the world's `z` axis, apart from any
/// build: `∫ π (ρ_max² − ρ_min²) dz` over its slices' radial spans (`spans`), by Simpson's rule
/// between the heights its vertices stand at.
pub(crate) fn revolved_volume(tool: &Brep) -> f64 {
    between_vertices(&[tool],4000,&|z| spans(tool,z).map_or(0.,|(near,far)| std::f64::consts::PI*(far*far-near*near)))
}

/// `∫ area(z) dz` over the heights the `parts`' vertices stand at, by Simpson's rule on `n` steps
/// between each two (the slices' combinatorics, so `area`'s kinks, change only there).
fn between_vertices(parts: &[&Brep],n: usize,area: &dyn Fn(f64) -> f64) -> f64 {
    let mut heights: Vec<f64> = parts.iter().flat_map(|t| t.vertices().iter().map(|v| v.p[2])).collect();
    heights.sort_by(f64::total_cmp);
    heights.dedup_by(|a,b| (*a-*b).abs() < 1e-12);
    heights.windows(2).map(|w| simpson(w[0],w[1],n,|z| area(z.clamp(w[0]+1e-12,w[1]-1e-12)))).sum()
}

/// The volume `tool` sweeps turned by `angle` about the world's `z` axis, apart from the build:
/// each slice's swept area `∫ L(ρ) ρ dρ`, `L` the angle the circle of radius `ρ` sweeps (its arcs
/// within the slice, each carried through the turn, united), by Gauss–Legendre between the radii
/// where `L` turns (the slice's corners' and its sides' feet), cut `pieces` times more; and the
/// areas by Simpson's rule on `n` steps between the heights the tool's vertices stand at
/// (`between_vertices`). The tool is the union of the convex `parts`: on each circle the arcs of
/// every part's slice, each carried through the turn, united.
fn turned_volume(parts: &[&Brep],angle: f64,n: usize,pieces: usize) -> f64 {
    use std::f64::consts::TAU;
    // the arcs of the circle of radius `r` within a convex slice, by angle
    let arcs = |ring: &[[f64;2]],r: f64| -> Vec<[f64;2]> {
        let inside = |phi: f64| { let p = [r*phi.cos(),r*phi.sin()]; (0..ring.len()).all(|k| {
            let (a,b) = (ring[k],ring[(k+1)%ring.len()]);
            (b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0]) >= 0. }) };
        let mut cuts: Vec<f64> = Vec::new();
        for k in 0..ring.len() {
            let (a,b) = (ring[k],ring[(k+1)%ring.len()]);
            let d = [b[0]-a[0],b[1]-a[1]];
            let (qa,qb,qc) = (d[0]*d[0]+d[1]*d[1],2.*(a[0]*d[0]+a[1]*d[1]),a[0]*a[0]+a[1]*a[1]-r*r);
            let disc = qb*qb-4.*qa*qc;
            if disc < 0. { continue }
            for s in [-1.,1.] {
                let t = (-qb+s*disc.sqrt())/(2.*qa);
                if (0. ..1.).contains(&t) { cuts.push((a[1]+t*d[1]).atan2(a[0]+t*d[0])) }
            }
        }
        if cuts.is_empty() { return if inside(0.) { vec![[0.,TAU]] } else { vec![] } }
        cuts.sort_by(f64::total_cmp);
        (0..cuts.len()).filter_map(|k| {
            let (a,b) = (cuts[k],if k+1 < cuts.len() { cuts[k+1] } else { cuts[0]+TAU });
            inside(0.5*(a+b)).then_some([a,b])
        }).collect()
    };
    // the angle a set of arcs covers carried through the turn: united on the circle, unrolled from
    // the start of the first
    let covered = |arcs: &[[f64;2]]| -> f64 {
        if arcs.is_empty() { return 0. }
        if arcs.iter().any(|a| a[1]-a[0] >= TAU) { return TAU }
        let base = arcs.iter().map(|a| a[0]).fold(f64::INFINITY,f64::min);
        let mut spans: Vec<[f64;2]> = arcs.iter().flat_map(|a| [[a[0]-base,a[1]+angle-base],[a[0]-base-TAU,a[1]+angle-base-TAU]]).collect();
        spans.sort_by(|x,y| x[0].total_cmp(&y[0]));
        let (mut total,mut reach) = (0.,f64::NEG_INFINITY);
        for s in spans {
            let (a,b) = (s[0].max(reach).max(0.),s[1].min(TAU));
            if b > a { total += b-a }
            reach = reach.max(s[1]);
        }
        total
    };
    let area = |z: f64| -> f64 {
        let rings: Vec<Vec<[f64;2]>> = parts.iter().filter_map(|t| slice(t,z)).collect();
        if rings.is_empty() { return 0. }
        let mut radii: Vec<f64> = vec![0.];
        for ring in &rings {
            for k in 0..ring.len() {
                let (a,b) = (ring[k],ring[(k+1)%ring.len()]);
                radii.push(a[0].hypot(a[1]));
                let d = [b[0]-a[0],b[1]-a[1]];
                let t = -(a[0]*d[0]+a[1]*d[1])/(d[0]*d[0]+d[1]*d[1]);
                if t > 0. && t < 1. { radii.push((a[0]+t*d[0]).hypot(a[1]+t*d[1])) }
            }
        }
        radii.sort_by(f64::total_cmp);
        let mut total = 0.;
        for w in radii.windows(2) {
            for p in 0..pieces {
                let (r0,r1) = (w[0]+(w[1]-w[0])*p as f64/pieces as f64,w[0]+(w[1]-w[0])*(p+1) as f64/pieces as f64);
                let (m,h) = (0.5*(r0+r1),0.5*(r1-r0));
                for (x,wt) in gcs_core::integral::GAUSS8 {
                    let r = m+h*x;
                    let all: Vec<[f64;2]> = rings.iter().flat_map(|ring| arcs(ring,r)).collect();
                    total += wt*h*covered(&all)*r
                }
            }
        }
        total
    };
    between_vertices(parts,n,&area)
}

/// `tool`'s slice at height `z`, a convex ring counter-clockwise.
fn slice(tool: &Brep,z: f64) -> Option<Vec<[f64;2]>> {
    let pts: Vec<[f64;2]> = tool.edges().iter().filter_map(|e| {
        let (p,q) = (e.point(e.t[0],tool.vertices()),e.point(e.t[1],tool.vertices()));
        if (p[2]-z)*(q[2]-z) > 0. || p[2] == q[2] { return None }
        let t = (z-p[2])/(q[2]-p[2]);
        Some([p[0]+t*(q[0]-p[0]),p[1]+t*(q[1]-p[1])])
    }).collect();
    if pts.len() < 3 { return None }
    let c = [pts.iter().map(|p| p[0]).sum::<f64>()/pts.len() as f64,pts.iter().map(|p| p[1]).sum::<f64>()/pts.len() as f64];
    let mut ring = pts;
    ring.sort_by(|a,b| (a[1]-c[1]).atan2(a[0]-c[0]).total_cmp(&(b[1]-c[1]).atan2(b[0]-c[0])));
    Some(ring)
}

/// **A block leaning to the axis turned part of a turn is its slices swept**: its arrangement —
/// the faces at both end poses, its edges' hyperboloids, its faces' contact cones and cylinders —
/// one split of the box by all of them at once, each cell classified, and the members' boundary
/// selected (#735: no separator, no order of cuts, no Boolean a cell, no union). Its touches are
/// the arrangement's: a face at an end pose holding the ruling of a hyperboloid it is tangent to, a
/// hyperboloid touching the cylinder of its throat's radius round the throat, a plane crossing that
/// circle where the two meetings it lays are tangent. Held to the volume its slices sweep, worked
/// apart from the build: at each height and radius the circle's arcs within the slice, each carried
/// through the turn, united (`turned_volume`), to 1e-6; and to membership.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about 85 s: a leaning block's part turn, one arrangement of 17 candidates")]
fn a_block_leaning_to_the_axis_turned_part_of_a_turn_is_its_slices_swept() {
    let tool = leaning(0.35,3.);
    let path = turn([0.;3],[0.,0.,1.],2.);
    let built = closed(&tool,&path,[0.,1.],0.002,1e-6).unwrap();
    let expected = turned_volume(&[&tool],2.,200,8);
    assert!((volume(&built)-expected).abs() <= 1e-6*expected,"{} against {expected}",volume(&built));
    agrees(&built,&tool,&path);
}

/// **The same part turn at a tenth of the tolerance** (#735's regression gate): the one
/// arrangement held at 1e-7, where a face at an end pose holding a hyperboloid's ruling is met in
/// that ruling and its partner whatever the tolerance (`ssi`: a constant at the centre that is
/// nothing but rounding), and crossings a hair from vertices leave pieces shorter than a vertex's
/// reach (collapsed, `tolerant`).
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about 90 s: a leaning block's part turn at 1e-7")]
fn a_block_leaning_to_the_axis_turned_part_of_a_turn_holds_at_a_tenth_of_the_tolerance() {
    let tool = leaning(0.35,3.);
    let path = turn([0.;3],[0.,0.,1.],2.);
    let built = closed(&tool,&path,[0.,1.],0.002,1e-7).unwrap();
    let expected = turned_volume(&[&tool],2.,200,8);
    assert!((volume(&built)-expected).abs() <= 1e-6*expected,"{} against {expected}",volume(&built));
    agrees(&built,&tool,&path);
}

/// **A bar turned through all but its own width meets itself, and the pipeline trims it** (X5 and
/// X1 under a turn): turned 6 radians, its end pose overlaps its start, and the faces at the two
/// poses and the cylinders its edges along the axis turn into bury one another where they meet,
/// which membership drops. Held to the volume its slices sweep, each circle's arc carried through
/// the turn and united round the circle (`turned_volume`), and to membership.
#[test]
fn a_bar_turned_through_all_but_its_width_meets_itself() {
    let bar = block([2.,0.,0.],[3.,1.,1.]);
    let path = turn([0.;3],[0.,0.,1.],6.);
    let built = closed(&bar,&path,[0.,1.],0.002,1e-7).unwrap();
    let expected = turned_volume(&[&bar],6.,4,256);
    assert!((volume(&built)-expected).abs() <= 1e-8*expected,"{} against {expected}",volume(&built));
    agrees(&built,&bar,&path);
}

/// **An L-shaped prism turned is its blocks' sweeps united** (X3 under a turn): its concave edge's
/// faces' sheets cross, the arrangement splits them where they do and membership drops what is
/// buried. Held to the volume the two blocks' slices sweep together (`turned_volume`, each
/// circle's arcs of both carried and united) and to membership.
#[test]
fn an_l_shaped_prism_turned_is_its_blocks_sweeps_united() {
    let (a,b) = (block([2.,0.,0.],[4.,1.,1.]),block([2.,1.,0.],[3.,3.,1.]));
    let tool = combined(&a,&b,Op::Union,0.).unwrap();
    let path = turn([0.;3],[0.,0.,1.],1.);
    let built = closed(&tool,&path,[0.,1.],0.002,1e-7).unwrap();
    let expected = turned_volume(&[&a,&b],1.,4,64);
    assert!((volume(&built)-expected).abs() <= 1e-7*expected,"{} against {expected}",volume(&built));
    agrees(&built,&tool,&path);
}

/// **A frustum screwed beside the axis closes into its helical sweep** (#780 C2, a cone under a
/// screw: an end mill's chamfer, a countersink screwed): `build::cone`'s frustum, radii 1 and 0.4
/// one apart along its upright axis 3 from the screw's, screwed a radian while it climbs 2 a roll.
/// Its side's normal `cos α ρ̂ − sin α z` is square to the screw's velocity along two rulings
/// turned off the plane through both axes by `asin(κ tan α / (ω d))`, whatever the height along
/// them; each leans to the axis and screws into a patch of a ruled helicoid (#777 M5's
/// `Cutter::Patch`), which the frustum at each end pose touches along that ruling. Its rims' discs
/// screw into their ramps. Held to its volume read in helical coordinates apart from the build
/// (`screwed_stadium_volume`), which a Monte Carlo of the definition holds in turn
/// (`screwed_stadium_by_sampling`), and to membership at seeded points.
#[test]
fn a_frustum_screwed_beside_the_axis_closes_into_its_helical_sweep() {
    use std::f64::consts::TAU;
    let (d,r0,r1,h) = (3.,1.,0.4,1.);
    let tool = gcs_core::brep::build::cone([d,0.,0.],[0.,0.,1.],r0,r1,h).unwrap();
    let (theta,advance) = (1.,2.);
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:theta,advance});
    let k = advance/TAU/theta;
    let stadium = Stadium {a:[d,0.],b:[d,0.],r0,r1,h};
    // the method held first where the answer is known: unscrewed, the frustum's own volume; a drum,
    // `π r² h + Θ (2 d r h + k π r²)`
    // (`a_drum_screwed_beside_the_axis_closes_into_its_helical_sweep`)
    let own = std::f64::consts::PI*h*(r0*r0+r0*r1+r1*r1)/3.;
    let still = screwed_stadium_volume(stadium,0.,k);
    assert!((still-own).abs() <= 1e-8*own,"unscrewed {still} against {own}");
    let drum = std::f64::consts::PI*r0*r0*h+theta*(2.*d*r0*h+k*std::f64::consts::PI*r0*r0);
    let read = screwed_stadium_volume(Stadium {r1:r0,..stadium},theta,k);
    assert!((read-drum).abs() <= 1e-8*drum,"the drum {read} against {drum}");
    let expected = screwed_stadium_volume(stadium,theta,k);
    let (sampled,sigma) = screwed_stadium_by_sampling(stadium,theta,k,100_000);
    assert!((sampled-expected).abs() <= 4.*sigma+1e-3*expected,"sampled {sampled} ± {sigma} against {expected}");
    let built = closed(&tool,&path,[0.,1.],0.002,1e-6).unwrap();
    assert!((volume(&built)-expected).abs() <= 1e-6*expected,"{} against {expected}",volume(&built));
    agrees(&built,&tool,&path);
}

/// A drafted stadium standing upright: the points within `R(z) = r₀ + (r₁ − r₀) z / h` of the level
/// segment from `a` to `b` (each `[x, y]`), `z` from 0 to `h` — a frustum where the segment is a
/// point, a drafted slot or key where it is not, its sides planes leaning the way the frustum's
/// rulings do. Read by the vertical line at `(x, y)`: its bottom and top there, and how far the
/// line is from missing it (positive where it meets it; its radius linear in `z`, so one run or
/// none).
#[derive(Clone,Copy)]
struct Stadium { a: [f64;2],b: [f64;2],r0: f64,r1: f64,h: f64 }

impl Stadium {
    /// The way along its segment of the foot of `(x, y)`'s perpendicular (unclamped), and its
    /// distance from the segment.
    fn foot(&self,x: f64,y: f64) -> (f64,f64) {
        let Stadium {a,b,..} = *self;
        let (dx,dy) = (b[0]-a[0],b[1]-a[1]);
        let q = dx*dx+dy*dy;
        let s = if q > 0. { ((x-a[0])*dx+(y-a[1])*dy)/q } else { 0. };
        let t = s.clamp(0.,1.);
        (s,(x-a[0]-t*dx).hypot(y-a[1]-t*dy))
    }
    fn line(&self,x: f64,y: f64) -> (f64,f64,f64) {
        let Stadium {r0,r1,h,..} = *self;
        let reach = self.foot(x,y).1;
        if r1 == r0 { return (0.,h,r0-reach) }
        // R(z) ≥ reach: below the height it reaches where the stadium narrows upward, above it
        // where it widens
        let z = h*(reach-r0)/(r1-r0);
        let (lo,hi) = if r1 < r0 { (0.,z.min(h)) } else { (z.max(0.),h) };
        (lo,hi,hi-lo)
    }
    /// The angles over `span` where the vertical lines at the radius `rho` about the world's `z`
    /// axis turn a corner of its bottom or top: where they reach its foot's or its top's rim (the
    /// run taking the whole height from there in), or pass from its segment's side to round an end
    /// of it — each sign change of these on samples, settled.
    fn kinks(&self,rho: f64,[lo,hi]: [f64;2]) -> Vec<f64> {
        let at = |p: f64| self.foot(rho*p.cos(),rho*p.sin());
        let (r0,r1,segment) = (self.r0,self.r1,self.a != self.b);
        let fs: [&dyn Fn(f64) -> f64;4] = [&|p| at(p).1-r0,&|p| at(p).1-r1,&|p| at(p).0,&|p| at(p).0-1.];
        let n = 2000;
        let ps: Vec<f64> = (0..=n).map(|i| lo+(hi-lo)*i as f64/n as f64).collect();
        let mut out = Vec::new();
        for f in &fs[..if segment { 4 } else { 2 }] {
            let vs: Vec<f64> = ps.iter().map(|&p| f(p)).collect();
            for i in 0..n {
                if (vs[i] > 0.) == (vs[i+1] > 0.) { continue }
                out.push(gcs_core::roots::bracketed_root(|p| Some(f(p)),ps[i],vs[i],ps[i+1],vs[i+1],1e-15));
            }
        }
        out
    }
    /// The radii about the world's `z` axis its sweep's slices change their make-up at: its nearest
    /// and farthest, and its rims' (each `r` from the segment, at its foot and its top).
    fn radii(&self) -> Vec<f64> {
        let Stadium {a,b,r0,r1,..} = *self;
        let (dx,dy) = (b[0]-a[0],b[1]-a[1]);
        let q = dx*dx+dy*dy;
        let t = if q > 0. { (-(a[0]*dx+a[1]*dy)/q).clamp(0.,1.) } else { 0. };
        let (near,far) = ((a[0]+t*dx).hypot(a[1]+t*dy),a[0].hypot(a[1]).max(b[0].hypot(b[1])));
        let mut out: Vec<f64> = [r0,r1].iter().flat_map(|&r| [near-r,near+r,far-r,far+r]).collect();
        out.sort_by(f64::total_cmp);
        out.dedup_by(|x,y| (*x-*y).abs() <= 1e-12);
        out
    }
}

/// **The volume a drafted stadium beside a screw's axis sweeps** (turned `Θ` about the world's `z`
/// and climbing `k` a radian), apart from the kernel: the leaning block's method
/// (`helical_section_area`), in helical coordinates `(ρ, ψ, ζ = z − kψ)` with volume `ρ dρ dψ dζ`,
/// where the screw is a shift of `ψ` by `[0, Θ]`; each slice's area integrated over `ρ` between the
/// radii its make-up changes at (`cos_pieces`, which takes the square roots a round side's nearest
/// and farthest out bring).
fn screwed_stadium_volume(tool: Stadium,theta: f64,k: f64) -> f64 {
    let line = |x: f64,y: f64| tool.line(x,y);
    let radii = tool.radii();
    let lo = radii[0];
    // the angles every slice lies within: the stadium's ends' and its middle's, a margin past
    let reach = tool.r0.max(tool.r1);
    let angles: Vec<f64> = (0..=16).map(|i| {
        let t = i as f64/16.;
        let (x,y) = (tool.a[0]+t*(tool.b[0]-tool.a[0]),tool.a[1]+t*(tool.b[1]-tool.a[1]));
        y.atan2(x)
    }).collect();
    let spread = (reach/lo.max(1e-9)).min(1.).asin()+0.05;
    let span = [angles.iter().copied().fold(f64::INFINITY,f64::min)-spread,angles.iter().copied().fold(f64::NEG_INFINITY,f64::max)+spread];
    cos_pieces(&radii,16,&|rho| rho*helical_section_area(&line,span,&tool.kinks(rho,span),rho,theta,k))
}

/// **The same volume by a Monte Carlo of the sweep's definition**: points drawn in a region of
/// `(ρ, ψ, z)` holding the sweep, each a member where the stadium, carried back along the roll
/// (read directly at 600 instants of it, not through `swept::member`), holds it at one of them; the
/// region's measure times the mean of `ρ` over its members. The estimate and its standard error.
fn screwed_stadium_by_sampling(tool: Stadium,theta: f64,k: f64,n: usize) -> (f64,f64) {
    let radii = tool.radii();
    let (p0,p1) = (radii[0],radii[radii.len()-1]);
    let angles = [tool.a[1].atan2(tool.a[0]),tool.b[1].atan2(tool.b[0])];
    let spread = (tool.r0.max(tool.r1)/p0).min(1.).asin();
    let ([z0,z1],[q0,q1]) = ([angles[0].min(angles[1])-spread,angles[0].max(angles[1])+spread+theta],[0.,tool.h+k*theta]);
    let measure = (p1-p0)*(z1-z0)*(q1-q0);
    let mut rng = gcs_core::rng::Rng::new(11);
    let (mut sum,mut sq) = (0.,0.);
    // each instant's turn, `(s, cos s, sin s)`
    let instants: Vec<(f64,f64,f64)> = (0..=600).map(|i| { let s = theta*i as f64/600.; let (sn,cs) = s.sin_cos(); (s,cs,sn) }).collect();
    for _ in 0..n {
        let (rho,psi,z) = (rng.uniform(p0,p1),rng.uniform(z0,z1),rng.uniform(q0,q1));
        let (x,y) = (rho*psi.cos(),rho*psi.sin());
        let member = instants.iter().any(|&(s,cs,sn)| {
            let (lo,hi,gap) = tool.line(x*cs+y*sn,y*cs-x*sn);
            gap > 0. && (lo..=hi).contains(&(z-k*s))
        });
        let x = if member { rho*measure } else { 0. };
        sum += x;
        sq += x*x;
    }
    let mean = sum/n as f64;
    (mean,((sq/n as f64-mean*mean)/n as f64).sqrt())
}

/// A bull-nose mill of radius `big`, corner `c` and height `h`, standing about an upright axis `d`
/// out along x, its flat end on `z = 0`.
pub(crate) fn bull_nose(d: f64,big: f64,c: f64,h: f64) -> Brep {
    use gcs_core::brep::build::{revolve,Profile,ProfileEdge};
    use gcs_core::brep::geom::Frame;
    let at = |x: f64,z: f64| [d+x,0.,z];
    let corner = Frame::new(at(big-c,c),[0.,-1.,0.],[1.,0.,0.]);
    let edges = vec![ProfileEdge::Line {a:at(0.,0.),b:at(big-c,0.)},
        ProfileEdge::Arc {frame:corner,r:c,span:Some([-std::f64::consts::FRAC_PI_2,0.])},
        ProfileEdge::Line {a:at(big,c),b:at(big,h)},ProfileEdge::Line {a:at(big,h),b:at(0.,h)},ProfileEdge::Line {a:at(0.,h),b:at(0.,0.)}];
    let profile = Profile {origin:at(0.,0.),normal:[0.,1.,0.],names:Vec::new(),loops:vec![edges]};
    revolve(&profile,[d,0.,0.],[0.,0.,1.],std::f64::consts::TAU).unwrap()
}

/// **How far a helix reaches across a ball** (#780 C1): in helical coordinates `(ρ, ψ, ζ = z −
/// kψ)` about a screw's axis climbing `k` a radian, the helix of `(ρ, ζ)` passes the ball of radius
/// `r` about `(d, 0, 0)` at the turns `φ` with `(ζ + kφ)² ≤ R(φ) = 2ρd (cos φ − c)`, `c = (ρ² + d² −
/// r²)/(2ρd)`, which are `|φ| ≤ acos c`: so it meets the ball where `|ζ| ≤ M(ρ) = max kφ + √R(φ)`,
/// the most over those turns (the function concave there, its maximum found by Brent's method);
/// nothing where `|ρ − d| ≥ r`. Also the half-angle `acos c`, over which it stands within the ball's
/// cylinder.
pub(crate) fn helix_reach(rho: f64,d: f64,r: f64,k: f64) -> (f64,f64) {
    let c = (rho*rho+d*d-r*r)/(2.*rho*d);
    if !(c < 1.) { return (0.,0.) }
    let a = c.max(-1.).acos();
    let less = |phi: f64| -(k*phi+(2.*rho*d*(phi.cos()-c)).max(0.).sqrt());
    (-gcs_core::roots::brent(&less,0.,a,1e-15,200,|_,_| false).value,a)
}

/// `∫ ρ f(ρ) dρ` across the ring `d − r ≤ ρ ≤ d + r`, read at `ρ = d + r sin θ`: the square-root
/// ends of a ball's reach (`helix_reach`) made smooth, so Simpson's rule on 4000 steps holds it to
/// rounding.
pub(crate) fn across_the_ring(d: f64,r: f64,f: &dyn Fn(f64) -> f64) -> f64 { across_the_ring_from(d-r,d,r,f) }

/// `across_the_ring` from `ρ₀` out.
fn across_the_ring_from(rho0: f64,d: f64,r: f64,f: &dyn Fn(f64) -> f64) -> f64 {
    let from = ((rho0-d)/r).clamp(-1.,1.).asin();
    crate::brep::simpson(from,std::f64::consts::FRAC_PI_2,4000,|th| { let rho = d+r*th.sin(); rho*f(rho)*r*th.cos() })
}

/// A Monte Carlo of a sweep's volume: `n` points uniform in the box `lo`–`hi`, the share `holds`
/// says are in, and that estimate's standard error.
pub(crate) fn monte_carlo(lo: [f64;3],hi: [f64;3],n: usize,seed: u32,holds: &dyn Fn([f64;3]) -> bool) -> (f64,f64) {
    let mut rng = gcs_core::rng::Rng::new(seed);
    let size: f64 = (0..3).map(|j| hi[j]-lo[j]).product();
    let inside = (0..n).filter(|_| holds(std::array::from_fn(|j| rng.uniform(lo[j],hi[j])))).count() as f64;
    let share = inside/n as f64;
    (size*share,size*(share*(1.-share)/n as f64).sqrt())
}

/// A ball of radius 1 three out from the world's `z` with a flat: cut by the plane `m · (p − c) =
/// 0.5`, `m` leaning to the axis, kept below it — its rim a sharp circle leaning to the axis (#780
/// L2).
fn flattened_ball() -> Brep {
    use gcs_core::space::{add,scale};
    let c = [3.,0.,0.];
    let m = unit([0.35,0.45,0.82]);
    let ball = gcs_core::brep::build::sphere(c,[0.,0.,1.],1.).unwrap();
    gcs_core::brep::build::kept(&ball,add(c,scale(m,0.5)),scale(m,-1.),0.).unwrap()
}

/// **A ball with a flat screwed is swept through the contact's road** (#780 L2; #880 Q1b S6): its
/// flat's rim is a sharp circle leaning to the screw's axis, whose fan's sheet is its points screwed.
/// The closed class still refuses it (`Unbuilt::Curved` at the rim: its meetings with the end poses,
/// traced, did not close), and the front door builds it through the contact's road — the ball's and the
/// flat's contacts and the rim's fan carried, the end poses met in their sheets' own parameters,
/// trimmed by membership — to the volume worked apart (`swept_patches::advanced`: the ball's own and
/// `∫ ∫ (n · v)⁺ dA dt` over the roll, a convex tool of revolution entering each point once) to a
/// part in a million.
#[test]
fn a_ball_with_a_flat_screwed_is_swept_through_the_contacts_road() {
    use std::f64::consts::TAU;
    let tool = flattened_ball();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.5,advance:TAU*0.5*1.5});
    let built = closed(&tool,&path,[0.,1.],0.002,1e-6).unwrap_or_else(|u| panic!("{u:?}"));
    let revolved = gcs_core::brep::swept::patches::Revolved::read(&tool).unwrap();
    let worked = crate::swept_patches::advanced(&revolved,&tool,&path,[0.,1.],false);
    assert!((volume(&built)-worked).abs() <= 1e-6*worked,"{} against the volume worked apart {worked}",volume(&built));
}

/// A ball-end mill of radius `r`, `len` long from its tip at `tip` up its upright shank, as
/// brep-bench's `cnc/` cases draw one: its meridian — out from the tip round the quarter circle to
/// the foot of its side, up the side, back across its top, down the axis — turned once.
pub(crate) fn ball_end_mill(tip: [f64;3],r: f64,len: f64) -> Brep {
    use gcs_core::brep::build::{revolve,Profile,ProfileEdge};
    use gcs_core::brep::geom::Frame;
    let at = |x: f64,z: f64| [tip[0]+x,tip[1],tip[2]+z];
    let line = |a,b| ProfileEdge::Line {a,b};
    let edges = vec![ProfileEdge::Arc {frame:Frame::new(at(0.,r),[0.,-1.,0.],[1.,0.,0.]),r,span:Some([-std::f64::consts::FRAC_PI_2,0.])},
        line(at(r,r),at(r,len)),line(at(r,len),at(0.,len)),line(at(0.,len),at(0.,0.))];
    revolve(&Profile {origin:tip,normal:[0.,1.,0.],loops:vec![edges],names:Vec::new()},tip,[0.,0.,1.],std::f64::consts::TAU).unwrap()
}

/// The path of pieces that runs a tool drawn with its tip at `points[0]` straight through each of
/// `points` in turn, each move a slide taken up where the one before left it (a G1 program), over
/// the roll its tip travels.
pub(crate) fn moves(points: &[[f64;3]]) -> (Trajectory,[f64;2]) {
    use gcs_core::brep::trajectory::{Piece,Pose};
    let mut pose = Pose {r:[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],p:[0.;3]};
    let (mut pieces,mut roll) = (Vec::new(),0.);
    for w in points.windows(2) {
        let d: [f64;3] = std::array::from_fn(|k| w[1][k]-w[0][k]);
        let length = norm(d);
        let twist = Screw {origin:[0.;3],axis:unit(d),ratio:0.,advance:std::f64::consts::TAU};
        pieces.push(Piece {over:[roll,roll+length],path:Trajectory::Placed {twist,at:pose.then(twist.pose(-roll))}});
        roll += length;
        pose = pose.then(twist.pose(length));
    }
    (Trajectory::pieces(pieces,1e-9,100.).unwrap(),[0.,roll])
}

/// **A ball-end mill's run over valleys and a hill takes what its lower envelope leaves** (`swept::
/// raster`): the mill of radius 2 run through five points down, up, down and less down — valleys at
/// the second and fourth, a hill at the third — in a plate it stays inside of but for its shank.
/// Apart from the build: across the run at each offset `y` the mill's section is the ball-end of
/// radius `ρ = √(4 − y²)`, its centre on the path; slid along it, it covers each `x` from the lowest
/// its discs reach (the least of each step's: the line `ρ` under the step, and the discs at its
/// ends) up past the plate's top, so the plate loses `∫∫ (0 − L(x)) dx dy` — the inner integral by
/// Gauss's rule on a fine grid (`swept_slid::gauss`), the outer by Simpson's rule in `y = 2 sin φ`. Each corner
/// is laid by the run's construction (a valley's lune, a hill's ellipse), and the cut is judged
/// against membership as it is built.
#[test]
fn a_ball_end_mill_run_over_valleys_and_a_hill_takes_what_its_lower_envelope_leaves() {
    use gcs_core::brep::graph::cut_from;
    let r = 2.;
    let plate = block([-20.,-10.,-20.],[30.,10.,0.]);
    let tips = [[-5.,0.,-10.],[0.,0.,-12.],[5.,0.,-9.],[10.,0.,-11.],[15.,0.,-11.5]];
    let tool = ball_end_mill(tips[0],r,30.);
    let (path,roll) = moves(&tips);
    let cut = cut_from(&plate,&tool,&path,roll,0.01,1e-7).unwrap_or_else(|e| panic!("{e:?}"));
    cut.check(1e-6).unwrap();
    let removed = volume(&plate)-volume(&cut);
    // the ball's centre's path in the plane y = 0, as (x, z)
    let cs: Vec<[f64;2]> = tips.iter().map(|p| [p[0],p[2]+r]).collect();
    let lowest = |x: f64,rho: f64| -> f64 {
        let mut z = f64::INFINITY;
        for w in cs.windows(2) {
            let (p,q) = (w[0],w[1]);
            let (dx,dz) = (q[0]-p[0],q[1]-p[1]);
            let l = dx.hypot(dz);
            // the step's line offset `rho` along its downward normal, and its two end discs
            let n = [dz/l,-dx/l];
            let t = (x-p[0]-rho*n[0])/dx;
            if (0. ..=1.).contains(&t) { z = z.min(p[1]+t*dz+rho*n[1]) }
            for c in [p,q] { let s = rho*rho-(x-c[0])*(x-c[0]); if s >= 0. { z = z.min(c[1]-s.sqrt()) } }
        }
        z
    };
    let section = |rho: f64| crate::swept_slid::gauss(&|x| -lowest(x,rho),cs[0][0]-rho,cs[cs.len()-1][0]+rho,4000);
    let expected = simpson(-std::f64::consts::FRAC_PI_2,std::f64::consts::FRAC_PI_2,64,|phi| r*phi.cos()*section(r*phi.cos()));
    assert!((removed-expected).abs() <= 1e-6*expected,"{removed} against {expected}");
}
