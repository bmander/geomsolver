//! What the solver's suite reads beside **a prism under a motion that keeps a plane, swept closed**
//! (#880 Q2, `brep::swept::planar_solid`): the area the sweep's definition gives in the plane, read
//! line by line apart from the build, which the swept patches' tests hold a document's sweep to.
//! The swept solid's own tests are the kernel's (`cad-kernel/tests/swept_planar_solid.rs`, #1077).


/// **The area the polygon `corners` sweeps in its plane, read line by line** — the definition, read
/// apart from the kernel on the exact section: the polygon at each of `poses` poses over `roll`
/// (`pose(t)`: the pose's turn and shift, `x ↦ R x + c`) and, between each two, each edge's
/// quadrilateral from one placing to the next (a bow where the edge passes the instant centre, its two
/// triangles), so that every point of an edge moves along a chord of its path, the sweep held to the
/// square of the step — the placings alone would leave each corner's trace notched to the step
/// itself; on each of `lines` lines across `[y0, y1]` (at their middles) the union of the intervals
/// these cover, by crossing parity, its length integrated by the midpoint rule.
pub(crate) fn area_by_lines(corners: &[[f64;2]],pose: &(dyn Fn(f64) -> ([[f64;2];2],[f64;2])+Sync),roll: [f64;2],poses: usize,
    [y0,y1]: [f64;2],lines: usize) -> f64 {
    let placed: Vec<Vec<[f64;2]>> = (0..=poses).map(|k| {
        let (r,c) = pose(roll[0]+(roll[1]-roll[0])*k as f64/poses as f64);
        corners.iter().map(|p| [r[0][0]*p[0]+r[0][1]*p[1]+c[0],r[1][0]*p[0]+r[1][1]*p[1]+c[1]]).collect()
    }).collect();
    let n = corners.len();
    let mut shapes: Vec<Vec<[f64;2]>> = placed.windows(2)
        .flat_map(|w| (0..n).map(move |k| vec![w[0][k],w[0][(k+1)%n],w[1][(k+1)%n],w[1][k]])).collect();
    shapes.extend(placed);
    let reach: Vec<[f64;2]> = shapes.iter().map(|h| h.iter().fold([f64::INFINITY,f64::NEG_INFINITY],|[lo,hi],p| [lo.min(p[1]),hi.max(p[1])])).collect();
    let ys: Vec<f64> = (0..lines).map(|k| y0+(y1-y0)*(k as f64+0.5)/lines as f64).collect();
    let lengths = gcs_core::par::map(&ys,|&y| {
        let mut spans: Vec<[f64;2]> = Vec::new();
        let mut xs: Vec<f64> = Vec::new();
        for (h,&[lo,hi]) in shapes.iter().zip(&reach) {
            if y <= lo || y >= hi { continue }
            xs.clear();
            for k in 0..h.len() {
                let (a,b) = (h[k],h[(k+1)%h.len()]);
                if (a[1] > y) != (b[1] > y) { xs.push(a[0]+(y-a[1])*(b[0]-a[0])/(b[1]-a[1])) }
            }
            xs.sort_by(f64::total_cmp);
            spans.extend(xs.chunks_exact(2).map(|w| [w[0],w[1]]));
        }
        spans.sort_by(|a,b| a[0].total_cmp(&b[0]));
        let (mut total,mut open): (f64,Option<[f64;2]>) = (0.,None);
        for s in spans {
            open = match open {
                Some(o) if s[0] <= o[1] => Some([o[0],o[1].max(s[1])]),
                Some(o) => { total += o[1]-o[0]; Some(s) }
                None => Some(s),
            };
        }
        total+open.map_or(0.,|o| o[1]-o[0])
    });
    lengths.iter().sum::<f64>()*(y1-y0)/lines as f64
}
