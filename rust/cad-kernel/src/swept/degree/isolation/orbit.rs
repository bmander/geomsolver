//! Normalize translated copies by the range of their common orbit.
//! Exact comparisons are essential. A small positive gap changes
//! which profiles share a wall and must never be rounded away.
use super::*;
use crate::util::expansion::two_sum;

#[derive(Debug)]
pub struct TranslationCover {
    /// All generators in the reduced graph refer to this source face
    /// as face zero, with time on the reparameterized path below.
    pub representative: crate::FaceId,
    pub axis: usize,
    /// Original source identity and covered coordinate ranges of the
    /// moving meridian centers in world coordinates, in spatial order.
    pub intervals: Vec<(crate::FaceId, Span)>,
    /// Displacements of the representative on the reduced path.
    pub controls: [V; 4],
}

pub(super) enum Reduction {
    Cover(TranslationCover),
    Pinch(KernelError),
}

// Skip the reduction if any required endpoint is not exactly
// representable as a binary64. The ordinary audit remains available.
fn exact(a: f64, b: f64) -> Option<f64> {
    let (x, residual) = two_sum(a, b);
    (x.is_finite() && residual == 0.).then_some(x)
}
fn origin(f: &NativeFace, k: usize) -> Option<f64> {
    match f.surface {
        Surface::Sphere(f, _) | Surface::Torus(f, _, _) => Some(f.o[k]),
        _ => None,
    }
}

pub(super) fn reduce(env: &Envelope<'_>, bands: &[Vec<Span>]) -> Option<Reduction> {
    let Trajectory::General(path) = env.path else {
        return None;
    };
    let (pivot, ctrl) = path.translation_cubic()?;
    if env.span != [0., 1.]
        || bands.len() < 2
        || bands.len() != env.tool.faces().len()
        || bands.iter().any(|b| b != &bands[0])
    {
        return None;
    }
    let mut intervals = Vec::new();
    let mut common = None;
    for i in env.tool.face_ids() {
        let f = &env.tool[i];
        let a = Axis::read(f, pivot, ctrl)?;
        let k = a.k;
        let key = (k, a.base.o, a.major, a.r);
        if common.replace(key).is_some_and(|previous| previous != key) {
            return None;
        }
        let at = |j: usize| exact(origin(f, k)?, exact(ctrl[j][k], -pivot[k])?);
        let mut range = [at(0)?, at(3)?];
        range.sort_by(f64::total_cmp);
        intervals.push((i, range));
    }
    let (k, mut center, major, r) = common?;
    intervals.sort_by(|a, b| a.1[0].total_cmp(&b.1[0]));
    if let [(i, [_, h]), (j, [l, _])] = intervals.as_slice() {
        // The supporting plane cuts each swept component in just
        // the same point or circle. The normal section has a pinch.
        let z = exact(*h, r)?;
        if z == exact(*l, -r)? {
            center[k] = z;
            let transverse = (k + 1) % 3;
            center[transverse] = exact(center[transverse], major)?;
            return Some(Reduction::Pinch(
                KernelError::new(
                    crate::Kind::NotManifold,
                    format!("swept components touch on a supporting plane at radius {major}"),
                )
                .at(crate::Witness::Point(center))
                .of(crate::About::Face(i.index()))
                .of(crate::About::Face(j.index())),
            ));
        }
    }
    // Every interval has the same width. The fold in NativeSweep.join
    // preserves the union of interiors before taking regular closure.
    if intervals.windows(2).any(|w| w[0].1[1] < w[1].1[0]) {
        return None;
    }
    let (representative, [low, _]) = intervals[0];
    let high = intervals.last()?.1[1];
    let forward = ctrl[0][k] < ctrl[3][k];
    let (start, end) = if forward { (low, high) } else { (high, low) };
    let mut controls = [[0.; 3]; 4];
    let o = origin(&env.tool[representative], k)?;
    let l = exact(start, -o)?;
    let h = exact(end, -o)?;
    let positions = [l, l + (h - l) / 3., h - (h - l) / 3., h];
    if !positions
        .windows(2)
        .all(|w| if forward { w[0] < w[1] } else { w[0] > w[1] })
    {
        return None;
    }
    for (c, x) in controls.iter_mut().zip(positions) {
        c[k] = x
    }
    Some(Reduction::Cover(TranslationCover {
        representative,
        axis: k,
        intervals,
        controls,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{build, volume, Located, Place};
    fn path(l: f64) -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1., 2., 3.].map(|x| [x * l / 3., 0., 0.]),
            [0.; 3],
        )
        .unwrap()
    }
    fn ball(x: f64) -> Brep {
        build::sphere([x, 0., 0.], [1., 0., 0.], 1.).unwrap()
    }
    fn run(b: &Brep, l: f64) -> Result<NativeBoundary, KernelError> {
        let t = path(l);
        let e = Envelope::new(b, &t, [0., 1.], 3)?;
        e.native_periodic_boundary(
            &vec![vec![[-0.15, 0.15]]; b.faces().len()],
            1e-5,
            150000,
            1e-8,
        )
    }
    #[test]
    fn touching_and_overlapping_wall_intervals_share_one_orbit() {
        let pair = ball(4.).joined(&ball(0.));
        for l in [4., 5., -5.] {
            let out = run(&pair, l).unwrap();
            let cover = out.translation.unwrap();
            assert_eq!(cover.representative.index(), 1);
            assert_eq!(cover.intervals[0].1, [l.min(0.), l.max(0.)]);
            assert_eq!(cover.intervals[1].1, [4. + l.min(0.), 4. + l.max(0.)]);
            let s = out.native.unwrap();
            assert_eq!(s.solid.faces().len(), 3);
            assert_eq!(s.cycle_edges.len(), 2);
            assert!((volume(&s.solid) - PI * (4. / 3. + 4. + l.abs())).abs() < 1e-9);
            let q = Located::new(&s.solid, 1e-8);
            for n in -65..105 {
                for rho in [0., 0.77, 0.999, 1.01] {
                    let x = 0.1 * (n as f64) + 0.0137;
                    let expected = [0., 4.].into_iter().any(|a| {
                        let v = x - a;
                        let d = v - v.clamp(l.min(0.), l.max(0.));
                        d * d + rho * rho < 1.
                    });
                    assert_eq!(
                        q.solid_place([x, rho * 0.6, rho * 0.8]),
                        if expected { Place::In } else { Place::Out }
                    );
                }
            }
        }
        let chain = pair.joined(&ball(8.));
        let s = run(&chain, 4.).unwrap().native.unwrap();
        assert!((volume(&s.solid) - PI * (4. / 3. + 12.)).abs() < 1e-9);
    }

    #[test]
    fn distinguish_pinches_and_gaps_without_a_length_epsilon() {
        let pair = ball(0.).joined(&ball(4.));
        let Err(e) = run(&pair, 2.) else {
            panic!("expected a pinched vertex")
        };
        assert_eq!(e.kind, crate::Kind::NotManifold);
        assert_eq!(e.witness, Some(crate::Witness::Point([3., 0., 0.])));
        let bands = vec![vec![[-0.15, 0.15]]; 2];
        for l in [2f64.next_down(), 2f64.next_up(), 4f64.next_down()] {
            let t = path(l);
            let env = Envelope::new(&pair, &t, [0., 1.], 3).unwrap();
            assert!(reduce(&env, &bands).is_none());
        }
    }
    #[test]
    fn translated_rings_preserve_the_bore() {
        let torus = |x| build::torus([x, 0., 0.], [1., 0., 0.], 2., 1.).unwrap();
        let pair = torus(0.).joined(&torus(4.));
        let bands = vec![vec![[-0.15, 0.15], [3., 3.28]]; 2];
        let t = path(5.);
        let env = Envelope::new(&pair, &t, [0., 1.], 3).unwrap();
        let s = env
            .native_periodic_boundary(&bands, 1e-5, 150000, 1e-8)
            .unwrap()
            .native
            .unwrap();
        assert_eq!(s.solid.faces().len(), 4);
        assert!((volume(&s.solid) - 4. * PI * PI - 72. * PI).abs() < 1e-9);
        let t = path(2.);
        let env = Envelope::new(&pair, &t, [0., 1.], 3).unwrap();
        let Err(e) = env.native_periodic_boundary(&bands, 1e-5, 150000, 1e-8) else {
            panic!("expected tangency along a circle")
        };
        assert_eq!(e.kind, crate::Kind::NotManifold);
        assert_eq!(e.witness, Some(crate::Witness::Point([3., 2., 0.])));
    }
}
