//! Motions that carry the tool no further than a fraction of itself.
//!
//! Such a sweep is the tool with a skin on it, and has two scales. Every visit
//! of every sheet lies within the skin, so that its trims bend and part on the
//! scale of that, while they run on along the tool on the scale of the tool.
use super::*;

/// How far a tool is carried where the steps of the search are as made.
const THICK: f64 = 7.;
/// The least they are taken for.
const LEAST: f64 = 0.03;

impl Envelope<'_> {
    /// How thin a skin the motion adds to the tool, of one as thick as the
    /// steps of the search are made for.
    pub(super) fn grain(&self) -> f64 {
        *self.grain.get_or_init(|| {
            let vertices = self.tool.vertices();
            let sum = vertices.iter().fold([0.; 3], |s, v| add(s, v.p));
            let middle = scale(sum, 1. / vertices.len().max(1) as f64);
            let about = |i: usize| {
                let mut p = middle;
                p[i / 2] += if i % 2 == 0 { 0.5 } else { -0.5 } * self.size;
                p
            };
            let first = self.poses[0].1;
            let ways = self.poses.iter().flat_map(|(_, m)| {
                (0..6).map(move |i| norm(sub(m.point(about(i)), first.point(about(i)))))
            });
            (ways.fold(0., f64::max) / THICK).clamp(LEAST, 1.)
        })
    }

    /// Whether a slight motion covers a station that a line shows. Its visits
    /// lie closer together than the roots on a line are looked for, and one
    /// can be missed there. The tool's distance over the whole motion is asked
    /// instead, and what is not told of it is left as it was shown.
    pub(super) fn covers(&self, s: &Seam) -> bool {
        let deep = 16. * self.source_threshold();
        self.grain() < 1.
            && crate::swept::member::Depth::default()
                .cover(self.located(), self.path, self.span, s.point, deep, s.sides[0].args[2])
                .is_ok_and(|w| w.is_some())
    }
}
