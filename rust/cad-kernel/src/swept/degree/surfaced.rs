//! A trim followed on under another sheet is cut back to where it goes under.
//!
//! Whether a station shows is read off the crossings of a line through it, and
//! a line that misses two of them, one of them in and one of them out, still
//! balances. The tool's own distance over the whole motion misses nothing, but
//! costs too much to ask of every step. It is asked of the ends of what was
//! traced, which is where a trim that ran on under a sheet has its last such
//! station.
use super::*;

impl Envelope<'_> {
    /// Whether the tool holds a station at some instant, deeper than its place
    /// is in doubt. What is not told of it is left as it was shown.
    pub(super) fn under_the_tool(&self, s: &Seam) -> bool {
        let deep = 16. * self.source_threshold();
        crate::swept::member::Depth::default()
            .cover(self.located(), self.path, self.span, s.point, deep, s.sides[0].args[2])
            .is_ok_and(|w| w.is_some())
    }

    /// A traced trim without what the tool holds at either end of it, each end
    /// no further than `least` from where the trim goes under. Nothing is left
    /// of one that is held all along.
    pub(super) fn surfaced(&self, mut path: Vec<Seam>, least: f64) -> Vec<Seam> {
        for _ in 0..2 {
            let Some(last) = path.iter().rposition(|s| !self.under_the_tool(s)) else { return vec![] };
            if last + 1 < path.len() {
                let (mut out, mut held) = (path[last], path[last + 1].point);
                path.truncate(last + 1);
                while norm(sub(held, out.point)) > least {
                    let middle = scale(add(held, out.point), 0.5);
                    let Some(s) = self.material_station(out.kind, out.sides, middle) else { break };
                    // (the way it runs, which its own equations do not know)
                    let s = Seam { tangent: scale(s.tangent, dot(s.tangent, out.tangent).signum()), ..s };
                    if norm(sub(s.point, middle)) > 0.25 * norm(sub(held, out.point)) {
                        break;
                    }
                    if self.under_the_tool(&s) { held = s.point } else { out = s }
                }
                if out.point != path[last].point {
                    path.push(out);
                }
            }
            path.reverse();
        }
        path
    }
}
