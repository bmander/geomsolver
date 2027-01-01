//! **How far a sweep rolls** (§6.9, #271): a body under a motion at any roll, `solid({ p | p
//! inside(under: m) tool })` (#737), rolls the tool over the whole roll about 0 during which it
//! meets the material of every body it is cut from or kept in common with (`solid::applied_to`,
//! none of them named by the sweep) — their stock and additions, never their cuts, as a prism
//! through everything spans them — so a roll is no number a document guesses at and admission
//! checks afterwards: within the window the class admits, the cut does not depend on it, and
//! clear of the blank at both limits (E1) is how the interval is found.
//!
//! Found by marching out from 0 each way a `STEP` at a time until the tool, over a whole step, is
//! proved clear of the body: the tool's support split into boxes, each one the tool's own field
//! encloses away from its material dropped, the rest carried through the step's enclosed poses
//! (`Family::bounds`) and dropped where the body's field encloses them away from its material.
//! Conservative: a step not proved clear is marched past, so the roll may run a little past
//! where the tool first clears, never short of it.  A box with material of both at its centre at
//! the step's middle pose ends a step early, as one never proved clear does.  The roll is the
//! near end of each way's first clear step; read once after the solve and remembered against
//! `solid::reads` (`Caches::roll`), so admission, the field, the exact construction and the
//! native path read one interval.  A placed copy (`removal at(under: index) θ`) moves
//! the sweep it was found for.
use super::SpatialField;
use crate::interval::Interval as I;
use crate::model::{Roll, Sketch, SolidDef};

/// The march's step, in the motion's own parameter (radians of its roll).
pub const STEP: f64 = std::f64::consts::PI / 180.0;
/// How far the march goes each way before refusing: two turns.  A motion that advances along its
/// axis goes instead as far as it carries the tool past the blank, and ends there (`escape`).
pub const REACH: f64 = 2.0 * std::f64::consts::TAU;
/// How many times a step may halve a box of the tool's support, and how many boxes it may ask,
/// before it stands unproved.
const DEPTH: u32 = 32;
const BOXES: usize = 20_000;

/// Sweep `swept`'s roll `[from, to]`, radians: as stated, or found through its body (cached).
pub fn interval(sk: &Sketch, swept: usize) -> Result<[f64; 2], String> {
    // a member of a union tool rolls over the union's roll (`distributed`, #684 C)
    let union = super::distributed::union_of(sk, swept);
    if union != swept {
        return interval(sk, union);
    }
    let s = sk.solids.get(swept).ok_or_else(|| format!("no solid at index {swept}"))?;
    let SolidDef::Swept { source, motion, roll } = &s.def else {
        return Err(format!("`{}` is not a continuous motion sweep", s.name));
    };
    if let Roll::Stated(r) = roll {
        return Ok(r.radians());
    }
    sk.caches.roll.get_or(swept, super::MemoKey::of(sk, swept), || {
        let bodies = super::applied_to(sk, swept);
        if bodies.is_empty() {
            return Err(format!("`{}` rolls through everything, and is cut from no body to bound \
                                it", s.name));
        }
        through(sk, swept, *source as usize, *motion as usize, &bodies).map_err(|m| {
            let named = bodies.iter().map(|&b| format!("`{}`", sk.solids[b as usize].name))
                .collect::<Vec<_>>().join(", ");
            format!("`{}` rolls through {named}: {m}", s.name)
        })
    })
}

/// The ways the march goes from 0: down, then up.
const WAYS: [f64; 2] = [-1.0, 1.0];

fn fault(e: crate::interval::Error) -> String { format!("{e:?}") }

/// How wide an interval is, and a box's widest side.
fn side(x: I) -> f64 { x.bounds()[1] - x.bounds()[0] }
fn widest(b: &[I; 3]) -> f64 { b.iter().map(|&x| side(x)).fold(0.0, f64::max) }

/// The roll about 0 during which `source`, as its sweep `swept` reads it, under `motion` meets the
/// material of `bodies`, the bodies its sweep is applied to, as they stand: one blank of them all, so the roll is the one
/// through each, and a pattern's copies of the sweep cut from one body read that body once.
fn through(sk: &Sketch, swept: usize, source: usize, motion: usize, bodies: &[u32]) -> Result<[f64; 2], String> {
    let tolerance = super::cad::AXIS_TOLERANCE;
    let tool = SpatialField::read_by(sk, swept, source, tolerance)?;
    let Some(support) = tool.support_bounds().map_err(fault)? else {
        return Err(format!("its tool `{}` has no bounded support, so no roll is known to carry it \
                            clear", sk.solids[source].name));
    };
    let mut blank: Option<SpatialField> = None;
    let mut met = std::collections::BTreeSet::new();
    for &b in bodies {
        for stood in super::document::material_ending(sk, swept, b)? {
            for &s in &stood.sources {
                // one two bodies are made of, where it is found, is one
                if stood.by.is_empty() && !met.insert(s) { continue; }
                let f = SpatialField::read_by(sk, swept, s as usize, tolerance)?;
                let f = stood.field(sk, f)?;
                blank = Some(match blank { Some(b) => b.union(f).map_err(fault)?, None => f });
            }
        }
    }
    let blank = blank.ok_or("it has no material")?;
    let family = crate::motion::Family::read(sk, motion)?;
    let far = escape(&family, support, &blank);
    // both ways at once, a few steps of each ahead on every core: the first clear step of each
    // way is its end, and a step past it asked meanwhile is only wasted
    let ahead = crate::par::threads().clamp(1, 4) as u64;
    let mut ends: [Option<f64>; 2] = [None, None];
    // where each way's last step not clear ended, which its next steps are walked toward first
    let mut toward: [Option<Hint>; 2] = [None, None];
    let mut k = 0_u64;
    while ends.iter().any(Option::is_none) {
        // (a step of each before the next of either, the order one thread asks them in)
        let open: Vec<usize> = (0..2).filter(|&w| ends[w].is_none()).collect();
        let asks: Vec<(usize, u64)> = (k..k + ahead)
            .flat_map(|j| open.iter().map(move |&w| (w, j))).collect();
        let answers = crate::par::map(&asks, |&(w, j)| {
            let [a, b] = [j, j + 1].map(|n| WAYS[w] * n as f64 * STEP);
            march(&tool, support, &blank, &family, [a.min(b), a.max(b)], toward[w])
        });
        for (&(w, j), answer) in asks.iter().zip(answers) {
            // (a step past the way's end was asked only because there was a core for it: what it
            // answers, a refusal too, is nothing one thread would have heard)
            if ends[w].is_some() {
                continue;
            }
            let (clear, ended) = answer?;
            toward[w] = ended.or(toward[w]);
            if clear {
                ends[w] = Some(WAYS[w] * j as f64 * STEP);
            }
        }
        k += ahead;
        let gone = k as f64 * STEP;
        if let Some(far) = far {
            // a screw or a slide not proved clear sooner is clear where it carries the tool past
            for w in 0..2 {
                if ends[w].is_none() && gone >= far[w] {
                    ends[w] = Some(WAYS[w] * far[w]);
                }
            }
        }
        // anything else not clear within two turns is refused
        if let Some(w) = (0..2).find(|&w| ends[w].is_none() && far.is_none() && gone >= REACH) {
            // a tool never clear either way is always in mesh: the roll to state is a period
            if ends.iter().all(Option::is_none) {
                if let Some(p) = period(&tool, support, &family) {
                    return Err(format!("its tool is always in mesh with it: {}", advice(0.0, p)));
                }
            }
            return Err(format!("its tool is not clear of it within two turns {} of 0",
                               ["below", "above"][w]));
        }
    }
    let [Some(lo), Some(hi)] = ends else { unreachable!("each way has its end") };
    if lo >= hi {
        return Err("its tool does not meet it at 0, so no roll about 0 meets it".into());
    }
    Ok([lo, hi])
}

/// **Where a screw or a slide carries the tool past the blank** (#271), radians each way from 0
/// (down, then up), each a whole step: the least roll past which the tool's support stands wholly
/// beyond the blank's along the axis, which the turn about it never changes, so the tool is clear
/// there and at every roll on.  The march goes no further, and ends a way there that it has not
/// proved clear sooner: never short, as the march's own end is, only looser by as much as the
/// supports are, so the march's nearer end is kept where it finds one.  None for a motion that does
/// not advance (a turn, a relative or a driven motion) and for a blank with no bounded support.
fn escape(family: &crate::motion::Family, tool: [I; 3], blank: &SpatialField) -> Option<[f64; 2]> {
    let s = family.twist().filter(|s| !s.is_turn())?;
    let blank = blank.support_bounds().ok().flatten()?;
    let height = |bx: [I; 3]| s.extent(bx.map(|x| x.bounds()[0]), bx.map(|x| x.bounds()[1]),
                                       crate::envelope::Motion::identity()).0;
    let [t, b] = [height(tool), height(blank)];
    // a roll of `x` carries the tool `advance · x / τ` along the axis: past the blank's greatest
    // when its least is, short of the blank's least when its greatest is
    let rise = s.advance / std::f64::consts::TAU;
    Some(WAYS.map(|w| {
        let gap = if w * rise > 0.0 { b[1] - t[0] } else { t[1] - b[0] };
        (gap / rise.abs() / STEP).ceil().max(0.0) * STEP
    }))
}

/// The least roll, a degree at a time within `PERIOD_TURNS` turns, after which `family` stands
/// `tool` where it stood at 0 again — a whole period of the pair as the observer sees it, the
/// tool's own symmetry counted: the tool's field read alike, to rounding, at every point of a grid
/// over its support carried back from the later pose as from the first (a turn of the tool onto
/// itself leaves its distances where they were; any other moves some of them).  None for a tool the
/// motion does not move.
fn period(tool: &SpatialField, support: [I; 3], family: &crate::motion::Family) -> Option<f64> {
    let n = 12;
    let lo = support.map(|x| x.bounds()[0]);
    let hi = support.map(|x| x.bounds()[1]);
    let size = (0..3).map(|k| hi[k] - lo[k]).fold(0.0, f64::max);
    let first = family.pose_at(0.0).ok()?;
    let points: Vec<([f64; 3], f64)> = (0..n * n * n).map(|i| {
        let at = [i % n, (i / n) % n, i / (n * n)];
        let x: [f64; 3] = std::array::from_fn(|k| lo[k] + (hi[k] - lo[k]) * (at[k] as f64 + 0.5) / n as f64);
        (first.point(x), tool.value(x))
    }).collect();
    if !points.iter().any(|p| p.1 < 0.0) { return None; }
    // the points inside the tool first: most rolls move one of them out at once
    let mut points = points;
    points.sort_by(|a, b| a.1.total_cmp(&b.1));
    let near = 1e-7 * (1.0 + size);
    first_alike(0.0, PERIOD_TURNS, |t| family.pose_at(t).is_ok_and(|m| {
        let back = m.inverse();
        points.iter().all(|&(y, v)| (tool.value(back.point(y)) - v).abs() <= near)
    }))
}

/// How many turns a period is looked for through, and the least roll after another at which a
/// tool stands again where it stood, are the kernel's (`brep::swept::region`).
pub use crate::brep::swept::region::{first_alike, PERIOD_TURNS};

/// What a refusal says to state for a roll through a whole period is the kernel's.
use crate::brep::swept::region::advice;

/// Whether `tool` under every pose of `family` over `span` is proved clear of `blank`: the
/// tool's support and the span split, a box and the poses over its span at a time, until each box
/// is proved free of the tool's material or carried clear of the blank's.  The span is halved
/// where the poses smear a box more than its own size (a fast turn far from its axis), the box
/// otherwise.  `false` where a box holds material of both at its centre at its span's middle
/// pose, or where the splitting runs out.
pub fn clear(tool: &SpatialField, support: [I; 3], blank: &SpatialField,
             family: &crate::motion::Family, span: [f64; 2]) -> Result<bool, String> {
    march(tool, support, blank, family, span, None).map(|(clear, _)| clear)
}

/// **A step not clear is found where the step before ended** (#271): `clear`'s boxes make one
/// tree, each box's halves fixed by the box, and its answer is whether a box of it ends the march
/// or there are more than `BOXES` of them — however the tree is walked.  A step the tool has not
/// cleared ends where its splitting runs out, near where the step before it ended (`Hint`), and a
/// march taking the halves in their own order walks to it through hundreds of boxes dropped on
/// the way; so where a box is halved, the half toward that end is walked first.  The answer is the
/// march's (a pose that cannot be read is an error wherever it is met); only the boxes asked
/// before it are fewer.  `clear`, with where it ended where it is not clear.
fn march(tool: &SpatialField, support: [I; 3], blank: &SpatialField,
         family: &crate::motion::Family, span: [f64; 2], toward: Option<Hint>)
         -> Result<(bool, Option<Hint>), String> {
    // a span's enclosed poses and its middle pose, asked once for every box under it
    let poses = |span: [f64; 2]| -> Result<Poses, String> {
        let enclosed = I::new(span[0], span[1]).and_then(|s| family.bounds(s)).ok();
        Ok(Poses { span, enclosed, middle: family.at(0.5 * (span[0] + span[1]))? })
    };
    let ended = |cell: [I; 3], at: &Poses| Hint {
        point: cell.map(I::mid),
        at: (0.5 * (at.span[0] + at.span[1]) - span[0]) / (span[1] - span[0]),
    };
    let mut boxes = vec![(support, poses(span)?, 0_u32)];
    let mut asked = 0;
    while let Some(node) = boxes.pop() {
        asked += 1;
        if asked > BOXES {
            return Ok((false, None));
        }
        match visit(tool, blank, &poses, &node)? {
            Visit::Dropped => {}
            Visit::Ends => return Ok((false, Some(ended(node.0, &node.1)))),
            // the half toward where the step before ended on top, to be walked first
            Visit::Halves([a, b]) => match toward {
                Some(h) if !second(&[a, b], h, span) => boxes.extend([b, a]),
                _ => boxes.extend([a, b]),
            },
        }
    }
    Ok((true, None))
}

/// A box of `clear`'s march: its cell of the tool's support, the poses over its span, its depth.
type Node = ([I; 3], Poses, u32);

/// What one box of the march comes to.
enum Visit {
    /// No tool in it, or the tool in it carried clear of the blank over its whole span.
    Dropped,
    /// Material of both at its centre at its span's middle pose, or its splitting run out.
    Ends,
    /// Its two halves, in the order the march stacks them.
    Halves([Node; 2]),
}

/// One box of `clear`'s march, put to its tests.
fn visit(tool: &SpatialField, blank: &SpatialField,
         poses: &impl Fn([f64; 2]) -> Result<Poses, String>, node: &Node) -> Result<Visit, String> {
    let (cell, at, depth) = (node.0, &node.1, node.2);
    // no tool here, or the tool here carried clear of the blank over the whole span
    if tool.bounds(cell).is_ok_and(|t| t.bounds()[0] > 0.0) {
        return Ok(Visit::Dropped);
    }
    let posed = at.enclosed.and_then(|m| m.point(cell).ok());
    if posed.is_some_and(|p| blank.bounds(p).is_ok_and(|k| k.bounds()[0] > 0.0)) {
        return Ok(Visit::Dropped);
    }
    let c = cell.map(I::mid);
    if tool.value(c) < 0.0 && blank.value(at.middle.point(c)) < 0.0 {
        return Ok(Visit::Ends);
    }
    if depth == DEPTH {
        return Ok(Visit::Ends);
    }
    if posed.is_some_and(|p| widest(&p) > 2.0 * widest(&cell)) {
        let m = 0.5 * (at.span[0] + at.span[1]);
        let half = |span: [f64; 2]| -> Result<Node, String> { Ok((cell, poses(span)?, depth + 1)) };
        return Ok(Visit::Halves([half([at.span[0], m])?, half([m, at.span[1]])?]));
    }
    let k = (0..3).max_by(|&i, &j| side(cell[i]).total_cmp(&side(cell[j]))).expect("three sides");
    let [lo, hi] = cell[k].bounds();
    let m = cell[k].mid();
    let half = |h: Result<I, crate::interval::Error>| -> Result<Node, String> {
        let mut next = cell;
        next[k] = h.map_err(fault)?;
        Ok((next, *at, depth + 1))
    };
    Ok(Visit::Halves([half(I::new(lo, m))?, half(I::new(m, hi))?]))
}

/// Where a step's march ended (`march`): the centre of the box, and its span's middle as a
/// fraction of the step's.
#[derive(Clone, Copy)]
struct Hint { point: [f64; 3], at: f64 }

/// Whether the march's dive toward `h`, in a step over `span`, takes a box's second half: the
/// side its cell was halved on, or its span where that was.
fn second(halves: &[Node; 2], h: Hint, span: [f64; 2]) -> bool {
    let [a, b] = halves;
    match (0..3).find(|&i| a.0[i] != b.0[i]) {
        Some(i) => h.point[i] >= b.0[i].bounds()[0],
        None => span[0] + h.at * (span[1] - span[0]) >= b.1.span[0],
    }
}

/// The poses over one span of a step: enclosed (`None` where they cannot be), and the middle one.
#[derive(Clone, Copy)]
struct Poses { span: [f64; 2], enclosed: Option<crate::motion::MotionBounds>, middle: crate::envelope::Motion }
