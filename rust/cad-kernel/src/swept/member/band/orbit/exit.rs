//! Locate the unique exit of a ray from a star-shaped section.
//! Membership returns a hint for continuing the boundary to another ray.

fn bracket<E>(reach: f64, accuracy: f64, mut inside: impl FnMut(f64) -> Result<bool, E>)
    -> Result<[f64; 2], E>
{
    let (mut lo, mut hi) = (0., reach);
    for _ in 0..54 {
        if hi - lo <= accuracy { break }
        let m = 0.5 * (lo + hi);
        if inside(m)? { lo = m } else { hi = m }
    }
    Ok([lo, hi])
}

pub(super) fn locate<T, E>(reach: f64, accuracy: f64, guess: Option<f64>,
    mut inside: impl FnMut(f64) -> Result<Option<T>, E>) -> Result<(f64, Option<T>), E>
{
    // Replay the same rounded midpoints as bisection. If real membership
    // brackets the exit in this leaf, every ancestor decision agrees.
    // An inconclusive speculative probe can be discarded with the hint.
    if let Some(d) = guess.filter(|&d| d > 0. && d < reach) {
        let [lo, hi] = bracket(reach, accuracy, |m| Ok::<_, E>(m <= d))?;
        if let Ok(Some(t)) = inside(lo) {
            if let Ok(None) = inside(hi) {
                return Ok((0.5 * (lo + hi), Some(t)));
            }
        }
    }
    let mut hint = None;
    let [lo, hi] = bracket(reach, accuracy, |m| {
        if let Some(t) = inside(m)? {
            hint = Some(t);
            Ok::<_, E>(true)
        } else {
            Ok(false)
        }
    })?;
    Ok((0.5 * (lo + hi), hint))
}
