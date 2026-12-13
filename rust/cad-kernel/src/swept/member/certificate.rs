//! Decision rules proved in lean/Sweep.lean. A lift is a whole turn added
//! to the polar angle. Both flanks must accept the *same* lift.

pub(super) fn contains(section: bool,here: [bool;2],next: [bool;2]) -> bool {
    section && ((here[0] && here[1]) || (next[0] && next[1]))
}

pub(super) fn excludes(section: bool,lower_here: bool,upper_next: bool) -> bool {
    section || (lower_here && upper_next)
}

/// The parent roll is covered by the two children. A single inside
/// witness suffices. An unknown child cannot contribute to exclusion.
pub(super) fn join(left: Option<bool>,right: Option<bool>) -> Option<bool> {
    match (left,right) {
        (Some(true),_) | (_,Some(true)) => Some(true),
        (Some(false),Some(false)) => Some(false),
        _ => None,
    }
}
