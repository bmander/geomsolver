//! **What a claim that no two solids share material came to** (#1894): the check of every pair
//! (`clear::Checking`, what `--interference` runs) read as a verdict.  Refuted by a pair that shares
//! material no claim of its own allows; it holds where every pair was judged and none does; and
//! undecided otherwise, a solid that does not build and an instant not reached included.
use super::SolidOutcome;
use crate::clear::{Checked, Checking, Meeting};
use crate::model::{ClearAmong, Sketch};

#[derive(Clone, Debug)]
pub struct AmongVerdict {
    stmt: u32,
    text: String,
    found: Result<Checked, String>,
}

impl AmongVerdict {
    pub fn of(c: &ClearAmong, found: Result<Checked, String>) -> AmongVerdict {
        AmongVerdict { stmt: c.stmt, text: c.text(), found }
    }
    pub fn stmt(&self) -> u32 {
        self.stmt
    }
    pub fn text(&self) -> &str {
        &self.text
    }
    /// What the check of its pairs found, or why it was not made.
    pub fn found(&self) -> Result<&Checked, &str> {
        self.found.as_ref().map_err(String::as_str)
    }
    /// Whether it was read along a parameter.
    pub fn sampled(&self) -> bool {
        matches!(self.found, Ok(Checked::Over(_)))
    }
    /// The pairs found to share material, deepest first.
    fn shared(&self) -> Vec<&Meeting> {
        match &self.found {
            Ok(Checked::Here(f)) => f.overlapping.iter().collect(),
            Ok(Checked::Over(f)) => f.overlapping.iter().map(|w| &w.meeting).collect(),
            Err(_) => vec![],
        }
    }
    /// The pair that refutes it: the deepest of those no claim of their own may allow.
    pub fn witness(&self) -> Option<&Meeting> {
        self.shared().into_iter().find(|m| m.open.is_none())
    }
    pub fn outcome(&self) -> SolidOutcome {
        match &self.found {
            _ if self.witness().is_some() => SolidOutcome::Refuted,
            Ok(Checked::Here(f)) if f.clear() => SolidOutcome::Holds,
            Ok(Checked::Over(f)) if f.clear() => SolidOutcome::SampledSuccess,
            _ => SolidOutcome::Indeterminate,
        }
    }
    pub fn holds(&self) -> Option<bool> {
        self.outcome().holds()
    }
}

/// The check claim `c` asks for, of the drawing `sk` where it stands or along what it runs over, or
/// why there is none; `stands` is whether the drawing's own pose satisfies its constraints.
pub(super) fn check(sk: &Sketch, c: &ClearAmong, stands: &Result<(), String>)
    -> Result<Checking, String> {
    if !crate::solid::EVALUATES {
        return Err(crate::solid::UNEVALUATED.into());
    }
    let solids = c.solids(sk);
    match &c.over {
        Some(sw) => Checking::over(sk, sw.over(), &solids),
        None => stands.clone().map(|()| Checking::new(&solids)),
    }
}
