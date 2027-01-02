//! Evidence values have checked constructors; a verdict has no independently writable boolean.
use crate::model::SolidRequirement;

/// A closed, finite interval. Overflow is an error, never a missing-data sentinel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Interval {
    lower: f64,
    upper: f64,
}
impl Interval {
    pub fn new(lower: f64, upper: f64) -> Result<Self, String> {
        if !lower.is_finite() || !upper.is_finite() || lower > upper {
            return Err("measurement requires finite ordered interval bounds".into());
        }
        Ok(Self { lower, upper })
    }
    pub fn around(value: f64, error: f64) -> Result<Self, String> {
        if !error.is_finite() || error < 0.0 {
            return Err("measurement uncertainty must be finite and nonnegative".into());
        }
        // Rounding must not collapse nonzero uncertainty into an exact measurement.
        let (lower, upper) = if error == 0.0 {
            (value, value)
        } else {
            ((value - error).next_down(), (value + error).next_up())
        };
        Self::new(lower, upper)
    }
    pub fn lower(self) -> f64 {
        self.lower
    }
    pub fn upper(self) -> f64 {
        self.upper
    }
    pub fn midpoint(self) -> f64 {
        self.lower.midpoint(self.upper)
    }
    /// Radius around the reported (rounded) midpoint, enclosing both interval endpoints.
    pub fn uncertainty(self) -> f64 {
        let midpoint = self.midpoint();
        (midpoint - self.lower).max(self.upper - midpoint)
    }
    /// Whether every length in it is `gap` or more, or every one less, `gap` met to `slack` under.
    fn at_least(self, gap: f64, slack: f64) -> Option<bool> {
        if self.upper < gap - slack {
            Some(false)
        } else if self.lower >= gap - slack {
            Some(true)
        } else {
            None
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Measurement {
    Bounded(Interval),
    /// No measurement made: the two solids stand at least this far apart, by their boxes
    /// (`boxes::apart`, #1888).  How far apart they are is not known.
    AtLeast(f64),
    /// No finite boundary distance exists (for example, an empty evaluated boundary).
    Unbounded,
}
impl Measurement {
    pub fn interval(&self) -> Option<Interval> {
        match self {
            Self::Bounded(i) => Some(*i),
            _ => None,
        }
    }
    /// The least the two are proved to stand apart, where that is all that was read.
    pub fn at_least(&self) -> Option<f64> {
        match self {
            Self::AtLeast(d) => Some(*d),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Predicate {
    Satisfied,
    Refuted,
    Unresolved(String),
}
impl Predicate {
    pub fn holds(&self) -> Option<bool> {
        match self {
            Self::Satisfied => Some(true),
            Self::Refuted => Some(false),
            Self::Unresolved(_) => None,
        }
    }
}

/// **Where a measurement was read**: the face of each solid, by its path through the operands as
/// a reader writes it (`uno.low.tails.body.near`, `near_screw[1].post.rim`), and a point of each
/// in the world, between which the two come nearest — one point where their boundaries touch or
/// cross.  Two solids whose material is common are read at the `deepest` of it instead: the centre
/// of the largest ball both hold, both points, and the faces of each nearest it.
#[derive(Clone, Debug, PartialEq)]
pub struct Nearest {
    pub a: String,
    pub b: String,
    pub at_a: [f64; 3],
    pub at_b: [f64; 3],
    pub deepest: bool,
}

/// How far the depth of an overlap may be off and be said as its depth, as a part of it.
const LOOSE: f64 = 1e-2;

#[derive(Clone, Debug)]
pub struct GeometricEvidence {
    pub(super) requirement: SolidRequirement,
    pub(super) predicate: Predicate,
    pub(super) measurement: Measurement,
    pub(super) nearest: Option<Nearest>,
    /// How far under the spacing asked a measurement still meets it (`clear::slack`).
    pub(super) slack: f64,
    /// Where the faceting left it undecided: how near the surfaces it was read again (`finer`), or
    /// why it could not be.
    pub(super) finer: Option<Result<f64, String>>,
    /// Whether it was read off the exact solids: what was measured is then the interval's near end,
    /// between two points found, and its far end is what is proved (`contact`, `pressed`).
    pub(super) exact: bool,
}
impl GeometricEvidence {
    /// Whether it was read again finer near the closest approach, the faceting having left it
    /// undecided (#904 A17): how far what was read may stand from the two surfaces, together, or
    /// why neither could be read finer.  `None` where the faceting decided it.
    pub fn finer(&self) -> Option<Result<f64, &str>> {
        self.finer.as_ref().map(|r| r.as_ref().map(|e| *e).map_err(String::as_str))
    }
    pub fn predicate_name(&self) -> &'static str {
        match self.requirement {
            _ if self.requirement.pressed().is_some() => "depth",
            SolidRequirement::Clear { .. } => "disjointness",
            _ => "containment",
        }
    }
    pub fn predicate(&self) -> &Predicate {
        &self.predicate
    }
    pub fn measurement(&self) -> &Measurement {
        &self.measurement
    }
    /// What was measured: the middle of where it may lie, or, read off the exact solids (a clearance
    /// below none, two in contact), what was found between two points, no gap being wider than that
    /// and no overlap less deep.  Of two
    /// told apart by their boxes, the least they stand apart (`Measurement::at_least` says so).
    pub fn measured(&self) -> Option<f64> {
        let read = if self.exact { Interval::upper } else { Interval::midpoint };
        self.measurement.interval().map(read).or(self.measurement.at_least())
    }
    /// How near the two are known to share nothing, where they were found in contact, or too near it
    /// to be told from it, by the exact solids (`contact`).
    pub(crate) fn touching(&self) -> Option<f64> {
        let i = self.measurement.interval().filter(|_| self.exact)?;
        (self.predicate == Predicate::Satisfied && i.upper() <= -i.lower()).then(|| -i.lower())
    }
    /// How far what was measured may be off.
    pub fn tolerance(&self) -> Option<f64> {
        let (i, at) = (self.measurement.interval()?, self.measured()?);
        let midpoint = i.midpoint();
        Some(if at == midpoint { i.uncertainty() } else { (at - i.lower()).max(i.upper() - at) })
    }
    /// **Whether a clearance is refuted of two that share material, or may, and how deep is known only
    /// to an interval** (#1967): the facets' search bounds the largest ball in a film by far more than
    /// the film is thick, so the middle of its interval is no depth of the solids'.  Never of what the
    /// exact solids said, whose figure is a ball found in both.
    pub fn loosely_deep(&self) -> bool {
        self.holds() == Some(false) && !self.exact
            && self.measurement.interval().is_some_and(|i| {
                i.lower() < 0.0 && i.uncertainty() > LOOSE * i.midpoint().abs()
            })
            && matches!(self.requirement, SolidRequirement::Clear { .. })
    }
    /// Where it was measured, and between which faces.
    pub fn nearest(&self) -> Option<&Nearest> {
        self.nearest.as_ref()
    }
    /// The evidence read with the world moved by `pose`: a claim that held the moving solid still
    /// and moved the other back says its points where the drawing's motion stands them.
    pub(crate) fn moved(mut self, pose: crate::envelope::Motion) -> Self {
        if let Some(n) = &mut self.nearest {
            n.at_a = pose.point(n.at_a);
            n.at_b = pose.point(n.at_b);
        }
        self
    }
    /// The sole geometric verdict rule: conjunction with counterexamples dominating uncertainty.
    pub fn holds(&self) -> Option<bool> {
        let required = self.predicate.holds();
        let spacing = match self.requirement.gap() {
            None => Some(true),
            // decided as it is read (`pressed`)
            Some(_) if self.requirement.pressed().is_some() => Some(true),
            Some(gap) => match &self.measurement {
                Measurement::Bounded(i) => i.at_least(gap.value(), self.slack),
                Measurement::AtLeast(d) => (*d >= gap.value()).then_some(true),
                Measurement::Unbounded => None,
            },
        };
        match (required, spacing) {
            (Some(false), _) | (_, Some(false)) => Some(false),
            (Some(true), Some(true)) => Some(true),
            _ => None,
        }
    }
}

/// A single geometric evaluation. Only the evaluator can construct it.
///
/// ```compile_fail
/// fn override_verdict(v: &mut gcs_solve::clear::Verdict) {
///     v.evidence = Err(String::new());
/// }
/// ```
/// ```compile_fail
/// let interval = gcs_solve::clear::Interval { lower: 2.0, upper: 1.0 };
/// ```
#[derive(Clone, Debug)]
pub struct Verdict {
    pub(super) evidence: Result<GeometricEvidence, String>,
}
impl Verdict {
    pub(super) fn failed(reason: String) -> Self {
        Self { evidence: Err(reason) }
    }
    pub fn evidence(&self) -> Result<&GeometricEvidence, &str> {
        self.evidence.as_ref().map_err(String::as_str)
    }
    pub fn measurement(&self) -> Option<&Measurement> {
        self.evidence.as_ref().ok().map(|e| &e.measurement)
    }
    pub fn measured(&self) -> Option<f64> {
        self.evidence.as_ref().ok()?.measured()
    }
    pub fn tolerance(&self) -> Option<f64> {
        self.evidence.as_ref().ok()?.tolerance()
    }
    pub(crate) fn into_evidence(self) -> Result<GeometricEvidence, String> {
        self.evidence
    }
    pub fn holds(&self) -> Option<bool> {
        self.evidence.as_ref().ok()?.holds()
    }
}
