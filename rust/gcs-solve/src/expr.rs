//! Dimension expression types, built-in names, and public entry points.

mod document;
mod eval;
mod home;
pub mod limits;
mod names;
mod parser;

pub use document::{evaluate, has_expr, set_dimension, sync_free, ExprError, ExprItem, Fault};
pub(crate) use document::free_param;
pub use document::{bind_free, declared_reads, eval_declared, placement_value};
pub use eval::{
    compared, decide, decide_in, decide_measured, dimension, eval, eval_in, eval_measured,
    judge_in, judge_measured, room, rooms, reading, summed, whole, to_arg_units, to_user_units,
    Aff, Env, Measurer, READING_SIG,
};
pub use home::{bare, explicit, homed, unhomed, Home, Homes, Whose, SEAT, UNIT};
pub use limits::{has_limits, Limits, Varies};
pub use names::{measure_call, name_at, NameScan, LEXER};
pub use parser::{call_ends, condition_named_in, is_literal, literal, literal_in, literal_len,
    names_in, names_unit, NameAt, notation, parse, parse_condition_in, parse_face_condition_in,
    parse_in, parse_named_in, Literal};

use crate::units::Dim;
use std::collections::BTreeSet;

/// A dimension argument written as text, with the number it last evaluated to in the argument's
/// own units (radians for an angle), so `Arg::num` and the kernels never see the text.
#[derive(Clone, Debug, PartialEq)]
pub struct Expr {
    pub text: String,
    pub value: f64,
}

/// An affine dimension `value = m * variable + c`. The variable is a solver
/// parameter; `m` and `c` use argument units (radians for angles).
/// Derived by `evaluate` and stored on the constraint; rebuild after copying.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Free {
    /// The unknown, as an index into `Sketch::params`.
    pub param: u32,
    pub m: f64,
    pub c: f64,
}

impl Expr {
    /// A dimension written as text, standing at the number it is worth until it is evaluated.
    pub fn new(text: impl Into<String>, value: f64) -> Expr {
        Expr { text: text.into(), value }
    }
}

/// Longest expression a document may carry; the parser is linear and depth-limited, this just
/// keeps an untrusted document from handing it a megabyte.
pub const MAX_TEXT: usize = 1000;
/// The longest text holding a function's call written out (#825, `AS`): the source's was within
/// `MAX_TEXT`, and what it stands for is longer.
pub const MAX_WRITTEN: usize = 64 * MAX_TEXT;

/// How deep an expression may nest.
pub const MAX_DEPTH: usize = 64;

/// Built-in constants with dimensions: `pi` is scalar; `tau` and `turn` are angles.
pub const CONSTANTS: &[(&str, f64, Dim)] = &[
    ("pi", std::f64::consts::PI, Dim::SCALAR),
    ("tau", 360.0, Dim::ANGLE),
    ("turn", 360.0, Dim::ANGLE),
];

/// (name, minimum arity, maximum arity)
pub const FUNCTIONS: &[(&str, usize, usize)] = &[
    ("sqrt", 1, 1),
    ("abs", 1, 1),
    ("sin", 1, 1),
    ("cos", 1, 1),
    ("tan", 1, 1),
    ("asin", 1, 1),
    ("acos", 1, 1),
    ("atan", 1, 1),
    ("atan2", 2, 2),
    ("exp", 1, 1),
    ("ln", 1, 1),
    ("log", 1, 1),
    ("floor", 1, 1),
    ("ceil", 1, 1),
    ("round", 1, 1),
    ("min", 2, usize::MAX),
    ("max", 2, usize::MAX),
    ("hypot", 2, 2),
    // `if(c, a, b)`, read by its own rule (`Ast::If`): its first argument is a condition
    ("if", 3, 3),
];

/// **A measurement of the solved drawing**: `length(l)`, `radius(c)`, `distance(a, b)`,
/// `angle(l1, l2)`.  Its arguments are *names of geometry*, never numbers, and what it comes to
/// is a fact about where the solve put that geometry, so it may stand only in a statement read
/// **after** the solve: a claim, and a block's count or a `when`'s condition (#1056), which the drawing is solved for and
/// then made with.  Everywhere else (a
/// `param`, a seed, a constraint's number, a solid's extent) the number is needed before there
/// is a solve to read, and an expression holding one is refused with E107.  The strata run one
/// way: the sketch solves, then what reads the solve is worked out.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Measure {
    /// A line's length, or an arc's, in space.
    Length,
    /// A circle's or an arc's radius.
    Radius,
    /// Between two points, or from a point to a line (the line produced) or an axis, in space; or,
    /// a direction named, how far the second point is from the first along it, signed.
    Distance,
    /// Between two lines' directions (`p1 → p2`), in space: 0° to 180°.
    Angle,
    /// A face's area, which only a set of faces' condition reads (`OF_FACES`, #993).
    Area,
}

/// (name, what it measures, arity): the one table the parser, the substitution guard and the
/// refusals read.  A call is a measurement exactly when its name is here, so a `param` named
/// `length` still reads as the param wherever it is not followed by `(`.
pub const MEASURES: &[(&str, Measure, usize)] = &[
    ("length", Measure::Length, 1),
    ("radius", Measure::Radius, 1),
    ("distance", Measure::Distance, 2),
    ("angle", Measure::Angle, 2),
];

/// What only a condition over faces measures besides (`parse_face_condition_in`, #993), `radius`
/// there a face's: anywhere else the name is a word's (`std.measures.area`) or a function's.
pub const OF_FACES: &[(&str, Measure, usize)] = &[("area", Measure::Area, 1)];

impl Measure {
    pub fn name(self) -> &'static str {
        MEASURES.iter().chain(OF_FACES).find(|m| m.1 == self).map_or("?", |m| m.0)
    }

    /// What it comes to: an angle's angle, an area's area, every other's a length.
    pub fn dim(self) -> crate::units::Dim {
        match self {
            Measure::Angle => crate::units::Dim::ANGLE,
            Measure::Area => crate::units::Dim::of(2, 0, 0, 0, 0),
            _ => crate::units::Dim::LENGTH,
        }
    }

    /// Whether a face is measured so (#993): its radius or its area.
    pub fn of_a_face(self) -> bool { matches!(self, Measure::Radius | Measure::Area) }

    /// How many names it measures (`MEASURES`' arity).
    pub fn arity(self) -> usize {
        MEASURES.iter().chain(OF_FACES).find(|m| m.1 == self).map_or(0, |m| m.2)
    }

    /// `length(gen_g)`, as the call is written; a third name is the direction a distance is read
    /// along, `distance(a, b, along: std.front.u)` (#1898).
    pub fn text(self, args: &[String]) -> String {
        match (self, args) {
            (Measure::Distance, [a, b, along]) => format!("{}({a}, {b}, along: {along})", self.name()),
            _ => format!("{}({})", self.name(), args.join(", ")),
        }
    }
}

/// Why a measurement is refused where it stands: the one sentence every refusal says, and the
/// words (`MEASURE_MARK`) the elaborator gives E107 by, whichever path carried the message.
pub fn measure_refusal(call: &str) -> String {
    format!(
        "`{call}` {MEASURE_MARK}, and a number is needed before the solve: a param, a seed, a \
         constraint's number, a solid's extent and a frame's ratio or advance are stated from \
         the document's own numbers"
    )
}

/// The words every measurement refusal carries.
pub const MEASURE_MARK: &str = "measures the solved drawing";

/// The first measurement a text makes, as written, if it parses and makes one: the question
/// each refusal asks.
pub fn measurement_in(text: &str, units: crate::units::Units) -> Option<String> {
    let p = parse_in(text, units).ok()?;
    p.body.measures().first().map(|(m, args)| m.text(args))
}

/// Every name a text's measurements read, as written — what a deletion asks of a statement.
/// Read in millimetres, which admits every unit suffix: the names do not depend on the unit.
pub fn measured_names(text: &str) -> Vec<String> {
    let mm = crate::units::Units::with_length("mm").expect("mm is a unit");
    parse_in(text, mm).map_or(Vec::new(), |p| {
        p.body.measures().into_iter().flat_map(|(_, args)| args).collect()
    })
}

/// How a name that is, or is written over, the unknown `u` is said to be one: `` `beta` is `` or
/// `` `k` reads `beta`, ``, ahead of what an unknown cannot be read by — a `when`'s, a claim's
/// and an `if`'s refusal alike.
pub fn reads_unknown(name: &str, u: &str) -> String {
    if u == name { format!("`{name}` is") } else { format!("`{name}` reads `{u}`,") }
}

/// What a name is built in *as*, for the two callers that have to say so — the refusal here and
/// the shadowing warning in `program` — or `None` where the document is free to use it.  One
/// table, since "is this built in" and "what is it" are the same question asked twice.
pub fn builtin(name: &str) -> Option<&'static str> {
    if CONSTANTS.iter().any(|&(n, _, _)| n == name) {
        Some("a built-in constant")
    } else if FUNCTIONS.iter().any(|&(n, _, _)| n == name) {
        Some("a built-in function")
    } else {
        None
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Ast {
    /// A literal, and what it *is*.  A bare number is `Dim::SCALAR` and takes the dimension of
    /// wherever it stands; a suffixed one — `45deg`, `1' 6 3/16"` — says so itself, and the
    /// tokenizer has already converted it into the document's own units.
    Num(f64, Dim),
    Var(String),
    Neg(Box<Ast>),
    Bin(Op, Box<Ast>, Box<Ast>),
    Call(String, Vec<Ast>),
    /// A measurement of the solved drawing, over the names of the geometry it reads.
    Measure(Measure, Vec<String>),
    /// **A choice of number**: `if(c, a, b)` is `a` where `c` holds and `b` where it does not —
    /// a value, where `when` is a block of statements.  The condition is decided as `when`'s is,
    /// from numbers alone, so it never reads an unknown; both sides are worked out and agree in
    /// dimension, so the choice is no way past a mistake on the side not taken.
    If(Box<Cond>, Box<Ast>, Box<Ast>),
    /// **A number given to a function's formal** (#825): of the dimension the formal's type names,
    /// a bare number becoming one of it and any other refused, as a component's argument is — and
    /// what it is called where it is refused.  Written `#as.Type.function.formal(…)`
    /// (`AS`), which no source can spell: a call is written out before anything is read.
    As(Dim, String, Box<Ast>),
    /// **What a file says, or what stands in it** (`home`): whether a plain number in it is that
    /// file's, or it only stands there.
    Of(Home, bool, Box<Ast>),
    /// **A number with its limits** (#1898): `20mm +/- 0.1mm`, `25mm +/- (0mm, 0.021mm)`: the
    /// number stated, how far below it the size may be where the two are given apart, and how far
    /// above.  A whole number's alone: no arithmetic reads one but by a name it is given.
    Within(Box<Ast>, Option<Box<Ast>>, Box<Ast>),
    /// **How far a number with limits is from what it is stated as** (`limits`), written
    /// `#off.bore(0mm, 0.021mm, 25mm)`, which no source can spell: nothing, as the drawing stands.
    Off(Limits),
}

/// How a text writes `Ast::As`: this, the type's word, then the function's name and the formal's.
pub const AS: &str = "#as.";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    Add,
    Sub,
    Mul,
    Div,
    Pow,
}

/// How two numbers of one dimension compare (#210): `<`, `<=`, `>`, `>=`, `==`, `!=`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cmp {
    Lt,
    Le,
    Gt,
    Ge,
    Eq,
    Ne,
}

impl Cmp {
    /// The comparison as written.
    pub fn text(self) -> &'static str {
        match self {
            Cmp::Lt => "<",
            Cmp::Le => "<=",
            Cmp::Gt => ">",
            Cmp::Ge => ">=",
            Cmp::Eq => "==",
            Cmp::Ne => "!=",
        }
    }

    /// Whether `a` stands so to `b`: exactly, as the numbers are — no tolerance, so `<` and
    /// `==` are never both true.
    pub fn holds(self, a: f64, b: f64) -> bool {
        match self {
            Cmp::Lt => a < b,
            Cmp::Le => a <= b,
            Cmp::Gt => a > b,
            Cmp::Ge => a >= b,
            Cmp::Eq => a == b,
            Cmp::Ne => a != b,
        }
    }

    /// Whether `a` stands so to `b` where one was **read off a solved drawing** (#1056): the two
    /// one number where they are within the solve's tolerance (`whole`'s), and otherwise exactly,
    /// so a wall drawn 96in long is never longer than 96in.
    pub fn stands(self, a: f64, b: f64) -> bool {
        let one = (a - b).abs() <= 1e-6 * a.abs().max(b.abs());
        self.holds(a, if one { a } else { b })
    }

    /// Whether `a` stands so to `b` **within a hair of rounding** (1e-9 of the larger), as a
    /// requirement is kept (`beams::compares`): what a claim over values is judged by (#596),
    /// since `0.006Nm * 16 * 0.9` is 0.0864 N·m to every figure a person states it in and not
    /// to the last bit.  Two within it are one number, so a strict comparison of them does not hold:
    /// `<` holds just where `>=` does not, `>` where `<=` does not, and `!=` where `==` does not.
    pub fn keeps(self, a: f64, b: f64) -> bool {
        let slack = 1e-9 * a.abs().max(b.abs());
        match self {
            Cmp::Lt => a < b - slack,
            Cmp::Le => a <= b + slack,
            Cmp::Gt => a > b + slack,
            Cmp::Ge => a >= b - slack,
            Cmp::Eq => (a - b).abs() <= slack,
            Cmp::Ne => (a - b).abs() > slack,
        }
    }
}

/// **A condition** (#210): comparisons of numbers joined by `and`, `or` and `not` — what `when
/// COND { … }` decides a block by.  Not an `Ast`: a truth is no number, so no arithmetic can read
/// one and no number slot can hold one; only `parse_condition_in` makes one.
///
/// Two names may also be compared for **identity** (#267): `a == b` and `a != b` where a side
/// names geometry rather than a number, and `c in B`, a name among the faces another names; and
/// two faces by whether they **meet** (#625), `a meets b`; and a face by how it lies along a
/// direction (#763), `a parallel l` and `a perpendicular l`.  What a name stands for is the
/// elaborator's to say, so `decide` refuses those, and `flatten::values::condition` decides them.
#[derive(Clone, Debug, PartialEq)]
pub enum Cond {
    Cmp(Cmp, Ast, Ast),
    /// `c in B`: the name on the left among what the name on the right stands for.
    In(String, String),
    /// `a meets b`: two faces of a solid sharing a point of its boundary (#625).
    Meets(String, String),
    /// `a parallel l`, `a perpendicular l`: a face lying along a direction, or square to it, as
    /// the relation word says of a plane and an axis (#763).
    Along(Along, String, String),
    /// `every b in S: COND`: the condition holds with `b` standing for each face of the set of
    /// faces `S` (#993), `text` as it is written.
    Every { name: String, of: String, cond: Box<Cond>, text: String },
    And(Box<Cond>, Box<Cond>),
    Or(Box<Cond>, Box<Cond>),
    Not(Box<Cond>),
}

impl Cond {
    /// Every name the condition reads, once each, in name order.
    pub fn deps(&self) -> BTreeSet<String> {
        let mut out = BTreeSet::new();
        self.collect_deps(&mut out);
        out
    }

    fn collect_deps(&self, out: &mut BTreeSet<String>) {
        match self {
            Cond::Cmp(_, a, b) => {
                a.collect_deps(out);
                b.collect_deps(out);
            }
            Cond::And(a, b) | Cond::Or(a, b) => {
                a.collect_deps(out);
                b.collect_deps(out);
            }
            Cond::Not(a) => a.collect_deps(out),
            Cond::Every { name, of, cond, .. } => {
                out.extend(cond.deps().into_iter().filter(|n| !own(name, n)));
                out.insert(of.clone());
            }
            Cond::In(a, b) | Cond::Meets(a, b) | Cond::Along(_, a, b) => {
                out.insert(a.clone());
                out.insert(b.clone());
            }
        }
    }

    /// The condition with each name its numbers read written as `f` answers (`Ast::map_vars`);
    /// a name compared for what it stands for (`in`, `meets`, `parallel`) is left as it is.
    pub fn map_vars(&self, f: &impl Fn(&str) -> Option<Ast>) -> Cond {
        match self {
            Cond::Cmp(op, a, b) => Cond::Cmp(*op, a.map_vars(f), b.map_vars(f)),
            Cond::And(a, b) => Cond::And(Box::new(a.map_vars(f)), Box::new(b.map_vars(f))),
            Cond::Or(a, b) => Cond::Or(Box::new(a.map_vars(f)), Box::new(b.map_vars(f))),
            Cond::Not(a) => Cond::Not(Box::new(a.map_vars(f))),
            Cond::Every { name, of, cond, text } => Cond::Every {
                name: name.clone(), of: of.clone(), text: text.clone(),
                cond: Box::new(cond.map_vars(f)),
            },
            Cond::In(..) | Cond::Meets(..) | Cond::Along(..) => self.clone(),
        }
    }

    /// Every measurement of the solved drawing the condition makes, in the order written: what
    /// makes a claim one judged after the solve (#940).
    pub fn measures(&self) -> Vec<(Measure, Vec<String>)> {
        let mut out = Vec::new();
        self.collect_measures(&mut out);
        out
    }

    fn collect_measures(&self, out: &mut Vec<(Measure, Vec<String>)>) {
        match self {
            Cond::Cmp(_, a, b) => {
                a.collect_measures(out);
                b.collect_measures(out);
            }
            Cond::And(a, b) | Cond::Or(a, b) => {
                a.collect_measures(out);
                b.collect_measures(out);
            }
            Cond::Not(a) | Cond::Every { cond: a, .. } => a.collect_measures(out),
            Cond::In(..) | Cond::Meets(..) | Cond::Along(..) => {}
        }
    }

    /// Every name the condition compares for what it stands for, in the order written, and whether
    /// it asks so only of faces (`in`, `meets`, `parallel`, `perpendicular`), or of any two things
    /// drawn (`a == b`, where neither may be a number's name).
    pub fn compared(&self) -> Vec<(&str, bool)> {
        match self {
            Cond::Cmp(Cmp::Eq | Cmp::Ne, Ast::Var(a), Ast::Var(b)) => vec![(a, false), (b, false)],
            Cond::Cmp(..) => Vec::new(),
            Cond::And(a, b) | Cond::Or(a, b) => [a.compared(), b.compared()].concat(),
            Cond::Not(a) => a.compared(),
            // what it runs over, and what its condition asks of but the face it stands for
            Cond::Every { name, of, cond, .. } => std::iter::once((of.as_str(), true))
                .chain(cond.compared().into_iter().filter(|(n, _)| !own(name, n))).collect(),
            Cond::In(a, b) | Cond::Meets(a, b) | Cond::Along(_, a, b) => vec![(a, true), (b, true)],
        }
    }

    /// Whether the condition compares names for what they stand for (`in`, `meets`, `parallel`,
    /// `perpendicular`) anywhere — which only a set decides, the elaborator knowing what a name
    /// is.
    pub fn names_geometry(&self) -> bool {
        match self {
            Cond::Cmp(..) => false,
            Cond::And(a, b) | Cond::Or(a, b) => a.names_geometry() || b.names_geometry(),
            Cond::Not(a) => a.names_geometry(),
            Cond::In(..) | Cond::Meets(..) | Cond::Along(..) | Cond::Every { .. } => true,
        }
    }
}

/// Whether `n` is the bound name `name`, or a path past it.
fn own(name: &str, n: &str) -> bool {
    n.strip_prefix(name).is_some_and(|rest| rest.is_empty() || rest.starts_with('.'))
}

/// **How a face lies against a direction** (#763), as a set asks it: `Parallel` where the
/// direction lies in the face's tangent plane at every point of it (a plane holding it, a
/// cylinder about it, a side swept along it), `Perpendicular` where the face is a plane square to
/// it — what the relation words say of a plane and an axis, asked rather than stated.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Along {
    Parallel,
    Perpendicular,
}

impl Along {
    /// The word, as written.
    pub fn word(self) -> &'static str {
        match self {
            Along::Parallel => "parallel",
            Along::Perpendicular => "perpendicular",
        }
    }

    /// The word written `w`, where it is one.
    pub fn of_word(w: &str) -> Option<Along> {
        match w {
            "parallel" => Some(Along::Parallel),
            "perpendicular" => Some(Along::Perpendicular),
            _ => None,
        }
    }
}

/// A parsed expression.
#[derive(Clone, Debug, PartialEq)]
pub struct Parsed {
    pub body: Ast,
}

impl Ast {
    /// The expression with each name `f` answers written as what it answers, every other part as
    /// it is.
    pub fn map_vars(&self, f: &impl Fn(&str) -> Option<Ast>) -> Ast {
        match self {
            Ast::Var(v) => f(v).unwrap_or_else(|| self.clone()),
            Ast::Neg(a) => Ast::Neg(Box::new(a.map_vars(f))),
            Ast::Bin(o, a, b) => Ast::Bin(*o, Box::new(a.map_vars(f)), Box::new(b.map_vars(f))),
            Ast::Call(n, args) => {
                Ast::Call(n.clone(), args.iter().map(|a| a.map_vars(f)).collect())
            }
            Ast::If(c, a, b) => Ast::If(
                Box::new(c.map_vars(f)),
                Box::new(a.map_vars(f)),
                Box::new(b.map_vars(f)),
            ),
            Ast::As(d, w, a) => Ast::As(*d, w.clone(), Box::new(a.map_vars(f))),
            Ast::Of(h, says, a) => Ast::Of(*h, *says, Box::new(a.map_vars(f))),
            Ast::Within(a, lo, hi) => Ast::Within(
                Box::new(a.map_vars(f)),
                lo.as_ref().map(|lo| Box::new(lo.map_vars(f))),
                Box::new(hi.map_vars(f)),
            ),
            Ast::Num(..) | Ast::Measure(..) | Ast::Off(_) => self.clone(),
        }
    }

    /// **Whether the expression is affine in `name`**, read off how it is written (#391 S5): a sum
    /// of terms each `name` times a factor that does not read it, or reading it not at all.  What
    /// a joint's value is recognised as a constant twist by — never by sampling, which a law
    /// like `360deg * s + 30deg * sin(360deg * s)` passes at its ends and its middle.  `false` for
    /// anything it cannot see is affine (`name` under a function or a power, divided by).
    pub fn affine_in(&self, name: &str) -> bool {
        let reads = |a: &Ast| a.deps().contains(name);
        match self {
            Ast::Num(..) | Ast::Var(_) | Ast::Measure(..) | Ast::Off(_) => true,
            Ast::Within(a, ..) => a.affine_in(name),
            Ast::Neg(a) | Ast::As(_, _, a) | Ast::Of(_, _, a) => a.affine_in(name),
            Ast::Bin(Op::Add | Op::Sub, a, b) => a.affine_in(name) && b.affine_in(name),
            Ast::Bin(Op::Mul, a, b) => {
                a.affine_in(name) && b.affine_in(name) && !(reads(a) && reads(b))
            }
            Ast::Bin(Op::Div, a, b) => a.affine_in(name) && !reads(b),
            Ast::Bin(Op::Pow, ..) | Ast::Call(..) => !reads(self),
            // a choice is affine where what decides it does not read the name
            Ast::If(c, a, b) => {
                !c.deps().contains(name) && a.affine_in(name) && b.affine_in(name)
            }
        }
    }

    /// Every name the expression reads, once each, in name order.
    pub fn deps(&self) -> BTreeSet<String> {
        let mut out = BTreeSet::new();
        self.collect_deps(&mut out);
        out
    }

    fn collect_deps(&self, out: &mut BTreeSet<String>) {
        match self {
            Ast::Num(..) | Ast::Off(_) => {}
            Ast::Within(a, lo, hi) => {
                a.collect_deps(out);
                lo.iter().chain([hi]).for_each(|a| a.collect_deps(out));
            }
            Ast::Var(v) => {
                if !CONSTANTS.iter().any(|&(n, _, _)| n == v) {
                    out.insert(v.clone());
                }
            }
            Ast::Neg(a) | Ast::As(_, _, a) | Ast::Of(_, _, a) => a.collect_deps(out),
            Ast::Bin(_, a, b) => {
                a.collect_deps(out);
                b.collect_deps(out);
            }
            Ast::Call(_, args) => {
                for a in args {
                    a.collect_deps(out);
                }
            }
            // a measurement reads geometry, not a number: its names are not dependencies
            Ast::Measure(..) => {}
            Ast::If(c, a, b) => {
                c.collect_deps(out);
                a.collect_deps(out);
                b.collect_deps(out);
            }
        }
    }

    /// Every measurement the expression makes, in the order it is written.
    pub fn measures(&self) -> Vec<(Measure, Vec<String>)> {
        let mut out = Vec::new();
        self.collect_measures(&mut out);
        out
    }

    fn collect_measures(&self, out: &mut Vec<(Measure, Vec<String>)>) {
        match self {
            Ast::Num(..) | Ast::Var(_) | Ast::Off(_) => {}
            Ast::Within(a, lo, hi) => {
                a.collect_measures(out);
                lo.iter().chain([hi]).for_each(|a| a.collect_measures(out));
            }
            Ast::Neg(a) | Ast::As(_, _, a) | Ast::Of(_, _, a) => a.collect_measures(out),
            Ast::Bin(_, a, b) => {
                a.collect_measures(out);
                b.collect_measures(out);
            }
            Ast::Call(_, args) => {
                for a in args {
                    a.collect_measures(out);
                }
            }
            Ast::Measure(m, args) => out.push((*m, args.clone())),
            Ast::If(c, a, b) => {
                c.collect_measures(out);
                a.collect_measures(out);
                b.collect_measures(out);
            }
        }
    }
}

// Object file schema.
crate::choice!(Along { Parallel, Perpendicular });
crate::choice!(Ast { Num(a0, a1), Var(a0), Neg(a0), Bin(a0, a1, a2), Call(a0, a1), Measure(a0, a1), If(a0, a1,
    a2), As(a0, a1, a2), Of(a0, a1, a2), Within(a0, a1, a2), Off(a0) });
crate::choice!(Cmp { Lt, Le, Gt, Ge, Eq, Ne });
crate::choice!(Cond { Cmp(a0, a1, a2), In(a0, a1), Meets(a0, a1), Along(a0, a1, a2), And(a0, a1), Or(a0, a1),
    Not(a0), Every { name, of, cond, text } });
crate::record!(Expr { text, value });
crate::record!(Free { param, m, c });
crate::choice!(Measure { Length, Radius, Distance, Angle, Area });
crate::choice!(Op { Add, Sub, Mul, Div, Pow });
