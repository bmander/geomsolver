//! Language diagnostic codes and source locations.

use crate::syntax::{line_col, Span, StmtId};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    Note,
    Warning,
    Error,
}

/// A spec §16 code, plus the ones this implementation adds.
///
/// A *code* is what a front end can act on; a message is for a reader and may be reworded.  The
/// `E1xx` block is ours: the spec numbers the errors a language has, and these are the ones a
/// language over *this* model has as well.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Code {
    /// redeclaration within a body
    E001,
    /// a block's index or edge binder over a name already in scope (§12)
    E002,
    /// a component that instantiates itself, directly or through others (§8)
    E003,
    /// an argument a formal list would silently take for another: a positional one after a
    /// labelled one, or a number given by position (§4.1)
    E004,
    /// a `ring`'s index read in its body (§11, §12.3): every copy is the representative turned,
    /// so there is nothing an index could vary
    E015,
    /// `next` or `prev` where no `cycle` closes the copies (§12.1)
    E020,
    /// a `ring` reading what its turn would move: an entity outside it other than its centre, a
    /// circle about it, or a plane a point is drawn in — or a copy reached by index (§12.5)
    E021,
    /// a `ring` inside a `ring` (§12.6)
    E022,
    /// what a `ring` cannot turn (§12.3): a plane, an axis or a motion declared in it, a point
    /// outside its centre's view, a centre that is neither a point nor an axis held in its
    /// direction, a hold or a curve contact on a turned copy
    E023,
    /// two gauges that disagree (§13, §9.6): a number held at two values, or three points
    /// oriented both ways — applied as read, the later would silently win
    E031,
    /// type mismatch within an alias class
    E040,
    /// a cyclic definitional dependency: a value defined in terms of itself, a group nested in
    /// itself, a body made of itself (§11), a scenario extending itself, sets that go
    /// round (#1932)
    E041,
    /// a point given two planes (§6.7)
    E060,
    /// a `project` the model refuses: a point on no plane, both on one, or parallel planes
    /// (§6.7) — the core's own words, given a span
    E061,
    /// a word across views that has no meaning in space (§9.2): `horizontal`, a run or a rise, a
    /// tangency between drawn figures, a curve's contacts; or a relation across views naming a
    /// point of a 2D sketch, which has no place in space
    E062,
    /// a relation in space that came out degenerate at the solve (§6.7): two planes a `project`
    /// relates that came out parallel — they share no fold line — or two lines whose skew
    /// distance (or a cylinder's tangency) is stated that came out parallel
    E065,
    /// a plane whose axes cannot pass through its origin (§6.7): held axes that do not meet, or
    /// a plane held where its held axes are not
    E067,
    /// a `use` nothing resolves (§14.4)
    E070,
    /// a component defined twice, across the document and its modules (§14.4)
    E071,
    /// a `use` of a STEP file that gives no body the language reads (#993 stage 2): one the
    /// kernel refuses, in its words, or one that gives several solids
    E072,
    /// a face that is not a loop on one plane (§6.8)
    E080,
    /// a revolution's axis: neither a line nor an axis, or square to the face (§6.9)
    E081,
    /// a face of a body that the body no longer has (§6.9)
    E082,
    /// syntax
    E100,
    /// no such name
    E101,
    /// not a constraint type
    E102,
    /// not a shape the model can build
    E103,
    /// longer than the model will hold
    E104,
    /// a `fix` of a number the entity does not have
    E105,
    /// not yet: a construct the language has and elaboration does not
    E106,
    /// a measurement of the solved drawing (`length(l)`) read where the number is needed before
    /// the solve: a `param`, a seed, a constraint's number, a solid's extent or placement angle,
    /// a frame's ratio or advance (§6.14 [0.135])
    E107,
    /// a definition that leaves an unknown of its own free: its rows do not reach everything it
    /// makes, so a parent would have to place it from outside (#461 PT2, #562)
    E108,
    /// a definition stating a fact about what it is given rather than about what it makes: a row
    /// of none of its own unknowns, or past what they take (#461 PT3, #562)
    E109,
    /// an instance's frame read from outside, `b.std.z`, where its definition's body reads no
    /// standard datum: it is placed by its arguments, so a relation on its frame places nothing
    /// (#548)
    E111,
    /// a mirrored instance the reflection cannot be made of (#578): one that is not closed — an
    /// entity it is given would, reflected, no longer touch the body — one in a `ring` or in
    /// another mirrored body, or a body declaring a frame or a motion, or in a frame of its own a
    /// plane or an axis, whose numbers are the world's and whose image is no linear function of
    /// them; or a named thing mirrored (`a mirrored(front)`) that has no image by name
    E112,
    /// an expression that would not compute — the last number stands
    W110,
    /// a declaration over a built-in name (§3.3, §5): the built-in is what an expression reads
    W112,
    /// two planes lying on one another, each with geometry drawn in it: one plane in space
    /// (§6.7, `docs/planes-plan.md`)
    W113,
    /// a free curve whose length nothing holds and none was found that its energy is stationary in: it
    /// has no shape to settle on (§9.10)
    W114,
    /// a declaration in two frames with axes at once, nested `in` blocks (#383): the inner one
    /// draws it, and the outer is only ridden on
    W115,
    /// a face path a block over a solid's faces runs over that names no face of the solid, so
    /// the block (a round's, a chamfer's) makes nothing (#760)
    W116,
    /// a solid a claim over a frame's roll names that is placed at an instant of another motion:
    /// the sweep turns only what is placed under the frame it names, so it stands still (#904 A11)
    W117,
    /// an arc a face's loop turns into — walked clockwise where the loop runs counter-clockwise,
    /// a notch — written turning the default way, counter-clockwise from its `start:` (#952):
    /// its ends written the other way round would bulge out
    W118,
    /// a `union` that leaves its body as it would be without it while the body's cuts take some
    /// of it, or its commons leave some out (#961): all it keeps is the stock's or another
    /// union's already — a cut takes material wherever its statement stands, so a union written
    /// after it puts nothing back
    W119,
    /// a round or a chamfer (a block over a solid's faces paired by `meets`) whose faces meet in
    /// no edge where the drawing is solved — apart, at a corner alone, along a seam where one goes
    /// on tangent into the other, or one face alone — so it makes nothing (#962)
    W120,
    /// a traced curve whose body is had nowhere at its home where the drawing is solved: its
    /// relations hold nowhere there, or only turned against an orientation it states, so what is
    /// drawn is no trace of it (#46)
    W121,
    /// a drawn point a set's `p in a` asks a solid's faces of that is on none of them where the
    /// drawing is solved, so its block is made of none (#993)
    W122,
    /// an arc run on into from a line and out of to another by more than half a turn, the two lines
    /// crossing: the outline loops there, as it must where a side is shorter than its rounds (#373)
    W123,
    /// a union that reads its body's own faces, so is joined after the cuts, filling what one takes
    /// (#993)
    W124,
    /// `least L` where nothing moves `L` (§9.13): the rest of the drawing settles it
    W125,
    /// parts mated round a ring, each put on the next, and none of them held: nothing says which
    /// stands still (#1937); or a part its mates hold turned two ways as near, and nothing says which
    /// (#1976); or instances nothing places, with something put on them that cannot be on all of
    /// them where they stand (#1983)
    W126,
    /// The drift lint (#462, `program::drift`): advisory, asked for and never raised by
    /// elaboration.  The `W2xx` block is ours, as the `E1xx` one is.
    ///
    /// a label given the name it labels, `teeth: teeth`: a value handed on under its own name
    W201,
    /// a component call standing as a statement, called for what it states
    W202,
    /// a component that makes nothing a parent can read and only states relations
    W203,
    /// a path reading through one instance into another's inside, `pair.gear_cone.ax`
    W204,
    /// an `Int` formal read only by `when` conditions: what is made, chosen by a flag
    W205,
    /// a `group` formal handed on whole and never read through
    W206,
    /// a definition whose rows have another pose its stated root choices admit: which it takes is
    /// the seeds' choice (#461 PT5).  Asked by `solventc --lint` of the solved drawing, never
    /// raised by elaboration
    W207,
    /// a solid said to be a part — made of a material, or a copy of one that is — and used only to
    /// cut another, so no export writes it (#1056).  Asked by `solventc --lint` of the solved
    /// drawing, never raised by elaboration
    W208,
    /// a component nothing in its file draws, drawn once for the lint, whose rows are not met where
    /// it is solved alone (#1985, `program::alone`)
    W209,
    /// A note (the `N` block is ours): what is not built because of a fault said elsewhere, said
    /// once at its own statement, `cause` the fault's span (#572).
    ///
    /// a statement whose solids are not built because a solid they are built on was refused
    /// (E080 there): a round over a body whose operand did not build
    N080,
    /// a face whose surface ends where a round began, run on along its tangent there where the round
    /// is taken off (`solid::unrounded`, #993): what no file says, said every time
    N081,
    /// components of a file that nothing in it draws and that no instance can be made of without
    /// what a call gives: the lint did not read them past their text (#1985, `program::alone`).
    /// Said by `solventc --lint`, never elaboration
    N082,
}

impl Code {
    pub fn as_str(self) -> &'static str {
        match self {
            Code::E001 => "E001",
            Code::E002 => "E002",
            Code::E003 => "E003",
            Code::E004 => "E004",
            Code::E015 => "E015",
            Code::E020 => "E020",
            Code::E021 => "E021",
            Code::E022 => "E022",
            Code::E023 => "E023",
            Code::E031 => "E031",
            Code::E040 => "E040",
            Code::E041 => "E041",
            Code::E060 => "E060",
            Code::E061 => "E061",
            Code::E062 => "E062",
            Code::E065 => "E065",
            Code::E067 => "E067",
            Code::E070 => "E070",
            Code::E071 => "E071",
            Code::E072 => "E072",
            Code::E080 => "E080",
            Code::E081 => "E081",
            Code::E082 => "E082",
            Code::E100 => "E100",
            Code::E101 => "E101",
            Code::E102 => "E102",
            Code::E103 => "E103",
            Code::E104 => "E104",
            Code::E105 => "E105",
            Code::E106 => "E106",
            Code::E107 => "E107",
            Code::E108 => "E108",
            Code::E109 => "E109",
            Code::E111 => "E111",
            Code::E112 => "E112",
            Code::W110 => "W110",
            Code::W112 => "W112",
            Code::W113 => "W113",
            Code::W114 => "W114",
            Code::W115 => "W115",
            Code::W116 => "W116",
            Code::W117 => "W117",
            Code::W118 => "W118",
            Code::W119 => "W119",
            Code::W120 => "W120",
            Code::W121 => "W121",
            Code::W122 => "W122",
            Code::W123 => "W123",
            Code::W124 => "W124",
            Code::W125 => "W125",
            Code::W126 => "W126",
            Code::W201 => "W201",
            Code::W202 => "W202",
            Code::W203 => "W203",
            Code::W204 => "W204",
            Code::W205 => "W205",
            Code::W206 => "W206",
            Code::W207 => "W207",
            Code::W208 => "W208",
            Code::W209 => "W209",
            Code::N080 => "N080",
            Code::N081 => "N081",
            Code::N082 => "N082",
        }
    }

    pub fn severity(self) -> Severity {
        match self {
            Code::W110 | Code::W112 | Code::W113 | Code::W114 | Code::W115 | Code::W116
            | Code::W117 | Code::W118 | Code::W119 | Code::W120 | Code::W121 | Code::W122
            | Code::W123 | Code::W124 | Code::W125 | Code::W126
            | Code::W201
            | Code::W202 | Code::W203 | Code::W204 | Code::W205 | Code::W206
            | Code::W207 | Code::W208 | Code::W209 => Severity::Warning,
            Code::N080 | Code::N081 | Code::N082 => Severity::Note,
            _ => Severity::Error,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Diag {
    pub code: Code,
    pub span: Span,
    pub stmt: Option<StmtId>,
    pub message: String,
    /// Where the fault this one follows from is said, for a diagnostic that only follows from
    /// one (N080, #572): a reader's reference back to it, beside the words.
    pub cause: Option<Span>,
}

impl Diag {
    /// `code` said at `span`, once however often a pass reaches it: a refusal of a definition's,
    /// met at every instance of it.
    pub(crate) fn once(diags: &mut Vec<Diag>, code: Code, span: Span, message: String) {
        if !diags.iter().any(|d| d.code == code && d.span == span) {
            diags.push(Diag::new(code, span, None, message));
        }
    }

    /// A diagnostic at `span`, in the statement `stmt` where there is one.  Its words are a
    /// reader's, whatever pass wrote them: a key in them is said by the path the document writes
    /// (`vocab::public_words`), here, so that no message says `#34.0.p` for `p[0]` (#387).
    pub fn new(code: Code, span: Span, stmt: Option<StmtId>, message: String) -> Diag {
        let message = crate::vocab::public_words(&message);
        Diag { code, span, stmt, message, cause: None }
    }

    /// A diagnostic at `span` within the statement `stmt`.
    pub fn within(code: Code, span: Span, stmt: StmtId, message: String) -> Diag {
        Diag::new(code, span, Some(stmt), message)
    }

    /// A diagnostic on a whole statement: its span and its id.
    pub(crate) fn on(code: Code, st: &crate::ir::Statement, message: String) -> Diag {
        Diag::new(code, st.span, Some(st.id), message)
    }

    pub fn severity(&self) -> Severity {
        self.code.severity()
    }

    /// 1-based line and column, against the program the span indexes.
    pub fn at(&self, text: &str) -> (u32, u32) {
        line_col(text, self.span.lo)
    }
}

// Object file schema.
crate::choice!(Code { E001, E002, E003, E004, E015, E020, E021, E022, E023, E031, E040, E041, E060, E061,
    E062, E065, E067, E070, E071, E072, E080, E081, E082, E100, E101, E102, E103, E104, E105, E106,
    E107, E108, E109, E111, E112, W110, W112, W113, W114, W115, W116, W117, W118, W119, W120, W121, W122,
    W123, W124, W125, W126, W201, W202, W203, W204, W205, W206, W207, W208, W209, N080,
    N081, N082 });
crate::record!(Diag { code, span, stmt, message, cause });

/// How a definition that goes round comes back to itself: `, through `b` and `c``, nothing where
/// it names itself.
pub(crate) fn through(others: &[String]) -> String {
    let said: Vec<String> = others.iter().map(|n| format!("`{n}`")).collect();
    match &said[..] {
        [] => String::new(),
        [one] => format!(", through {one}"),
        [most @ .., last] => format!(", through {} and {last}", most.join(", ")),
    }
}
