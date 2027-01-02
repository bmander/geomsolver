//! Statements, component instances, and braced bodies.

use super::P;
use crate::model::EntKind;
use crate::style::Classes;
use crate::syntax::lexer::Tok;
use crate::syntax::words::{self, over_chain, over_walks, set_at, Brackets, ENERGY_WORDS};
use crate::syntax::{
    Arg, Block, BlockKind, BodyWord, Branch, Chained, ClaimOver, Component, CurveSpec, CurveTarget,
    Decl, DeclName, EdgesOf, Formal, InBlock, InstArg, InstVal, Instance, Membership,
    Input, Name, OpArg, OpenJoint, ParamDecl, Ref, SetLit, SolidRel, Source, Span, Stmt, StmtKind,
    SynErr, Ty, Use,
};

/// `part Name(…) { … }`, retired (#562): every braced definition is held to what `part`
/// promised.
const PART_RETIRED: &str = "`part` is retired (#562): every definition is held to being a \
    function of what it is given, so write `component Name(…) { … }`";

/// What a `when` is, said where one is written otherwise (#210).
const WHEN: &str = "a `when` is decided by comparing numbers, or names: `when d > 0mm { … }`, \
                    `when p != q { … }`";

/// What `P::hoist_in_place` made (#745): the reference its host reads it by, the faces a call
/// holds (each held by the call already), and the statement itself, minted but held by nothing
/// until its host is minted (`hosted`).
struct InPlace {
    by: Ref,
    faces: Vec<Stmt>,
    id: crate::syntax::StmtId,
    kind: StmtKind,
    span: Span,
}

impl InPlace {
    /// Its statements, held in the text of statement `host`: the faces, then itself.
    fn hosted(self, host: crate::syntax::StmtId) -> impl Iterator<Item = Stmt> {
        let InPlace { faces, id, kind, span, .. } = self;
        faces.into_iter().chain([Stmt { id, kind, span, chained: Chained::InPlace(host) }])
    }
}

/// Mark every relation of an `initially` body a row of the home alone (#339 D3), through a
/// `when` in it; anything else in it is refused, since only a relation can hold at one place.
fn stamp_initially(stmts: &mut [Stmt], errs: &mut Vec<SynErr>) {
    for st in stmts {
        match &mut st.kind {
            StmtKind::Relation(r) => r.initially = true,
            StmtKind::Block(b) if b.kind == BlockKind::When => stamp_initially(&mut b.body, errs),
            _ => errs.push(SynErr {
                span: st.span,
                message: "`initially` holds relations, which hold at the home alone; what a \
                          station draws, it draws at every station"
                    .into(),
            }),
        }
    }
}

/// Mark every statement of a `claim { … }` body the claim's (§9.7, #460), through a `when` in
/// it: a declaration is a witness, made for the claim alone, and a relation is one the claim
/// makes of its witnesses — claimed, so it compiles no row of the drawing, and tagged with the
/// block (`id`) so the diagnosis solves the block's witnesses by the block's relations.
/// Anything that would add to the drawing — an instance, a set, a solid, another block — is
/// refused: a witness is the block's own, and the block declares and relates, nothing more.
fn stamp_witness(stmts: &mut [Stmt], id: crate::syntax::StmtId, errs: &mut Vec<SynErr>) {
    for st in stmts {
        match &mut st.kind {
            StmtKind::Decl(d) => d.annotations.roles.witness = Some(id.0),
            StmtKind::Chain(c) => c.annotations.roles.witness = Some(id.0),
            StmtKind::Relation(r) => {
                r.claim = true;
                r.witness = Some(id);
            }
            // a number worked out, which adds nothing to solve
            StmtKind::Param(_) => {}
            StmtKind::Block(b) if b.kind == BlockKind::When => stamp_witness(&mut b.body, id, errs),
            _ => errs.push(SynErr {
                span: st.span,
                message: "a `claim { … }` block declares its witnesses and states relations of \
                          them: points, lines and circles made for the claim alone, and what \
                          the claim says of them"
                    .into(),
            }),
        }
    }
}

/// Apply block membership recursively. Faces and solids inherit their geometry's plane;
/// instances carry membership into expansion.  A statement already in a frame — a block inside
/// this one, or its own clause — **rides** on this one too (#383): the path is kept, outermost
/// first, and the elaborator draws it in the innermost frame of it with axes.  A frame declared
/// here takes the path as where it rides.
fn stamp_frame(stmts: &mut [Stmt], plane: &Ref, errs: &mut Vec<SynErr>) {
    for st in stmts {
        match &mut st.kind {
            StmtKind::Decl(d) => {
                // Faces and solids use the planes of their constituent geometry, and a free curve
                // the view of the points it runs between; a reading keeps the frames it stands in,
                // the innermost that moves the one it is seen from (#398 E).
                if d.reads_motion() {
                    d.membership.stands_mut().insert(0, plane.clone());
                }
                if d.kind.spatial() || (d.kind == EntKind::Curve && d.curve.is_none()) {
                } else if !d.kind.bears_points() && d.kind != EntKind::Frame {
                    errs.push(SynErr {
                        span: st.span,
                        message: format!(
                            "`in` puts points on a plane, and {} has none of its own",
                            d.kind.a()
                        ),
                    });
                } else if !d.membership.join(plane, Source::Block) {
                    d.membership.ride_in(plane);
                }
            }
            StmtKind::Block(b) => {
                stamp_frame(&mut b.body, plane, errs);
                // and what a joint left open at its brace states between the copies — a round's
                // arc among it (#576)
                if let Some(j) = &mut b.joint {
                    stamp_frame(&mut j.stmts, plane, errs);
                }
            }
            // a step measured in no frame of its own is measured in the view its line is drawn
            // in (#330): the block's plane, handed on as a reference — which no source writes,
            // a written `from:` being kept as its text — so the flattener tells the two apart
            StmtKind::Relation(r) => {
                r.within.insert(0, plane.clone());
                let Some(w) = r.form.written_mut() else { continue };
                if !w.is_step()
                    || w.args.iter().any(|a| matches!(a, OpArg::Named(n, _) if n.text == "from"))
                {
                    continue;
                }
                let from = Name { text: "from".into(), span: Span::at(plane.span.lo as usize) };
                w.args.push(OpArg::Named(from, Arg::Ref(plane.clone())));
            }
            // the instance joins whole: the flattener carries the plane into its expansion
            StmtKind::Instance(inst) => {
                if !inst.membership.join(plane, Source::Block) {
                    inst.membership.ride_in(plane);
                }
            }
            _ => {}
        }
    }
}

impl<'a> P<'a> {
    fn stmt(&mut self, next_id: &mut u32) -> Option<StmtKind> {
        // what holds as something runs, before any reader of what it holds (#1924)
        let claimed = self.peek_word("claim");
        if words::runs_at(&self.t, self.i + usize::from(claimed)).is_some() {
            return self.every(claimed, next_id);
        }
        // `distance(p, f1) + distance(p, f2) <= 10mm`, `2 * distance(p, a) >= …` — a bound on
        // measurements (#183 F3), told from a relation by a comparison outside every bracket —
        // and from a block's header, `when length(l) > 0mm { … }` (#210)
        let block = words::opens_block(&self.t, self.i);
        // a claim comparing measurements is judged after the solve (#940), and bounds nothing
        let claim = self.peek_word("claim");
        // and so is one in a swept claim's body, where every statement is a claim (#74)
        if self.in_claims && !block && !claim && self.value_claim_ahead(self.i) {
            return self.value_claim();
        }
        // an equation of integrals (§6.25), stated or claimed
        if !block && self.integral_ahead(self.i + claim as usize) {
            return self.equation(claim).map(StmtKind::Measured);
        }
        if !block && !claim && self.compared_ahead() && self.measures_ahead() {
            return self.measured().map(StmtKind::Measured);
        }
        // `Through(bore) cut plate`, `{ p | … } cut plate` ([0.412]): a word a file defines, its
        // first operand a set written in place
        if !block && self.defined_use_ahead() {
            return self.relation().map(StmtKind::Relation);
        }
        let Some(Tok::Ident(w)) = self.peek().cloned() else {
            self.fail("a statement starts with a word");
            return None;
        };
        match w.as_str() {
            "unit" => {
                self.i += 1;
                Some(StmtKind::Unit(self.ident()?))
            }
            "use" => {
                self.fail("a `use` stands at the top of a document, not inside a body");
                None
            }
            "interface" => {
                self.fail("an `interface` stands at the top of a file, not inside a body");
                self.skip_block();
                None
            }
            "preview" => {
                self.fail("a `preview` stands at the top of a document, not inside a body");
                self.i += 1;
                let _ = self.braced_body(next_id);
                None
            }
            // **`ccw` keeps a call.**  Every other statement is a prefix or an infix
            // operator, and under that rule it would be `a ccw(c) b` — which reorders three
            // points that are symmetric, since the predicate is about the *triangle* and not
            // about a pair with a decoration.  Spec §9.6 keeps the call for exactly that reason.
            "branch" => self.branch(),
            // 0.15's `frame f(origin: o, toward: q)` (#47 folded it into `plane`); a frame is
            // declared bare again, by definition (#383)
            "frame" if matches!(self.t.get(self.i + 1).map(|(t, _)| t), Some(Tok::Ident(_))) => {
                self.fail(
                    "a frame is declared bare, `f := frame`, and constrained after the fact: \
                     its axes `f.u`, `f.v` and its origin `f.origin` take relations, and a flat \
                     frame over two axes is `f := plane(u: r1, v: r2)`",
                );
                None
            }
            _ if block => {
                self.i += 1;
                let kind = match w.as_str() {
                    "repeat" => BlockKind::Repeat,
                    "ring" => BlockKind::Ring,
                    "when" => BlockKind::When,
                    _ => BlockKind::Cycle,
                };
                self.block(kind, next_id).map(StmtKind::Block)
            }
            // the head `every` took the place of (#1924), which nothing else reads
            "over" if self.opens_over(self.i) => self.over_retired(false),
            "claim" if self.word_at(self.i + 1) == Some("over") && self.opens_over(self.i + 1) => {
                self.over_retired(true)
            }
            // `claim torque >= 2Nm` — a comparison of the document's values (#596), judged
            // while elaborating
            "claim" if self.value_claim_ahead(self.i + 1) => self.value_claim(),
            // a least is found, never expected (§9.13): what a claim can judge is where it fell
            "claim" if self.word_at(self.i + 1).is_some_and(|w| w == "least")
                && matches!(self.t.get(self.i + 2).map(|(t, _)| t), Some(Tok::Ident(_)))
                && matches!(self.t.get(self.i + 3).map(|(t, _)| t), None | Some(Tok::Nl)) =>
            {
                self.fail("`least` is no claim: state `least L`, and claim what is so where it is \
                           met (`claim ladder perpendicular reach`)");
                None
            }
            // `claim vertical(rail)` — a relation stated as expected to add no rank
            "claim" => {
                self.i += 1;
                let mut r = self.relation()?;
                r.claim = true;
                Some(StmtKind::Relation(r))
            }
            "style" | "view" | "section" | "dimensions" => {
                self.drawings_own();
                None
            }
            // `body and { p | p not in bore }`, `body or { p | p in boss }` — more of an open
            // body's set, said where it is not declared (#783 P3): the primitive the body words
            // of `std.solids` are defined over (`bore cut body := …`).  Read by a lookahead past
            // the dotted path, as a set written in place follows the word
            _ if words::joined_at(&self.t, self.i) => self.joined(next_id),
            // `through` and `bound`, the body words' spellings before 0.84, refused naming theirs
            // **past the dotted path, not past one token**: an operand may be a dotted path, so
            // the word after it is further away than one token — the lookahead `past_ref`
            _ if self.past_ref(self.i).and_then(|j| self.word_at(j))
                .is_some_and(|w| w == "bound" || w == "through") =>
            {
                self.body_word()
            }
            // `least L` — the number the drawing makes as small as it can (§9.13, #74): the word
            // is one only before a lone name, so a drawing may call something `least`
            "least" if matches!(self.t.get(self.i + 1).map(|(t, _)| t), Some(Tok::Ident(_)))
                && matches!(self.t.get(self.i + 2).map(|(t, _)| t),
                            None | Some(Tok::Nl) | Some(Tok::P(';')) | Some(Tok::P('}'))) =>
            {
                if !self.at_document_top() {
                    self.fail("`least` is of the whole drawing, and stands at the document's top and not \
                               inside a component or a block: write `param L: Length` and `least L` \
                               there, and say here what `L` measures (`length(L) l`)");
                    return None;
                }
                self.i += 1;
                let of = self.ident()?;
                self.end_of_stmt();
                Some(StmtKind::Least(of))
            }
            // `rope minimizes integral(p.y over p)` — what a curve is stationary for (#121), read
            // by the word past its curve, as the body words are
            _ if self.past_ref(self.i).and_then(|j| self.word_at(j)).is_some_and(|w| ENERGY_WORDS.contains(&w)) => {
                self.minimize().map(StmtKind::Minimize)
            }
            // a bare component call, when no source name is needed — its own file's component,
            // or a used module's by its full path (`engine.parts.Crank(…)`, §14.4)
            _ if self.call_at(self.i).is_some_and(|dotted| {
                dotted || !crate::constraints::is_operator(&w)
            }) && !self.defined_prefix_ahead() && !self.rate_ahead() =>
            {
                let lo = self.here().lo as usize;
                let name = Name { text: format!("#i{lo}"), span: Span::at(lo) };
                self.instance(name, lo).map(StmtKind::Instance)
            }
            _ => self.relation().map(StmtKind::Relation),
        }
    }

    /// `branch(KEY, ±1)`, the word next: a raw root choice.
    fn branch(&mut self) -> Option<StmtKind> {
        self.i += 1;
        if !self.want_p('(') {
            return None;
        }
        // the key is written **bare** — `branch(ppp:3|4|5, 1)`.  The language has no
        // string literal (a quote is the inch mark, §3.3), and a branch key is one run
        // of characters with no comma in it, so it is taken as the source text up to
        // the comma exactly as a dimension's is taken up to the end of its line.
        let from = self.here().lo as usize;
        while !matches!(self.peek(), Some(Tok::P(',')) | Some(Tok::Nl) | None) {
            self.i += 1;
        }
        let key = self.text_from(from).trim().to_string();
        if key.is_empty() {
            self.fail("a raw branch names the construction it decides");
            return None;
        }
        if !self.want_p(',') {
            return None;
        }
        let v = self.number()? as i32;
        if !self.want_p(')') {
            return None;
        }
        Some(StmtKind::Branch(Branch { key, value: v }))
    }

    /// Whether a claim's statement from token `j` on compares numbers (#596): it opens with a
    /// number, a bracket, a sign or a function of numbers (`sqrt(…)`), or its first reference is
    /// followed by arithmetic or a comparison — where a relation has its word.
    fn value_claim_ahead(&self, j: usize) -> bool {
        let numeric = |k: usize| matches!(self.t.get(k).map(|(t, _)| t),
            Some(Tok::EqEq | Tok::P('<' | '>' | '!' | '+' | '-' | '*' | '/' | '^')));
        let word = |k: usize| matches!(self.t.get(k), Some((Tok::Ident(_), _)));
        match self.t.get(j).map(|(t, _)| t) {
            Some(Tok::Num(_) | Tok::P('(' | '-')) => true,
            // over a set of faces (#993), `claim every b in S.faces: COND`
            Some(Tok::Ident(w)) if w == "every" && word(j + 1) => true,
            // a measurement of the solved drawing compared (#940), `claim length(post) <= 96"`:
            // after its call's `)`, arithmetic or a comparison, where `radius(10) rim` has its
            // operand
            Some(Tok::Ident(w)) if matches!(self.t.get(j + 1), Some((Tok::P('('), _)))
                && crate::expr::MEASURES.iter().any(|m| m.0 == w) => {
                numeric(words::past_bracket(&self.t, j + 1, Brackets::Round))
            }
            Some(Tok::Ident(w)) if matches!(self.t.get(j + 1), Some((Tok::P('('), _))) => {
                // or a function the document defines, its value compared (#825)
                crate::expr::FUNCTIONS.iter().any(|f| f.0 == w)
                    && !crate::constraints::is_operator(w)
                    || self.past_call(j).is_some_and(numeric)
            }
            Some(Tok::Ident(_)) => self.past_ref(j).is_some_and(numeric)
                || self.past_call(j).is_some_and(numeric),
            _ => false,
        }
    }

    /// `claim torque >= 2Nm`, `claim` next (which a swept claim's body may leave out): the
    /// comparison's text, to the statement's end, which `expr` reads once the flattener has the
    /// numbers in scope (#596).
    fn value_claim(&mut self) -> Option<StmtKind> {
        let lo = self.here().lo as usize;
        self.eat_word("claim");
        let from = self.here().lo as usize;
        self.i = self.level_end(false);
        let text = self.text_from(from).trim().to_string();
        let span = Span::new(lo, self.prev_hi());
        self.end_of_stmt();
        Some(StmtKind::ValueClaim(crate::syntax::ValueClaim { text, span }))
    }

    /// Whether the `over` at `i` opens a block, as it did through 0.410: `over NAME {`, `over NAME
    /// in (` or `over NAME seen_from`, and not a relation of something called `over`.
    fn opens_over(&self, i: usize) -> bool {
        let at = |k: usize| self.t.get(k).map(|(t, _)| t);
        let Some(k) = self.past_ref(i + 1).filter(|_| self.word_at(i + 1) != Some("in")) else {
            return false;
        };
        matches!(at(k), Some(Tok::P('{'))) || self.word_at(k) == Some("seen_from")
            || (self.word_at(k) == Some("in") && matches!(at(k + 1), Some(Tok::P('('))))
    }

    /// `over t { … }` and `claim over t { … }`, the spellings through 0.410 (#1924), refused naming
    /// `every`, their block passed over.
    fn over_retired(&mut self, claimed: bool) -> Option<StmtKind> {
        self.i += usize::from(claimed);
        let past = self.past_ref(self.i + 1)?;
        let name = &self.src[self.t[self.i + 1].1.lo as usize..self.t[past - 1].1.hi as usize];
        let claim = if claimed { "claim " } else { "" };
        let seen = match self.word_at(past) {
            Some("seen_from") => "; whose view a solid is in is said where it is placed, `s := \
                rotor at(seen_from: housing) 0deg`",
            _ => "",
        };
        self.fail(&format!("`over` opens no statement (#1924): what holds all along something that \
            runs is `{claim}every {name}: …`, `{claim}every {name} in (a, b): …` over a stretch of \
            it, and `{{ … }}` after the `:` for more than one statement{seen}"));
        self.skip_block();
        None
    }

    /// **`every t: …`** (§9.6, §9.8, #1924), the `every` next, after `claim` where `claimed`: what
    /// it holds, one statement or a block of them, all along the whole of a declared parameter's
    /// interval, or `every NAME in (from, to): …` along that stretch of whatever `NAME` is that
    /// runs.  Stated, the drawing moves to meet it; claimed, it is judged as the drawing runs.
    fn every(&mut self, claimed: bool, next_id: &mut u32) -> Option<StmtKind> {
        let lo = self.here().lo as usize;
        self.i += 1 + usize::from(claimed);
        let formal = self.refr()?;
        // its ends left out, a declared parameter's own, which the flattener writes in
        let declared = !self.eat_word("in");
        let (from, to) = if declared {
            let end = || Arg::Dim { text: String::new(), span: formal.span };
            (end(), end())
        } else {
            if !self.want_p('(') {
                return None;
            }
            let (from, fs) = self.expr_until(',')?;
            if !self.want_p(',') {
                return None;
            }
            let (to, ts) = self.expr_until(')')?;
            if !self.want_p(')') {
                return None;
            }
            (Arg::Dim { text: from, span: fs }, Arg::Dim { text: to, span: ts })
        };
        if !self.want_p(':') {
            return None;
        }
        // every statement of a claim's body is a claim, `claim` written or not
        let around = std::mem::replace(&mut self.in_claims, claimed);
        let body = if self.peek() == Some(&Tok::P('{')) {
            self.braced_body(next_id).map(|(body, _)| body)
        } else {
            self.lone_body(next_id)
        };
        self.in_claims = around;
        Some(StmtKind::ClaimOver(ClaimOver {
            claimed,
            formal,
            from,
            to,
            declared,
            body: body?,
            measured: Vec::new(),
            span: Span::new(lo, self.prev_hi()),
        }))
    }

    /// The one statement a head holds with no braces about it, read as one in a body is.
    fn lone_body(&mut self, next_id: &mut u32) -> Option<Vec<Stmt>> {
        if self.in_body as usize >= self.limits.max_depth {
            self.fail(&format!("bodies may not nest more than {} deep", self.limits.max_depth));
            return None;
        }
        let mut body = Vec::new();
        self.in_body += 1;
        let read = self.chain_or_one(next_id, &mut body);
        self.in_body -= 1;
        read?;
        Some(body)
    }

    /// `X through B` and `X bound B`, the body words' retired spellings, refused naming theirs.
    fn body_word(&mut self) -> Option<StmtKind> {
        self.refr()?;
        if self.word_at(self.i) == Some("through") {
            self.fail("Boolean `through` is now `cut`: write `X cut B`; `through:` specifies a cutter's extent");
            return None;
        }
        // through 0.84 the intersection was `bound`, the word a dimension's bound is (#270)
        self.fail("the body word `bound` is now `common`: write `X common B`, the body keeping \
                   what it has in common with `X`");
        None
    }

    /// **More of the open body `B`'s set, said where `B` is not declared** (#783 P3): `B and S`, a
    /// conjunct, `B or S`, a disjunct, `S` any set written in place ([0.412]).  The body is the
    /// points of its stock or of anything in union with it, and of every conjunct: `(stock ∪
    /// unions) ∖ cuts ∩ commons`, a formula, never an order of statements.  Each is the body
    /// rule's term (`SolidRel`), which the printer writes back as the primitive: `B and { p | p
    /// not in x }` takes `x` away and `{ p | p in x }` keeps or joins it, `x` a name or a set
    /// written in place in turn, and any other `S` is itself what is kept or joined.
    fn joined(&mut self, next_id: &mut u32) -> Option<StmtKind> {
        let lo = self.here().lo as usize;
        let body = self.refr()?;
        let or = self.word_at(self.i) == Some("or");
        self.i += 1;
        let open = self.i;
        let lit = self.set_lit(next_id)?;
        let past = self.i;
        // the one membership, lowered by the notation (`syntax::notation`): `p in x` is `p inside x`
        let mut own = lit.body.iter().filter(|st| !matches!(st.chained, Chained::InPlace(_)));
        let member = match (own.next(), own.next()) {
            (Some(Stmt { kind: StmtKind::Relation(r), .. }), None) => r.form.written().filter(|w| {
                w.lowered == crate::syntax::Lowered::Set && w.args.is_empty()
                    && matches!(w.ops.as_slice(), [p, _] if p.path.is_empty()
                                && p.root.text == lit.bound.text)
            }),
            _ => None,
        };
        let read = member.and_then(|w| {
            let not = match w.word.text.as_str() {
                "inside" => false,
                "outside" => true,
                _ => return None,
            };
            BodyWord::of_joined(or, not).map(|word| (word, w.ops[1].clone()))
        });
        let (word, what) = match read {
            // a named one, or a set written in place in the membership: hoisted for this statement
            Some((word, what)) => {
                if what.root.text.starts_with('#') {
                    let at = (open..past).find(|&k| self.t[k].1.lo == what.root.span.lo)?;
                    self.in_place.push(at);
                }
                (word, what)
            }
            // any other set, whole: what the body keeps in common, or has in union
            None => {
                self.in_place.push(open);
                let root = Name { text: format!("#s{}", lit.span.lo), span: lit.span };
                let word = if or { BodyWord::Union } else { BodyWord::Common };
                (word, Ref { span: root.span, root, path: Vec::new() })
            }
        };
        self.end_of_stmt();
        Some(StmtKind::SolidRel(SolidRel { word, what, body, span: Span::new(lo, self.prev_hi()) }))
    }

    /// Whether the statement from here compares two sides outside every bracket (`<` or `>`).
    fn compared_ahead(&self) -> bool {
        matches!(self.t.get(self.level_end(true)), Some((Tok::P('<' | '>'), _)))
    }

    /// Whether a measurement is called before the comparison (`distance(`, `angle(`).
    fn measures_ahead(&self) -> bool {
        let end = self.level_end(true);
        (self.i..end).any(|j| {
            matches!(&self.t[j].0, Tok::Ident(w) if crate::expr::MEASURES.iter().any(|m| m.0 == w))
                && matches!(self.t.get(j + 1), Some((Tok::P('('), _)))
        })
    }

    /// Where the expression from here ends outside every bracket: at a closing bracket, the line's
    /// end, or (`at_cmp`) a `<` or `>`.
    pub(super) fn level_end(&self, at_cmp: bool) -> usize {
        let cmp = |t: &Tok| at_cmp && matches!(t, Tok::P('<' | '>'));
        words::level_end(&self.t, self.i, self.t.len(), Brackets::All, cmp)
    }

    /// A drawing's own statement — `style .hidden { … }`, `view(body) in front` — refused in a
    /// model (§13): it stands in the `.svd`.  Its block is stepped over, so its lines are not read
    /// as statements and said again.
    fn drawings_own(&mut self) {
        self.fail(super::PRESENTATION);
        while !matches!(self.peek(), None | Some(Tok::Nl | Tok::P('{' | '}'))) {
            self.i += 1;
        }
        if self.eat_p('{') {
            while !matches!(self.peek(), None | Some(Tok::P('}'))) {
                self.i += 1;
            }
            self.i += usize::from(self.peek().is_some());
        }
    }

    /// `mirrored(front)` (#578), the word here: one of the datum planes, by its word.
    fn mirrored(&mut self) -> Option<crate::syntax::Mirrored> {
        let lo = self.here().lo as usize;
        self.i += 1;
        if !self.want_p('(') {
            return None;
        }
        let plane = self.ident()?;
        if !crate::syntax::Mirrored::PLANES.contains(&plane.text.as_str()) {
            self.fail("what is mirrored names a datum plane: `mirrored(front)`, `mirrored(top)` or \
                       `mirrored(side)`");
            return None;
        }
        if !self.want_p(')') {
            return None;
        }
        Some(crate::syntax::Mirrored { plane, span: Span::new(lo, self.prev_hi()) })
    }

    /// `b := a mirrored(front)` ([0.238], [0.310]): the image of `a`, a point, a line, an arc, a
    /// circle, a spline, a sheet, a solid or an instance the body has, in the datum plane named: a
    /// declaration the flattener writes out once it knows what `a` is (`flatten::reflected`).
    fn mirrored_thing(&mut self, name: Name) -> Option<Decl> {
        let source = self.refr()?;
        let mut word = Name { text: crate::syntax::MIRRORED.into(), span: self.here() };
        let m = self.mirrored()?;
        word.span = m.span;
        let args = vec![OpArg::Ent(Ref::dotted(&m.plane.text, m.plane.span))];
        let at = self.prev_hi();
        let (class, class_span) = self.class_clause(at);
        self.end_of_stmt();
        Some(Decl {
            kind: EntKind::Frame,
            seed: vec![0.0; 3],
            seed_text: vec![None; 3],
            class,
            class_span,
            carried: Some(crate::syntax::CarriedFrame { source, word, args }),
            ..Decl::point(DeclName::Written(name), [0.0; 2], None)
        })
    }

    /// `Tooth(base, a0: 30) in top class phantom` — the call and its trailers, the name already
    /// read (or minted, for a bare call).
    fn instance(&mut self, name: Name, lo: usize) -> Option<Instance> {
        let component = self.component_name()?;
        let args = self.inst_args()?;
        // the trailers an instance takes, in either order: `in top` — drawn in a view
        // (§6.7) — and `class phantom` — every declaration it makes carries the class
        let mut membership = Membership::default();
        let mut class = Classes::default();
        let mut mirror = None;
        loop {
            if mirror.is_none() && self.peek_word("mirrored")
                && self.t.get(self.i + 1).map(|(t, _)| t) == Some(&Tok::P('('))
            {
                mirror = Some(self.mirrored()?);
            } else if membership.plane().is_none() && self.peek_word("in") {
                let plo = self.here().lo as usize;
                self.i += 1;
                let r = self.refr()?;
                membership = Membership::written_at(r, Span::new(plo, self.prev_hi()));
            } else if class.is_empty() && self.peek_word("class") {
                let (c, _) = self.class_clause(self.here().lo as usize);
                if c.is_empty() {
                    self.fail("`class` names at least one class");
                    return None;
                }
                class = c;
            } else {
                break;
            }
        }
        self.end_of_stmt();
        Some(Instance {
            annotations: Default::default(),
            name,
            component,
            args,
            span: Span::new(lo, self.prev_hi()),
            membership,
            class,
            mirror,
        })
    }

    /// `Crank` or `engine.parts.Crank` — the component a call names, as one dotted name.
    pub(super) fn component_name(&mut self) -> Option<Name> {
        let first = self.ident()?;
        let mut text = first.text;
        while self.peek() == Some(&Tok::P('.')) {
            self.i += 1;
            text.push('.');
            text.push_str(&self.ident()?.text);
        }
        Some(Name { text, span: Span::new(first.span.lo as usize, self.prev_hi()) })
    }

    /// Whether a call stands at `j` — a name, or a dotted path, and its `(` — and whether the
    /// name is dotted, which only a module's component may be.
    pub(super) fn call_at(&self, j: usize) -> Option<bool> {
        let mut k = j;
        if !matches!(self.t.get(k).map(|(t, _)| t), Some(Tok::Ident(_))) {
            return None;
        }
        k += 1;
        while self.t.get(k).map(|(t, _)| t) == Some(&Tok::P('.'))
            && matches!(self.t.get(k + 1).map(|(t, _)| t), Some(Tok::Ident(_)))
        {
            k += 2;
        }
        (self.t.get(k).map(|(t, _)| t) == Some(&Tok::P('('))).then_some(k > j + 1)
    }

    /// The token past the call at `j` (`inv(a)`, `lib.inv(a)`), where one stands there.
    pub(super) fn past_call(&self, j: usize) -> Option<usize> {
        self.call_at(j)?;
        let open = (j..self.t.len()).find(|&k| self.t[k].0 == Tok::P('('))?;
        words::matching(&self.t, open).map(|close| close + 1)
    }

    /// Whether the call at `j` is a component's: not a word of the language's own (`hint(…)`).
    pub(super) fn component_call_at(&self, j: usize) -> bool {
        self.call_at(j).is_some_and(|dotted| dotted || self.word_at(j).is_some_and(|w| {
            !crate::syntax::reserved_word(w) && !crate::constraints::is_operator(w)
        }))
    }

    /// Whether the token here begins a call an arithmetic sign follows, or a comparison, which
    /// `expr` says is no value (#1855) as it does of one written over names.
    fn call_in_arithmetic(&self) -> bool {
        self.past_call(self.i).is_some_and(|k| matches!(self.t.get(k).map(|(t, _)| t),
            Some(Tok::P('+' | '-' | '*' | '/' | '^' | '<' | '>' | '!') | Tok::EqEq)))
    }

    /// `name :=` at the head of a statement, consumed — the name, or nothing and nothing eaten.
    fn defines(&mut self) -> Option<Name> {
        match (self.peek(), self.t.get(self.i + 1).map(|(t, _)| t)) {
            (Some(Tok::Ident(_)), Some(Tok::Define)) => {
                let name = self.ident()?;
                self.i += 1;
                Some(name)
            }
            _ => None,
        }
    }

    /// Whether the statement from here holds a token at the top bracket level before it ends —
    /// a word standing as itself, not as one segment of a dotted path (`lib.over.Long`).
    pub(super) fn statement_has(&self, want: impl Fn(&Tok) -> bool) -> bool {
        let dot = |j: usize| self.t.get(j).map(|(t, _)| t) == Some(&Tok::P('.'));
        let (mut paren, mut brace) = (0i32, 0i32);
        for (j, (t, _)) in self.t.iter().enumerate().skip(self.i) {
            if matches!(t, Tok::Ident(_)) && (dot(j + 1) || (j > 0 && dot(j - 1))) {
                continue;
            }
            match t {
                Tok::Nl => return false,
                Tok::P('(') | Tok::P('[') => paren += 1,
                Tok::P(')') | Tok::P(']') => paren -= 1,
                Tok::P('{') => brace += 1,
                Tok::P('}') if brace == 0 => return false,
                Tok::P('}') => brace -= 1,
                t if paren == 0 && brace == 0 && want(t) => return true,
                _ => {}
            }
        }
        false
    }

    /// Whether the brackets of the `solid(` at the cursor hold an `over` of their own: a face
    /// family (#243 L1), `sweep(Station(g).f over s)`.
    fn family_ahead(&self) -> bool {
        let mut depth = 0i32;
        for (t, _) in self.t.iter().skip(self.i + 1) {
            match t {
                Tok::Nl if depth == 0 => return false,
                Tok::P('(') | Tok::P('[') | Tok::P('{') => depth += 1,
                Tok::P(')') | Tok::P(']') | Tok::P('}') => {
                    depth -= 1;
                    if depth <= 0 {
                        return false;
                    }
                }
                Tok::Ident(w) if depth == 1 && w == "over" => return true,
                _ => {}
            }
        }
        false
    }

    /// `w := m * N / 2` — the number after `:=`.
    fn param(&mut self, name: Name) -> Option<StmtKind> {
        let (text, span) = self.value_after_define()?;
        Some(StmtKind::Param(ParamDecl { name, text, span, input: None }))
    }

    /// The expression after a `:=` just consumed, to where its statement ends: the line's end —
    /// which one inside brackets is not — a body's `}`, or a trailing `hint(…)`, left for the
    /// caller.
    fn value_after_define(&mut self) -> Option<(String, Span)> {
        let ends = |t: &Tok| *t == Tok::P('}') || matches!(t, Tok::Ident(w) if w == "hint");
        self.raw_until(ends, "a definition says what the name is: `name := expression`")
    }

    /// **`param NAME[: Type] [:= EXPR] [hint(EXPR)]`** — one of the document's inputs (§6.3):
    /// with a value, a number a host may give another; without one, an unknown the solve
    /// answers for, seeded by its `hint`.  At the top of the document only: a component's
    /// inputs are its formals, and a block's copies share the document's.
    ///
    /// **`param NAME: Type over (A, B)`** (#391 S1) is a parameter axis: a number that runs over
    /// the interval, neither a value nor an unknown, so it takes no `:=` and no `hint(…)`, and
    /// says what it is.  It is no input, so a component's body may declare one too: the number a
    /// loft of its own runs over, each instance's its own (`hull.v`).
    fn input(&mut self) -> Option<StmtKind> {
        let word = self.here();
        self.i += 1; // `param`
        let name = self.ident()?;
        let ty = if self.eat_p(':') { Some(self.number_type()?) } else { None };
        let over = match self.peek_word("over") {
            true => Some(self.param_over(&name, ty)?),
            false => None,
        };
        // a number that runs is no input: a component's body may own the one it is drawn over,
        // stated among its own statements as the document's is
        let owned = over.is_some() && self.in_comp && self.in_body == 1;
        if !self.at_document_top() && !owned {
            let message = if self.in_comp && over.is_none() {
                "a component's inputs are its formals: a `param` in its body runs over an \
                 interval, `param v: Scalar over (0, 1)`"
            } else if self.in_comp {
                "a component's running `param` stands among its body's own statements, in no block"
            } else {
                "a `param` is an input of the document: it stands at the top level"
            };
            self.errs.push(SynErr { span: word, message: message.into() });
        }
        let (text, span) = if self.peek() == Some(&Tok::Define) {
            self.i += 1;
            self.value_after_define()?
        } else {
            (String::new(), Span::at(self.prev_hi()))
        };
        let seed = self.hint_value()?;
        if let Some(o) = &over {
            let said = if !text.is_empty() {
                let ty = ty.and_then(|t| t.word()).unwrap_or("Angle");
                Some(format!("`{}` runs over an interval, so it has no value: `param {}: {ty} \
                              over (a, b)` and no `:=`", name.text, name.text))
            } else {
                seed.as_ref().map(|_| format!("`{}` runs over an interval and the solve never \
                    answers for it: a seed is for an unknown", name.text))
            };
            if let Some(message) = said {
                self.errs.push(SynErr { span: o.span, message });
            }
        }
        self.end_of_stmt();
        Some(StmtKind::Param(ParamDecl { name, text, span,
                                         input: Some(Input { ty, seed, over }) }))
    }

    /// `over (A, B)` after a `param`'s type (#391 S1), the word not yet eaten: the interval a
    /// parameter axis runs over, which says what it is (`Length`, `Angle` or `Scalar`).
    fn param_over(&mut self, name: &Name, ty: Option<Ty>) -> Option<crate::syntax::Over> {
        let span = self.here();
        self.i += 1; // `over`
        match ty {
            Some(Ty::Length | Ty::Angle | Ty::Scalar) => {}
            Some(_) => {
                self.errs.push(SynErr { span, message: format!(
                    "`{}` runs over an interval: a `Length`, an `Angle` or a `Scalar`",
                    name.text) });
            }
            None => {
                self.errs.push(SynErr { span, message: format!(
                    "a parameter that runs says what it is: `param {}: Angle over (a, b)`",
                    name.text) });
            }
        }
        let [from, to] = self.pair()?;
        Some(crate::syntax::Over { from, to, span })
    }

    /// `motion(…)` (#383), refused saying what each spelling is now — read past its brackets for
    /// the labels it was written with: one refusal for the declaration, naming the new words.
    fn retired_motion(&mut self) {
        let at = self.here();
        let mut labels: Vec<String> = Vec::new();
        let mut depth = 0i32;
        let mut j = self.i + 1;
        while let Some((t, _)) = self.t.get(j) {
            match t {
                Tok::P('(') => depth += 1,
                Tok::P(')') => {
                    depth -= 1;
                    if depth == 0 { break; }
                }
                Tok::Ident(w)
                    if depth == 1 && matches!(self.t.get(j + 1), Some((Tok::P(':'), _))) => {
                    labels.push(w.clone());
                }
                Tok::Nl if depth == 0 => break,
                _ => {}
            }
            j += 1;
        }
        let has = |l: &str| labels.iter().any(|x| x == l);
        let message = if has("relative_to") {
            "`motion(a, relative_to: b)` is retired (#383): a motion seen from another is said \
             where it is read, `under: a, seen_from: b` — on a carried point, an envelope, a \
             meshing and a swept or placed solid"
        } else if has("phase") {
            "`phase:` is retired (#383): roll 0 is as drawn, so a motion that stood turned by φ is \
             read at the roll shifted by φ / ratio (`t == τ + φ`, `from: start + φ`) — or its \
             member drawn turned"
        } else if has("along") {
            "`motion(along: l, advance: a)` is retired (#383): declare a frame and slide it, \
             `f := frame` then `f slides(a) l`"
        } else {
            "`motion(about: …)` is retired (#383): declare a frame and turn it, `f := frame` then \
             `f turns(r) l` (a screw: `f screws(a) l`), or about a point of a view \
             `f spins(r) o`"
        };
        self.fail_at(at, message);
        self.i = j.min(self.t.len());
        if self.t.get(self.i).is_some() { self.i += 1; }
    }

    /// A formal's type after its `:` — the word, read through `Ty::parse`.
    fn formal_type(&mut self) -> Option<Ty> {
        let tname = self.ident()?;
        let Some(ty) = Ty::parse(&tname.text) else {
            self.errs.push(SynErr {
                span: tname.span,
                message: if tname.text == "motion" {
                    "a motion is a frame's now (#383): a formal `m: frame` is read `under: m`, and \
                     one that was a relative motion takes its observer as a second, `seen_from: \
                     frame`".to_string()
                } else {
                    format!("`{}` is not a type", tname.text)
                },
            });
            return None;
        };
        Some(ty)
    }

    /// A formal's type, or the interface it names (§8.1 [0.84]): a type word, else a name —
    /// dotted for a module's, `spiral.Gear` — which makes it a `group` formal typed by that
    /// interface.  Whether the name is one is the flattener's to say, once modules are linked.
    fn formal_or_interface(&mut self) -> Option<(Ty, Option<Name>)> {
        let word = self.word_at(self.i).map(str::to_string);
        // `motion` was a type until 0.135, and is refused as one rather than read as a name
        if word.as_deref().is_some_and(|w| Ty::parse(w).is_some() || w == "motion") {
            return self.formal_type().map(|ty| (ty, None));
        }
        Some((Ty::Group, Some(self.component_name()?)))
    }

    /// `name: type` — a component's formal, or an interface's member, written alike.
    fn formal(&mut self) -> Option<Formal> {
        let name = self.ident()?;
        if !self.want_p(':') {
            return None;
        }
        let frame = self.word_at(self.i) == Some("frame");
        let (ty, interface) = self.formal_or_interface()?;
        // a point formal may say the plane it is drawn in, which lets a call leave it out
        let within = if self.peek_word("in") {
            let at = self.here();
            self.i += 1; // `in`
            if ty != Ty::Ent(EntKind::Point) {
                let m = "only a `point` formal is drawn `in` a plane: `center: point in on`";
                self.fail_at(at, m);
                return None;
            }
            Some(self.ident()?)
        } else {
            None
        };
        // a number may say what it is where a call leaves it out (#383)
        let default = if self.peek() == Some(&Tok::P('=')) {
            let at = self.here();
            self.i += 1;
            if !ty.number() {
                self.fail_at(at, "only a number formal has a default: `advance: Length = 0mm`");
                return None;
            }
            Some(self.expr_until(',')?)
        } else {
            None
        };
        let span = Span::new(name.span.lo as usize, self.prev_hi());
        Some(Formal { name, ty, span, interface, within, default, frame })
    }

    /// `interface Gear { O: point, M: point, ax: line }` — a group's shape, named (§8.1 [0.84]):
    /// its members written as formals are, separated by commas or line breaks.
    pub(super) fn interface(&mut self) -> Option<super::super::Interface> {
        let lo = self.here().lo as usize;
        self.i += 1; // `interface`
        let name = self.ident()?;
        if Ty::parse(&name.text).is_some() {
            self.fail_at(name.span, &format!(
                "`{}` is a type of the language's own: an interface takes a name of its own",
                name.text
            ));
            return None;
        }
        if !self.want_p('{') {
            return None;
        }
        let mut members = Vec::new();
        loop {
            self.skip_ends();
            if self.eat_p('}') {
                break;
            }
            let member = self.formal()?;
            if let Some(w) = &member.within {
                self.fail_at(w.span, "an interface's member is given, never made: it is drawn \
                                      in no plane of its own");
                return None;
            }
            members.push(member);
            if !self.eat_p(',') && !matches!(self.peek(), Some(Tok::Nl) | Some(Tok::P('}'))) {
                self.fail("expected `,`, a line break or `}` after an interface's member");
                return None;
            }
        }
        self.end_of_stmt();
        Some(super::super::Interface { name, members, span: Span::new(lo, self.prev_hi()), module: None })
    }

    /// An input's type: a formal's, and a number — `Length`, `Angle`, `Scalar` or `Int`.
    fn number_type(&mut self) -> Option<Ty> {
        let at = self.here();
        let ty = self.formal_type()?;
        if matches!(ty, Ty::Side | Ty::Group | Ty::Set | Ty::Ent(_) | Ty::Path) {
            self.errs.push(SynErr {
                span: at,
                message: "a `param` is a number: `Length`, `Angle`, `Scalar` or `Int`".into(),
            });
            return None;
        }
        Some(ty)
    }

    /// **`name := expression`, the one way a name is defined** (§5): what stands after `:=` is
    /// the value, and the name is that value — a number (a param), an element, a chain joined
    /// by `->`, an instance, a group, a curve, a picture.
    fn definition(&mut self, name: Name, next_id: &mut u32, out: &mut Vec<Stmt>) -> Option<()> {
        let lo = name.span.lo as usize;
        if matches!(self.peek(), Some(Tok::Nl) | None) {
            self.fail("a definition says what the name is: `name := expression`");
            return None;
        }
        let word = self.word_at(self.i).map(str::to_string);
        let call = matches!(self.t.get(self.i + 1).map(|(t, _)| t), Some(Tok::P('(')));
        let dotted_call = self.call_at(self.i) == Some(true);
        let solid = word.as_deref() == Some("solid") && call;
        // `block := solid(std.solids.Prism(sec, from: -30mm, to: 0mm))` — the set a solid is the
        // points of, written in place (#737): its own statement under a key the source cannot
        // write, made before the solid is read (`hoist_in_place`) and held in the solid's text,
        // the solid's operand that key (#745)
        let mut held = None;
        self.hoisted = None;
        if solid && self.solid_set_ahead() {
            let start = self.i;
            self.i += 2; // `solid(`
            let at = self.i;
            let made = self.hoist_in_place(next_id)?;
            self.hoisted = Some(super::Hoisted { at, past: self.i, by: made.by.clone() });
            held = Some(made);
            self.i = start;
        }
        // the sets a call written here holds in place as arguments, hoisted once it is minted
        let mark = self.in_place.len();
        let kind = match word.as_deref() {
            // `ball := { p | p distance(12mm) c }` — a set, the points its body holds (§6.21)
            // `top := { a | a in part.faces; a parallel z }` — a set of faces (#993)
            None if words::faces_at(&self.t, self.i).is_some() => {
                let set = self.face_set(name)?;
                self.end_of_stmt();
                StmtKind::Faces(set)
            }
            None if self.set_ahead() => {
                let lit = self.set_lit(next_id)?;
                self.end_of_stmt();
                StmtKind::Set(crate::syntax::SetDecl { name, lit })
            }
            // `dims := {bore: 16mm, axis: datum}` — a group, its members named in braces
            None if self.peek() == Some(&Tok::P('{')) => {
                let fields = self.group_members()?;
                self.end_of_stmt();
                StmtKind::Group(crate::syntax::GroupDecl { name, fields, material: None })
            }
            // `holes := [(0mm, 0mm), (4mm, 2mm)]` — a list, a group of its items by place
            None if self.peek() == Some(&Tok::P('[')) => {
                let fields = self.list_members()?;
                self.end_of_stmt();
                StmtKind::Group(crate::syntax::GroupDecl { name, fields, material: None })
            }
            // `o := (10mm, 20mm)` — a vector, a group of its components: `o.x`, `o.y`
            None if self.tuple_ahead() => {
                let fields = self.vector_members()?;
                self.end_of_stmt();
                StmtKind::Group(crate::syntax::GroupDecl { name, fields, material: None })
            }
            // `steel := material(E: 200GPa, nu: 0.3)` (#510 P3) — a group of a material's
            // properties, the word read so only as a call: `material` is a name a document may give
            Some("material") if call => {
                let at = self.here();
                self.i += 1;
                let fields = self.args_between('(', ')')?;
                if let Some(f) = fields.iter().find(|f| f.label.is_none()) {
                    self.fail_at(f.span, "a material's properties are named: `material(E: \
                                          200GPa, nu: 0.3)`");
                    return None;
                }
                self.end_of_stmt();
                StmtKind::Group(crate::syntax::GroupDecl { name, fields, material: Some(at) })
            }
            // `arm := beam(span, A: b * h, …) of steel` (#510 S0) — a frame's members, the
            // word read so only as a call: `beam` is a name a document may give
            Some("beam") if call => StmtKind::Beam(self.beam(name)?),
            // `f := frame` (#383): a frame declared bare — the word read so only as a definition's
            // whole value, since `frame` is a name a document may give
            Some("frame") if words::bare_frame_at(&self.t, self.i) || call => {
                self.i += 1;
                let d = self.frame_decl(DeclName::Written(name))?;
                self.end_of_stmt();
                StmtKind::Decl(d)
            }
            // `motion(…)` is retired (#383): what it said is a frame's joint, held by relations
            Some("motion") if call => {
                self.retired_motion();
                return None;
            }
            Some("view" | "section" | "dimensions") if call => {
                self.drawings_own();
                return None;
            }
            // `sec := prof mapped(from -> a, to -> b) in n` — a face carried whole (#357)
            Some(_) if self.past_ref(self.i).is_some_and(|j| self.word_at(j) == Some("mapped")) => {
                StmtKind::Block(self.mapped_face(name)?)
            }
            // `n := base at τ` — a frame, a solid or a point read at an instant (#391 S2)
            Some(_) if self.past_ref(self.i).is_some_and(|j| self.word_at(j) == Some("at")) => {
                StmtKind::Decl(self.read_at(name)?)
            }
            // `n := base in f` — a frame, a solid or a point drawn in a jointed frame, where the
            // frame's value puts it (#391 S3); `p := point in P` is a declaration's membership
            Some(w) if EntKind::parse(w).is_none()
                && self.past_ref(self.i).is_some_and(|j| self.word_at(j) == Some("in")) =>
            {
                StmtKind::Decl(self.drawn_in(name)?)
            }
            // `b := a mirrored(front)` — a named thing's image ([0.238])
            Some(_) if self.past_ref(self.i)
                .is_some_and(|j| self.word_at(j) == Some(crate::syntax::MIRRORED)) =>
            {
                StmtKind::Decl(self.mirrored_thing(name)?)
            }
            // `carried(at: τ)` is retired (#391 S2) for the reading at an instant
            Some(_)
                if self.past_ref(self.i).is_some_and(|j| self.word_at(j) == Some("carried")) =>
            {
                self.i = self.past_ref(self.i).unwrap_or(self.i);
                self.fail("`carried(at: τ)` is retired (#391): a frame is read at an instant, \
                           `n := base at τ`, its frames on the `at` (`base at(under: m, \
                           seen_from: g) τ`)");
                return None;
            }
            // `duct := sweep(Station(g).f over s)` — a face of a component as one of
            // its formals runs, one dimension up from a curve (#243 L1) — and `s := sweep(tool
            // over t in (a, b))`, a solid a motion sweeps (#391 S2)
            // `sweep(…)` is retired (#737) for the set it says, named from what was written
            Some("sweep") if call => {
                let at = self.here();
                let d = self.sweep_decl(DeclName::Written(name))?;
                let set = d.sweep.as_ref().map(|s| crate::syntax::print::sweep_text(&d, s))
                    .unwrap_or_default();
                self.fail_at(at, &format!("`sweep(…)` is retired (#737): a solid is the points \
                    of a set, and what this sweeps is `{set}`"));
                return None;
            }
            // `solid(… over s in (a, b))` is retired (#391 S2) for the sweep
            Some("solid") if call && self.family_ahead() => {
                self.fail("a face family is `solid({ p | some s: p in Component(…).face at s })` \
                           (#391, #398, #737, #783): `solid(… over …)` is retired");
                return None;
            }
            // `k := trace(leg.toe over theta in (0, 360))` — a point of a component as one of
            // its formals runs (§6.5, #391 S2)
            Some("trace") if call => {
                self.i += 2; // `trace(`
                let curve = self.curve_spec()?;
                if !self.want_p(')') {
                    return None;
                }
                let at = self.prev_hi();
                let (class, class_span) = self.class_clause(at);
                if self.peek_word("in") {
                    self.fail("`in` puts points on a plane, and a curve has none of its own");
                    return None;
                }
                self.end_of_stmt();
                StmtKind::Decl(Decl::curve(DeclName::Written(name), curve, class, class_span))
            }
            // a curve written bare is retired (#391 S2) for the trace
            _ if self.statement_has(|t| matches!(t, Tok::Ident(w) if w == "over")) => {
                self.fail("a point of a component followed as one of its formals runs is \
                           `trace(leg.toe over theta in (a, b))` (#391): `k := leg.toe over …` \
                           is retired");
                return None;
            }
            // a param may bear an element keyword's spelling (`face := -(fw + d)`), so arithmetic
            // after one is a number read, not a declaration
            Some(_) if matches!(self.t.get(self.i + 1).map(|(t, _)| t),
                Some(Tok::P('+' | '-' | '*' | '/' | '^'))) => self.param(name)?,
            // `x := inv(a) * 2` — arithmetic on a function's value (#825) is a number too
            Some(_) if self.call_in_arithmetic() => self.param(name)?,
            // `rim := b0.c0 round(r: 3mm) b0.far` — a defined word's use, named: what its body
            // makes stands under the name (§9.9, [0.149])
            _ if self.named_relation_ahead() => {
                let mut r = self.relation()?;
                r.name = Some(name);
                StmtKind::Relation(r)
            }
            _ if dotted_call => StmtKind::Instance(self.instance(name, lo)?),
            _ if self.chain_starts() => {
                let mark = out.len();
                let got = self.chain(next_id, out, Some(name));
                let Some(made) = held.filter(|_| got.is_some()) else { return got };
                // the solid's declaration holds its operand: the one that reads it by its key
                debug_assert!(self.hoisted.is_none(), "a hoisted operand its solid never read");
                let reads = |d: &Decl| d.children.iter().flatten()
                    .any(|k| k.as_ref().is_some_and(|r| r.root.text == made.by.root.text));
                let host = out[mark..].iter()
                    .find(|st| matches!(&st.kind, StmtKind::Decl(d) if reads(d)));
                let Some(host) = host.map(|st| st.id) else { return got };
                let tail = out.split_off(mark);
                out.extend(made.hosted(host));
                out.extend(tail);
                return got;
            }
            // (`not (…)` is no call: a condition, said to be no value where it is read)
            Some(w) if call && w != "not"
                && !crate::constraints::is_operator(w)
                && crate::expr::builtin(w).is_none()
                && !crate::expr::MEASURES.iter().any(|m| m.0 == w) =>
            {
                StmtKind::Instance(self.instance(name, lo)?)
            }
            // anything else is a number worked out while elaborating: a param
            _ => self.param(name)?,
        };
        let span = Span::new(lo, self.prev_hi());
        let sets = self.in_place_args(mark, next_id)?;
        let id = self.mint_stmt(next_id, span)?;
        // a solid's operand is hoisted only for a declaration, which the chain reads above
        debug_assert!(held.is_none(), "a hoisted operand read by no chain");
        out.extend(sets.into_iter().flat_map(|s| s.hosted(id)));
        out.push(Stmt { id, kind, span, chained: Chained::No });
        Some(())
    }

    /// `sec := prof mapped(from -> a, to -> b, third -> c) in n` (#357): the face `prof` carried
    /// whole into the plane `n`, its pairs read as a point's map reads them.  A `cycle` over the
    /// face's loop that makes no copies (`Block::image`): the flattener builds the image once the
    /// loop can be walked.
    fn mapped_face(&mut self, name: Name) -> Option<Block> {
        let lo = name.span.lo as usize;
        let prof = self.refr()?;
        let word = self.ident()?;
        let args = self.op_args(&word.text, crate::constraints::Fixity::Infix)?;
        if !self.eat_word("in") {
            self.fail("a face carried by a map is drawn in a plane: `sec := prof mapped(…) in n`");
            return None;
        }
        let plane = self.refr()?;
        self.end_of_stmt();
        let var = Name { text: format!("#map{lo}"), span: Span::at(word.span.lo as usize) };
        Some(Block {
            kind: BlockKind::Cycle,
            count: String::new(),
            head: word.span,
            over: Some(EdgesOf { var, chain: prof, zip: Vec::new() }),
            items: None,
            binder: None,
            body: Vec::new(),
            joint: None,
            about: None,
            index_reads: Vec::new(),
            span: Span::new(lo, self.prev_hi()),
            image: Some(crate::syntax::FaceImage { name, word, args, plane }),
        })
    }

    /// `n := x at τ` (#391 S2): `x` read at the instant `τ` of the roll, by the frames it rides
    /// on, or by the frame `at(under: m)` names where it rides on none, seen from `seen_from: g`
    /// — its arguments held as a carried point's are (`under:` and `seen_from:` references, the
    /// roll the relation's number), so its carrier is found as theirs is
    /// (`relations::riding_point`).  What it is the flattener says, once it knows what `x` is: a
    /// frame (`flatten::carried`), a solid placed at that roll, or a point held to `x` there.
    fn read_at(&mut self, name: Name) -> Option<Decl> {
        let source = self.refr()?;
        let word = Name { text: "at".into(), span: self.here() };
        let args = self.instant()?;
        let at = self.prev_hi();
        let (class, class_span) = self.class_clause(at);
        self.end_of_stmt();
        Some(Decl {
            kind: EntKind::Frame,
            seed: vec![0.0; 3],
            seed_text: vec![None; 3],
            class,
            class_span,
            carried: Some(crate::syntax::CarriedFrame { source, word, args }),
            ..Decl::point(DeclName::Written(name), [0.0; 2], None)
        })
    }

    /// `n := x in f` (#391 S3): `x` drawn in the jointed frame `f`, where `f`'s value puts it —
    /// the reading at an instant whose instant is the frame's (`fix(value == τ) f`) and not the
    /// statement's, held as a carried point's arguments are, `in: f` naming the frame.  What it is
    /// the flattener says, as for `x at τ`: a frame, a solid or a point.
    fn drawn_in(&mut self, name: Name) -> Option<Decl> {
        let source = self.refr()?;
        let word = Name { text: crate::syntax::DRAWN_IN.into(), span: self.here() };
        self.i += 1; // `in`
        let frame = self.refr()?;
        let args = vec![OpArg::Named(word.clone(), Arg::Ref(frame))];
        let at = self.prev_hi();
        let (class, class_span) = self.class_clause(at);
        self.end_of_stmt();
        Some(Decl {
            kind: EntKind::Frame,
            seed: vec![0.0; 3],
            seed_text: vec![None; 3],
            class,
            class_span,
            carried: Some(crate::syntax::CarriedFrame { source, word, args }),
            ..Decl::point(DeclName::Written(name), [0.0; 2], None)
        })
    }

    /// Parse a statement or desugar a chain, recovering at the next terminator on failure.
    pub(super) fn chain_or_one(&mut self, next_id: &mut u32, out: &mut Vec<Stmt>) -> Option<()> {
        let start = self.here();
        let mut annotations = crate::semantics::Annotations::default();
        let mut marked = false;
        loop {
            // a retired modifier is said and stepped over, so what it stood before is read
            let retired = match self.word_at(self.i) {
                Some("centerline") => Some(words::CENTERLINE),
                Some("private") => Some(words::PRIVATE),
                _ => None,
            };
            if let Some(why) = retired.filter(|_| self.word_at(self.i + 1).is_some()) {
                self.fail(why);
                self.i += 1;
                continue;
            }
            if !self.peek_word("construction") {
                break;
            }
            let slot = &mut annotations.roles.construction;
            if *slot { self.fail("a geometry modifier may be stated only once"); return None; }
            *slot = true;
            marked = true;
            self.i += 1;
        }
        if marked && self.peek_word("in") {
            self.fail("put geometry modifiers on declarations or component instances inside the plane block");
            return None;
        }
        // `sc := construction line(…)`: the modifier written past the name, said once and read
        // where it belongs, so nothing of the statement after it is misread (#318)
        let mut misplaced = false;
        while self.modifier_past_name().is_some() {
            annotations.roles.construction = true;
            marked = true;
            misplaced = true;
        }
        let first = out.len();
        let result = self.unannotated_chain_or_one(next_id, out);
        if marked && result.is_some() {
            let mut geometry = false;
            for st in &mut out[first..] {
                let slot = match &mut st.kind {
                    StmtKind::Decl(d) => Some(&mut d.annotations),
                    StmtKind::Instance(i) => Some(&mut i.annotations),
                    StmtKind::Chain(c) => Some(&mut c.annotations),
                    // A chain emits its constraints beside the geometry it declares, and what a
                    // statement holds in place (a set written in `solid(…)`) is its text's.
                    StmtKind::Relation(_) if st.chained != Chained::No => None,
                    _ if matches!(st.chained, Chained::InPlace(_)) => None,
                    // on a value, a modifier past its name was said already
                    _ if misplaced => None,
                    _ => {
                        self.errs.push(SynErr { span: start,
                            message: "geometry modifiers apply to declarations, chains, or component instances".into() });
                        None
                    }
                };
                if let Some(slot) = slot { *slot = annotations; geometry = true; }
            }
            if !geometry && !misplaced { self.errs.push(SynErr { span: start,
                message: "a geometry modifier needs a declaration or component instance".into() }); }
            // The modifier belongs to geometry, not a desugared unary constraint. Removing
            // `radius(...)` from `construction c := radius(...) circle` must retain the role.
            if let Some(st) = out[first..].iter_mut().find(|st|
                matches!(st.kind, StmtKind::Decl(_) | StmtKind::Instance(_) | StmtKind::Chain(_))) {
                st.span.lo = start.lo;
            }
        }
        result
    }

    /// A geometry modifier standing next past `NAME :=`, said to stand before the name and taken
    /// out of what is read: the word, or `None` where none stands there.  No name may be one, so
    /// nothing else is read so.
    fn modifier_past_name(&mut self) -> Option<String> {
        let name = self.word_at(self.i)?.to_string();
        if self.t.get(self.i + 1).map(|(t, _)| t) != Some(&Tok::Define) {
            return None;
        }
        for (word, why) in [("centerline", words::CENTERLINE), ("private", words::PRIVATE)] {
            if self.word_at(self.i + 2) == Some(word) && self.word_at(self.i + 3).is_some() {
                let (_, span) = self.t.remove(self.i + 2);
                self.t[self.i + 1].1.hi = span.hi;
                self.errs.push(SynErr { span, message: why.into() });
            }
        }
        let word = self.word_at(self.i + 2).filter(|w| words::QUALIFIERS.contains(w))?.to_string();
        let (_, span) = self.t.remove(self.i + 2);
        // a value's text is the source past its `:=`, which is past the word now
        self.t[self.i + 1].1.hi = span.hi;
        self.errs.push(SynErr { span, message: format!(
            "a modifier stands before the name: `{word} {name} := …`") });
        Some(word)
    }

    fn unannotated_chain_or_one(&mut self, next_id: &mut u32, out: &mut Vec<Stmt>) -> Option<()> {
        // the top level reads a definition before it gets here (`parse_at`), so this is one
        // written inside a body, where a word would be a name of the body's (§9.9)
        if self.word_definition_ahead().is_some() {
            self.fail("a relation word is defined at the top of a file, as a component is, \
                       not inside a body");
            return None;
        }
        // `scenario lift { … }` (#510 P4): a load case, at the top of a document alone — its
        // targets are the drawing's, and a component's copies would each be a scenario of its own
        if self.scenario_ahead() {
            let head = self.here();
            if !self.at_document_top() {
                self.fail("a scenario stands at the top of a document (or in its `preview`), \
                           not inside a component or a block");
                self.skip_block();
                return None;
            }
            let lo = head.lo as usize;
            let kind = StmtKind::Scenario(self.scenario()?);
            let span = Span::new(lo, self.prev_hi());
            let id = self.mint_stmt(next_id, span)?;
            out.push(Stmt { id, kind, span, chained: Chained::No });
            return Some(());
        }
        // `in top { … }` before anything else: `in` opens no chain and no statement of any
        // other kind, and no name may be called `in`
        if self.peek_word("in")
            && (matches!(self.t.get(self.i + 1).map(|(t, _)| t), Some(Tok::Ident(_)))
                || words::named_link_at(&self.t, self.i + 1)
                || words::named_frame_at(&self.t, self.i + 1))
        {
            if !self.take_statement(self.here()) {
                return None;
            }
            return self.in_block(next_id, out);
        }
        // `claim { … }` (§9.7, #460): a claim with witnesses of its own, hoisted as an `in` body
        // is — the witnesses are named beside the block, and held by it
        if self.peek_braced("claim") {
            return self.witnessed(next_id, out);
        }
        // `initially { … }` (#339 D3): rows of a family's home alone, hoisted as an `in` body is
        if self.peek_braced("initially") {
            if !self.take_statement(self.here()) {
                return None;
            }
            return self.initially(next_id, out);
        }
        if self.peek_word("param") {
            let lo = self.here().lo as usize;
            let kind = self.input()?;
            let span = Span::new(lo, self.prev_hi());
            let id = self.mint_stmt(next_id, span)?;
            out.push(Stmt { id, kind, span, chained: Chained::No });
            return Some(());
        }
        // `and`, `or` and `not` join conditions (#952), and are no name
        let define = self.t.get(self.i + 1).map(|t| &t.0) == Some(&Tok::Define);
        if let Some(w) = self.word_at(self.i).filter(|_| define) {
            if crate::syntax::words::JOINERS.contains(&w) {
                let w = w.to_string();
                self.fail(&format!("`{w}` joins conditions (`when a > 0mm {w} …`), and nothing \
                                    may be called it"));
                return None;
            }
        }
        if let Some(name) = self.defines() {
            return self.definition(name, next_id, out);
        }
        // some points of sets ([0.212]), as `syntax::notation` lowered them
        // — and the same of a drawn curve's points, stated or claimed (#74, #1669)
        let along = |k: usize| matches!(self.word_at(k), Some("some" | "every"))
            && self.word_at(k + 2) == Some("along");
        if (self.peek_word("some")
            && matches!(self.word_at(self.i + 2), Some("inside" | "coincident")))
            || along(self.i) || (self.peek_word("claim") && along(self.i + 1)) {
            return self.points(next_id, out);
        }
        // every point of a piece of a line on a face, the piece written in place (#1922)
        let k = self.i + usize::from(self.peek_word("claim"));
        if self.past_call(k).is_some_and(|j| self.word_at(j) == Some("inside")
            && self.lowered_word(self.t[j].1) == crate::syntax::Lowered::Every) {
            return self.piece_on_face(next_id, out);
        }
        if self.inline_set_ahead() {
            return self.inline_set_use(next_id, out);
        }
        // `least length(l)`: a measurement is no number declared, and what a least is of is one
        if self.peek_word("least") && self.measured_whole(self.i + 1) {
            self.fail("`least` is of a declared number: write `param L: Length` and `least L`, and \
                       say what `L` measures (`length(L) l`)");
            return None;
        }
        if self.chain_starts() {
            return self.chain(next_id, out, None);
        }
        let lo = self.here().lo as usize;
        let mark = self.in_place.len();
        let kind = self.stmt(next_id)?;
        let sets = self.in_place_args(mark, next_id)?;
        let id = self.mint_stmt(next_id, Span::new(lo, self.prev_hi()))?;
        out.extend(sets.into_iter().flat_map(|s| s.hosted(id)));
        out.push(Stmt { id, kind, span: Span::new(lo, self.prev_hi()), chained: Chained::No });
        Some(())
    }

    /// Hoist an `in PLANE` body and stamp its declarations with inherited membership.
    /// Keep the header and brace spans so deleting the plane can remove the wrapper.
    fn in_block(&mut self, next_id: &mut u32, out: &mut Vec<Stmt>) -> Option<()> {
        let lo = self.here().lo as usize;
        self.i += 1; // `in`
        // `in (g := frame) { … }` (#383): the header declares the frame the block draws in,
        // `g := frame` then `in g { … }` — its declaration a statement of its own, before the body
        let declares = words::named_link_at(&self.t, self.i) || words::named_frame_at(&self.t, self.i);
        let plane = if declares {
            self.i += 1; // `(`
            let n = self.ident()?;
            self.i += 1; // `:=`
            let bare = self.word_at(self.i) == Some("frame");
            let kind = if bare { EntKind::Frame } else {
                EntKind::parse(self.word_at(self.i)?).expect("named_link_at")
            };
            if kind != EntKind::Frame {
                self.fail("an `in` block's header declares the frame it draws in: \
                           `in (f := frame) { … }`, or a plane, `in (P := plane(u: a, v: b)) { … }`");
                return None;
            }
            self.i += 1;
            let decl = if bare {
                self.frame_decl(DeclName::Written(n.clone()))?
            } else {
                self.decl(kind, Some(n.clone()))?
            };
            let span = Span::new(n.span.lo as usize, self.prev_hi());
            if !self.want_p(')') {
                return None;
            }
            let id = self.mint_stmt(next_id, span)?;
            out.push(Stmt { id, kind: StmtKind::Decl(decl), span, chained: Chained::No });
            Ref { span: n.span, root: n, path: Vec::new() }
        } else {
            self.refr()?
        };
        self.skip_ends();
        if !matches!(self.peek(), Some(Tok::P('{'))) {
            self.fail("an `in` block is `in PLANE { … }`");
            return None;
        }
        let header = Span::new(lo, self.here().hi as usize);
        // inside a component the block is the one way to write a part's view in one place —
        // the plane is a formal, and nothing the document deletes reaches the header; inside a
        // root block a header buried in another statement's span is a splice no deletion
        // could compose, so there the clause is written per declaration
        // `in` inside `in` nests (#383): what is drawn there rides on both, so only the
        // blocks that are no `in` count
        let nested = self.in_body - self.in_in > u32::from(self.in_preview);
        if nested && !self.in_comp {
            self.fail(
                "an `in` block stands at the top level, in another `in` block or in a component; \
                 inside a block here, write the clause on each declaration",
            );
        }
        self.in_in += 1;
        let got = self.braced_body(next_id);
        self.in_in -= 1;
        let (mut body, joint) = got?;
        self.no_open_joint(joint, "an `in` block");
        let close = self.t.get(self.i.wrapping_sub(1)).map(|(_, s)| *s).unwrap_or_default();
        stamp_frame(&mut body, &plane, &mut self.errs);
        let block = InBlock { plane, header, close, declares };
        self.frames.push(block.clone());
        // recorded only where a deletion could reach it: a nested block is already an error
        if !nested {
            self.in_blocks.push(block);
        }
        out.extend(body);
        Some(())
    }

    /// Whether `word {` stands next: a block hoisted into the body around it.
    fn peek_braced(&self, word: &str) -> bool {
        self.peek_word(word) && matches!(self.t.get(self.i + 1).map(|(t, _)| t), Some(Tok::P('{')))
    }

    /// Hoist a `claim { … }` body (§9.7, #460), every statement in it the claim's: its
    /// declarations witnesses, its relations what it claims of them (`stamp_witness`).  The
    /// block's own id is what tells one claim's statements from another's.
    fn witnessed(&mut self, next_id: &mut u32, out: &mut Vec<Stmt>) -> Option<()> {
        let head = self.here();
        let id = self.mint_stmt(next_id, head)?;
        self.i += 1; // `claim`
        let (mut body, joint) = self.braced_body(next_id)?;
        self.no_open_joint(joint, "a `claim` block");
        if !body.iter().any(|st| matches!(st.kind, StmtKind::Relation(_) | StmtKind::Block(_))) {
            self.fail_at(head, "a `claim { … }` block states something of its witnesses");
        }
        stamp_witness(&mut body, id, &mut self.errs);
        out.extend(body);
        Some(())
    }

    /// Hoist an `initially { … }` body (#339 D3), each relation in it marked a row of the home
    /// alone.  It says only relations: what a station draws, it draws everywhere.
    fn initially(&mut self, next_id: &mut u32, out: &mut Vec<Stmt>) -> Option<()> {
        self.i += 1; // `initially`
        let (mut body, joint) = self.braced_body(next_id)?;
        self.no_open_joint(joint, "an `initially` block");
        stamp_initially(&mut body, &mut self.errs);
        out.extend(body);
        Some(())
    }

    /// `over (a, b)` — two expressions over whatever parameters are in scope.
    /// What follows a curve's `=`: `REF over IDENT in (a, b)`, or
    /// `Component(args).path over IDENT in (a, b)`.  A component name is told from a point's by
    /// the `(` after it, the same token that tells an instance from a reference elsewhere.
    pub(super) fn curve_spec(&mut self) -> Option<CurveSpec> {
        let target = if self.call_at(self.i).is_some() {
            let component = self.component_name()?;
            let lo = component.span.lo as usize;
            let args = self.inst_args()?;
            if !self.eat_p('.') {
                self.fail("the point the curve traces follows the instance: `Component(…).point`");
                return None;
            }
            let point = self.refr()?;
            let at = lo;
            let inst = Instance {
                annotations: Default::default(),
                // a key the source cannot write, as an anonymous declaration's is
                name: Name { text: format!("#c{at}"), span: Span::at(at) },
                component,
                args,
                span: Span::new(lo, self.prev_hi()),
                membership: Membership::default(),
                class: Classes::default(),
                mirror: None,
            };
            CurveTarget::Anon(inst, point)
        } else {
            CurveTarget::Drawn(self.refr()?)
        };
        if !self.eat_word("over") {
            self.fail("a curve says which formal runs: `over theta in (a, b)`");
            return None;
        }
        // two formals that run, each with its interval: a surface (#326 R5)
        let two = self.peek() == Some(&Tok::P('('));
        if two {
            self.i += 1;
        }
        let formal = |p: &mut Self| -> Option<(Name, (String, String))> {
            let swept = p.ident()?;
            if !p.eat_word("in") {
                p.fail("a curve says the interval its formal runs over: `in (a, b)`");
                return None;
            }
            let [(a, _), (b, _)] = p.pair()?;
            Some((swept, (a, b)))
        };
        // a point of the drawing over a declared parameter may leave the interval to it (#391 S4):
        // empty ends, which the flattener fills from the declaration
        if !two && matches!(target, CurveTarget::Drawn(_))
            && !matches!(self.t.get(self.i + 1), Some((Tok::Ident(w), _)) if w == "in") {
            let swept = self.ident()?;
            return Some(CurveSpec { target, swept, domain: Default::default(), second: None, ends: Vec::new(),
                                    of: None });
        }
        let (swept, domain) = formal(self)?;
        let second = if two {
            if !self.want_p(',') {
                return None;
            }
            let s = formal(self)?;
            if !self.want_p(')') {
                return None;
            }
            Some(s)
        } else {
            None
        };
        Some(CurveSpec { target, swept, domain, second, ends: Vec::new(), of: None })
    }

    /// What follows a face family's `sweep` (#391 S2, #398 B): `(Component(args).face over IDENT)`,
    /// the instance written in place (#243 L1, finding 11), `IDENT` a declared parameter whose
    /// interval the family runs over.  The spelling is retired (#737): what it reads is
    /// what its refusal names.
    pub(super) fn family(&mut self, name: DeclName) -> Option<crate::syntax::Decl> {
        self.i += 1; // `sweep`
        let open = self.here().lo as usize;
        if !self.want_p('(') {
            return None;
        }
        if self.call_at(self.i).is_none() {
            self.fail(
                "a face family is the face of an instance written in place: \
                 `sweep(Component(…).face over s)`",
            );
            return None;
        }
        let (component, args, face) = self.family_face()?;
        if !self.eat_word("over") {
            self.fail("a face family says the parameter it runs over: `over s`, a `param s: \
                       Scalar over (a, b)` of the document");
            return None;
        }
        let swept = self.ident()?;
        // its interval is the declared parameter's (#398 B): `over s in (a, b)` is retired
        if self.peek_word("in") {
            self.fail(&format!("a face family runs over a declared parameter (#398): `param {0}: \
                Scalar over (a, b)` and `sweep(Station(…).f over {0})` — `over {0} in (a, b)` is \
                retired", swept.text));
            return None;
        }
        if !self.want_p(')') {
            return None;
        }
        let list_span = Span::new(open, self.prev_hi());
        self.family_solid(name, component, args, face, swept, list_span)
    }

    /// `Component(args).face`, the face of an instance written in place a face family sweeps.
    fn family_face(&mut self) -> Option<(Name, Vec<InstArg>, Ref)> {
        let component = self.component_name()?;
        let args = self.inst_args()?;
        if !self.eat_p('.') {
            self.fail("the face a family sweeps follows the instance: `Component(…).face`");
            return None;
        }
        Some((component, args, self.refr()?))
    }

    /// A face family's solid (#391 S2, #398 B), its parts read: `sweep(Station(…).f over s)`,
    /// retired, read whole for the set its refusal names.
    fn family_solid(&mut self, name: DeclName, component: Name, args: Vec<InstArg>, face: Ref,
                    swept: Name, list_span: Span) -> Option<crate::syntax::Decl> {
        let lo = component.span.lo as usize;
        let (a, b) = (String::new(), String::new());
        let instance = Instance {
            annotations: Default::default(),
            name: Name { text: "#f".into(), span: Span::at(lo) },
            component,
            args,
            span: Span::new(lo, list_span.hi as usize - 1),
            membership: Membership::default(),
            class: Classes::default(),
            mirror: None,
        };
        let at = self.prev_hi();
        let (class, class_span) = self.class_clause(at);
        if self.peek_word("in") || self.peek_word("hint") {
            self.fail("a face family stands where its stations put it: it takes no `in` or `hint`");
            return None;
        }
        self.end_of_stmt();
        let end = self.prev_hi();
        let mut membership = Membership::default();
        membership.set_span(Span::at(end));
        let slots = EntKind::Solid.fields().iter()
            .filter(|(_, f)| *f != crate::model::Field::Scalar).count();
        let spec = crate::syntax::FamilySpec { instance, face, swept, domain: (a, b), held: None,
            legs: Vec::new() };
        Some(crate::syntax::Decl {
            annotations: Default::default(),
            kind: EntKind::Solid,
            name,
            children: vec![Vec::new(); slots],
            seed: Vec::new(),
            seed_text: Vec::new(),
            seed_spans: Vec::new(),
            hint_span: None,
            knots: None,
            weights: None,
            curve: None,
            computed: None,
            class,
            class_span: if class_span.is_empty() { Span::at(end) } else { class_span },
            seed_at: None,
            seed_names: Vec::new(),
            sweep: Some(crate::syntax::Sweep::Family(Box::new(spec))),
            seen_from: None,
            angular_span: None,
            membership,
            list_span,
            close: None,
            mint_close: None,
            through: None,
            normal: None,
            sense: None,
            bare: false,
            carried: None,
            material: None,
            round: None, rounded: Vec::new(),
        })
    }

    /// What follows a definition's `sweep` (#391 S2): a face family, `sweep(Component(args).face
    /// over s)` (`family`), or a solid a frame's motion sweeps — `sweep(tool over t in
    /// (a, b))` over an interval of the roll, `sweep(tool)` over the whole of it (the retired
    /// `through:` a body read and left: the bodies it is cut from bound it, #746) — with `under:`
    /// the frame it is swept by where it rides on none and `seen_from:` the one it is seen from.
    fn sweep_decl(&mut self, name: DeclName) -> Option<crate::syntax::Decl> {
        if self.call_at(self.i + 2).is_some() {
            return self.family(name);
        }
        self.i += 1; // `sweep`
        let open = self.here().lo as usize;
        if !self.want_p('(') {
            return None;
        }
        let tool = self.refr()?;
        let mut over = None;
        if self.peek_word("over") {
            over = Some(self.runs_over()?);
        }
        let (mut under, mut seen_from, mut through) = (None, None, None);
        while self.eat_p(',') {
            let label = self.slot_label();
            let slot = match label.as_deref() {
                Some("under") => &mut under,
                Some("seen_from") => &mut seen_from,
                Some("through") => &mut through,
                _ => {
                    self.fail("a sweep takes its tool over an interval of the roll, and `under:` \
                               the frame it is swept by, `seen_from:` the one it is seen from, or \
                               `through:` a body");
                    return None;
                }
            };
            if slot.is_some() {
                self.fail(&format!("`{}` is given twice", label.unwrap_or_default()));
                return None;
            }
            *slot = Some(self.refr()?);
        }
        if !self.want_p(')') {
            return None;
        }
        let list_span = Span::new(open, self.prev_hi());
        use crate::syntax::Sweep;
        // over an interval, or the whole roll: the body a retired `through:` named is no part of
        // the sweep, which the bodies it is cut from bound (#746)
        let _ = through;
        let sweep = match over {
            Some((over, from, to)) => Sweep::Swept { motion: under, from, to, over },
            None => Sweep::Rolled { motion: under },
        };
        self.swept_solid(name, tool, sweep, seen_from, list_span)
    }

    /// A solid a motion sweeps, or a face of the drawing over a running parameter (#391 S2), its
    /// parts read: `sweep(…)`, retired, read whole for the set its refusal names.
    fn swept_solid(&mut self, name: DeclName, tool: Ref, sweep: crate::syntax::Sweep,
                   seen_from: Option<Ref>, list_span: Span) -> Option<crate::syntax::Decl> {
        let at = self.prev_hi();
        let (class, class_span) = self.class_clause(at);
        if self.peek_word("in") || self.peek_word("hint") {
            self.fail("a sweep stands where its motion puts it: it takes no `in` or `hint`");
            return None;
        }
        self.end_of_stmt();
        let end = self.prev_hi();
        let mut membership = Membership::default();
        membership.set_span(Span::at(end));
        Some(crate::syntax::Decl {
            kind: EntKind::Solid,
            children: vec![vec![crate::syntax::Kid::Ref(tool)]],
            seed: Vec::new(),
            seed_text: Vec::new(),
            class,
            class_span: if class_span.is_empty() { Span::at(end) } else { class_span },
            sweep: Some(sweep),
            seen_from,
            membership,
            list_span,
            ..crate::syntax::Decl::point(name, [0.0; 2], None)
        })
    }

    /// `( expr, expr )` — an interval, a computed point's coordinates.
    pub(super) fn pair(&mut self) -> Option<[(String, Span); 2]> {
        if !self.want_p('(') {
            return None;
        }
        let a = self.expr_until(',')?;
        if !self.want_p(',') {
            return None;
        }
        let b = self.expr_until(')')?;
        if !self.want_p(')') {
            return None;
        }
        Some([a, b])
    }

    /// `(arg, label: arg, …)` — what an instance is given, the `(` not yet eaten.
    fn inst_args(&mut self) -> Option<Vec<InstArg>> {
        self.args_between('(', ')')
    }

    /// A group's members in `{ … }`, every one named, the `{` not yet eaten.
    fn group_members(&mut self) -> Option<Vec<InstArg>> {
        let fields = self.args_between('{', '}')?;
        if fields.iter().any(|f| f.label.is_none()) {
            self.fail("every group member needs a name: `dims := {bore: 16mm}`");
            return None;
        }
        Some(fields)
    }

    /// A vector, `(a, b)` or `(a, b, c)`, as the group of its components it is: `x`, `y`, `z`.
    fn vector_members(&mut self) -> Option<Vec<InstArg>> {
        Some(self.vector("")?.into_iter().map(|(key, (_, text, span))| InstArg {
            label: Some(Name { text: key, span }),
            value: InstVal::Expr(text),
            span,
        }).collect())
    }

    /// A list's items in `[ … ]`, the `[` not yet eaten (§12.10): each a number, a vector
    /// `(a, b)` or a group in braces, unlabelled, and labelled here by its place (`0`, `1`, …)
    /// as a group's members are by name — so a list is a group whose members are in order.
    pub(super) fn list_items(&mut self) -> Option<Vec<InstArg>> {
        if !self.want_p('[') {
            return None;
        }
        let mut items = Vec::new();
        while !self.eat_p(']') {
            let lo = self.here().lo as usize;
            let value = if self.tuple_ahead() {
                InstVal::Group(self.vector_members()?)
            } else {
                let item = self.inst_arg()?;
                if let Some(l) = item.label {
                    self.fail_at(l.span, "a list's items are in order and unnamed: `[(0mm, 0mm), \
                                          (4mm, 2mm)]` — a group names its members, `{a: 1mm}`");
                    return None;
                }
                if matches!(item.value, InstVal::Hint(..)) {
                    self.fail_at(item.span, "a list's items are values, and a `hint` seeds an \
                                             unknown a call leaves free");
                    return None;
                }
                item.value
            };
            let span = Span::new(lo, self.prev_hi());
            let label = Name { text: items.len().to_string(), span };
            items.push(InstArg { label: Some(label), value, span });
            if !self.eat_p(',') && self.peek() != Some(&Tok::P(']')) {
                self.fail("expected `,` or `]`");
                return None;
            }
        }
        Some(items)
    }

    /// A list as the members of a group, defined or a member itself: its items by place, or, where
    /// it has none, the one member saying so (`syntax::NO_ITEMS`).
    fn list_members(&mut self) -> Option<Vec<InstArg>> {
        let mut items = self.list_items()?;
        if items.is_empty() {
            let span = Span::at(self.prev_hi() - 1);
            let label = Some(Name { text: crate::syntax::NO_ITEMS.to_string(), span });
            items.push(InstArg { label, value: InstVal::Expr("0".to_string()), span });
        }
        Some(items)
    }

    /// `beam(span, post, A: b * h, Iy: …, Iz: …, J: …) of steel` past `name :=`: the lines
    /// first, unlabelled, then the section's numbers, each labelled, then its material.
    fn beam(&mut self, name: Name) -> Option<crate::syntax::BeamDecl> {
        let at = self.here();
        self.i += 1;
        let args = self.args_between('(', ')')?;
        let (mut lines, mut section) = (Vec::new(), Vec::new());
        for a in args {
            match (a.label, a.value) {
                (None, InstVal::Ref(r)) if section.is_empty() => lines.push(r),
                (None, _) => {
                    self.fail_at(a.span, "a beam is drawn on lines, then states its section: \
                                          `beam(span, A: b * h, Iy: …, Iz: …, J: …)`");
                    return None;
                }
                (Some(label), InstVal::Expr(text)) => section.push((label, (text, a.span))),
                (Some(label), InstVal::Ref(r)) => {
                    section.push((label, (crate::syntax::ref_text(&r), a.span)))
                }
                (Some(label), _) => {
                    self.fail_at(a.span, &format!("`{}` is a number of the section", label.text));
                    return None;
                }
            }
        }
        if lines.is_empty() {
            self.fail_at(at, "a beam is drawn on lines: `beam(span, A: b * h, …)`");
            return None;
        }
        let material = if self.word_at(self.i) == Some("of") {
            self.i += 1;
            Some(self.refr()?)
        } else {
            None
        };
        self.end_of_stmt();
        Some(crate::syntax::BeamDecl { name, lines, section, material })
    }

    /// A call's arguments in `( … )`, or a group's members in `{ … }`.
    fn args_between(&mut self, open: char, close: char) -> Option<Vec<InstArg>> {
        if !self.want_p(open) {
            return None;
        }
        let mut args = Vec::new();
        while !self.eat_p(close) {
            args.push(self.inst_arg()?);
            if !self.eat_p(',') && self.peek() != Some(&Tok::P(close)) {
                self.fail(&format!("expected `,` or `{close}`"));
                return None;
            }
        }
        Some(args)
    }

    /// `component Name(formals) { body }`.
    /// `use engine.crank` — the dotted name, and where the statement stands.
    pub(super) fn use_stmt(&mut self) -> Option<Use> {
        let lo = self.here().lo as usize;
        self.i += 1; // `use`
        let mut name = self.ident()?.text;
        while self.eat_p('.') {
            name.push('.');
            name.push_str(&self.ident()?.text);
        }
        // `use std.place (horizontal, vertical)`: the names this file reads bare (§14.4 [0.48])
        let mut names = Vec::new();
        if self.eat_p('(') {
            names = self.ident_list()?;
            if names.is_empty() {
                self.fail("an import names what it reads bare: `use std.place (horizontal)`, or \
                           no brackets at all");
                return None;
            }
        }
        self.end_of_stmt();
        Some(Use { name, span: Span::new(lo, self.prev_hi()), names })
    }

    /// Whether the retired `part Name(…) {` stands here (#562, `words::part_at`).
    pub(super) fn part_ahead(&self) -> bool {
        words::part_at(&self.t, self.i)
    }

    pub(super) fn component(&mut self, next_id: &mut u32) -> Option<Component> {
        let lo = self.here().lo as usize;
        // read on as `component` is, so what follows is still checked
        if self.peek_word("part") {
            self.fail(PART_RETIRED);
        }
        self.i += 1; // `component`, or the retired `part`
        let name = self.ident()?;
        let mut formals = Vec::new();
        if self.eat_p('(') {
            while !self.eat_p(')') {
                formals.push(self.formal()?);
                if !self.eat_p(',') && self.peek() != Some(&Tok::P(')')) {
                    self.fail("expected `,` or `)`");
                    return None;
                }
            }
        }
        // `symmetric(a, b)`: the set is the same whichever order those formals come in (#415)
        let symmetric = if self.peek_word("symmetric") {
            let at = self.here();
            let items = self.symmetric(&formals)?;
            if self.peek() != Some(&Tok::Define) {
                self.fail_at(at, "only a set family is `symmetric`: an instance of any other \
                    component draws what it makes under its own name, whatever order it is given \
                    — `component Name(…) symmetric(a, b) := { p | … }`");
                return None;
            }
            items
        } else {
            Vec::new()
        };
        let gives = if self.gives_ahead() { Some(self.gives()?) } else { None };
        // `component Sphere(center: point, r: Length) := { p | … }` — a family of sets: the
        // instance is the set, and its body is the literal's (§6.21)
        if self.peek() == Some(&Tok::Define) {
            self.i += 1;
            // `component inv(a: Angle) := tan(a) * 1rad - a` — a function of numbers (#825)
            if !self.set_ahead() {
                if !symmetric.is_empty() {
                    self.fail("only a set family is `symmetric`, and a function of numbers is \
                        none: `component Name(…) symmetric(a, b) := { p | … }`");
                    return None;
                }
                let number = Some(self.value_after_define()?);
                self.end_of_stmt();
                let span = Span::new(lo, self.prev_hi());
                return Some(Component { name: Some(name), formals, span, number,
                                        ..Component::default() });
            }
            let was = std::mem::replace(&mut self.in_comp, true);
            let got = self.set_lit(next_id);
            self.in_comp = was;
            let set = got?;
            self.end_of_stmt();
            return Some(Component {
                name: Some(name),
                formals,
                body: Vec::new(),
                span: Span::new(lo, self.prev_hi()),
                module: None,
                set: Some(set),
                symmetric,
                number: None,
                gives,
            });
        }
        let was = std::mem::replace(&mut self.in_comp, true);
        let got = self.braced_body(next_id);
        self.in_comp = was;
        let (body, joint) = got?;
        self.no_open_joint(joint, "a component");
        Some(Component {
            name: Some(name),
            formals,
            body,
            span: Span::new(lo, self.prev_hi()),
            module: None,
            set: None,
            symmetric: Vec::new(),
            number: None,
            gives,
        })
    }

    /// `gives (nose: face, seat: Seat)` after a component's formals (#2015), on their line or the
    /// next: what an instance of it has from outside, written as an interface's members are.
    fn gives(&mut self) -> Option<Vec<Formal>> {
        self.skip_ends();
        let clause = self.here();
        self.i += 1; // `gives`
        if !self.want_p('(') {
            return None;
        }
        let mut gives = Vec::new();
        while !self.eat_p(')') {
            let given = self.formal()?;
            if let Some(w) = &given.within {
                self.fail_at(w.span, "what a component gives is drawn by its body, in whatever \
                                      plane the body draws it");
                return None;
            }
            if let Some((_, at)) = &given.default {
                self.fail_at(*at, "what a component gives has the value its body gives it, and \
                                   no default");
                return None;
            }
            gives.push(given);
            if !self.eat_p(',') && self.peek() != Some(&Tok::P(')')) {
                self.fail("expected `,` or `)` after what the component gives");
                return None;
            }
        }
        // (a set family's instance is the set, and may give what its braces make beside it)
        if self.peek() == Some(&Tok::Define) && !self.set_at(self.i + 1) {
            self.fail_at(clause, "a component that is a function of numbers is a number, and has \
                no name to give: only one with a body, `{ … }` or `:= { p | … }`, `gives`");
            return None;
        }
        Some(gives)
    }

    /// Whether the component's `gives (` stands here, on this line or the next.
    fn gives_ahead(&self) -> bool {
        words::gives_at(&self.t, self.i).is_some() || words::gives_after(&self.t, self.i).is_some()
    }

    /// `symmetric(a, b, c)` or `symmetric((a, la), (b, lb))` after a family's formals (#415):
    /// the items that may change places, each a formal or a tuple of formals that move together.
    /// Two items at least, each formal of the list once, every item as long as the first and
    /// each of its places of the type the first's is.
    fn symmetric(&mut self, formals: &[Formal]) -> Option<Vec<Vec<Name>>> {
        let lo = self.here();
        self.i += 1; // `symmetric`
        if !self.want_p('(') {
            return None;
        }
        let mut items: Vec<Vec<Name>> = Vec::new();
        while !self.eat_p(')') {
            let item = if self.eat_p('(') {
                let mut tuple = Vec::new();
                while !self.eat_p(')') {
                    tuple.push(self.ident()?);
                    if !self.eat_p(',') && self.peek() != Some(&Tok::P(')')) {
                        self.fail("expected `,` or `)`");
                        return None;
                    }
                }
                tuple
            } else {
                vec![self.ident()?]
            };
            items.push(item);
            if !self.eat_p(',') && self.peek() != Some(&Tok::P(')')) {
                self.fail("expected `,` or `)`");
                return None;
            }
        }
        let span = Span::new(lo.lo as usize, self.prev_hi());
        if items.len() < 2 {
            self.fail_at(span, "`symmetric` lists two or more formals that may change places: \
                `symmetric(a, b)`");
            return None;
        }
        let mut seen: Vec<&str> = Vec::new();
        for n in items.iter().flatten() {
            if !formals.iter().any(|f| f.name.text == n.text) {
                self.fail_at(n.span, &format!("`{}` is no formal of this component", n.text));
                return None;
            }
            if seen.contains(&n.text.as_str()) {
                self.fail_at(n.span, &format!("`{}` is listed twice: each formal changes places \
                    once", n.text));
                return None;
            }
            seen.push(&n.text);
        }
        let ty = |n: &Name| formals.iter().find(|f| f.name.text == n.text).map(|f| f.ty);
        let first = &items[0];
        if first.is_empty() {
            self.fail_at(span, "`()` changes no formal's place: name one or more in each item");
            return None;
        }
        for item in &items[1..] {
            if item.len() != first.len() {
                self.fail_at(span, "every item of `symmetric` names as many formals: each takes \
                    the place of another, all its formals at once");
                return None;
            }
            if let Some((a, b)) = first.iter().zip(item).find(|(a, b)| ty(a) != ty(b)) {
                self.fail_at(b.span, &format!("`{}` and `{}` change places, so they are of one \
                    type", a.text, b.text));
                return None;
            }
        }
        Some(items)
    }

    /// Whether the statement from here uses a set written in place (#103): a reference, `coincident`,
    /// `tangent` or a `distance`, then a set literal or a call — `q coincident { p | … }`, `l tangent
    /// std.sets.Cylinder(ax, r: 8mm)`.
    fn inline_set_ahead(&self) -> bool {
        // an element's word opens a declaration, never an operand
        if self.word_at(self.i).is_none_or(|w| crate::model::EntKind::parse(w).is_some()) {
            return false;
        }
        let Some(j) = self.past_ref(self.i) else { return false };
        // (a distance from one is bounded in its parentheses, `q distance(<= 1mm) { p | … }`, #1920)
        let distance = self.word_at(j) == Some("distance")
            && self.t.get(j + 1).map(|t| &t.0) == Some(&Tok::P('('));
        if !distance && !matches!(self.word_at(j), Some("coincident" | "tangent" | "inside" | "outside")) {
            return false;
        }
        // past what it runs over, `p coincident(over s) Station(…).f` (#744)
        let right = match distance || self.over_ahead_at(j + 1) {
            true => match self.close_at(j + 1) { Some(c) => c + 1, None => return false },
            false => j + 1,
        };
        self.set_at(right) || self.component_call_at(right)
    }

    /// The `)` closing the `(` at token `i`, on its statement.
    fn close_at(&self, i: usize) -> Option<usize> {
        let mut depth = 0usize;
        for k in i..self.t.len() {
            match self.t[k].0 {
                Tok::P('(') => depth += 1,
                Tok::P(')') if depth == 1 => return Some(k),
                Tok::P(')') => depth -= 1,
                Tok::Nl => return None,
                _ => {}
            }
        }
        None
    }

    /// **Some points of sets** ([0.212]): `some q inside A, r inside B: p inside X`, as the
    /// notation lowered `some q in A, r in B: p in X`.  Each binder is a point of the body's own —
    /// private, a construction — with its membership of its set beside it, each held in the text
    /// of the relation it binds (`Chained::InPlace`, minted before it), which carries the binders
    /// (`OpArg::Some`) so the quantifier is printed back and the flattener reads each as a point
    /// the set's own point is read with.  A set or a call written in place is hoisted as anywhere.
    fn points(&mut self, next_id: &mut u32, out: &mut Vec<Stmt>) -> Option<()> {
        let claimed = self.eat_word("claim");
        let every = self.peek_word("every");
        self.i += 1; // `some`, `every`
        let mut by = crate::syntax::Binds::Set;
        let mut held: Vec<Stmt> = Vec::new();
        let mut binders: Vec<(Name, Ref)> = Vec::new();
        loop {
            let mut var = self.ident()?;
            let mut word = self.ident()?;
            // of a drawn curve's points (#74): the word the notation marked it by, and a key of its
            // own, so another statement may bind the same name; and a membership of the point's is
            // a set's `some`, read in a solid's own and refused here by the elaborator
            let in_place = self.set_ahead() || self.call_at(self.i).is_some();
            let member = || {
                let end = match self.set_ahead() {
                    true => words::matching(&self.t, self.i).map(|c| c + 1),
                    false => self.past_call(self.i),
                };
                let on = end.and_then(|j| self.past_ref(j + 1));
                matches!(on.and_then(|j| self.word_at(j)), Some("inside" | "coincident"))
            };
            if word.text == "along" && in_place && !every && member() {
                word.text = "inside".to_string();
            } else if word.text == "along" {
                use crate::syntax::Binds;
                by = if every { Binds::Every } else { Binds::Some };
                word.text = "coincident".to_string();
                var.text = crate::syntax::bound_key(&var.text, self.bound);
                self.bound += 1;
            }
            let domain = if in_place {
                let (by, made) = self.head_in_place(next_id)?;
                held.extend(made.into_iter().flat_map(|m| m.hosted(crate::syntax::StmtId(0))));
                by
            } else {
                self.refr()?
            };
            let span = Span::new(var.span.lo as usize, self.prev_hi());
            if binders.iter().any(|(v, _)| v.text == var.text) {
                self.fail_at(var.span, &format!("`{}` is bound twice: each point `some` binds \
                    has a name of its own", var.text));
                return None;
            }
            // the binder: a point of the body's own, held where the solid reads it
            let name = DeclName::Written(var.clone());
            let mut point = crate::syntax::Decl::point(name, [0.0; 2], None);
            // each binder seeded apart from the next, so a line between two has a length: where
            // it stands is never read, its terms read at the points they range over
            let k = 1.0 + binders.len() as f64;
            let [x, y, z] = crate::syntax::PROBE_SEED;
            point.seed = vec![x * k, y * k * k, z * k * k * k];
            point.seed_text = vec![None; 3];
            // a curve's own point stands where the curve does, in its plane or in space
            if by != crate::syntax::Binds::Set {
                point.seed.truncate(2);
                point.seed_text.truncate(2);
            }
            point.annotations.private = true;
            point.annotations.roles.construction = true;
            let id = self.mint_stmt(next_id, var.span)?;
            let kind = StmtKind::Decl(point);
            held.push(Stmt { id, kind, span: var.span, chained: Chained::No });
            // and its membership of its set, as the notation lowered it
            let lowered = self.lowered_word(word.span);
            let on = crate::syntax::Written {
                word: word.clone(),
                fixity: crate::constraints::Fixity::Infix,
                ops: vec![Ref { root: var.clone(), path: Vec::new(), span: var.span },
                          domain.clone()],
                args: Vec::new(),
                span,
                rates: Vec::new(),
                lowered,
            };
            let rel = crate::syntax::Relation::of(crate::syntax::RelationForm::Written(on));
            let id = self.mint_stmt(next_id, span)?;
            held.push(Stmt { id, kind: StmtKind::Relation(rel), span, chained: Chained::No });
            binders.push((var, domain));
            if self.eat_p(',') {
                continue;
            }
            if !self.want_p(':') {
                return None;
            }
            break;
        }
        // the relation the points are bound in: a membership of the set's own point
        let lo = self.here().lo as usize;
        let mut body = Vec::new();
        if self.inline_set_ahead() {
            self.inline_set_use(next_id, &mut body)?;
        } else {
            let mark = self.in_place.len();
            let kind = self.stmt(next_id)?;
            let sets = self.in_place_args(mark, next_id)?;
            let span = Span::new(lo, self.prev_hi());
            let id = self.mint_stmt(next_id, span)?;
            body.extend(sets.into_iter().flat_map(|s| s.hosted(id)));
            body.push(Stmt { id, kind, span, chained: Chained::No });
        }
        let host = body.last_mut()?;
        let host_at = host.span;
        if let (true, StmtKind::Relation(r)) = (claimed, &mut host.kind) {
            r.claim = true;
        }
        let Some(w) = (match &mut host.kind {
            StmtKind::Relation(r) => r.form.written_mut(),
            _ => None,
        }) else {
            self.fail_at(host.span, "what some points of sets put the set's point in is a \
                membership: `some q in A: p in Segment(c, q)`");
            return None;
        };
        if by != crate::syntax::Binds::Set {
            crate::syntax::bind(w, binders.iter().map(|(v, _)| v.text.as_str()));
            let (q, _) = &binders[0];
            let name = crate::syntax::bound_name(&q.text).unwrap_or(&q.text).to_string();
            let said = if binders.len() > 1 {
                Some("one point of one curve at a time: what holds between the points of two curves \
                      is stated of neither yet".to_string())
            } else {
                (!w.ops.iter().any(|o| o.root.text == q.text)).then(|| format!(
                    "`{name}` is bound and not read: a bound on it says what holds of the curve's \
                     points, `{name} distance(<= 2mm) l`"))
            };
            if let Some(m) = said {
                let at = binders.last().map_or(host_at, |(v, _)| v.span);
                self.fail_at(at, &m);
                return None;
            }
        }
        w.args.extend(binders.into_iter()
            .map(|(var, domain)| crate::syntax::OpArg::Some { var, domain, by }));
        let host_id = host.id;
        for st in &mut held {
            st.chained = Chained::InPlace(host_id);
        }
        out.extend(held);
        out.extend(body);
        Some(())
    }

    /// `q coincident { p | … }` or `l tangent std.sets.Cylinder(ax, r: 8mm)`: the set written in
    /// place is its own statement (`hoist_in_place`), read by the relation as a name (#103).  The
    /// set is held in the relation's text: deleting it alone is refused, as a chain's link is.
    fn inline_set_use(&mut self, next_id: &mut u32, out: &mut Vec<Stmt>) -> Option<()> {
        let lo = self.here().lo as usize;
        let left = self.refr()?;
        let word = self.ident()?;
        let infix = crate::constraints::Fixity::Infix;
        let args = self.op_args(&word.text, infix)?;
        let right = self.hoist_in_place(next_id)?;
        let ops = vec![left, right.by.clone()];
        let rel = self.relation_tail(word, infix, ops, args, lo)?;
        let span = Span::new(lo, self.prev_hi());
        let id = self.mint_stmt(next_id, span)?;
        out.extend(right.hosted(id));
        out.push(Stmt { id, kind: StmtKind::Relation(rel), span, chained: Chained::No });
        Some(())
    }

    /// `claim every q in std.sets.Segment(a, b): q in body.far`, lowered by the notation to the
    /// piece `inside` the face: the piece its own statement, as a set used in place is.
    fn piece_on_face(&mut self, next_id: &mut u32, out: &mut Vec<Stmt>) -> Option<()> {
        let claimed = self.eat_word("claim");
        // a block's stands where the statement it says does, past the piece it is said of
        let lo = self.here().lo.max(self.t[self.i - usize::from(claimed)].1.lo) as usize;
        let (by, left) = self.head_in_place(next_id)?;
        let word = self.ident()?;
        let ops = vec![by, self.refr()?];
        let infix = crate::constraints::Fixity::Infix;
        let mut rel = self.relation_tail(word, infix, ops, Vec::new(), lo)?;
        rel.claim = claimed;
        let span = Span::new(lo, self.prev_hi());
        let id = self.mint_stmt(next_id, span)?;
        out.extend(left.into_iter().flat_map(|m| m.hosted(id)));
        out.push(Stmt { id, kind: StmtKind::Relation(rel), span, chained: Chained::No });
        Some(())
    }

    /// The set written in place that a quantifier runs over, at the token here: one statement
    /// however many a block says of its points (`notation::each`), which reads its head again
    /// before each.  Its reference, and the statement where it is the first to read it.
    fn head_in_place(&mut self, next_id: &mut u32) -> Option<(Ref, Option<InPlace>)> {
        let at = self.here().lo;
        if let Some((by, past)) = self.heads.get(&at).cloned() {
            self.i += past;
            return Some((by, None));
        }
        let from = self.i;
        let made = self.hoist_in_place(next_id)?;
        self.heads.insert(at, (made.by.clone(), self.i - from));
        Some((made.by.clone(), Some(made)))
    }

    /// **A set or a call written in place** where a name could stand (#103, #737), at the token
    /// here: its own statement under a key the source cannot write — a set, or an instance whose
    /// `face(…)` arguments are each an anonymous face of their own, held in the call's text —
    /// minted before the statement that holds it, which says it holds it once it is minted
    /// (`InPlace::hosted`, #745).  The source is read where it stands: no token is rewritten.
    fn hoist_in_place(&mut self, next_id: &mut u32) -> Option<InPlace> {
        let at = self.here().lo as usize;
        let key = |prefix: &str| Name { text: format!("#{prefix}{at}"), span: Span::at(at) };
        let mut faces = Vec::new();
        let mut sets: Vec<InPlace> = Vec::new();
        let (name, kind) = if words::faces_at(&self.t, self.i).is_some() {
            let name = key("s");
            (name.clone(), StmtKind::Faces(self.face_set(name)?))
        } else if self.set_ahead() {
            let name = key("s");
            let lit = self.set_lit(next_id)?;
            (name.clone(), StmtKind::Set(crate::syntax::SetDecl { name, lit }))
        } else {
            let name = key("i");
            let component = self.component_name()?;
            let outer = self.faces.replace(Vec::new());
            let mark = self.in_place.len();
            let args = self.inst_args();
            let read = std::mem::replace(&mut self.faces, outer).unwrap_or_default();
            let args = args?;
            // each face minted before the call that holds it, as it is written first
            for (decl, span) in read {
                let id = self.mint_stmt(next_id, span)?;
                faces.push((id, StmtKind::Decl(decl), span));
            }
            // and each set written in place as an argument, hoisted where it stood
            sets = self.in_place_args(mark, next_id)?;
            let inst = Instance {
                annotations: Default::default(),
                name: name.clone(),
                component,
                args,
                span: Span::new(at, self.prev_hi()),
                membership: Membership::default(),
                class: Classes::default(),
                mirror: None,
            };
            (name, StmtKind::Instance(inst))
        };
        let span = Span::new(at, self.prev_hi());
        let id = self.mint_stmt(next_id, span)?;
        let faces = sets.into_iter().flat_map(|s| s.hosted(id))
            .chain(faces.into_iter().map(|(f, kind, span)| {
                Stmt { id: f, kind, span, chained: Chained::InPlace(id) }
            }))
            .collect();
        // a member of what was written in place, `std.sets.Cone(l, half: h).surface` — the
        // boundary of a set written in place (#783), lowered so — read off the hoisted name
        let mut path = Vec::new();
        while self.peek() == Some(&Tok::P('.'))
            && matches!(self.t.get(self.i + 1), Some((Tok::Ident(_), _)))
        {
            self.i += 1;
            let field = self.ident()?;
            path.push(crate::syntax::Seg::Field(field));
        }
        let whole = Span::new(span.lo as usize, self.prev_hi());
        let by = Ref { root: Name { text: name.text, span }, path, span: whole };
        Some(InPlace { by, faces, id, kind, span })
    }

    /// Whether `solid(` here is followed by a set written in place (#737): a set literal, or a
    /// call that is no word of the language's own (`face(…)` is a section, `hint(…)` a seed).
    fn solid_set_ahead(&self) -> bool {
        let at = self.i + 2;
        if self.set_at(at) {
            return true;
        }
        self.call_at(at).is_some_and(|dotted| {
            dotted || self.word_at(at).is_some_and(|w| w != "face"
                && !crate::syntax::reserved_word(w) && !crate::constraints::is_operator(w)
                && crate::model::EntKind::parse(w).is_none())
        })
    }

    /// Whether a set literal opens here: `{`, one name, `|` (§6.21), line breaks between them
    /// read past as the lexer reads past them.
    fn set_ahead(&self) -> bool {
        self.set_at(self.i)
    }

    /// `set_ahead` at token `i` (`words::set_at`, which the colouring asks too).
    fn set_at(&self, i: usize) -> bool {
        set_at(&self.t, i).is_some()
    }

    /// `{ a | a in X.faces; condition … }` (`words::faces_at`), called `name`: the faces it is of,
    /// then each condition's text, to the closing brace.
    fn face_set(&mut self, name: Name) -> Option<crate::syntax::FaceSet> {
        let lo = self.here().lo as usize;
        let (first, past) = words::faces_at(&self.t, self.i)?;
        self.i = first;
        let bound = self.ident()?;
        self.i += 1; // `in`
        let end = self.t.split_off(past);
        let of = self.refr();
        self.t.extend(end);
        let of = of?;
        self.i = past + 2; // `.faces`
        let mut conds = Vec::new();
        loop {
            self.skip_ends();
            if self.done() {
                self.fail_at(Span::new(lo, self.prev_hi()), "a set of faces is not closed: `}`");
                return None;
            }
            if self.eat_p('}') {
                break;
            }
            let from = self.here().lo as usize;
            let mut depth = 0i32;
            while !self.done() {
                match self.peek() {
                    Some(Tok::P('(' | '[' | '{')) => depth += 1,
                    Some(Tok::P('}')) if depth == 0 => break,
                    Some(Tok::P(')' | ']' | '}')) => depth -= 1,
                    Some(Tok::Nl) if depth == 0 => break,
                    _ => {}
                }
                self.i += 1;
            }
            let text = self.text_from(from).split_whitespace().collect::<Vec<_>>().join(" ");
            conds.push((text, Span::new(from, self.prev_hi())));
        }
        Some(crate::syntax::FaceSet { name, bound, of, conds, span: Span::new(lo, self.prev_hi()) })
    }

    /// `{ p | statement … }` — the bound point, then the body through the closing brace, each
    /// statement as a braced body's (§6.21).
    fn set_lit(&mut self, next_id: &mut u32) -> Option<SetLit> {
        let lo = self.here().lo as usize;
        if words::faces_at(&self.t, self.i).is_some() {
            self.fail("a set of faces is named where it is read, `top := { a | a in part.faces; … \
                       }`: a component's set, and one a solid is made of, is a set of points");
            return None;
        }
        self.i += 1; // `{`
        self.skip_ends();
        let bound = self.ident()?;
        self.skip_ends();
        self.i += 1; // `|`
        if self.in_body as usize >= self.limits.max_depth {
            self.fail(&format!("bodies may not nest more than {} deep", self.limits.max_depth));
            return None;
        }
        self.in_body += 1;
        let got = self.braced_stmts(next_id);
        self.in_body -= 1;
        let joint = self.open.take();
        let body = got?;
        self.no_open_joint(joint, "a set");
        if body.is_empty() {
            self.fail_at(Span::new(lo, self.prev_hi()), &format!(
                "a set says what its points satisfy: `{{ {} | {} distance(r) c }}`",
                bound.text, bound.text
            ));
            return None;
        }
        Some(SetLit { bound, body, span: Span::new(lo, self.prev_hi()) })
    }

    /// `(ea, eb) in (a, b)` — a block's walks run in step (#243 L8): as many names as walks,
    /// the first of each the block's own walk and the rest its `zip`.
    fn walks(&mut self) -> Option<(Name, Ref, Vec<(Name, Ref)>)> {
        self.i += 1;
        let mut vars = vec![self.ident()?];
        while self.eat_p(',') {
            vars.push(self.ident()?);
        }
        self.i += 2; // `)` and `in`
        if !self.eat_p('(') {
            self.fail("walks run in step are bracketed alike: `(ea, eb) in (a, b)`");
            return None;
        }
        let mut chains = vec![self.refr()?];
        while self.eat_p(',') {
            chains.push(self.refr()?);
        }
        if !self.eat_p(')') {
            self.fail("expected `,` or `)`");
            return None;
        }
        if chains.len() != vars.len() {
            self.fail(&format!(
                "{} names for {} walks: each walk run in step is named once, in order",
                vars.len(),
                chains.len()
            ));
            return None;
        }
        if vars.len() < 2 {
            self.fail("one walk is written without brackets: `repeat e in a`");
            return None;
        }
        let mut zip: Vec<(Name, Ref)> = vars.into_iter().zip(chains).collect();
        let (var, chain) = zip.remove(0);
        Some((var, chain, zip))
    }

    /// `repeat`, `cycle`, `ring` and `when`: a header, then a braced body.
    fn block(&mut self, kind: BlockKind, next_id: &mut u32) -> Option<Block> {
        let lo = self.prev_hi();
        // `repeat e in rack.profile` — the block runs over a chain's edges; a ring is counted,
        // since its turn is a fraction of a whole one
        if kind == BlockKind::Ring && over_chain(&self.t, self.i) {
            self.fail("a `ring` is counted and turned about a centre: `ring N about C { … }`");
            self.skip_block();
            return None;
        }
        // `when c in B` is a condition, not a chain to run over (#267)
        if kind != BlockKind::When && over_chain(&self.t, self.i) {
            let (over, items) = if over_walks(&self.t, self.i) {
                let Some((var, chain, zip)) = self.walks() else {
                    self.skip_block();
                    return None;
                };
                (Some(EdgesOf { var, chain, zip }), None)
            } else {
                let var = self.ident()?;
                self.i += 1;
                // `repeat h in [(0mm, 0mm), (4mm, 2mm)]` — a list written in place (§12.10)
                if self.peek() == Some(&Tok::P('[')) {
                    let mark = self.in_place.len();
                    let Some(list) = self.list_items() else {
                        self.skip_block();
                        return None;
                    };
                    // what a block walks is named or worked out: no statement holds a set here
                    if self.in_place.len() > mark {
                        self.in_place.truncate(mark);
                        self.fail("a list a block walks holds numbers or names what is \
                                   drawn; a set written in place is a call's argument");
                        self.skip_block();
                        return None;
                    }
                    (None, Some(crate::syntax::Items { var, list }))
                } else {
                    (Some(EdgesOf { var, chain: self.refr()?, zip: Vec::new() }), None)
                }
            };
            // a filter on the copies is a set's (#993)
            if matches!(self.peek(), Some(Tok::Ident(w)) if w == "if") {
                self.fail("which faces a block runs over is a set's to say: \
                           `others := { b | b in B.faces; b != a }`, then `repeat b in others { … }`");
                self.skip_block();
                return None;
            }
            let binder = if self.eat_word("as") { Some(self.ident()?) } else { None };
            let (body, joint) = self.braced_body(next_id)?;
            return Some(Block {
                kind,
                count: String::new(),
                head: Span::at(lo),
                over,
                items,
                binder,
                body,
                joint,
                about: None,
                index_reads: Vec::new(),
                span: Span::new(lo, self.prev_hi()),
                image: None,
            });
        }
        // the count runs to `as` or `{`, and is an expression over what is in scope
        let from = self.here().lo as usize;
        let mut depth = 0i32;
        while !self.done() {
            match self.peek() {
                Some(Tok::P('(')) => depth += 1,
                Some(Tok::P(')')) => depth -= 1,
                Some(Tok::P('{')) if depth == 0 => break,
                Some(Tok::Ident(w)) if depth == 0 && (w == "as" || w == "about") => break,
                Some(Tok::Nl) => break,
                _ => {}
            }
            self.i += 1;
        }
        // its text read as one line, however many it ran over (the lexer joins a condition's
        // lines, `lexer::lex`)
        let count = self.text_from(from).split_whitespace().collect::<Vec<_>>().join(" ");
        let head = Span::new(from, self.prev_hi().max(from));
        if kind == BlockKind::When && count.is_empty() {
            self.fail(WHEN);
            self.skip_block();
            return None;
        }
        // a ring names what its copies turn about, and only a ring does
        let about = if self.eat_word("about") {
            let r = self.refr()?;
            if kind != BlockKind::Ring {
                self.fail_at(r.span, "only a `ring` turns about a centre; a `cycle` or a `repeat` names none");
            }
            Some(r)
        } else {
            if kind == BlockKind::Ring {
                self.fail("a `ring` names what its copies turn about: `ring N about C { … }`");
            }
            None
        };
        let binder = if self.eat_word("as") { Some(self.ident()?) } else { None };
        if let (BlockKind::When, Some(b)) = (kind, &binder) {
            self.fail_at(b.span, "a `when` is made once or not at all, so it has no index to name");
        }
        let body_at = self.i;
        let (body, mut joint) = self.braced_body(next_id)?;
        if kind == BlockKind::When {
            self.no_open_joint(joint.take(), "a `when`");
        }
        // a ring's index read in its body: a name token spelled as the binder, not a field
        // (`t.k`) nor a key (`k: …`)
        let mut index_reads = Vec::new();
        if let (BlockKind::Ring, Some(b)) = (kind, &binder) {
            for j in body_at..self.i {
                let Tok::Ident(w) = &self.t[j].0 else { continue };
                let field = j > 0 && self.t[j - 1].0 == Tok::P('.');
                let key = self.t.get(j + 1).is_some_and(|t| t.0 == Tok::P(':'));
                if *w == b.text && !field && !key {
                    index_reads.push(self.t[j].1);
                }
            }
        }
        let span = Span::new(lo, self.prev_hi());
        Some(Block {
            kind, count, head, over: None, items: None, binder, body, joint, about, index_reads,
            span, image: None,
        })
    }

    /// Step over a refused block: the rest of its header line and, where one opens there, the
    /// balanced braces after it — however many lines they span.
    pub(super) fn skip_block(&mut self) {
        let mut depth = 0i32;
        while !self.done() {
            match self.peek() {
                Some(Tok::P('{')) => depth += 1,
                Some(Tok::P('}')) => {
                    depth -= 1;
                    if depth <= 0 {
                        self.i += 1;
                        return;
                    }
                }
                Some(Tok::Nl) if depth == 0 => return,
                _ => {}
            }
            self.i += 1;
        }
    }

    /// A braced body, and the open joint its last chain may have ended in — handed back rather
    /// than left in parser state, so every construct with a body is made to answer for a
    /// dangling joint: a block takes it, and anything else refuses it (`no_open_joint`).
    pub(super) fn braced_body(&mut self, next_id: &mut u32) -> Option<(Vec<Stmt>, Option<OpenJoint>)> {
        self.skip_ends();
        if !self.want_p('{') {
            return None;
        }
        if self.in_body as usize >= self.limits.max_depth {
            self.fail(&format!("bodies may not nest more than {} deep", self.limits.max_depth));
            // The opener has already been consumed. Skip this body without recursion.
            let mut depth = 1usize;
            while let Some((token, _)) = self.bump() {
                match token {
                    Tok::P('{') => depth += 1,
                    Tok::P('}') => {
                        depth -= 1;
                        if depth == 0 {
                            break;
                        }
                    }
                    _ => {}
                }
            }
            return Some((Vec::new(), None));
        }
        self.in_body += 1;
        let got = self.braced_stmts(next_id);
        self.in_body -= 1;
        // taken even where the body failed, or a stale joint would leak into the next body
        let joint = self.open.take();
        got.map(|body| (body, joint))
    }

    fn braced_stmts(&mut self, next_id: &mut u32) -> Option<Vec<Stmt>> {
        let mut body = Vec::new();
        loop {
            self.skip_ends();
            if self.eat_p('}') {
                break;
            }
            if self.done() {
                if !self.exhausted {
                    self.fail("a body with no closing `}`");
                }
                return None;
            }
            if self.chain_or_one(next_id, &mut body).is_none() {
                self.resync();
                if self.done() {
                    return None;
                }
            }
        }
        Some(body)
    }

    /// Refuse the open joint a body just handed up, where the construct around it has no next
    /// copy for the chain to continue onto.
    pub(super) fn no_open_joint(&mut self, joint: Option<OpenJoint>, what: &str) {
        if let Some(j) = joint {
            self.errs.push(SynErr {
                span: j.span,
                message: format!(
                    "a chain ends mid-joint only in a `repeat` or a `cycle`, where it \
                     threads onto the next copy — {what} has none (spec §6.6)"
                ),
            });
        }
    }

    /// **A set written in place as a call's argument**, at the token here: a set literal, or a
    /// call no number reads (no operator, built-in, measure or element word: a component's) that
    /// stands whole as the argument.  Its start recorded and the parser moved past it, and the key
    /// `hoist_in_place` will give it there returned (`#s…` a set, `#i…` a call); `None`, the
    /// parser where it was, for any other argument.
    fn in_place_arg(&mut self) -> Option<Name> {
        let at = self.i;
        let lo = self.here().lo as usize;
        let set = self.set_ahead();
        let call = !set && self.call_at(self.i).is_some_and(|dotted| {
            let w = self.word_at(self.i).unwrap_or_default();
            dotted || !(crate::constraints::is_operator(w) || crate::expr::builtin(w).is_some()
                || crate::expr::MEASURES.iter().any(|m| m.0 == w)
                || crate::syntax::words::reserved_word(w) || w == "hint")
        });
        if !set && !call {
            return None;
        }
        // past it: the set's braces, or the call's name and parentheses
        let mut k = at;
        if call {
            while matches!(self.t.get(k + 1).map(|t| &t.0), Some(Tok::P('.')))
                && matches!(self.t.get(k + 2).map(|t| &t.0), Some(Tok::Ident(_))) {
                k += 2;
            }
            k += 1;
        }
        let close = words::matching(&self.t, k)?;
        if !matches!(self.t.get(close + 1).map(|t| &t.0), Some(Tok::P(',' | ')'))) {
            return None;
        }
        self.i = close + 1;
        self.in_place.push(at);
        let text = if set { format!("#s{lo}") } else { format!("#i{lo}") };
        Some(Name { text, span: Span::new(lo, self.prev_hi()) })
    }

    /// The sets written in place as arguments since `mark` (`in_place_arg`), each hoisted where
    /// it stood now `next_id` is in hand — a set, or a call with sets of its own in place — and
    /// returned to be held in the text of the statement holding them.
    fn in_place_args(&mut self, mark: usize, next_id: &mut u32) -> Option<Vec<InPlace>> {
        let starts = self.in_place.split_off(mark);
        let back = self.i;
        let mut made = Vec::new();
        for at in starts {
            self.i = at;
            made.push(self.hoist_in_place(next_id)?);
        }
        self.i = back;
        Some(made)
    }

    /// One argument of an instantiation: an entity by name, or a number worked out here.
    fn inst_arg(&mut self) -> Option<InstArg> {
        let lo = self.here().lo as usize;
        let label = match (self.peek().cloned(), self.t.get(self.i + 1).map(|(t, _)| t)) {
            (Some(Tok::Ident(s)), Some(Tok::P(':'))) => {
                let n = Name { text: s, span: self.here() };
                self.i += 2;
                Some(n)
            }
            _ => None,
        };
        // a set written in place ([0.213]): a set literal, or a call no number reads (a
        // component's) standing whole as the argument, read as the key it is hoisted under where
        // the statement holding the call is minted (`in_place_args`)
        if let Some(key) = self.in_place_arg() {
            let value = InstVal::Ref(Ref { root: key.clone(), path: Vec::new(), span: key.span });
            return Some(InstArg { label, value, span: Span::new(lo, self.prev_hi()) });
        }
        // a group written in place, `cyl: {bore: 16mm}`, refused in a call by the flattener; and
        // a member that is a list, `holes: [(0mm, 0mm), (4mm, 2mm)]`, a group of its items by place
        let fields = match self.peek() {
            Some(Tok::P('{')) => Some(self.group_members()?),
            Some(Tok::P('[')) if label.is_some() => Some(self.list_members()?),
            _ => None,
        };
        if let Some(fields) = fields {
            return Some(InstArg { label, value: InstVal::Group(fields), span: Span::new(lo, self.prev_hi()) });
        }
        // `face(ab, bc, cd, da)` given to a call written in place (#737): its own anonymous face,
        // minted with the call, and passed as a face named is
        if self.faces.is_some() && self.peek_word("face")
            && self.t.get(self.i + 1).map(|t| &t.0) == Some(&Tok::P('(')) {
            let at = self.here().lo as usize;
            self.i += 1; // `face`
            let outer = self.faces.take();
            let decl = self.decl(EntKind::Face, None);
            self.faces = outer;
            let decl = decl?;
            let span = Span::new(at, self.prev_hi());
            let key = Name { text: decl.name.key().text.clone(), span };
            if let Some(faces) = self.faces.as_mut() {
                faces.push((decl, span));
            }
            let value = InstVal::Ref(Ref { root: key, path: Vec::new(), span });
            return Some(InstArg { label, value, span: Span::new(lo, self.prev_hi()) });
        }
        // `beta: hint(15deg)` — an argument that leaves the formal unbound and seeds its unknown
        if let Some((text, at)) = self.hint_value()? {
            let span = Span::new(lo, self.prev_hi());
            return Some(InstArg { label, value: InstVal::Hint(text, at), span });
        }
        // A whole dotted/indexed path is a reference; a path followed by arithmetic
        // is an expression, e.g. `dims.bore / 2`.  A list's last item ends at its `]` (#882).
        let checkpoint = self.i;
        let errors = self.errs.len();
        let reference = if matches!(self.peek(), Some(Tok::Ident(_))) {
            self.refr()
        } else { None };
        let bare = reference.is_some()
            && matches!(self.peek(), Some(Tok::P(',' | ')' | '}' | ']')));
        let value = if bare {
            InstVal::Ref(reference.unwrap())
        } else {
            self.i = checkpoint;
            self.errs.truncate(errors);
            let from = self.here().lo as usize;
            let stop = |t: &Tok| matches!(t, Tok::P(',' | '}'));
            let end = words::level_end(&self.t, self.i, self.t.len(), Brackets::Expr, stop);
            self.i = end.max(self.i);
            InstVal::Expr(self.text_from(from).trim().to_string())
        };
        Some(InstArg { label, value, span: Span::new(lo, self.prev_hi()) })
    }
}
