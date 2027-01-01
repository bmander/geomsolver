//! Relation words defined in the language (§9.9): the definition at the top of a file, and the
//! shapes a statement writing one takes.

use super::P;
use crate::constraints::{is_operator, Fixity};
use crate::syntax::lexer::Tok;
use crate::syntax::words::{self, past_args, word_definition_at, MODIFIERS};
use crate::syntax::{reserved_word, Arg, Name, OpArg, Span, StmtKind, WordDef};

impl<'a> P<'a> {
    /// Names separated by commas up to the `)` closing a list already opened: a word's
    /// parameters, the names a `use` imports.
    pub(super) fn ident_list(&mut self) -> Option<Vec<Name>> {
        let mut out = Vec::new();
        while !self.eat_p(')') {
            out.push(self.ident()?);
            if !self.eat_p(',') && self.peek() != Some(&Tok::P(')')) {
                self.fail("expected `,` or `)`");
                return None;
            }
        }
        Some(out)
    }

    /// An operand's interface after its name, `s: Journal` or `h: std.ports.Bore` ([0.217]):
    /// `Some` with the type's path as written, `Some(None)` where none is written.
    fn operand_type(&mut self) -> Option<Option<Name>> {
        if !self.eat_p(':') {
            return Some(None);
        }
        self.component_name().map(Some)
    }

    /// **`a word(params) b :=` or `word(params) l :=` at the head of a statement** — a relation
    /// word being defined (§9.9): its fixity, or `None` and nothing eaten.
    pub(super) fn word_definition_ahead(&self) -> Option<Fixity> {
        word_definition_at(&self.t, self.i)
    }

    /// `a horizontal b := a level(v) b` — the head's names, the word and its parameters, and
    /// what it stands for after `:=`: one relation, or `{ … }` holding several and the
    /// declarations they need (#103).
    pub(super) fn word_definition(&mut self, fixity: Fixity, next_id: &mut u32) -> Option<WordDef> {
        let lo = self.here().lo as usize;
        let mut operands = Vec::new();
        let mut types = Vec::new();
        if fixity == Fixity::Infix {
            operands.push(self.ident()?);
            types.push(self.operand_type()?);
        }
        let word = self.ident()?;
        let params = if self.eat_p('(') { self.ident_list()? } else { Vec::new() };
        operands.push(self.ident()?);
        types.push(self.operand_type()?);
        self.i += 1; // `:=`
        if matches!(self.peek(), Some(Tok::Nl) | None) {
            self.fail("a relation word says what it stands for: `a horizontal b := a level(v) b`");
            return None;
        }
        // braces hold several statements; the line, one — read as any statement is, so a set
        // written in place there is a statement of the body beside the relation
        let body = if self.peek() == Some(&Tok::P('{')) {
            let (body, joint) = self.braced_body(next_id)?;
            self.no_open_joint(joint, "a relation word");
            body
        } else {
            let mut body = Vec::new();
            self.chain_or_one(next_id, &mut body)?;
            body
        };
        for st in &body {
            let refused = match &st.kind {
                // where the callout sits and how it looks are the statement's that writes the word
                StmtKind::Relation(r) if r.place.is_some() || !r.class.is_empty() => Some(
                    "a relation word's body states the relation alone: a placement or a class \
                     is written where the word is used",
                ),
                // and an energy over an operand, which is a statement of the drawing's (#121),
                // and an equation of integrals (§6.25)
                StmtKind::Relation(_) | StmtKind::Decl(_) | StmtKind::Minimize(_) => None,
                StmtKind::Measured(m) if m.integrates() => None,
                // and what a word makes of solids (#183 F5): repetitions, the sets and solids it
                // makes and what they do to a body
                StmtKind::Block(_) | StmtKind::Instance(_) | StmtKind::Set(_)
                | StmtKind::Faces(_) | StmtKind::SolidRel(_) => None,
                _ => Some(
                    "a relation word's body states relations, and declares the geometry they \
                     need",
                ),
            };
            if let Some(m) = refused {
                self.errs.push(crate::syntax::SynErr { span: st.span, message: m.to_string() });
                return None;
            }
        }
        if body.is_empty() {
            self.fail("a relation word says what it stands for: `a horizontal b := a level(v) b`");
            return None;
        }
        Some(WordDef {
            word,
            fixity,
            operands,
            types,
            params,
            body,
            span: Span::new(lo, self.prev_hi()),
            module: None,
        })
    }

    /// **A word the language does not have, standing before one operand** — `flat l`, `flat(d:
    /// 2) l` — which a file may define (§9.9).  Asked where a statement starts, ahead of the
    /// call it would otherwise be read as: a component call has nothing after its parentheses
    /// but a trailing clause, and this has its operand.
    pub(super) fn defined_prefix_ahead(&self) -> bool {
        let Some(w) = self.word_at(self.i) else { return false };
        if is_operator(w) || reserved_word(w) {
            return false;
        }
        // before an element declared there it stands in a chain, a link's (`chain_starts`)
        if words::leads(&self.t, self.i, &self.words) {
            return false;
        }
        let j = past_args(&self.t, self.i);
        if self.word_at(j).is_some_and(|w| MODIFIERS.contains(&w)) {
            return false;
        }
        let set = words::faces_at(&self.t, j).and_then(|_| words::matching(&self.t, j));
        let Some(end) = set.map(|c| c + 1).or_else(|| self.past_ref(j)) else { return false };
        match self.t.get(end).map(|(t, _)| t) {
            None | Some(Tok::Nl) | Some(Tok::P('}')) => true,
            Some(Tok::Ident(w)) => w == "class" || w == "at" || w == "hint",
            _ => false,
        }
    }

    /// **A definition whose value is a defined word's use** (§9.9, [0.149]): `rim := b0.c0
    /// round(r: 3mm) b0.far`, or the prefix form `rim := round(r: 1mm) dish.pocket` — an operand,
    /// a word that is neither an operator of the language nor one its grammar keeps, its
    /// parentheses, and an operand that ends the statement.  Asked after the definitions that
    /// read a word past a reference (`at`, `in`, `mapped`), ahead of the instance it would
    /// otherwise be read as.
    pub(super) fn named_relation_ahead(&self) -> bool {
        if self.defined_prefix_ahead() {
            return true;
        }
        // two words before the link they state something of, `l := hz ten line`
        if words::leads(&self.t, self.i, &self.words) {
            return false;
        }
        let Some(j) = self.past_ref(self.i) else { return false };
        let Some(w) = self.word_at(j) else { return false };
        if is_operator(w) || reserved_word(w) {
            return false;
        }
        let Some(end) = self.past_ref(past_args(&self.t, j)) else { return false };
        match self.t.get(end).map(|(t, _)| t) {
            None | Some(Tok::Nl) | Some(Tok::P('}')) => true,
            Some(Tok::Ident(w)) => w == "class" || w == "at" || w == "hint",
            _ => false,
        }
    }

    /// A defined word's parentheses (§9.9): its parameters given by label, each value kept as the
    /// text it was written as, since whether it is a number or a selector word is the
    /// definition's to say.  An unlabelled item is kept to be refused where the word is
    /// expanded (§4.1, E004).
    pub(super) fn word_args(&mut self) -> Option<Vec<OpArg>> {
        let mut out = Vec::new();
        while !self.eat_p(')') {
            let label = match (self.peek().cloned(), self.t.get(self.i + 1).map(|(t, _)| t)) {
                (Some(Tok::Ident(n)), Some(Tok::P(':'))) => {
                    let name = Name { text: n, span: self.here() };
                    self.i += 2;
                    Some(name)
                }
                _ => None,
            };
            let (_, text, span) = self.value_text()?;
            out.push(match label {
                Some(name) => OpArg::Named(name, Arg::Dim { text, span }),
                None => OpArg::Dim(text, span),
            });
            if !self.eat_p(',') && self.peek() != Some(&Tok::P(')')) {
                self.fail("expected `,` or `)`");
                return None;
            }
        }
        Some(out)
    }
}
