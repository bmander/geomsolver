//! Relocatable module definitions. The caller supplies the source base and first
//! statement index, then resolves imports in the current dependency graph.
use super::*;
use crate::archive::{Reader, Wire};

impl Wire for StmtId {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> { self.0.put(out) }
    fn get(r: &mut Reader<'_>) -> Option<Self> {
        Some(Self(r.read::<u32>()?.checked_add(r.first_stmt)?))
    }
    crate::whole!();
}

impl Wire for Name {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> {
        self.text.put(out)?;
        self.span.put(out)
    }
    fn get(r: &mut Reader<'_>) -> Option<Self> {
        let mut text = r.read::<String>()?;
        let span = r.read()?;
        // Anonymous names minted by the parser use their offset for uniqueness.
        if r.source_base != 0 && text.starts_with('#') {
            for prefix in ["#a", "#i", "#map", "#s", "#c"] {
                if let Some(n) = text.strip_prefix(prefix).and_then(|s| s.parse::<u32>().ok()) {
                    text = format!("{prefix}{}", n.checked_add(r.source_base)?);
                    break;
                }
            }
        }
        Some(Self { text, span })
    }
    crate::whole!();
}

// Module indices are assigned when the linker consumes the definitions.
crate::record!(Program { text, components, in_blocks, frames, preview, uses, words, interfaces, unsettled, next_stmt;
    modules, written, homes });
crate::record!(CurveSpec { target, swept, domain, second, ends, of });
crate::record!(CurveOf { instance, point });
crate::choice!(CurveTarget { Drawn(a0), Anon(a0, a1) });
crate::record!(Component { name, formals, body, span, module, set, symmetric, number, gives });
crate::record!(SetLit { bound, body, span });
crate::record!(SetDecl { name, lit });
crate::record!(FaceSet { name, bound, of, conds, span });
crate::record!(Along { point, toward, key, made });
crate::record!(Used { key, set, unnamed, point, beside });
crate::choice!(AlongBy { Line(a0), Chart(a0) });
crate::record!(WordDef { word, fixity, operands, types, params, body, span, module });
crate::record!(Worded { word, ops, args, sets, through, laid, span });
crate::record!(Formal { name, ty, span, interface, within, default, frame });
crate::record!(Interface { name, members, span, module });
crate::choice!(Ty { Int, Scalar, Length, Angle, Quantity(a0), Side, Group, Set, Path, Ent(a0) });
crate::record!(Stmt { id, kind, span, chained });
crate::choice!(Chained { No, Link, InPlace(a0), Prefix, Joint, Infix, Stuck, Member { of, fall, out_of },
    Close });
crate::choice!(Fall { Joint, Infix, Stuck, Close });
crate::choice!(StmtKind { Decl(a0), Chain(a0), Relation(a0), Branch(a0), Instance(a0), Param(a0), Group(a0),
    Block(a0), SolidRel(a0), ClaimOver(a0), Unit(a0), Set(a0), Minimize(a0), Least(a0),
    Measured(a0), Scenario(a0), Beam(a0), ValueClaim(a0), Faces(a0) });
crate::record!(NamedChain { annotations, name, links, closed });
crate::record!(Minimize { curve, maximize, terms, span });
crate::record!(Integral { coef, point, tangent, curvature, body, body_span, span });
crate::record!(ClaimOver { claimed, formal, from, to, declared, body, measured, span });
crate::record!(ValueClaim { text, span });
crate::record!(SolidRel { word, what, body, span });
crate::record!(Instance { annotations, name, component, args, span, membership, class, mirror });
crate::record!(Mirrored { plane, span });
crate::record!(InstArg { label, value, span });
crate::choice!(InstVal { Ref(a0), Expr(a0), Group(a0), Hint(a0, a1) });
crate::record!(ParamDecl { name, text, span, input });
crate::record!(Input { ty, seed, over });
crate::record!(Over { from, to, span });
crate::record!(GroupDecl { name, fields, material });
crate::record!(Block { kind, count, head, over, items, binder, body, joint, about, index_reads, span, image
    });
crate::record!(Items { var, list });
crate::record!(FaceImage { name, word, args, plane });
crate::record!(EdgesOf { var, chain, zip });
crate::record!(OpenJoint { stmts, words, last, first, named, span, round });
crate::choice!(OpenNamed { Neither, First, Last });
crate::record!(OpenSide { stmt, kind, slot, boundary });
crate::choice!(BlockKind { Repeat, Cycle, Ring, When });
crate::choice!(Named { Written, Copy, No });
crate::choice!(DeclName { Written(a0), Copy(a0), Key(a0) });
crate::record!(Weight { value, text, span });
// The insertion point for a chain link's closing parenthesis is the only
// source position represented as a bare usize instead of a Span.
macro_rules! declaration {
    ($($field:ident),*) => {
        impl Wire for Decl {
            fn put(&self, out: &mut Vec<u8>) -> Option<()> {
                $(self.$field.put(out)?;)*
                self.mint_close.put(out)
            }
            fn get(r: &mut Reader<'_>) -> Option<Self> {
                Some(Self {
                    $($field: r.read()?,)*
                    mint_close: match r.read::<Option<usize>>()? {
                        Some(at) => Some(at.checked_add(r.source_base as usize)?),
                        None => None,
                    },
                })
            }
            fn each(&mut self, f: &mut dyn FnMut(&mut dyn std::any::Any)) where Self: 'static {
                f(self);
                $(self.$field.each(f);)*
            }
        }
    };
}
declaration!(annotations, kind, name, children, seed, seed_text, seed_spans, hint_span, knots,
    weights, curve, computed, class, class_span, seed_at, seed_names, sweep, seen_from, angular_span,
    membership, list_span, close, through, normal, sense, bare, carried, material, round, rounded);
crate::record!(Round { from, to, corner });
crate::record!(CarriedFrame { source, word, args });
crate::record!(Through { chain, start, end });
crate::record!(Membership { plane, also, rides, stands, span, from });
crate::choice!(Source { Written, Block, Instance });
crate::record!(InBlock { plane, header, close, declares });
crate::record!(AngularSpan { from, to, over, side, ease });
crate::record!(RunsOver { name, declared });
crate::record!(EaseSpec { about, along, profile, lengthwise });
crate::choice!(Sweep { Placed { motion, at, along }, Swept { motion, from, to, over },
    Rolled { motion }, Prism {
    from, to, draft }, Depth { depth, draft }, Through, Revolve { axis, from, to }, Body, Region { probe },
    Family(a0), Given(a0), Mirrored { axis } });
crate::record!(FamilySpec { instance, face, swept, domain, held, legs });
crate::choice!(Sense { Ccw, Cw });
crate::choice!(Kid { Ref(a0), Hint(a0), Face { decl, span }, Trim { curve, from, to, span } });
crate::choice!(Normal { Axis(a0), Seed(a0) });
crate::record!(KidSeed { v, text, spans, span, axis, dir });
crate::record!(DirRef { what, about, turn });
crate::record!(AtRef { what, bearing, toward, along, by, turn, x, y, z });
crate::record!(Relation { form, place, place_span, claim, witness, class, class_span, word, along, used, space,
    over, initially, within, name });
crate::record!(Stretch { formal, from, to, span });
crate::choice!(RelationForm { Written(a0), Canonical { kind, args, bound } });
crate::choice!(Arg { Ref(a0), Num(a0), Int(a0), Bool(a0), Word(a0), Dim { text, span }, Seed { value, pinned, dim,
    whose }, SeedExpr { text, pinned, span }, Tie { name, seed, m, c, span } });
crate::record!(Ref { root, path, span });
crate::choice!(Seg { Field(a0), Index(a0), Member(a0), Faces(a0, a1), Opposite });
crate::choice!(Member { Ends, Surface, Body, Smooth, Reach });
crate::record!(Branch { key, value });
crate::choice!(Lowered { No, Set, Side, Like, Every });
crate::record!(Measurement { measure, args, at, along, span });
crate::record!(Use { name, span, names });
crate::record!(Item { kind, span });
crate::record!(BeamDecl { name, lines, section, material });
crate::record!(Scenario { name, extends, items, span });
crate::choice!(ItemKind { Support { hold, at, along }, Load { kind, at, value }, Requirement(a0), Reading {
    plane, of } });
crate::choice!(LoadText { Vector(a0), Along { magnitude, along }, Scalar(a0) });
crate::record!(RequirementText { claim, output, of, along, count, compare, value });
crate::choice!(OpArg { Named(a0, a1), Ent(a0), Slot { key, arg }, Vector { key, parts, span }, Dim(a0, a1),
    Bound { cmp, span, hi, grow }, Within { key, cmp, lo, hi }, Over { key, ends }, Some { var, domain, by },
    Through(a0) });
crate::choice!(Binds { Set, Every, Some });
crate::record!(Written { word, fixity, ops, args, span, rates, lowered });
crate::record!(RateOf { op, over, slot });
crate::record!(Measured { lhs, cmp, rhs, span, claim, head, through });
crate::choice!(Measuring { Number { text, span }, Measure(a0), Neg(a0), Bin(a0, a1, a2), Call(a0, a1),
    Integral(a0), Density(a0, a1) });
crate::record!(Integration { body, var, over, span });

// Only the linker can manufacture a given body. An unlinked program cannot
// contain one, and must never silently lose one by writing its syntax.
impl Wire for crate::syntax::GivenAt {
    fn put(&self, _: &mut Vec<u8>) -> Option<()> { None }
    fn get(_: &mut Reader<'_>) -> Option<Self> { None }
    crate::whole!();
}
