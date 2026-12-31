//! **What a call in a valued frame's block is handed** (#1866).  A definition's body reads its
//! formals and the standard datums of where it stands, and nothing else; so an instance called in
//! the block stands where the frames' values put it exactly where every plane it is handed is
//! handed as they carry it, and its `std` is the world as they carry it (`Walk::reads_world`).
//! `flatten::valued` mints the twins and reads the calls through them; which references are to
//! planes that stand at rest is settled here, from what the body writes:
//!
//! * a plane — a standard one, one the document or the body makes, a formal's, a member of an
//!   instance — or a direction or the origin of one, `std.z` being `std.top.normal`; by position,
//!   by label, or in a group, which is then handed written in place, its planes carried;
//! * not a point, a line or a solid drawn outside the block, which is read where it stands, as a
//!   declaration of the block reads it; nor what is drawn in the block, which is carried already;
//! * and a plane made of what is carried — an instance's in the block, or one over lines drawn
//!   there — is carried with it, and read through no twin (`Walk::carried_by`).
use super::bindings::formals_of;
use super::resolve::{self, Lazy};
use super::valued::{segments, Valued};
use super::*;
use crate::model::EntKind;
use crate::syntax::{InstArg, InstVal, Instance};

/// Where a statement of a valued frame's block stands: the statements around it, its own level
/// first, what frames the body gives a value, and the body's scope.
pub(super) struct Around<'b> {
    pub(super) levels: &'b [&'b [Stmt]],
    pub(super) v: &'b Valued,
    pub(super) scope: &'b Scope,
}

impl<'b> Around<'b> {
    /// The statement that makes `name`, the nearest.
    fn made(&self, name: &str) -> Option<&'b Stmt> {
        self.levels.iter().find_map(|l| {
            l.iter().find(|st| st.kind.bound_name().is_some_and(|n| n.text == name))
        })
    }

    /// The members of the group `r` names, where the body defines it.
    fn fields(&self, r: &Ref) -> Option<&'b [InstArg]> {
        let StmtKind::Group(g) = &self.made(&r.root.text)?.kind else { return None };
        let mut fields = g.fields.as_slice();
        for s in &r.path {
            match member(fields, s)? {
                InstVal::Group(inner) => fields = inner,
                _ => return None,
            }
        }
        Some(fields)
    }
}

/// The member of a group's `fields` a segment names.
fn member<'f>(fields: &'f [InstArg], s: &Seg) -> Option<&'f InstVal> {
    let Seg::Field(n) = s else { return None };
    fields.iter().find(|f| f.label.as_ref().is_some_and(|l| l.text == n.text)).map(|f| &f.value)
}

/// Every reference in what a formal is given, through the groups the body defines.
fn refs_in<'r>(value: &'r InstVal, at: &Around<'r>, out: &mut Vec<&'r Ref>, deep: usize) {
    let fields = match value {
        InstVal::Group(fields) => fields.as_slice(),
        InstVal::Ref(r) => match at.fields(r).filter(|_| deep < MAX_DEPTH) {
            Some(fields) => fields,
            None => return out.push(r),
        },
        InstVal::Expr(_) | InstVal::Hint(..) => return,
    };
    fields.iter().for_each(|f| refs_in(&f.value, at, out, deep + 1));
}

/// What a reference handed to a call names.
enum Place {
    /// A plane, by this many of its segments, and what is read past it.
    Plane(usize),
    /// Nothing at rest that a value carries.
    Other,
    /// Nothing the walk can tell yet.
    Untold,
}

/// What is done with each reference handed that is to a plane, by how many of its segments.
type Read<'f> = dyn FnMut(&mut Ref, usize) + 'f;

impl<'a> Walk<'a> {
    /// Whether an instance's body reads the standard datums and stands in no frame of its own the
    /// values leave where the drawing has it: its `std` is the world as they carry it.
    pub(super) fn reads_world(&self, st: &Stmt, at: &Around) -> bool {
        let StmtKind::Instance(i) = &st.kind else { return false };
        !at.v.rides(st) && self.definition(i, at.scope.module)
            .is_some_and(|c| self.reads_datums(c, &mut Vec::new()))
    }

    fn definition(&self, i: &Instance, module: Option<usize>) -> Option<&'a Component> {
        let k = self.prog.resolve_component(&i.component.text, module).ok()?;
        Some(&self.prog.components[k])
    }

    /// The planes at rest `st`, a call or a plane of the block, is handed: each reference as it is
    /// read, and how many of its segments name the plane.
    pub(super) fn handed_planes(&self, st: &Stmt, at: &Around) -> Vec<(Ref, usize)> {
        let mut out = Vec::new();
        // (what is refused of it is said where it is rewritten)
        let _ = self.hand_on(&mut st.clone(), at, &mut |r, n| out.push((r.clone(), n)));
        out
    }

    /// A ring's centre `r`, where it is a plane's axis or origin at rest: as it is read, and how
    /// many of its segments name the plane.
    pub(super) fn handed_centre(&self, r: &Ref, at: &Around) -> Option<(Ref, usize)> {
        let mut out = None;
        self.hand(&mut r.clone(), None, at, &mut |r, n| out = Some((r.clone(), n)));
        out
    }

    /// Every reference to a plane at rest `st`, a call or a plane of the block, is handed, put as
    /// it is read and given to `read` — or what is wrong of a group whose planes it cannot reach.
    pub(super) fn hand_on(&self, st: &mut Stmt, at: &Around, read: &mut Read)
        -> Result<(), String> {
        let frames = at.v.train(st);
        match &mut st.kind {
            // a plane over what the block draws is carried by it, and so its other axis
            StmtKind::Decl(d) if d.kind == EntKind::Frame && !d.bare && d.carried.is_none() => {
                if self.carried_by(&d.name.key().text, &frames, at) == 0 {
                    return Ok(());
                }
                for r in d.children.iter_mut().flatten().flat_map(|k| k.refs_mut()) {
                    self.hand(r, Some(Ty::Ent(EntKind::Axis)), at, read);
                }
                Ok(())
            }
            StmtKind::Instance(i) => {
                let Some(comp) = self.definition(i, at.scope.module) else { return Ok(()) };
                let formals: Vec<Option<&crate::syntax::Formal>> =
                    formals_of(comp, i).into_iter().map(|(f, _)| f).collect();
                for (f, a) in formals.into_iter().zip(&mut i.args) {
                    let Some(f) = f else { continue };
                    match (&f.ty, &mut a.value) {
                        (Ty::Ent(_) | Ty::Path, InstVal::Ref(r)) => {
                            self.hand(r, Some(f.ty), at, read);
                        }
                        (Ty::Group, v) => {
                            match &*v {
                                InstVal::Ref(r) if at.fields(r).is_none() => {
                                    self.whole_group(r, comp, &f.name.text, &frames, at)?;
                                }
                                _ => self.hand_value(v, at, read, 0)?,
                            }
                        }
                        _ => {}
                    }
                }
                Ok(())
            }
            // a mate, or a dimension, of what a call of the block makes: the datums it names are
            // the block's, carried as the instance is
            StmtKind::Relation(r) => {
                let Some(w) = r.form.written_mut() else { return Ok(()) };
                let mut refs = super::words::refs_mut(w);
                let called = |r: &Ref| at.made(&r.root.text).is_some_and(|st| {
                    matches!(st.kind, StmtKind::Instance(_)) && at.v.train(st) == frames
                });
                if refs.iter().any(|r| called(r)) {
                    for r in &mut refs {
                        self.hand(r, None, at, read);
                    }
                }
                Ok(())
            }
            _ => Ok(()),
        }
    }

    /// A group's member, or what a group formal is given: a group the body defines is written in
    /// place where a plane of it is carried.
    fn hand_value(&self, value: &mut InstVal, at: &Around, read: &mut Read, deep: usize)
        -> Result<(), String> {
        match value {
            InstVal::Group(fields) => {
                fields.iter_mut()
                    .try_for_each(|f| self.hand_value(&mut f.value, at, read, deep + 1))
            }
            InstVal::Ref(r) => {
                if let Some(fields) = at.fields(r) {
                    // (a group in itself is refused where it is defined)
                    if deep >= MAX_DEPTH {
                        return Ok(());
                    }
                    let mut group = InstVal::Group(fields.to_vec());
                    let mut any = false;
                    self.hand_value(&mut group, at, &mut |r, n| {
                        any = true;
                        read(r, n)
                    }, deep + 1)?;
                    if any {
                        *value = group;
                    }
                    return Ok(());
                }
                match self.hand(r, None, at, read) {
                    Place::Untold => match self.plane_in(r, at, deep) {
                        Some(p) => Err(format!("is handed `{}` in a group, which may be a plane \
                            where it is drawn: a value carries the planes a call is handed, so \
                            hand it by a formal of its own", ref_text(&p))),
                        None => Ok(()),
                    },
                    _ => Ok(()),
                }
            }
            InstVal::Expr(_) | InstVal::Hint(..) => Ok(()),
        }
    }

    /// `r`, handed to a formal of type `ty`, given to `read` as it is read where it is a plane's.
    fn hand(&self, r: &mut Ref, ty: Option<Ty>, at: &Around, read: &mut Read) -> Place {
        let settled = self.settled(r, at);
        let place = match self.place(&settled, at) {
            // what is wanted as a plane is one
            Place::Untold if ty == Some(Ty::Ent(EntKind::Frame)) => {
                Place::Plane(segments(&settled).len())
            }
            place => place,
        };
        if let Place::Plane(n) = place {
            *r = settled;
            read(r, n);
        }
        place
    }

    /// `r` through the groups the body defines and with an axis of the world, or its origin, read
    /// as a standard plane's.
    fn settled(&self, r: &Ref, at: &Around) -> Ref {
        let mut out = r.clone();
        for _ in 0..MAX_DEPTH {
            let made = at.made(&out.root.text).map(|st| &st.kind);
            let Some(StmtKind::Group(g)) = made else { break };
            let (mut fields, mut named) = (g.fields.as_slice(), None);
            for (k, s) in out.path.iter().enumerate() {
                match member(fields, s) {
                    Some(InstVal::Group(inner)) => fields = inner,
                    Some(InstVal::Ref(to)) => {
                        named = Some((to.clone(), k + 1));
                        break;
                    }
                    _ => break,
                }
            }
            let Some((to, k)) = named else { break };
            let past = out.path.split_off(k);
            out = to;
            out.path.extend(past);
        }
        if let (true, Some(Seg::Field(d))) = (self.standard_at(&out, at), out.path.first()) {
            let of = match d.text.as_str() {
                "x" => "std.top.u",
                "y" => "std.top.v",
                "z" => "std.top.normal",
                "back" => "std.up.v",
                "origin" => "std.top.origin",
                _ => "",
            };
            if !of.is_empty() {
                let past = out.path.split_off(1);
                out = Ref::dotted(of, out.root.span);
                out.path.extend(past);
            }
        }
        // said, and its twin named, at the reference written
        out.span = r.span;
        out.root.span = r.root.span;
        out
    }

    /// Whether `r` names a standard datum as the body reads it.
    fn standard_at(&self, r: &Ref, at: &Around) -> bool {
        r.root.text == "std" && at.made("std").is_none()
            && self.standard.files.contains(&at.scope.module)
            && matches!(r.path.first(), Some(Seg::Field(d))
                if self.names.contains(&format!("std.{}", d.text)))
    }

    /// What `r`, settled, names.
    fn place(&self, r: &Ref, at: &Around) -> Place {
        let segs = segments(r);
        if self.standard_at(r, at) {
            // every datum but the axes and the origin, which are read as a plane's
            return Place::Plane(2);
        }
        if let Some(st) = at.made(&segs[0]) {
            return match &st.kind {
                StmtKind::Decl(d) if d.kind == EntKind::Frame && !d.bare => Place::Plane(1),
                StmtKind::Instance(i) => self.definition(i, at.scope.module)
                    .and_then(|c| self.member_plane(c, &segs[1..], 0))
                    .map_or(Place::Other, |n| Place::Plane(1 + n)),
                _ => Place::Other,
            };
        }
        // a formal of the definition whose body this is
        let comp = self.instantiating.last().filter(|_| at.scope.closed);
        if let Some(f) = comp.and_then(|(c, _)| c.formals.iter().find(|f| f.name.text == segs[0])) {
            match f.ty {
                Ty::Ent(EntKind::Frame) => return Place::Plane(1),
                Ty::Group => {}
                _ => return Place::Other,
            }
        }
        // a member of a group handed in, or a name of another file
        if at.scope.vals.contains_key(&ref_text(r)) {
            return Place::Other;
        }
        let alias = Lazy::new(self);
        match self.look(&alias).raw(r, at.scope) {
            Some((abs, rest)) => match self.part_kind(&abs, &[]) {
                Some(EntKind::Frame) => Place::Plane(segs.len().saturating_sub(rest.len()).max(1)),
                Some(_) => Place::Other,
                None => Place::Untold,
            },
            None => Place::Untold,
        }
    }

    /// How many of the segments `rest` past an instance of `comp` name a plane its body makes or
    /// is handed.
    fn member_plane(&self, comp: &'a Component, rest: &[String], deep: usize) -> Option<usize> {
        let name = rest.first().filter(|_| deep < MAX_DEPTH)?;
        let formal = comp.formals.iter().find(|f| f.name.text == *name);
        if formal.is_some_and(|f| f.ty == Ty::Ent(EntKind::Frame)) {
            return Some(1);
        }
        let made = comp.body.iter()
            .find(|st| st.kind.bound_name().is_some_and(|n| n.text == *name))?;
        match &made.kind {
            StmtKind::Decl(d) if d.kind == EntKind::Frame => Some(1),
            StmtKind::Instance(i) => self.definition(i, comp.module)
                .and_then(|c| self.member_plane(c, &rest[1..], deep + 1)).map(|n| 1 + n),
            _ => None,
        }
    }

    /// A group handed whole that the body does not define — a formal's, or an instance's names —
    /// to formal `formal` of `comp`: refused where `comp` reads a plane of it, which would be read
    /// where it is drawn.
    fn whole_group(&self, r: &Ref, comp: &'a Component, formal: &str, frames: &[Vec<String>],
                   at: &Around) -> Result<(), String> {
        if self.carried_by(&r.root.text, frames, at) == frames.len() {
            return Ok(());
        }
        // what `comp` reads of it, or all of it where it hands the group on whole
        let mut read: Vec<Ref> = Vec::new();
        for st in &comp.body {
            self.paths_all(st, &mut |parts| if parts[0] == formal {
                let mut m = r.clone();
                m.path.extend(parts[1..].iter()
                    .map(|p| Seg::Field(Name { text: p.clone(), span: r.span })));
                read.push(m);
            });
        }
        match read.iter().find_map(|m| self.plane_in(m, at, 0)) {
            Some(p) => Err(format!("is handed `{}` whole, whose `{1}` is a plane where it is \
                drawn: a value carries the planes a call is handed, so hand it in a group written \
                here, `{{…: {1}}}`", ref_text(r), ref_text(&p))),
            None => Ok(()),
        }
    }

    /// The first plane at rest `r` names, or a member of the group it names does — or what may be
    /// one, where the walk cannot tell.
    fn plane_in(&self, r: &Ref, at: &Around, deep: usize) -> Option<Ref> {
        match self.place(&self.settled(r, at), at) {
            Place::Plane(_) => Some(r.clone()),
            Place::Other => None,
            Place::Untold => {
                let members = self.members_of(r, at);
                if members.is_empty() || deep >= MAX_DEPTH {
                    return Some(r.clone());
                }
                members.into_iter().find_map(|n| {
                    let mut m = r.clone();
                    m.path.push(Seg::Field(Name { text: n, span: r.span }));
                    self.plane_in(&m, at, deep + 1)
                })
            }
        }
    }

    /// The names under the group or instance `r` made so far, or that its definition makes.
    fn members_of(&self, r: &Ref, at: &Around) -> Vec<String> {
        if let Some(StmtKind::Instance(i)) = at.made(&r.root.text).map(|st| &st.kind) {
            let comp = self.definition(i, at.scope.module);
            return comp.into_iter().flat_map(|c| &c.body)
                .filter_map(|st| Some(st.kind.bound_name()?.text.clone())).collect();
        }
        let alias = Lazy::new(self);
        let Some((abs, rest)) = self.look(&alias).raw(r, at.scope) else { return Vec::new() };
        let under = format!("{}.", resolve::dotted(abs, rest));
        self.aliases.iter().filter_map(|(k, ..)| {
            Some(k.strip_prefix(&under)?.split('.').next()?.to_string())
        }).collect()
    }

    /// **How many of `frames`, a train of valued frames, carry what `name` makes already**: all of
    /// those whose blocks it is made in, where it is made of what they carry — an instance handed
    /// a plane or anything else carried, or reading the datums, a plane over what the block draws —
    /// and none otherwise.  A plane of it is read through the rest.
    pub(super) fn carried_by(&self, name: &str, frames: &[Vec<String>], at: &Around) -> usize {
        self.carried_deep(name, frames, at, 0)
    }

    fn carried_deep(&self, name: &str, frames: &[Vec<String>], at: &Around, deep: usize) -> usize {
        let Some(st) = at.made(name).filter(|_| deep < MAX_DEPTH) else { return 0 };
        let train = at.v.train(st);
        let shared = train.iter().zip(frames).take_while(|(a, b)| a == b).count();
        if shared == 0 || shared < train.len().min(frames.len()) {
            return 0;
        }
        let of = |r: &Ref| self.carried_deep(&self.settled(r, at).root.text, frames, at, deep + 1);
        match &st.kind {
            StmtKind::Decl(d) if d.kind == EntKind::Frame => {
                let kids = d.children.iter().flatten().flat_map(|k| k.refs()).map(of);
                kids.chain(d.carried.iter().map(|c| of(&c.source))).max().unwrap_or(0).min(shared)
            }
            StmtKind::Decl(_) | StmtKind::Chain(_) => shared,
            StmtKind::Instance(i) => {
                let Some(comp) = self.definition(i, at.scope.module) else { return 0 };
                let geometric = |ty: Ty| matches!(ty, Ty::Ent(_) | Ty::Path | Ty::Group);
                let mut handed = Vec::new();
                for (f, a) in formals_of(comp, i) {
                    if f.is_some_and(|f| geometric(f.ty)) {
                        refs_in(&a.value, at, &mut handed, 0);
                    }
                }
                let carried = self.reads_world(st, at) || handed.iter().any(|r| {
                    of(r) > 0 || matches!(self.place(&self.settled(r, at), at), Place::Plane(_))
                });
                let drawn = i.membership.path().any(|r| !at.v.frames.contains(&segments(r)));
                if carried || handed.is_empty() && drawn { shared } else { 0 }
            }
            _ => 0,
        }
    }
}
