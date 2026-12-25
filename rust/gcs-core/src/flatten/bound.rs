//! What a closed instance is a function of (#566): its definition, its arguments and the datum of
//! its frame its body is drawn in — a key a solid it makes carries into the sketch, where solids
//! of one key are one evaluation placed by each one's frame (`model::Binding`).

use super::*;

/// A closed instance's binding: the key every instance of the same definition given the same
/// numbers and drawn in the same datum of its frame shares, the part — that key less the numbers
/// — and the frame it stands in (absolute, `None` for the world).
#[derive(Clone, Debug, PartialEq)]
pub struct Bound {
    pub key: String,
    pub part: String,
    pub frame: Option<String>,
}

impl<'a> Walk<'a> {
    /// Each drawn instance's binding, where it is closed: a definition (not a family of sets)
    /// whose formals are numbers, or groups carrying numbers alone, each given a constant, and
    /// whose call stands in a frame drawn in that frame or one of its datums.  Every other
    /// instance is its own binding, and evaluated as today.
    pub(super) fn bind_closed(&mut self, alias: &BTreeMap<String, String>) {
        // where each body is read: its own scope, whether or not it emits a statement of its own
        // (one of nothing but calls emits none, and was left unbound, its `mirrored` unread) —
        // and a body this pass did not walk (the datums' pass after the document's) keeps what
        // the pass that walked it decided
        let bodies = std::mem::take(&mut self.bodies);
        let look = self.look(alias);
        let bound: Vec<(usize, Option<Bound>)> = self.instances.iter().enumerate()
            .filter_map(|(n, info)| {
                let sc = bodies.get(&info.prefix)?;
                Some((n, self.closed(info, alias).then(|| bound(&look, info, sc)).flatten()))
            })
            .collect();
        let mut open = Vec::new();
        for (n, b) in bound {
            let info = &mut self.instances[n];
            info.binding = b;
            // a mirrored instance is a closed one reflected (#578)
            if let (None, Some(m)) = (&info.binding, &info.mirror) {
                let name = info.prefix.trim_end_matches('.').to_string();
                let plane = ["side", "front", "top"][m.axis as usize];
                open.push((m.given.unwrap_or(m.span), name, plane));
            }
        }
        for (span, name, plane) in open {
            self.once(Code::E112, span, format!("`{name}` is mirrored, and a mirrored instance is \
                a closed one: its formals numbers, or groups of numbers, each given a constant, \
                and its call drawn in its frame or one of its datums — what it is given would, \
                reflected, no longer touch its body.  Name the instance and mirror what it drew: \
                `drawn := C(…)`, then `{name} := drawn mirrored({plane})`"));
        }
    }

    /// Whether `info`'s definition is a function of numbers alone, each given a constant.
    fn closed(&self, info: &InstanceInfo, alias: &BTreeMap<String, String>) -> bool {
        let comp = &self.prog.components[info.comp];
        let carries = |formal: &str| {
            let key = format!("{}{formal}", info.prefix);
            let mut under = table::prefixed(alias, &key);
            under.any(|(k, _)| resolve::under_member(k, &key))
        };
        info.drawn && !info.path.is_empty() && comp.set.is_none()
            && info.values.values().all(|v| v.free.is_none())
            && comp.formals.iter().all(|f| match f.ty {
                Ty::Ent(_) | Ty::Path | Ty::Set => false,
                Ty::Group => !carries(&f.name.text),
                _ => true,
            })
    }
}

/// Closed instance `info`'s binding, its body read at `sc`: `None` where its call is drawn in a
/// plane its frame does not make.
fn bound(look: &Lookup<'_>, info: &InstanceInfo, sc: &Scope) -> Option<Bound> {
    use std::fmt::Write;
    let stands = sc.stands.as_deref()?;
    let frame = look.stood_in(stands, sc);
    let part = format!("{}\u{1f}{}", info.comp, drawn_in(look, stands, sc, frame.as_deref())?);
    let mut key = part.clone();
    for (name, v) in &info.values {
        let _ = write!(key, "\u{1f}{name}={:016x}", v.c.to_bits());
    }
    Some(Bound { key, part, frame })
}

/// What the body standing at `stands` is drawn in, as a datum of `frame`: `page` where no `in`
/// stands around it, `frame` for the frame itself, and a datum's path for one of its planes or a
/// field past one (`origin.plane`) — `None` for any other plane, which the body would read beside
/// its frame.
fn drawn_in(look: &Lookup<'_>, stands: &[InPlane], sc: &Scope, frame: Option<&str>)
    -> Option<String> {
    let Some(ip) = stands.last() else { return Some("page".into()) };
    let at = Scope { stands: None, ..Scope::written_at(ip, sc) };
    let (abs, rest) = look.raw(&ip.plane, &at)?;
    if rest.is_empty() && Some(abs.as_str()) == frame {
        return Some("frame".into());
    }
    let made = frame.map_or_else(|| "std.".to_string(), keys::frame_datums);
    abs.strip_prefix(made.as_str()).map(|datum| resolve::dotted(datum.to_string(), rest))
}
