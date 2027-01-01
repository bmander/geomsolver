//! **Hidden keys**: the names the flattener makes that the source cannot write, each spelled
//! here once.  A `#` is no character of a written name, so a key with one never meets a name the
//! source declares; what follows it says what made it.  Prefixes end in `.`, so what an
//! application or a copy makes is named under them (`{prefix}#{stmt}.0.p`).
//!
//! The bound variables an application binds to what its use wrote — the line a tangency runs
//! along, a reach's point and set, a word's operands — are names of the same kind, read under
//! the application's prefix (`apply::local`).

use crate::syntax::Member;

/// The line a tangency's contact runs along, bound to the use's line (`l tangent S`), or to the
/// line an inherited derivative runs along.
pub(super) const LINE: &str = "#line";

/// The point of an inherited derivative, bound to the use's (`Scope::twin`, `Relation::along`).
pub(super) const ALONG_POINT: &str = "#along.p";

/// A reach's point, `p` of `p distance(d, side: outside) S`.
pub(super) const POINT: &str = "#p";

/// A reach's set, `S` of `p distance(d, side: outside) S`.
pub(super) const SET: &str = "#set";

/// The number a set's side is grown by, given to the application (`Application::give`).
pub(super) const GROW: &str = "#grow";

/// What the number a set's side is grown by was after the `k`th of the offsets before it.
pub(super) fn through(k: usize) -> String {
    format!("{GROW}{k}")
}

/// The signed distance a reach's point stands from its foot, given to the application.
pub(super) const REACH: &str = "#reach";

/// The `n`th control point of a spline, a field no source can write (`control_of`).
pub(crate) fn control(n: usize) -> String {
    format!("#ctrl{n}")
}

/// Which control point a field `control` names is.
pub(crate) fn control_of(field: &str) -> Option<usize> {
    field.strip_prefix("#ctrl")?.parse().ok()
}

/// The plane a face's edges are drawn in, after the face's name: `f0#plane`.
pub(super) const PLANE: &str = "#plane";

/// A word's `i`th operand as its use wrote it, read by the relations the application made.
pub(super) fn word_operand(i: usize) -> String {
    format!("#word.{i}")
}

/// Whether `name` is such an operand's, by its absolute name.
pub(super) fn names_operand(name: &str) -> bool {
    name.contains("#word.")
}

/// The point a set's use puts on it, read by the relations its application made.
pub(super) const ON_SET: &str = "#on";

/// One of a plane's own axes (`u`, `v`) a plane's tangency is differentiated along.
pub(super) fn plane_axis(axis: &str) -> String {
    format!("#{axis}")
}

/// The prefix of the `n`th application one use makes, `{where the use stands}#{statement}.u{n}.`:
/// the `u` tells it from a block's copy (`block`), whose number is an index a reader writes
/// (`vocab::public_path`).
pub(super) fn application(prefix: &str, stmt: u32, n: usize) -> String {
    format!("{prefix}#{stmt}.u{n}.")
}

/// How many keys deep a use may stand and its application's prefix still be put after the use's own
/// — deeper than `MAX_DEPTH` nests one; an application past it is numbered from here
/// (`rooted`), above those one use makes.
pub(super) const ROOTED: usize = 4 * super::MAX_DEPTH;

/// Where an application is put whose use stands under `prefix`, more than `ROOTED` keys deep, as in
/// a long chain of sets (#1951): under the outermost `ROOTED` of them, each such application told
/// from the others by a number of its own.  A prefix put after the last one's all the way down is
/// as long as the chain, and the chain's names together that squared.
pub(super) fn rooted(prefix: &str) -> Option<&str> {
    let mut keys = prefix.match_indices('#').map(|(at, _)| at)
        .filter(|&at| at == 0 || prefix[..at].ends_with('.'));
    keys.nth(ROOTED).map(|at| &prefix[..at])
}

/// The prefix of a named use's application (§9.9, [0.149]), `{where the use stands}{label}#{statement}.{n}.`:
/// the label one segment with the statement, which no source name can spell, so a face's route
/// reads it back (`solid::document::route_step`) and two uses of one label stay apart.
pub(super) fn labelled(prefix: &str, label: &str, stmt: u32, n: usize) -> String {
    format!("{prefix}{label}#{stmt}.{n}.")
}

/// The prefix a block's copies are made under, `{where the block stands}#{statement}.` — the
/// copy's index and a `.` after it.
pub(super) fn block(prefix: &str, stmt: u32) -> String {
    format!("{prefix}#{stmt}.")
}

/// The prefix of the `k`th copy of the block `stmt`, past what the block stands under.
pub(crate) fn copy(stmt: u32, k: u32) -> String {
    format!("{}{k}.", block("", stmt))
}

/// The point a measurement's `k`th set is measured from, local to where the statement stands:
/// `#{statement}.m{k}`.
pub(super) fn measured(stmt: u32, k: usize) -> String {
    format!("#{stmt}.m{k}")
}

/// The point of the set a statement is outside of (#737), `#{statement}.c`.
pub(super) fn outside(stmt: u32) -> String {
    format!("#{stmt}.c")
}

/// The prefix the set a statement is outside of is applied under, `{prefix}#{statement}.c.`.
pub(super) fn outside_prefix(prefix: &str, stmt: u32) -> String {
    format!("{prefix}{}.", outside(stmt))
}

/// The prefix the `k`th measured set's incidence is applied under, `{prefix}#{statement}.m{k}.`.
pub(super) fn measured_prefix(prefix: &str, stmt: u32, k: usize) -> String {
    format!("{prefix}{}.", measured(stmt, k))
}

/// The derivative along the `k`th chart two sets touching share, `{prefix}#{statement}.t{k}.`.
pub(super) fn chart(prefix: &str, stmt: u32, k: u8) -> String {
    format!("{prefix}#{stmt}.t{k}.")
}

/// The derivative along a plane's `n`th axis, `{prefix}#{statement}.a{n}.`.
pub(super) fn plane_along(prefix: &str, stmt: u32, n: usize) -> String {
    format!("{prefix}#{stmt}.a{n}.")
}

/// The derivative along the `k`th chart at a reach's foot, under the application's own prefix:
/// `{application}t{k}.`.
pub(super) fn foot_chart(application: &str, k: u8) -> String {
    format!("{application}t{k}.")
}

/// A set's surface, made beside it: `{set}#surface`.
pub(super) fn surface(set: &str) -> String {
    format!("{set}{}", Member::Surface.key())
}

/// A set written in place in another's body, made beside it: `{set}#in{name}`.
pub(super) fn in_place(set: &str, name: &str) -> String {
    format!("{set}#in{name}")
}

/// The set a set's surface is made beside (`surface`), and whether `set` is one: itself where not.
pub(super) fn surface_of(set: &str) -> (&str, bool) {
    match set.strip_suffix(&Member::Surface.key()) {
        Some(of) => (of, true),
        None => (set, false),
    }
}

/// A region solid's probe, or a set's envelope's: `{solid}#probe`.
pub(super) fn probe(solid: &str) -> String {
    format!("{solid}{PROBE}")
}

const PROBE: &str = "#probe";

/// What the `k`th name a solid's set says is known by where the solid stands in another scope
/// than the set (`Walk::said_elsewhere`): `{solid}#name{k}`.
pub(super) fn said_name(solid: &str, k: usize) -> String {
    format!("{solid}#name{k}")
}

/// The line a solid's face turns about, where its set turns it under a frame that turns about
/// that line (`Walk::turning`): `{solid}#turn`.
pub(super) fn turn_line(solid: &str) -> String {
    format!("{solid}#turn")
}

/// Whether `key` is a probe's (`probe`).
pub(crate) fn is_probe(key: &str) -> bool {
    key.ends_with(PROBE)
}

/// The plane a face is drawn in: `{face}#plane`.
pub(super) fn face_plane(face: &str) -> String {
    format!("{face}{PLANE}")
}

/// What one use of a face family's side has of its own, the set and the station it reads (#243).
pub(super) fn use_of(n: usize) -> String {
    format!("_on{n}")
}

/// The face whose surface `set` is, one use's own (`use_of`): `{face}#surface_on{n}`'s `{face}`.
pub(super) fn of_one_use(set: &str) -> Option<&str> {
    let (of, n) = set.rsplit_once("_on")?;
    let own = !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit());
    of.strip_suffix(&Member::Surface.key()).filter(|_| own)
}

/// The station a face family's cap is drawn at, `start` or `end`, after its instance's name.
pub(super) fn station(end: &str) -> String {
    format!("_{end}")
}

/// The station a link's side is carried from as a surface, after the instance's name the family
/// draws on that link (`Walk::swept_side`).
pub(super) fn carried_from(leg: &str) -> String {
    format!("{leg}_side")
}

/// A face of corners' straight run from its corner `k` to the next, as a block walking the face
/// reads it (#243 L8): `{face}#run{k}`.
pub(super) fn run(face: &str, k: usize) -> String {
    format!("{face}#run{k}")
}

/// A face written in place in a solid's statement, by the solid's name: `{solid}#face`.
pub(super) fn written_face(solid: &str) -> String {
    format!("{solid}#face")
}

/// The axis square to a side's edge and along its face's plane: `{face}#{edge}#m`.
pub(super) fn side_axis(face: &str, edge: &str) -> String {
    format!("{face}#{edge}#m")
}

/// A part `k` of what a round side is read off (#162): `{face}#{edge}#round_{k}`.
pub(super) fn round_part(face: &str, edge: &str, k: &str) -> String {
    format!("{face}#{edge}#round_{k}")
}

/// A part `k` of the surface a face family's side is, by the edge that sweeps it (#1576): the point
/// it is traced by (`c`), the surface (`e`), and what places a circle's, the foot and the
/// radius it is out along (`r`, `l`) and those it is turned from (`a`, `m`): `{edge}#swept#{k}`.
pub(super) fn swept_part(edge: &str, k: &str) -> String {
    format!("{edge}#swept#{k}")
}

/// The edge that sweeps the surface `key` names, as its section writes it (`#f0.sec.bc` is
/// `sec.bc`, and so is `#f0_2_side.sec.bc`, a link's): `None` for any other key.
pub(crate) fn swept_edge(key: &str) -> Option<String> {
    let station = |part: &&str| !part.strip_prefix("#f")
        .is_some_and(|n| n.starts_with(|c: char| c.is_ascii_digit()));
    let edge = key.strip_suffix("#swept#e")?;
    Some(edge.split('.').filter(station).collect::<Vec<_>>().join("."))
}

/// The place along the edge such a surface runs over, spelled as a number's text can name it.
pub(super) fn swept_place(edge: &str) -> String {
    format!("{edge}.#swept.t")
}

/// Whether `key` is what a face's set is read by, or its image's — such an axis, the centre of a
/// turn, or a use's place on a curve: the solve's and no part of the drawing, so a mirrored
/// instance's is not reflected with what its body drew (`program::mirrors`).
pub(crate) fn is_of_a_set(key: &str) -> bool {
    let key = key.strip_suffix("#image").unwrap_or(key);
    key.rsplit_once('#').is_some_and(|(_, k)| {
        ["m", "c", "d", "l", "e", "t", "r"].contains(&k.strip_prefix("round_").unwrap_or(k))
    })
}

/// A point of the axis a partial turn's end is through: `{solid}#c`.
pub(super) fn turn_centre(solid: &str) -> String {
    format!("{solid}#c")
}

/// A given body `path` read under an `in` of frame `frame`, in the body or the ring's copy named
/// under `place` (`flatten::given`): `{place}#in[{frame}].{path}`, which no reader is shown past
/// `{place}{path}` (`vocab::public_path`).
pub(super) fn stood(place: &str, frame: &str, path: &str) -> String {
    format!("{place}{}{}].{path}", crate::vocab::STOOD, frame.replace('.', "/"))
}

/// The prefix a frame's own standard datums are made under (#542), `{frame}#std.`: what `std.front`
/// names in a body standing in the frame, and no name the source can read the frame's by.
pub(crate) fn frame_datums(frame: &str) -> String {
    format!("{frame}#std.")
}

/// The opposite of the axis or the line `key` (#1897), `-std.x`: `{key}#opposite`, bound by the
/// elaborator to that one read the other way (`flatten::opposites`).
pub(crate) fn opposite(key: &str) -> String {
    format!("{key}{}", crate::vocab::OPPOSITE)
}

/// Whether `key` is an axis among the datums of a frame, or of a mirrored instance's
/// (`image_datum`), rather than one of its planes or its origin.
pub(super) fn datum_axis(key: &str) -> bool {
    frame_datum(key).is_some_and(|(_, name)| matches!(name, "x" | "y" | "z" | "back"))
}

/// Where `key` is one of a frame's own standard datums (`frame_datums`): the frame, and the
/// datum's name in `std`'s `FrameDatums`.
pub(crate) fn frame_datum(key: &str) -> Option<(&str, &str)> {
    key.rsplit_once("#std.")
}

/// The world as frame `k` of a train of frames with a value carries it (#1866), `#world12_2`: what
/// the datums a body called at `at` in their blocks reads as `std` are those of
/// (`flatten::valued`).
pub(super) fn carried_world(at: u32, k: usize) -> String {
    format!("{WORLD}{at}_{k}")
}

const WORLD: &str = "#world";

/// Whether `key` is such a world (`carried_world`), under whatever body it is minted in.
pub(super) fn is_carried_world(key: &str) -> bool {
    key.rsplit('.').next().is_some_and(|k| k.starts_with(WORLD))
}

/// **An image** (#578): what a reference from outside a mirrored instance reads where it names
/// `key`, something the instance's body made — `{key}#image`, a key the source cannot write,
/// bound by the elaborator to the entity's image (`program::mirrors`).
pub(crate) fn image(key: &str) -> String {
    format!("{key}#image")
}

/// The image of datum `datum` of the frame mirrored instance `instance` (its prefix, `left.`)
/// stands in (#578), `{instance}#std.{datum}`: what its `b.std.D` names from outside.
pub(crate) fn image_datum(instance: &str, datum: &str) -> String {
    format!("{}{datum}", frame_datums(instance))
}

/// The frame an instance read as one stands in (#548), `{instance}#frame`: what its `b.std.D`
/// names the datums of, declared beside the call.
pub(crate) fn instance_frame(instance: &str) -> String {
    format!("{instance}#frame")
}

/// Where `key` is an instance's own frame (`instance_frame`): the instance.
pub(crate) fn frame_instance(key: &str) -> Option<&str> {
    key.strip_suffix("#frame")
}

/// What an axis or a plane held in a body's frame is held by (`flatten::held_axes`, #1900):
/// `{of}#{part}`, the points its direction runs from and to and the line between them, and the
/// point its place is held of.
pub(super) fn held(of: &str, part: &str) -> String {
    format!("{of}#{part}")
}
pub(super) const HELD_FROM: &str = "from";
pub(super) const HELD_TO: &str = "to";
pub(super) const HELD_ALONG: &str = "along";
pub(super) const HELD_AT: &str = "at";

/// The number of what is held (`held`) that `member` of the point `key` is, as the source names
/// both: `x` of `hole#to` is `dir.x` of `hole`.
pub(crate) fn held_said<'k>(key: &'k str, member: &str) -> Option<(&'k str, &'static str)> {
    let (of, part) = key.rsplit_once('#')?;
    let vector = match part {
        HELD_TO => "dir",
        HELD_AT => "origin",
        _ => return None,
    };
    let names = crate::model::EntKind::Axis.members();
    Some((of, names.iter().find(|n| n.split_once('.') == Some((vector, member)))?))
}

/// A group written in braces where a `group` formal takes it (#594), defined under the formal's
/// key: `{formal}#group`, which the formal is then an alias of.
pub(super) fn literal(formal: &str) -> String {
    format!("{formal}#group")
}

/// The formal `member` is a member of the argument of, where that is a group written in place
/// (`literal`): `x.d` of `x.d#group.r`.
pub(super) fn given_for(member: &str) -> Option<&str> {
    member.split_once(literal("").as_str()).map(|(formal, _)| formal)
}

/// A formal, or a member of what one was given, as a message says it: `x.d.r` of `x.d#group.r`,
/// `x.d` of `x.d#given`, and from the formal on where its call has no name (`d.r` of
/// `t.#i40.d#group.r`).
pub(super) fn said(key: &str) -> String {
    let key = key.replace(&literal(""), "");
    let key = key.trim_end_matches(GIVEN);
    let unnamed = |s: &&str| s.strip_prefix('#')
        .is_some_and(|id| !id.bytes().all(|b| b.is_ascii_digit()));
    let segs: Vec<&str> = key.split('.').collect();
    let from = segs.iter().rposition(|s| unnamed(&s)).map_or(0, |i| i + 1);
    segs[from..].join(".")
}

/// What an interface-typed formal was given, whole (§8.1 [0.84]): `{formal}#given`, judged once
/// every name is known.
pub(super) const GIVEN: &str = "#given";

/// The argument an interface-typed formal was given, under the formal's key: `{formal}#given`.
pub(super) fn given(formal: &str) -> String {
    format!("{formal}{GIVEN}")
}
