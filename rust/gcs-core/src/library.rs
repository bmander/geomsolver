//! The module library compiled into the core.
//!
//! The core takes text and has no filesystem, so in the browser a `use` can only resolve against
//! what is compiled in — and that is this table: the modules the shipped examples are written
//! over, named as `use` names them (`engine.crank` is `rust/examples/engine/crank.sv`, `std.sets`
//! is `rust/lib/std/sets.sv`).  The CLI looks beside the document first and comes here second, so
//! a file of the same name wins there.

/// The library, `(name, text)`.
pub const MODULES: &[(&str, &str)] = &[
    ("std", include_str!("../../lib/std.sv")),
    ("std.place", include_str!("../../lib/std/place.sv")),
    ("std.shapes", include_str!("../../lib/std/shapes.sv")),
    ("std.sets", include_str!("../../lib/std/sets.sv")),
    ("std.solids", include_str!("../../lib/std/solids.sv")),
    ("std.rounds", include_str!("../../lib/std/rounds.sv")),
    ("std.panels", include_str!("../../lib/std/panels.sv")),
    ("std.sheet", include_str!("../../lib/std/sheet.sv")),
    ("std.stations", include_str!("../../lib/std/stations.sv")),
    ("std.curves", include_str!("../../lib/std/curves.sv")),
    ("std.gears", include_str!("../../lib/std/gears.sv")),
    ("std.motion", include_str!("../../lib/std/motion.sv")),
    ("std.ports", include_str!("../../lib/std/ports.sv")),
    ("std.bearings", include_str!("../../lib/std/bearings.sv")),
    ("std.retaining", include_str!("../../lib/std/retaining.sv")),
    ("std.keys", include_str!("../../lib/std/keys.sv")),
    ("std.splines", include_str!("../../lib/std/splines.sv")),
    ("std.threads", include_str!("../../lib/std/threads.sv")),
    ("std.seals", include_str!("../../lib/std/seals.sv")),
    ("std.measures", include_str!("../../lib/std/measures.sv")),
    ("hardware", include_str!("../../lib/hardware.sv")),
    ("engine.dims", include_str!("../../examples/engine/dims.sv")),
    ("engine.parts", include_str!("../../examples/engine/parts.sv")),
    ("engine.valvetrain", include_str!("../../examples/engine/valvetrain.sv")),
    ("engine.block", include_str!("../../examples/engine/block.sv")),
    ("engine.head", include_str!("../../examples/engine/head.sv")),
    ("engine.conrod", include_str!("../../examples/engine/conrod.sv")),
    ("engine.crankshaft", include_str!("../../examples/engine/crankshaft.sv")),
    ("engine.end_view", include_str!("../../examples/engine/end_view.sv")),
    ("engine.side_view", include_str!("../../examples/engine/side_view.sv")),
    ("components.dims", include_str!("../../examples/vtwin/components/dims.sv")),
    ("components.parts", include_str!("../../examples/vtwin/components/parts.sv")),
    ("components.frame", include_str!("../../examples/vtwin/components/frame.sv")),
    ("components.crank", include_str!("../../examples/vtwin/components/crank.sv")),
    ("components.cylinder", include_str!("../../examples/vtwin/components/cylinder.sv")),
    ("components.piston", include_str!("../../examples/vtwin/components/piston.sv")),
    ("components.disc", include_str!("../../examples/vtwin/components/disc.sv")),
    ("components.flywheel", include_str!("../../examples/vtwin/components/flywheel.sv")),
    ("components.throttle", include_str!("../../examples/vtwin/components/throttle.sv")),
    ("components.bank", include_str!("../../examples/vtwin/components/bank.sv")),
    ("components.side_view", include_str!("../../examples/vtwin/components/side_view.sv")),
];

/// A module's text by name, or `None` where the library has none.
pub fn module(name: &str) -> Option<&'static str> {
    MODULES.iter().find(|(n, _)| *n == name).map(|(_, t)| *t)
}

/// The resolver `modules::link` takes, over the library alone.
pub fn resolve(name: &str) -> Option<String> {
    module(name).map(str::to_string)
}

/// Parse a document and link it against the library — what every host without a filesystem does.
pub fn parse_linked(src: &str) -> (crate::syntax::Program, Vec<crate::syntax::SynErr>, Vec<crate::program::Diag>) {
    let (mut prog, errs) = crate::syntax::parse(src);
    let diags = crate::modules::link(&mut prog, &mut resolve);
    (prog, errs, diags)
}

/// What is written instead of `path.name`, a name the library retired — what a document that still
/// writes it is told.
pub fn retired(path: &str, name: &str) -> Option<&'static str> {
    match (path, name) {
        // #367, 0.314: `On` stands on a line as on any path, and integrates nothing there
        ("std.stations", "OnLine") => Some("`std.stations.On(g, up: …, s: s)`, which stands on a \
                                            line as on any path"),
        _ => None,
    }
}

/// **The module of the library under `under` that defines `name`** — a component, an interface,
/// a relation word, a value or a group, what a `use` may import (`program::defines`) — for a
/// message that says which `use` reaches a name the file has not brought in: `Sphere` under `std`
/// is `std.sets`'s, `horizontal` `std.place`'s.  The library is linked once, the first time a
/// document misses a name, and kept.
pub fn home(under: &str, name: &str) -> Option<&'static str> {
    static LIBRARY: std::sync::OnceLock<crate::syntax::Program> = std::sync::OnceLock::new();
    let p = LIBRARY.get_or_init(|| {
        let uses: String = MODULES.iter().map(|(n, _)| format!("use {n}\n")).collect();
        parse_linked(&uses).0
    });
    let prefix = format!("{under}.");
    MODULES.iter().map(|(n, _)| *n).filter(|n| n.starts_with(&prefix)).find(|n| {
        p.module_named(n).is_some_and(|k| crate::program::defines(p, k, name).is_some())
    })
}
