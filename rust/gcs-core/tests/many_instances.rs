//! An assembly of many instances elaborates in work linear in how many (#403).  The walk carried
//! the numbers in force on every statement it emitted, and the root's table holds every
//! instance's numbers by name (`P0.w`), so a copy per statement was quadratic in the instances:
//! a thousand plates ran a 15 GB machine out of memory while the same statements written inline
//! elaborated in under a second.  The measure is the bytes the elaboration allocates, counted on
//! the thread doing it, which is deterministic where a clock is not.
//!
//! The table itself is then the cost (#405): a block's copy, a `when` and a seed read with any
//! number in force free each built a copy of the root's, so a `repeat` beside the plates, or one
//! `param` with no value, made the work the plates times the copies, or the plates squared.
//! Each adds a frame of its own over the table now, and a seed reads through it.
//!
//! The solve is then the cost (#440): the margin free is an unknown every plate reads, so a
//! column of JᵀJ that touches four in five of the others, and reverse Cuthill–McKee searched
//! through it, interleaving every plate with every other — a factor close to dense, and a solve
//! that grew as the cube of the plates.  A dense column is ordered last now.  The measure is the
//! entries of the factor, which is deterministic where a clock is not.
//!
//! The count is the allocator of the whole core suite, which is one binary (`tests/main.rs`):
//! `System`'s, with a per-thread tally beside it, so a test on another thread does not count.
use gcs_core::examples;
use gcs_core::solve::{solve, SolveOpts};
use gcs_core::model::{Excerpts, Sketch};
use gcs_core::sparse::Ata;
use gcs_core::system;
use gcs_core::{library, program};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::collections::BTreeSet;
use std::fmt::Write;

struct Counted;

thread_local! {
    // `const`, with no destructor: reading it allocates nothing, so the allocator may read it
    static ALLOCATED: Cell<usize> = const { Cell::new(0) };
}

unsafe impl GlobalAlloc for Counted {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCATED.with(|n| n.set(n.get().wrapping_add(layout.size())));
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        ALLOCATED.with(|n| n.set(n.get().wrapping_add(size.saturating_sub(layout.size()))));
        unsafe { System.realloc(ptr, layout, size) }
    }
}

#[global_allocator]
static COUNTED: Counted = Counted;

/// What stands beside the plates (`with`).
#[derive(Clone, Copy)]
enum Beside {
    /// Nothing: the plates alone.
    Nothing,
    /// The hole margin `e` a `param` with no value, so an unknown every plate reads.
    FreeMargin,
    /// A `repeat` of this many copies at the root, each a point.
    Repeat(usize),
    /// This many `when`s at the root, each holding and each a point.
    Whens(usize),
}

/// `n` plates, each an instance of one component — a dimensioned rectangle with four equal
/// holes, held by its own three numbers — and each placed off its neighbour: the issue's
/// document, without its jitter.  Each instance is written and named by hand (`P0`, `P1`, …),
/// not by a `repeat`: the root's table holds a named instance's numbers (`P0.w`), and that table
/// is what was copied.  `beside` stands with them.
fn plates(n: usize, beside: Beside) -> String {
    let (w, h, e, r, cols) = (80.0, 50.0, 10.0, 4.0, 40);
    let margin = match beside {
        Beside::FreeMargin => format!("param e: Length hint({e})"),
        _ => format!("e := {e}"),
    };
    let mut out = format!("\
use std
use std.place (horizontal, vertical)
w := {w}
h := {h}
{margin}
component Plate(a: point, w: Length, h: Length, e: Length) {{
  b := point hint((a.x + w, a.y))
  c := point hint((a.x + w, a.y + h))
  d := point hint((a.x, a.y + h))
  h1 := circle(hint((a.x + e, a.y + e))) hint(r: {r})
  h2 := circle(hint((a.x + w - e, a.y + e))) hint(r: {r})
  h3 := circle(hint((a.x + w - e, a.y + h - e))) hint(r: {r})
  h4 := circle(hint((a.x + e, a.y + h - e))) hint(r: {r})
  horizontal (bot := line(a, b)) -> vertical (rt := line(b, c)) ->
    horizontal (top := line(c, d)) -> vertical (lf := line(d, a)) -> close
  length(w) bot
  length(h) rt
  radius({r}) h1
  h2 equal h1
  h3 equal h1
  h4 equal h1
  h1.center distance(e) bot
  h1.center distance(e) lf
  h2.center distance(e) bot
  h2.center distance(e) rt
  h3.center distance(e) top
  h3.center distance(e) rt
  h4.center distance(e) top
  h4.center distance(e) lf
}}
in std.front {{
");
    for i in 0..n {
        let x0 = (i % cols) as f64 * (w + 20.0);
        let y0 = (i / cols) as f64 * (h + 20.0);
        writeln!(out, "  a{i} := point hint(({x0}, {y0}))").unwrap();
        writeln!(out, "  P{i} := Plate(a{i}, w: w, h: h, e: e)").unwrap();
        if i == 0 {
            writeln!(out, "  fix((0, 0)) a0").unwrap();
        } else {
            // off the plate before it in the row, or the one below it in the column
            let (prev, gap, way) = match i % cols {
                0 => (i - cols, h + 20.0, "v"),
                _ => (i - 1, w + 20.0, "u"),
            };
            writeln!(out, "  a{prev} distance({gap}) a{i}\n  a{prev} level({way}) a{i}").unwrap();
        }
    }
    match beside {
        Beside::Repeat(k) => {
            writeln!(out, "  repeat {k} as i {{\n    q := point hint((i * 5, -100))\n  }}").unwrap();
        }
        Beside::Whens(k) => {
            for j in 0..k {
                writeln!(out, "  when w > 0 {{\n    q{j} := point hint(({}, -100))\n  }}", j * 5)
                    .unwrap();
            }
        }
        Beside::Nothing | Beside::FreeMargin => {}
    }
    out + "}\n"
}

/// The bytes the elaboration of `n` plates allocates, and how many unknowns it made.  Parsed
/// here rather than by `common::linked::build`, which parses and elaborates in one call: only the
/// elaboration is counted.
fn elaborated(n: usize) -> (usize, usize) {
    elaborated_with(n, Beside::Nothing)
}

/// `elaborated`, with `beside` beside the plates.
fn elaborated_with(n: usize, beside: Beside) -> (usize, usize) {
    let (p, errors, linked) = library::parse_linked(&plates(n, beside));
    assert!(errors.is_empty() && linked.is_empty(), "{errors:?} {linked:?}");
    let before = ALLOCATED.with(Cell::get);
    let e = program::elaborate(&p);
    let bytes = ALLOCATED.with(Cell::get).wrapping_sub(before);
    assert!(e.ok(), "{:?}", e.diags);
    assert!(e.map.ent_named(&format!("P{}.bot", n - 1)).is_some(), "the last plate drawn");
    (bytes, e.sketch.params.iter().filter(|q| !q.fixed).count())
}

/// **Four times the plates is four times the work**: the bytes elaborating 200 plates allocates
/// are about four times 50's, where a table copied per statement made them sixteen.
#[test]
fn many_instances_elaborate_in_linear_work() {
    let (small, small_params) = elaborated(50);
    let (large, large_params) = elaborated(200);
    // the same drawing four times over: twenty unknowns a plate, two less the one held
    assert_eq!(small_params, 20 * 50 - 2);
    assert_eq!(large_params, 20 * 200 - 2);
    let ratio = large as f64 / small as f64;
    assert!(ratio < 5.0, "200 plates allocate {ratio:.1}× what 50 do ({large} bytes, {small})");
}

/// **One free number at the root is not a copy of the root per declaration** (#405): with the
/// margin a `param` with no value, every seed was read through a table built from the whole root
/// — every plate's numbers — for every declaration, so four times the plates allocated sixteen
/// times the bytes.
#[test]
fn a_free_number_at_the_root_elaborates_in_linear_work() {
    let (small, small_params) = elaborated_with(50, Beside::FreeMargin);
    let (large, large_params) = elaborated_with(200, Beside::FreeMargin);
    // the margin is the drawing's one unknown more
    assert_eq!(small_params, 20 * 50 - 1);
    assert_eq!(large_params, 20 * 200 - 1);
    let ratio = large as f64 / small as f64;
    assert!(ratio < 5.0, "200 plates allocate {ratio:.1}× what 50 do ({large} bytes, {small})");
}

/// **A block beside the instances costs its copies, not its copies times the instances** (#405):
/// each copy of a root `repeat`, and each root `when`, copied the root's table — every plate's
/// numbers — so four times the plates and four times the copies allocated sixteen times the
/// bytes.  Each is a frame over the root's table now.
#[test]
fn blocks_beside_many_instances_elaborate_in_linear_work() {
    for (block, beside) in [("repeat", Beside::Repeat as fn(usize) -> Beside), ("when", Beside::Whens)] {
        let (small, small_params) = elaborated_with(50, beside(50));
        let (large, large_params) = elaborated_with(200, beside(200));
        // a point of two unknowns per copy, beside the plates'
        assert_eq!(small_params, 20 * 50 - 2 + 2 * 50, "{block}");
        assert_eq!(large_params, 20 * 200 - 2 + 2 * 200, "{block}");
        let ratio = large as f64 / small as f64;
        assert!(ratio < 5.0, "{block}: 200 plates and 200 copies allocate {ratio:.1}× what 50 \
                              and 50 do ({large} bytes, {small})");
    }
}

/// `n` pins, each an instance of one component seated on a point of its own and on nothing of the
/// others (#1986), with `beside` after them.
fn pins(n: usize, beside: &str) -> String {
    let mut out = String::from("\
unit mm
use std
use std.solids
use std.place (seats)
component Pin() {
  body := solid(std.solids.Tube(std.z, at: std.origin, r: 5mm, from: 0mm, to: 20mm))
}
");
    for i in 0..n {
        writeln!(out, "at{i} := fix(({}mm, 0mm, 0mm)) point\npin{i} := Pin()\n\
                       pin{i} seats(turn: 0deg, up: std.z, east: std.x) at{i}", i * 20).unwrap();
    }
    out + beside
}

/// What elaborating `src` took: the bytes allocated, and what was solved to place its planes.
fn placed(src: &str) -> (usize, program::PartsSolved) {
    let (p, errors, linked) = library::parse_linked(src);
    assert!(errors.is_empty() && linked.is_empty(), "{errors:?} {linked:?}");
    let (bytes, was) = (ALLOCATED.with(Cell::get), program::parts_solved());
    let e = program::elaborate(&p);
    let now = program::parts_solved();
    let bytes = ALLOCATED.with(Cell::get).wrapping_sub(bytes);
    assert!(e.ok(), "{:?}", e.diags);
    let solved = program::PartsSolved {
        placings: now.placings - was.placings,
        parts: now.parts - was.parts,
        numbers: now.numbers - was.numbers,
        read: now.read - was.read,
    };
    (bytes, solved)
}

/// **Parts seated on nothing of one another are read in work linear in how many** (#1986): each is
/// solved once to place it, in a drawing of what it reads and no more, where each was solved in the
/// whole document's; and the walk shares what it knows of the document's names with every set it
/// reads, where each set took a copy.
#[test]
fn seated_parts_elaborate_in_linear_work() {
    let (small, few) = placed(&pins(50, ""));
    let (large, many) = placed(&pins(200, ""));
    assert_eq!(many.parts, 4 * few.parts, "a pin is solved for as often beside 200 as beside 50");
    let ratio = many.numbers as f64 / few.numbers as f64;
    assert!(ratio < 4.5, "200 pins are placed in drawings of {ratio:.1}× the numbers 50 are \
                          ({many:?}, {few:?})");
    let ratio = large as f64 / small as f64;
    assert!(ratio < 5.0, "200 pins allocate {ratio:.1}× what 50 do ({large} bytes, {small})");
}

/// `n` pins seated each on the end of another, `on` giving which, or none for one seated on a
/// point that is held.  One `free` is seated on nothing.
fn stacked(n: usize, on: impl Fn(usize) -> Option<usize>, free: impl Fn(usize) -> bool) -> String {
    let mut out = String::from("\
unit mm
use std
use std.solids
use std.place (seats)
component Pin() {
  end := fix((0mm, 0mm, 20mm)) point
  body := solid(std.solids.Tube(std.z, at: std.origin, r: 5mm, from: 0mm, to: 20mm))
}
at := fix((0mm, 0mm, 0mm)) point
");
    for i in 0..n {
        writeln!(out, "pin{i} := Pin()").unwrap();
        match on(i) {
            _ if free(i) => {}
            Some(k) => writeln!(out, "pin{i} seats(turn: 0deg, up: pin{k}.std.z, \
                                      east: pin{k}.std.x) pin{k}.end").unwrap(),
            None => writeln!(out, "pin{i} seats(turn: 0deg, up: std.z, east: std.x) at").unwrap(),
        }
    }
    out
}

/// Where each of `n` pins' ends stands in the drawing `src` solves to, and that it solves.
fn ends(src: &str, n: usize) -> Vec<[f64; 3]> {
    let (p, errors, linked) = library::parse_linked(src);
    assert!(errors.is_empty() && linked.is_empty(), "{errors:?} {linked:?}");
    let mut e = program::elaborate(&p);
    assert!(e.ok(), "{:?}", e.diags);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{r:?}");
    (0..n).map(|i| {
        let end = e.map.ent_named(&format!("pin{i}.end")).expect("drawn");
        e.sketch.world_point(end.i())
    }).collect()
}

/// `many` beside `few`, a quarter as much: the work of placing it, each part solved, the numbers
/// of the drawings they were read and solved in, and the bytes allocated, all about four times.
fn four_times(what: &str, few: &str, many: &str) {
    let ((small, few), (large, many)) = (placed(few), placed(many));
    for (of, a, b, most) in [
        ("parts solved", few.parts, many.parts, 4.5),
        ("numbers solved in", few.numbers, many.numbers, 4.5),
        ("numbers read", few.read, many.read, 4.5), ("bytes", small, large, 5.5),
    ] {
        let ratio = b as f64 / a as f64;
        assert!(ratio < most, "{what}: {ratio:.1}× the {of} ({b}, {a})");
    }
}

/// **Parts seated each on the last are placed in work linear in how many** (#1986): each is found in
/// a round of its own, and what a round reads is what the one before it placed something of, where
/// it read every part and solved again each that still waited.
#[test]
fn parts_seated_each_on_the_last_elaborate_in_linear_work() {
    let chain = |n: usize| stacked(n, |i| i.checked_sub(1), |_| false);
    four_times("a hundred links beside 25", &chain(25), &chain(100));
    for (i, end) in ends(&chain(40), 40).into_iter().enumerate() {
        let at = [0.0, 0.0, 20.0 * (i + 1) as f64];
        assert!(gcs_core::space::norm(gcs_core::space::sub(end, at)) < 1e-6, "pin{i} at {end:?}");
    }
}

/// **And so are those held by nothing** (#1986, `views::stood`): each group is tried in a drawing of
/// itself, where each was in a copy of the whole.  The first of each stands where it is drawn, and
/// the other on its end.
#[test]
fn groups_held_by_nothing_elaborate_in_linear_work() {
    let pairs = |n: usize| stacked(2 * n, |i| i.checked_sub(1), |i| i % 2 == 0);
    four_times("a hundred pairs beside 25", &pairs(25), &pairs(100));
    for (i, pair) in ends(&pairs(20), 40).chunks(2).enumerate() {
        let apart = gcs_core::space::norm(gcs_core::space::sub(pair[1], pair[0]));
        assert!((apart - 20.0).abs() < 1e-6, "pair {i} at {pair:?}");
    }
}

/// **A part solved in an excerpt comes to the bits it comes to in the whole drawing** (#1986,
/// `Excerpts`): a point held by two distances, and one drawn in a plane that stands in space, each
/// solved by its own rows with the rest held.
#[test]
fn an_excerpt_solves_as_the_drawing_it_is_of() {
    let (p, errors, linked) = library::parse_linked("\
use std
s := fix((3, 5, 9)) point
side := plane(u: std.z, v: std.y)
side.origin coincident s
in std.front {
  a := fix((-40, 7)) point
  b := fix((95, 0)) point
  c := point hint((10, 20))
  a distance(62.5) c
  b distance(81) c
}
in side {
  k := fix((1, 2)) point
  m := point hint((8, 9))
  k distance(13) m
  m distance(14) s
}
");
    assert!(errors.is_empty() && linked.is_empty(), "{errors:?} {linked:?}");
    let e = program::elaborate(&p);
    assert!(e.ok(), "{:?}", e.diags);
    let mut held = e.sketch.clone();
    held.params.iter_mut().for_each(|q| q.fixed = true);
    let rows = held.constraints.clone();
    for name in ["c", "m"] {
        let point = e.map.ent_named(name).expect("drawn").i();
        let free: BTreeSet<u32> = held.point_all_params(point).into_iter()
            .chain(held.lift_of(point).into_iter().flat_map(|k| held.lifts[k].x))
            .filter(|&q| !e.sketch.params[q as usize].fixed).collect();
        let own: Vec<usize> = (0..rows.len()).filter(|&i| rows[i].acts()
            && rows[i].params(&held).iter().any(|q| free.contains(q))).collect();
        assert!(!free.is_empty() && own.len() >= 2, "{name}: {own:?}");
        let mut whole = held.clone();
        for &q in &free {
            whole.params[q as usize].fixed = false;
        }
        let mut from = Excerpts::new(&whole, &rows).expect("rows an excerpt holds");
        let mut part = from.of(&whole, &rows, &own, &free).expect("a part an excerpt holds");
        assert!(part.sk.params.len() < whole.params.len(), "{name}: no more than it reads");
        let mut wrote = whole.clone();
        let found = solve(&mut part.sk, SolveOpts::default());
        let to: Vec<(u32, f64)> =
            part.params.iter().zip(&part.sk.params).map(|(&q, p)| (q, p.value)).collect();
        from.write(&mut wrote, &to);
        let ids: BTreeSet<u32> = own.iter().map(|&i| rows[i].id).collect();
        whole.keep_rows(|c| ids.contains(&c.id));
        let want = solve(&mut whole, SolveOpts::default());
        assert!(want.success && found.success, "{name}: {want:?} {found:?}");
        let bits = |sk: &Sketch| sk.params.iter().map(|p| p.value.to_bits()).collect::<Vec<_>>();
        assert!(bits(&whole) == bits(&wrote), "{name}: to the bit");
        assert_ne!(bits(&whole), bits(&held), "{name}: solved from where it was not");
    }
}

/// `links` parts after the pins, each seated on a point drawn in the last one's plane.  `seeded`:
/// that point is seeded through the plane, so it moves as the plane is placed, and the document's
/// planes are placed again for each; otherwise in the plane's own numbers, and they are not.
fn linked(links: usize, at: &str, seeded: bool) -> String {
    let mut out = format!("\
s := fix((0mm, 5mm, 9mm)) point
p := fix({at}) point in std.front
link0 := Pin()
link0 seats(turn: 30deg, up: std.y, east: std.x) s
");
    let seed = if seeded { "at: p" } else { at };
    for i in 1..=links {
        writeln!(out, "q{i} := point hint({seed}) in link{}.std.front\nlink{i} := Pin()\n\
                       link{i} seats(turn: 30deg, up: std.y, east: std.x) q{i}", i - 1).unwrap();
    }
    out
}

/// **A plane placed already is not placed again where nothing it stands on has changed** (#1986):
/// placed again, each part is solved at most once more, from where it stands, and in no placing
/// after that.  So thirty pins beside links that have the planes placed five times over are solved
/// for as often as beside one that has them placed twice, where each placing solved every one.
#[test]
fn a_plane_placed_is_not_placed_again_for_another_s_change() {
    // within the pins, and past them all, where how wide the drawing is changes with the links
    for at in ["(7mm, 3mm)", "(-900mm, 300mm)"] {
        let pinned = |links: usize| {
            let [few, many] = [10, 40].map(|n| placed(&pins(n, &linked(links, at, true))).1);
            assert!(few.placings > links, "{at}: placed again for each link: {few:?}");
            many.parts - few.parts
        };
        let (twice, often) = (pinned(1), pinned(4));
        assert!(often < twice + 30, "{at}: thirty pins are solved {often} times over five \
                                     placings, {twice} over two");
    }
}

/// **Nor in each round that places another** (#1986): parts seated each on the last are placed in
/// a round each, and the pins beside them are solved no more often for a longer chain.
#[test]
fn a_plane_placed_is_not_solved_again_in_each_round() {
    let pinned = |links: usize| {
        let [few, many] =
            [10, 40].map(|n| placed(&pins(n, &linked(links, "(7mm, 3mm)", false))).1);
        assert!(few.placings < links, "the planes are not placed for each link: {few:?}");
        many.parts - few.parts
    };
    let (short, long) = (pinned(3), pinned(9));
    assert!(long < short + 30, "thirty pins are solved {long} times beside nine links, {short} \
                                beside three");
}

/// The bytes elaborating `blocks` blocks over a chain's edges allocates beside `points` points,
/// each `private` or not.
fn waiting(blocks: usize, points: usize, private: bool) -> usize {
    let hidden = if private { "private " } else { "" };
    let text = format!("\
use std
component Names() {{
  repeat {points} as i {{
    in std.top {{ {hidden}a := point }}
    std.top.origin distance(i, along: u) a
    std.top.origin distance(0, along: v) a
  }}
}}
names := Names()
in std.top {{ c := line(hint((0, 0)), hint((4, 0))) -> line(hint((4, 3))) }}
repeat {blocks} as i {{
  repeat e in c {{
    q := point in std.top
    q coincident e.p2
  }}
}}
");
    let (p, errors, linked) = library::parse_linked(&text);
    assert!(errors.is_empty() && linked.is_empty(), "{errors:?} {linked:?}");
    let before = ALLOCATED.with(Cell::get);
    let e = program::elaborate(&p);
    let bytes = ALLOCATED.with(Cell::get).wrapping_sub(before);
    assert!(e.ok(), "{:?}", e.diags);
    bytes
}

/// **A block set aside does not copy the document's private names** (#1877): the table is shared
/// by the scopes the waiting blocks are looked up in, where each look copied it.  What the names
/// cost is read against the same document with the points public, so what the points themselves
/// cost is in neither: the table's own bytes, however many blocks wait.
#[test]
fn blocks_set_aside_share_the_private_names() {
    let names = |blocks| waiting(blocks, 400, true) as isize - waiting(blocks, 400, false) as isize;
    let (few, many) = (names(10), names(80));
    assert!(few > 0 && many < 2 * few,
            "400 private names cost {many} bytes beside 80 blocks, {few} beside 10");
}

/// The order `sk`'s normal equations are factored in: how many columns were ordered last as
/// dense, and the entries of the factor below its diagonal.
fn factored(sk: &gcs_core::model::Sketch) -> (usize, usize) {
    let sys = system::System::new(sk);
    let ata = Ata::new(sys.n_res, sys.n_free, &sys.csr_indptr, &sys.csr_indices);
    (ata.dense, ata.factor_nnz())
}

/// `n` plates, with `beside` beside them, elaborated.
fn sketch(n: usize, beside: Beside) -> gcs_core::model::Sketch {
    let (p, errors, linked) = library::parse_linked(&plates(n, beside));
    assert!(errors.is_empty() && linked.is_empty(), "{errors:?} {linked:?}");
    let e = program::elaborate(&p);
    assert!(e.ok(), "{:?}", e.diags);
    e.sketch
}

/// **A free number every instance reads costs one row of the factor** (#440): with the margin a
/// `param`, its column touched every plate's, and the order searched through it made the factor
/// of 300 plates 6,077,969 entries against 30,847 with the margin fixed.  Ordered last, the
/// margin's column adds a row, so the factor is the fixed plates' and the plates', at two sizes.
#[test]
fn a_free_number_every_instance_reads_is_factored_last() {
    for n in [100, 200] {
        let (fixed_dense, fixed) = factored(&sketch(n, Beside::Nothing));
        let (free_dense, free) = factored(&sketch(n, Beside::FreeMargin));
        assert_eq!((fixed_dense, free_dense), (0, 1), "{n} plates: only the margin is dense");
        let ratio = free as f64 / fixed as f64;
        assert!(ratio < 2.0, "{n} plates: the factor with the margin free is {ratio:.1}× the \
                              fixed one's ({free} entries, {fixed})");
        // and linear in the plates: a row of `n` columns, and a band of the plates
        assert!(free < 200 * n, "{n} plates: {free} entries in the factor");
    }
    // which solves, as quickly as the order says
    let mut sk = sketch(200, Beside::FreeMargin);
    let r = solve(&mut sk, SolveOpts::default());
    assert!(r.success, "{r:?}");
}

/// **An ordinary sketch keeps its order**: nothing in the library has a column dense enough to
/// be ordered last, so each is factored in reverse Cuthill–McKee's order, as before #440.
#[test]
fn no_case_in_the_library_has_a_dense_column() {
    for (_, key, _) in examples::CASES {
        let sk = examples::case(key).unwrap_or_else(|| panic!("{key} is not a case"));
        assert_eq!(factored(&sk).0, 0, "{key}");
    }
    for sk in [examples::truss(50, 20.0, 15.0, true), examples::polygon_chain(200, 50.0),
               examples::zigzag(40, 10)] {
        assert_eq!(factored(&sk).0, 0);
    }
}

/// **A band order that fills is given up for minimum degree**: 40 hubs of 15 leaves each, two leaves
/// of every hub shared with the next and every hub read by one of three middles, none of them dense
/// (`sparse::dense_limit`). A breadth-first search spreads each hub's leaves over one level beside
/// every other's, and the factor of that order was close to dense, as a hull's level was, its points
/// all in one plane that moves; a star's leaves eliminated first fill nothing.
#[test]
fn a_band_order_that_fills_is_given_up_for_minimum_degree() {
    let (hubs, leaves) = (40usize, 15usize);
    let n = 3 + hubs + hubs * leaves;
    let hub = |h: usize| 3 + h % hubs;
    let leaf = |h: usize, k: usize| 3 + hubs + (h % hubs) * leaves + k;
    let mut rows: Vec<Vec<usize>> = Vec::new();
    for h in 0..hubs {
        rows.push(vec![h % 3, hub(h)]);
        for k in 0..leaves {
            rows.push(vec![hub(h), leaf(h, k)]);
        }
        for k in 0..2 {
            rows.push(vec![leaf(h, k), hub(h + 7)]);
        }
    }
    let (mut indptr, mut indices) = (vec![0i32], Vec::new());
    for r in &mut rows {
        r.sort_unstable();
        indices.extend(r.iter().map(|&c| c as i32));
        indptr.push(indices.len() as i32);
    }
    let ata = Ata::new(rows.len(), n, &indptr, &indices);
    assert_eq!(ata.dense, 0);
    assert!(ata.factor_nnz() <= 2 * ata.nnz, "{} entries of {}", ata.factor_nnz(), ata.nnz);
}
