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
use gcs_core::sparse::Ata;
use gcs_core::system;
use gcs_core::{library, program};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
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
