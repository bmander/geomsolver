//! **A document links as many modules as a machine has files** (#1987): the guard is on the text
//! read (`modules::MAX_LINKED`), not on how many files it is divided among, and thousands of them
//! — used side by side, or each by the last — are linked and read in time that grows with their
//! text, on a stack no deeper than wasm's.

use gcs_core::modules::{link, relink, LEAST_LINKED, MAX_LINKED};
use gcs_core::program::{elaborate, Code, Diag};
use gcs_core::syntax::{parse, Program, MAX_TEXT};

/// More modules than a real machine is expected to have files.
const MANY: usize = 3000;

/// What the page's core runs on: `wasm32-unknown-unknown`'s stack, where running out aborts.
const STACK: usize = 1 << 20;

fn on_a_small_stack(f: fn()) {
    std::thread::Builder::new().stack_size(STACK).spawn(f).unwrap().join().unwrap();
}

fn linked(src: &str, resolve: &mut dyn FnMut(&str) -> Option<String>) -> (Program, Vec<Diag>) {
    let (mut p, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let diags = link(&mut p, resolve);
    (p, diags)
}

/// The number in a module's name, `p.m12`.
fn number(name: &str) -> Option<usize> {
    name.strip_prefix("p.m")?.parse().ok()
}

/// The radius `r` the document's circle is drawn at, `p` elaborated with nothing wrong.
fn radius(p: &Program) -> f64 {
    let mut e = elaborate(p);
    assert!(e.ok() && e.diags.is_empty(), "{:?}", e.diags.iter().take(3).collect::<Vec<_>>());
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let at = gcs_core::report::positions(&e.sketch, &e.map);
    at.iter().find(|(n, _)| n == "c.r").expect("the document draws one circle").1
}

/// A document over `uses` drawing one circle, of radius `r`.
fn drawing(uses: &str, r: &str) -> String {
    format!("unit mm\nuse std\n{uses}in std.front {{\nc := circle hint(r: 1)\n\
             radius({r}) c\nfix((0, 0)) c.center\n}}\n")
}

/// Modules `p.m1`, `p.m2`, … with the text `of` gives each, and the library.
fn shelf(of: impl Fn(usize) -> Option<String>) -> impl FnMut(&str) -> Option<String> {
    move |name| match number(name) {
        Some(i) => of(i),
        None => gcs_core::library::resolve(name),
    }
}

/// The issue's document: 65 modules, where 64 was the most (#1987).
#[test]
fn a_document_links_more_than_sixty_four_modules() {
    let uses: String = (1..=64).map(|i| format!("use p.m{i} (n{i})\n")).collect();
    let (p, diags) = linked(&format!("unit mm\nuse std\n{uses}"),
                            &mut shelf(|i| Some(format!("unit mm\nn{i} := {{v: {i}mm}}\n"))));
    assert!(diags.is_empty(), "{diags:?}");
    assert_eq!(p.modules.len(), 65);
    assert!(elaborate(&p).ok());
}

/// Each imported bare by the document and read by its path, a fault in the last said at its own
/// line, and an edit's relink the same as the link.
#[test]
fn thousands_of_modules_side_by_side_are_linked_and_read() {
    on_a_small_stack(|| {
        let uses: String = (1..=MANY).map(|i| format!("use p.m{i} (n{i})\n")).collect();
        let of = |i| Some(format!("unit mm\nn{i} := {{v: {i}mm}}\n"));
        let src = drawing(&uses, &format!("n{MANY}.v + p.m7.n7.v"));
        let (p, diags) = linked(&src, &mut shelf(of));
        assert!(diags.is_empty(), "{diags:?}");
        assert_eq!(p.modules.len(), MANY + 1);
        assert_eq!(radius(&p), (MANY + 7) as f64);

        let (mut again, _) = parse(&src);
        assert!(relink(&mut again, &p).is_empty());
        let bases = |p: &Program| p.modules.iter().map(|m| (m.name.clone(), m.base)).collect::<Vec<_>>();
        assert_eq!(bases(&again), bases(&p));

        let (_, diags) = linked(&src, &mut shelf(|i| match i {
            MANY => Some("unit mm\n\nn := )\n".into()),
            _ => of(i),
        }));
        let last = format!("p.m{MANY}:3:");
        assert!(!diags.is_empty() && diags.iter().all(|d| d.message.starts_with(&last)), "{diags:?}");
    });
}

/// Each module's number is the next one's and one more, by its path in half and imported bare in
/// half: read down the whole chain with no frame of the stack for each.
#[test]
fn a_chain_of_thousands_of_imports_is_read_to_its_end() {
    on_a_small_stack(|| {
        let of = |i: usize| Some(match i {
            MANY => format!("unit mm\nn{i} := 1mm\n"),
            _ if i % 2 == 0 => format!("unit mm\nuse p.m{0} (n{0})\nn{i} := n{0} + 1mm\n", i + 1),
            _ => format!("unit mm\nuse p.m{0}\nn{i} := p.m{0}.n{0} + 1mm\n", i + 1),
        });
        let (p, diags) = linked(&drawing("use p.m1 (n1)\n", "n1"), &mut shelf(of));
        assert!(diags.is_empty(), "{diags:?}");
        assert_eq!(radius(&p), MANY as f64);
    });
}

/// A function calling the next module's, down the chain, is refused where it nests too deep and
/// not followed to the chain's end; a short one is worked out.
#[test]
fn a_chain_of_functions_is_refused_before_the_stack_is_out() {
    fn read(last: usize) -> gcs_core::program::Elaborated {
        let of = move |i: usize| Some(match i == last {
            true => "unit mm\ncomponent f(x: Length) := x\n".to_string(),
            false => format!("unit mm\nuse p.m{0}\ncomponent f(x: Length) := p.m{0}.f(x)\n", i + 1),
        });
        let (p, diags) = linked(&drawing("use p.m1\n", "p.m1.f(3mm)"), &mut shelf(of));
        assert!(diags.is_empty(), "{diags:?}");
        elaborate(&p)
    }
    on_a_small_stack(|| {
        assert!(read(8).ok());
        let e = read(MANY);
        assert!(e.diags.iter().any(|d| d.code == Code::E103 && d.message.contains("functions deep")),
                "{:?}", e.diags.iter().take(3).collect::<Vec<_>>());
    });
}

/// A chain that comes back to its start ends where it began, each module linked once.
#[test]
fn a_cycle_of_thousands_of_imports_ends() {
    on_a_small_stack(|| {
        let of = |i: usize| Some(format!("unit mm\nuse p.m{}\nn{i} := {i}mm\n", i % MANY + 1));
        let (p, diags) = linked(&drawing("use p.m1 (n1)\n", "n1"), &mut shelf(of));
        assert!(diags.is_empty(), "{diags:?}");
        assert_eq!(p.modules.len(), MANY + 1);
        assert_eq!(radius(&p), 1.0);
    });
}

/// **The guard is on what is read** (`MAX_LINKED`), and said once, naming the module it stopped
/// at: a host that answers every `use` with a module using another is stopped by the text it has
/// handed over, and where each is next to nothing, by the least a module counts for.
#[test]
fn a_host_that_never_stops_answering_is_stopped() {
    for (long, most) in [(MAX_TEXT, MAX_LINKED / MAX_TEXT), (0, MAX_LINKED / LEAST_LINKED)] {
        let mut asked = 0;
        let (p, diags) = linked("use p.m1\n", &mut |name| {
            asked += 1;
            let mut text = format!("use p.m{}\n", number(name)? + 1);
            text.extend(std::iter::repeat_n(' ', long.saturating_sub(text.len())));
            Some(text)
        });
        assert_eq!((p.modules.len(), asked), (most, most + 1));
        let [d] = &diags[..] else { panic!("{} diagnostics", diags.len()) };
        assert_eq!(d.code, Code::E070);
        assert!(d.message.contains("64 MiB") && d.message.contains(&format!("`p.m{}`", most + 1)),
                "{}", d.message);
    }
}
