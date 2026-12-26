//! **The primer's examples, read** (`docs/solvent-primer.md`): it is what a person writes from, so
//! every example in it is a document the language takes and the solve settles, or names itself as
//! something else.  A fence says which it is: `sv` a document whole as it stands, `sv part` a
//! fragment, read with the lines it leaves out (`primer_parts.sv`), `text` a form, a grammar or
//! what a tool prints, `sh` a command.

use std::collections::BTreeSet;

use gcs_core::modules::Found;
use gcs_core::program::{elaborate, Severity};
use gcs_core::solve::{solve, SolveOpts};

const PRIMER: &str = include_str!("../../../docs/solvent-primer.md");
const PARTS: &str = include_str!("primer_parts.sv");
const BRACKET: &str = include_str!("../../examples/given/drilled_block.step");
const DIMS: &str = include_str!("../../examples/engine/dims.sv");
const HYPOID: &str = include_str!("../../examples/spiral_bevel/hypoid.sv");
/// `components.cylinder`, as the V-twin's assembly calls it: a part in a frame of its own.
const CYLINDER: &str = "use std\ncomponent Cylinder(fw: Length) {\n  \
    c := circle(center: std.origin) hint(r: 40)\n  radius(20mm + fw) c\n}\n";

/// A fenced block: the line its fence is at, its tag and its lines, unindented.
struct Block {
    at: usize,
    tag: &'static str,
    lines: Vec<&'static str>,
}

fn blocks() -> Vec<Block> {
    let mut out = Vec::new();
    let mut lines = PRIMER.lines().enumerate();
    while let Some((i, l)) = lines.next() {
        let Some(tag) = l.trim_start().strip_prefix("```") else { continue };
        let indent = l.len() - l.trim_start().len();
        let body = lines.by_ref().map(|(_, l)| l)
            .take_while(|l| !l.trim_start().starts_with("```"));
        let body = body.map(|l| l.get(indent..).unwrap_or("")).collect();
        out.push(Block { at: i + 1, tag, lines: body });
    }
    out
}

/// How a fragment is read.
#[derive(Clone, Copy, PartialEq)]
enum Way {
    Whole,
    Each { after_first: bool },
    AsIn(&'static str),
    InThePair,
}

/// What is written for one fragment.
struct Part {
    key: &'static str,
    before: Vec<&'static str>,
    after: Vec<&'static str>,
    elided: Vec<&'static str>,
    way: Way,
}

fn parts() -> Vec<Part> {
    let mut out: Vec<Part> = Vec::new();
    let mut to = 0;
    for l in PARTS.lines() {
        let Some(word) = l.strip_prefix("//// ") else {
            if let Some(p) = out.last_mut() {
                [&mut p.before, &mut p.after, &mut p.elided][to].push(l);
            }
            continue;
        };
        let way = match word {
            "here" | "…" => {
                to = if word == "here" { 1 } else { 2 };
                continue;
            }
            "each" => Way::Each { after_first: false },
            "each first" => Way::Each { after_first: true },
            "in the Formate pair" => Way::InThePair,
            _ => match word.strip_prefix("as in ") {
                Some(path) => Way::AsIn(path),
                None => {
                    to = 0;
                    out.push(Part { key: word, before: Vec::new(), after: Vec::new(),
                                    elided: Vec::new(), way: Way::Whole });
                    continue;
                }
            },
        };
        out.last_mut().expect("a way is a fragment's").way = way;
    }
    out
}

/// `src` read, and solved where `whole`: what is wrong with it, nothing where nothing is.  One that
/// is not whole is a part of a pair that relates what it is given on purpose (`common::promise`).
fn wrong(src: &str, whole: bool) -> Option<String> {
    let (mut prog, errs) = gcs_core::syntax::parse(src);
    if !errs.is_empty() {
        return Some(format!("{errs:?}"));
    }
    let linked = gcs_core::modules::link(&mut prog, &mut |name| {
        let text = match name {
            "bracket" => BRACKET.to_string(),
            "gearbox" => crate::given_parts::gearbox(),
            "engine.dims" => DIMS.to_string(),
            "hypoid" => HYPOID.to_string(),
            "components.cylinder" => CYLINDER.to_string(),
            _ => return gcs_core::library::resolve(name).map(Found::from),
        };
        Some(Found::from(text))
    });
    let e = elaborate(&prog);
    let said: Vec<String> = linked.iter().filter(|d| d.severity() == Severity::Error)
        .chain(e.errors())
        .filter(|d| whole || !crate::common::promise(d))
        .map(|d| format!("{} {}", d.code.as_str(), d.message)).collect();
    if !said.is_empty() {
        return Some(said.join("\n"));
    }
    let mut sk = e.sketch.clone();
    let r = solve(&mut sk, SolveOpts::default());
    (whole && !r.success).then_some(r.message)
}

/// A statement without its comment or its spacing.
fn bare(l: &str) -> String {
    l.split("//").next().unwrap_or("").split_whitespace().collect()
}

#[test]
fn every_block_says_what_it_is() {
    let said: Vec<String> = blocks().iter()
        .filter(|b| !matches!(b.tag, "sv" | "sv part" | "text" | "sh"))
        .map(|b| format!("line {}: ```{}", b.at, b.tag)).collect();
    assert!(said.is_empty(), "tag each `sv`, `sv part`, `text` or `sh`: {said:#?}");
}

#[test]
fn every_document_solves() {
    let said: Vec<String> = blocks().iter().filter(|b| b.tag == "sv")
        .filter_map(|b| Some(format!("line {}: {}", b.at, wrong(&b.lines.join("\n"), true)?)))
        .collect();
    assert!(said.is_empty(), "{}", said.join("\n\n"));
}

#[test]
fn every_fragment_solves_with_what_it_leaves_out() {
    let (blocks, parts) = (blocks(), parts());
    let mut said = Vec::new();
    let mut read = BTreeSet::new();
    for b in blocks.iter().filter(|b| b.tag == "sv part") {
        let of: Vec<usize> = parts.iter().enumerate()
            .filter(|(_, p)| b.lines.iter().any(|l| l.trim() == p.key)).map(|(i, _)| i).collect();
        let [i] = of[..] else {
            said.push(format!("line {}: {} contexts in primer_parts.sv, and it wants one", b.at,
                              of.len()));
            continue;
        };
        if !read.insert(i) {
            said.push(format!("line {}: `{}` is a line of another fragment too", b.at,
                              parts[i].key));
        }
        let p = &parts[i];
        let round = |lines: &[&str]| [&p.before, lines, &p.after].concat().join("\n");
        let statements: Vec<&str> =
            b.lines.iter().copied().filter(|l| !l.trim().is_empty()).collect();
        let documents: Vec<(String, bool)> = match p.way {
            Way::Whole => {
                let elided = |l: &str| !p.elided.is_empty()
                    && l.trim().trim_start_matches("// ").starts_with('…');
                let lines: Vec<&str> = b.lines.iter()
                    .flat_map(|l| if elided(l) { p.elided.clone() } else { vec![*l] }).collect();
                vec![(round(&lines), true)]
            }
            Way::Each { after_first } => (0..statements.len()).map(|k| {
                let first = (after_first && k > 0).then_some(statements[0]);
                let these: Vec<&str> = first.into_iter().chain([statements[k]]).collect();
                (round(&these), true)
            }).collect(),
            // (its last two state two numbers of one margin: read, and not solved together)
            Way::InThePair => {
                let own = format!("  {}\n", crate::regular::FLANK);
                let pair = crate::regular::pair(12.5, &b.lines.join("\n  "), false);
                vec![(pair.replace(&own, ""), false)]
            }
            Way::AsIn(path) => {
                let file = format!("{}/../../{path}", env!("CARGO_MANIFEST_DIR"));
                let text = std::fs::read_to_string(&file).expect(path);
                let text: String = text.lines().map(bare).collect();
                // a line at the margin opens a statement, and one set in goes on with it
                let mut stated: Vec<String> = Vec::new();
                for l in &statements {
                    match stated.last_mut() {
                        Some(s) if l.starts_with(' ') => s.push_str(&bare(l)),
                        _ => stated.push(bare(l)),
                    }
                }
                said.extend(stated.iter().filter(|s| !text.contains(*s))
                    .map(|s| format!("line {}: {path} has no `{s}`", b.at)));
                Vec::new()
            }
        };
        said.extend(documents.iter().filter_map(|(src, whole)|
            Some(format!("line {}: {}\n{src}", b.at, wrong(src, *whole)?))));
    }
    let idle = parts.iter().enumerate().filter(|(i, _)| !read.contains(i))
        .map(|(_, p)| format!("no fragment has the line `{}`", p.key));
    said.extend(idle);
    assert!(said.is_empty(), "{}", said.join("\n\n"));
}
