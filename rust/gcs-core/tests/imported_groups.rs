//! **A module gives a group or a list it imports a name of its own** (#1902): `use big (seal)`
//! and `mine := seal` in a file others import from.
//!
//! The law is that what a module says does not turn on the file importing it.  Each module here is
//! read alone and imported from by files that call something of their own by the names it reads, and
//! every one makes the same points, or is refused where the module says it.

use gcs_core::program::{elaborate, Elaborated};
use crate::common::linked::{linked_with, solving};

const HEAD: &str = "unit mm\nuse std\n";

/// The file every module here imports from.
const BIG: &str = "seal := {bore: 52mm, lip: {k: 7mm}}\nplaces := [3mm, 4mm]\n\
    rows := [{bore: 1mm}, {bore: 2mm}]\nkit := {at: places}\nn := 6mm\n";

/// Draws `q` at its group's `bore`; and `p` at each of a list's.
const PARTS: &str = "component Disc(d: group) { in std.front { q := fix((d.bore, 0mm)) point } }
component Row(l: group) { in std.front { repeat x in l { p := fix((x, 0mm)) point } } }\n";

/// What an importing file may call its own `seal`, `places` and `m`: nothing, groups with none of
/// the members, groups with all of them, numbers, points and instances.
const CALLED: [&str; 6] = [
    "",
    "seal := {z: 1mm}\nplaces := {z: 1mm}\nm := {z: 1mm}\n",
    "seal := {bore: 9mm, lip: {k: 9mm}}\nplaces := [9mm, 9mm]\nm := {bore: 9mm}\n",
    "seal := 9mm\nplaces := 9mm\nm := 9mm\n",
    "in std.top { seal := fix((9mm, 9mm)) point\nplaces := fix((8mm, 9mm)) point
        m := fix((7mm, 9mm)) point }\n",
    "component Own(bore: Length) { in std.top { o := fix((bore, 0mm)) point } }
        seal := Own(bore: 9mm)\nplaces := Own(bore: 8mm)\nm := Own(bore: 7mm)\n",
];

/// `main` read over `BIG`, the module `mid` renaming what it imports, and `sizes`.
fn read(sizes: &str, main: &str) -> Elaborated {
    let found = |name: &str| Some(match name {
        "big" => format!("{HEAD}{BIG}"),
        "mid" => format!("{HEAD}use big (seal, places)\nm := seal\nml := places\n"),
        "sizes" => format!("{HEAD}{sizes}plain := 5mm\n"),
        _ => return None,
    });
    let src = format!("{HEAD}{main}");
    let (prog, diags) = linked_with(&src, &found);
    assert!(diags.is_empty(), "{diags:?}\n{src}");
    elaborate(&prog)
}

/// How far along each point whose last name is `leaf` landed, in the order of their names.
fn along(e: &Elaborated, leaf: &str) -> Vec<f64> {
    let mut names: Vec<&String> = e.map.names.values().flatten()
        .filter(|n| n.rsplit('.').next().map(|n| n.split('[').next().unwrap()) == Some(leaf))
        .collect();
    names.sort();
    names.dedup();
    names.iter().map(|n| e.sketch.point_xy(e.map.ent_named(n).unwrap().i()).0).collect()
}

fn errors(e: &Elaborated) -> Vec<String> {
    e.errors().map(|d| format!("{}: {}", d.code.as_str(), d.message)).collect()
}

/// `main` over the module `sizes`, whatever `main` calls its own: the points `leaf` at `want`.
fn makes(sizes: &str, main: &str, leaf: &str, want: &[f64]) {
    for own in CALLED {
        let e = read(sizes, &format!("{main}{own}"));
        assert!(e.ok(), "{:?}\n{sizes}\n{main}{own}", errors(&e));
        let got = along(&solving(e), leaf);
        assert!(got.len() == want.len() && got.iter().zip(want).all(|(g, w)| (g - w).abs() < 1e-9),
            "{got:?} against {want:?}\n{sizes}\n{main}{own}");
    }
}

/// `sizes` is refused with `said` where it is written and nothing more, read alone and imported
/// from whatever the importing file calls its own.
fn refused(sizes: &str, said: &str) {
    let alone = errors(&read("", sizes));
    assert_eq!(alone, [format!("E103: group member `{said}")], "{sizes}");
    for own in CALLED {
        let e = errors(&read(sizes, &format!("use sizes (plain)\n{own}")));
        assert!(e.len() == 1 && e[0].starts_with("E103: sizes:")
            && e[0].ends_with(&format!("group member `sizes.{said}")), "{e:?}\n{sizes}\n{own}");
    }
}

/// The issue's table: each module read alone, and an unrelated number imported from it.
#[test]
fn a_module_naming_what_it_imports_is_imported_from() {
    for sizes in [
        "use big (seal)\nmine := seal\n",
        "use big (places)\nmine := places\n",
        "use big (n)\nmine := n\n",
        "own := {bore: 52mm}\nmine := own\n",
        "use big\nmine := big.seal\n",
        "use big (seal)\nmine := {bore: seal.bore}\n",
        "use std.seals (seal35x52x8)\nmine := seal35x52x8\n",
    ] {
        let alone = read("", &format!("{sizes}in std.front {{ q := fix((5mm, 0mm)) point }}\n"));
        assert!(alone.ok(), "{:?}\n{sizes}", errors(&alone));
        makes(sizes, "use sizes (plain)\nin std.front { q := fix((plain, 0mm)) point }\n",
              "q", &[5.0]);
    }
}

/// The name itself, imported bare or read by its path: its numbers, its groups, and it handed to a
/// formal, straight, through a name the importing file gives it, and through a body between.
#[test]
fn the_name_reads_what_it_was_given() {
    let sizes = "use big (seal, places, rows)\nmine := seal\nl := places\nr := rows\n";
    for (uses, at) in [("use sizes (mine, l, r)\n", ""), ("use sizes\n", "sizes.")] {
        let uses = format!("{uses}{PARTS}");
        let q = |draws: &str, want: &[f64]| makes(sizes, &format!("{uses}{draws}\n"), "q", want);
        q(&format!("in std.front {{ q := fix(({at}mine.bore, 0mm)) point }}"), &[52.0]);
        q(&format!("in std.front {{ q := fix(({at}mine.lip.k, 0mm)) point }}"), &[7.0]);
        q(&format!("a := Disc({at}mine)"), &[52.0]);
        q(&format!("again := {at}mine\na := Disc(again)"), &[52.0]);
        q(&format!("component On(z: Length) {{ i := Disc({at}mine) }}\na := On(z: 1mm)"), &[52.0]);
        q(&format!("in std.front {{ repeat x in {at}r {{ q := fix((x.bore, 0mm)) point }} }}"),
          &[1.0, 2.0]);
        let p = |draws: &str| makes(sizes, &format!("{uses}{draws}\n"), "p", &[3.0, 4.0]);
        p(&format!("a := Row({at}l)"));
        p(&format!("in std.front {{ repeat x in {at}l {{ p := fix((x, 0mm)) point }} }}"));
    }
}

/// A module renaming what another renamed, bare and by its path; a group holding an imported group
/// and an imported list, one named within a group written in place, and a member of an imported one.
#[test]
fn a_name_for_a_name_and_a_member_naming_one() {
    let uses = format!("use sizes (mine)\n{PARTS}");
    let q = |sizes: &str, draws: &str, want: f64|
        makes(sizes, &format!("{uses}{draws}\n"), "q", &[want]);
    q("use mid (m)\nmine := m\n", "a := Disc(mine)", 52.0);
    q("use mid\nmine := mid.m\n", "a := Disc(mine)", 52.0);
    let holding = "use big (seal, places)\nmine := {s: seal, l: places, i: {t: seal}}\n";
    q(holding, "a := Disc(mine.s)", 52.0);
    q(holding, "a := Disc(mine.i.t)", 52.0);
    makes(holding, &format!("{uses}a := Row(mine.l)\n"), "p", &[3.0, 4.0]);
    makes("use big (kit)\nmine := kit.at\n", &format!("{uses}a := Row(mine)\n"), "p", &[3.0, 4.0]);
}

/// A component of the module reads the name, and the import it names, as its file does.
#[test]
fn a_component_of_the_module_reads_both_names() {
    let sizes = format!("use big (seal)\nmine := seal\n{PARTS}\
        component K(e: group) {{ in std.front {{ q := fix((e.k, 0mm)) point }} }}
        component Two(z: Length) {{ a := Disc(mine)\nb := Disc(seal)\nc := K(seal.lip) }}\n");
    makes(&sizes, "use sizes (Two)\nt := Two(z: 0mm)\n", "q", &[52.0, 52.0, 7.0]);
}

/// A name nothing in the module declares is refused there, though the importing file has one.
#[test]
fn a_name_the_module_lacks_is_none_of_the_importers() {
    refused("mine := {a: seal}\n", "mine.a` names no value or geometry");
    refused("use big (seal)\nmine := {a: seal.z}\n", "mine.a` names no value or geometry");
}

/// A name for a list is the list, in one file as across two (`own.0` is an item's name, and no
/// text of a number): run over, handed on, empty, of groups, and above the numbers it reads.
#[test]
fn a_name_for_a_list_holds_its_items() {
    let run = "in std.front { repeat x in mine { p := fix((x, 0mm)) point } }\n";
    for (list, want) in [
        ("own := [3mm, 4mm]\nmine := own\n", &[3.0, 4.0][..]),
        ("mine := own\nown := [w, 2 * w]\nw := 2mm\n", &[2.0, 4.0]),
        ("mine := between\nbetween := own\nown := [3mm, 4mm]\n", &[3.0, 4.0]),
        ("own := []\nmine := own\n", &[]),
    ] {
        makes("", &format!("{list}{run}"), "p", want);
        makes(list, &format!("use sizes (mine)\n{run}"), "p", want);
    }
    makes("", &format!("{PARTS}own := {{l: [3mm, 4mm]}}\nmine := own\na := Row(mine.l)\n"),
          "p", &[3.0, 4.0]);
    makes("", "own := [{a: 1mm}, {a: 2mm}]\nmine := own\n\
               in std.front { repeat x in mine { p := fix((x.a, 0mm)) point } }\n",
          "p", &[1.0, 2.0]);
}

/// One item that does not work out is said once, where it is written, by either name.
#[test]
fn a_renamed_lists_mistake_is_said_once() {
    let e = errors(&read("", "own := [3mm, 1mm + 1deg]\nmine := own\n\
                              in std.front { repeat x in mine { p := fix((x, 0mm)) point } }\n"));
    assert!(e.len() == 1 && e[0].contains("own.1"), "{e:?}");
}

/// **A set reads an imported group's numbers by either name**, and one the group has not is said at
/// the number, whether or not the set is used (#1917).
#[test]
fn a_renamed_groups_member_is_judged_in_a_set() {
    for (group, bore) in [("seal", "bore"), ("m", "bore"), ("m.lip", "k")] {
        let head = "use mid (m)\nuse big (seal)\no := point in std.top\n";
        for used in ["", "q := point in std.top\nq in t\n"] {
            let set = |member: &str| format!("{head}t := {{ p | o distance(<= {group}.{member}) p \
                                              }}\n{used}");
            assert!(errors(&read("", &set(bore))).is_empty(), "{}", set(bore));
            let n = format!("{group}.nosuch");
            assert_eq!(errors(&read("", &set("nosuch"))),
                [format!("E101: `{n}`: `{n}` is not defined: nothing by that name was drawn or \
                          declared")]);
        }
    }
}
