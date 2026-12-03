//! **The kernel's layers** (#1079): each module of the crate stands in one layer, and names only
//! modules of its own layer and the layers below it.  The order is read here from the source
//! itself: every path a module writes from the crate's root (`crate::m`, `super::m` climbed to the
//! root, `use crate::{m, n}`) names the top-level module it reaches, and a name of a higher layer
//! fails the suite unless it is listed in `EXCEPTIONS` — a list that only shrinks, since an
//! exception no longer written fails too.  A module added to the crate is placed in a layer here or
//! the suite fails.
//!
//! `lib.rs` is the door (#1078): it names every module to re-export the surface, and is read by no
//! rule here.
use std::collections::{BTreeMap,BTreeSet};
use std::path::{Path,PathBuf};

/// **The layers, lowest first**: a module names only those of its own layer and the ones before it.
const LAYERS: &[(&str,&[&str])] = &[
    // the numerical ground: elementary functions, vectors, intervals, roots, linear algebra
    ("numerics",&["util"]),
    // curves and surfaces, and what a curve or surface is defined by
    ("geometry",&["geom","nurbs","affine","enclose","plane2","planar","cubic","turned","slid","trochoid",
        "traced","parallel","family"]),
    // the B-rep, and what is read of it alone: its measures and its mesh
    ("topology",&["topo","props","mesh"]),
    // where surfaces, curves and points meet, and the Booleans over them
    ("operations",&["ssi","query","meeting","tolerant","boolean","complex","sew","flush","sliver"]),
    // solids built from profiles, and the edits of a solid: rounds, offsets, drafts, patterns
    ("features",&["build","fillet","rounds","spill","corners","offset","draft","defeature","pattern"]),
    // what is read and written as a file
    ("exchange",&["step","step_read","step_file","step_check","json"]),
    // a tool swept under a motion
    ("sweeps",&["swept","trajectory","contact","zero_set"]),
    // the solid graph and what reads it
    ("graph",&["recipe","graph","section"]),
];

/// **The names of a higher layer still written** (`from`, `to`): each is a move #1079 owes.  An
/// entry here no longer written fails the suite, so the list is struck as the moves land.
const EXCEPTIONS: &[(&str,&str)] = &[
    ("affine","topo"),
    ("boolean","graph"),
    ("build","recipe"),
    ("cubic","build"),
    ("cubic","recipe"),
    ("enclose","ssi"),
    ("family","props"),
    ("family","topo"),
    ("geom","query"),
    ("geom","topo"),
    ("offset","recipe"),
    ("offset","step"),
    ("offset","swept"),
    ("offset","trajectory"),
    ("parallel","query"),
    ("parallel","topo"),
    ("pattern","step"),
    ("ssi","offset"),
    ("swept","graph"),
    ("swept","recipe"),
    ("swept","section"),
    ("topo","boolean"),
    ("topo","query"),
];

/// A token of Rust source, with its line: what the paths are read from.
#[derive(Clone,Debug,PartialEq)]
enum Tok { Ident(String),Path,Open,Close,Comma,Other }

/// The tokens of `src`, its comments, strings and character literals left out.
fn tokens(src: &str) -> Vec<(Tok,usize)> {
    let c: Vec<char> = src.chars().collect();
    let (mut out,mut i,mut line) = (Vec::new(),0,1);
    let ident = |ch: char| ch == '_' || ch.is_alphanumeric();
    while i < c.len() {
        let ch = c[i];
        let next = c.get(i+1).copied();
        if ch == '\n' { line += 1; i += 1; continue }
        if ch.is_whitespace() { i += 1; continue }
        // a line comment, a doc comment among them
        if ch == '/' && next == Some('/') { while i < c.len() && c[i] != '\n' { i += 1 } continue }
        // a block comment, nested
        if ch == '/' && next == Some('*') {
            let mut depth = 0;
            while i < c.len() {
                if c[i] == '/' && c.get(i+1) == Some(&'*') { depth += 1; i += 2; continue }
                if c[i] == '*' && c.get(i+1) == Some(&'/') { depth -= 1; i += 2; if depth == 0 { break } continue }
                if c[i] == '\n' { line += 1 }
                i += 1;
            }
            continue
        }
        // a raw string, `r"…"`, `r#"…"#`, `br#"…"#`
        let raw_at = if ch == 'r' { Some(i+1) } else if ch == 'b' && next == Some('r') { Some(i+2) } else { None };
        if let Some(mut j) = raw_at.filter(|_| i == 0 || !ident(c[i-1])) {
            let mut hashes = 0;
            while c.get(j) == Some(&'#') { hashes += 1; j += 1 }
            if c.get(j) == Some(&'"') {
                j += 1;
                loop {
                    if c[j] == '\n' { line += 1 }
                    if c[j] == '"' && (1..=hashes).all(|k| c.get(j+k) == Some(&'#')) { j += 1+hashes; break }
                    j += 1;
                }
                i = j;
                out.push((Tok::Other,line));
                continue
            }
        }
        // a string, `"…"` or `b"…"`
        if ch == '"' || (ch == 'b' && next == Some('"') && (i == 0 || !ident(c[i-1]))) {
            let mut j = if ch == 'b' { i+2 } else { i+1 };
            while c[j] != '"' {
                if c[j] == '\n' { line += 1 }
                j += if c[j] == '\\' { 2 } else { 1 };
            }
            i = j+1;
            out.push((Tok::Other,line));
            continue
        }
        // a character literal (`'a'`, `'\n'`, `'\u{2192}'`), and not a lifetime (`'a`)
        if ch == '\'' {
            let close = if next == Some('\\') { (i+3..c.len()).find(|&j| c[j] == '\'') }
                else if c.get(i+2) == Some(&'\'') { Some(i+2) } else { None };
            i = close.map_or(i+1,|j| j+1);
            out.push((Tok::Other,line));
            continue
        }
        if ident(ch) {
            let s = i;
            while i < c.len() && ident(c[i]) { i += 1 }
            out.push((Tok::Ident(c[s..i].iter().collect()),line));
            continue
        }
        if ch == ':' && next == Some(':') { out.push((Tok::Path,line)); i += 2; continue }
        out.push((match ch { '{' => Tok::Open,'}' => Tok::Close,',' => Tok::Comma,_ => Tok::Other },line));
        i += 1;
    }
    out
}

/// The top-level module each of `src`'s files belongs to, and how deep the file's own module
/// stands (`geom.rs` 1, `swept/closed.rs` 2, `util/mod.rs` 1).
fn files(src: &Path) -> Vec<(PathBuf,String,usize)> {
    fn walk(dir: &Path,out: &mut Vec<PathBuf>) {
        for e in std::fs::read_dir(dir).unwrap() {
            let p = e.unwrap().path();
            if p.is_dir() { walk(&p,out) } else if p.extension().is_some_and(|x| x == "rs") { out.push(p) }
        }
    }
    let mut all = Vec::new();
    walk(src,&mut all);
    all.sort();
    all.into_iter().filter_map(|p| {
        let rel = p.strip_prefix(src).unwrap().with_extension("");
        let mut parts: Vec<String> = rel.iter().map(|s| s.to_string_lossy().into_owned()).collect();
        if parts.last().is_some_and(|l| l == "mod") { parts.pop(); }
        if parts == ["lib"] { return None }
        Some((p,parts[0].clone(),parts.len()))
    }).collect()
}

/// **The crate's top-level modules a file names**, each with the line it is named on: every path
/// that climbs to the crate's root (`crate::`, as many `super::` as the module is deep) and the
/// first name after it, or each first name of the group it opens.
fn named(toks: &[(Tok,usize)],depth: usize) -> Vec<(String,usize)> {
    let mut out = Vec::new();
    // the brace depths at which an inline `mod m {` opened, each one module deeper
    let (mut inline,mut braces) = (Vec::<usize>::new(),0usize);
    let mut i = 0;
    while i < toks.len() {
        match &toks[i].0 {
            Tok::Open => {
                braces += 1;
                let opens_mod = i >= 2 && toks[i-2].0 == Tok::Ident("mod".into()) && matches!(toks[i-1].0,Tok::Ident(_));
                if opens_mod { inline.push(braces) }
            }
            Tok::Close => {
                if inline.last() == Some(&braces) { inline.pop(); }
                braces = braces.saturating_sub(1);
            }
            Tok::Ident(head) if (head == "crate" || head == "super") && toks.get(i+1).map(|t| &t.0) == Some(&Tok::Path) => {
                let deep = depth+inline.len();
                let mut j = i+2;
                let climbs = if head == "crate" { deep } else {
                    let mut k = 1;
                    while toks.get(j).map(|t| &t.0) == Some(&Tok::Ident("super".into())) && toks.get(j+1).map(|t| &t.0) == Some(&Tok::Path) {
                        k += 1;
                        j += 2;
                    }
                    k
                };
                if climbs >= deep {
                    match toks.get(j) {
                        Some((Tok::Ident(m),line)) => out.push((m.clone(),*line)),
                        Some((Tok::Open,_)) => {
                            // the group's first names, at its own depth
                            let (mut d,mut k,mut first) = (0,j,true);
                            while k < toks.len() {
                                match &toks[k] {
                                    (Tok::Open,_) => { d += 1; first = d == 1 }
                                    (Tok::Close,_) => { d -= 1; if d == 0 { break } }
                                    (Tok::Comma,_) => first = d == 1,
                                    (Tok::Ident(m),line) if first => { out.push((m.clone(),*line)); first = false }
                                    _ => first = false,
                                }
                                k += 1;
                            }
                        }
                        _ => {}
                    }
                }
                i = j;
                continue
            }
            _ => {}
        }
        i += 1;
    }
    out
}

/// Every name a module of the crate writes of another, as (from, to) with the places it is written.
fn uses() -> BTreeMap<(String,String),Vec<String>> {
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let modules: BTreeSet<String> = files(&src).into_iter().map(|(_,m,_)| m).collect();
    let mut out: BTreeMap<(String,String),Vec<String>> = BTreeMap::new();
    for (path,module,depth) in files(&src) {
        let text = std::fs::read_to_string(&path).unwrap();
        let at = path.strip_prefix(&src).unwrap().display().to_string();
        for (to,line) in named(&tokens(&text),depth) {
            if to != module && modules.contains(&to) {
                out.entry((module.clone(),to)).or_default().push(format!("{at}:{line}"));
            }
        }
    }
    out
}

fn layer_of() -> BTreeMap<&'static str,usize> {
    LAYERS.iter().enumerate().flat_map(|(k,(_,ms))| ms.iter().map(move |m| (*m,k))).collect()
}

/// Every module of the crate is placed in one layer, and every module a layer places is one.
#[test]
fn every_module_stands_in_one_layer() {
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let modules: BTreeSet<String> = files(&src).into_iter().map(|(_,m,_)| m).collect();
    let placed: Vec<&str> = LAYERS.iter().flat_map(|(_,ms)| ms.iter().copied()).collect();
    let once: BTreeSet<&str> = placed.iter().copied().collect();
    assert_eq!(once.len(),placed.len(),"a module placed twice");
    let unplaced: Vec<&String> = modules.iter().filter(|m| !once.contains(m.as_str())).collect();
    let gone: Vec<&&str> = once.iter().filter(|m| !modules.contains(**m)).collect();
    assert!(unplaced.is_empty(),"modules in no layer of tests/layers.rs: {unplaced:?}");
    assert!(gone.is_empty(),"layers place modules the crate does not have: {gone:?}");
}

/// **No module names one of a higher layer**, but for the exceptions listed — and every exception
/// listed is still written.
#[test]
fn no_module_names_a_higher_layer() {
    let layer = layer_of();
    let listed: BTreeSet<(&str,&str)> = EXCEPTIONS.iter().copied().collect();
    let (mut upward,mut seen) = (Vec::new(),BTreeSet::new());
    for ((from,to),at) in uses() {
        let (Some(&a),Some(&b)) = (layer.get(from.as_str()),layer.get(to.as_str())) else { continue };
        if b <= a { continue }
        if listed.contains(&(from.as_str(),to.as_str())) { seen.insert((from,to)); continue }
        upward.push(format!("{from} ({}) names {to} ({}) at {}",LAYERS[a].0,LAYERS[b].0,at.join(", ")));
    }
    let stale: Vec<&(&str,&str)> = EXCEPTIONS.iter().filter(|(a,b)| !seen.contains(&(a.to_string(),b.to_string()))).collect();
    assert!(upward.is_empty(),"names of a higher layer:\n{}",upward.join("\n"));
    assert!(stale.is_empty(),"exceptions no longer written, to strike from tests/layers.rs: {stale:?}");
}

/// The reader finds the paths it is for: a group's first names, `super` climbed to the root from a
/// file and from an inline module, and nothing in a comment, a string or a character.
#[test]
fn the_reader_finds_what_a_path_names() {
    let src = "use crate::{geom::{V,Box3},topo};\nuse super::boolean::Op;\n// crate::mesh\nlet s = \"crate::step\";\n\
        let c = '{'; fn f<'a>(x: &'a str) {}\nmod inner { use super::super::ssi; use super::query; }\nr#\"crate::json\"#;";
    let names: Vec<String> = named(&tokens(src),1).into_iter().map(|(m,_)| m).collect();
    assert_eq!(names,["geom","topo","boolean","ssi"]);
    let deeper: Vec<String> = named(&tokens("use super::trace; use super::super::geom; use crate::topo;"),2).into_iter().map(|(m,_)| m).collect();
    assert_eq!(deeper,["geom","topo"]);
}
