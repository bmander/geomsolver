//! **A document's unit names its bare numbers and nothing more** (#61 §3, §3.3): with every length
//! carrying its own unit, the document reads, solves and is judged the same under `unit mm` and
//! `unit in`, its numbers a 25.4th as many.
//!
//! A bare number is a length only where a slot takes it for one, since two operands never mix
//! (`Dim::fits`, `Dim::agree`).  So a document is brought to that form by giving each expression
//! that fills a slot its unit wherever the elaborator takes it so, which the document's own unit
//! cannot tell from the bare number.
//!
//! What is compared is what is said (each diagnostic's code), the starts where every one is given,
//! and the solution where the drawing leaves no freedom.  A document of parts in other files is
//! left out: a module's bare numbers are read in the unit of the document using it.

use std::collections::{BTreeMap, BTreeSet};

use gcs_core::model::{EntKind, Sketch};
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::syntax::Program;
use gcs_core::{modules, solve, syntax};
use crate::guarantees::{held_of, sampled};

/// The expressions `text` fills a slot with, outermost: what stands after an opening bracket, a
/// comma, a colon, `:=` or a comparison, up to where it closes.  Those that are a number alone come
/// first, so a name takes its unit from what it is defined as and not from each of its uses.
fn slots(text: &str) -> Vec<(usize, usize)> {
    let b = text.as_bytes();
    let (mut out, mut i) = (Vec::new(), 0);
    while i < b.len() {
        if b[i..].starts_with(b"//") {
            i = text[i..].find('\n').map_or(b.len(), |k| i + k);
            continue;
        }
        let opens = matches!(b[i], b'(' | b',' | b':' | b'=' | b'<' | b'>');
        let groups = b[i] == b'(' && groups(text, i);
        i += 1;
        if !opens || groups || matches!(b.get(i), Some(b'=')) {
            continue;
        }
        let from = i + text[i..].len() - text[i..].trim_start_matches(' ').len();
        let (mut depth, mut to) = (0, from);
        while to < b.len() {
            match b[to] {
                b'(' => depth += 1,
                b')' if depth == 0 => break,
                b')' => depth -= 1,
                b',' | b']' | b'}' | b'{' | b'=' | b'<' | b'>' | b':' if depth == 0 => break,
                b'\n' => break,
                b'/' if b[to..].starts_with(b"//") => break,
                b' ' if b[to..].starts_with(b" hint(") && depth == 0 => break,
                _ => {}
            }
            to += 1;
        }
        // (what stands before a colon is a slot's name)
        let label = b.get(to) == Some(&b':') && b.get(to + 1) != Some(&b'=');
        let said = text[from..to].trim_end();
        if !label && said.chars().any(|c| c.is_alphanumeric()) && !said.contains('"') {
            out.push((from, from + said.len()));
        }
    }
    let number = |&(a, z): &(usize, usize)| text[a..z].parse::<f64>().is_ok();
    let (mut first, rest): (Vec<_>, Vec<_>) = out.into_iter().partition(number);
    first.extend(rest);
    first
}

/// Whether the bracket at `at` is arithmetic's own, and opens no slot: `2 * (a + b)`, `sin(…)`.  A
/// place is written in one too, `== (0, 1)`, by its comma.
fn groups(text: &str, at: usize) -> bool {
    let before = text[..at].trim_end();
    let word = before.rsplit(|c: char| !(c.is_alphanumeric() || c == '_')).next().unwrap_or("");
    if ["sin", "cos", "tan", "sqrt", "abs", "min", "max", "asin", "acos", "atan", "atan2", "hypot"]
        .contains(&word) {
        return true;
    }
    let (mut depth, mut comma) = (0, false);
    for c in text[at + 1..].bytes() {
        match c {
            b'(' => depth += 1,
            b')' if depth == 0 => break,
            b')' => depth -= 1,
            b',' if depth == 0 => comma = true,
            _ => {}
        }
    }
    word.is_empty() && !comma && before.ends_with(['+', '-', '*', '/', '=', '(', ','])
}

/// `text` with each expression at `at` said in `unit`.
fn said_in(text: &str, at: &[(usize, usize)], unit: &str) -> String {
    let mut at = at.to_vec();
    at.sort();
    let mut out = text.to_string();
    for &(a, z) in at.iter().rev() {
        let with = match text[a..z].parse::<f64>() {
            Ok(_) => format!("{}{unit}", &text[a..z]),
            Err(_) => format!("({}) * 1{unit}", &text[a..z]),
        };
        out.replace_range(a..z, &with);
    }
    out
}

/// `text` read beside the modules `like` links, where it parses.
fn read(text: &str, like: &Program) -> Option<Elaborated> {
    let (mut p, errs) = syntax::parse(text);
    if !errs.is_empty() || !modules::relink(&mut p, like).is_empty() {
        return None;
    }
    Some(elaborate(&p))
}

fn values(sk: &Sketch) -> Vec<f64> {
    sk.params.iter().map(|p| p.value).collect()
}

/// `text` with every length it writes bare given `unit`, the document's own.
fn stated(text: &str, prog: &Program, e: &Elaborated, unit: &str) -> String {
    let same = |at: &[(usize, usize)]| {
        read(&said_in(text, at, unit), prog).is_some_and(|x| {
            let codes = |e: &Elaborated| e.diags.iter().map(|d| d.code.as_str()).collect::<Vec<_>>();
            let (a, b) = (values(&e.sketch), values(&x.sketch));
            codes(&x) == codes(e) && x.sketch.constraints.len() == e.sketch.constraints.len()
                && a.len() == b.len()
                && a.iter().zip(&b).all(|(p, q)| (p - q).abs() <= 1e-9 * (1.0 + p.abs()))
        })
    };
    let mut held: Vec<(usize, usize)> = Vec::new();
    let all = slots(text);
    let all = all.into_iter().filter(|&(a, _)| !silent(text, a));
    let (said, all): (Vec<_>, Vec<_>) = all.partition(|&(a, z)| has_unit(&text[a..z]));
    let numbers = all.iter().take_while(|&&(a, z)| text[a..z].parse::<f64>().is_ok()).count();
    settle(all[..numbers].to_vec(), &mut held, &same);
    // a name is a length once what it is defined as is: then what it is in has its unit, and only
    // the numbers it is added to want one
    let mut known: BTreeSet<&str> = held.iter().chain(&said)
        .filter_map(|h| defines(text, h.0)).collect();
    let mut rest = all[numbers..].to_vec();
    rest.sort();
    for at in rest {
        let said = &text[at.0..at.1];
        if known.iter().any(|n| mentions(said, n)) {
            settle(terms(text, at), &mut held, &same);
            known.extend(defines(text, at.0));
        } else {
            let had = held.len();
            settle(vec![at], &mut held, &same);
            if held.len() > had {
                known.extend(defines(text, at.0));
            }
        }
    }
    said_in(text, &held, unit)
}

/// `group` taken into `held` where the document stays the `same`, else by halves.
fn settle(group: Vec<(usize, usize)>, held: &mut Vec<(usize, usize)>,
          same: &impl Fn(&[(usize, usize)]) -> bool) {
    let mut asked = vec![group];
    while let Some(group) = asked.pop() {
        // (an expression within one that has its unit)
        let group: Vec<_> = group.into_iter()
            .filter(|g| !held.iter().any(|h| g.0 < h.1 && h.0 < g.1)).collect();
        let nested = group.iter().enumerate()
            .any(|(i, g)| group[..i].iter().any(|h| g.0 < h.1 && h.0 < g.1));
        if group.is_empty() {
            continue;
        }
        let tried: Vec<_> = held.iter().chain(&group).copied().collect();
        if !nested && same(&tried) {
            *held = tried;
        } else if group.len() > 1 {
            let (a, b) = group.split_at(group.len() / 2);
            asked.push(b.to_vec());
            asked.push(a.to_vec());
        }
    }
}

/// Whether a number in `text` carries a unit of length: `80mm`, `1' 6"`.
fn has_unit(text: &str) -> bool {
    let b = text.as_bytes();
    (1..b.len()).any(|i| b[i - 1].is_ascii_digit() && (b[i] == b'\''
        || b[i].is_ascii_alphabetic() && !["deg", "rad", "grad"].iter().any(|u| text[i..].starts_with(u))))
}

/// The name `text` defines by what stands at `at`: `w` of `w := 80`.
fn defines(text: &str, at: usize) -> Option<&str> {
    let line = &text[text[..at].rfind('\n').map_or(0, |k| k + 1)..at];
    let name = line.trim_end().strip_suffix(":=")?.trim().rsplit([' ', '{', ';']).next()?;
    (!name.is_empty()).then_some(name)
}

fn mentions(text: &str, name: &str) -> bool {
    text.split(|c: char| !(c.is_alphanumeric() || c == '_')).any(|w| w == name)
}

/// Whether what stands at `at` is no length and would not say so: a contact's place `t`, a copy's
/// index, and a `param` of no type, which is what its number is.
fn silent(text: &str, at: usize) -> bool {
    let before = &text[..at];
    let line = &before[before.rfind('\n').map_or(0, |k| k + 1)..];
    before.trim_end().ends_with("t ==") || line.rfind('[') > line.rfind(']')
        || line.trim_start().starts_with("param ") && line.trim_end().ends_with(":=")
        || defines(text, at).is_some_and(|n| indexes(text, n))
}

/// Whether `text` counts copies by `name`: `ti[name]`.
fn indexes(text: &str, name: &str) -> bool {
    text.split('[').skip(1).any(|t| mentions(t.split(']').next().unwrap_or(""), name))
}

/// The numbers written in a sum within `text[a..z]`.
fn terms(text: &str, (a, z): (usize, usize)) -> Vec<(usize, usize)> {
    let b = text.as_bytes();
    let mut out = Vec::new();
    let mut i = a;
    while i < z {
        let number = b[i].is_ascii_digit()
            && !(i > 0 && (b[i - 1].is_ascii_alphanumeric() || b"_.".contains(&b[i - 1])));
        if !number {
            i += 1;
            continue;
        }
        let mut to = i;
        while to < z && (b[to].is_ascii_digit() || b[to] == b'.') {
            to += 1;
        }
        let before = text[a..i].trim_end().chars().last();
        let after = text[to..z].trim_start().chars().next();
        let sum = |c: Option<char>| matches!(c, Some('+' | '-'));
        let edge = |c: Option<char>| matches!(c, None | Some('+' | '-' | '(' | ')' | ','));
        if (sum(before) || sum(after)) && edge(before) && edge(after) {
            out.push((i, to));
        }
        i = to.max(i + 1);
    }
    out
}

/// Where the points stand and how large the circles and arcs are, in millimetres.
fn lengths(e: &Elaborated, sk: &Sketch) -> BTreeMap<String, Vec<f64>> {
    let mm = sk.units.mm_per();
    e.map.said_each().into_iter().filter_map(|(r, n)| {
        let at = match r.kind {
            EntKind::Point => sk.world_point(r.i()).to_vec(),
            EntKind::Circle | EntKind::Arc => {
                sk.own_params(r).iter().map(|&p| sk.params[p as usize].value).collect()
            }
            _ => return None,
        };
        Some((n, at.into_iter().map(|v| v * mm).collect()))
    }).collect()
}

fn apart(a: &BTreeMap<String, Vec<f64>>, b: &BTreeMap<String, Vec<f64>>, tol: f64)
    -> Option<String> {
    let size = a.values().flatten().fold(1.0f64, |m, v| m.max(v.abs()));
    if a.len() != b.len() {
        return Some(format!("names {} things and not {}", b.len(), a.len()));
    }
    a.iter().find_map(|(n, v)| {
        let w = &b[n];
        let near = v.len() == w.len() && v.iter().zip(w).all(|(x, y)| (x - y).abs() <= tol * size);
        (!near).then(|| format!("puts `{n}` at {w:?} mm and not {v:?}"))
    })
}

fn in_inches(name: &str, prog: &Program, e: &Elaborated) -> Option<String> {
    let text = prog.text();
    // (a module's bare numbers are read in the unit of the document using it, whatever its own
    // `unit` line says, so a document of parts is not itself in inches until its parts are)
    let own = text.lines().filter_map(|l| l.strip_prefix("use "))
        .any(|m| m.split([' ', '.']).next() != Some("std"));
    if !text.contains("unit mm\n") || own {
        return None;
    }
    let mm = stated(text, prog, e, "mm");
    let inches = mm.replacen("unit mm\n", "unit in\n", 1);
    let show = |why: String| Some(match std::env::var("SHOW") {
        Ok(n) if n == name => format!("{why}\n{inches}"),
        _ => why,
    });
    let (Some(a), Some(b)) = (read(&mm, prog), read(&inches, prog)) else {
        return Some("does not read with its lengths' units written".into());
    };
    let codes = |e: &Elaborated| e.diags.iter()
        .map(|d| format!("{} {}", d.code.as_str(), d.message)).collect::<Vec<_>>();
    let (ca, cb) = (codes(&a), codes(&b));
    if ca.iter().map(|c| &c[..4]).ne(cb.iter().map(|c| &c[..4])) {
        let new: Vec<_> = cb.iter().filter(|m| !ca.contains(m)).take(2).collect();
        return show(format!("says {new:?} in inches, {} and not {}", cb.len(), ca.len()));
    }
    // (what is given no start stands at one of the core's own, a number of the document's unit,
    // and another start may read it: a document that leaves one unsaid is held to its solution)
    let starts = |e: &Elaborated| lengths(e, &e.sketch);
    let (sa, sb) = (starts(&a), starts(&b));
    let unsaid = sa.iter().filter_map(|(n, v)| Some((v, sb.get(n)?))).any(|(v, w)| {
        v.iter().zip(w).any(|(x, y)| *x != 0.0 && (y - x * 25.4).abs() <= 1e-9 * y.abs())
    });
    if let Some(m) = (!unsaid).then(|| apart(&sa, &sb, 1e-9)).flatten() {
        return show(format!("starts otherwise in inches: {m}"));
    }
    let (mut ka, mut kb) = (a.sketch.clone(), b.sketch.clone());
    let (ra, rb) = (solve::solve(&mut ka, Default::default()),
                    solve::solve(&mut kb, Default::default()));
    if ra.success != rb.success {
        return show(format!("solves: {} in inches and not {}", rb.success, ra.success));
    }
    if !ra.success {
        return None;
    }
    // (a drawing solved against a mesh is where it is to the mesh's own error)
    let tol = if text.contains("scenario ") { 1e-3 } else { 1e-6 };
    let other = apart(&lengths(&a, &ka), &lengths(&b, &kb), tol)?;
    // (one with a freedom left rests where the solve's shortest steps leave it, and a step weighs a
    // length in the document's unit against a direction in none)
    if gcs_core::diagnose::diagnose(&mut ka, Default::default()).dof > 0 {
        return None;
    }
    show(format!("solved in inches, {other}"))
}

#[test]
fn a_document_in_inches_is_the_document() {
    held_of(sampled, in_inches);
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, five minutes: the heavy documents")]
fn every_document_in_inches_is_the_document() {
    held_of(|at, name| !sampled(at, name), in_inches);
}
