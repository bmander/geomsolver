//! **A tolerance is passed in, and a bar is named** (#1082): an arrangement's tolerance is one value
//! made at the door (`tolerant::Tol`), whose reaches are its methods, and the operations layer
//! writes no exponent literal outside a `const` with its reason written above it — a bar is a reach
//! of the tolerance, one of `util::part`'s numbers, or a constant of its own module.  The gate is
//! read from the source, as the layers are (`layers::LAYERS`).
use crate::layers::{files,LAYERS};
use cad_kernel::tolerant::{Tol,FLAT,ON_CURVE};
use std::path::Path;

/// The source of `src` with its comments, strings and characters blanked, line for line.
fn code(src: &str) -> String {
    let c: Vec<char> = src.chars().collect();
    let mut out = String::with_capacity(src.len());
    let mut i = 0;
    let blank = |out: &mut String,ch: char| out.push(if ch == '\n' { '\n' } else { ' ' });
    while i < c.len() {
        let (ch,next) = (c[i],c.get(i+1).copied());
        if ch == '/' && next == Some('/') {
            while i < c.len() && c[i] != '\n' { blank(&mut out,c[i]); i += 1 }
        } else if ch == '/' && next == Some('*') {
            let mut depth = 0;
            while i < c.len() {
                if c[i] == '/' && c.get(i+1) == Some(&'*') { depth += 1; out.push_str("  "); i += 2; continue }
                if c[i] == '*' && c.get(i+1) == Some(&'/') { depth -= 1; out.push_str("  "); i += 2; if depth == 0 { break } continue }
                blank(&mut out,c[i]); i += 1;
            }
        } else if ch == '"' {
            out.push(' '); i += 1;
            while c[i] != '"' { if c[i] == '\\' { blank(&mut out,c[i]); i += 1 } blank(&mut out,c[i]); i += 1 }
            out.push(' '); i += 1;
        } else if ch == '\'' && c.get(i+2) == Some(&'\'') {
            out.push_str("   "); i += 3;
        } else if ch == '\'' && next == Some('\\') {
            while c[i+1] != '\'' { out.push(' '); i += 1 }
            out.push_str("  "); i += 2;
        } else { out.push(ch); i += 1 }
    }
    out
}

/// The exponent literals of a line of code (`1e-9`, `2.5E3`): where each starts.
fn exponents(line: &str) -> Vec<usize> {
    let b = line.as_bytes();
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let starts = b[i].is_ascii_digit() && (i == 0 || !(b[i-1].is_ascii_alphanumeric() || b[i-1] == b'_' || b[i-1] == b'.'));
        if !starts { i += 1; continue }
        let start = i;
        while i < b.len() && (b[i].is_ascii_digit() || b[i] == b'_' || b[i] == b'.') { i += 1 }
        if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
            let mut j = i+1;
            if j < b.len() && (b[j] == b'-' || b[j] == b'+') { j += 1 }
            if j < b.len() && b[j].is_ascii_digit() { out.push(start) }
        }
        while i < b.len() && (b[i].is_ascii_alphanumeric() || b[i] == b'_') { i += 1 }
    }
    out
}

/// Every exponent literal of the operations layer outside a documented `const`: `file:line`.
fn unnamed() -> Vec<String> {
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let operations = LAYERS.iter().find(|l| l.0 == "operations").unwrap().1;
    let mut out = Vec::new();
    for (path,module,_) in files(&src).into_iter().filter(|f| operations.contains(&f.1.as_str())) {
        let raw = std::fs::read_to_string(&path).unwrap();
        let raw: Vec<&str> = raw.lines().collect();
        let code = code(&raw.join("\n"));
        for (k,line) in code.lines().enumerate() {
            if exponents(line).is_empty() { continue }
            let item = line.trim_start();
            let item = item.strip_prefix("pub(crate) ").or(item.strip_prefix("pub ")).unwrap_or(item);
            // a const, with a doc comment above it (attributes between)
            let documented = item.starts_with("const ") && raw[..k].iter().rev().map(|l| l.trim())
                .find(|l| !l.starts_with("#[")).is_some_and(|l| l.starts_with("///"));
            if !documented { out.push(format!("{module}: {}:{}",path.strip_prefix(&src).unwrap().display(),k+1)) }
        }
    }
    out
}

/// **No exponent literal in the operations layer outside a documented `const`**: a bar is a
/// reach of the tolerance (`Tol`), a number of `util::part`, or a constant with its reason.
#[test]
fn no_exponent_literal_in_the_operations_layer_outside_a_documented_const() {
    let unnamed = unnamed();
    assert!(unnamed.is_empty(),"exponent literals outside a documented const:\n{}",unnamed.join("\n"));
}

/// **The gate sees what it looks for**: an exponent literal in code, and none in a comment, a
/// string or a name.
#[test]
fn the_gate_sees_exponents_in_code_alone() {
    let found = |s: &str| exponents(&code(s)).len();
    assert_eq!(found("let x = 1e-9*y+2.5E3;"),2);
    assert_eq!(found("let x = a1e3+v2e3; // 1e-9\nlet s = \"1e-9\";"),0);
    assert_eq!(found("let x = 0x1e3;"),0);
    assert_eq!(found("/* 1e-9 /* 1e3 */ */ let c = 'e';"),0);
}

/// **A reach is the product it names**, the same bits: the rules' reaches of a tolerance are its
/// length times their numbers, so naming them changed no result.
#[test]
fn a_reach_is_the_product_it_names() {
    for length in [1e-9,3.7e-7,1e-6,2.5e-3,0.1] {
        let tol = Tol::new(length);
        assert_eq!(tol.length().to_bits(),length.to_bits());
        assert_eq!(tol.on_curve().to_bits(),(ON_CURVE*length).to_bits());
        assert_eq!(tol.on_curve().to_bits(),(8.*length).to_bits());
        assert_eq!(tol.flat().to_bits(),(FLAT*length).to_bits());
        assert_eq!(tol.near().to_bits(),(1e3*length).to_bits());
        assert_eq!(tol.root().to_bits(),(length*1e-3).to_bits());
        assert_eq!(tol.fit().to_bits(),(length/4.).to_bits());
        assert_eq!(tol.on_meeting(0.5).to_bits(),(8.*length/0.5).to_bits());
        assert_eq!(Tol::of_size(1.,length).length(),length.max(cad_kernel::geom::tolerance(1.)));
    }
}
