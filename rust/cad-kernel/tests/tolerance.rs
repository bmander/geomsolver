//! **A tolerance is passed in, and a bar is named** (#1082): an arrangement's tolerance is one value
//! made at the door (`tolerant::Tol`), whose reaches are its methods, and the operations layer
//! writes no exponent literal outside a `const` with its reason written above it — a bar is a reach
//! of the tolerance, one of `util::part`'s numbers, or a constant of its own module.  The gate is
//! read from the source, as the layers are (`layers::LAYERS`).
use crate::layers::{files,tokens,Tok,LAYERS};
use cad_kernel::tolerant::{Tol,FLAT,ON_CURVE};
use std::collections::BTreeSet;
use std::path::Path;

/// The lines of `src` holding an exponent literal (`1e-9`, `2.5E3`), read off its tokens
/// (`layers::tokens`: comments, strings and characters left out).
fn exponents(src: &str) -> BTreeSet<usize> {
    let toks = tokens(src);
    let digit = |s: &str| s.starts_with(|c: char| c.is_ascii_digit());
    let mut out = BTreeSet::new();
    for (k,(t,line)) in toks.iter().enumerate() {
        let Tok::Ident(s) = t else { continue };
        if !digit(s) || s.starts_with("0x") || s.starts_with("0b") || s.starts_with("0o") { continue }
        // `1e3`, the `5E3` of `2.5E3`: the exponent's digits in the number's token
        let whole = s.find(['e','E']).is_some_and(|i| digit(&s[i+1..]));
        // `1e-9`: the exponent's sign a token of its own, its digits the next
        let signed = s.ends_with(['e','E'])
            && s[..s.len()-1].chars().all(|c| c.is_ascii_digit() || c == '_')
            && toks.get(k+1).is_some_and(|t| t.0 == Tok::Other)
            && matches!(toks.get(k+2),Some((Tok::Ident(d),_)) if digit(d));
        if whole || signed { out.insert(*line); }
    }
    out
}

/// Every exponent literal of the operations layer outside a documented `const`: `file:line`.
fn unnamed() -> Vec<String> {
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let operations = LAYERS.iter().find(|l| l.0 == "operations").unwrap().1;
    let mut out = Vec::new();
    for (path,module,_) in files(&src).into_iter().filter(|f| operations.contains(&f.1.as_str())) {
        let text = std::fs::read_to_string(&path).unwrap();
        let raw: Vec<&str> = text.lines().collect();
        for k in exponents(&text).into_iter().map(|line| line-1) {
            let item = raw[k].trim_start();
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
    let found = |s: &str| exponents(s).len();
    assert_eq!(found("let x = 1e-9*y;\nlet z = 2.5E3;\nlet w = 1E+3;"),3);
    assert_eq!(found("let x = a1e3+v2e3; // 1e-9\nlet s = \"1e-9\";"),0);
    assert_eq!(found("let x = 0x1e3;\nlet y = 1-9;\nlet v = vec![0usize;2];"),0);
    assert_eq!(found("/* 1e-9 /* 1e3 */ */ let c = 'e';\nlet r = r#\"1e-9 \" 1e3\"#;"),0);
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
