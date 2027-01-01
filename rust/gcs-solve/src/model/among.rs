//! **That no two of a drawing's solids share material** (#1894): what `claim clear pump` says.  One
//! statement for every pair, since nobody writes three thousand clearances or knows beforehand which
//! pair will go wrong.  It is judged by the check of every pair there is (`clear::Checking`), touching
//! being no sharing and a pair that may share by a claim of its own held to that one.

use super::{Sketch, Sweep};

/// Solids no two of which are to share material.
#[derive(Clone, Debug)]
pub struct ClearAmong {
    /// What it is said of, as the document names it: `pump`, `[lid.body, base.body]`, or nothing,
    /// the whole drawing's or the whole of the instance `inside`.
    pub said: String,
    /// The instance it stands in and is said of the whole of, as the document names it.
    pub inside: Option<String>,
    /// The solids named one by one, each itself whatever else is made of it.
    pub named: Vec<u32>,
    /// The solids an instance named holds: of them, the parts (`solids`).
    pub held: Vec<u32>,
    /// Whether it is said of the whole drawing.
    pub whole: bool,
    pub over: Option<Sweep>,
    pub stmt: u32,
}

impl ClearAmong {
    /// **The solids it is read of**, by index, each once: those named, and of the drawing or an
    /// instance the parts (`model::objects`), so no solid that is construction or that another is
    /// made of, a cutter or a body's stock, whose material is that other's.
    pub fn solids(&self, sk: &Sketch) -> Vec<usize> {
        let mut out: Vec<usize> = self.named.iter().map(|&i| i as usize).collect();
        if self.whole || !self.held.is_empty() {
            out.extend(super::objects(sk).into_iter()
                .filter(|&i| self.whole || self.held.contains(&(i as u32))));
        }
        out.sort_unstable();
        out.dedup();
        out.retain(|&i| i < sk.solids.len());
        out
    }

    /// What is said, in the document's words: `claim clear pump`, `claim over t in (0, 90): clear
    /// pump`, `claim clear, all of pump` where it stands in the instance.
    pub fn text(&self) -> String {
        let over = self.over.as_ref().map_or(String::new(), |s| format!("over {} in ({}, {}): ",
            s.name(), crate::vocab::num(s.from()), crate::vocab::num(s.to())));
        let of = match &self.inside {
            Some(at) => format!(", all of {at}"),
            None if self.said.is_empty() => String::new(),
            None => format!(" {}", self.said),
        };
        format!("claim {over}clear{of}")
    }
}

// Object file schema.
crate::record!(ClearAmong { said, inside, named, held, whole, over, stmt });
