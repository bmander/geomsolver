//! Presentation: what a drawing *looks* like, which is a separate statement from what it **is**.
//!
//! Model geometry has typed construction and centerline roles. The renderer exposes these
//! as fixed selectors alongside entity kinds; authored `.svd` rules choose their ink.
//! Arbitrary presentation classes remain an internal renderer and legacy JSON facility.
//! Neither roles nor styles add solver parameters or constraints.
//!
//! **Lengths in a sheet are screen pixels**, never world units, which is the rule the codebase
//! already follows for everything drawn at a constant size (callout figures go through `unit`
//! for the same reason).  A dashed line does not change its dash pattern when you zoom.

use crate::model::{EntRef, Sketch};
use std::collections::BTreeMap;

pub use crate::vocab::Classes;

/// What a class looks like.
///
/// `None` is *says nothing*, which is what makes the cascade work: a later class overrides only
/// the properties it states, so `class centerline heavy` keeps the centreline's dash and colour
/// and takes the heavy weight.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Style {
    /// Screen pixels, as `setLineDash` / `stroke-dasharray` take them.  Empty or absent is solid.
    pub dash: Option<Vec<f64>>,
    /// Stroke weight, in screen pixels.
    pub width: Option<f64>,
    /// `#rrggbb`.
    pub color: Option<String>,
    /// `display: none | inline | geometry` — see `Display`.
    pub display: Option<Display>,
    /// `hatch: ANGLE SPACING` (#315): how a section fills the face its cut leaves — the lines'
    /// angle from the page's x, degrees counter-clockwise, and their pitch, millimetres of paper.
    /// Empty is no hatching, as an empty `dash` is a solid line.
    pub hatch: Option<Vec<f64>>,
}

/// What `display` says is drawn (§13.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Display {
    /// Not drawn at all; a dimension is neither laid out nor picked.
    None,
    /// Drawn — and, from a later class, drawn again after an earlier class hid it.
    Inline,
    /// Drawn, but never dimensioned: a phantom position is geometry only.  An entity under it
    /// is shown; a dimension whose statement carries it is not.
    Geometry,
}

impl Display {
    pub fn parse(s: &str) -> Option<Display> {
        Some(match s {
            "none" => Display::None,
            "inline" => Display::Inline,
            "geometry" => Display::Geometry,
            _ => return None,
        })
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Display::None => "none",
            Display::Inline => "inline",
            Display::Geometry => "geometry",
        }
    }
}

impl Style {
    /// Lay `other` over this one: what it states wins, what it leaves out does not.
    pub fn over(&mut self, other: &Style) {
        if let Some(d) = &other.dash {
            self.dash = Some(d.clone());
        }
        if let Some(w) = other.width {
            self.width = Some(w);
        }
        if let Some(c) = &other.color {
            self.color = Some(c.clone());
        }
        if let Some(d) = other.display {
            self.display = Some(d);
        }
        if let Some(h) = &other.hatch {
            self.hatch = Some(h.clone());
        }
    }

    /// Whether what carries this style is drawn at all.
    pub fn shown(&self) -> bool {
        self.display != Some(Display::None)
    }

    /// Whether a dimension whose statement carries this style is laid out: not under `none`,
    /// and not under `geometry` either.
    pub fn dimensioned(&self) -> bool {
        !matches!(self.display, Some(Display::None) | Some(Display::Geometry))
    }

    /// One property, by the name a `style` block writes.  `false` is a property the sheet cannot
    /// use — a name it does not know, *or* a value it cannot read — which is not an error,
    /// exactly as an unmatched class is not.
    ///
    /// A value it cannot read is dropped rather than stored, because a half-stated property is
    /// worse than an absent one: `color:` with nothing after it stored `Some("")`, and an empty
    /// string is not nullish, so it travelled all the way to `ctx.fillStyle`, which ignores an
    /// assignment it cannot parse and leaves the previous colour standing.  Every dimension's
    /// label came out drawn in the background colour.  `None` already means *says nothing*, and
    /// that is what a value with no reading says.
    ///
    /// `dash` is the one that keeps an empty list: "empty or absent is solid" is what the field
    /// documents, so `dash:` states solid and has a reading of its own.
    /// The property names this style actually states, in the order `set` reads them.
    ///
    /// One table, for `Ty::parse`'s reason: a `StyleRule` lifted out of a `Sketch` has no source
    /// to have said what it said, so what it prints is what the `Style` holds — and a fourth
    /// property would otherwise parse, cascade and paint while silently never printing back.
    pub fn stated(&self) -> Vec<&'static str> {
        let mut out = Vec::with_capacity(3);
        if self.dash.is_some() {
            out.push("dash");
        }
        if self.width.is_some() {
            out.push("width");
        }
        if self.color.is_some() {
            out.push("color");
        }
        if self.display.is_some() {
            out.push("display");
        }
        out
    }

    /// Whether `prop` is a property a sheet can state at all — as against one it can state
    /// but was given no reading for, which `set` alone cannot tell apart.
    pub fn knows(prop: &str) -> bool {
        matches!(prop, "dash" | "width" | "color" | "display")
    }

    pub fn set(&mut self, prop: &str, values: &[f64], text: &str) -> bool {
        match prop {
            "dash" => self.dash = Some(values.to_vec()),
            "width" if !values.is_empty() => self.width = Some(values[0]),
            "color" if !text.is_empty() => self.color = Some(text.to_string()),
            // CSS's words, and one of the draughtsman's: `none` hides, `inline` shows again —
            // which a later class needs a way to say, since `None` is *says nothing* — and
            // `geometry` draws without dimensioning
            "display" => match Display::parse(text) {
                Some(d) => self.display = Some(d),
                None => return false,
            },
            _ => return false,
        }
        true
    }
}

/// A document's sheet: what each class looks like.
pub type Sheet = BTreeMap<String, Style>;

/// The rules the implementation ships, which a document may override.
///
/// Geometry roles expose fixed selectors here. Their default ink is presentation;
/// their identity is stored independently on the sketch (`semantics::GeometryRoles`).
pub fn base() -> Sheet {
    let mut s = Sheet::new();
    let rule = |dash: Option<Vec<f64>>, width: Option<f64>, color: Option<&str>| Style {
        dash,
        width,
        color: color.map(str::to_string),
        ..Style::default()
    };
    // Reference geometry remains visible in the editor; authored sheets hide it by default.
    s.insert("construction".into(), rule(Some(vec![7.0, 4.0]), None, None));
    // A dimension callout's ink, and nothing about its *figure*: the extension lines, the heads,
    // the label's box and the hit test are geometry, laid out by `callout.rs` in world units so
    // that every front end agrees where the figure is (issue #14).  What is presentational there
    // is the ink it is stroked in, which is here.
    //
    // These are what makes a *placement* fit to stay on its statement (§13.1): a class is a rule
    // many statements share, and everything a callout shares is in these three rules.  What is
    // left on the statement is the one pair of numbers that is about that statement alone.
    s.insert("dimension".into(), rule(None, Some(1.0), Some("#0f6f7a")));
    // **A derived picture's three classes** (§6.11).  A view of a solid is drawn in the ink the
    // sheet gives them, and a document that already styles `.hidden` — every part sheet does —
    // gets its dashes with nothing added.  Each states only what its class *adds*, the rule the
    // whole cascade rests on: `.visible` is the plain outline and says nothing, so one
    // `style .hidden { width: 2 }` cannot come out thick on half a drawing.
    s.insert("hidden".into(), rule(Some(vec![4.0, 3.0]), None, Some("#7a7a7a")));
    s.insert("centerline".into(), rule(Some(vec![12.0, 3.0, 2.0, 3.0]), Some(0.75), Some("#718096")));
    s.insert("section".into(), rule(None, Some(1.6), None));
    // a claimed dimension — the draughtsman's reference dimension, which `callout.rs` draws
    // parenthesised.  Lighter than a controlling one, because it does not control.
    //
    // **Only the difference.**  A reference dimension *is* a dimension, so it is drawn with both
    // classes and this rule says the one thing that is not shared: the lighter ink.  Restating
    // the weight here would make `.reference` a complete rule rather than a modifier, and a
    // document that said `style .dimension { width: 2 }` would get thick controlling dimensions
    // and thin claimed ones — a split drawing, from a sheet that named neither.
    s.insert("reference".into(), rule(None, None, Some("#7aa7ad")));
    // a dimension's extension and witness lines: finer dashes than reference geometry, being
    // annotation rather than something the sketch is made of
    s.insert("extension".into(), rule(Some(vec![4.0, 3.0]), None, None));
    // a plane's datum glyph — an arm from its origin along `u` and a tick along `v`
    // (`plane::glyph`).  Fine and light: it is a label on the drawing, not a line of the
    // object.  The kind carries the class itself (`EntKind::implicit_class`), so a
    // document's own `style .plane` rule overrides this one without the declaration saying so.
    s.insert("plane".into(), rule(Some(vec![2.0, 3.0]), Some(0.75), Some("#8a8a8a")));
    // A face's generated boundary is hidden unless the document overrides `.closure` (§6.8).
    s.insert(
        "closure".into(),
        Style { display: Some(Display::None), ..Style::default() },
    );
    s
}

/// What a class list comes to: the base sheet under the document's, each cascaded in written
/// order.
///
/// **Two layers, not one interleaved pass.**  What a document says beats what the implementation
/// ships, whichever class it happens to be written on — the rule CSS states between an author
/// sheet and the user agent's, and the reason the base sheet is describable as being *under* the
/// document's at all.  Resolved a class at a time (base, sheet, base, sheet), a later class's
/// shipped rule would override an earlier class's *stated* one: `class dimension reference` with
/// `style .dimension { color: #b00020 }` came back the base `.reference` teal, so the one
/// document rule anybody would write to recolour their callouts recoloured half of them.
///
/// An unmatched class simply has no rule, exactly as in CSS — which is also what makes paste
/// work, since a figure copied out of a document with a sheet keeps its class names and picks up
/// whatever the destination says about them, or nothing.
pub fn resolve(sheet: &Sheet, classes: &Classes) -> Style {
    // the shipped rules never change, and this runs once per entity per repaint and twice per
    // callout in the SVG export — rebuilding four rules and their names each time is work no
    // caller asked for
    static BASE: std::sync::OnceLock<Sheet> = std::sync::OnceLock::new();
    let mut out = Style::default();
    for layer in [BASE.get_or_init(base), sheet] {
        for c in &classes.0 {
            if let Some(r) = layer.get(c) {
                out.over(r);
            }
        }
    }
    out
}

/// A sketch's sheet, kept on it as its `presentation` (`model::Annex`).  The model carries the
/// sheet and never reads it; what it is, how it is written and how a class list is resolved
/// against it are this module's (#409, step 5).  A trait, because the sketch is the solver's
/// (`gcs-solve`) and the sheet the language's: a crate adds no method to another's type (step 7).
pub trait Presented {
    /// The document's sheet: what each class looks like.  Empty until elaboration sets one.
    fn sheet(&self) -> &Sheet;

    /// The whole sheet, replaced.  Elaboration's write path, and the other half of the epoch.
    fn set_sheet(&mut self, sheet: Sheet);

    /// What an entity is drawn with: the base sheet under the document's, cascaded over its
    /// classes.  **The core resolves; a front end strokes what it is handed** — the same seam
    /// `callout.rs` and `curve::tessellate` sit on, so every front end draws one drawing alike.
    fn style_of(&self, e: EntRef) -> Style;

    /// What a *named* class list comes to, spelled as a declaration spells one: `"dimension"`,
    /// or `"dimension reference"`.  The drawing's chrome asks this — a dimension callout is not
    /// an entity and carries no class of its own, but its ink is shared by every callout in the
    /// document, which is exactly what a class is for.
    ///
    /// A list rather than one name because a claimed dimension *is* a dimension: it takes the
    /// shared rule and then the one that says how it differs, which is how a caller gets a
    /// document's `style .dimension` on a reference dimension too.
    fn style_named(&self, classes: &str) -> Style;
}

impl Presented for Sketch {
    fn sheet(&self) -> &Sheet {
        static EMPTY: Sheet = Sheet::new();
        self.presentation.get::<Sheet>().unwrap_or(&EMPTY)
    }

    fn set_sheet(&mut self, sheet: Sheet) {
        self.presentation.set(sheet);
        self.style_epoch = self.style_epoch.wrapping_add(1);
    }

    fn style_of(&self, e: EntRef) -> Style {
        // a kind may carry a class it was never given — a plane's datum glyph is `.plane` —
        // under whatever the declaration says, so the document's rule still wins
        let mut classes = self.class_of(e);
        if let Some(c) = e.kind.implicit_class() {
            classes.0.insert(0, c.to_string());
        }
        resolve(self.sheet(), &classes)
    }

    fn style_named(&self, classes: &str) -> Style {
        let list = Classes(classes.split_whitespace().map(str::to_string).collect());
        resolve(self.sheet(), &list)
    }
}

// Object file schema.
crate::choice!(Display { None, Inline, Geometry });
crate::record!(Style { dash, width, color, display, hatch });
