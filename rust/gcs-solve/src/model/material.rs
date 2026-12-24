//! **A material** (#510 P3): what a solid is made of, as the document states it.
//!
//! `steel := material(E: 200GPa, nu: 0.3, rho: 7850kg / 1m^3, yield: 250MPa)` and `arm :=
//! solid(sec, depth: 4mm) of steel`.  A model value the analysis of #510 will read (a frame's
//! stiffness, a mode's mass, a factor of safety); nothing reads one yet.  Its properties are
//! kept in **SI** — pascals, kilograms a cubic metre — whatever the document's unit, since what
//! a material is does not change with the unit a drawing is dimensioned in (`Units::to_si`).

use crate::units::{Dim, Units};
use std::collections::BTreeMap;

/// A property a material may state.  Each is optional: a material states what its analyses need,
/// and an analysis that needs one it does not state says so where it is asked.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Property {
    /// Young's modulus, a pressure.
    E,
    /// Poisson's ratio, a plain number.
    Nu,
    /// Density, a mass over a volume.
    Rho,
    /// Yield strength, a pressure.
    Yield,
    /// The strength in tension of a material that breaks rather than yields, a pressure.
    Tension,
    /// Its strength in compression, a pressure, positive.
    Compression,
}

impl Property {
    pub const ALL: [Property; 6] = [Property::E, Property::Nu, Property::Rho, Property::Yield,
                                    Property::Tension, Property::Compression];

    /// How the language spells it: the label a `material(…)` gives it, and its JSON key.
    pub fn name(self) -> &'static str {
        match self {
            Property::E => "E",
            Property::Nu => "nu",
            Property::Rho => "rho",
            Property::Yield => "yield",
            Property::Tension => "tension",
            Property::Compression => "compression",
        }
    }

    /// The property `s` names, or the complaint that it names none.
    pub fn named(s: &str) -> Result<Property, String> {
        Property::ALL.into_iter().find(|p| p.name() == s)
            .ok_or_else(|| format!("`{s}` is no property of a material: {}, or `{FAILS}`, how it \
                                    fails", Property::names()))
    }

    /// What a reader calls it.
    pub fn what(self) -> &'static str {
        match self {
            Property::E => "Young's modulus",
            Property::Nu => "Poisson's ratio",
            Property::Rho => "a density",
            Property::Yield => "a yield strength",
            Property::Tension => "a strength in tension",
            Property::Compression => "a strength in compression",
        }
    }

    pub fn dim(self) -> Dim {
        match self {
            Property::Nu => Dim::SCALAR,
            Property::Rho => Dim::DENSITY,
            _ => Dim::PRESSURE,
        }
    }

    /// The property's names, for a complaint about one that is none of them.
    pub fn names() -> String {
        let ns: Vec<String> = Property::ALL.iter().map(|p| format!("`{}`", p.name())).collect();
        ns.join(", ")
    }

    /// A value worked out in the document's units, `dim` what it came to, as this property in SI
    /// — or why it is none.  **A bare number is refused where the property has a dimension**: a
    /// length slot reads one in the document's unit, but the document's unit of pressure is a
    /// kilogram a millimetre-second², which no one means by `200000`, so the text says its unit.
    pub fn read(self, value: f64, dim: Dim, units: Units) -> Result<f64, String> {
        let want = self.dim();
        if dim.is_scalar() && !want.is_scalar() {
            return Err(format!("`{}` is {}, {}: a bare number says no unit, so write one ({})",
                               self.name(), self.what(), want.name(), self.example()));
        }
        dim.require(want, self.name())?;
        let si = units.to_si(value, want);
        self.admits(si)?;
        Ok(si)
    }

    /// A value written as a person writes it, for a complaint.
    fn example(self) -> &'static str {
        match self {
            Property::E => "`200GPa`",
            Property::Nu => "`0.3`",
            Property::Rho => "`7850kg / 1m^3`",
            Property::Yield | Property::Tension => "`250MPa`",
            Property::Compression => "`700MPa`",
        }
    }

    /// Whether an SI value is one this property may take: a stiffness, a density and a strength
    /// are positive, and Poisson's ratio of an isotropic solid lies in (-1, 0.5) — at 0.5 it is
    /// incompressible and its bulk modulus infinite.
    pub fn admits(self, v: f64) -> Result<(), String> {
        let ok = v.is_finite() && match self {
            Property::Nu => v > -1.0 && v < 0.5,
            _ => v > 0.0,
        };
        if ok {
            return Ok(());
        }
        Err(match self {
            Property::Nu => format!("`nu` is Poisson's ratio, which lies between -1 and 0.5, and \
                                     this is {}", self.text(v)),
            _ => format!("`{}` is {}, which is positive, and this is {}", self.name(),
                         self.what(), self.text(v)),
        })
    }

    /// An SI value as Solvent writes it, `200GPa`, `0.3`, `7850kg / 1m^3`: what a program lifted
    /// from a sketch states (`program::to_program`), each figure shortest round-trip.
    pub fn source(self, v: f64) -> String {
        self.spell(v, crate::vocab::num, "kg / 1m^3")
    }

    /// An SI value as a reader reads it: `200GPa`, `0.3`, `7850kg/m^3` — to twelve figures, which
    /// is a report's to round, since `7850kg / 1m^3` worked out in millimetres comes back a hair
    /// under 7850 (the value kept is the value worked out).
    pub fn text(self, v: f64) -> String {
        self.spell(v, |v| crate::json::fmt_g(v, 12), "kg/m^3")
    }

    /// An SI value with its unit, a pressure under the largest prefix it reaches: `source` and
    /// `text`, which differ in how a figure is written and how a density's unit is.
    fn spell(self, v: f64, num: impl Fn(f64) -> String, density: &str) -> String {
        match self {
            Property::Nu => num(v),
            Property::Rho => format!("{}{density}", num(v)),
            _ => {
                let prefixed = [(1e9, "GPa"), (1e6, "MPa"), (1e3, "kPa")];
                match prefixed.iter().find(|(per, _)| v.abs() >= *per) {
                    Some((per, unit)) => format!("{}{unit}", num(v / per)),
                    None => format!("{}Pa", num(v)),
                }
            }
        }
    }
}

/// The member of a `material(…)` that says how it fails, a word and no number.
pub const FAILS: &str = "fails";

/// **How a material fails** (#510): the stress at a point its strengths are compared with,
/// `material(yield: 250MPa, fails: tresca)`.  The material's and not a requirement's: `safety`
/// reads it of whatever is made of it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Criterion {
    /// The energy of the change of shape: the yield over the von Mises stress.  What a material
    /// stating no criterion is read by.
    #[default]
    VonMises,
    /// The greatest shear: the yield over the greatest principal stress less the least.
    Tresca,
    /// Coulomb and Mohr's, of a material weaker in tension than in compression: the greatest
    /// principal stress spends its share of `tension`, the least its share of `compression`.
    Mohr,
}

impl Criterion {
    pub const ALL: [Criterion; 3] = [Criterion::VonMises, Criterion::Tresca, Criterion::Mohr];

    /// The word the language and the JSON write.
    pub fn word(self) -> &'static str {
        match self {
            Criterion::VonMises => "vonmises",
            Criterion::Tresca => "tresca",
            Criterion::Mohr => "mohr",
        }
    }

    /// The criterion `s` names, or the complaint that it names none.
    pub fn named(s: &str) -> Result<Criterion, String> {
        Criterion::ALL.into_iter().find(|c| c.word() == s).ok_or_else(|| {
            let [a, b, c] = Criterion::ALL.map(Criterion::word);
            format!("`{FAILS}` says how a material fails, `{a}`, `{b}` or `{c}`, and `{s}` is \
                     none of them")
        })
    }

    /// Its strengths read off a material by `read` — or `read`'s words for one it does not state.
    pub fn strengths<E>(self, mut read: impl FnMut(Property) -> Result<f64, E>)
        -> Result<Strength, E>
    {
        Ok(match self {
            Criterion::VonMises => Strength::VonMises(read(Property::Yield)?),
            Criterion::Tresca => Strength::Tresca(read(Property::Yield)?),
            Criterion::Mohr => Strength::Mohr {
                tension: read(Property::Tension)?,
                compression: read(Property::Compression)?,
            },
        })
    }
}

/// A criterion with the strengths it reads, in the units of the stresses it is asked of.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Strength {
    VonMises(f64),
    Tresca(f64),
    Mohr { tension: f64, compression: f64 },
}

impl Strength {
    /// **The factor of safety at a stress** `(σx, σy, σz, τyz, τxz, τxy)`: how many times over it
    /// may grow before the material fails — infinite where it never does.
    pub fn factor(self, s: [f64; 6]) -> f64 {
        match self {
            Strength::VonMises(yields) => yields / von_mises(s),
            Strength::Tresca(yields) => {
                let [least, _, most] = principal(s);
                yields / (most - least)
            }
            Strength::Mohr { tension, compression } => {
                let [least, _, most] = principal(s);
                1.0 / (most.max(0.0) / tension + (-least).max(0.0) / compression)
            }
        }
    }
}

/// **The von Mises stress** of `(σx, σy, σz, τyz, τxz, τxy)`.
pub fn von_mises(s: [f64; 6]) -> f64 {
    let (dx, dy, dz) = (s[0] - s[1], s[1] - s[2], s[2] - s[0]);
    (0.5 * (dx * dx + dy * dy + dz * dz) + 3.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5])).sqrt()
}

/// **The principal stresses** of `(σx, σy, σz, τyz, τxz, τxy)`, the least first.
pub fn principal(s: [f64; 6]) -> [f64; 3] {
    let m = crate::linalg::Mat {
        rows: 3,
        cols: 3,
        data: vec![s[0], s[5], s[4], s[5], s[1], s[3], s[4], s[3], s[2]],
    };
    let e = crate::linalg::sym_eigenvalues(&m);
    [e[0], e[1], e[2]]
}

/// **What a solid is made of** (#510 P3): a name and the properties stated of it, in SI.  Held by
/// `Sketch::materials` under its name, which a solid made of it names (`SolidE::material`).
#[derive(Clone, Debug, PartialEq)]
pub struct Material {
    /// What the document calls it, absolute: `steel`, or `P0.steel` inside an instance.
    pub name: String,
    /// What is stated, each in SI, every one admitted (`Property::admits`).
    pub props: BTreeMap<Property, f64>,
    /// How it fails: von Mises' where the document does not say.
    pub fails: Criterion,
}

impl Material {
    /// A material stating `props` (SI), or why it is none: one that states nothing, or a value no
    /// property takes.
    pub fn new(name: impl Into<String>, props: BTreeMap<Property, f64>)
        -> Result<Material, String> {
        let name = name.into();
        if props.is_empty() {
            return Err(format!("`{name}` states no property: a material says what it is made \
                                of, {}", Property::names()));
        }
        for (&p, &v) in &props {
            p.admits(v)?;
        }
        Ok(Material { name, props, fails: Criterion::default() })
    }

    /// It, failing by `fails`.
    pub fn failing(self, fails: Criterion) -> Material {
        Material { fails, ..self }
    }

    /// A property, in SI, where the material states it.
    pub fn get(&self, p: Property) -> Option<f64> {
        self.props.get(&p).copied()
    }

    /// It, as a reader reads it: `steel: E 200GPa, nu 0.3, rho 7850kg/m^3, yield 250MPa`, and
    /// `fails tresca` where it fails by another criterion than von Mises'.
    pub fn text(&self) -> String {
        let mut parts: Vec<String> =
            self.props.iter().map(|(p, &v)| format!("{} {}", p.name(), p.text(v))).collect();
        if self.fails != Criterion::default() {
            parts.push(format!("{FAILS} {}", self.fails.word()));
        }
        format!("{}: {}", self.name, parts.join(", "))
    }
}

// Object file schema.
crate::record!(Material { name, props, fails });
crate::choice!(Property { E, Nu, Rho, Yield, Tension, Compression });
crate::choice!(Criterion { VonMises, Tresca, Mohr });
