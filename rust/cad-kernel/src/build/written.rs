//! **A profile as a writer writes it** (`Section`, its `Edge`s and their `Stroke`s: millimetres, its
//! numbers as they stand, an arc's angles and a normal unnormalised), which `Profile::of` reads, and
//! how its numbers are written (`Writer`).
//!
//! How a recipe's numbers are written (`solid::cad`): in millimetres, about the world's origin or
//! about another. A kernel building a solid far from the world's origin builds it about its own
//! instead (`solid::cad::recipe_about`), where a double still carries the solid's sizes (a part at
//! 1e9 mm is good to 1e-7 mm there). Every writer of a node writes its points through one `Writer`,
//! so a node is written about the origin asked for as it is written at all.
use crate::geom::V;

/// `scale` millimetres a model unit, and — where a recipe is written about another origin than the
/// world's — that origin (millimetres): every point the recipe carries less `about`, every direction
/// as it was, and a point that only places a plane or a line (a profile's origin, a revolution's)
/// put where its plane or line comes nearest the new origin: moved within it, it says the same, and
/// the frames built about it keep parameters of the solid's own size.
#[derive(Clone,Copy,Debug)]
pub struct Writer { pub scale: f64,pub about: Option<V> }

impl Writer {
    /// About the world's origin.
    pub fn world(scale: f64) -> Writer { Writer {scale,about:None} }
    /// About `about` (millimetres).
    pub fn about(scale: f64,about: V) -> Writer { Writer {scale,about:Some(about)} }
    /// A point already in millimetres, about the origin written about.
    pub fn moved(&self,p: V) -> V {
        match self.about { Some(by) => std::array::from_fn(|k| p[k]-by[k]),None => p }
    }
    /// A point of the model (its units), written.
    pub fn point(&self,p: V) -> V { self.moved(p.map(|x| x*self.scale)) }
    /// A length of the model (its units), written.
    pub fn length(&self,x: f64) -> f64 { x*self.scale }
    /// The point (millimetres) placing the plane through `o` square to `normal`, written.
    pub fn plane_origin(&self,o: V,normal: V) -> V { self.nearest(o,normal,true) }
    /// The point (millimetres) placing the line through `o` along `along`, written.
    pub fn line_origin(&self,o: V,along: V) -> V { self.nearest(o,along,false) }
    /// `o` put where the plane through it square to `d` (or the line through it along `d`) comes
    /// nearest the origin written about; `o` itself, unmoved, where `d` is nothing.
    fn nearest(&self,o: V,d: V,plane: bool) -> V {
        let Some(by) = self.about else { return o };
        let moved: V = std::array::from_fn(|k| o[k]-by[k]);
        let dd: f64 = d.iter().map(|x| x*x).sum();
        if !(dd > 0.) { return o }
        let t = (0..3).map(|k| moved[k]*d[k]).sum::<f64>()/dd;
        std::array::from_fn(|k| if plane { t*d[k] } else { moved[k]-t*d[k] })
    }
    /// A row-major 3x4 placement (its translation in millimetres), written: about the origin written
    /// about, `t + R by − by`.
    pub fn matrix(&self,m: [f64;12]) -> [f64;12] {
        let mut moved = m;
        if let Some(by) = self.about {
            for r in 0..3 { moved[4*r+3] = m[4*r+3]+(0..3).map(|c| m[4*r+c]*by[c]).sum::<f64>()-by[r]; }
        }
        moved
    }
}

/// A profile as a recipe writes it (millimetres): its plane, through `origin` square to `normal`
/// (as written, not made unit), and its loops of edges in written order.
#[derive(Clone,Debug)]
pub struct Section { pub origin: V,pub normal: V,pub loops: Vec<Vec<Edge>> }

/// An edge of a section, and its name (the face a sweep makes of it), empty where unnamed.
#[derive(Clone,Debug)]
pub struct Edge { pub name: String,pub shape: Stroke }

/// An edge's curve as written: a line, a circle (an arc from the first of `angles` to the second,
/// radians about `normal` from `x_dir`, where it has them) or a B-spline (rational where weighed).
#[derive(Clone,Debug)]
pub enum Stroke {
    Line { start: V,end: V },
    Circle { center: V,normal: V,x_dir: V,radius: f64,angles: Option<[f64;2]> },
    BSpline { degree: usize,knots: Vec<f64>,poles: Vec<V>,weights: Option<Vec<f64>> },
    /// A point's path under a planar motion of turns and slides, exactly (#721 F1d,
    /// `trochoid::Trochoid`): its plane's `origin`, `x_dir` and `y_dir`, each term `[re a, im a, re b,
    /// im b, ω]` of `(a + b t) e^{iωt}` there, and the stretch of `t` it runs over.
    Trochoid { origin: V,x_dir: V,y_dir: V,terms: Vec<[f64;5]>,span: [f64;2] },
}

/// A profile's cubic B-spline edge as a recipe writes it: its knots and its poles lifted into space
/// (millimetres).
pub fn bspline_edge(poles: &[(f64,f64)],knots: &[f64],lift: &dyn Fn((f64,f64)) -> [f64;3]) -> Stroke {
    Stroke::BSpline {degree:crate::cubic::DEGREE,knots:knots.to_vec(),poles:poles.iter().map(|&c| lift(c)).collect(),weights:None}
}
