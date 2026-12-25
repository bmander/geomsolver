//! A tool whose own faces slide along themselves as it sweeps (#1401): a box turned about an axis its
//! ends are square to. Its ends touch every point they pass over for a stretch of the roll, so no
//! contact time is theirs, and the ring's outer wall is drawn by an upright *edge* of the box, which is
//! on no face's carrier. Its edges are read off the field whole, however long the roll is.
use gcs_core::{solid::{self,FieldMesher,MaterialField},*};

fn source(roll: &str) -> String { format!("\
unit mm
use std
use std.solids
use std.place (vertical)
use std.shapes
use std.motion (turns)
in std.front {{
  construction stem := vertical line(std.origin, hint((0, 10)))
  length(10mm) stem
}}
in std.top {{
  a := point hint((20, 0))
  fix((20mm, 0mm)) a
  asq := std.shapes.CenteredRectangle(a, w: 10mm, h: 10mm)
}}
tool := solid(std.solids.Prism(face(asq.loop), from: 0mm, to: 10mm))
turn := frame
turn turns(1) stem
swept := solid({{ p | some t in (0deg, {roll}): p in tool at(under: turn) t }})
") }

/// The rolls #1401 was measured over, and some between them, in degrees.
const ROLLS: [f64;29] = [60.,90.,120.,150.,180.,200.,210.,240.,250.,270.,300.,330.,350.,360.,370.,380.,390.,400.,410.,420.,
    430.,450.,480.,500.,540.,600.,630.,660.,720.];

/// The ring's inner radius (the box's inner face, square to its middle) and its outer one (the box's
/// outer upright edges).
fn radii() -> (f64,f64) { (15.,650f64.sqrt()) }

/// The volume swept by `roll` degrees: at each radius the box covers an angle either side of its middle
/// — as far as its inner face at the smallest radii, then its sides — and the sweep that and the roll,
/// up to a whole turn.
fn exact(roll: f64) -> f64 {
    let (lo,hi) = radii();
    let n = 200_000;
    let tau = std::f64::consts::TAU;
    let length = |r: f64| r*tau.min(roll.to_radians()+2.*(15./r).min(1.).acos().min((5./r).asin()));
    10.*(hi-lo)/n as f64*(0..n).map(|k| length(lo+(hi-lo)*(k as f64+0.5)/n as f64)).sum::<f64>()
}

/// How many edges the swept solid has, how many of them closed. Short of a turn a box's twelve: at each
/// end the inner rim, the outer and two sides, and four uprights — as many where the two ends' sides
/// have come to cross, a corner there for each they lost. Then the outer gap closes (the box covers
/// 22.6 degrees at the outer rim), leaving the notch between the two inner faces: an outer rim and an
/// inner one round the notch at each end, and its upright. From a whole turn, a ring's four rims.
fn edges(roll: f64) -> (usize,usize) {
    match roll {
        r if r < 337. => (12,0),
        r if r < 360. => (5,2),
        _ => (4,4),
    }
}

/// `swept`, solved.
fn swept(roll: f64) -> (model::Sketch,usize) {
    let (mut p,_) = crate::common::parse(&source(&format!("{roll}deg")));
    assert!(modules::link(&mut p,&mut library::resolve).is_empty());
    let mut e = program::elaborate(&p);
    assert!(e.ok(),"{:?}",e.diags);
    assert!(solve::solve(&mut e.sketch,Default::default()).success);
    let i = e.map.ent_named("swept").unwrap().i();
    (e.sketch,i)
}

/// **Every roll's edges are found, each once and whole, and lie on the solid's.** The curves the mesher
/// protects, counted: as fragments there were 74 at 400 degrees, and none of the outer rims.
fn whole(rolls: &[f64]) {
    let wrong: Vec<String> = par::map(rolls,|&roll| {
        let (sk,i) = swept(roll);
        let field = MaterialField::read(&sk,i,1e-9).unwrap();
        // as the mesher finds them: a coarse pass with no edge protected, and the creases it crosses
        let criteria = delaunay::refine::Criteria {facet_size:0.9,facet_distance:0.05,facet_angle:25.,edge_size:0.9,
            bisection:3e-4,max_points:500_000,normal_angle:45.};
        let (centre,radius) = ([0.,0.,5.],27.);
        let (near,within,coarse) = solid::field_first_pass(&field,&criteria,centre,radius);
        let f = field.clone();
        let mut first = delaunay::refine::Progressive::new(Box::new(move |p| f.side(p)),near,within,Vec::new(),coarse);
        while !first.step(usize::MAX).unwrap() {}
        let curves = solid::field_creases(&field,&first.snapshot(),&criteria,centre,radius);
        let closed = curves.iter().filter(|c| c[0] == c[c.len()-1]).count();
        // a rim round the inner notch ends at the corner it starts from: closed, and no ring
        let rings = curves.iter().filter(|c| c[0] == c[c.len()-1]
            && c.iter().all(|p| { let r = p[0].hypot(p[1]); (r-radii().0).abs() < 1e-5 || (r-radii().1).abs() < 1e-5 })).count();
        let (n,want) = edges(roll);
        let off = curves.iter().flatten().map(|&p| field.query(p,&mut solid::Query {accuracy:1e-10,relative:0.,
            ..solid::Query::at(p)}).value.abs()).fold(0.,f64::max);
        let good = curves.len() == n && rings == want && off < 1e-7;
        (!good).then(|| format!("{roll} degrees: {} curves for {n}, {rings} rings for {want} ({closed} closed), {off:e} off",curves.len()))
    }).into_iter().flatten().collect();
    assert!(wrong.is_empty(),"{wrong:#?}");
}

#[test]
fn a_box_that_slides_along_its_own_ends_has_its_edges_whole() { whole(&[90.,330.,350.,360.,400.,540.]) }

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 29 sweeps' edges")]
fn a_box_that_slides_along_its_own_ends_has_its_edges_whole_at_every_roll() { whole(&ROLLS) }

/// The mesh of the sweep by `roll`: closed, every facet's edge one other's the other way about, its
/// volume the exact one's to a thousandth and its shape the solid's (the chords are inside the round walls).
fn drawn(roll: f64) -> Option<String> {
    let (sk,i) = swept(roll);
    let s = match FieldMesher::new(&sk,i).unwrap().finish() { Ok(s) => s,Err(e) => return Some(format!("{roll} degrees: {e}")) };
    let mut sides = std::collections::BTreeMap::new();
    for t in &s.triangles { for k in 0..3 { *sides.entry((t[k],t[(k+1)%3])).or_insert(0) += 1; } }
    let open = sides.iter().filter(|(&(a,b),&n)| n != 1 || sides.get(&(b,a)) != Some(&1)).count();
    let volume: f64 = s.triangles.iter().map(|t| {
        let [a,b,c] = t.map(|i| s.vertices[i as usize]);
        (a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0]))/6.
    }).sum();
    let exact = exact(roll);
    // a ball's surface short of the roll the box's own inner corners meet at, a ring's past it
    let euler = s.vertices.len() as i64-sides.len() as i64/2+s.triangles.len() as i64;
    let good = !s.provisional && open == 0 && euler == (if roll < 323. { 2 } else { 0 }) && (volume-exact).abs() < 1e-3*exact;
    (!good).then(|| format!("{roll} degrees: {open} open edges, Euler {euler}, volume {volume} for {exact}, provisional {}",s.provisional))
}

/// **It is drawn whatever the roll**: the two #1401 found refused, one of each kind of solid, and the
/// rest in the slow tier.
#[test]
fn a_box_turned_is_drawn_at_the_rolls_that_were_refused() {
    let wrong: Vec<String> = par::map(&[90.,350.,400.,540.],|&r| drawn(r)).into_iter().flatten().collect();
    assert!(wrong.is_empty(),"{wrong:#?}");
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 29 sweeps meshed")]
fn a_box_turned_is_drawn_at_every_roll() {
    let wrong: Vec<String> = par::map(&ROLLS,|&r| drawn(r)).into_iter().flatten().collect();
    assert!(wrong.is_empty(),"{wrong:#?}");
}

/// **The field is read as closely as it is asked to be where a tool's edge touches**: the least over the
/// roll is a corner there, not a parabola's, one face falling through it and the other rising.
#[test]
fn the_field_where_an_edge_touches_is_read_to_its_accuracy() {
    let (sk,i) = swept(90.);
    let field = MaterialField::read(&sk,i,1e-9).unwrap();
    let r = radii().1;
    for k in 0..200 {
        let a = (k as f64*0.4+0.123f64).to_radians();
        let p = [r*a.cos(),r*a.sin(),5.];
        let v = field.query(p,&mut solid::Query {accuracy:1e-10,relative:0.,..solid::Query::at(p)}).value;
        assert!(v.abs() < 2e-10,"at {:.3} degrees the wall reads {v:e}",a.to_degrees());
    }
}
