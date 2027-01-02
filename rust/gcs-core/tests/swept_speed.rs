//! **What makes an exact swept cut quick, and reads as the long way did**: a spline's foot found
//! from its spans' Bézier forms, a field's side of a level read without the operands it does not
//! need, a cone's step read where the pair meets, a prism of whole circles turned as its section,
//! and a closed instance's swept gear built once for every copy of it.
use crate::common::build;
use gcs_core::rng::Rng;

type V = [f64; 3];

const PLATE: &str = "\
unit mm
use std
use std.place (horizontal, vertical)
use std.solids (cut, union, common)
in std.front {
a := point
b := point hint((60, 0))
c := point hint((60, 30))
d := point hint((40, 30))
e := point hint((20, 30))
f := point hint((0, 30))
m := point
fix((0, 0)) a
fix((30, 30)) m
a distance(60) b
b distance(30) c
a distance(30) f
ab := line(a, b)
bc := line(b, c)
cd := line(c, d)
notch := arc(center: m, start: e, end: d) hint(r: 10)
ef := line(e, f)
fa := line(f, a)
horizontal ab
vertical bc
horizontal cd
horizontal ef
vertical fa
radius(10) notch
h := point
fix((45, 12)) h
hole := circle(center: h) hint(r: 5)
radius(5) hole
o := point
z := point
fix((0, 0)) o
fix((0, 10)) z
ax := line(o, z)
}
plate := solid(std.solids.Prism(face(ab, bc, cd, notch, ef, fa), from: -8mm, to: 0))
bore := solid(std.solids.Prism(face(hole), from: -10mm, to: 2mm))
bore cut plate
turn := frame
ax coincident(sense: same) turn.axis; fix(ratio == 1, advance == 0mm) turn
moved := plate at(under: turn) 40deg
both := solid(plate)
moved union both
";

/// **A field's side of a level is its value's** (`SpatialField::below`): a notched, bored plate
/// and its turned copy united — arcs, holes, a placement and every Boolean — a pierced sphere and
/// the hypoid pinion's blank turned from their meridians (whose side is the profile's own, which
/// measures only the edges within the level), read at points all about them, at levels either
/// side of zero, says what comparing the value says.
#[test]
fn a_fields_side_of_a_level_is_what_its_value_says() {
    let mut e = build(PLATE);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let mut rng = Rng::new(0xf1e1d);
    for name in ["plate", "both"] {
        let i = e.map.ent_named(name).unwrap().i();
        let f = gcs_core::solid::SpatialField::read(&e.sketch, i, 1e-10).unwrap();
        let mut sides = [0; 2];
        for _ in 0..4000 {
            let p: V = [rng.uniform(-5., 65.), rng.uniform(-12., 12.), rng.uniform(-5., 35.)];
            let t = [-3., -1e-3, 0., 1e-3, 2.][rng.uniform(0., 5.) as usize % 5];
            let below = f.below(p, t);
            assert_eq!(below, f.value(p) < t, "`{name}` at {p:?} against {t}: {}", f.value(p));
            sides[usize::from(below)] += 1;
        }
        assert!(sides.iter().all(|&n| n > 100), "{sides:?}");
    }
    // revolved fields, read by their meridian profile's own side: a sphere turned from a half disc
    // less a prism through it, and the hypoid pinion's blank, its meridian's relief two conics
    let ball = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../examples/pierced_sphere.sv")).unwrap();
    let mut ball = build(&ball);
    assert!(gcs_core::solve::solve(&mut ball.sketch, Default::default()).success);
    let gears = fixtures::gear::read_as_configured();
    for (e, name) in [(&ball, "part"), (&gears, "pair.pinion_blank.material")] {
        let i = e.map.ent_named(name).unwrap().i();
        let f = gcs_core::solid::SpatialField::read(&e.sketch, i, 1e-10).unwrap();
        // within the material's support, grown a little (a loose box about a thin ring)
        let support = f.support_bounds().unwrap().unwrap().map(|x| x.bounds());
        let mut sides = [0; 2];
        for _ in 0..40000 {
            let p: V = std::array::from_fn(|k| rng.uniform(support[k][0] - 2., support[k][1] + 2.));
            let t = [-3., -1e-3, 0., 1e-3, 2.][rng.uniform(0., 5.) as usize % 5];
            let below = f.below(p, t);
            assert_eq!(below, f.value(p) < t, "`{name}` at {p:?} against {t}: {}", f.value(p));
            sides[usize::from(below)] += 1;
        }
        assert!(sides.iter().all(|&n| n > 100), "`{name}`: {sides:?}");
    }
}

/// **A turned conic's field holds its values over any box, and a point's to its rounding**
/// (`profile::Wall::conic`): the hypoid pinion's blank, its meridian's end relief two conics, read
/// over boxes from a point's to a few millimetres' about its surface — each enclosure holds the
/// field at points sampled in it, and a point's is within a few nanometres of its value. Each
/// conic's bound reads its pieces nearest first by their control triangles, whose gaps fall with
/// the square of their size; read by discs, a point's box halved a band of pieces to the deepest.
#[test]
fn a_turned_conics_field_holds_its_values_over_any_box() {
    use gcs_core::interval::Interval as I;
    let gears = fixtures::gear::read_as_configured();
    let i = gears.map.ent_named("pair.pinion_blank.material").unwrap().i();
    let f = gcs_core::solid::SpatialField::read(&gears.sketch, i, 1e-10).unwrap();
    let support = f.support_bounds().unwrap().unwrap().map(|x| x.bounds());
    let mut rng = Rng::new(0xc0ffee);
    let (mut near, mut points) = (0, 0);
    for _ in 0..200000 {
        let c: V = std::array::from_fn(|k| rng.uniform(support[k][0], support[k][1]));
        // about the surface: where the field is within a few millimetres of nought
        if f.value(c).abs() > 3. { continue }
        near += 1;
        let half = [0., 1e-9, 1e-4, 1e-2, 0.5, 2.][rng.uniform(0., 6.) as usize % 6];
        let bx: [I; 3] = std::array::from_fn(|k| I::new(c[k] - half, c[k] + half).unwrap());
        let [lo, hi] = f.bounds(bx).unwrap().bounds();
        for _ in 0..8 {
            let p: V = std::array::from_fn(|k| c[k] + rng.uniform(-half, half));
            let v = f.value(p);
            assert!(v >= lo - 1e-9 && v <= hi + 1e-9, "at {p:?} in {c:?} ± {half}: {v} outside [{lo}, {hi}]");
        }
        if half == 0. {
            points += 1;
            assert!(hi - lo <= 1e-8, "a point's enclosure at {c:?}: [{lo}, {hi}]");
        }
    }
    assert!(near > 500 && points > 50, "{near} boxes, {points} points");
}

/// **A prism of whole circles about the line is turned as its section** (`Recipe::meridian`): a
/// bored disc chamfered at both faces, as a gear's blank is, is built from its meridian, with the
/// volume and the faces' names its Booleans' build has.
#[test]
fn a_prism_of_whole_circles_is_the_turn_of_its_section() {
    let src = "\
unit mm
use std
use std.solids (cut, union, common)
use std.place (vertical, on_v, raised)
use std.sets
in std.front {
  construction spindle := vertical line(std.origin, hint((0, 10)))
  length(10mm) spindle
}
in std.top {
  tip := circle(center: std.top.origin) hint(r: 20)
  radius(20mm) tip
  hole := circle(center: std.top.origin) hint(r: 3)
  radius(3mm) hole
  top_at := point hint((0, 19))
  top_at on_v(d: 19mm) std.top
  bottom_at := point hint((0, 25))
  bottom_at on_v(d: 25mm) std.top
}
disc := solid(std.solids.Prism(face(tip, holes: hole), from: 0mm, to: 6mm))
top_q := point
top_q raised(d: 6mm, along: std.z) top_at
bottom_q := point
bottom_q raised(d: 6mm, along: std.z) bottom_at
top_cone := std.sets.ConeThrough(spindle, top_q, lean: -45deg)
bottom_cone := std.sets.ConeThrough(spindle, bottom_q, lean: 45deg)
bicone := { p | p in top_cone; p in bottom_cone }
construction chamfers := solid(bicone)
chamfers common disc
";
    let mut e = build(src);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let disc = e.map.ent_named("disc").unwrap().i();
    let recipe = gcs_core::solid::cad::recipe_static(&e.sketch, disc).unwrap();
    let read = &recipe.recipe;
    let (turned, _, _) = read.meridian([1., 0., 0.]).unwrap_or_else(|e| panic!("{e:?}"));
    let built = read.build().unwrap();
    let volume = gcs_core::brep::props::volume;
    assert!((volume(&turned) - volume(&built)).abs() < 1e-9 * volume(&built), "{} against {}", volume(&turned), volume(&built));
    let names = |b: &gcs_core::brep::topo::Brep| b.faces().iter().map(|f| f.name.clone()).collect::<std::collections::BTreeSet<_>>();
    assert_eq!(names(&turned), names(&built));
}

/// A closed rack-cut spur, twenty teeth of module 1.5, its tooth spaces the rack's sweep turned a
/// pitch at a time, drawn about its own origin to be seated where it is wanted.
const SPURS: &str = "\
unit mm
use std
use std.solids (cut, union, common)
use std.place (vertical, coords, on_v, raised, seats)
use std.motion (turns, slides)
component Spur(N: Int, m: Length, z1: Length) gives (gear: solid) {
  R := m * N / 2
  hw := pi * m / 4
  reach := sqrt((R + m) ^ 2 - (R - 1.25 * m) ^ 2) + hw + 1.5 * m * tan(20deg)
  window := reach / R * 1rad
  in std.front {
    construction spindle := vertical line(std.origin, hint((0, 10)))
    length(10mm) spindle
  }
  in std.top {
    construction rack_line := line(hint((10, R)), hint((0, R)))
    rack_line.p1 coords(du: 10mm, dv: R) std.top
    rack_line.p2 on_v(d: R) std.top
    a := point hint((-hw - 1.5 * m * tan(20deg), R + 1.5 * m))
    b := point hint((-hw + 1.25 * m * tan(20deg), R - 1.25 * m))
    c := point hint((hw - 1.25 * m * tan(20deg), R - 1.25 * m))
    d := point hint((hw + 1.5 * m * tan(20deg), R + 1.5 * m))
    a coords(du: -hw - 1.5 * m * tan(20deg), dv: R + 1.5 * m) std.top
    b coords(du: -hw + 1.25 * m * tan(20deg), dv: R - 1.25 * m) std.top
    c coords(du: hw - 1.25 * m * tan(20deg), dv: R - 1.25 * m) std.top
    d coords(du: hw + 1.5 * m * tan(20deg), dv: R + 1.5 * m) std.top
    rack_tooth := face(a, b, c, d, -> close)
    tip := circle(center: std.top.origin) hint(r: R + m)
    radius(R + m) tip
    hole := circle(center: std.top.origin) hint(r: 3)
    radius(3mm) hole
  }
  construction tooth := solid(std.solids.Prism(rack_tooth, from: -1mm, to: z1 + 1mm))
  blank_turn := frame
  blank_turn turns(1) spindle
  rack := frame
  rack slides(2 * pi * R) rack_line
  index := frame
  index turns(1) spindle
  construction gear := solid(std.solids.Prism(face(tip, holes: hole), from: 0mm, to: z1))
  construction space := solid({ p | some t in (-window, window): p in tooth at(under: rack, seen_from: blank_turn) t })
  space cut gear
  repeat N - 1 as j {
    turned := space at(under: index) ((j + 1) * 360deg / N)
    turned cut gear
  }
}
a := Spur(N: 20, m: 1.5mm, z1: 6mm)
b := Spur(N: 20, m: 1.5mm, z1: 6mm)
a_at := point
a_at raised(d: -40mm, along: std.y) std.origin
a seats(turn: 0deg, up: std.z, east: std.x) a_at
b_at := point
b_at raised(d: 40mm, along: std.x) std.origin
b seats(turn: 15deg, up: std.z, east: std.x) b_at
";

/// **Two closed instances of one swept gear are one build** (`Sketch::bound_where`, #566): the
/// second's exact B-rep is the first's moved where it stands — said so — its faces named in its
/// own instance, with the first's volume, and its mesh agrees with its own material field.
#[test]
fn two_closed_instances_of_a_swept_gear_are_built_once_and_placed() {
    use gcs_core::brep::{export, sweep::Say};
    let mut e = build(SPURS);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let (a, b) = (e.map.ent_named("a.gear").unwrap().i(), e.map.ent_named("b.gear").unwrap().i());
    let said = std::sync::Mutex::new(Vec::<String>::new());
    let say = Say { stage: &|l: &str| said.lock().unwrap().push(l.to_string()), mark: &|_| {} };
    assert_eq!(e.sketch.bound_where(b, true).map(|bound| bound.rep), Some(a));
    let first = export::exact(&e.sketch, a, None, None, &say).unwrap_or_else(|r| panic!("refused at {:?}: {}", r.stage, r.message));
    said.lock().unwrap().clear();
    let second = export::exact(&e.sketch, b, None, None, &say).unwrap_or_else(|r| panic!("refused at {:?}: {}", r.stage, r.message));
    assert!(said.lock().unwrap().iter().any(|l| l.contains("is `a.gear` placed")), "{:?}", said.lock().unwrap());
    assert!(second.solid.faces().iter().all(|f| !f.name.joined().starts_with("a.")), "a face of the copy keeps the first's name");
    let volume = gcs_core::brep::props::volume;
    assert!((volume(&first.solid) - volume(&second.solid)).abs() < 1e-9 * volume(&first.solid));
    export::stl(&e.sketch, b, &second, None, &say).unwrap_or_else(|r| panic!("the copy's STL refused at {:?}: {}", r.stage, r.message));
}

/// **A swept gear a statement outside its component has changed is its own** (#1948), to the export
/// and to a page alike: its hole filled by a plug of its own instance, joined from outside.
#[test]
fn a_swept_gear_changed_from_outside_is_placed_from_no_other() {
    let plugged = SPURS.replace("gives (gear: solid)", "gives (gear: solid, plug: solid)")
        .replace("  space cut gear\n", "  construction plug := solid(std.solids.Prism(face(hole), \
        from: 0mm, to: z1))\n  space cut gear\n");
    assert_ne!(plugged, SPURS);
    let of = |said: &str| {
        let e = build(&format!("{plugged}{said}"));
        let (a, b) = (e.map.ent_named("a.gear").unwrap().i(), e.map.ent_named("b.gear").unwrap().i());
        (e.sketch.bound_where(b, true).map(|x| x.rep == a), e.sketch.copied(b).map(|x| x.rep == a), e.sketch.job_of(b) == a)
    };
    assert_eq!(of(""), (Some(true), Some(true), true));
    for said in ["a.plug union a.gear\n", "b.plug union b.gear\n"] { assert_eq!(of(said), (None, None, false)); }
    assert_eq!(of("a.plug union a.gear\nb.plug union b.gear\n"), (Some(true), Some(true), true));
}

/// `SPURS`'s gear made in three instances given different turns, each seated by its own, and each
/// instance's then carried by a motion of its own: what each says is a body of its stock alone, and
/// what is shown of it is that placed — with one placed twice, and one the document only says.
fn planets() -> String {
    let (component, _) = SPURS.split_once("a := Spur(").unwrap();
    format!("{component}\
component Planet(rot: Angle) gives (gear: solid) {{
  hub := point
  hub raised(d: -40mm, along: std.y) std.origin
  g := Spur(N: 20, m: 1.5mm, z1: 6mm)
  g seats(turn: rot, up: std.z, east: std.x) hub
  construction gear := solid(g.gear)
}}
in std.front {{
  construction post := vertical line(std.origin, hint((0, 10)))
  length(10mm) post
}}
orbit := frame
orbit turns(1) post
lift := frame
lift slides(360mm) post
one := Planet(rot: 0deg)
two := Planet(rot: 5deg)
three := Planet(rot: 11deg)
first := one.gear at(under: orbit) 0deg
second := two.gear at(under: orbit) 120deg
carried := three.gear at(under: orbit) 240deg
third := carried at(under: lift) 30deg
spare := solid(three.gear)
")
}

/// **Gears that only say one gear are one build** (`Sketch::copied`, #668): instances given
/// different numbers make different solids, but where each solid is a body of its stock alone, or a
/// placement of one, and the stock one binding's, a host is given one job for all of them — the
/// same job whichever core names it — and each is drawn from it where the export builds it, its faces
/// by its own instance's names and routes.  It is one part to an assembly, one row, one colour.
#[test]
fn gears_that_only_say_one_gear_are_one_build() {
    use gcs_core::brep::{export, sweep::Say};
    use gcs_core::solid::{ApproximationPolicy, ObjectState};
    let mut e = build(&planets());
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let sk = &e.sketch;
    let at = |name: &str| e.map.ent_named(name).unwrap().i();
    let shown: Vec<usize> = ["first", "second", "third", "spare"].map(at).to_vec();
    let own = sk.object_jobs();
    sk.supply_objects(true);
    let jobs = sk.object_jobs();
    assert_eq!(jobs, own, "a worker, which builds its own objects, names the page's jobs");
    assert_eq!(jobs.len(), 1, "{jobs:?}");
    assert_eq!(jobs[0].solid, at("one.g.gear"));
    let mut objects = jobs[0].objects.clone();
    objects.sort();
    let mut want = shown.clone();
    want.sort();
    assert_eq!(objects.iter().filter(|i| want.contains(i)).copied().collect::<Vec<_>>(), want);
    let mut b = export::Builder::new(sk, jobs[0].solid).unwrap();
    while !b.step().unwrap() {}
    assert!(sk.supply_object(jobs[0].solid, b.display().unwrap().clone()).unwrap());
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    for (&i, instance) in shown.iter().zip(["one", "two", "three", "three"]) {
        let name = &sk.solids[i].name;
        assert_eq!(sk.object_state(i), ObjectState::Built, "`{name}`");
        let drawn = sk.evaluated_solid(i, ApproximationPolicy::Mesh).unwrap();
        let built = export::exact(sk, i, None, None, &say).unwrap();
        let volume = gcs_core::brep::props::volume(&built.solid);
        assert!((drawn.volume() - volume).abs() < 1e-3 * volume, "`{name}`: {} against {volume}", drawn.volume());
        // every corner of the export's own build of it on the surface drawn, within its sag
        let mesh = drawn.world_mesh();
        for v in built.solid.vertices() {
            let near = mesh.positions.chunks(3)
                .map(|q| (0..3).map(|k| (v.p[k] - q[k]).powi(2)).sum::<f64>().sqrt()).fold(f64::INFINITY, f64::min);
            assert!(near < 0.05, "`{name}`: a corner of its build is {near} mm from what is drawn");
        }
        let faces: std::collections::BTreeSet<String> = built.solid.faces().iter().map(|f| f.name.joined()).collect();
        assert_eq!(drawn.surviving_faces(), &faces, "`{name}`");
        // (a sector's flanks carry no name, as its build leaves them)
        assert!(faces.contains(&format!("{instance}.g.gear.tip")), "`{name}`: {faces:?}");
        assert!(faces.iter().all(|f| f.is_empty() || f.starts_with(&format!("{instance}.g."))), "`{name}`: {faces:?}");
        // each face is reached by the steps the solid is made through
        assert_eq!(drawn.face_route(&format!("{instance}.g.gear.tip")).as_deref(),
            Some(if name == "spare" { "three.gear.g.gear.tip" } else { "g.gear.tip" }), "`{name}`");
    }
    // refused, every one of them is, in the build's words
    sk.refuse_object(jobs[0].solid, "no such tooth").unwrap();
    for &i in &shown { assert_eq!(sk.object_state(i), ObjectState::Refused("no such tooth".into())) }
    sk.supply_objects(false);
    let a = export::assembly(sk, &shown, "gears", None, &|_| None, &say, &mut |_, _| {}).map_err(|(_, r)| r.message).unwrap();
    assert_eq!(a.products.iter().filter(|p| p.solid.is_some()).count(), 1);
    export::assembly_step(&a, "gears", None, &say).unwrap();
    // each use stands its part where the object's own build is
    let part = a.products.iter().find_map(|p| p.solid.as_ref()).unwrap();
    for &i in &shown {
        let u = a.uses.iter().find(|u| u.name == sk.solid_name(i)).unwrap();
        let stood = part.moved(&u.placement.placing());
        let built = export::exact(sk, i, None, None, &say).unwrap().solid;
        let ((lo, hi), (l, h)) = (stood.bounds(), built.bounds());
        for k in 0..3 { assert!((lo[k] - l[k]).abs() < 1e-6 && (hi[k] - h[k]).abs() < 1e-6, "`{}`", u.name) }
    }
    let colours = gcs_core::colours::palette(sk);
    assert!(shown.iter().all(|i| colours[i] == colours[&shown[0]]));
    // a colour the drawing states of one gear is that gear's: its build is shared, and in the
    // assembly it is a part of its own, the same solid in the other colour
    let model = gcs_core::drawing::Model { sketch: sk, names: &e.map };
    let red = gcs_core::drawing::colours("model m from \"m.sv\"\nstyle m.second { fill: #ff0000 }\n", "m.svd", "m.sv", model,
        &mut |path, _| Some(Ok((path.to_string(), String::new())))).unwrap();
    assert_eq!(red, [(at("second"), [0xff, 0, 0])].into());
    let mut builds = 0;
    let of = |i: usize| red.get(&i).or(colours.get(&i)).map(|&c| gcs_core::colours::unit(c));
    let a = export::assembly(sk, &shown, "gears", None, &of, &say, &mut |_, _| builds += 1).map_err(|(_, r)| r.message).unwrap();
    assert_eq!(builds, 1);
    let parts: Vec<_> = a.products.iter().filter(|p| p.solid.is_some()).collect();
    assert_eq!(parts.iter().map(|p| (p.name.as_str(), p.colour)).collect::<Vec<_>>(),
        [("first", of(at("first"))), ("second", Some([1., 0., 0.]))]);
    assert_eq!(parts[0].solid.as_ref().unwrap().bounds(), parts[1].solid.as_ref().unwrap().bounds());
    export::assembly_step(&a, "gears", None, &say).unwrap();
}

/// **A swept gear's faces mesh along their rulings** (`brep::mesh`): a surface straight along a
/// parameter is triangulated as strips across it, each triangle running a ruling's length, so the
/// twenty-tooth spur's STL is a few thousand triangles — within the bar, none turned — and not the
/// fine fill a plane's refinement would make.
#[test]
fn a_swept_gears_faces_mesh_along_their_rulings() {
    use gcs_core::brep::{export, mesh, sweep::Say};
    let mut e = build(SPURS);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let a = e.map.ent_named("a.gear").unwrap().i();
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    let x = export::exact(&e.sketch, a, None, None, &say).unwrap_or_else(|r| panic!("refused at {:?}: {}", r.stage, r.message));
    let m = match &x.pattern { Some(p) => p.mesh(0.01, export::ANGULAR), None => mesh::mesh(&x.solid, 0.01, export::ANGULAR) }.unwrap();
    eprintln!("{} triangles, sag {:.2e}", m.tris.len(), m.sag);
    assert!(m.sag <= 0.01 && m.turned == 0);
    assert!(m.tris.len() < 6000, "{} triangles", m.tris.len());
}
