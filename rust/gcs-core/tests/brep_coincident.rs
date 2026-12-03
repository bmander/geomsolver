//! **Faces on one surface but for the rounding of what they are drawn through are on one surface**
//! (#961): a pad resting on a plate, two blocks lying flush side by side, two rods of one radius on
//! one axis — each drawn through rounded points, so the faces meant to coincide lean a hair apart
//! (`1e-12` to `1e-8` rad) or stand a few tolerances off — are united and cut as the coincident
//! faces they are within the arrangement's reach, whichever operand comes first and however the
//! lean is turned: one surface wherever any phase asks (`meeting::Shared::index_over`,
//! `ssi::same_over`), their volumes those of the solids drawn and their boundaries closed. A lean
//! past the reach is two surfaces still.
use gcs_core::brep::props::volume;
use std::f64::consts::PI;


fn close(a: f64,b: f64,within: f64,what: &str) { assert!((a-b).abs() <= within,"{what}: {a} against {b}"); }

/// The section of `strip`: its pad, its bend and its leg.
fn section(turn: f64,leg: f64) -> f64 { 1.+3.5*turn+leg }

/// Fixture 115's fragment (#961): two folded strips whose pads overlap, flush, at a corner, and a
/// plate beside them, every coordinate written to `places` decimals — the pads' faces meant to
/// coincide leaning `1e-6` rad apart at five decimals (a bend's radius solved through a point fixed
/// as written), `1e-10` at nine, none at twelve. Its exact volume is the plate's, the strips'
/// sections' (a pad, a quarter or an eighth of an annulus, a leg) times their lengths, less the
/// pads' overlap.
fn strips(places: usize) -> String {
    let f = |x: f64| format!("{x:.places$}");
    let s = 0.5f64.sqrt();
    let o = 17./13.;
    let (p50,p54) = ([o-3.*s,4.-3.*s],[o-4.*s,4.-4.*s]);
    let leg = 9.75264/s;
    let p51 = [p50[0]-leg*s,p50[1]+leg*s];
    let p55 = [p51[0]-s,p51[1]-s];
    let mut src = FRAGMENT.to_string();
    // each point as the fragment writes it, then as the drawing means it
    for (written,meant) in [("(2.30769, ",30./13.),("(1.30769, ",o)] { src = src.replace(written,&format!("({}, ",f(meant))); }
    for (written,meant) in [("-0.81363",p50[0]),("1.87868",p50[1]),("-10.56627",p51[0]),("11.63132",p51[1]),
        ("-1.52074",p54[0]),("1.17157",p54[1]),("-11.27338",p55[0]),("10.92421",p55[1]),("3.61538",47./13.),("2.61538",34./13.),
        ("-0.38462",-5./13.),("-1.38462",-18./13.),("15.98462",207.8/13.),("1.50769",19.6/13.),("96.09231",1249.2/13.),
        ("2.81538",36.6/13.),("94.38462",1227./13.)] {
        assert!(src.contains(written),"{written}");
        src = src.replace(written,&f(meant));
    }
    src
}

/// **Fixture 115's strips are united with the plate at every precision they are written to**
/// (#961): at five decimals the pads' faces lean `1e-6` rad apart over a pad less than a millimetre
/// across — within the arrangement's reach of one another there — and were refused as two planes
/// coinciding along an edge, at seven and nine `1e-8` and `1e-10` apart and refused as a piece
/// touching a face along none, and written exactly they built. Each now builds closed, its volume
/// the closed form's within what rounding its coordinates moves it by (half the last place over
/// the area it moves). The fragment as the issue gives it builds too.
#[test]
fn fixture_115s_strips_unite_at_every_precision() {
    let s = 0.5f64.sqrt();
    let tab = (1.+PI*7./8.+9.75264/s)*29.1;
    let flange = (1.+PI*7./4.+(207.8/13.-4.))*(1229.6/13.);
    let plate = (1229.6/13.)*(1190.4/13.);
    let overlap = 0.8*(-48.6+47./13.+45.9);
    let exact = plate+flange+tab-overlap;
    let area = 2.*(plate+flange+tab);
    let part = |src: &str| {
        let e = crate::common::text::solved(src);
        let x = e.sketch.exact_solid(crate::common::ent(&e,"part").i()).unwrap_or_else(|m| panic!("`part`: {m}"));
        x.brep.check(1e-6).unwrap_or_else(|m| panic!("`part`: {m}"));
        volume(&x.brep)
    };
    for places in [5,6,7,9,12] {
        let v = part(&strips(places));
        close(v,exact,0.5*10f64.powi(-(places as i32))*area+1e-6,&format!("{places} places"));
    }
    let v = part(FRAGMENT);
    close(v,exact,0.5e-5*area,"the issue's fragment");
}

/// Fixture 115 at its true edge (#994) as a document: a plate drawn in `std.top`, a lip bent up
/// along its edge drawn in `std.side` and a foot bent off at its corner drawn in `std.front`, the
/// strips' pads in the plate's thickness — over its edge, and over one another at its corner —
/// every point fixed where it is meant, written to `places` decimals, far from the origin (the
/// fixture's `(-49.8088, -48.6, -2.67665)`); each bend's centre and the ends it starts from fixed,
/// the ends it reaches seeded, as a bend is drawn. `order` unites the three.
fn at_true_edge(places: usize,order: &str) -> String {
    let t = [-49.8088,-48.6,-2.67665];
    let f = |x: f64| format!("{x:.places$}");
    let (x0,y0,x1,y1) = (19.6/13.,36.6/13.,1249.2/13.,1227./13.);
    // a strip's section in its plane, `(a, b)` its coordinates offset by `at`
    let section = |name: &str,at: [f64;2],c: f64,turn: f64,leg: f64| -> String {
        let s = 1.5*PI-turn;
        let (du,dv) = (s.sin(),-s.cos());
        let pt = |p: &str,a: f64,b: f64,fixed: bool| if fixed { format!("  {name}{p} := point\n  fix(({}, {})) {name}{p}\n",f(at[0]+a),f(at[1]+b)) }
            else { format!("  {name}{p} := point hint(({}, {}))\n",f(at[0]+a),f(at[1]+b)) };
        let (i,q) = ((c+3.*s.cos(),4.+3.*s.sin()),(c+4.*s.cos(),4.+4.*s.sin()));
        let edges = [("t","line({n}e1, {n}b1)"),("ai","arc(center: {n}o, start: {n}i, end: {n}b1)"),("li","line({n}i, {n}i2)"),
            ("c","line({n}i2, {n}q2)"),("lo","line({n}q2, {n}q)"),("ao","arc(center: {n}o, start: {n}q, end: {n}b0)"),
            ("b","line({n}b0, {n}e0)"),("e","line({n}e0, {n}e1)")];
        [pt("e1",c+1.,1.,true),pt("b1",c,1.,true),pt("b0",c,0.,true),pt("e0",c+1.,0.,true),pt("o",c,4.,true),
            pt("i",i.0,i.1,false),pt("q",q.0,q.1,false),pt("i2",i.0+leg*du,i.1+leg*dv,true),pt("q2",q.0+leg*du,q.1+leg*dv,true),
            edges.iter().map(|(e,def)| format!("  {name}{e} := {}\n",def.replace("{n}",name))).collect(),
            format!("  {name} := face({})\n",edges.iter().map(|(e,_)| format!("{name}{e}")).collect::<Vec<_>>().join(", "))].concat()
    };
    let corner = |p: &str,x: f64,y: f64| format!("  {p} := point\n  fix(({}, {})) {p}\n",f(t[0]+x),f(t[1]+y));
    format!("use std\nuse std.solids (cut, union)\nin std.top {{\n{}{}{}{}  sheet := face(a1, a2, a3, a4, -> close)\n}}\n\
        in std.side {{\n{}}}\nin std.front {{\n{}}}\n\
        plate := solid(std.solids.Prism(sheet, from: {}mm, to: {}mm))\npart := solid(plate)\n\
        lip_lo := solid(std.solids.Prism(lip, from: {}mm, to: {}mm))\n\
        foot_lo := solid(std.solids.Prism(foot, from: {}mm, to: {}mm))\n{order}",
        corner("a1",x0,y0),corner("a2",x1,y0),corner("a3",x1,y1),corner("a4",x0,y1),
        section("lip",[t[1],t[2]],34./13.,0.5*PI,11.98462),section("foot",[t[0],t[2]],17./13.,0.25*PI,13.79264),
        f(t[2]),f(t[2]+1.),f(t[0]+x0),f(t[0]+x1),f(-(t[1]+31.8)),f(-(t[1]+2.7)))
}

/// **Fixture 115's lip and foot unite with the plate at its true edge, whichever is joined first**
/// (#994): the document `at_true_edge` draws, the strips each united into the part, the foot into
/// the lip first and the lip into the part, and the lip into the foot first — where joined straight
/// onto the plate the fixture's part was refused ("`foot_lo`: a plane's pieces do not close") and
/// joined through the lip it built. Each order builds closed at five and nine decimals, its volume
/// the closed form's (`strips_on_a_plate`'s: the three less what they share) within what rounding
/// the coordinates moves it by.
#[test]
fn fixture_115s_lip_and_foot_unite_with_the_plate_at_its_true_edge_in_any_order() {
    let (x0,y0,x1,y1) = (19.6/13.,36.6/13.,1249.2/13.,1227./13.);
    let (c,d) = (34./13.,17./13.);
    let strips = section(0.5*PI,11.98462)*(x1-x0)+section(0.25*PI,13.79264)*29.1;
    let (lx,fy) = (c+1.-y0,d+1.-x0);
    let exact = (x1-x0)*(y1-y0)+strips-(lx*(x1-x0)+fy*(31.8-y0)+fy*(c+1.-2.7)-fy*lx);
    let area = 2.*((x1-x0)*(y1-y0)+strips);
    for order in ["lip_lo union part\nfoot_lo union part\n","foot_lo union part\nlip_lo union part\n",
        "foot_lo union lip_lo\nlip_lo union part\n","lip_lo union foot_lo\nfoot_lo union part\n"] {
        for places in [5,9] {
            let e = crate::common::text::solved(&at_true_edge(places,order));
            let x = e.sketch.exact_solid(crate::common::ent(&e,"part").i()).unwrap_or_else(|m| panic!("{places} places, {order:?}: {m}"));
            x.brep.check(1e-6).unwrap_or_else(|m| panic!("{places} places, {order:?}: {m}"));
            close(volume(&x.brep),exact,0.5*10f64.powi(-(places as i32))*area+1e-6,&format!("{places} places, {order:?}"));
        }
    }
}

/// Fixture 115's fragment as issue #961 gives it, from delta debugging: five decimals, some points
/// placed by their seeds alone.
const FRAGMENT: &str = "\
use std.solids (cut, union)
pxy := plane
pxz := plane
fix(origin == (-49.8088mm, -48.6mm, -2.67665mm)) pxz
pyz := plane
fix(origin == (-49.8088mm, -48.6mm, -2.67665mm)) pyz
fix(dir == (0, 1, 0)) pyz.u
in pxy {
  p1 := point hint((1.50769, 2.81538))
  p2 := point hint((96.09231, 2.81538))
  p3 := point hint((96.09231, 94.38462))
  p4 := point hint((1.50769, 94.38462))
  l5 := line(p1, p2)
  l6 := line(p2, p3)
  l7 := line(p3, p4)
  l8 := line(p4, p1)
  f9 := face(l5, l6, l7, l8)
}
in pxz {
  p48 := point hint((2.30769, 1))
  p49 := point hint((1.30769, 1))
  p50 := point hint((-0.81363, 1.87868))
  fix((-0.81363mm, 1.87868mm)) p50
  p51 := point hint((-10.56627, 11.63132))
  p52 := point hint((2.30769, 0))
  p53 := point hint((1.30769, 0))
  p54 := point hint((-1.52074, 1.17157))
  p55 := point hint((-11.27338, 10.92421))
  o57 := point hint((1.30769, 4))
  o62 := point hint((1.30769, 4))
  l56 := line(p48, p49)
  a58 := arc(center: o57, start: p50, end: p49) hint(r: 3)
  l59 := line(p50, p51)
  l60 := line(p51, p55)
  l61 := line(p55, p54)
  a63 := arc(center: o62, start: p54, end: p53) hint(r: 4)
  l64 := line(p53, p52)
  l65 := line(p52, p48)
  f66 := face(l56, a58, l59, l60, l61, a63, l64, l65)
}
in pyz {
  p10 := point hint((3.61538, 1))
  p11 := point hint((2.61538, 1))
  p12 := point hint((-0.38462, 4))
  p13 := point hint((-0.38462, 15.98462))
  p14 := point hint((3.61538, 0))
  p15 := point hint((2.61538, 0))
  p16 := point hint((-1.38462, 4))
  p17 := point hint((-1.38462, 15.98462))
  o19 := point hint((2.61538, 4))
  o24 := point hint((2.61538, 4))
  l18 := line(p10, p11)
  a20 := arc(center: o19, start: p12, end: p11) hint(r: 3)
  l21 := line(p12, p13)
  l22 := line(p13, p17)
  l23 := line(p17, p16)
  a25 := arc(center: o24, start: p16, end: p15) hint(r: 4)
  l26 := line(p15, p14)
  l27 := line(p14, p10)
  f28 := face(l18, a20, l21, l22, l23, a25, l26, l27)
}
plate := solid(std.solids.Prism(f9, from: 0mm, to: 1mm))
part := solid(plate)
flange_lo := solid(std.solids.Prism(f28, from: 1.50769mm, to: 96.09231mm))
tab_lo := solid(std.solids.Prism(f66, from: -31.8mm, to: -2.7mm))
flange_lo union part
tab_lo union part
";
