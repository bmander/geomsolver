//! **A sweep distributes over union** (#684 C, #586, `solid::distributed`): a body cutting the
//! sweep of a union of separate solids, or of any union under a turn seen from a turn, cuts each
//! member's sweep, under the union's motion over its roll, each admitted by its own class and
//! refused by its own rows naming the member; a union that is one solid under a constant twist is
//! swept whole, as its set (#721 F1d). What each cut removes is computed
//! here again from the tools and the motion alone and held to the exact solid this kernel builds,
//! whose STL is held to the field of the union's sweep; and the union cuts what its members cut
//! written one after another.
use gcs_core::program::Elaborated;
use gcs_core::solid::admission::{self,Class,Error,Options};
use std::f64::consts::PI;

use crate::solid_sweeps_examples::text;
use crate::turns_and_slides::{exported,measure,near};

fn admit(e: &Elaborated,body: &str) -> Result<admission::Admission,Error> {
    admission::admit_body(&e.sketch,fixtures::solid(e,body),&Options::default())
}

/// The series' wheel of two beads (`solid_sweeps/union.sv`), its text: the class's simplest case,
/// held there to its class and its volume (`solid_sweeps_examples.rs`).
fn beads() -> String { text("union.sv") }

/// Whether the point (x, y) square to the slide is in the shadow along z of a torus about the line
/// x = 11.5, z = −9 along y: its ring `ring` about that line in the plane y = `at`, its tube `tube`.
/// The ring's points stand at every distance `ring` from the line, so a point no farther than that
/// from it is under the ring wherever the tube's width covers it, and one farther is under the
/// ring's nearest point.
fn shadowed(x: f64,y: f64,ring: f64,tube: f64,at: f64) -> bool {
    let d = (x-11.5).abs();
    if d <= ring { (y-at).abs() <= tube } else { (d-ring).hypot(y-at) <= tube }
}

/// The groove's section: what of the rod's disc either bead's shadow covers, in rows across the
/// rod from where the nearer tube's shadow begins, 2 mm short of its centre at 5.5.
pub(crate) fn beads_section() -> f64 {
    let hit = |x: f64,y: f64| shadowed(x,y,6.,2.,0.) || shadowed(x,y,6.,1.5,1.5);
    measure([3.5,5.],&|x| { let h = (25.-x*x).max(0.).sqrt(); [-h,h] },&hit,&|a,b| b-a)
}

/// The beads' document with its groove written as each bead's sweep cut in turn: the long form the
/// union stands for.
fn beads_one_after_another() -> String {
    let text = beads();
    let at = text.find("construction groove :=").unwrap();
    format!("{}construction groove := solid({{ p | some t in (0deg, 360deg): p in bead at(under: feed) t }})\n\
        construction groove2 := solid({{ p | some t in (0deg, 360deg): p in bead2 at(under: feed) t }})\ngroove cut rod\ngroove2 cut rod\n",&text[..at])
}

/// The union's groove, swept whole (#721 F1d), is its members' grooves cut one after another: the
/// set swept and its members' sweeps, two builds of one set, to 2e-7.
#[test]
fn the_union_cuts_what_its_members_cut_in_turn() {
    let (union,long) = (fixtures::read(&beads()),fixtures::read(&beads_one_after_another()));
    near(exported(&union,"rod"),exported(&long,"rod"),2e-7);
}

/// The beads' groove placed a second time half a turn round the rod: the union's sweep, read whole
/// (#721 F1d), is placed twice, and the second groove takes as much again from the far side.
#[test]
fn a_placed_unions_sweep_is_placed_whole() {
    let text = beads().replace("(slides)","(slides, turns)")+"rounding := frame\nrounding turns(1) ax\nconstruction far := groove at(under: rounding) 180deg\nfar cut rod\n";
    let e = fixtures::read(&text);
    let a = admit(&e,"rod").unwrap();
    let [s] = a.sweeps() else { panic!("the union swept whole") };
    assert_eq!(s.placements.len(),2,"the union's sweep placed twice");
    near(exported(&e,"rod"),PI*25.*20.-2.*beads_section()*20.,2e-6);
}

/// `text` with its groove swept from `tool` where it was swept from `was`, and `before` written
/// ahead of it.
fn regroove(text: &str,was: &str,before: &str,tool: &str) -> String {
    let at = text.find("construction groove := solid(").expect("the groove");
    let end = at+text[at..].find('\n').unwrap();
    let line = &text[at..end];
    let swept = format!("p in {was} at(");
    assert!(line.contains(&swept),"{line}");
    format!("{}{before}{}{}",&text[..at],line.replace(&swept,&format!("p in {tool} at(")),&text[end..])
}

/// A union placed whole is swept as the placed union (#721 F1d): the wheel turned about its own axis
/// is the same wheel, and cuts the same groove.
#[test]
fn a_union_placed_whole_cuts_the_unions_groove() {
    let text = regroove(&beads().replace("(slides)","(slides, turns)"),"wheel","spin := frame\nspin turns(1) wheel_axis\n\
        construction turned := wheel at(under: spin) 30deg\n","turned");
    let e = fixtures::read(&text);
    assert_eq!(admit(&e,"rod").unwrap().sweeps().len(),1,"the placed union swept whole");
    near(exported(&e,"rod"),PI*25.*20.-beads_section()*20.,2e-6);
}

/// Two balls on one arm swung a quarter turn, half sunk in a block: each ball's sweep is its tube
/// (the canal), so the body is static material once its union is distributed, and the grooves are
/// the two half tubes with half a ball at each end (Pappus).
#[test]
fn two_balls_swung_are_two_tubes() {
    let text = regroove(&text("ball.sv"),"cutter","\
in std.front {
  private centre2 := point
  centre2 coords(du: 6mm, dv: 0mm) std.front
  private bottom2 := point
  private top2 := point
  bottom2 coords(du: 6mm, dv: -2mm) std.front
  top2 coords(du: 6mm, dv: 2mm) std.front
  private diameter2 := line(bottom2, top2)
  private meridian2 := arc(center: centre2, start: bottom2, end: top2) hint(r: 2)
  radius(2mm) meridian2
}
construction small := solid(std.solids.Revolution(face(meridian2, diameter2), about: diameter2))
construction pair := solid(cutter)
small union pair
","pair");
    let e = fixtures::read(&text);
    let a = admit(&e,"block").unwrap();
    assert!(a.sweeps().is_empty(),"each member's sweep is a ball's tube, static material");
    let half = |r: f64,swing: f64| (PI*r*r*swing*PI/2.+4./3.*PI*r*r*r)/2.;
    near(exported(&e,"block"),24.*24.*8.-half(3.,12.)-half(2.,6.),1e-9);
}

/// A tool's member is asked its own class's rows, and admitted by the closed class where they
/// refuse it (#721 F2c5, a torus slid square to its axis): the second bead grown to reach the rod
/// with the rings where its tube lies flat in contact all round (the constant-twist class's S1), and
/// the first set 3 back along the axis, so the two are separate solids and the union is its
/// members' sweeps. Its other member stays the constant-twist class's: each member its own sweep,
/// the body is built by that class's road and the closed member cut from what it leaves on one
/// arrangement. The groove is what of the rod's disc either bead's shadow covers.
#[test]
fn a_member_its_class_refuses_is_the_closed_classs() {
    let text = beads().replace("tc2 coords(du: reach, dv: step) bench","tc2 coords(du: reach - 1mm, dv: step) bench")
        .replace("tc coords(du: reach, dv: 0mm) bench","tc coords(du: reach, dv: -3mm) bench");
    assert!(text.contains("dv: -3mm"));
    let e = fixtures::read(&text);
    let a = admit(&e,"rod").unwrap();
    assert!(a.sweeps().iter().any(|s| matches!(s.class,Class::Closed(_))),"a member the closed class's");
    assert!(a.sweeps().iter().any(|s| !matches!(s.class,Class::Closed(_))),"a member another class's");
    let hit = |x: f64,y: f64| shadowed(x,y,6.,2.,-3.) || shadowed(x,y,7.,1.5,1.5);
    let section = measure([3.,5.],&|x| { let h = (25.-x*x).max(0.).sqrt(); [-h,h] },&hit,&|a,b| b-a);
    near(exported(&e,"rod"),PI*25.*20.-section*20.,2e-6);
}

/// **A union is swept as its set, not as its members** (#721 F1d): the second bead grown to reach
/// the rod with the rings where its tube, alone, lies flat in contact all round (the constant-twist
/// class's S1, which sent that member to the closed class while the beads were swept member by
/// member, #721 F2c5). Read whole, one solid under a slide, the walk ends its characteristic at the
/// concave corner where the beads meet and those rings lie where the other bead covers them: the
/// constant twist builds the union's groove, what of the rod's disc either bead's shadow covers, the
/// second's ring now 7 from the wheel's axis, through the rod's 20.
#[test]
fn a_member_its_class_refuses_alone_is_built_whole() {
    let text = beads().replace("tc2 coords(du: reach, dv: step) bench","tc2 coords(du: reach - 1mm, dv: step) bench");
    let e = fixtures::read(&text);
    let a = admit(&e,"rod").unwrap();
    let [s] = a.sweeps() else { panic!("the union swept whole: {}",a.sweeps().len()) };
    assert!(matches!(s.class,Class::ConstantTwist(_)),"the constant twist's, whole");
    let hit = |x: f64,y: f64| shadowed(x,y,6.,2.,0.) || shadowed(x,y,7.,1.5,1.5);
    let section = measure([3.,5.],&|x| { let h = (25.-x*x).max(0.).sqrt(); [-h,h] },&hit,&|a,b| b-a);
    near(exported(&e,"rod"),PI*25.*20.-section*20.,2e-6);
}

/// A union within an intersection is not distributed, but read whole by its B-rep — two tori's faces
/// and the concave crease where they meet — it is the constant twist's: both faces' points meet that
/// corner, and the sheet is creased there (#721 F1d; before, T2 refused the corner and the closed
/// class built it, #721 F2c5).
#[test]
fn a_union_within_an_intersection_is_the_constant_twists() {
    let text = regroove(&beads(),"wheel","\
in bench {
  private k0 := point
  private k1 := point
  private k2 := point
  private k3 := point
  k0 coords(du: 0mm, dv: -5mm) bench
  k1 coords(du: 20mm, dv: -5mm) bench
  k2 coords(du: 20mm, dv: 5mm) bench
  k3 coords(du: 0mm, dv: 5mm) bench
  private kb := line(k0, k1)
  private kw := line(k1, k2)
  private kt := line(k2, k3)
  private ka := line(k3, k0)
}
construction slab := solid(std.solids.Prism(face(kb, kw, kt, ka), from: -20mm, to: 20mm))
construction trimmed := solid(wheel)
slab common trimmed
","trimmed");
    let e = fixtures::read(&text);
    let a = admit(&e,"rod").unwrap();
    let Class::ConstantTwist(found) = &a.sweeps()[0].class else { panic!("the constant twist's") };
    assert!(found.concave(),"creased at the concave corner");
    // the slab holds the wheel whole: the groove is the beads'
    near(exported(&e,"rod"),PI*25.*20.-beads_section()*20.,2e-6);
}

/// Two tori on one axis, overlapping, rolled about a skew axis through a post (`admission.rs`'s
/// roll), written as one tool and as each torus's sweep cut in turn: the second torus above the
/// first, its tube crossing the first's, so the union's profile has a crease no one tool is
/// admitted with (T2's).
fn rolled_tori(long: bool) -> String {
    let tools = format!("{}\
in std.front {{
private tc2 := point
fix((4, 2.4)) tc2
private ring2 := circle(center: tc2) hint(r: 0.4)
radius(0.4mm) ring2
}}
construction bead := solid(std.solids.Revolution(face(ring2), about: taxis))
construction lump := solid(tool)
bead union lump
",fixtures::tools::torus(2.));
    let reading = "under: spin, seen_from: observer";
    let sweeps = if long { format!("construction removal := solid({{ p | some t in (-75deg, 75deg): p in tool at({reading}) t }})\n\
        construction removal2 := solid({{ p | some t in (-75deg, 75deg): p in bead at({reading}) t }})\nremoval2 cut part\n") }
        else { format!("construction removal := solid({{ p | some t in (-75deg, 75deg): p in lump at({reading}) t }})\n") };
    format!("{tools}{}{sweeps}{}",fixtures::motions::cradle_roll(0.25,fixtures::motions::Observer::Skew),fixtures::tools::skew_post(4.))
}

/// Each torus's sweep is admitted to the generating class by its own rows.
#[test]
fn a_union_of_tori_rolled_is_two_generating_sweeps() {
    let a = admit(&fixtures::read(&rolled_tori(false)),"part").unwrap();
    assert_eq!(a.sweeps().len(),2,"one sweep a torus");
    assert!(a.sweeps().iter().all(|s| matches!(s.class,Class::Generating) && s.name == "removal" && s.contacts > 100));
}

/// The rolled union built exactly, its STL held to the field of the union's sweep: what the long
/// form cuts, its cut face named by the member that made it, by its route in the union
/// (`removal.tool.ring`, as `faces::face_paths` lists it), where the long form's is the sweep's own.
#[test]
fn the_rolled_union_cuts_what_its_members_cut_in_turn() {
    let (union,long) = (fixtures::read(&rolled_tori(false)),fixtures::read(&rolled_tori(true)));
    near(exported(&union,"part"),exported(&long,"part"),1e-7);
    let say = gcs_core::brep::sweep::Say {stage:&|_| {},mark:&|_| {}};
    let built = gcs_core::brep::export::exact(&union.sketch,fixtures::solid(&union,"part"),None,None,&say).unwrap();
    let names: Vec<(&str,&str)> = built.solid.faces().iter().map(|f| f.name.parts()).collect();
    assert!(names.contains(&("removal","tool.ring")),"{names:?}");
    let paths = gcs_core::solid::faces::face_paths(&union.sketch,fixtures::solid(&union,"part"));
    assert!(paths.iter().any(|p| p.text() == "removal.tool.ring" ),"{:?}",paths.iter().map(|p| p.text()).collect::<Vec<_>>());
}

/// The page's stepped build of `body` (`brep::export::Builder`), each stage counted, and its volume
/// against the export's.
fn stepped_as_exported(text: &str,body: &str) {
    let e = fixtures::read(text);
    let i = fixtures::solid(&e,body);
    let mut b = gcs_core::brep::export::Builder::new(&e.sketch,i).unwrap_or_else(|r| panic!("{}",r.message));
    while !b.step().unwrap_or_else(|r| panic!("{}",r.message)) {}
    let (done,total) = b.stages();
    assert_eq!(done,total,"`{body}`'s stages counted");
    let say = gcs_core::brep::sweep::Say {stage:&|_| {},mark:&|_| {}};
    let x = gcs_core::brep::export::exact(&e.sketch,i,None,None,&say).unwrap_or_else(|r| panic!("{}",r.message));
    near(b.display().unwrap().faces.volume,gcs_core::brep::props::volume(&x.solid),1e-3);
}

/// The page builds a union's cut a stage at a time from the same copy the export does: the beads'
/// rod, its sweeps sheets of the copy; the two balls' block, static there; and each as the swept
/// operand of a body built from it.
#[test]
fn the_page_builds_a_unions_cut_by_stages() {
    let balls = regroove(&text("ball.sv"),"cutter","\
in std.front {
  private centre2 := point
  centre2 coords(du: 6mm, dv: 0mm) std.front
  private bottom2 := point
  private top2 := point
  bottom2 coords(du: 6mm, dv: -2mm) std.front
  top2 coords(du: 6mm, dv: 2mm) std.front
  private diameter2 := line(bottom2, top2)
  private meridian2 := arc(center: centre2, start: bottom2, end: top2) hint(r: 2)
  radius(2mm) meridian2
}
construction small := solid(std.solids.Revolution(face(meridian2, diameter2), about: diameter2))
construction pair := solid(cutter)
small union pair
","pair");
    for (text,body) in [(beads(),"rod"),(balls,"block")] {
        stepped_as_exported(&text,body);
        stepped_as_exported(&format!("{text}made := solid({body})\n"),"made");
    }
}

/// **A tool with a concave corner is the constant twist's** (#721 F1d): `union.sv`'s two beads drawn
/// as one tool, the revolution of the outline of their two discs — the first disc's arc below where
/// they cross, the second's above — so the tool meets itself at a concave corner where the arcs do,
/// which no union distributes. Read from its B-rep, the characteristic crosses that corner where
/// both faces' points meet it (`Junction::Edge` with no fan), and the sheet is creased there
/// (`Node::crease`, `Characteristic::creases`): asked no T2 (a concave corner is the walk's to meet),
/// it is admitted by the constant twist, and the rod loses what either bead's shadow covers.
#[test]
fn a_tool_creased_at_a_concave_corner_cuts_as_its_members() {
    // where the discs' circles cross, `±√20 / 3` either side of the beads' axis line and `4 / 3` up
    let (u,v) = (20f64.sqrt()/3.,4./3.);
    let text = beads().replace("construction bead := solid(std.solids.Revolution(face(rim), about: wheel_axis))\n\
        construction bead2 := solid(std.solids.Revolution(face(rim2), about: wheel_axis))\nconstruction wheel := solid(bead)\nbead2 union wheel",
        "construction wheel := solid(std.solids.Revolution(face(below, above), about: wheel_axis))")
        .replace("  radius(tube2) rim2\n}",&format!("  radius(tube2) rim2\n  private lo := point\n  lo coords(du: reach - {u}mm, dv: {v}mm) bench\n  \
            private hi := point\n  hi coords(du: reach + {u}mm, dv: {v}mm) bench\n  \
            private below := arc(center: tc, start: lo, end: hi) hint(r: 2)\n  radius(tube) below\n  \
            private above := arc(center: tc2, start: hi, end: lo) hint(r: 1.5)\n  radius(tube2) above\n}}"));
    assert!(text.contains("face(below, above)") && text.contains("private above"));
    let e = fixtures::read(&text);
    let a = admit(&e,"rod").unwrap_or_else(|r| panic!("{r}"));
    let [s] = a.sweeps() else { panic!("one sweep") };
    let Class::ConstantTwist(found) = &s.class else { panic!("the constant twist's: {:?}",std::mem::discriminant(&s.class)) };
    assert!(found.screw.is_slide() && !found.creases().is_empty(),"slid, creased at the concave corner");
    near(exported(&e,"rod"),PI*25.*20.-beads_section()*20.,2e-6);
}

/// `punch.sv`'s drum stepped down through a cone to a narrower drum — radius 2 for 3 mm, a cone to
/// radius 1 over 1 mm, radius 1 for 4 mm — its concave corner where the cone meets the narrow drum,
/// and slid aslant, `lean` degrees off the plate's normal along the drum's axis.
pub(crate) fn stepped_punch(lean: f64) -> String {
    let (s,c) = lean.to_radians().sin_cos();
    text("punch.sv")
        .replace("  e2 coords(du: radius, dv: drum) bench\n","  private f1 := point\n  f1 coords(du: radius, dv: 3mm) bench\n  \
            private f2 := point\n  f2 coords(du: 1mm, dv: 4mm) bench\n  e2 coords(du: 1mm, dv: drum) bench\n")
        .replace("  private side := line(e1, e2)\n","  private side := line(e1, f1)\n  private cone := line(f1, f2)\n  private waist := line(f2, e2)\n")
        .replace("face(near_face, side, far_face, spindle)","face(near_face, side, cone, waist, far_face, spindle)")
        .replace("fix(dir == (0, 0, 1)) up",&format!("fix(dir == ({s}, 0, {c})) up"))
        // the plate on the drums' upper side only, from 0.5 mm across their axis, and only from
        // 10.5 to 14.5 along it, where the cone and the drums near it pass, the ends clear
        .replace("  b0 coords(du: 0mm, dv: -width / 2) std.top\n  b1 coords(du: length, dv: -width / 2) std.top\n  \
            b2 coords(du: length, dv: width / 2) std.top\n  b3 coords(du: 0mm, dv: width / 2) std.top\n",
            "  b0 coords(du: 10.5mm, dv: 0.5mm) std.top\n  b1 coords(du: 14.5mm, dv: 0.5mm) std.top\n  \
            b2 coords(du: 14.5mm, dv: width / 2) std.top\n  b3 coords(du: 10.5mm, dv: width / 2) std.top\n")
}

/// **A tool whose characteristic parts at a concave corner cuts as its swept set does** (#721 F1d):
/// `stepped_punch`'s drum slid 20° aslant past the plate's narrow strip. On the cone the contact
/// leans off the drums' line `sin θ = −tan α tan β`, so the characteristic's points on the cone and on
/// the narrow drum part where they meet at the concave corner: the walk ends a stretch there
/// (`Step::Concave`) and walks the rest from the blank's other roots (`Characteristic::others`),
/// each sheet with its edge at the corner in the blank (`Characteristic::concave`), the two split
/// from the blank at once on one arrangement (`Fitted::parted`) and each trimmed against the other
/// where they cross, the cells judged by the body's field. Built at 0.001 mm, the plate keeps what the
/// closed class cuts from it on one arrangement by the tool's set alone (`graph::cut_from`), to 1e-6
/// (6e-7; 7e-6 at the 0.01 mm default, the fit's).
#[test]
fn a_characteristic_parted_at_a_concave_corner_cuts_as_its_swept_set() {
    use gcs_core::brep::{graph,props};
    use gcs_core::model::SolidDef;
    let e = fixtures::read(&stepped_punch(20.));
    let a = admit(&e,"plate").unwrap_or_else(|r| panic!("{r}"));
    let [s] = a.sweeps() else { panic!("one sweep") };
    let Class::ConstantTwist(found) = &s.class else { panic!("the constant twist's") };
    assert!(found.others.len() == 1 && found.concave.contains(&true) && found.others[0].concave.contains(&true),
        "two stretches, each ending at the concave corner");
    let built = crate::turns_and_slides::exported_at(&e,"plate",0.001);
    // the closed class's cut of the same set, from the blank on one arrangement
    let sk = &e.sketch;
    let (plate,slot) = (fixtures::solid(&e,"plate"),fixtures::solid(&e,"slot"));
    let SolidDef::Body {stock,..} = &sk.solids[plate].def else { panic!("the plate a body") };
    let blank = gcs_core::brep::recipe::build(&gcs_core::solid::cad::recipe(sk,*stock as usize).unwrap()).unwrap();
    let SolidDef::Swept {motion,..} = &sk.solids[slot].def else { panic!("a sweep") };
    // (the slide as the constant twist it is, as the closed class is handed it)
    let path = gcs_core::motion::Family::read(sk,*motion as usize).unwrap().trajectory().unwrap();
    let path = gcs_core::brep::trajectory::Trajectory::Twist(path.screw().expect("a slide"));
    let roll = gcs_core::solid::roll::interval(sk,slot).unwrap();
    let tool = gcs_core::solid::cad::tool_brep(sk,slot).unwrap();
    let cut = graph::cut_from(&blank,&tool,&path,roll,2e-3,1e-6).unwrap_or_else(|u| panic!("the closed class: {u:?}"));
    let want = props::volume(&cut);
    eprintln!("kept {built:.6} mm³, the closed class's {want:.6}");
    near(built,want,1e-6);
}

/// A ball of radius `r` about (`x`, `z`) in the front plane, drawn as a half disc turned about its
/// upright diameter: the tool `pip`.
fn pip(x: f64,z: f64,r: f64) -> String {
    format!("\
in std.front {{
  private pip_low := point
  private pip_high := point
  private pip_centre := point
  fix(({x}, {z})) pip_centre
  fix(({x}, {})) pip_low
  fix(({x}, {})) pip_high
  private pip_across := line(pip_low, pip_high)
  private pip_arc := arc(center: pip_centre, start: pip_low, end: pip_high) hint(r: {r})
  radius({r}mm) pip_arc
}}
construction pip := solid(std.solids.Revolution(face(pip_arc, pip_across), about: pip_across))
",z-r,z+r)
}

/// `slide.sv`, its wheel set `back` short of where it is drawn, and a ball at (`x`, 0) of radius `r`
/// slid with it, clear through the rod: as a sweep cut beside the wheel's, and as a member of the
/// one tool.
fn wheel_and_ball(back: f64,x: f64,r: f64) -> [String;2] {
    let text = text("slide.sv").replace("du: reach + ring","du: reach + ring - BACK").replace("du: reach,","du: reach - BACK,")
        .replace("BACK",&format!("{back}mm"));
    let ball = pip(x,0.,r);
    let beside = regroove(&text,"wheel",&format!("{ball}construction bore := solid({{ p | some t in (0deg, 360deg): \
        p in pip at(under: feed) t }})\nbore cut rod\n"),"wheel");
    [beside,regroove(&text,"wheel",&format!("{ball}construction both := solid(wheel)\npip union both\n"),"both")]
}

/// What a tool passes over square to the slide: the circle of a radius about a point, a ball's bore,
/// or a torus's tube, its ring's axis farther from the rod's: as wide as the tube from the tube's
/// centre on towards that axis.
#[derive(Clone,Copy)]
enum Shadow { Ball([f64;2],f64),Tube([f64;2],f64) }

impl Shadow {
    /// Its centre along the row, and half its chord there.
    fn at(self,u: f64) -> Option<(f64,f64)> {
        let (Shadow::Ball([x,y],r) | Shadow::Tube([x,y],r)) = self;
        if matches!(self,Shadow::Tube(..)) && (u-x)*x.signum() >= 0. { return Some((y,r)) }
        ((u-x).abs() < r).then(|| (y,(r*r-(u-x)*(u-x)).sqrt()))
    }
    fn ends(self) -> [f64;3] { let (Shadow::Ball([x,_],r) | Shadow::Tube([x,_],r)) = self; [x-r,x,x+r] }
}

/// What of the rod's disc any of `shadows` covers: at each row the union of their chords, the rows
/// read stretch by stretch between the circles' ends and the rod's, where a chord goes as a square
/// root, each by an angle that reads one smooth.
fn covered(shadows: &[Shadow]) -> f64 {
    let chord = |u: f64| -> f64 {
        let h = (25.-u*u).max(0.).sqrt();
        let mut runs: Vec<[f64;2]> = shadows.iter().filter_map(|s| s.at(u))
            .map(|(y,w)| [(y-w).max(-h),(y+w).min(h)]).collect();
        runs.sort_by(|a,b| a[0].total_cmp(&b[0]));
        let mut end = -h;
        runs.iter().map(|&[lo,hi]| { let more = (hi-lo.max(end)).max(0.); end = end.max(hi); more }).sum()
    };
    let mut ends: Vec<f64> = shadows.iter().flat_map(|s| s.ends()).chain([-5.,5.]).map(|u| u.clamp(-5.,5.)).collect();
    ends.sort_by(f64::total_cmp);
    let rows = 20000;
    ends.windows(2).map(|w| (0..rows).map(|k| {
        let t = PI*(k as f64+0.5)/rows as f64;
        chord(0.5*(w[0]+w[1])-0.5*(w[1]-w[0])*t.cos())*0.5*(w[1]-w[0])*t.sin()*PI/rows as f64
    }).sum::<f64>()).sum()
}

/// **A ball's tube beside a sweep of another class** (#699 B): the tube is static material, and the
/// other sweep is asked on the blank that has it, whether the two are cuts of their own or one union
/// tool. The wheel's groove is the constant twist's, and the closed class's where the wheel stands
/// so its tube lies flat in contact inside the rod or where the ball's bore opens into it; the
/// ball's is its bore. Each is held to what of the rod's disc either shadow covers.
#[test]
fn a_balls_tube_beside_another_sweep_is_cut_with_it() {
    for (back,x,r,closed) in [(0.,0.,1.,false),(0.,3.6,1.,true),(1.,0.,1.,true)] {
        let section = covered(&[Shadow::Tube([5.5-back,0.],2.),Shadow::Ball([x,0.],r)]);
        for text in wheel_and_ball(back,x,r) {
            let e = fixtures::read(&text);
            let a = admit(&e,"rod").unwrap();
            let [s] = a.sweeps() else { panic!("the wheel's sweep alone is asked: {}",a.sweeps().len()) };
            assert_eq!(matches!(s.class,Class::Closed(_)),closed,"the wheel's class");
            near(exported(&e,"rod"),PI*25.*20.-section*20.,1e-6);
        }
    }
    for text in wheel_and_ball(0.,0.,1.) { stepped_as_exported(&text,"rod"); }
}

/// The tube is a term of the blank every placement of another sweep is read on (#699 B): the beads'
/// groove placed a second time half a turn round the rod is alike to the first but for a ball's
/// bore on one side, clear of both grooves and then opening into the far one.
#[test]
fn a_balls_tube_on_one_side_parts_placements_alike_without_it() {
    for (x,opens) in [(-1.8,false),(-3.2,true)] {
        let text = beads().replace("(slides)","(slides, turns)")+"rounding := frame\nrounding turns(1) ax\n\
            construction far := groove at(under: rounding) 180deg\nfar cut rod\n"+&pip(x,0.,1.)
            +"construction bore := solid({ p | some t in (0deg, 360deg): p in pip at(under: feed) t })\nbore cut rod\n";
        let e = fixtures::read(&text);
        assert_eq!(x-1. < -3.5,opens);
        let section = covered(&[Shadow::Tube([5.5,0.],2.),Shadow::Tube([5.5,1.5],1.5),Shadow::Tube([-5.5,0.],2.),
            Shadow::Tube([-5.5,-1.5],1.5),Shadow::Ball([x,0.],1.)]);
        near(exported(&e,"rod"),PI*25.*20.-section*20.,1e-6);
    }
}

/// A ball's tube whose path no closed form carries (#699 B, #684 D), beside the generating class's
/// sheet: a torus and a ball in its tube, wider than it, rolled about a skew axis through a post.
/// The union cuts what the two cut in turn, more than the torus alone, each STL held to the field.
#[test]
fn a_balls_fitted_tube_is_cut_beside_a_generating_sweep() {
    let post = |tools: &str,tool: &str,after: &str| format!("{}{tools}{}construction removal := solid({{ p | some t in \
        (-75deg, 75deg): p in {tool} at(under: spin, seen_from: observer) t }})\n{after}{}",fixtures::tools::torus(2.),
        fixtures::motions::cradle_roll(0.25,fixtures::motions::Observer::Skew),fixtures::tools::skew_post(4.));
    let ball = pip(4.,2.,0.6);
    let cut = |text: String| {
        let e = fixtures::read(&text);
        let a = admit(&e,"part").unwrap();
        let [s] = a.sweeps() else { panic!("the torus's sweep alone is asked: {}",a.sweeps().len()) };
        assert!(matches!(s.class,Class::Generating));
        exported(&e,"part")
    };
    let alone = cut(post("","tool",""));
    let union = cut(post(&format!("{ball}construction both := solid(tool)\npip union both\n"),"both",""));
    let turn = cut(post(&ball,"tool","construction nip := solid({ p | some t in (-75deg, 75deg): \
        p in pip at(under: spin, seen_from: observer) t })\n")+"nip cut part\n");
    near(union,turn,1e-7);
    assert!(union < alone-0.01,"{union} against {alone}");
}

/// `rolled_tori`'s tori parted enough that each builds alone — the second at 2.6, its tube 0.4 — past
/// a thinner post, which the crease between them is carried through and which stands clear of where they
/// would leave a second piece of it: written as one tool within a drum about their axis (radius `r`,
/// heights `low` to 3.5) that trims it (`common`) or bores it (`cut`), or each torus so trimmed or
/// bored and its sweep cut in turn.
fn rolled_tori_within(word: &str,r: f64,low: f64,long: bool) -> String {
    let text = rolled_tori(long).replace("fix((4, 2.4)) tc2","fix((4, 2.6)) tc2")
        .replace(&fixtures::tools::skew_post(4.),&fixtures::tools::post(4.1,0.15,0.5,2.5));
    assert!(text.contains("(4, 2.6)") && text.contains("(4.1, 0.5)"));
    let (head,tail) = text.split_at(text.find("construction removal :=").unwrap());
    let within = |name: &str,of: &str| format!("construction {name} := solid({of})\ndrum {word} {name}\n");
    let drum = format!("\
in std.front {{
  private n0 := point
  private n1 := point
  private n2 := point
  private n3 := point
  fix((3, {low})) n0
  fix(({x}, {low})) n1
  fix(({x}, 3.5)) n2
  fix((3, 3.5)) n3
  private nb := line(n0, n1)
  private nw := line(n1, n2)
  private nt := line(n2, n3)
  private na := line(n3, n0)
}}
construction drum := solid(std.solids.Revolution(face(nb, nw, nt, na), about: na))
",x=3.+r);
    match long {
        false => format!("{head}{drum}{}{}",within("trimmed","lump"),tail.replace("p in lump at(","p in trimmed at(")),
        true => format!("{head}{drum}{}{}{}",within("first","tool"),within("second","bead"),
            tail.replace("p in tool at(","p in first at(").replace("p in bead at(","p in second at(")),
    }
}

/// **A union within an intersection or a cut distributes** (#699 A): `(A ∪ B) ∩ C` is
/// `(A ∩ C) ∪ (B ∩ C)` and `(A ∪ B) − C` is `(A − C) ∪ (B − C)`. The rolled tori trimmed by a drum
/// whose lower end cuts the first across its middle, and bored by one: read whole, the crease
/// between them is carried into the post (T2, which refused the body before), so each trimmed torus
/// is its own sweep. The post keeps what the long form leaves it, each STL held to the field of the
/// sweep as it is written; and what that field, the set as defined, holds of a grid over the post,
/// apart from every construction, within a part in five hundred.
#[test]
fn a_union_within_an_intersection_or_a_cut_is_swept_by_its_members() {
    for (word,r,low) in [("common",1.6,2.),("cut",0.7,0.5)] {
        let text = rolled_tori_within(word,r,low,false);
        let (union,long) = (fixtures::read(&text),fixtures::read(&rolled_tori_within(word,r,low,true)));
        let a = admit(&union,"part").unwrap_or_else(|e| panic!("{word}: {e}"));
        assert_eq!(a.sweeps().len(),2,"{word}: one sweep a torus");
        assert!(a.sweeps().iter().all(|s| matches!(s.class,Class::Generating) && s.name == "removal"));
        let built = exported(&union,"part");
        near(built,exported(&long,"part"),1e-7);
        let field = gcs_core::solid::MaterialField::read(&union.sketch,fixtures::solid(&union,"part"),1e-10).unwrap();
        // (cells of one volume each: even in the radius squared, the angle and the height)
        let (n,m,l,rr) = (24,24,192,0.15f64);
        let at = |i: usize,of: usize| (i as f64+0.5)/of as f64;
        let kept = (0..n*m*l).filter(|k| {
            let (rho,w) = (rr*at(k%n,n).sqrt(),2.*PI*at(k/n%m,m));
            field.side([4.1+rho*w.cos(),rho*w.sin(),0.5+2.*at(k/n/m,l)]) < 0.
        }).count();
        near(built,2.*PI*rr*rr*kept as f64/(n*m*l) as f64,2e-3);
        stepped_as_exported(&text,"part");
    }
}

/// A member the bound leaves nothing of sweeps nothing (#699 A): a third torus above the drum's top
/// is no sweep of the body's, which is built as it is without it.
#[test]
fn a_member_a_bound_empties_is_left_out() {
    let text = rolled_tori_within("common",1.6,2.,false);
    let third = text.replace("construction lump := solid(tool)","\
in std.front {
  private tc3 := point
  fix((4, 4.5)) tc3
  private ring3 := circle(center: tc3) hint(r: 0.3)
  radius(0.3mm) ring3
}
construction bead3 := solid(std.solids.Revolution(face(ring3), about: taxis))
construction lump := solid(tool)
bead3 union lump");
    let (two,three) = (fixtures::read(&text),fixtures::read(&third));
    assert_eq!(admit(&three,"part").unwrap_or_else(|e| panic!("{e}")).sweeps().len(),2);
    near(exported(&three,"part"),exported(&two,"part"),1e-9);
}
