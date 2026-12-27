//! **A chain's `-> tangent` runs on** (spec 0.273): the walk leaves one link in the direction it
//! enters the next, whatever the seeds say.  Read here off the drawing alone — the direction each
//! link leaves the shared point in — and never off the row or the orientation that hold it.
use gcs_core::{newton::Method,model::{EntKind,EntRef,Sketch},*};

fn elaborated(source: &str,what: &str) -> program::Elaborated {
    let (mut p,errors) = crate::common::parse(source);
    assert!(errors.is_empty(),"{what}: {errors:?}");
    assert!(modules::link(&mut p,&mut library::resolve).is_empty(),"{what}");
    program::elaborate(&p)
}

type V = [f64;3];
fn sub(p: V,q: V) -> V { std::array::from_fn(|i| p[i]-q[i]) }
fn dot(p: V,q: V) -> f64 { p[0]*q[0]+p[1]*q[1]+p[2]*q[2] }
fn cross(p: V,q: V) -> V { [p[1]*q[2]-p[2]*q[1],p[2]*q[0]-p[0]*q[2],p[0]*q[1]-p[1]*q[0]] }

/// The direction `e` runs in as it leaves the end of it at `at`, of unit length; `None` where it
/// has no end there.
fn leaves(sk: &Sketch,e: EntRef,at: V) -> Option<V> {
    let ends = match e.kind {
        EntKind::Line => [sk.lines[e.i()].p1,sk.lines[e.i()].p2],
        EntKind::Arc => [sk.arcs[e.i()].start,sk.arcs[e.i()].end],
        _ => return None,
    }.map(|p| sk.lifted(p as usize));
    let which = ends.iter().position(|&p| dot(sub(p,at),sub(p,at)) < 1e-12)?;
    let d = match e.kind {
        EntKind::Line => sub(ends[1-which],at),
        _ => {
            let c = sk.arcs[e.i()].center as usize;
            let n = sk.basis(sk.plane_of(c).unwrap()).normal();
            // counter-clockwise from its start, back clockwise from its end
            cross(if which == 0 { n } else { n.map(|x| -x) },sub(at,sk.lifted(c)))
        }
    };
    let n = dot(d,d).sqrt();
    Some(d.map(|x| x/n))
}

/// How each tangency at a corner a line and an arc, or two arcs, share passes through it: −1
/// where the walk runs on, the two leaving it opposite ways, and +1 at a cusp.
fn joints(sk: &Sketch) -> Vec<f64> {
    sk.constraints.iter().filter(|c| !c.claim)
        .filter(|c| c.kind.operator().is_some_and(|(w,_)| w == "tangent"))
        .filter_map(|c| {
            let (a,b,at) = (c.args[0].ent(),c.args[1].ent(),sk.lifted(c.contact_point(sk)?));
            Some(dot(leaves(sk,a,at)?,leaves(sk,b,at)?))
        }).collect()
}

/// `source`'s statements with every `hint(…)` taken out: a clause, and an argument that is one.
fn unhinted(source: &str) -> String {
    let source: String = source.lines().map(|l| l.split("//").next().unwrap().trim_end().to_string()+"\n").collect();
    let (mut out,mut rest) = (String::new(),&source[..]);
    while let Some(i) = rest.find("hint(") {
        out.push_str(rest[..i].trim_end_matches(' '));
        let argument = out.ends_with(['(',',',':']);
        let mut depth = 0;
        let end = rest[i..].char_indices().find(|&(_,c)| {
            depth += match c { '(' => 1,')' => -1,_ => 0 };
            c == ')' && depth == 0
        }).unwrap().0;
        rest = &rest[i+end+1..];
        if argument {
            // the slot's name goes with it, and one comma
            if out.ends_with(':') {
                out.truncate(out.rfind(['(',',']).unwrap()+1);
            }
            match rest.strip_prefix(',') {
                Some(r) => rest = r.trim_start(),
                None if out.ends_with(',') => { out.pop(); }
                None => {}
            }
        }
    }
    out+rest
}

/// The shipped walks, each with how many of its joints are tangent at an arc, and whether it has
/// a solution: one is a drawing in conflict.
const SHIPPED: [(&str,&str,usize,bool);10] = [
    ("belt_wrap",include_str!("../../examples/belt_wrap.sv"),4,true),
    ("bent_pipe",include_str!("../../examples/paths/bent_pipe.sv"),4,true),
    ("routed_line",include_str!("../../examples/paths/routed_line.sv"),6,true),
    ("s_bend",include_str!("../../examples/paths/s_bend.sv"),4,true),
    ("slotted_link",include_str!("../../examples/slotted_link.sv"),4,true),
    ("rect_fillets",include_str!("../../examples/rect_fillets.sv"),8,true),
    ("rect_fillets_under",include_str!("../../examples/rect_fillets_under.sv"),8,true),
    ("rect_fillets_conflict",include_str!("../../examples/rect_fillets_conflict.sv"),8,false),
    ("pipe",include_str!("../../examples/lofts/pipe.sv"),4,true),
    ("square_to_circle",include_str!("../../examples/lofts/square_to_circle.sv"),8,true),
];

#[test]
fn a_shipped_walk_runs_on_with_no_hint_said() {
    let mut wrong = vec![];
    for (name,source,n,solves) in SHIPPED {
        for (said,text) in [("hinted",source.to_string()),("unhinted",unhinted(source))] {
            let mut e = elaborated(&text,name);
            let r = solve::solve(&mut e.sketch,Default::default());
            let at = joints(&e.sketch);
            let on = at.len() == n && at.iter().all(|c| (c+1.).abs() < if solves { 1e-9 } else { 1e-2 });
            if !(on && e.ok() && r.success == solves) { wrong.push((name,said,r.success,at)); }
        }
    }
    assert!(wrong.is_empty(),"{wrong:?}");
}

fn front(body: &str) -> String {
    format!("unit mm\nuse std\nuse std.place (horizontal)\nin std.front {{\n{body}}}\n")
}

fn solved(source: &str) -> program::Elaborated {
    let mut e = elaborated(source,source);
    assert!(e.ok(),"{source}\n{:?}",e.diags);
    assert!(solve::solve(&mut e.sketch,Default::default()).success,"{source}");
    e
}

fn at(e: &program::Elaborated,name: &str) -> (f64,f64) {
    e.sketch.point_xy(e.map.entity_path(&e.sketch,name).unwrap().i())
}

/// A quarter of a circle of radius 10 from the origin to `P`, up there, and a second arc of radius
/// 5 leaving it, its centre `c2` started at `x`.
fn two_arcs(sense: &str,joint: &str,x: f64) -> String {
    front(&format!("a := point\nfix((0, 0)) a\nc1 := point\nfix((0mm, 10mm)) c1\n\
        P := point hint((10, 10))\nfix((10mm, 10mm)) P\nc2 := point hint(({x}, 10.4))\n\
        k1 := arc(center: c1, start: a, end: P)\n\
        k2 := arc(center: c2, start: P, end: hint((10, 15)){sense})\nradius(5mm) k2\n{joint}"))
}

/// **Two arcs run on, turning on or turning back**, from a start on either side of the joint: one
/// row with one root (E040 through 0.272).
#[test]
fn two_arcs_run_on_whichever_side_they_start() {
    for (sense,x) in [("",5.),(", sense: cw",15.)] {
        for start in [5.3,9.,11.,14.6,20.] {
            let e = solved(&two_arcs(sense,"k1 -> tangent k2\n",start));
            let c = at(&e,"c2");
            assert!((c.0-x).abs() < 1e-6 && (c.1-10.).abs() < 1e-6,"{sense} from {start}: {c:?}");
            let j = joints(&e.sketch);
            assert!(j.len() == 1 && (j[0]+1.).abs() < 1e-9,"{sense} from {start}: {j:?}");
        }
    }
}

/// The same between links the chain declares, where the parser writes the row.
#[test]
fn two_arcs_a_chain_declares_run_on() {
    let e = solved(&front("a := point\nfix((0, 0)) a\nc1 := point\nfix((0mm, 10mm)) c1\n\
        P := point hint((10, 10))\nfix((10mm, 10mm)) P\nc2 := point hint((16, 10))\n\
        (k1 := arc(center: c1, start: a, end: P)) -> tangent (k2 := arc(center: c2))\n\
        radius(5mm) k2\n"));
    assert!((at(&e,"c2").0-5.).abs() < 1e-6,"{:?}",at(&e,"c2"));
}

/// **A joint that may double back** is a plain corner with the tangency at its point beside it:
/// it holds on both sides, and the start chooses.
#[test]
fn a_cusp_is_a_corner_and_a_tangency_at_its_point() {
    for (start,x) in [(5.3,5.),(14.6,15.)] {
        let e = solved(&two_arcs("","k1 -> k2\nk1 tangent(at: P) k2\n",start));
        assert!((at(&e,"c2").0-x).abs() < 1e-6,"from {start}: {:?}",at(&e,"c2"));
        assert!(e.sketch.orientations.is_empty());
    }
    for (start,back) in [(-9.,-1.),(9.,1.)] {
        let e = solved(&front(&format!("P := point\nfix((0, 0)) P\nc := point\nfix((0mm, 10mm)) c\n\
            q := point hint(({start}, 0.5))\nl := line(q, P)\nlength(10mm) l\n\
            k := arc(center: c, start: P, end: hint((10, 10)))\nl -> k\nk tangent(at: P) l\n")));
        assert!((at(&e,"q").0-10.*back).abs() < 1e-6,"from {start}: {:?}",at(&e,"q"));
    }
}

/// Said on its own of two arcs' ends, `tangent` names no walk: it holds on both sides, as it does
/// at their point by name, and the start chooses (#952).
#[test]
fn an_end_named_alone_is_either_side_between_arcs() {
    for (start,x) in [(5.3,5.),(14.6,15.)] {
        let e = solved(&two_arcs("","k1 tangent(at: end) k2\n",start));
        assert!((at(&e,"c2").0-x).abs() < 1e-6,"from {start}: {:?}",at(&e,"c2"));
    }
}

/// An orientation said beside a joint and against it leaves nothing that is both.
#[test]
fn an_orientation_against_a_joint_leaves_nothing() {
    for (turn,holds) in [("q, P, c",true),("P, q, c",false)] {
        let mut e = elaborated(&front(&format!("P := point\nfix((0, 0)) P\nc := point\nfix((0mm, 10mm)) c\n\
            q := point hint((-9, 0.5))\nl := line(q, P)\n\
            k := arc(center: c, start: P, end: hint((10, 10)))\nl -> tangent k\n\
            ccw({turn})\n")),turn);
        assert!(e.ok(),"{turn}: {:?}",e.diags);
        assert_eq!(solve::solve(&mut e.sketch,Default::default()).success,holds,"{turn}");
    }
}

/// **In space too**: an arc and a line drawn out of its plane, from starts either side of the
/// joint and with the arc entered or left there.
#[test]
fn a_line_and_an_arc_run_on_in_space() {
    let doc = |far: &str,joint: &str| format!("unit mm\nuse std\nc := point hint((0, 10, 1))\n\
        a := point hint((0, 0, 0))\nb := point hint((10, 10, 3))\nk := arc(center: c, start: a, end: b)\n\
        d := point hint({far})\n{joint}\n");
    let cos = |e: &program::Elaborated,p: &str,enters: bool| {
        let v = |n: &str| e.sketch.lifted(e.map.entity_path(&e.sketch,n).unwrap().i());
        let (a,b,c,d,at) = (v("a"),v("b"),v("c"),v("d"),v(p));
        // the arc turns less than half a turn here, so its normal is its ends' own
        let k = e.map.entity_path(&e.sketch,"k").unwrap().i();
        let arc = &e.sketch.arcs[k];
        assert!(e.sketch.arc_length(k) < std::f64::consts::PI*e.sketch.params[arc.radius as usize].value);
        let round = cross(cross(sub(a,c),sub(b,c)),sub(at,c));
        let line = if enters { sub(at,d) } else { sub(d,at) };
        dot(round,line)/(dot(round,round)*dot(line,line)).sqrt()
    };
    for (far,joint,p,enters) in [
        ("(20, 20, 0)","l := line(b, d)\nk -> tangent l","b",false),
        ("(3, -5, 1)","l := line(b, d)\nk -> tangent l","b",false),
        ("(-20, 0, 2)","l := line(d, a)\nl -> tangent k","a",true),
        ("(20, 1, 2)","l := line(d, a)\nl -> tangent k","a",true),
    ] {
        let e = solved(&doc(far,joint));
        let got = cos(&e,p,enters);
        assert!((got-1.).abs() < 1e-9,"{joint} from {far}: {got}");
    }
    // said on its own it holds at the cusp too
    let e = solved(&doc("(3, -5, 1)","l := line(b, d)\nk tangent(at: b) l"));
    assert!((cos(&e,"b",false)+1.).abs() < 1e-9);
}

/// What a report calls a joint is what a document may write, and a drawing written back as source
/// keeps it: an infix `k tangent(at: end) l` would let the walk double back.
#[test]
fn a_joint_is_named_as_it_is_written() {
    let line = |joint: &str| front(&format!("P := point\nfix((0, 0)) P\nc := point\nfix((0mm, 10mm)) c\n\
        {joint}"));
    for (source,want) in [
        (two_arcs("","k1 -> tangent k2\n",5.),"k1 -> tangent k2"),
        (line("l := line(hint((-9, 1)), P)\nk := arc(center: c, start: P, end: hint((10, 10)))\nl -> tangent k\n"),"l -> tangent k"),
        (line("l := line(P, hint((9, 1)))\nk := arc(center: c, start: hint((-10, 10)), end: P)\nk -> tangent l\n"),"k -> tangent l"),
    ] {
        let e = solved(&source);
        let said: Vec<_> = e.sketch.user_constraints().iter()
            .filter(|c| c.kind.operator().is_some_and(|(w,_)| w == "tangent"))
            .map(|c| io::describe_with(c,None,&|x| e.map.name_of(x).cloned())).collect();
        assert_eq!(said,[want]);
        let mut p = program::to_program(&e.sketch);
        let text = syntax::render_flat(&mut p).unwrap().to_string();
        let (flat,errors) = crate::common::parse(&text);
        assert!(errors.is_empty(),"{errors:?}\n{text}");
        let again = program::elaborate(&flat);
        assert!(again.ok(),"{:?}\n{text}",again.diags);
        assert_eq!(io::dumps(&e.sketch,None),io::dumps(&again.sketch,None),"{text}");
    }
}

/// **A flat that vanishes at a loft's end** is a joint of no length there, and the station is
/// solved on it: a rounded square running to a circle is `4h²L − (4 − π)h²L/3` at every size.
#[test]
fn a_flat_may_vanish_at_a_lofts_end() {
    let source = include_str!("../../examples/lofts/square_to_circle.sv");
    assert!(!source.contains("hint("),"the section is seeded");
    for h in [6.,7.,8.,10.,12.,13.,20.,25.,50.] {
        let e = solved(&source.replace("half := 10mm",&format!("half := {h}mm")));
        let i = e.map.entity_path(&e.sketch,"transition").unwrap().i();
        let x = e.sketch.exact_solid(i).unwrap_or_else(|m| panic!("{h}: {m}"));
        let got = brep::props::volume(&x.brep)/x.mm.powi(3);
        let want = 30.*h*h*(4.-(4.-std::f64::consts::PI)/3.);
        assert!((got-want).abs() < 1e-9*want,"{h}: {got} for {want}");
    }
}

/// **What a drag does at the turn-back point**, where the line's length is nil and the walk would
/// double back past it.  A line's end dragged through its joint stops there, and the solve that
/// follows gives the line its length again on the side it was; an arc's centre dragged through its
/// own stops short of it.  Neither comes out a cusp.
#[test]
fn a_drag_through_the_turn_back_point_stops_there() {
    let drag = |e: &mut program::Elaborated,p: &str,to: (f64,f64)| {
        let i = e.map.entity_path(&e.sketch,p).unwrap().i();
        let from = e.sketch.point_xy(i);
        let mut d = decompose::PlanDrag::new(&e.sketch,i,from.0,from.1,None,0.05);
        for k in 1..=60 {
            let t = k as f64/60.;
            d.move_to(&mut e.sketch,None,from.0+t*(to.0-from.0),from.1+t*(to.1-from.1));
        }
        d.end();
    };
    let mut line = solved(&front("P := point\nfix((0, 0)) P\nc := point\nfix((0mm, 10mm)) c\n\
        q := point hint((-9, 0))\nl := line(q, P)\n\
        k := arc(center: c, start: P, end: hint((10, 10)))\nl -> tangent k\n"));
    drag(&mut line,"q",(-4.,0.));
    assert!((at(&line,"q").0+4.).abs() < 1e-6,"{:?}",at(&line,"q"));
    drag(&mut line,"q",(9.,0.));
    assert!(at(&line,"q").0 < 1e-6,"{:?}",at(&line,"q"));
    assert!(solve::solve(&mut line.sketch,Default::default()).success);
    assert!(at(&line,"q").0 < -1e-3 && (joints(&line.sketch)[0]+1.).abs() < 1e-9);
    let mut arc = solved(&two_arcs("","k1 -> tangent k2\n",5.).replace("radius(5mm) k2\n",""));
    drag(&mut arc,"c2",(16.,10.));
    assert!(at(&arc,"c2").0 < 10. && (joints(&arc.sketch)[0]+1.).abs() < 1e-9,"{:?}",at(&arc,"c2"));
}

/// **A dragged rectangle keeps its fillets**: a corner pulled round a circle a fifth of the
/// drawing across leaves each a quarter turn at every frame.  Through 0.272 one was 270° for seven
/// of the 25, its line doubled back over it.
#[test]
fn a_dragged_rectangle_keeps_its_fillets() {
    let mut sk = examples::rect_fillets(60.,40.,8.,0.);
    assert!(solve::solve(&mut sk,Default::default()).success);
    let (x,y) = sk.point_xy(0);
    let r = 0.2*sk.extent();
    let mut d = solve::Drag::new(&mut sk,0,x,y,Method::DogLeg,1.,Vec::new(),0.05);
    for k in 0..=24 {
        let t = std::f64::consts::TAU*k as f64/24.;
        d.move_to(&mut sk,x+r*(t.cos()-1.),y+r*t.sin());
        for i in 0..4 {
            let (a,b) = sk.arc_angles(i);
            assert!((b-a-std::f64::consts::FRAC_PI_2).abs() < 1e-3,"frame {k}: arc {i} turns {}",b-a);
        }
    }
    d.end(&mut sk);
}

/// **A side shorter than the two fillets it is between is met by looping them**: 3 1/8 between
/// rounds of 10 is a figure, each round running on through 270°, not one doubled back at a joint.
#[test]
fn a_side_shorter_than_its_fillets_is_met_by_loops() {
    let mut sk = examples::rect_fillets(100.,60.,10.,0.);
    assert!(solve::solve(&mut sk,Default::default()).success);
    let id = sk.constraints.iter().find(|c| c.kind == constraints::CKind::Distance).unwrap().id;
    expr::set_dimension(&mut sk,id,"d","3 1/8").unwrap();
    let r = solve::solve(&mut sk,Default::default());
    assert!(r.success,"{}",r.message);
    let at = joints(&sk);
    assert!(at.len() == 8 && at.iter().all(|c| (c+1.).abs() < 1e-9),"{at:?}");
    let turns: Vec<f64> = (0..4).map(|i| { let (a,b) = sk.arc_angles(i); (b-a).to_degrees() }).collect();
    assert!(turns.iter().all(|t| (t-270.).abs() < 1e-6),"{turns:?}");
}

/// What is said of a looping outline (W123) where the drawing of `e` stands, and where.
fn looped(e: &program::Elaborated,source: &str) -> Vec<(String,String)> {
    program::solid_diagnostics(&e.sketch,&e.map,&e.program).into_iter()
        .filter(|d| d.code == program::Code::W123)
        .map(|d| (source[d.span.lo as usize..d.span.hi as usize].to_string(),d.message)).collect()
}

/// **An outline that loops at a round is said** (W123), at the arc's statement: the rectangle
/// whose sides are shorter than their fillets, once for each.  A teardrop's nose, turning more
/// than half round between two lines that meet at its point, says nothing, nor does a belt about
/// two pulleys, nor any walk the library ships.
#[test]
fn an_outline_that_loops_at_a_round_is_said() {
    let source = include_str!("../../examples/rect_fillets.sv");
    assert!(source.contains("param w := 100\n"));
    let short = source.replace("param w := 100\n","param w := 3 1/8\n");
    let e = solved(&short);
    let said = looped(&e,&short);
    let turns: Vec<f64> = (0..4).map(|i| { let (a,b) = e.sketch.arc_angles(i); (b-a).to_degrees() }).collect();
    assert!(turns.iter().all(|t| (t-270.).abs() < 1e-6),"{turns:?}");
    assert_eq!(said.len(),4,"{said:?}");
    // and to the page, which asks the warnings alone, where one could be said
    let alone = program::solved_warnings(&e.sketch,&e.map,&e.program);
    assert_eq!(alone.iter().filter(|d| d.code == program::Code::W123).count(),4,"{alone:?}");
    assert!(program::may_warn(&e.sketch));
    assert!(said[0].0.starts_with("(a_br := arc") || said[0].0.starts_with("a_br := arc"),"{said:?}");
    assert_eq!(said[0].1,"the outline crosses itself at `a_br`, which turns 270°: `bottom` and `right`, which it runs \
        between, cross each other.  A side shorter than the rounds at its ends is met this way — give the side more \
        length or the round a smaller radius");

    let teardrop = front("  tip := point\n  o := point\n  fix((0, 0)) o\n  fix((0, 30)) tip\n  \
        (up := line(hint((9, 5)), tip)) -> (down := line(tip, hint((-9, 5)))) -> tangent \
        radius(10) (nose := arc(center: o)) -> tangent close\n");
    let e = solved(&teardrop);
    let (a,b) = e.sketch.arc_angles(0);
    assert!(b-a > 1.1*std::f64::consts::PI,"the nose turns {}",b-a);
    assert_eq!(looped(&e,&teardrop),[]);

    for (name,source,_,solves) in SHIPPED {
        let mut e = elaborated(source,name);
        let r = solve::solve(&mut e.sketch,Default::default());
        assert_eq!(r.success,solves,"{name}");
        assert_eq!(looped(&e,source),[],"{name}");
    }
}
