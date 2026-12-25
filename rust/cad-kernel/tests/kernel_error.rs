//! **One error, from the innermost refusal to the door** (#1080): the kernel answers in
//! `KernelError` — its kind, its words, a witness, what it is about and the phase it stopped in —
//! and a typed refusal converts into it keeping its witness, so what a search inside a Boolean
//! refused arrives at `combined`'s caller with its kind and its point; said, it is its words alone.
use cad_kernel::query::{curve_surface_by,Meets,Reader,Uncertified};
use cad_kernel::space::distance;
use cad_kernel::util::meter::{self as meter,Budget,Meter,Stage};
use cad_kernel::{combined,prism,square,torus,Brep,Curve,Frame,KernelError,Kind,Op,Surface,Unbuilt,Witness};

/// A block 10 on a side, its base's middle at the origin, and a torus leaning through its side
/// `y = −5`: the plane and the torus meet in a closed curve no edge of the block crosses, which only
/// a trace follows.
fn block_and_ring() -> (Brep,Brep,[f64;3],[f64;3],f64,f64) {
    let block = prism(&square([0.,0.,0.],[0.,0.,1.],5.),0.,10.).unwrap();
    let (centre,axis,major,minor) = ([0.,0.,5.],[0.3,0.2,1.],5.,1.5);
    (block,torus(centre,axis,major,minor).unwrap(),centre,axis,major,minor)
}

/// **A meeting the trace could not follow reaches `combined`'s caller with its point** (#1080): the
/// block and the leaning torus combined with no step of the trace allowed (`util::meter`, the
/// `Trace` stage), so the plane and the torus meet in a curve that could not be traced — refused,
/// in the arrangement, with the point where they meet as its witness: a point on the block's side
/// and on the torus, the one its words name.
#[test]
fn a_meeting_the_trace_could_not_follow_reaches_combined_with_its_point() {
    let (block,ring,centre,axis,major,minor) = block_and_ring();
    let m = Meter::new(Budget::UNLIMITED.with(Stage::Trace,0));
    let e = meter::within(&m,|| combined(&block,&ring,Op::Union,0.)).expect_err("a trace with no steps follows nothing");
    assert_eq!((e.kind,e.phase),(Kind::Failed,Some("arrangement")),"{e:?}");
    let Some(Witness::Point(p)) = e.witness else { panic!("no point: {e:?} {:?}",e.witness) };
    assert!((p[1]+5.).abs() <= 1e-9 && Surface::Torus(Frame::about(centre,axis),major,minor).implicit(p).abs() <= 1e-6,"{p:?} is on neither");
    assert!(e.msg.contains(&format!("{p:?}")),"{}",e.msg);
}

/// **A build past its budget reaches `combined`'s caller stopped, with its point** (#1080): the
/// same Boolean with no step of the arrangement allowed is `Kind::Stopped` — not a failure, the
/// build's budget — stopped in the arrangement, where it was working its witness.
#[test]
fn a_build_past_its_budget_reaches_combined_stopped_with_its_point() {
    let (block,ring,..) = block_and_ring();
    let m = Meter::new(Budget::UNLIMITED.with(Stage::Arrangement,0));
    let e = meter::within(&m,|| combined(&block,&ring,Op::Union,0.)).expect_err("no step of the arrangement allowed");
    assert_eq!((e.kind,e.phase),(Kind::Stopped,Some("arrangement")),"{e:?}");
    let Some(Witness::Point(p)) = e.witness else { panic!("no point: {e:?}") };
    assert!(e.msg.contains(&format!("{p:?}")),"{}",e.msg);
}

/// **A metered Boolean traces its meetings as an unmetered one does, and stops where it always
/// does** (#1068): under a meter the traced meetings are read on every core as they are with none
/// (`boolean`'s `meetings`), and only a budget that stops them has them read again one after another,
/// the meter put back where it stood (`util::par::map_in_order`'s rule) — the block and the leaning
/// torus combined under no limit are the solid they are with no meter, their trace counted; under
/// half that count, refused twice alike, stopped in the arrangement at the same point.
#[test]
fn a_metered_boolean_traces_as_an_unmetered_one_and_stops_where_it_always_does() {
    let (block,ring,..) = block_and_ring();
    let free = combined(&block,&ring,Op::Union,0.).unwrap();
    let m = Meter::new(Budget::UNLIMITED);
    let metered = meter::within(&m,|| combined(&block,&ring,Op::Union,0.)).unwrap();
    let steps = m.count(Stage::Trace);
    assert!(steps > 2,"the meeting traced in {steps} steps");
    assert_eq!(metered.faces().len(),free.faces().len());
    let (a,b) = (cad_kernel::props::volume(&metered),cad_kernel::props::volume(&free));
    assert!((a-b).abs() <= 1e-12*b,"metered {a}, free {b}");
    let stopped = || {
        let m = Meter::new(Budget::UNLIMITED.with(Stage::Trace,steps/2));
        meter::within(&m,|| combined(&block,&ring,Op::Union,0.)).expect_err("half the trace's steps")
    };
    let (first,again) = (stopped(),stopped());
    assert_eq!(first.phase,Some("arrangement"),"{first:?}");
    assert!(first.witness.is_some(),"{first:?}");
    assert_eq!((first.kind,&first.msg,&first.witness),(again.kind,&again.msg,&again.witness),"stopped elsewhere again");
}

/// **A reading refused in `query` converts keeping its kind and witness** (#1080): a reader that
/// proves nothing (`Reader`, swapped in behind the boundary) makes the reading `Refused`, and the
/// refusal as the kernel's error is `Kind::Unproved`, the box the search could not settle its
/// witness, its words as the refusal says them — what `boolean`'s crossings hand on with `?`.
#[test]
fn a_query_refusal_converts_keeping_its_kind_and_witness() {
    struct Unsure;
    impl Reader for Unsure {
        fn read(&self,_: &Curve,_: [f64;2],_: &Surface,_: cad_kernel::tolerant::Tol) -> Result<(Meets,bool),Uncertified> {
            Err(Uncertified::Gave(cad_kernel::util::isolate::GaveUp::Unsettled {at:vec![[0.25,0.5],[0.,1.],[0.5,0.75]]}))
        }
    }
    let line = Curve::Line {p:[0.,0.,-5.],d:[0.,0.,1.]};
    let Meets::Refused(r) = curve_surface_by(&Unsure,&line,[0.,10.],&Surface::Plane(Frame::WORLD),1e-9) else { panic!("read") };
    let said = r.to_string();
    let e = KernelError::from(r);
    assert_eq!((e.kind,e.phase,e.msg.as_str()),(Kind::Unproved,Some("query"),said.as_str()));
    assert_eq!(e.witness,Some(Witness::Box(vec![[0.25,0.5],[0.,1.],[0.5,0.75]])));
    // a caller's words added keep the rest
    let e = e.saying(|m| format!("an edge against a face: {m}"));
    assert_eq!((e.kind,e.witness.is_some()),(Kind::Unproved,true));
}

/// **A march refused as shallow in `ssi` converts keeping its point** (#1080): a plane on a
/// cylinder's side touches it along a ruling, a trace seeded there is refused as shallow
/// (`ssi::Shallow`), and as the kernel's error it is unproved, its point the witness, its words as
/// before.
#[test]
fn a_shallow_march_converts_keeping_its_point() {
    use cad_kernel::ssi::trace;
    let plane = Surface::Plane(Frame::about([0.,0.,1.],[0.,0.,1.]));
    let cylinder = Surface::Cylinder(Frame::new([0.;3],[1.,0.,0.],[0.,1.,0.]),1.);
    let seed = [0.3,0.,1.];
    let refused = trace(&plane,&cylinder,&[seed],[-2.;3],[2.;3],1e-9).unwrap_err();
    let said = refused.to_string();
    let e = KernelError::from(refused);
    assert_eq!((e.kind,e.msg.as_str()),(Kind::Unproved,said.as_str()));
    let Some(Witness::Point(p)) = e.witness else { panic!("no point: {e:?}") };
    assert!(distance(p,seed) <= 1e-9,"{p:?}");
}

/// **A refusal said is its words alone** (#1080): `Display` and the `String` a caller takes are the
/// message, the kind, witness, what it is about and the phase are never words, and written out
/// (`Debug`) an error is its kind and words as before — so is a sweep's failure, `Failed("…")` —
/// so that no message the solver prints changes with what the error carries.
#[test]
fn a_refusal_said_is_its_words_alone() {
    let e = KernelError::failed("the faces do not close").at(Witness::Point([1.,2.,3.])).during("check")
        .of(cad_kernel::About::Edge(7));
    assert_eq!(e.to_string(),"the faces do not close");
    assert_eq!(format!("{e:?}"),r#"KernelError { kind: Failed, msg: "the faces do not close" }"#);
    assert_eq!(format!("{:?}",Unbuilt::Failed(e.clone())),r#"Failed("the faces do not close")"#);
    assert_eq!(String::from(e.clone()),"the faces do not close");
    // an inner refusal's witness and phase stand; what it is about is added to
    let e = e.at(Witness::Param(0.5)).during("arrangement").of(cad_kernel::About::Face(2));
    assert_eq!((e.witness,e.phase),(Some(Witness::Point([1.,2.,3.])),Some("check")));
    assert_eq!(e.about,vec![cad_kernel::About::Edge(7),cad_kernel::About::Face(2)]);
}

/// **A common is sought beside a refused union only where it may end otherwise** (#948,
/// `boolean::unioned_or_apart`): the block and the ring refused in their arrangement, which reads no
/// operation, are combined once, the error the union's own; an open block well away from a whole one,
/// refused as its union is selected, is asked its common too, which is nothing.
#[test]
fn a_union_refused_in_its_arrangement_is_not_asked_again_as_a_common() {
    use cad_kernel::boolean::unioned_or_apart;
    use cad_kernel::Context;
    let (block,ring,..) = block_and_ring();
    let empty = |c: &Brep| c.faces().is_empty();
    let budget = || Meter::new(Budget::UNLIMITED.with(Stage::Trace,0));
    let counted = Context::new();
    let (why,apart) = counted.run(|| meter::within(&budget(),|| unioned_or_apart(&block,&ring,0.,empty))).unwrap_err();
    let alone = meter::within(&budget(),|| combined(&block,&ring,Op::Union,0.)).unwrap_err();
    assert_eq!((why.to_string(),why.kind,why.phase,apart),(alone.to_string(),alone.kind,alone.phase,false));
    assert_eq!(counted.counts().combined(),1,"the arrangement was made again for the common");
    let away = prism(&square([40.,0.,0.],[0.,0.,1.],5.),0.,10.).unwrap();
    let last = away.faces().len()-1;
    let open = away.filter_faces(|i,_| i.index() != last);
    let counted = Context::new();
    let (why,apart) = counted.run(|| unioned_or_apart(&block,&open,0.,empty)).unwrap_err();
    assert_eq!((apart,counted.counts().combined()),(true,2),"{why}");
}
