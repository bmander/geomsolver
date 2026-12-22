//! **What a caller sets is one context passed in** (#1082): the kernel reads no environment, keeps
//! nothing beside what it reads but in `util` (the numerical ground, where the context, the meter,
//! the warm starts and the pool's own thread marks live), and what is read once of a curve or a
//! sheet is kept in it.  The gates are read from the source, as the layers are (`layers::tokens`):
//! a `static` or a `thread_local!` outside `util`, and a read of the environment anywhere in the
//! crate, fail the suite with no exception.  Beside them, what the context promises: the variables
//! it is read from, a piece of work run under it on every core, and its counts its own.
use crate::layers::{files,tokens,Tok};
use cad_kernel::{Context,Say};
use std::path::Path;

fn src() -> std::path::PathBuf { Path::new(env!("CARGO_MANIFEST_DIR")).join("src") }

/// Every `(file, line)` of the crate's source, `util` left out where `outside_util`, at which
/// `matches` reads a token and the next.
fn found(outside_util: bool,matches: impl Fn(&[(Tok,usize)]) -> bool) -> Vec<String> {
    let src = src();
    let mut all: Vec<std::path::PathBuf> = files(&src).into_iter().filter(|(_,m,_)| !(outside_util && m == "util")).map(|f| f.0).collect();
    all.push(src.join("lib.rs"));
    let mut out = Vec::new();
    for path in all {
        let toks = tokens(&std::fs::read_to_string(&path).unwrap());
        for k in 0..toks.len() {
            if matches(&toks[k..]) { out.push(format!("{}:{}",path.strip_prefix(&src).unwrap().display(),toks[k].1)) }
        }
    }
    out
}

/// **No `static` and no `thread_local!` outside `util`**: what an operation keeps is a field of it,
/// what is read once of a curve or a sheet is kept in it (`util::kept`), and what a caller sets is
/// the context (`util::context`).
#[test]
fn no_static_and_no_thread_local_outside_util() {
    let ident = |t: &(Tok,usize),s: &str| matches!(&t.0,Tok::Ident(x) if x == s);
    let statics = found(true,|t| ident(&t[0],"static") || ident(&t[0],"thread_local"));
    assert!(statics.is_empty(),"a static or a thread-local outside util, at {statics:?}");
}

/// **No read of the environment in the crate**: the CLI and the FFI read theirs and make a context
/// of it (`Context::from_vars`).
#[test]
fn no_read_of_the_environment_in_the_crate() {
    let ident = |t: &(Tok,usize),s: &str| matches!(&t.0,Tok::Ident(x) if x == s);
    let reads = found(false,|t| t.len() > 2 && ident(&t[0],"env") && t[1].0 == Tok::Path
        && matches!(&t[2].0,Tok::Ident(x) if x.starts_with("var")));
    assert!(reads.is_empty(),"the environment read at {reads:?}");
}

/// **The gates see what they look for**: the tokens of a `static`, a `thread_local!` and a read of
/// the environment are found, and a lifetime `'static`, a comment and a string are not.
#[test]
fn the_gates_see_what_they_look_for() {
    let idents = |s: &str| tokens(s).into_iter().filter_map(|t| match t.0 { Tok::Ident(x) => Some(x),_ => None }).collect::<Vec<_>>();
    assert!(idents("static N: u8 = 0;").contains(&"static".to_string()));
    assert!(idents("thread_local! { }").contains(&"thread_local".to_string()));
    assert!(idents("let x = std::env::var_os(\"X\");").contains(&"var_os".to_string()));
    for quiet in ["fn f(x: &'static str) {}","// static thread_local env::var","let s = \"static\";"] {
        let found = idents(quiet);
        assert!(!found.iter().any(|x| x == "static" || x == "thread_local" || x == "var_os" || x == "var"),"{quiet}: {found:?}");
    }
}

/// **A context is what its variables ask** (`Context::from_vars`): each topic said where its
/// variable is set, the plan plain where `SOLVENT_PLAN` says `plain`, a trim meeting every pair
/// where `SOLVENT_TRIM_EVERY` is set, a failed build written where `SOLVENT_SWEEP_DUMP` names; and
/// nothing of it where none is.
#[test]
fn a_context_is_what_its_variables_ask() {
    let none = Context::from_vars(|_| None);
    assert!(Say::ALL.iter().all(|&s| !none.says(s)));
    assert_eq!(none.plan(),cad_kernel::Mode::Planned);
    assert!(!none.every_pair() && none.dump().is_none());
    let vars = [("SOLVENT_BREP_DEBUG","1"),("SOLVENT_TRIM_DEBUG",""),("SOLVENT_PLAN","plain"),("SOLVENT_TRIM_EVERY","1"),
        ("SOLVENT_SWEEP_DUMP","/tmp/x")];
    let some = Context::from_vars(|k| vars.iter().find(|v| v.0 == k).map(|v| v.1.into()));
    let said: Vec<Say> = Say::ALL.into_iter().filter(|&s| some.says(s)).collect();
    assert_eq!(said,[Say::Booleans,Say::Trim]);
    assert_eq!(some.plan(),cad_kernel::Mode::Plain);
    assert!(some.every_pair());
    assert_eq!(some.dump(),Some(Path::new("/tmp/x")));
    assert_eq!(Context::from_vars(|k| (k == "SOLVENT_PLAN").then(|| "planned".into())).plan(),cad_kernel::Mode::Planned);
}

/// **A context run reaches every core it is read on, and is put back after** (`Context::run`): the
/// parallel map's workers run under the caller's, and outside it the thread's is the default
/// again, a panic inside it too.
#[test]
fn a_context_run_reaches_every_core_and_is_put_back() {
    use cad_kernel::util::context::current;
    let said = Context::new().saying(Say::Tube);
    let read = said.run(|| cad_kernel::util::par::indices(64,|_| current().says(Say::Tube)));
    assert!(read.iter().all(|&x| x),"a worker ran under another context");
    assert!(!current().says(Say::Tube),"the context outlived its run");
    let _ = std::panic::catch_unwind(|| said.run(|| panic!("inside")));
    assert!(!current().says(Say::Tube),"the context outlived a run that panicked");
}

/// **Counts are the context's** (`Counts`): a net's area read under one counts its integrand's reads
/// there, its workers' too, and none under another; a clone counts with its original, and the area
/// is the same bits counted or not.
#[test]
fn counts_are_the_contexts() {
    use crate::brep::cells;
    let net = cells::net(cells::knots(-1.,1.,16,0.4),cells::knots(-1.,1.,12,0.3),|t,_,s,_| [t,s,0.],None);
    let p = [[-0.5,-0.5],[0.5,-0.5],[0.5,0.5],[-0.5,0.5]];
    let b = cells::face(cells::surface(net),vec![(0..4).map(|i| (cells::line(p[i],p[(i+1)%4]),false,false)).collect()]);
    let (one,other) = (Context::new(),Context::new());
    let area = one.run(|| cad_kernel::props::area(&b,&b.faces()[0]));
    assert!(one.counts().reads() > 0);
    assert_eq!(other.counts().reads(),0);
    assert_eq!(area.to_bits(),cad_kernel::props::area(&b,&b.faces()[0]).to_bits(),"counted, the area is another");
    let before = one.counts().reads();
    one.clone().run(|| cad_kernel::props::area(&b,&b.faces()[0]));
    assert!(one.counts().reads() > before,"a clone counts apart from its original");
}

/// **A Boolean refused is written to be made again**, with the meetings its operands give, where the
/// context says a failed build is written, and read back is refused in the same words; one that is
/// made writes nothing, nor does one under a context that names nowhere.
#[test]
fn a_refused_boolean_is_written_to_be_made_again() {
    use cad_kernel::boolean::Op;
    use cad_kernel::build::{block,face,Profile,ProfileEdge};
    use cad_kernel::swept::dump::{load_boolean,refusals};
    let dir = std::env::temp_dir().join(format!("cad-kernel-refused-{}",std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let b = block([0.;3],[2.,2.,2.]).unwrap();
    // a face alone, which bounds nothing: no solid is left of a block cut by it
    let corners = [[1.,-1.,1.],[3.,-1.,1.],[3.,3.,1.],[1.,3.,1.]];
    let open = face(&Profile {origin:corners[0],normal:[0.,0.,1.],names:Vec::new(),
        loops:vec![(0..4).map(|i| ProfileEdge::Line {a:corners[i],b:corners[(i+1)%4]}).collect()]}).unwrap();
    let cut = |c: cad_kernel::Context,x: &cad_kernel::Brep| refusals(c).run(|| cad_kernel::boolean::combined(&b,x,Op::Cut,0.));
    let to = || cad_kernel::Context::new().dumping_to(&dir);
    assert!(cut(to(),&block([1.;3],[3.;3]).unwrap()).is_ok());
    assert!(cut(cad_kernel::Context::new(),&open).is_err());
    assert!(!dir.exists(),"something written with nothing refused, or nowhere named");
    let why = cut(to(),&open).unwrap_err().to_string();
    let r = load_boolean(&dir.join("boolean-000")).unwrap();
    assert_eq!(r.operands[0].faces().len(),6);
    assert_eq!(r.operands[1].faces().len(),1);
    assert!(why.contains(&r.why) || r.why.contains(&why),"written {:?}, refused {why:?}",r.why);
    assert_eq!(r.replay().unwrap_err().to_string(),r.why);
    std::fs::remove_dir_all(&dir).unwrap();
}
