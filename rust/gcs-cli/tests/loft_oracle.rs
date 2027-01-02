//! **OCCT's lofts and pipes as the oracle of the lofts written in Solvent** (#243): each a document
//! whose solid this kernel builds exactly, held to the same sections laid through by OCCT.
#[path="../src/cad/native.rs"]
#[allow(dead_code)]
mod native;
#[path="../src/cad/progress.rs"]
#[allow(dead_code)]
mod progress;
use gcs_core::brep::boolean::{boolean,Op};
use gcs_core::brep::geom::Rigid;
use gcs_core::brep::{build,props,step,topo::Brep};
use gcs_core::space::{add,distance,scale};
use std::os::raw::{c_int,c_void};

extern "C" {
    fn solvent_cad_line(cad: *mut c_void,a: *const f64,b: *const f64) -> c_int;
    fn solvent_cad_circle(cad: *mut c_void,c: *const f64,n: *const f64,x: *const f64,r: f64,start: f64,end: f64) -> c_int;
    fn solvent_cad_bspline(cad: *mut c_void,degree: c_int,count: c_int,poles: *const f64,knots: *const f64,weights: *const f64) -> c_int;
    fn solvent_cad_face(cad: *mut c_void,edges: *const c_int,count: c_int) -> c_int;
    fn solvent_cad_prism(cad: *mut c_void,face: c_int,at: *const f64,by: *const f64) -> c_int;
    fn solvent_cad_revolve(cad: *mut c_void,face: c_int,at: *const f64,axis: *const f64,angle: f64) -> c_int;
    fn solvent_cad_boolean(cad: *mut c_void,a: c_int,b: c_int,operation: c_int) -> c_int;
    fn solvent_cad_through(cad: *mut c_void,edges: *const c_int,sections: c_int,per: c_int,ruled: c_int) -> c_int;
    fn solvent_cad_rail(cad: *mut c_void,count: c_int,points: *const f64,ends: *const f64) -> c_int;
    fn solvent_cad_helix(cad: *mut c_void,origin: *const f64,axis: *const f64,x: *const f64,r: f64,pitch: f64,turns: f64) -> c_int;
    fn solvent_cad_railed(cad: *mut c_void,rails: *const c_int,count: c_int) -> c_int;
    fn solvent_cad_pipe(cad: *mut c_void,spine: *const c_int,links: c_int,section: *const c_int,count: c_int,about: *const f64,
        beside: *const c_int,followed: c_int,tolerance: f64) -> c_int;
    fn solvent_cad_area(cad: *mut c_void,id: c_int,output: *mut f64) -> c_int;
}

type V = [f64;3];

/// What OCCT is asked, over the session's handles.
struct Occt(native::Session);
impl Occt {
    fn got(&self,id: c_int,what: &str) -> c_int { self.0.result(id).unwrap_or_else(|e| panic!("OCCT's {what}: {e}")) }
    fn line(&self,a: V,b: V) -> c_int { self.got(unsafe { solvent_cad_line(self.0.as_ptr(),a.as_ptr(),b.as_ptr()) },"line") }
    fn arc(&self,c: V,n: V,x: V,r: f64,[a,b]: [f64;2]) -> c_int {
        self.got(unsafe { solvent_cad_circle(self.0.as_ptr(),c.as_ptr(),n.as_ptr(),x.as_ptr(),r,a,b) },"arc")
    }
    fn polygon(&self,p: &[V]) -> Vec<c_int> { (0..p.len()).map(|k| self.line(p[k],p[(k+1)%p.len()])).collect() }
    fn through(&self,sections: &[Vec<c_int>],ruled: bool) -> c_int {
        let edges = sections.concat();
        self.got(unsafe { solvent_cad_through(self.0.as_ptr(),edges.as_ptr(),sections.len() as c_int,sections[0].len() as c_int,ruled as c_int) },"loft")
    }
    /// The rail through `p` as `spline(through: …)` has it: a span a unit, each end straight out or
    /// along the way given it.
    fn rail(&self,p: &[V],along: [Option<V>;2]) -> c_int {
        let m = rates(p,along);
        let ends = [m[0],m[p.len()-1]];
        self.got(unsafe { solvent_cad_rail(self.0.as_ptr(),p.len() as c_int,p.as_ptr().cast(),ends.as_ptr().cast()) },"rail")
    }
    fn helix(&self,o: V,axis: V,x: V,r: f64,pitch: f64,turns: f64) -> c_int {
        self.got(unsafe { solvent_cad_helix(self.0.as_ptr(),o.as_ptr(),axis.as_ptr(),x.as_ptr(),r,pitch,turns) },"helix")
    }
    fn spline(&self,p: &[V],w: &[f64]) -> c_int {
        // (one span of degree three: a rational Bézier's four poles)
        self.got(unsafe { solvent_cad_bspline(self.0.as_ptr(),3,4,p.as_ptr().cast(),[0.,0.,0.,0.,1.,1.,1.,1.].as_ptr(),w.as_ptr()) },"spline")
    }
    fn railed(&self,rails: &[c_int]) -> c_int {
        self.got(unsafe { solvent_cad_railed(self.0.as_ptr(),rails.as_ptr(),rails.len() as c_int) },"walls between rails")
    }
    fn revolved(&self,edges: &[c_int],at: V,axis: V) -> c_int {
        let f = self.got(unsafe { solvent_cad_face(self.0.as_ptr(),edges.as_ptr(),edges.len() as c_int) },"face");
        self.got(unsafe { solvent_cad_revolve(self.0.as_ptr(),f,at.as_ptr(),axis.as_ptr(),std::f64::consts::TAU) },"turn")
    }
    fn pipe(&self,spine: &[c_int],section: &[c_int],about: Option<V>,beside: &[c_int],tol: f64) -> c_int {
        let a = about.as_ref().map_or(std::ptr::null(),|a| a.as_ptr());
        self.got(unsafe { solvent_cad_pipe(self.0.as_ptr(),spine.as_ptr(),spine.len() as c_int,section.as_ptr(),section.len() as c_int,a,
            beside.as_ptr(),beside.len() as c_int,tol) },"pipe")
    }
    fn area(&self,id: c_int) -> f64 {
        let mut a = 0.;
        self.got(unsafe { solvent_cad_area(self.0.as_ptr(),id,&mut a) },"area");
        a
    }
    /// The volume of what `id` shares with a box.
    fn within(&self,id: c_int,lo: V,hi: V) -> f64 {
        let foot = self.polygon(&[lo,[hi[0],lo[1],lo[2]],[hi[0],hi[1],lo[2]],[lo[0],hi[1],lo[2]]]);
        let f = self.got(unsafe { solvent_cad_face(self.0.as_ptr(),foot.as_ptr(),4) },"face");
        let b = self.got(unsafe { solvent_cad_prism(self.0.as_ptr(),f,[0.;3].as_ptr(),[0.,0.,hi[2]-lo[2]].as_ptr()) },"box");
        let c = self.got(unsafe { solvent_cad_boolean(self.0.as_ptr(),id,b,2) },"common");
        self.0.volume(c).unwrap()
    }
}

/// The rates at the corners of the least bent C2 cubic through `p`, a unit a span: at an end left
/// free it does not bend, at one held along a direction it bends across it alone.
fn rates(p: &[V],along: [Option<V>;2]) -> Vec<V> {
    let n = p.len()-1;
    let dot = |a: V,b: V| a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
    let less = |a: V,b: V| -> V { std::array::from_fn(|k| a[k]-b[k]) };
    let mut m = vec![[0.;3];n+1];
    for _ in 0..200 {
        for k in 0..=n {
            m[k] = if k > 0 && k < n {
                let d = less(p[k+1],p[k-1]);
                std::array::from_fn(|i| (3.*d[i]-m[k-1][i]-m[k+1][i])/4.)
            } else {
                let (d,next,held) = if k == 0 { (less(p[1],p[0]),m[1],along[0]) } else { (less(p[n],p[n-1]),m[n-1],along[1]) };
                match held {
                    None => std::array::from_fn(|i| (3.*d[i]-next[i])/2.),
                    Some(t) => t.map(|x| x*(3.*dot(d,t)-dot(next,t))/(2.*dot(t,t))),
                }
            };
        }
    }
    m
}

/// `name` of a document, built by this kernel and stood in the world, millimetres.
fn ours(src: &str,name: &str) -> Brep {
    let (prog,errs,linked) = gcs_core::library::parse_linked(src);
    assert!(errs.is_empty() && linked.is_empty(),"{errs:?}\n{src}");
    let e = gcs_core::program::elaborate(&prog);
    assert!(e.ok(),"{:?}\n{src}",e.diags);
    let mut sk = e.sketch.clone();
    assert!(gcs_core::solve::solve(&mut sk,Default::default()).success);
    let x = sk.exact_solid(e.map.entity_path(&sk,name).unwrap().i()).unwrap_or_else(|e| panic!("{name}: {e}"));
    x.brep.moved(&Rigid {r:[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],t:x.origin.map(|o| o*x.mm)})
}

fn example(file: &str) -> String {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../examples/lofts").join(file);
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}",path.display()))
}

/// How near an area OCCT measures is asked to be: its adaptive rule asked for 1e-10 is 3e-6 off the
/// auger's closed form, which this kernel meets to 1e-12 (`sweeps_along_a_path_are_occts_pipes`).
const AREA: f64 = 1e-5;

/// `b` and OCCT's `t` measured against one another: volume, area, how far OCCT's walls stand off
/// ours, what three boxes cut off each, and ours written as STEP and read back by OCCT.
fn held(o: &Occt,what: &str,b: &Brep,t: c_int,bar: f64) {
    let off = o.0.off_surfaces(t,b,&|_| true).unwrap();
    assert!(off < bar*b.size(),"{what}: OCCT's walls stand {off:.1e} mm off ours");
    measured(o,what,b,t,bar);
}

/// `held` but for the walls' places.
fn measured(o: &Occt,what: &str,b: &Brep,t: c_int,bar: f64) {
    let rel = |a: f64,b: f64| ((a-b)/b).abs();
    b.check(1e-8*b.size()).unwrap_or_else(|e| panic!("{what}: ours: {e}"));
    let area = |b: &Brep| b.faces().iter().map(|f| props::area(b,f)).sum::<f64>();
    let (v,a) = (props::volume(b),area(b));
    let (w,c) = (o.0.volume(t).unwrap(),o.area(t));
    let step = step::write(b,"loft",1e-7,step::Fit::Exact).unwrap_or_else(|e| panic!("{what}: STEP: {e}"));
    let path = std::env::temp_dir().join(format!("loft_oracle_{}_{}.step",std::process::id(),what.replace(' ',"_")));
    std::fs::write(&path,step).unwrap();
    let back = o.0.read_step(path.to_str().unwrap()).unwrap();
    let valid = o.0.validate(back);
    let (vb,ab) = (o.0.volume(back).unwrap(),o.area(back));
    eprintln!("{what}: volume {v:.9} against {w:.9} ({:.1e}), area {a:.9} against {c:.9} ({:.1e}); read back {:.1e}, {:.1e}, {valid:?}; {} faces against {}",
        rel(v,w),rel(a,c),rel(vb,v),rel(ab,a),b.faces().len(),o.0.faces(t).unwrap().len());
    let ([lo,hi],mut cuts) = (o.0.bounds(&[t]).unwrap(),Vec::new());
    for f in [[0.47,2.,2.],[2.,0.41,2.],[2.,2.,0.57],[0.61,0.53,0.38]] {
        let from: V = std::array::from_fn(|k| lo[k]-1.);
        let to: V = std::array::from_fn(|k| lo[k]+f[k]*(hi[k]-lo[k])+if f[k] > 1. { 1. } else { 0. });
        let mine = boolean(b,&build::block(from,to).unwrap(),Op::Common,1e-9*b.size()).map(|c| props::volume(&c));
        let theirs = o.within(t,from,to);
        eprintln!("    cut at {f:?}: {mine:?} against {theirs:.9} ({:.1e})",mine.as_ref().map_or(f64::NAN,|&m| rel(m,theirs)));
        cuts.push((mine,theirs));
    }
    assert!(rel(v,w) < bar && rel(a,c) < AREA,"{what}: volume {v} against {w}, area {a} against {c}");
    assert!(valid.is_ok() && rel(vb,v) < 1e-7 && rel(ab,a) < AREA,"{what}: read back {vb} and {ab} against {v} and {a}, {valid:?}");
    // by the fixed rule a program that opens the file asks for: a wall whose curvature jumped inside
    // one face was 2.5% off by it
    let plain = o.0.plain_volume(back,0.).unwrap();
    assert!(rel(plain,v) < 1e-5,"{what}: a program opening the file reads {plain} against {v}");
    for (mine,theirs) in cuts {
        let mine = mine.unwrap_or_else(|e| panic!("{what}: cut: {e}"));
        assert!(rel(mine,theirs) < bar.max(1e-7),"{what}: cut {mine} against {theirs}");
    }
}

/// `sections` closed polygons in space joined corner to corner, `smooth` by the spline through each
/// corner's places (its ends along `ends` where given), else straight: a document with no guide.
fn polygons(sections: &[Vec<V>],smooth: bool,ends: [Option<V>;2]) -> String {
    let walk = (0..sections[0].len()).map(|c| format!("p{c}")).collect::<Vec<_>>().join(", ");
    railed(sections,smooth,ends,&format!("  f := face({walk}, -> close)\n"))
}

/// The same, its section drawn over the corners `p0`, `p1`, … as `face` writes it.
fn railed(sections: &[Vec<V>],smooth: bool,ends: [Option<V>;2],face: &str) -> String {
    let (n,corners) = (sections.len(),sections[0].len());
    let mut s = String::from("unit mm\nuse std\nuse std.stations\ncomponent Sec(");
    for c in 0..corners { s += &format!("r{c}: path, "); }
    s += "s: Scalar) gives (f: face) {\n  st := std.stations.Across(r0, r1, r2, s: s)\n";
    for c in 0..corners { s += &format!("  p{c} := point in st.n\n  p{c} in r{c}\n"); }
    s += face;
    s += "}\n";
    for (k,sec) in sections.iter().enumerate() { for (c,p) in sec.iter().enumerate() {
        s += &format!("q{c}_{k} := point\nfix(({}mm, {}mm, {}mm)) q{c}_{k}\n",p[0],p[1],p[2]);
    } }
    let mut given = String::new();
    for (e,name) in ends.iter().zip(["start","end"]) { if let Some(d) = e {
        s += &format!("{name}_a := point\n{name}_b := point\nfix((0mm, 0mm, 0mm)) {name}_a\nfix(({}mm, {}mm, {}mm)) {name}_b\n{name}_l := line({name}_a, {name}_b)\n",d[0],d[1],d[2]);
        given += &format!(", {name}: {name}_l");
    } }
    for c in 0..corners {
        let links = (1..n).map(|k| format!("line(q{c}_{}, q{c}_{k})",k-1)).collect::<Vec<_>>().join(" -> ");
        if smooth { s += &format!("chain{c} := {links}\nrail{c} := spline(through: chain{c}{given})\n") }
        else { s += &format!("rail{c} := {links}\n") }
    }
    s += &format!("param s: Scalar over (0, {})\nbody := solid({{ p | some s: p in Sec({}).f at s }})\n",
        n-1,(0..corners).map(|c| format!("rail{c}")).collect::<Vec<_>>().join(", "));
    s
}

/// Section `k` of a family of `n`-gons, each turned, moved and grown a little from the last.
fn gon(n: usize,k: usize) -> Vec<V> {
    let (r,turn) = (12.+3.*(1.3*k as f64).sin(),0.12*k as f64);
    (0..n).map(|c| {
        let a = turn+std::f64::consts::TAU*(c as f64+0.5)/n as f64;
        [r*a.cos()+2.*(k as f64*0.9).sin(),r*a.sin()+1.5*(k as f64*0.7).cos(),15.*k as f64]
    }).collect()
}

#[test]
fn ruled_lofts_are_occts() {
    let o = Occt(native::Session::new().unwrap());
    for (n,sides) in [(2,4),(3,5),(6,4)] {
        let sections: Vec<Vec<V>> = (0..n).map(|k| gon(sides,k)).collect();
        let b = ours(&polygons(&sections,false,[None;2]),"body");
        let wires: Vec<Vec<c_int>> = sections.iter().map(|p| o.polygon(p)).collect();
        held(&o,&format!("{n} ruled sections"),&b,o.through(&wires,true),1e-9);
    }
}

#[test]
fn smooth_lofts_are_the_walls_between_occts_rails() {
    let o = Occt(native::Session::new().unwrap());
    let up = Some([0.,0.,10.]);
    // (an end leaning off the stations' normal moves each corner up its rail by its own law: three
    // corners, whose plane is the station)
    for (n,sides,ends) in [(3,4,[None;2]),(6,4,[None;2]),(3,4,[up,None]),(4,5,[up,up]),(4,3,[Some([1.,0.,10.]),None])] {
        let sections: Vec<Vec<V>> = (0..n).map(|k| gon(sides,k)).collect();
        let b = ours(&polygons(&sections,true,ends),"body");
        let rails: Vec<c_int> = (0..sides).map(|c| o.rail(&sections.iter().map(|s| s[c]).collect::<Vec<_>>(),ends)).collect();
        let what = format!("{n} smooth sections {}",ends.iter().map(|e| if e.is_some() { "held" } else { "free" }).collect::<Vec<_>>().join(" "));
        held(&o,&what,&b,o.railed(&rails),1e-9);
        // OCCT's own smooth loft runs through the same sections and no other places of these: its
        // sheet is fitted to them by a rule of its own, so it is another solid
        let wires: Vec<Vec<c_int>> = sections.iter().map(|p| o.polygon(p)).collect();
        let theirs = gcs_core::brep::json::read(&o.0.brep_json(o.through(&wires,false)).unwrap()).unwrap();
        for p in sections.iter().flat_map(|s| (0..s.len()).map(|c| scale(add(s[c],s[(c+1)%s.len()]),0.5))) {
            for x in [&b,&theirs] { assert!(off(x,p) < 1e-7*x.size(),"{what}: a section's side at {p:?} is {:.1e} off",off(x,p)); }
        }
    }
}

const TAU: f64 = std::f64::consts::TAU;

/// How far `p` stands from the nearest of the surfaces `b`'s faces lie on.
fn off(b: &Brep,p: V) -> f64 {
    b.faces().iter().map(|f| distance(f.surface.point(f.surface.inverse(p)),p)).fold(f64::INFINITY,f64::min)
}

#[test]
fn the_lofts_of_the_examples_are_occts() {
    let o = Occt(native::Session::new().unwrap());
    let ring = |c: V,r: f64| vec![o.arc(c,[0.,0.,1.],[1.,0.,0.],r,[0.,TAU])];
    // (the front view: its first coordinate the world's x, its second z)
    let bottle = example("bottle.sv");
    let front = |x: f64,z: f64| [x,0.,z];
    let t = o.through(&[ring([0.,0.,0.],30.),ring([0.,0.,60.],28.),ring([0.,0.,90.],12.)],true);
    held(&o,"bottle ruled",&ours(&bottle,"ruled"),t,1e-9);
    let up = Some([0.,0.,1.]);
    let apart = 80.;
    let p = [front(apart+30.,0.),front(apart+28.,60.),front(apart+12.,90.)];
    let (foot,neck) = (front(apart,0.),front(apart,90.));
    let turned = o.revolved(&[o.line(foot,p[0]),o.rail(&p,[up,up]),o.line(p[2],neck),o.line(neck,foot)],foot,[0.,0.,1.]);
    held(&o,"bottle smooth",&ours(&bottle,"smooth"),turned,1e-9);
    let square = |x: f64| vec![[x-10.,0.,-10.],[x+10.,0.,-10.],[x+10.,0.,10.],[x-10.,0.,10.]];
    let t = o.through(&[o.polygon(&square(0.)),o.polygon(&[[0.,40.,-12.],[12.,40.,0.],[0.,40.,12.],[-12.,40.,0.]])],true);
    held(&o,"two faces",&ours(&example("two_faces.sv"),"body"),t,1e-9);
    let t = o.through(&[o.polygon(&square(0.)),o.polygon(&[[-10.,30.,-10.],[10.,30.,-10.],[0.,30.,10.],[-5.,30.,0.]])],true);
    held(&o,"triangle to square",&ours(&example("triangle_to_square.sv"),"body"),t,1e-9);
}

/// A rational cubic and its chord, each control point on a rail of its own.
#[test]
fn a_loft_of_a_weighted_spline_is_occts() {
    let o = Occt(native::Session::new().unwrap());
    let w = [1.,0.6,1.4,1.];
    // each section turned, moved and scaled from the last
    let section = |k: usize| -> Vec<V> {
        let (c,s) = ((0.3*k as f64).cos()*(1.-0.2*k as f64),(0.3*k as f64).sin()*(1.-0.2*k as f64));
        [[-10.,0.],[-6.,12.],[7.,6.],[10.,0.]].map(|[x,y]| [c*x-s*y+k as f64,s*x+c*y,20.*k as f64]).to_vec()
    };
    for n in [2,3] {
        let sections: Vec<Vec<V>> = (0..n).map(section).collect();
        let b = ours(&railed(&sections,false,[None;2],
            "  over := spline(p0, p1, p2, p3) weights [1, 0.6, 1.4, 1]\n  chord := line(p3, p0)\n  f := face(over, chord)\n"),"body");
        let wires: Vec<Vec<c_int>> = sections.iter().map(|p| vec![o.spline(p,&w),o.line(p[3],p[0])]).collect();
        held(&o,&format!("{n} sections of a weighted spline"),&b,o.through(&wires,true),1e-9);
    }
}

/// OCCT's pipes: along a chain of lines and arcs, along a helix in Frenet's frame and in the one
/// that does not twist, and turned as it runs by a second path.
#[test]
fn sweeps_along_a_path_are_occts_pipes() {
    let o = Occt(native::Session::new().unwrap());
    let (x,z) = ([1.,0.,0.],[0.,0.,1.]);
    let down = [0.,-1.,0.];
    let spine = [o.line([0.;3],[20.,0.,0.]),o.arc([20.,25.,0.],z,down,25.,[0.,TAU/4.]),o.line([45.,25.,0.],[45.,45.,0.]),
        o.arc([20.,45.,0.],z,x,25.,[0.,TAU/4.]),o.line([20.,70.,0.],[0.,70.,0.])];
    let t = o.pipe(&spine,&[o.arc([0.;3],x,z,4.,[0.,TAU])],None,&[],1e-7);
    held(&o,"pipe along a chain",&ours(&example("pipe.sv"),"pipe"),t,1e-6);
    for (k,what) in [(0,"straight pipe"),(1,"bent pipe")] {
        let src = example("pipe.sv").replace("in Tube(route,",&format!("in Tube({},",["l0","k1"][k])).replace("over (0, 5)","over (0, 1)");
        let sec = [o.arc([0.;3],x,z,4.,[0.,TAU]),o.arc([20.,0.,0.],x,z,4.,[0.,TAU])];
        let t = o.pipe(&spine[k..k+1],&sec[k..k+1],None,&[],1e-7);
        held(&o,what,&ours(&src,"pipe"),t,1e-6);
    }
    // the helix's frame at its start: out from the axis, and up across the wire
    let frame = |r: f64,pitch: f64| {
        let (b,s) = (pitch/TAU,r.hypot(pitch/TAU));
        ([0.,r/s,b/s],[0.,-b/s,r/s])
    };
    let (along,_) = frame(10.,5.);
    let t = o.pipe(&[o.helix([0.;3],z,x,10.,5.,4.)],&[o.arc([10.,0.,0.],along,x,1.5,[0.,TAU])],Some([0.;3]),&[],1e-7);
    held(&o,"spring",&ours(&example("spring.sv"),"spring"),t,1e-6);
    let (r,pitch,turns,b) = (12.,6.,3.,6./TAU);
    let (along,up) = frame(r,pitch);
    let flat = |turn: f64| {
        let m = Rigid::turn([r,0.,0.],along,turn);
        o.polygon(&[[-2.,-0.25],[2.,-0.25],[2.,0.25],[-2.,0.25]].map(|[u,v]| m.point([r+u,v*up[1],v*up[2]])))
    };
    let ribbon = example("ribbon.sv");
    let t = o.pipe(&[o.helix([0.;3],z,x,r,pitch,turns)],&flat(0.),Some([0.;3]),&[],1e-7);
    held(&o,"ribbon in Frenet's frame",&ours(&ribbon,"facing"),t,1e-6);
    // (it faces the axis half way, and has turned back from there by half the torsion's whole)
    let slack = turns*TAU*b/r.hypot(b);
    let mine = ours(&ribbon,"twisting");
    let exact: Vec<V> = (0..=200).flat_map(|i| {
        let s = i as f64/200.;
        let (m,at) = (Rigid::turn([r,0.,0.],along,slack*(0.5-s)),Rigid::turn([0.;3],z,turns*TAU*s));
        [[-2.,-0.25],[2.,-0.25],[2.,0.25],[-2.,0.25]].map(|[u,v]| {
            let q = at.point(m.point([r+u,v*up[1],v*up[2]]));
            [q[0],q[1],q[2]+pitch*turns*s]
        })
    }).collect();
    for &p in &exact { assert!(off(&mine,p) < 1e-8,"ribbon that does not twist: {p:?} is {:.1e} off ours",off(&mine,p)); }
    // OCCT's frame that does not twist is an approximate one, whatever tolerance it is given: its
    // corrected Frenet frame leaves these corners by 0.16 mm and its discrete one by 0.055, so it
    // judges the volume and the area alone
    let t = o.pipe(&[o.helix([0.;3],z,x,r,pitch,turns)],&flat(0.5*slack),None,&[],1e-7);
    let (v,w) = (props::volume(&mine),o.0.volume(t).unwrap());
    assert!(((v-w)/w).abs() < 1e-8,"ribbon that does not twist: volume {v} against {w}");
    let duct = example("twisted_duct.sv");
    for (name,x0,turns) in [("duct",0.,0.25),("auger",40.,3.5)] {
        let guide = [o.line([x0,0.,0.],[x0,40.,0.])];
        let beside = [o.helix([x0,0.,0.],[0.,1.,0.],x,10.,40./turns,turns)];
        let square = o.polygon(&[[x0-10.,0.,-10.],[x0+10.,0.,-10.],[x0+10.,0.,10.],[x0-10.,0.,10.]]);
        let (b,t) = (ours(&duct,name),o.pipe(&guide,&square,None,&beside,1e-7));
        // OCCT's walls held to the square turned back where they stand (`Surface::inverse` misses the
        // nearest place of a wall wound this far: #699)
        for f in o.0.faces(t).unwrap() { for (p,_) in o.0.surface_grid(f,21,21).unwrap() {
            let q = Rigid::turn([x0,0.,0.],[0.,1.,0.],-turns*TAU*p[1]/40.).point(p);
            let (side,cap) = (((q[0]-x0).abs().max(q[2].abs())-10.).abs(),p[1].abs().min((p[1]-40.).abs()));
            assert!(side.min(cap) < 1e-6,"{name}: OCCT's {p:?} is {:.1e} off",side.min(cap));
        } }
        // its walls' area, a helicoid's: 4 ∫∫ √(1 + ω²u²)
        let w = turns*TAU/40.;
        let area = 800.+160.*(10.*(1.+100.*w*w).sqrt()+(10.*w).asinh()/w);
        let got = b.faces().iter().map(|f| props::area(&b,f)).sum::<f64>();
        assert!(((got-area)/area).abs() < 1e-11,"{name}: area {got} against {area}");
        measured(&o,name,&b,t,1e-6);
    }
}

/// A loft whose last section is its first, and a pipe round a closed path: rings, with no caps.
#[test]
fn lofts_that_come_back_are_occts_rings() {
    let o = Occt(native::Session::new().unwrap());
    let section = |k: usize| -> Vec<V> {
        let (s,c) = (k as f64*TAU/6.).sin_cos();
        [[16.,-3.],[24.,-3.],[24.,3.],[16.,3.]].map(|[r,h]| [r*c,r*s,h]).to_vec()
    };
    let sections: Vec<Vec<V>> = (0..7).map(|k| section(k%6)).collect();
    let mut wires: Vec<Vec<c_int>> = sections[..6].iter().map(|p| o.polygon(p)).collect();
    wires.push(wires[0].clone());
    held(&o,"ring of six ruled sections",&ours(&polygons(&sections,false,[None;2]),"body"),o.through(&wires,true),1e-9);
    let src = example("pipe.sv");
    let at = src.find("in std.top {").unwrap();
    let src = format!("{}in std.top {{\n  c := point\n  a := point\n  b := point\n  fix((0mm, 0mm)) c\n  fix((20mm, 0mm)) a\n  \
        fix((-20mm, 0mm)) b\n  g := arc(center: c, start: a, end: b) -> arc(center: c, start: b, end: a)\n}}\n\
        param s: Scalar over (0, 2)\nring := solid({{ p | some s: p in Tube(g, std.z, r: r).f at s }})\n",&src[..at]);
    let (x,y,z) = ([1.,0.,0.],[0.,1.,0.],[0.,0.,1.]);
    let spine = [o.arc([0.;3],z,x,20.,[0.,TAU/2.]),o.arc([0.;3],z,x,20.,[TAU/2.,TAU])];
    let t = o.pipe(&spine,&[o.arc([20.,0.,0.],y,z,4.,[0.,TAU])],None,&[],1e-7);
    held(&o,"ring of two arcs",&ours(&src,"ring"),t,1e-6);
}
