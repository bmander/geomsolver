//! **The shell operation's torture chamber** (`offset::shelled`, `offset::hollow`;
//! contract/offsets.md): solids whose walls run into one another as they thicken — meeting flush,
//! touching along a line or at a point, cutting the cavity in pieces — each held to what its
//! distances say, worked out here with nothing of the kernel's offsets.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,prism};
use cad_kernel::geom::V;
use cad_kernel::offset::{hollow,shelled,Join,Side};
use cad_kernel::props::volume;
use cad_kernel::query::{Located,Place};
use cad_kernel::topo::Brep;
use crate::brep::block;
use crate::brep_offset::faces_through;

/// The shell inward of `b` by `t` and the hollow it leaves, both sound and one the complement of
/// the other in `b`.
fn opened(what: &str,b: &Brep,open: &[usize],t: f64,join: Join) -> (Brep,Brep) {
    let h = hollow(b,open,t,join).unwrap_or_else(|e| panic!("{what}: the hollow: {e}"));
    let s = shelled(b,open,t,Side::In,join).unwrap_or_else(|e| panic!("{what}: the shell: {e}"));
    for x in [&h,&s] { x.check(1e-7).unwrap_or_else(|e| panic!("{what}: {e}")); }
    let (sum,whole) = (volume(&h)+volume(&s),volume(b));
    assert!((sum-whole).abs() <= 1e-9*whole,"{what}: the shell and its hollow make {sum} of {whole}");
    (s,h)
}

/// `n` points of the box from `lo` to `hi`, the same ones every run.
fn scattered(n: usize,lo: V,hi: V) -> Vec<V> {
    let mut s = 0x9e37_79b9_7f4a_7c15u64;
    let mut next = || { s ^= s << 13; s ^= s >> 7; s ^= s << 17; (s >> 11) as f64/(1u64 << 53) as f64 };
    (0..n).map(|_| std::array::from_fn(|k| lo[k]+(hi[k]-lo[k])*next())).collect()
}

/// Each of `points` lies in `b` where `depth`, how far it stands inside, says so: those nearer the
/// boundary than a millionth are not asked.
fn holds(what: &str,b: &Brep,points: &[V],depth: impl Fn(V) -> f64) {
    let located = Located::new(b,1e-9*b.size());
    let mut inside = 0;
    for &p in points {
        let d = depth(p);
        if d.abs() < 1e-6 { continue }
        assert_eq!(located.solid_place(p) == Place::In,d > 0.,"{what}: {p:?}, {d} deep");
        inside += usize::from(d > 0.);
    }
    assert!(inside > 0 && inside < points.len(),"{what}: {inside} of {} points inside prove nothing",points.len());
}

// --- a maze ---------------------------------------------------------------------------------------

/// The maze's block, from the origin, and what is cut from it: a room sealed within, a tunnel
/// clean through, a pocket down from the top into the tunnel, a groove across the top, a notch out
/// of a corner, and a step cut under an overhang.
const MAZE: [i32;3] = [16,12,10];
const CUTS: [[[i32;3];2];6] = [
    [[2,7,3],[5,10,6]],
    [[0,3,2],[16,5,4]],
    [[7,2,2],[9,6,10]],
    [[11,0,7],[13,12,10]],
    [[0,0,6],[3,4,10]],
    [[12,8,0],[16,12,4]],
];

/// Whether the unit cell from `c` is the maze's material.
fn material(c: [i32;3]) -> bool {
    let within = |[lo,hi]: &[[i32;3];2]| (0..3).all(|k| lo[k] <= c[k] && c[k] < hi[k]);
    within(&[[0;3],MAZE]) && !CUTS.iter().any(|cut| within(cut))
}

fn maze() -> Brep {
    CUTS.iter().fold(block([0.;3],MAZE.map(f64::from)),|b,[lo,hi]| {
        // (a cut that reaches the block's side runs on past it)
        let l = std::array::from_fn(|k| if lo[k] == 0 { -1. } else { lo[k] as f64 });
        let h = std::array::from_fn(|k| if hi[k] == MAZE[k] { hi[k] as f64+1. } else { hi[k] as f64 });
        combined(&b,&block(l,h),Op::Cut,0.).unwrap()
    })
}

/// The unit squares of the maze's boundary, each by its axis and its low corner.
fn walls() -> Vec<(usize,[i32;3])> {
    let mut out = Vec::new();
    for x in 0..=MAZE[0] { for y in 0..=MAZE[1] { for z in 0..=MAZE[2] { for a in 0..3 {
        let c = [x,y,z];
        let mut before = c;
        before[a] -= 1;
        if material(c) != material(before) { out.push((a,c)); }
    } } } }
    out
}

fn from_square(p: V,&(a,c): &(usize,[i32;3])) -> f64 {
    (0..3).map(|k| {
        let (lo,hi) = (c[k] as f64,if k == a { c[k] } else { c[k]+1 } as f64);
        (lo-p[k]).max(p[k]-hi).max(0.).powi(2)
    }).sum::<f64>().sqrt()
}

/// The volume whose every point has all the cube of half side `t` about it (`t` a whole number of
/// halves) in the maze's material (`of`) or out of it: counted, by cells of a half, exactly.
fn eroded(of: bool,t: f64) -> f64 {
    let m = (2.*t) as i32;
    let clear = |c: [i32;3]| (-m..=m).all(|x| (-m..=m).all(|y| (-m..=m).all(|z|
        material([c[0]+x,c[1]+y,c[2]+z].map(|q| q.div_euclid(2))) == of)));
    let span = |k: usize| -2*m..2*MAZE[k]+2*m;
    span(0).flat_map(|x| span(1).flat_map(move |y| span(2).map(move |z| [x,y,z])))
        .filter(|&c| clear(c)).count() as f64/8.
}

/// **A maze shelled sharp**: rooms, a tunnel, a pocket, a groove, a notch and an overhang, whose
/// walls, two and three apart, meet flush at a thickness of 1 and of 1.5 and take one another's
/// places at 2.  Inward and outward, its volume is counted cell by cell: the maze eroded, or its
/// outside eroded, by a cube.
#[test]
fn a_maze_shelled_sharp_through_walls_that_meet_flush_is_counted_by_cells() {
    let b = maze();
    let whole = eroded(true,0.);
    let near = |what: &str,got: f64,want: f64| assert!((got-want).abs() <= 1e-9*whole,"{what}: {got} against {want}");
    near("the maze",volume(&b),whole);
    for t in [1.,1.5,2.] {
        let kept = eroded(true,t);
        assert!(kept > 0.,"{t} leaves no cavity to be wrong about");
        let what = format!("inward by {t}");
        near(&what,volume(&opened(&what,&b,&[],t,Join::Sharp).1),kept);
        let out = shelled(&b,&[],t,Side::Out,Join::Sharp)
            .unwrap_or_else(|e| panic!("outward by {t}: {e}"));
        out.check(1e-7).unwrap();
        // (the box `eroded` counts over reaches `2 t` past the maze on every side)
        let counted = MAZE.iter().map(|&m| m as f64+4.*t).product::<f64>();
        near(&format!("outward by {t}"),volume(&out),counted-eroded(false,t)-whole);
    }
}

/// **The maze shelled round, and opened**: every point is in the cavity where it is farther than
/// the wall is thick from every face kept, and in the wall where it is not — sealed, and open at
/// faces inside a passage, round the sealed room, under an overhang and beside it, and at several
/// far apart.
#[test]
fn a_maze_shelled_round_is_open_where_its_faces_are() {
    let b = maze();
    let located = Located::new(&b,1e-9*b.size());
    let (squares,points) = (walls(),scattered(4000,[0.;3],MAZE.map(f64::from)));
    for (what,on,t) in [
        ("sealed",vec![],1.5),
        ("open at the groove's floor and the block's end",vec![[12.,5.5,7.],[0.,6.5,1.]],1.),
        ("open at the sealed room's roof, under the overhang and beside it",
            vec![[3.5,8.5,6.],[14.,10.,4.],[12.,10.,2.]],0.7),
        ("open at the top, the tunnel's floor, the pocket's side and the notch's",
            vec![[5.5,8.,10.],[4.5,4.,2.],[7.,3.5,7.],[3.,2.,8.]],1.5),
    ] {
        let open = faces_through(&b,&on);
        let kept: Vec<_> = squares.iter().filter(|&&(a,c)| {
            let mid: V = std::array::from_fn(|k| c[k] as f64+if k == a { 0. } else { 0.5 });
            // (on an open face's plane and within it)
            !open.iter().any(|&f| {
                let q = b.faces()[f].surface.point(located.uv(f,mid));
                (0..3).all(|k| (q[k]-mid[k]).abs() < 1e-9) && located.face_place(f,mid) == Place::In
            })
        }).collect();
        assert!(open.is_empty() || kept.len() < squares.len());
        let (shell,h) = opened(what,&b,&open,t,Join::Round);
        let within = |p: V| material(p.map(|x| x.floor() as i32));
        let past = |p: V| kept.iter().map(|q| from_square(p,q)).fold(f64::INFINITY,f64::min)-t;
        holds(what,&h,&points,|p| if within(p) { past(p) } else { -1. });
        holds(&format!("{what}: its wall"),&shell,&points,|p| if within(p) { -past(p) } else { -1. });
    }
}

// --- three skew bores -----------------------------------------------------------------------------

/// The area of the disc of radius `r` about the origin within the box `x` by `y`.
fn disc_within(r: f64,x: [f64;2],y: [f64;2]) -> f64 {
    let x = x.map(|x| x.clamp(-r,r));
    let g = |x: f64| 0.5*(x*(r*r-x*x).max(0.).sqrt()+r*r*(x/r).clamp(-1.,1.).asin());
    // what stands over the x axis no higher than `h`
    let under = |h: f64| {
        let k = (r*r-h*h).max(0.).sqrt();
        let c = x.map(|x| x.clamp(-k,k));
        (c[1]-c[0])*h+g(x[1])-g(x[0])-g(c[1])+g(c[0])
    };
    let signed = |h: f64| under(h.abs().min(r)).copysign(h);
    signed(y[1])-signed(y[0])
}

/// The volume of the cube `|x|, |y| <= h`, `-h <= z <= top` less three bores of radius `r`, along x
/// at `(y, z) = (a, -a)`, along y at `(z, x) = (a, -a)` and along z at `(x, y) = (a, -a)`: slice by
/// slice up z, each the rectangles the first two leave less the third's disc in them.
fn skew_bored(h: f64,top: f64,a: f64,r: f64) -> f64 {
    let left = |c: f64,w: f64| [[-h,(c-w).min(h)],[(c+w).max(-h),h]].into_iter().filter(|g| g[1] > g[0]);
    let n = 1_000_000;
    let dz = (top+h)/n as f64;
    (0..n).map(|i| {
        let z = -h+(i as f64+0.5)*dz;
        let w = |c: f64| (r*r-(z-c)*(z-c)).max(0.).sqrt();
        left(-a,w(a)).flat_map(|x| left(a,w(-a)).map(move |y| {
            (x[1]-x[0])*(y[1]-y[0])-disc_within(r,x.map(|x| x-a),y.map(|y| y+a))
        })).sum::<f64>()
    }).sum::<f64>()*dz
}

/// **A cube bored three ways by bores that miss one another, shelled ever thicker**: at a wall of
/// 1 the three walls kiss, at a point each pair; past it they run together in quartics; at 1.5
/// each comes to the cube's own moved sides, along a line, and past it cuts the cavity in pieces;
/// at 3.5 all that is left is a crumb in each of two corners, 4e-5 of the cube's 1615.  Each
/// thickness, and a hair either side of both touches, sealed and open at the top: its volume held to
/// its slices, its points to their distances, and its cavity to the pieces it falls in, as a flood
/// fill of the same distances counts them.
#[test]
fn a_cube_bored_three_skew_ways_is_shelled_until_its_cavity_is_crumbs() {
    let (s,a,r) = (6.,2.,1.);
    let bores = [([-7.,a,-a],[1.,0.,0.]),([-a,-7.,a],[0.,1.,0.]),([a,-a,-7.],[0.,0.,1.])];
    let b = bores.iter().fold(block([-s;3],[s;3]),|b,&(o,n)|
        combined(&b,&prism(&disc(o,n,r),0.,14.).unwrap(),Op::Cut,0.).unwrap());
    let top = faces_through(&b,&[[0.,0.,s]]);
    let points = scattered(4000,[-s;3],[s;3]);
    // the thickness, and the pieces of the cavity sealed and open
    for (t,pieces) in [(0.5,[1,1]),(1.-1e-6,[1,1]),(1.,[1,1]),(1.+1e-6,[1,1]),(1.25,[1,1]),
                       (1.5-1e-4,[1,1]),(1.5,[1,1]),(1.5+1e-4,[4,3]),(1.75,[7,5]),(2.5,[2,2]),(3.5,[2,2])] {
        for (open,pieces,(what,ceiling)) in [(&[][..],pieces[0],("sealed",s-t)),(&top[..],pieces[1],("open",s))] {
            let what = format!("{what} by {t}");
            let (_,h) = opened(&what,&b,open,t,Join::Round);
            let (got,want) = (volume(&h),skew_bored(s-t,ceiling,a,r+t));
            assert!((got-want).abs() <= 1e-8*want+1e-8,"{what}: {got} against {want}");
            assert_eq!(h.connected_shells().len(),pieces,"{what}: its pieces");
            // (a crumb holds none of the points)
            if want < 1. { continue }
            holds(&what,&h,&points,|p| {
                let bore = |u: f64,v: f64| (u-a).hypot(v+a)-r-t;
                [p[0]+s-t,s-t-p[0],p[1]+s-t,s-t-p[1],p[2]+s-t,ceiling-p[2],bore(p[1],p[2]),bore(p[2],p[0]),bore(p[0],p[1])]
                    .into_iter().fold(f64::INFINITY,f64::min)
            });
        }
    }
}

// --- walls that break one another ------------------------------------------------------------------

use std::f64::consts::{PI,SQRT_2};

/// The cube of half side 5 about the origin bored through by a cylinder of each radius about each
/// axis (a point of it and its direction).
fn bored(bores: &[(V,V,f64)]) -> Brep {
    bores.iter().fold(block([-5.;3],[5.;3]),|b,&(o,z,r)| {
        combined(&b,&prism(&disc(o,z,r),-12.,12.).unwrap(),Op::Cut,0.).unwrap()
    })
}

/// How far `p` stands from the axis through `o` along the unit `z`.
fn from_axis(p: V,(o,z): (V,V)) -> f64 {
    let q: V = std::array::from_fn(|k| p[k]-o[k]);
    let h = q[0]*z[0]+q[1]*z[1]+q[2]*z[2];
    (q[0]*q[0]+q[1]*q[1]+q[2]*q[2]-h*h).max(0.).sqrt()
}

fn measured(what: &str,b: &Brep,v: f64,a: f64) {
    let area = b.faces().iter().map(|f| cad_kernel::props::area(b,f)).sum::<f64>();
    let volume = volume(b);
    assert!((volume-v).abs() <= 1e-10*v,"{what}: volume {volume}, not {v}");
    assert!((area-a).abs() <= 1e-10*a,"{what}: area {area}, not {a}");
}

const X: V = [1.,0.,0.];
const Y: V = [0.,1.,0.];
const Z: V = [0.,0.,1.];

/// Equal bores crossing at one point part each other's walls into pieces that touch where the
/// crossings meet: brep-bench's shell/cross-bored-block-open-top, block-bored-three-ways-open-top and
/// -hollowed-into-eight.
#[test]
fn equal_bores_crossing_at_a_point_are_shelled_to_their_closed_forms() {
    let o = [0.;3];
    let two = bored(&[(o,X,2.),(o,Y,2.)]);
    let (s,_) = opened("two bores",&two,&faces_through(&two,&[[4.,4.,5.]]),0.5,Join::Round);
    measured("two bores",&s,1139./6.+65.*PI/2.,778.+129.*PI);
    let three = bored(&[(o,X,2.),(o,Y,2.),(o,Z,2.)]);
    let (s,_) = opened("three bores",&three,&faces_through(&three,&[[4.,4.,5.]]),1.,Join::Round);
    measured("three bores",&s,424.-152.*SQRT_2+105.*PI,888.-312.*SQRT_2+210.*PI);
    // grown wider than the box between the moved sides, they leave its eight corners
    let (s,h) = opened("three bores hollowed",&three,&[],1.75,Join::Round);
    assert_eq!(h.connected_shells().len(),8,"a void in each corner");
    measured("three bores hollowed",&s,709.86322384628738,797.96896922522588);
}

/// Bores of any sizes that run through one another off centre: one swallowed all but a sliver by the
/// next, one breaking out of another's side, one touching another from within, one open at the top.
#[test]
fn bores_that_break_one_another_are_shelled_by_their_distances() {
    let cases: [(&str,&[(V,V,f64)],f64,bool);4] = [
        ("one breaking out of another",&[([0.,0.,-0.5],X,2.),([0.,0.,1.],Y,1.5)],0.5,true),
        ("one touching another from within",&[([0.;3],X,2.),([0.,0.,0.5],Y,1.5)],0.5,true),
        ("one down to a sliver",&[([-0.125,0.,-0.75],Y,1.75),([0.,-0.25,-0.5],X,0.75),([0.9375,-0.75,0.],Z,0.75)],0.5,true),
        ("three closed",&[([2.,0.,-0.5],Y,2.25),([0.5,0.625,0.],Z,0.75),([0.,-1.5,0.],X,0.75)],0.5,false),
    ];
    for (what,bores,t,top) in cases {
        let b = bored(bores);
        let open = if top { faces_through(&b,&[[4.9,4.9,5.]]) } else { vec![] };
        let (s,_) = opened(what,&b,&open,t,Join::Round);
        // what is outside the block or in a bore is a union, so its distance is the least of theirs
        let bores = |p: V| bores.iter().map(|&(o,z,r)| from_axis(p,(o,z))-r).fold(f64::INFINITY,f64::min);
        let sides = |p: V| (0..3).map(|k| if k == 2 && top { p[k]+5. } else { 5.-p[k].abs() }).fold(f64::INFINITY,f64::min);
        holds(what,&s,&scattered(1500,[-5.;3],[5.;3]),|p| {
            let kept = bores(p).min(sides(p));
            (t-kept).min(kept).min(5.-p[2])
        });
    }
}

/// Pipes from `lo` to `hi` along their axes, united.
fn piped(pipes: &[(V,V,f64,[f64;2])]) -> Brep {
    let one = |&(o,z,r,[lo,hi]): &(V,V,f64,[f64;2])| prism(&disc(o,z,r),lo,hi).unwrap();
    pipes[1..].iter().fold(one(&pipes[0]),|b,p| combined(&b,&one(p),Op::Union,0.).unwrap())
}

/// Pipes joined where they cross, shelled sharp open at their ends, are hollowed by the pipes moved in
/// and extended until they meet: brep-bench's shell/pipe-cross-open-at-its-ends and -tee-, a tee of
/// equal pipes, three equal pipes crossing, a tee off centre leaning, and three pipes crossing, one of
/// them buried where the others meet, which is hollowed rightly or refused.
#[test]
fn pipes_joined_are_shelled_sharp_by_their_walls_extended() {
    let o = [0.;3];
    let shell = |pipes: &[(V,V,f64,[f64;2])],t: f64| {
        let b = piped(pipes);
        let ends: Vec<V> = pipes.iter().flat_map(|&(o,z,_,run)| run.into_iter().filter(|&h| h != 0.)
            .map(move |h| std::array::from_fn(|k| o[k]+h*z[k]))).collect();
        let open = faces_through(&b,&ends);
        (shelled(&b,&open,t,Side::In,Join::Sharp),b)
    };
    let within = |what: &str,s: &Brep,pipes: &[(V,V,f64,[f64;2])],t: f64| {
        s.check(1e-7).unwrap_or_else(|e| panic!("{what}: {e}"));
        let deep = |p: V,t: f64| pipes.iter().map(|&(o,z,r,[lo,hi])| {
            let h = (0..3).map(|k| (p[k]-o[k])*z[k]).sum::<f64>();
            (r-t-from_axis(p,(o,z))).min(h-lo).min(hi-h)
        }).fold(f64::NEG_INFINITY,f64::max);
        holds(what,s,&scattered(2500,[-9.;3],[9.;3]),|p| deep(p,0.).min(-deep(p,t)));
    };
    let cross = [(o,X,5.,[-15.,15.]),(o,Y,5.,[-15.,15.])];
    let s = shell(&cross,1.).0.unwrap();
    measured("a cross",&s,540.*PI-976./3.,1116.*PI-656.);
    within("a cross",&s,&cross,1.);
    let tee = [(o,X,5.,[-15.,15.]),(o,Z,3.,[0.,15.])];
    let s = shell(&tee,1.).0.unwrap();
    measured("a tee",&s,997.80558134598086,2065.1501072187545);
    within("a tee",&s,&tee,1.);
    // as wide as the run, the branch ends on its axis and touches its sides there
    let equal = [(o,X,3.,[-15.,15.]),(o,Z,3.,[0.,15.])];
    within("an equal tee",&shell(&equal,0.75).0.unwrap(),&equal,0.75);
    let six = [(o,X,3.,[-12.,12.]),(o,Y,3.,[-12.,12.]),(o,Z,3.,[-12.,12.])];
    within("six equal ends",&shell(&six,0.5).0.unwrap(),&six,0.5);
    let leaning = [(o,X,4.,[-15.,15.]),([0.,0.5,0.],[0.6,0.,0.8],2.5,[0.,15.])];
    within("a leaning tee",&shell(&leaning,0.75).0.unwrap(),&leaning,0.75);
    // a third pipe that breaks neither's wall but under the other
    let buried = [(o,X,5.,[-15.,15.]),(o,Z,3.,[0.,15.]),([0.,0.,7.],Y,2.,[-12.,12.])];
    match shell(&buried,1.).0 {
        Ok(s) => within("three pipes",&s,&buried,1.),
        Err(e) => assert!(e.to_string().contains("not"),"refused by name: {e}"),
    }
}
