//! Pieces of the Tumbling Benchy, which is too large for the suite, each cut
//! out of the boat about a place where its sweep once stayed open or closed
//! on a wrong corner. The boat's own motion carries them.
use cad_kernel::{
    swept::{
        degree::{self, tracing, EndUse, Generator, Hit, Network, Seam, SeamKind},
        dump,
        shell::sweep,
    },
    topo::Brep,
    trajectory::{Pace, Trajectory},
    util::{
        interval::{Error, Interval},
        space::{dot, norm, sub},
    },
    KernelError, V,
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

#[allow(dead_code)]
#[path = "swept_shell/drawn.rs"]
mod drawn;

/// What the edges of the boat are built to, in its units.
const BUILT: f64 = 5e-7;

/// A stretch of a motion, at an even pace.
#[derive(Debug)]
struct Part([f64; 2]);

impl Pace for Part {
    fn jet(&self, t: f64) -> Result<[f64; 2], KernelError> {
        let [a, b] = self.0;
        Ok([a + t * (b - a), b - a])
    }
    fn range(&self, over: [f64; 2]) -> Result<[f64; 2], KernelError> {
        let [a, b] = self.0;
        Ok(over.map(|t| a + t * (b - a)))
    }
    fn enclose(&self, t: Interval) -> Result<[Interval; 2], Error> {
        let [a, b] = [Interval::point(self.0[0])?, Interval::point(self.0[1])?];
        let rate = b.sub(a)?;
        Ok([a.add(t.mul(rate)?)?, rate])
    }
}

fn tumble() -> Trajectory {
    let way = [[0., 0., 15.], [80., 0., 15.], [120., 80., 75.], [200., 80., 75.]];
    Trajectory::bezier_tumble([0., 0., 15.], way, [TAU, PI, FRAC_PI_2]).unwrap()
}

/// The piece of the roof where its two slopes meet over a corner of the
/// cabin, and the end of the motion. Beside the smooth join of the slopes the
/// caps overlap by 0.03.
fn roof() -> (Brep, Trajectory) {
    let tool = dump::read(include_str!("swept_cuts/roof.json")).unwrap();
    let path = Trajectory::Paced { path: Box::new(tumble()), pace: Arc::new(Part([0.8, 1.])) };
    let tool = degree::divide(degree::end_at_creases(tool), 0).unwrap();
    let path = degree::measured(path).unwrap();
    (tool, path)
}

fn dist(a: V, b: V) -> f64 {
    norm(sub(a, b))
}

fn open(net: &Network) -> usize {
    net.ends.iter().flatten().filter(|v| v.is_none()).count()
}

/// A network without some of its corners, whose arcs end there loose.
fn without(net: &Network, corners: &[usize]) -> Network {
    let mut out = net.clone();
    let mut at = 0..;
    out.vertices.retain(|_| !corners.contains(&at.next().unwrap()));
    out.wires.clear();
    out.ends.fill([None; 2]);
    for (id, (_, fan)) in out.vertices.iter().enumerate() {
        for u in fan {
            out.ends[u.arc][u.last as usize] = Some(id);
        }
    }
    out
}

/// A crossing that returns goes through its corners at once. Where other
/// starts have led to some of its arcs, those keep the corners from closing.
#[test]
fn a_returning_crossing_closes_where_parts_of_it_were_traced() {
    let tool = dump::read(include_str!("swept_cuts/bow.json")).unwrap();
    let b = sweep(&tool, &tumble(), BUILT).unwrap();
    assert_eq!(b.check(1e-3), Ok(()));
}

/// Of starts beside one another one is followed, but one that was followed
/// before and came to nothing does not stand for the others.
#[test]
fn a_start_that_was_tried_does_not_stand_for_one_beside_it() {
    let at = |x: f64| {
        let side = |i, normal| Hit {
            generator: Generator::Edge(i),
            args: [x, 0., 0.5],
            normal,
            point: [x, 0., 0.],
            distance: 0.,
        };
        Seam {
            kind: SeamKind::Crossing,
            sides: [side(1, [0., 0., 1.]), side(2, [0., 1., 0.])],
            point: [x, 0., 0.],
            tangent: [1., 0., 0.],
        }
    };
    let places = |v: Vec<Seam>| v.iter().map(|s| s.point[0]).collect::<Vec<_>>();
    let mut tried = tracing::Tried::default();
    let (a, b, c) = (at(0.), at(0.01), at(0.02));
    assert_eq!(places(tried.choose(vec![a], [b].into_iter())), [0.]);
    // `a` was no good: next is `b`, which stands for `c`, and then `c`.
    assert_eq!(places(tried.choose(vec![a], [a, b, c].into_iter())), [0.01]);
    assert_eq!(places(tried.choose(vec![], [a, b, c].into_iter())), [0.02]);
    assert!(tried.choose(vec![a], [a, b, c].into_iter()).is_empty());
}

/// Two visits of an edge part from a pinch, and where one of them goes under a
/// cap there is a corner of three. The arc from the pinch may be there when
/// that corner is solved: a second one beside it met nothing.
#[test]
fn an_arc_traced_from_its_pinch_is_not_added_again() {
    let (tool, way, _) = drawn::drawn(&drawn::case(160031));
    let tool = degree::divide(degree::end_at_creases(tool.brep().unwrap()), 0).unwrap();
    let path = degree::measured(Trajectory::General(Arc::new(way))).unwrap();
    let env = tracing::envelope(&tool, &path, false, 192, 0.).unwrap();
    let (arcs, net) = tracing::trims(&env, 192, &mut Default::default(), &tracing::Effort::whole()).unwrap();
    let of = |u: &EndUse| arcs[u.arc][0].sides.map(|h| h.generator);
    let itself = |u: &EndUse| of(u)[0] == of(u)[1] && matches!(of(u)[0], Generator::Edge(_));
    let mut met = 0;
    for (v, (corner, fan)) in net.vertices.iter().enumerate() {
        // Shorter than any step, and not at the pinch it comes from.
        let short = |u: &EndUse| itself(u) && dist(arcs[u.arc][0].point, arcs[u.arc][arcs[u.arc].len() - 1].point) < 1e-3;
        let touches = |u: &EndUse| arcs[u.arc][0].kind == SeamKind::Tangent;
        if fan.len() != 3 || !fan.iter().any(short) || fan.iter().any(touches) {
            continue;
        }
        // The other two stop short of the corner, as they are traced.
        let mut paths = arcs.clone();
        for u in fan.iter().filter(|u| !itself(u)) {
            let p = &mut paths[u.arc];
            let (end, next, way) = if u.last { (p.len() - 1, p.len() - 2, 1.) } else { (0, 1, -1.) };
            let gap = dist(p[end].point, p[next].point);
            p[end] = env.advance(p[next], way * (gap - 0.003)).unwrap().unwrap();
        }
        let net = env.bridge_short_trims(&mut paths, without(&net, &[v]), 0.01).unwrap();
        assert_eq!((open(&net), paths.len()), (0, arcs.len()), "at {:?}", corner.point);
        met += 1;
    }
    assert!(met > 0);
}

/// The crossing beside a smooth join of two faces stands over it by less than
/// the source is known to. Whether the join was shown went by which of the
/// roots a line happened to find.
#[test]
fn a_join_that_is_hardly_under_a_crossing_shows_without_a_gap() {
    let (tool, path) = roof();
    let env = tracing::envelope(&tool, &path, false, 192, BUILT).unwrap();
    let from = [200.98014340098678, 87.08043425050158, 45.00163733416708];
    let side = |i, u, v, t| Hit {
        generator: Generator::Face(i),
        args: [u, v, t],
        normal: [0.0763019301, 0.1836531264, 0.9800252775],
        point: from,
        distance: 0.,
    };
    let t = 0.9974298453782764;
    let sides = [side(1, 3.5168314275612, 1.7712910561814, t), side(2, 3.5168314275612, -1.3703015974084, t)];
    let to = [201.2074, 87.0257, 44.9944];
    let shown = |k: usize| {
        let p: V = [0, 1, 2].map(|i| from[i] + (to[i] - from[i]) * k as f64 / 100.);
        env.smooth(sides, p).unwrap().is_some()
    };
    let shown = (0..=100).map(shown).collect::<Vec<_>>();
    let first = shown.iter().position(|s| !s).unwrap_or(shown.len());
    assert!(first > 50, "shown to {first} of 100");
    assert!(shown[first..].iter().all(|s| !s), "{shown:?}");
}

/// The rim of two caps, a cut of each and the smooth join of their faces come
/// near one point, but the join has turned back at its fold and is inside the
/// sweep there. The rims were cut at two corners 0.03 apart, and are not to be
/// brought to one of four, wherever each of them stopped.
#[test]
fn four_trims_about_a_fold_at_the_cap_are_not_brought_to_one_corner() {
    use Generator::{End, Face};
    let (tool, path) = roof();
    let env = tracing::envelope(&tool, &path, false, 192, BUILT).unwrap();
    // A trim is followed on past where another sheet covers it by a hair.
    let lax = tracing::envelope(&tool, &path, false, 192, 5e-6).unwrap();
    let side = |generator, t| {
        let v = if matches!(generator, End(1) | Face(1)) { 1.7713 } else { -1.3703 };
        Hit { generator, args: [3.525, v, t], normal: [0.0763, 0.1837, 0.98], point: [0.; 3], distance: 0. }
    };
    // To a place, from further away than what is looked at about it.
    let arc = |tip: Option<Seam>, behind: V| {
        let tip = tip.expect("a station of the trim");
        let ahead = dot(tip.tangent, sub(tip.point, behind)) > 0.;
        let far = lax.advance(tip, if ahead { -0.3 } else { 0.3 }).unwrap().expect("the trim behind it");
        if ahead { vec![far, tip] } else { vec![tip, far] }
    };
    let slopes = [side(Face(1), 0.9995), side(Face(2), 0.9995)];
    let join = lax.smooth(slopes, [201.18116, 87.032001, 44.995228]).unwrap();
    let join = arc(join, [201.151008, 87.039274, 44.996167]);
    let caps = [side(End(1), 1.), side(End(2), 1.)];
    let ridge = lax.boundary(caps, [201.221361, 87.022288, 44.99399]).unwrap();
    let ridge = arc(ridge, [201.221566, 87.022205, 44.99399]);
    let whole = lax.cap_contact(caps[1], [201.220538, 87.022743, 44.993967]).unwrap();
    let whole = arc(whole, [201.22042, 87.02281, 44.993964]);
    // One rim ends by the corner it is cut at, and once a little before.
    let far = [201.173587, 87.033569, 44.995518];
    for by in [[201.193127, 87.029204, 44.99484], [201.187939, 87.030397, 44.995013]] {
        let cut = arc(lax.cap_contact(caps[0], by).unwrap(), far);
        let mut paths = vec![ridge.clone(), whole.clone(), join.clone(), cut];
        let loose = Network { vertices: vec![], ends: vec![[None; 2]; 4], wires: vec![] };
        let net = env.bridge_short_trims(&mut paths, loose, 0.17).unwrap();
        let fans = net.vertices.iter().map(|(j, fan)| (j.point, fan.len())).collect::<Vec<_>>();
        assert!(fans.is_empty(), "{fans:?}");
    }
}

/// The trims of a closed motion are the same wherever it is cut. Those traced
/// for one instant are cut at another as they stand, and a search from a place
/// that has no trim beside it adds none.
#[test]
fn a_closed_motion_traced_once_is_cut_at_any_instant() {
    use Generator::{Edge, Face};
    let (tool, way, _) = drawn::drawn(&drawn::case(71));
    let tool = degree::divide(degree::end_at_creases(tool.brep().unwrap()), 0).unwrap();
    let path = degree::measured(Trajectory::General(Arc::new(way))).unwrap();
    let whole = tracing::Effort::whole();
    let mut circuits = tracing::Circuits::default();
    let mut kinds = vec![];
    for from in [0.137, 0.683] {
        let path = degree::round_from(&path, from);
        let env = tracing::envelope(&tool, &path, true, 192, 0.).unwrap();
        let (arcs, net) = circuits.cut(&env, from, 192, &[], &whole).unwrap().unwrap();
        assert_eq!(open(&net), 0);
        for h in arcs.iter().flatten().flat_map(|s| s.sides) {
            let [u, v, t] = h.args;
            let p = match h.generator {
                Face(i) => tool.faces()[i].surface.point([u, v]),
                Edge(i) => tool.edges()[i].point(u, tool.vertices()),
                _ => continue,
            };
            assert!((0. ..=1.).contains(&t));
            assert!(dist(path.at(t).unwrap().point(p), h.point) < 1e-6, "{h:?}");
        }
        let mut of = arcs.iter().map(|a| a[0].sides.map(|h| h.generator)).filter(|g| g[0] != g[1]).collect::<Vec<_>>();
        of.iter_mut().for_each(|g| g.sort());
        of.sort();
        of.dedup();
        kinds.push(of);
        let nowhere = tracing::Missed { under: [1e3; 3], clear: vec![], normal: [0., 0., 1.] };
        if from == 0.683 {
            assert!(circuits.cut(&env, from, 192, &[nowhere], &whole).unwrap().is_none());
        }
    }
    assert_eq!(kinds[0], kinds[1]);
}

/// A trim is the same however it was stepped along, from either end, and a
/// second one between the same corners is another.
#[test]
fn a_tracing_adds_only_trims_that_were_not_there() {
    let tool = dump::read(include_str!("swept_cuts/bow.json")).unwrap();
    let path = tumble();
    let tool = degree::divide(degree::end_at_creases(tool), 0).unwrap();
    let path = degree::measured(path).unwrap();
    let env = tracing::envelope(&tool, &path, false, 192, BUILT).unwrap();
    let whole = tracing::Effort::whole();
    let one = tracing::trims(&env, 192, &mut Default::default(), &whole).unwrap();
    let longest = (0..one.0.len()).max_by_key(|&i| one.0[i].len()).unwrap();
    let mut other = one.clone();
    for p in &mut other.0 {
        let last = p.len() - 1;
        let mut k = 0..;
        p.retain(|_| { let k = k.next().unwrap(); k == 0 || k == last || k % 3 == 1 });
        p.reverse();
        p[0].tangent = [0., 0., 1.];
    }
    assert!(!tracing::adds(&other, &one) && !tracing::adds(&one, &other));
    let mut less = one.clone();
    less.0.remove(longest);
    assert!(tracing::adds(&one, &less) && !tracing::adds(&less, &one));
    other.0.push(one.0[longest].clone());
    assert!(tracing::adds(&other, &one));
}
