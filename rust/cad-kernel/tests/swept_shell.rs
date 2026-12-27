//! The boundary of a sweep built from its own trims.
use cad_kernel::{
    build, geom::Surface, props, swept::shell::sweep, topo, topo::Brep, trajectory::Trajectory, V,
};

#[allow(dead_code)]
#[path = "swept_shell/drawn.rs"]
mod drawn;

fn tumbled(tool: &Brep, end: V, turns: V) -> Brep {
    let step = |k: f64| end.map(|x| x * k / 3.);
    let path = Trajectory::bezier_tumble([0.; 3], [[0.; 3], step(1.), step(2.), end], turns).unwrap();
    sweep(tool, &path, 0.).unwrap()
}

/// Exposed sections of the exact sweep, integrated along a grid.
#[test]
fn a_tumbling_box_is_closed_and_fills_what_its_sections_say() {
    use cad_kernel::swept::degree::Envelope;
    let tool = build::block([-15., -10., -5.], [15., 10., 5.]).unwrap();
    let (end, turns) = ([60., 15., 21.], [0.9, 0.7, 0.5]);
    let path = Trajectory::bezier_tumble([0.; 3], [[0.; 3], [20., 5., 7.], [40., 10., 14.], end], turns).unwrap();
    let b = tumbled(&tool, end, turns);
    assert_eq!(b.check(1e-3), Ok(()));
    let env = Envelope::new(&tool, &path, [0., 1.], 192).unwrap();
    let pitch = 0.25;
    let mut volume = 0.;
    for i in 0..280 {
        for j in 0..280 {
            let at = [-30., -27.5 + (i as f64 + 0.41) * pitch, -27.5 + (j as f64 + 0.63) * pitch];
            volume += env.section(at, [1., 0., 0.]).unwrap().chunks(2).map(|p| p[1].distance - p[0].distance).sum::<f64>();
        }
    }
    volume *= pitch * pitch;
    let got = props::volume(&b);
    assert!((got - volume).abs() < 2e-3 * volume, "{got} against {volume}");
}

/// An edge of this bar runs along itself for an instant. What it sweeps is
/// two regions that touch there. With no contact parted between them they
/// are one region with a neck, and it takes 29 faces to cut that up. A
/// closed shell can still have loops that cross, so it is meshed and read
/// back.
#[test]
fn a_tumbling_bar_whose_edge_pinches_can_be_meshed_and_read_back() {
    use cad_kernel::{mesh, step, step_read};
    let tool = build::block([-12., -1., -1.], [12., 1., 1.]).unwrap();
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        [[0.; 3], [10., 0., 0.], [20., 5., 40.], [30., 5., 40.]],
        [0.9, 0.7, 0.5],
    )
    .unwrap();
    let b = sweep(&tool, &path, 0.).unwrap();
    assert_eq!(b.check(1e-3), Ok(()));
    assert_eq!(b.faces().len(), 25);
    assert!(mesh::mesh(&b, 0.02, 0.1).is_ok());
    let (text, ..) = step::write_stating(&b, "bar", 1e-3, step::Fit::Exact).unwrap();
    assert_eq!(step_read::read(&text).unwrap().len(), 1);
}

/// A box whose side at x = 1 lies on a sheet that runs on past the edge of
/// its face and bends away there: a full crease on the edge itself.
fn creased() -> (Brep, usize) {
    use cad_kernel::{geom::Surface, nurbs::Net};
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let mut faces = tool.faces().to_vec();
    let i = faces.iter().position(|f| f.surface.frame().z[0].abs() > 0.99 && f.surface.frame().o[0] > 0.5).unwrap();
    let Surface::Plane(frame) = faces[i].surface else { panic!() };
    let ends = |k: usize| {
        let at = faces[i].loops.iter().flatten().map(|c| {
            let e = tool.edge(c.edge);
            c.pcurve.at(e.t[0], e, &faces[i].surface, tool.vertices())[k]
        });
        at.fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], x| [a.min(x), b.max(x)])
    };
    let ([a, b], [c, d]) = (ends(0), ends(1));
    let past = |v: f64| std::array::from_fn(|k| faces[i].surface.point([b, v])[k] + frame.z[k] + frame.x[k]);
    let poles = vec![
        [c, d].map(|v| faces[i].surface.point([a, v])).to_vec(),
        [c, d].map(|v| faces[i].surface.point([b, v])).to_vec(),
        [c, d].map(past).to_vec(),
    ];
    let net = Net::of(1, 1, vec![a, a, b, b + 1., b + 1.], vec![c, c, d, d], poles, None);
    faces[i].surface = Surface::BSpline(frame, std::sync::Arc::new(net));
    let mut edit = tool.edit();
    edit.replace_faces(faces);
    (edit.finish(), i)
}

#[test]
fn a_sheet_ends_at_the_crease_its_face_ends_at() {
    use cad_kernel::{geom::Surface, swept::degree::end_at_creases};
    let (tool, i) = creased();
    let whole = tool.faces()[i].surface.clone();
    let Surface::BSpline(_, net) = &whole else { panic!() };
    let [[a, z], [c, d]] = net.domain();
    let cut = end_at_creases(tool);
    let sheet = &cut.faces()[i].surface;
    let Surface::BSpline(_, net) = sheet else { panic!() };
    assert_eq!(net.domain(), [[a, z - 1.], [c, d]]);
    let edge = z - 1.;
    for k in 0..=8 {
        let uv = [a + (edge - a) * k as f64 / 8., c + (d - c) * 0.3];
        assert_eq!(sheet.point(uv), whole.point(uv));
    }
    // A rounding past the edge the whole sheet has turned; the cut one has not.
    let beside = [edge * (1. + 1e-15) + 1e-15, 0.5 * (c + d)];
    let inside = whole.normal([0.5 * (a + edge), beside[1]]).unwrap();
    let off = |s: &Surface| cad_kernel::util::space::dot(s.normal(beside).unwrap(), inside);
    assert!(off(&whole) < 0.9 && off(sheet) > 1. - 1e-12);
    // A second time there is nothing left to cut.
    assert_eq!(end_at_creases(cut.clone()).faces()[i].surface, cut.faces()[i].surface);
}

#[test]
fn what_a_sheet_does_past_its_face_changes_no_sweep() {
    let (end, turns) = ([6., 1.5, 2.1], [0.9, 0.7, 0.5]);
    let plain = tumbled(&build::block([-1.; 3], [1.; 3]).unwrap(), end, turns);
    let b = tumbled(&creased().0, end, turns);
    assert_eq!(b.check(1e-3), Ok(()));
    assert_eq!(b.faces().len(), plain.faces().len());
    let (got, want) = (props::volume(&b), props::volume(&plain));
    assert!((got - want).abs() < 1e-6 * want, "{got} against {want}");
}

/// A closed way about z: how far round and where, each with two derivatives.
struct Round<T, W> {
    turn: T,
    way: W,
}

impl<T, W> std::fmt::Debug for Round<T, W> {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.write_str("a way round")
    }
}

impl<T, W> Round<T, W>
where
    T: Fn(f64) -> [f64; 3] + Send + Sync + 'static,
    W: Fn(f64) -> [V; 3] + Send + Sync + 'static,
{
    /// The turn about z and its two derivatives.
    fn turns(&self, t: f64) -> [[V; 3]; 3] {
        let [a, da, dda] = (self.turn)(t);
        let (s, c) = a.sin_cos();
        let one = |c: f64, s: f64, z: f64| [[c, -s, 0.], [s, c, 0.], [0., 0., z]];
        [one(c, s, 1.), one(-s * da, c * da, 0.), one(-c * da * da - s * dda, -s * da * da + c * dda, 0.)]
    }
    fn sweep(self, tool: &Brep) -> Result<Brep, cad_kernel::KernelError> {
        sweep(tool, &Trajectory::General(std::sync::Arc::new(self)), 0.)
    }
}

impl<T, W> cad_kernel::trajectory::Path for Round<T, W>
where
    T: Fn(f64) -> [f64; 3] + Send + Sync + 'static,
    W: Fn(f64) -> [V; 3] + Send + Sync + 'static,
{
    fn at(&self, t: f64) -> Result<cad_kernel::trajectory::Motion, cad_kernel::KernelError> {
        let ([r, dr, _], [c, dc, _]) = (self.turns(t), (self.way)(t));
        Ok(cad_kernel::trajectory::Motion::of_parts(r, dr, c, dc))
    }
    fn body_velocity_rate(&self, t: f64, p: V) -> Option<V> {
        use cad_kernel::util::space::{add, dot};
        let ([r, dr, ddr], [_, dc, ddc]) = (self.turns(t), (self.way)(t));
        let of = |m: &[V; 3], c: V| add([0, 1, 2].map(|i| dot(m[i], p)), c);
        let (v, a) = (of(&dr, dc), of(&ddr, ddc));
        Some([0, 1, 2].map(|j| (0..3).map(|i| dr[i][j] * v[i] + r[i][j] * a[i]).sum()))
    }
}

const TAU: f64 = std::f64::consts::TAU;

/// A closed way with no symmetry, and its derivatives by its angle.
fn bent(a: f64) -> [V; 3] {
    let (s, c) = a.sin_cos();
    let (s2, c2) = (2. * a).sin_cos();
    [[c, 0.8 * s, 0.3 * s2 + 0.2 * c], [-s, 0.8 * c, 0.6 * c2 - 0.2 * s], [-c, -0.8 * s, -1.2 * s2 - 0.2 * c]]
}

/// The volume within `r` of the way `bent` takes, over lines along z.
fn about_bent(r: f64) -> f64 {
    let ways: Vec<V> = (0..720).map(|k| bent(TAU * k as f64 / 720.)[0]).collect();
    let (pitch, reach) = (0.05, 1.2 + r);
    let n = (2. * reach / pitch) as usize;
    let mut sum = 0.;
    for i in 0..n * n {
        let [x, y] = [i / n, i % n].map(|k| (k as f64 + 0.5) * pitch - reach);
        let mut spans: Vec<[f64; 2]> = ways
            .iter()
            .filter_map(|c| {
                let h = r * r - (x - c[0]).powi(2) - (y - c[1]).powi(2);
                (h > 0.).then(|| [c[2] - h.sqrt(), c[2] + h.sqrt()])
            })
            .collect();
        spans.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut top = f64::MIN;
        for [a, b] in spans {
            sum += (b - a.max(top)).max(0.);
            top = top.max(b);
        }
    }
    sum * pitch * pitch
}

/// A block turned once about an axis it is askew to: what it fills is what
/// its points turn through, and there is no first pose to see on it.
#[test]
fn a_block_goes_a_whole_turn_about_an_axis() {
    let tool = build::block([-5., -3.5, -2.5], [5., 3.5, 2.5]).unwrap();
    let axes = cad_kernel::trajectory::Trajectory::bezier_tumble([0.; 3], [[0.; 3], [10., 0., 0.], [15., 0., 0.], [20., 0., 0.]], [0.4, 0.3, 0.2]).unwrap();
    let set = axes.at(1.).unwrap();
    let r = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|e| set.vector(e));
    let r = [0, 1, 2].map(|i| [r[0][i], r[1][i], r[2][i]]);
    let tool = tool.moved(&cad_kernel::geom::Rigid { r, t: set.point([0.; 3]) });
    let b = Round { turn: |t| [TAU * t, TAU, 0.], way: |_| [[0.; 3]; 3] }.sweep(&tool).unwrap();
    assert_eq!(b.check(1e-3), Ok(()));
    let pitch = 0.1;
    let mut volume = 0.;
    for i in 0..350 {
        for j in 0..200 {
            let (rho, z) = ((i as f64 + 0.5) * pitch, (j as f64 + 0.5) * pitch - 10.);
            let covered = (0..720).any(|k| {
                // The block spans less than this about its axis.
                let (s, c) = (0.35 * (k as f64 / 360. - 1.)).sin_cos();
                let q = set.inverse().point([rho * c, rho * s, z]);
                q[0].abs() < 5. && q[1].abs() < 3.5 && q[2].abs() < 2.5
            });
            volume += if covered { TAU * rho * pitch * pitch } else { 0. };
        }
    }
    let got = props::volume(&b);
    assert!((got - volume).abs() < 2e-3 * volume, "{got} against {volume}");
}

/// A ball wider than the way it goes round never leaves the middle. A point
/// there has no stretch of time it is covered in, no more than one outside,
/// and it is no hole in the solid. The pace it closes at is of no account.
#[test]
fn a_ball_that_never_leaves_the_middle_leaves_no_hole_there() {
    use cad_kernel::util::space::{add, scale};
    let tool = build::sphere([0.; 3], [0.3, 0.2, 0.93], 2.).unwrap();
    let want = about_bent(2.);
    let even: fn(f64) -> [V; 3] = |t| {
        let [p, d, e] = bent(TAU * t);
        [p, scale(d, TAU), scale(e, TAU * TAU)]
    };
    let uneven: fn(f64) -> [V; 3] = |t| {
        let (a, da, dda) = (TAU * (t + 0.1 * t * (1. - t)), TAU * (1.1 - 0.2 * t), -0.2 * TAU);
        let [p, d, e] = bent(a);
        [p, scale(d, da), add(scale(e, da * da), scale(d, dda))]
    };
    for way in [even, uneven] {
        let b = Round { turn: |_| [0.; 3], way }.sweep(&tool).unwrap();
        assert_eq!(b.check(1e-3), Ok(()));
        let got = props::volume(&b);
        assert!((got - want).abs() < 3e-3 * want, "{got} against {want}");
    }
}

/// A cone wider than its circle, whose sheet comes to a point on the circle's axis
/// that every pose goes through.
#[test]
fn a_cone_wider_than_its_orbit_leaves_a_hollow_with_an_apex() {
    holds(80303);
}

/// A turned tool sweeps the same with any spin about its own axis, and on a circle or a
/// helix about a line along that one of them is a turn or a screw. A shaft with a flat is
/// no turned tool: it takes the least of the ring its circle goes round.
#[test]
fn a_turned_tool_on_an_orbit_is_swept_as_a_turn_whatever_its_own_spin() {
    use std::f64::consts::PI;
    let (z, r) = ([0., 0., 1.], 3.);
    let circle = move |a: f64, da: f64, rise: f64| {
        let (s, c) = a.sin_cos();
        [[r * c, r * s, rise * a], [-r * s * da, r * c * da, rise * da], [-r * c * da * da, -r * s * da * da, 0.]]
    };
    let drum = build::prism(&build::disc([0., 0., -1.], z, 1.), 0., 2.).unwrap();
    let flat = build::kept(&drum, [0.5, 0., 0.], [-1., 0., 0.], 0.).unwrap();
    let ball = build::sphere([0.; 3], z, 1.).unwrap();
    // About the flatted shaft the ring goes out by the shaft's girth. In the middle
    // is what is within the circle of all of it: of its round for two thirds of the
    // way, and of the farther end of its flat for the rest.
    let area = 2. * PI / 3. + 3f64.sqrt() / 4.;
    let outer = area + r * (4. * PI / 3. + 3f64.sqrt()) + PI * r * r;
    let step = PI / 3000.;
    let to = |k: usize| ((k as f64 + 0.5) * step).cos();
    let beside: f64 = (0..1000).map(|k| ((to(k) * to(k) + 8.).sqrt() - to(k)).powi(2) * step).sum();
    let flatted = 2. * (outer - 8. * PI / 3. - beside);
    let ends = 4. / 3. * PI;
    let exact = 1e-7;
    // (the tool, how far it goes, its own spin and its rise for an angle of that, the volume)
    let cases: [(&Brep, f64, f64, f64, f64, f64); 6] = [
        (&drum, TAU, 0., 0., 24. * PI, exact),
        (&drum, TAU, 2., 0., 24. * PI, exact),
        (&drum, PI, 0.7, 0., 14. * PI, exact),
        (&drum, PI, 0., 5. / PI, 19. * PI, 1e-3),
        (&ball, PI, 0.7, 0., r * PI * PI + ends, exact),
        (&flat, TAU, 0., 0., flatted, 1e-5),
    ];
    for (i, (tool, far, spin, rise, want, off)) in cases.into_iter().enumerate() {
        let turn = move |t: f64| [spin * far * t, spin * far, 0.];
        let way = move |t: f64| circle(far * t, far, rise);
        let b = Round { turn, way }.sweep(tool).unwrap();
        assert_eq!(b.check(1e-3), Ok(()), "{i}");
        let got = props::volume(&b);
        assert!((got - want).abs() < off * want, "{i}: {got} against {want}");
    }
}

#[test]
fn a_motion_that_closes_with_a_corner_is_refused_by_name() {
    let tool = build::block([-1.; 3], [1.; 3]).unwrap();
    let way = |t: f64| {
        let (a, da, dda) = (8. * t * (1. - t), 8. - 16. * t, -16.);
        let (b, db, ddb) = (5. * t * t * (1. - t), 10. * t - 15. * t * t, 10. - 30. * t);
        [[a, b, 0.2 * b], [da, db, 0.2 * db], [dda, ddb, 0.2 * ddb]]
    };
    let why = Round { turn: |_| [0.; 3], way }.sweep(&tool).unwrap_err();
    assert!(why.to_string().contains("closes with a corner"), "{why}");
}

/// A drawn tool along a drawn motion, against the sweep by its definition.
fn holds(seed: u32) {
    let (kind, said) = drawn::judged(&drawn::case(seed), false);
    assert_eq!(kind, "ok", "{seed}: {said}");
}

/// Two visits of an edge that part from a pinch do so as a root. The first
/// station the trace has past this one is a third of a millimetre on, and one
/// cubic from there was 0.08 mm off both.
#[test]
fn a_crossing_is_followed_from_its_pinch_as_closely_as_elsewhere() {
    holds(135);
}

/// Three trims meet so nearly in one point that two arcs of 5e-13 mm between
/// two of its corners bound a face of their own. It panicked.
#[test]
fn arcs_that_go_nowhere_bound_no_face() {
    holds(216);
}

/// Where an edge moves along itself its contacts cross at 0.004, and bend by
/// more than that on the way to their next stations. Told not to cross, one
/// ring ran through the point twice and could not be meshed.
#[test]
fn contacts_that_cross_at_a_grazing_angle_part_their_ring() {
    holds(245);
}

/// A thin part cut off beside a pinch shares its cut with the part that has
/// the hole. The curve from the hole to that cut meets both, and the hole went
/// to the thin one.
#[test]
fn a_hole_goes_to_the_part_it_is_in() {
    holds(78);
}

/// A cut across a part with a hole passed through the hole's ring between two
/// of its stations, and only its own ring was looked at.
#[test]
fn a_cut_stays_clear_of_the_holes_of_its_part() {
    holds(192);
}

/// Two holes about folds that no projection holds, one of them a whole turn
/// off from the ring beside it. Both were taken for parts of their own.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about 10 s")]
fn a_ring_about_a_fold_is_a_hole() {
    holds(119);
}

/// The hull's last pose puts a corner out through a sheet by 0.03 mm, with
/// no trim found about it.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, half a minute")]
fn a_corner_that_only_just_comes_out_at_the_end_is_found() {
    holds(125);
}

/// A face's sheet folds beside the pose it starts at, and would meet itself
/// before that.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, half a minute")]
fn a_fold_whose_crossing_is_before_the_motion_is_left_whole() {
    holds(129);
}

/// A contact goes under its own face, and the crossing over it was traced from
/// its far end only as far as where its two instants come together.
#[test]
fn a_crossing_ends_at_the_fold_its_contact_goes_under_at() {
    holds(146);
}

/// The contact between two folds turns back on itself, so that the crossing
/// over it is not to be had from the contact's own stations.
#[test]
fn a_crossing_over_a_contact_is_followed_from_its_fold() {
    holds(209);
}

/// The two instants of such a crossing part by a twelfth of what it runs on
/// by, and it was given up before it was reached.
#[test]
fn a_crossing_that_runs_far_as_its_instants_part_is_followed() {
    holds(62);
}

/// A point between a trim and the chord of two of its stations was taken for
/// one of a sheet that the motion covers.
#[test]
fn a_point_beside_a_bent_trim_is_not_a_covered_sheet() {
    holds(112);
}

/// Two triple points 0.4 microns apart, with the sheet of an edge that turns
/// by 50 degrees between them.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, a quarter of a minute")]
fn an_arc_of_less_than_a_micron_can_bend() {
    holds(235);
}

/// Three sheets are the walls of a hollow that closes for a tenth of a
/// millimetre, by 0.7 microns and between two stations of every trim.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, half a minute")]
fn a_hollow_that_closes_between_two_stations_is_parted() {
    holds(128);
}

/// Two visits face one another over a slit, and touch in the middle of it.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, a minute")]
fn the_rim_of_a_slit_that_closes_is_found() {
    holds(228);
}

/// A face's sheet runs once round its own period between two trims, and one
/// of them is taken twice. It is opened across the period first.
#[test]
fn a_sheet_that_goes_round_is_opened_before_a_double_trim() {
    holds(372);
}

/// The cut from a pinch leaves a sliver whose sides bend further than it is
/// wide. The poles of its trims turn the other way from the trims.
#[test]
fn a_bent_sliver_faces_the_way_its_trims_turn() {
    holds(379);
}

/// A face's crossing with itself steps over a fold of one of its visits, as
/// a crossing of two faces can.
#[test]
fn a_crossing_of_one_face_can_step_over_its_fold() {
    holds(389);
}

/// An edge moves along itself twice within one step of its contact, and its
/// trims change over at both.
#[test]
fn an_edge_that_moves_along_itself_twice_in_a_step_is_parted_at_both() {
    holds(559);
}

/// A sheet turns over for a while by less than anything resolves. A cut through
/// that part crosses itself, so one is looked for beside it.
#[test]
fn a_cut_keeps_off_a_pleat_too_shallow_to_have_a_trim() {
    holds(558);
}

/// A trim grazes a fold of its own sheet, and what is about the graze is cut
/// off the rest at once. Its other ends at folds held the parts together, and
/// each division took a sliver more.
#[test]
fn a_sheet_whose_trim_grazes_its_fold_is_divided_about_the_graze() {
    holds(592);
}

/// A hole of a sheet is written a whole turn of the face away from the ring
/// it is in, and a cut stops at it all the same.
#[test]
fn a_cut_stops_at_a_hole_written_a_turn_away() {
    holds(483);
}

/// One step of a trim runs past two corners, where three faces' contacts
/// leave a vertex within it.
#[test]
fn a_trim_that_steps_over_two_corners_is_parted_at_both() {
    holds(306);
}

/// Two edges' sheets cross for less than visibility resolves, between two
/// corners that the trims about them end at.
#[test]
fn two_edges_that_cross_between_near_corners_are_joined() {
    holds(329);
}

/// A crossing turns back within a hundredth of its step, and was left with
/// both its ends loose.
#[test]
fn a_crossing_that_turns_back_within_a_step_is_followed_round() {
    holds(315);
}

/// Two faces' contacts pass a corner of the block 5e-5 apart in time, so that
/// five trims end about two corners a third of a micron from one another.
#[test]
fn five_ends_about_two_corners_are_told_apart() {
    holds(401);
}

/// A contact goes once round the drum's rim at another time, and was closed
/// by a chord of 38 mm to where it started.
#[test]
fn a_contact_that_goes_round_its_edge_at_another_time_is_not_closed() {
    holds(432);
}

/// A contact goes round the closed rim of a face, and the crossing of two
/// contacts was looked for the long way round it.
#[test]
fn a_contact_is_followed_the_short_way_round_a_closed_edge() {
    holds(383);
}

/// An edge moves nearly along itself where a face's crossing with its sheet
/// ends, so that no section across the sheet solves there.
#[test]
fn a_crossing_with_an_edge_is_followed_by_the_edges_own_time() {
    holds(583);
}

/// Four trims end about two corners nearer to one another than any arc can be.
#[test]
fn four_trims_about_two_corners_that_are_one_meet_at_it() {
    holds(585);
}

/// A trim was traced twice, and the second time only part of the way.
#[test]
fn a_second_copy_of_part_of_a_trim_is_dropped() {
    holds(597);
}

/// The rim of the last pose passes the point where an edge's sheet crosses
/// itself, and a sheet a micron under another was taken for clear of it.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, ten seconds")]
fn a_rim_of_an_end_pose_is_parted_at_a_pinch() {
    holds(507);
}

/// Every trim of a whole turn is a circle, and one was missed with no loose
/// end to show for it.
#[test]
fn a_circle_that_was_not_found_is_looked_for_from_the_cut() {
    holds(20018);
}

/// A smooth trim ends where the sheet of one of its faces goes under, and
/// the two faces cross from there to where it comes back.
#[test]
fn a_smooth_trim_goes_over_into_a_crossing_of_its_faces() {
    holds(10050);
}

/// Two crossings end 2e-5 of the motion short of a fold, and the edge between
/// a closed curve's last sample and its end is found from the end.
#[test]
fn a_crossing_of_nearly_one_instant_comes_to_its_fold() {
    holds(10014);
}

/// The edges of these are fitted, and what the cuts cross them at stands off the
/// faces by more than a rounding. The faces were left whole, poles and all.
#[test]
fn a_ball_a_boolean_leaves_is_cut_into_patches() {
    for seed in [160004, 160008, 160009] {
        let b = drawn::drawn(&drawn::case(seed)).0.brep().unwrap();
        for turn in 0..3 {
            let b = cad_kernel::swept::degree::divide(b.clone(), turn).unwrap();
            for (i, f) in b.faces().iter().enumerate() {
                let uses: Vec<_> = f.loops.iter().flatten().map(|c| c.edge).collect();
                let pole = uses.iter().any(|&e| matches!(b.edge(e).curve, topo::EdgeCurve::Degenerate));
                let ball = matches!(f.surface, Surface::Sphere(..));
                let ring = matches!(f.surface, Surface::Torus(..));
                let seam = uses.iter().any(|e| uses.iter().filter(|x| *x == e).count() > 1);
                assert!(!(pole || (ball || ring && turn > 0) && seam), "{seed}, {turn}: face {i}");
            }
        }
    }
}

/// An ellipsoid is cut into patches as the ball it is the image of.
#[test]
fn an_ellipsoid_is_swept() {
    holds(10007);
}

/// A corner of the last pose stands seven micrometres out of a sheet.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 40 s")]
fn a_corner_that_just_comes_out_is_seen_from_beside_it() {
    holds(10028);
}

/// A tool that turns about an axis through two of its faces sweeps a cone from
/// where the axis comes out of each, a corner of three trims that is one point
/// for all the time.
#[test]
fn the_trims_that_end_where_a_part_turn_leaves_a_point_still_are_joined() {
    holds(20081);
}

/// The crossing of the two end poses comes to such a corner with a scrap of
/// itself between.
#[test]
fn a_scrap_of_a_trim_beside_a_still_point_is_not_its_end() {
    holds(20062);
}

/// Out and back about one axis is once out.
#[test]
fn a_motion_that_goes_back_the_way_it_came_is_swept_once() {
    holds(20060);
}

/// Once round, no trim comes to the tip of the cone at all.
#[test]
fn the_cut_of_a_whole_turn_ends_where_a_point_stands_still() {
    holds(20012);
}

/// The sheet about such a tip is parted at instants between those its trims
/// come to it at. An edge stood 0.1 mm off its faces.
#[test]
fn a_sheet_is_parted_at_the_tip_of_a_cone_at_the_instant_asked_for() {
    holds(20016);
}

/// An edge that turns about a fixed point crosses its own sheet, the same
/// point of it at two instants, from where it meets the axis of an instant.
#[test]
fn a_crossing_starts_where_an_edge_meets_the_axis_of_an_instant() {
    holds(20051);
}

/// Two visits of the rim's nearest point to the fixed point touch there, and
/// the rim's sheet crosses itself along four arms from it. Two were not found.
#[test]
fn a_sheet_that_touches_itself_is_crossed_along_four_arms() {
    holds(20052);
}

fn holds_at(seed: u32, size: f64) {
    let c = drawn::case(seed);
    let (kind, said) = drawn::judged_of(&c, drawn::sized(&c, size), false);
    assert_eq!(kind, "ok", "{seed} at {size}: {said}");
}

/// The lines the trims are looked for on lie a unit apart, and the steps along
/// them are lengths: a cone two across was refused, and a drum's faces stood
/// further off than a tool of ten's do for its size.
#[test]
fn a_small_tool_is_swept_as_one_of_ordinary_size() {
    holds_at(3, 1.);
    holds_at(22, 1.);
}

/// The lines alone cost the square of a tool's size, and one of a metre did not
/// end. Its faces are held as near in the model's units as any other's.
#[test]
fn a_large_tool_is_swept_as_one_of_ordinary_size() {
    holds_at(1, 1000.);
    holds_at(5, 1000.);
}

/// Its top and bottom slide in their planes, and every point of them is a contact
/// at every instant.
#[test]
fn a_block_turned_and_moved_in_a_plane_is_swept() {
    holds(20071);
}

/// The outline of a flat face with a round rim, which has no corner.
#[test]
fn a_drum_turned_and_moved_in_a_plane_is_swept() {
    holds(20072);
}

/// Two flat faces of different sizes, each with what leans on it.
#[test]
fn a_cone_turned_and_moved_in_a_plane_is_swept() {
    holds(20073);
}

/// A drum and a block in one, with flat faces at three heights.
#[test]
fn a_hammer_turned_and_moved_in_a_plane_is_swept() {
    holds(20079);
}

/// No face of it slides in itself, but its upright edges do, in a cylinder.
#[test]
fn a_block_turned_about_the_way_it_moves_is_swept() {
    holds(20041);
}

/// Its side slides in itself all along.
#[test]
fn a_drum_turned_about_the_way_it_moves_is_swept() {
    holds(20042);
}

/// The upright edges of a block with a hole in it slide in a cylinder.
#[test]
fn a_bored_block_turned_about_the_way_it_moves_is_swept() {
    holds(20047);
}

/// The rim of a hole through a ball runs over the ball's own seam, whose two
/// sides are one surface and lie a turn apart in its chart.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 32 s")]
fn a_rim_goes_over_a_faces_own_seam() {
    holds(10046);
}

/// A contact round a circle at one instant, with a notch shorter than a step
/// of the tracing, is there once.
#[test]
fn a_circle_with_a_notch_is_one_trim() {
    holds(187);
}

/// A closed contact traced twice is there once, and is parted where the edge
/// crosses itself.
#[test]
fn a_closed_contact_is_there_once() {
    holds(137);
}

/// A line through a trim can miss both sheets of a pose that covers it, and its
/// crossings balance without them. What is traced on under the pose is cut back
/// to where it goes under, and the trims that meet there do.
#[test]
fn a_trim_followed_under_the_tool_is_cut_back() {
    holds(30041);
}

/// The two instants of a crossing part as the root of the way from the pinch it
/// ends at: a tenth of a micron from it they are a fiftieth of the motion apart.
#[test]
fn a_crossing_comes_to_its_pinch_however_far_its_instants_are() {
    holds(30048);
}

/// The normal of a round tool's rim comes out through the rim across, and a line
/// that miscounts there says that the rim is hidden.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, twenty-five seconds")]
fn a_rim_is_followed_to_its_corner() {
    holds(30075);
}

/// A Boolean leaves a ring's two seams for edges between the same two faces, and a
/// contact goes over the vertex they meet at. It has no third edge.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 15 s")]
fn a_contact_goes_over_where_the_line_between_two_faces_bends() {
    holds(160043);
}

/// A crossing touches the path of a vertex and turns back into the edge's sheet. The
/// steps to it are looked for past the edge's end, and were refused there.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 10 s")]
fn a_crossing_goes_by_the_end_of_its_edge() {
    holds(180006);
}

/// A face's sheet crosses itself along half a thousandth of a millimetre, from its
/// edge's contact to a tip. Both ends of the arc were sewn at the contact.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 24 s")]
fn a_short_crossing_of_a_sheet_with_itself_ends_at_its_tip() {
    holds(180046);
}

/// Two crossings with an edge's sheet come to the last pose either side of a vertex,
/// seven thousandths of a millimetre apart, and so do the crossings with the pose
/// between them. The ends of all of them are near every corner there.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 20 s")]
fn trims_shorter_than_the_reach_of_their_ends_are_sewn() {
    holds(180019);
}

/// A notch stands through the trim between the two halves of a round face, and
/// the trim was followed past both of its sides in one step.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 60 s")]
fn a_smooth_trim_is_parted_where_a_notch_stands_through_it() {
    holds(180058);
}

/// Two rings joined. A contact of the one comes to the edge between them in the
/// first pose, and its sheet leaves over the other's face all but along the edge.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 11 s")]
fn a_sheet_leaves_a_hollow_edge_of_the_first_pose() {
    holds(160035);
}

/// Three parts joined and cut, one contact of which goes over a notch of its face
/// and back. The two edges' sheets cross between the two instants, in a ridge that
/// starts and ends where all of them have one normal. Another of its notches stands
/// through a crossing of two sheets that was followed past it in one step.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 40 s")]
fn a_contact_goes_over_from_edge_to_edge_at_a_notch() {
    holds(160004);
}

/// A pill turned all the way round, whose contact where the turn is cut crosses
/// the line its cylinder or its ball is parametrised from.
#[test]
fn the_cut_goes_over_where_a_face_closes_on_itself() {
    holds(30002);
}

/// A cone less a polyhedron. The planes cut it in curves fitted to the cone's tolerance, which stand
/// off what is left of it by nearly four times its own.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, a quarter of a minute")]
fn a_cut_edge_stands_off_its_faces() {
    holds(160001);
}

/// Beside what the tool turns about it hardly moves, and one visit's instants run
/// apart by a twentieth of the motion within half a micron.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, twenty seconds")]
fn a_corner_beside_the_pivot_joins_visits_of_different_instants() {
    holds(20059);
}

/// An edge that goes along itself at one instant has its sheet turned over there,
/// and both its contacts pass through the point. It is two regions that touch.
#[test]
fn a_sheet_that_turns_over_between_two_contacts_is_parted() {
    holds(20055);
}

/// Two circles go round the cone and two round the cylinder its rim sweeps, and
/// both of a pair were turned the same way.
#[test]
fn a_cone_turned_about_the_way_it_moves_is_swept() {
    holds(20043);
}

/// The shaft slides in its cylinder, which the underside of the head ends at.
#[test]
fn a_hammer_turned_about_the_way_it_moves_is_swept() {
    holds(20049);
}

/// The cone is so steep that neighbouring lines meet it nine millimetres apart,
/// and its upper rim was not found.
#[test]
fn a_rim_no_two_lines_come_to_both_sides_of_is_found() {
    holds(20223);
}

/// The one edge of a flat face is a closed spline, and a point that crossed it
/// beside its seam was not counted.
#[test]
fn a_flat_face_with_one_free_edge_is_swept_in_its_plane() {
    holds(30064);
}

/// A tool a thousand across is asked for to 0.01, which its fits take: held to
/// a micrometre it was divided until there was no chart. The tolerance a sweep
/// states is the least that is taken, and a looser one than its trims are
/// found to is no reason to refuse.
#[test]
fn a_sweep_is_fitted_to_the_tolerance_it_is_asked_for() {
    use cad_kernel::swept::shell::sweep_to;
    holds_at(21, 1000.);
    let tool = build::block([-15., -10., -5.], [15., 10., 5.]).unwrap();
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        [[0.; 3], [20., 5., 7.], [40., 10., 14.], [60., 15., 21.]],
        [0.9, 0.7, 0.5],
    )
    .unwrap();
    assert!(sweep_to(&tool, &path, 0., 5e-4).is_err());
    assert!(sweep_to(&tool, &path, 0., f64::NAN).is_err());
    let exact = props::volume(&sweep(&tool, &path, 0.).unwrap());
    for tol in [1e-2, 1.] {
        let loose = props::volume(&sweep_to(&tool, &path, 0., tol).unwrap());
        assert!((loose - exact).abs() < 1e-5 * exact, "{loose} against {exact} at {tol}");
    }
}

/// Held to a micrometre, sheets of a tool a hundred across take more controls
/// than were given one, and were divided until there was no chart.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, ten seconds")]
fn a_sheet_held_nearer_for_its_size_is_given_more_controls() {
    holds_at(57, 100.);
}

/// It moves by less than a millimetre, so that every visit of a sheet is within
/// a hair of the others: its trims bend within microns, and end where the
/// search had looked no closer than it does for a tool that goes its own length.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, ten seconds")]
fn a_tool_that_hardly_moves_is_traced_on_the_scale_of_its_skin() {
    holds(20039);
}

/// Two sheets that all but touch at a fold cross where their heights say to
/// rounding, which is a hundred times less than where they cross.
#[test]
fn a_crossing_is_joined_to_its_fold_by_the_heights_of_its_sheets() {
    holds(20129);
}

/// A visit that lasts a hundredth of the motion is over a crossing by two
/// microns, and no line found it among the others.
#[test]
fn a_crossing_under_a_brief_visit_ends_where_it_goes_under() {
    holds(20219);
}

/// The crossing from the fold of a contact goes under another sheet before it
/// comes out again, and no line had shown the part that is left of it.
#[test]
fn a_crossing_is_followed_from_a_fold_it_does_not_come_back_to() {
    holds(20123);
}

/// The rim of its first pose stops at a place where the line across it had
/// missed a visit, and did not balance.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, ten seconds")]
fn a_rim_goes_on_where_the_whole_motion_shows_it() {
    holds(20122);
}

/// The corner of the block where it starts stands out of all the rest by some
/// micrometres, an island a hundredth of a millimetre across. The lines that
/// looked beside it for the trim came to an edge, and told nothing.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, ten seconds")]
fn the_first_corner_of_a_tool_can_be_an_island() {
    holds(20211);
}

/// Two wires of its trims go against one another while both are open. What was
/// traced after that comes between.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, ninety seconds")]
fn wires_are_held_to_one_way_round_only_once_they_are_closed() {
    holds(20215);
}

/// A contact passes itself at another time, a hundredth of a millimetre off,
/// and a step along the one came down on the other.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, ten seconds")]
fn a_step_does_not_leap_from_one_visit_to_another() {
    holds(20037);
}

/// The ring touches a cylinder all along its equator, where the circle its
/// closed face is cut by had its vertex.
#[test]
fn a_ring_turned_about_the_way_it_moves_is_swept() {
    holds(20044);
}

/// The drum's wall slides in itself, and its caps meet no contact at all.
#[test]
fn a_drum_pushed_along_its_axis_is_swept() {
    holds(80012);
}

/// The ring touches two planes along a circle each, at every instant.
#[test]
fn a_ring_pushed_in_its_plane_is_swept() {
    holds(80014);
}

/// Six of its walls slide in themselves, some in the plane of another.
#[test]
fn an_ell_pushed_along_an_edge_is_swept() {
    holds(80016);
}

/// Four of its walls slide in themselves, and the bore they are cut by is closed behind it.
#[test]
fn a_bored_block_pushed_along_an_edge_is_swept() {
    holds(80017);
}

/// The shaft and the head each have faces along the diagonal it goes.
#[test]
fn a_hammer_pushed_along_a_diagonal_is_swept() {
    holds(80029);
}

/// The ring lies flat and touches the plane above it and the one below along a
/// circle each.
#[test]
fn a_ring_turned_and_moved_in_a_plane_is_swept() {
    holds(20074);
}

/// Another motion of the ring.
#[test]
fn a_ring_turned_the_other_way_in_a_plane_is_swept() {
    holds(20254);
}

/// The drum lies along the planes, which touch it along a line each, and it
/// moves the way that line runs at one instant.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, a drum rolled along a plane")]
fn a_drum_rolled_along_a_plane_is_swept() {
    holds(80082);
}

/// The drum turns about the way across its axis, in a plane its wall touches.
#[test]
fn a_drum_lying_in_the_plane_it_turns_in_is_swept() {
    holds(80092);
}

/// Two planes touch the bore along a line each and go through the block's flat
/// faces, and nothing of them is of the boundary.
#[test]
fn a_bored_block_turned_across_its_bore_is_swept() {
    holds(80007);
}

/// The line the bore touches a plane in goes the way it runs right after the
/// first pose.
#[test]
fn a_bored_block_rolled_along_a_plane_is_swept() {
    holds(80087);
}

/// The planes its shaft touches go through its head.
#[test]
fn a_hammer_turned_across_its_shaft_is_swept() {
    holds(80009);
}

/// The rim the shaft leaves the head at is hollow, and a contact runs along it
/// a ten-thousandth under the boundary.
#[test]
fn a_hammer_rolled_along_a_plane_is_swept() {
    holds(80089);
}

/// A sheet of the drum's rim comes twice through one of its corners.
#[test]
fn a_drum_whose_sheet_is_pinched_at_a_corner_is_swept() {
    holds(80002);
}

/// The same for an edge of the hull.
#[test]
fn a_hull_whose_sheet_is_pinched_at_a_corner_is_swept() {
    holds(80005);
}

/// Carried round a circle without turning: its top and bottom slide in their
/// planes at every instant of a motion that goes round, and the middle of it is
/// never left.
#[test]
fn a_block_carried_round_a_circle_is_swept() {
    holds(80031);
}

/// The same with a bore, whose rims bound the planes too.
#[test]
fn a_bored_block_carried_round_a_circle_is_swept() {
    holds(80037);
}

/// The rim of a cone moves along itself at two instants, where its sheet
/// crosses itself and a contact goes through. The halves of that contact were
/// joined to the visits by how far round each goes, not by which is outside.
#[test]
fn a_cone_carried_round_a_circle_is_swept() {
    holds(80033);
}

/// The circle is less than the ball, so that every contact goes through two
/// points of space that stay on the ball, a new point of it at each instant.
#[test]
fn a_ball_carried_round_a_circle_less_than_itself_is_swept() {
    holds(80030);
}

/// A drum touches the planes it slides between along a line of its side only. Its
/// rims move along themselves where they pass the ends of those lines, and what
/// they have in the plane changes over there.
#[test]
fn a_drum_on_its_side_carried_round_a_circle_is_swept() {
    holds(80032);
}

/// The planes its flat faces slide in go through others of its faces.
#[test]
fn an_ell_carried_round_a_circle_is_swept() {
    holds(80036);
}

/// Ridges and flat faces in one.
#[test]
fn a_hammer_carried_round_a_circle_is_swept() {
    holds(80039);
}

/// A ring touches its two planes along a circle, and here has two points held on
/// it as well, a third of a millimetre from them.
#[test]
fn a_ring_carried_round_a_circle_less_than_itself_is_swept() {
    holds(80034);
}

/// The outline has two sharp ridges with a side square to the axis, and no two
/// lines of the first search come to both sides of one. Each is a whole circle.
#[test]
fn the_circle_of_a_ridge_that_no_line_came_to_is_found() {
    holds(80055);
}

/// Two rings of an edge meet where it moves along itself, and neither has a
/// side of its own to be turned by until they have gone over to one another.
#[test]
fn rings_that_meet_go_over_as_the_edge_bounds_beside_the_point() {
    holds(20055);
}

/// The balls at its corners touch the planes of its flat faces in a point each.
#[test]
fn a_block_rounded_all_round_and_moved_in_a_plane_is_swept() {
    holds(30060);
}

/// The contacts of two poses and what runs between them cross at so small an
/// angle that a line beside them misses an entry and an exit at once.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 40 s")]
fn a_line_that_misses_an_entry_and_an_exit_is_not_whole() {
    holds(20059);
}

/// A closed spline revolved, whose one face closes both ways. Two of its rings go
/// round it, one at each cap, and no crossing says which way: the caps do.
#[test]
fn a_ring_round_a_face_closed_both_ways_is_turned_by_its_cap() {
    holds(40040);
}

/// Its first pose is a band between two rings that both go round it, and there
/// are two such bands of the one face.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 40 s")]
fn the_cap_between_two_rings_round_a_torus_is_the_band_to_their_right() {
    holds(40000);
}

/// A ring that neither goes round its sheet nor shows whole in any view is a hole
/// where what lies within it reaches one that is.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 80 s")]
fn a_ring_no_view_holds_is_known_by_the_holes_beside_it() {
    holds(40010);
}

/// Turned once round a line square to two of its faces, which slide in their own
/// planes all the while. All their edges sweep the one disc over and over.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, three minutes, the oracle's")]
fn an_angle_turned_once_round_square_to_its_ends_is_swept() {
    holds(80056);
}

/// Swayed about such a line, out and back.
#[test]
fn a_block_swayed_square_to_its_ends_is_swept() {
    holds(80071);
}

/// The same with round ends.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, a minute, the oracle's")]
fn a_drum_swayed_square_to_its_ends_is_swept() {
    holds(80072);
}

/// The two halves of a rim that is its own mirror in a plane through the axis draw
/// one surface, and one candidate.
#[test]
fn a_drum_turned_once_about_a_line_in_its_middle_plane_is_swept() {
    holds(80052);
}

/// In contact all along the seam of its surface, which is in the face though the
/// face's outline runs there.
#[test]
fn a_ring_turned_once_about_a_line_in_its_middle_plane_is_swept() {
    holds(80054);
}

/// The contact of its flank has no closed form, nor its rim's image where the axis
/// goes through it.
#[test]
fn a_cone_turned_once_about_a_line_that_meets_its_axis_is_swept() {
    holds(80053);
}

/// A contact ends on the rim it is tangent to, where a crossing beside it is no
/// second corner.
#[test]
fn a_hammer_turned_once_about_an_oblique_line_is_swept() {
    holds(20019);
}

/// The images of the tool's edges are splines, and so are the contacts of its walls.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, several minutes, the oracle's")]
fn a_flower_turned_once_about_an_oblique_line_is_swept() {
    holds(30004);
}

/// Free-form all round.
#[test]
fn an_egg_turned_once_about_an_oblique_line_is_swept() {
    holds(30007);
}

/// Part of the way round a line beside it: its side and its ends slide in
/// themselves.
#[test]
fn a_block_swung_on_a_hinge_is_swept() {
    holds(80041);
}

/// The same with two tools in one.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 12 s, the oracle's")]
fn a_pair_swung_on_a_hinge_is_swept() {
    holds(80048);
}

/// Its rims' own axis meets the line it is swung about, so each turns into a ball.
#[test]
fn a_drum_swung_across_its_axis_is_swept() {
    holds(80042);
}

/// Between its flat end at the first pose and at the last is a groove, an island
/// in the ball its rim turns into. The solid without it was wrong by 0.07.
#[test]
fn a_cone_swayed_across_its_axis_keeps_the_groove_in_its_end() {
    holds(80073);
}

/// The hinge's line crosses the bore squarely, a little way from its middle. The
/// bore at each end pose holds its rim, and meets the ring that rim turns into in
/// two circles and a loop.
#[test]
fn a_bored_ball_on_a_hinge_across_its_bore_is_swept() {
    holds(80137);
}

/// The handle leaves a round hole in the side of the head that faces the axis. The
/// line that side touches along runs across the hole and out to both edges, and
/// was read from the hole on.
#[test]
fn a_hammer_swayed_about_a_line_below_its_head_is_swept() {
    holds(80169);
}

/// The line it turns about goes through its side, so half of what its contact
/// turns into opens the other way. The touch of that half with the cone at one
/// end was missed, and the sweep was 0.7 short.
#[test]
fn a_cone_turned_about_a_line_through_its_side_is_whole() {
    holds(80133);
}

/// The ball holds a point of the axis, so what its great circle turns into
/// crosses itself there.
#[test]
fn a_ball_turned_across_the_axis_is_swept() {
    holds(20060);
}

/// The ring of the hole nearest the axis turns into two sheets that share their
/// tips, and meets the hole's ends of the motion where a plane touches them too.
#[test]
fn a_hole_beside_the_axis_and_square_to_it_is_swept() {
    holds(80047);
}

#[test]
fn a_hole_swayed_beside_the_axis_is_swept() {
    holds(80077);
}

/// The upper half of a wheel, turned a part of the way about a line in its middle
/// plane, at three sizes: its rim's top goes along the rim there.
#[test]
fn half_a_wheel_turned_in_its_middle_plane_is_swept() {
    use cad_kernel::build::{disc, prism, square};
    use cad_kernel::query::{Located, Place};
    use cad_kernel::trajectory::{Screw, Trajectory};
    let (x, z) = ([1., 0., 0.], [0., 0., 1.]);
    for k in [0.01, 1., 100.] {
        let wheel = prism(&disc([2. * k, 0., 0.], x, k), 0., 2. * k).unwrap();
        let above = prism(&square([3. * k, 0., 0.], z, 3. * k), 0., 3. * k).unwrap();
        let tool = cad_kernel::boolean::boolean(&wheel, &above, cad_kernel::boolean::Op::Common, 1e-7 * k).unwrap();
        let turn = Screw { origin: [0.; 3], axis: z, ratio: 1., advance: 0. };
        let made = cad_kernel::swept::shell::sweep(&tool, &Trajectory::Twist(turn), 0.).unwrap();
        let made = Located::new(&made, 1e-7 * k);
        // The point carried back, at many instants, with the wheel larger by `m`.
        let within = |p: [f64; 3], m: f64| {
            (0..=4000).any(|i| {
                let (s, c) = (i as f64 / 4000.).sin_cos();
                let q = [c * p[0] + s * p[1], c * p[1] - s * p[0], p[2]];
                q[0] > 2. - m && q[0] < 4. + m && q[1].hypot(q[2]) < 1. + m && q[2] > -m
            })
        };
        let mut rng = cad_kernel::util::rng::Rng::new(882);
        let (mut inside, mut outside) = (0, 0);
        for _ in 0..4000 {
            let p = [rng.uniform(-0.5, 4.5), rng.uniform(-1.5, 4.5), rng.uniform(-0.2, 1.2)];
            let held = within(p, -2e-3);
            if held != within(p, 2e-3) { continue }
            let place = made.solid_place(p.map(|v| v * k));
            assert_eq!(place, if held { Place::In } else { Place::Out }, "{p:?} at {k}");
            if held { inside += 1 } else { outside += 1 }
        }
        assert!(inside > 500 && outside > 500, "{inside} in and {outside} out");
    }
}

/// A scrap of one surface that bounds it lies between the points the surface is
/// read at. The solid without it was wrong by a hundredth.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 20 s")]
fn a_block_rocked_about_a_line_is_whole() {
    holds(20061);
}

#[test]
fn an_ell_swung_on_a_hinge_is_swept() {
    holds(80046);
}

#[test]
fn a_hull_swung_on_a_hinge_is_swept() {
    holds(80045);
}

/// Swayed out and back: the pace is no matter.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 15 s, the oracle's")]
fn an_ell_swayed_square_to_its_ends_is_swept() {
    holds(80076);
}

/// Two of its faces' surfaces are kept, and each is drawn by more than one edge.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 17 s, the oracle's")]
fn a_hammer_swayed_square_to_its_ends_is_swept() {
    holds(80079);
}

/// Its flat end stops for an instant, and the bore's rim goes on both before and
/// after it over a dimple a thirtieth of a millimetre deep. No line came to the
/// trims in it: the rim's sheet, with none to end it, is walked to where it goes
/// under.
#[test]
fn a_sheet_that_no_trim_ends_is_walked_to_where_it_goes_under() {
    holds(10085);
}

/// Where a corner of the star goes under a face, the crossing of two edges that
/// meet there ends eight thousandths short of it, at the same face.
#[test]
fn a_crossing_of_two_edges_does_not_leap_to_the_corner_they_share() {
    holds(10083);
}

/// Two sheets of one edge cross, and a corner of a third stands out of both by a
/// few thousandths beside where the three edges meet, which is under it. The
/// trims stop at that corner's two sides, where the long crossing is cut, and are
/// not joined at the meeting that is covered.
#[test]
fn trims_do_not_meet_at_a_corner_the_tool_is_over() {
    holds(40024);
}

/// Between two folds the rim of its last pose shows for half a millimetre, which
/// no line came to: the two crossings that end at the folds say where it is. And
/// an edge's sheet turns by fifty degrees in the last ten nanometres before a
/// corner, to which its crossing is followed however far off it stopped.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 20 s")]
fn a_rim_that_shows_between_two_folds_is_found_from_the_crossings_there() {
    holds(40017);
}

/// An edge's sheet goes over into its own face's along a contact, and that goes three
/// microns under a third sheet for an eighth of a millimetre. The face's sheet meets
/// the third there, with a corner at either end.
#[test]
fn a_contact_that_goes_under_a_sheet_between_two_stations_is_parted() {
    holds(260006);
}

/// Two crossings of an edge's sheet, bent within the length of a step, go two microns
/// past one another for a fifteenth of a millimetre, between two stations.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 60 s")]
fn two_bent_trims_that_pass_each_other_within_a_step_are_parted() {
    holds(160058);
}

/// A contact turns back beside itself in its last ten microns, after a step thirty
/// times as long as the ones there. A cubic over those guessed a station past its end.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 15 s")]
fn a_trim_is_not_refined_to_beyond_its_own_end() {
    holds(260001);
}

/// A closed edge in one plane is seen along half of itself where the turn is cut. Its
/// normal turns half round on the way, and the other half was joined up instead.
#[test]
fn the_half_of_a_closed_edge_that_is_seen_is_joined_at_the_cut() {
    holds(260038);
}

/// A closed edge comes out of a hole of the first cap, and those two are a shell of
/// their own: nothing else says which way the hole's ring runs.
#[test]
fn a_closed_edge_that_leaves_a_hole_of_a_cap_has_the_side_the_hole_says() {
    holds(280046);
}

/// An edge between two faces all but in one plane sweeps a strip 4 mm long and a few
/// microns wide. The first chart that seemed simple lay askew to it.
#[test]
fn a_strip_too_narrow_to_divide_is_fitted_in_another_chart() {
    holds(280064);
}

/// An edge ends at a vertex on a face, and their crossing goes through that vertex's
/// path where the face's contact does. A quarter of a millimetre was left a chord.
#[test]
fn a_crossing_whose_visits_change_order_at_a_vertex_is_refined() {
    holds(280070);
}

/// The hole of an edge's sheet touches the ring round it in one point, which was two
/// vertices there, and the face between them could not be meshed.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 15 s")]
fn rings_of_a_face_that_touch_do_so_in_one_vertex() {
    holds(260097);
}

/// A closed spline turned about an axis, whose sheet crosses itself up to a knot
/// of the spline. What is nought at the end of such a crossing jumps over it there.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 50 s")]
fn a_crossing_of_a_turned_face_with_itself_ends_on_a_knot() {
    holds(40030);
}

/// The way it is divided first leaves ends open, and the next closes at once.
/// It takes a few seconds, and a minute where the first is searched to its end.
#[test]
fn a_ball_with_a_bore_is_not_searched_to_the_end_at_the_first_way() {
    holds(30036);
}

/// A closed spline beside an axis, turned about it: one face, round both ways.
#[test]
fn a_turned_spline_is_cut_into_patches() {
    holds(60000);
    holds(120070);
}

/// Its side is in contact all over at every instant.
#[test]
fn an_elliptic_drum_goes_along_a_line_as_a_round_one() {
    holds(120061);
}

/// The bore's rims are ellipses, and run into one another along the way.
#[test]
fn a_leaning_bore_goes_along_a_line() {
    holds(90005);
}

/// The solid takes two seconds. To measure how far a point is from its spline
/// takes the rest.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 65 s")]
fn a_splined_prism_goes_along_itself() {
    holds(90004);
}

/// The rim of its two balls was one with the poles of one of them, to the
/// tolerance the sweep is asked for.
#[test]
fn a_lens_goes_along_a_line() {
    holds(120066);
}

#[test]
fn a_grooved_wheel_goes_along_a_line() {
    holds(120067);
}

/// Its contacts are the arcs of the ring's equators.
#[test]
fn a_bend_goes_along_a_line_in_its_plane() {
    holds(90009);
    holds(90019);
}

/// Every face of it but two slides in itself or touches one that does.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 12 s")]
fn a_rounded_block_goes_along_an_edge() {
    holds(90000);
}

/// A hull and a block turn once about an axis that goes by one of their faces.
/// Near it a line's two crossings with that face were missed together, and the
/// line came out of the sweep where it is deep within it.
#[test]
fn a_line_by_the_axis_of_a_turn_meets_all_there_is() {
    use cad_kernel::swept::degree::{divide, Envelope};
    let (tool, path, _) = drawn::drawn(&drawn::case(240079));
    let path = Trajectory::General(std::sync::Arc::new(path));
    let tool = divide(tool.brep().unwrap(), 0).unwrap();
    let env = Envelope::new(&tool, &path, [-3., -2.], 128).unwrap();
    let (from, to) = ([5.00819, -0.25971, -0.33407], [5.05029, -0.24906, -0.37900]);
    for k in 0..=40 {
        let p = [0, 1, 2].map(|i| from[i] + f64::from(k) / 40. * (to[i] - from[i]));
        let hits = env.section(p, [0.5788, 0.4826, 0.6573]).unwrap();
        // It comes out at 0.69 to 0.55.
        assert!(hits.iter().all(|h| !(-0.5..0.5).contains(&h.distance)), "{k}: {hits:?}");
    }
}

/// Its contact was parted there twice, with a trim of no length between.
#[test]
fn an_edge_goes_along_itself_beside_a_station() {
    holds(240012);
}

/// A chip that a cut left beside the tool goes round with it. Its ring has
/// sheets of edges alone, which did not say which way they face.
#[test]
fn a_part_that_stands_apart_sweeps_a_ring_of_its_own() {
    holds(240077);
}

/// Its way crosses itself at one height, and the two ridges meet along four
/// arms, two of them 17 degrees apart. A visit goes over to a face near there.
#[test]
fn the_highest_point_of_a_tool_crosses_its_own_way() {
    holds(180002);
}
