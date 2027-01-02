//! **Rounds against a sphere** (#962's 7): vanes and bosses filled into a disc whose crown is a
//! sphere, and into a pocket whose floor is one. A plane meets a sphere in a circle about the line
//! through the sphere's centre square to the plane, and the ball rolled between them has its
//! centre on a circle about that line too: the fill is a ring, a torus's stretch, kept within the
//! planes of the vane's ends (the lowering's `Ring`). Where two such stretches meet at a vane's
//! corner, each one's cap lies in the plane the other's torus touches round a circle, and the
//! Boolean reads the cap's edge against that torus off the plane's own meeting with it. A side
//! about another axis than the sphere's centre — a cylinder off it — is rolled along
//! (`fillet::roll`), and the band its ball holds on the crown is the strip it sweeps, not every
//! point of the crown as near the side's whole cylinder.
//!
//! Each is held to its closed form: the part's volume to 1e-9, and the fills' own — a sliver of
//! it — to 1e-7 where each stretch is cut by a plane parallel to its axis, whose meeting with the
//! torus (a spiric section) the kernel fits; a rolled fill, its canal fitted, to the quadrature of
//! its sections (#85) at 1e-6.
use gcs_core::brep::props;
use std::f64::consts::PI;

use crate::common::close;
use crate::common::rounds::{crown_ball, crown_section, exported, gauss_legendre, kinds, meridian_fill, refused, rolled_over, square_run, V};
use crate::common::text::{dof, solved};

/// A disc of radius 100 whose crown is a sphere of radius `big` about (0, 0, `zc`) — over the
/// disc's rim at height `rim`, convex where `zc` is below it, dished where above — and a vane
/// standing on it from z = 1 to `top`: in the top plane the rectangle `[e0, e1] × [s0, s1]` along
/// `m = (cos α, sin α)` and `n = (−sin α, cos α)`, unioned, its foot filled by `r`.
#[derive(Clone, Copy, Debug)]
struct Vane {
    big: f64,
    zc: f64,
    rim: f64,
    e: [f64; 2],
    s: [f64; 2],
    alpha: f64,
    top: f64,
    r: f64,
}

/// The issue's crown: through (100, 3) about (0, −797).
fn issue_big() -> f64 { 650_000f64.sqrt() }

impl Vane {
    /// The synthetic case of #962's 7: the issue's crown, a vane 4 thick from x = 20 to 90 on the
    /// x axis, 30 tall from z = 1.
    fn issue(r: f64) -> Vane {
        Vane { big: issue_big(), zc: -797.0, rim: 3.0, e: [20.0, 90.0], s: [-2.0, 2.0], alpha: 0.0, top: 31.0, r }
    }

    fn convex(&self) -> bool { self.zc < self.rim }

    fn document(&self) -> String {
        let (sa, ca) = self.alpha.sin_cos();
        let at = |u: f64, v: f64| (u * ca - v * sa, u * sa + v * ca);
        let corners = [at(self.e[0], self.s[0]), at(self.e[1], self.s[0]), at(self.e[1], self.s[1]), at(self.e[0], self.s[1])];
        let fix: String = ["a", "b", "d", "e"].iter().zip(corners)
            .map(|(p, (x, y))| format!("  {p} := point\n  fix(({x:.12}, {y:.12})) {p}\n")).collect();
        format!("{}in std.top {{\n{fix}  vf := face(a, b, d, e, -> close)\n}}\n\
            vane := solid(std.solids.Prism(vf, from: 1mm, to: {}mm))\npart := solid(disc)\nvane union part\n\
            part.vane round(r: {}mm) part.disc\n", disc(self.big, self.zc, self.rim), self.top, self.r)
    }

    /// The disc, and the vane over its crown: across the vane in closed form, along it by
    /// quadrature.
    fn stock(&self) -> f64 {
        let (big, zc) = (self.big, self.zc);
        let sigma = if self.convex() { 1.0 } else { -1.0 };
        let across = |u: f64| {
            let a2 = big * big - u * u;
            let f = |v: f64| 0.5 * (v * (a2 - v * v).sqrt() + a2 * (v / a2.sqrt()).asin());
            (self.s[1] - self.s[0]) * (self.top - zc) - sigma * (f(self.s[1]) - f(self.s[0]))
        };
        disc_volume(big, zc, self.convex()) + quad(self.e, &across)
    }

    /// The four fills: each side's, turned about the line from the sphere's centre square to it
    /// through what lies between the planes of the two sides beside it (`crown_ball`).
    fn fills(&self) -> f64 {
        let ([s0, s1], [e0, e1]) = (self.s, self.e);
        self.fill_past(-s1, self.e) + self.fill_past(s0, self.e) + self.fill_past(-e1, self.s) + self.fill_past(e0, self.s)
    }

    /// One side's fill: the side `c` off the crown's centre, the sides beside it at `a`.
    fn fill_past(&self, c: f64, [a0, a1]: [f64; 2]) -> f64 {
        crown_ball(self.big, self.convex(), c, self.r, &|_| (0.0, a0), &|_| (0.0, a1))
    }
}

/// The disc's section and its solid: a crown of radius `big` about (0, `zc`) over a rim at `rim`.
fn disc(big: f64, zc: f64, rim: f64) -> String {
    let arc = if zc < rim { "arc(center: c, start: t, end: top)" } else { "arc(center: c, start: top, end: t)" };
    let top = if zc < rim { zc + big } else { zc - big };
    format!("unit mm\nuse std\nuse std.solids\nuse std.solids (union, cut)\nuse std.rounds (round, chamfer)\n\
        in std.front {{\n  o := point\n  fix((0, 0)) o\n  r := point\n  fix((100, 0)) r\n  t := point\n  fix((100, {rim})) t\n\
        c := point\n  fix((0, {zc})) c\n  top := point hint((0, {top}))\n  fix(x == 0mm) top\n\
        bottom := line(o, r)\n  edge := line(r, t)\n  crown := {arc}\n\
        spine := line(top, o)\n  section := face(bottom, edge, crown, spine)\n}}\n\
        disc := solid(std.solids.Revolution(section, about: std.z))\n")
}

/// The issue's disc and `rest` (whose `part := solid(disc)`, or a solid of it, takes the rest).
fn crowned(rest: &str) -> String { format!("{}{rest}", disc(issue_big(), -797.0, 3.0)) }

/// The disc turned: `∫ 2πx crown(x) dx` over its radius of 100.
fn disc_volume(big: f64, zc: f64, convex: bool) -> f64 {
    let sigma = if convex { 1.0 } else { -1.0 };
    2.0 * PI * (zc * 5000.0 + sigma * (big.powi(3) - (big * big - 1e4).powf(1.5)) / 3.0)
}

/// The issue's crown's height at `rho` from its axis.
fn crown(rho: f64) -> f64 { -797.0 + (650_000.0 - rho * rho).sqrt() }

/// `∫ f` over `[a, b]` by 64 points of Gauss–Legendre.
fn quad([a, b]: [f64; 2], f: &dyn Fn(f64) -> f64) -> f64 {
    gauss_legendre(64).iter().map(|&(x, w)| w * f(a + 0.5 * (b - a) * (1.0 + x))).sum::<f64>() * 0.5 * (b - a)
}

/// `∫∫ f` over the disc of radius `radius` about `(x, y)`, in polar coordinates about it.
fn over_disc([x, y]: [f64; 2], radius: f64, f: &dyn Fn(V) -> f64) -> f64 {
    quad([0.0, 2.0 * PI], &|phi| quad([0.0, radius], &|rho| rho * f([x + rho * phi.cos(), y + rho * phi.sin(), 0.0])))
}

/// The roots of `|o + t w − centre|² = radius²` (`w` a unit), nearer first; none where it misses.
fn sphere_roots(o: V, w: V, centre: V, radius: f64) -> Option<[f64; 2]> {
    let d: V = std::array::from_fn(|i| o[i] - centre[i]);
    let b = d.iter().zip(w).map(|(a, b)| a * b).sum::<f64>();
    let c = d.iter().map(|a| a * a).sum::<f64>() - radius * radius;
    let disc = b * b - c;
    (disc >= 0.0).then(|| [-b - disc.sqrt(), -b + disc.sqrt()])
}

/// The roots along `o + t w` of the upright cylinder of `radius` about `(x, y)`, nearer first.
fn drum_roots(o: V, w: V, [x, y]: [f64; 2], radius: f64) -> Option<[f64; 2]> {
    let (ox, oy) = (o[0] - x, o[1] - y);
    let a = w[0] * w[0] + w[1] * w[1];
    let (b, c) = (ox * w[0] + oy * w[1], ox * ox + oy * oy - radius * radius);
    let disc = b * b - a * c;
    (a > 1e-300 && disc >= 0.0).then(|| [(-b - disc.sqrt()) / a, (-b + disc.sqrt()) / a])
}

/// The first of `roots` ahead; none (infinitely far) where the surface is missed or behind.
fn hit(roots: Option<[f64; 2]>) -> f64 {
    roots.into_iter().flatten().filter(|&t| t > 0.0).fold(f64::INFINITY, f64::min)
}

fn unit2(v: V) -> V { let n = v.iter().map(|a| a * a).sum::<f64>().sqrt(); v.map(|a| a / n) }

/// The ball of radius `r` rolled round where a cylinder of `radius` about `(x, y)` meets a sphere
/// of radius `big` about `centre`: from outside the cylinder (`side` +1) or within it (−1), outside
/// the sphere or within it (`outside`), the whole way round (the stack's quadrature, #85).
fn rolled_round(at: [f64; 2], radius: f64, side: f64, centre: V, big: f64, outside: bool, r: f64) -> f64 {
    let sigma = if outside { 1.0 } else { -1.0 };
    let (rb, ro) = (big + sigma * r, radius + side * r);
    // the sphere's cap the crown or the floor is: above its centre where the ball is outside it
    let spine = |phi: f64| {
        let (x, y) = (at[0] + ro * phi.cos(), at[1] + ro * phi.sin());
        let h = (rb * rb - (x - centre[0]).powi(2) - (y - centre[1]).powi(2)).sqrt();
        [x, y, centre[2] + sigma * h]
    };
    let to_sphere = |p: V| unit2(std::array::from_fn(|i| sigma * (centre[i] - p[i])));
    let to_drum = |p: V| unit2([side * (at[0] - p[0]), side * (at[1] - p[1]), 0.0]);
    let on_sphere = |o: V, w: V| hit(sphere_roots(o, w, centre, big));
    let on_drum = |o: V, w: V| hit(drum_roots(o, w, at, radius));
    rolled_over(&spine, [0.0, 2.0 * PI], [&to_sphere, &to_drum], [&on_sphere, &on_drum], r, &[], &[])
}

/// The ball of radius `r` rolled where an upright cylinder of `radius` about `(x, y)` meets a
/// crown — a sphere of radius `big` about `centre`, its cap above it — from outside the cylinder
/// (`side` +1) or within it, between the half-planes about the cylinder's axis at the angles
/// `wedge`: what each of those half-planes cuts of the fill, its moment about the axis by Green's
/// theorem round its boundary — the cylinder's line, the canal's trace and the crown's — summed
/// over the wedge (Pappus slice by slice). The canal's trace in a half-plane is its arcs' points
/// there, each found along the run by Newton's steps; every piece smooth, so Gauss–Legendre's
/// rule reads it exactly, where sections square to the run straddle a slanted end (`rolled_over`).
fn rolled_about(at: [f64; 2], radius: f64, side: f64, centre: V, big: f64, r: f64, wedge: [f64; 2]) -> f64 {
    let ro = radius + side * r;
    let crown = |x: f64, y: f64| centre[2] + (big * big - (x - centre[0]).powi(2) - (y - centre[1]).powi(2)).sqrt();
    let spine = |psi: f64| {
        let (x, y) = (at[0] + ro * psi.cos(), at[1] + ro * psi.sin());
        let h = ((big + r).powi(2) - (x - centre[0]).powi(2) - (y - centre[1]).powi(2)).sqrt();
        [x, y, centre[2] + h]
    };
    // the canal's point at `psi` along the run, `t` of the way round its arc from the crown's
    // contact to the cylinder's
    let canal = |psi: f64, t: f64| -> V {
        let p = spine(psi);
        let a = unit2(std::array::from_fn(|i| centre[i] - p[i]));
        let b = unit2([side * (at[0] - p[0]), side * (at[1] - p[1]), 0.0]);
        let w = a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>().clamp(-1.0, 1.0).acos();
        let (ka, kb) = (((1.0 - t) * w).sin() / w.sin(), (t * w).sin() / w.sin());
        std::array::from_fn(|i| p[i] + r * (ka * a[i] + kb * b[i]))
    };
    let azimuth = |q: V| (q[1] - at[1]).atan2(q[0] - at[0]);
    let polar = |q: V| ((q[0] - at[0]).hypot(q[1] - at[1]), q[2]);
    // the canal's point in the half-plane at `phi`
    let trace = |phi: f64, t: f64| {
        let mut psi = phi;
        for _ in 0..40 {
            let g = azimuth(canal(psi, t)) - phi;
            let dg = (azimuth(canal(psi + 1e-7, t)) - azimuth(canal(psi - 1e-7, t))) / 2e-7;
            let step = g / dg;
            psi -= step;
            if step.abs() < 1e-15 { break }
        }
        polar(canal(psi, t))
    };
    let gauss = gauss_legendre(48);
    let line = |f: &dyn Fn(f64) -> (f64, f64)| gauss.iter().map(|&(x, w)| {
        let t = 0.5 * (1.0 + x);
        let (rho, _) = f(t);
        let dz = (f(t + 1e-6).1 - f(t - 1e-6).1) / 2e-6;
        w * 0.5 * rho * rho * dz
    }).sum::<f64>() * 0.5;
    let slice = |phi: f64| {
        let (s, c) = phi.sin_cos();
        let on_crown = |rho: f64| crown(at[0] + rho * c, at[1] + rho * s);
        let (wall, touch) = (trace(phi, 1.0), trace(phi, 0.0));
        let corner = on_crown(radius);
        let up = |t: f64| (radius, corner + (wall.1 - corner) * t);
        let round = |t: f64| trace(phi, 1.0 - t);
        let down = |t: f64| { let rho = touch.0 + (radius - touch.0) * t; (rho, on_crown(rho)) };
        (line(&up) + line(&round) + line(&down)).abs()
    };
    quad(wedge, &slice)
}

/// The part built and exported, its volume the closed form's — `stock` and the fills' `fills` —
/// to 1e-9, and the fills' own to `bar`.
fn holds(src: &str, stock: f64, fills: f64, bar: f64) -> gcs_core::brep::topo::Brep {
    let b = exported(&solved(src), "part");
    let got = props::volume(&b);
    close(got, stock + fills);
    assert!((got - stock - fills).abs() <= bar * fills, "the fills: {} against {fills} ({:e})", got - stock,
        (got - stock - fills) / fills);
    b
}

/// The vane of `arc_vane`: in the top plane the annulus between `radii` about `centre` over the
/// angles `[from, to]` (degrees), standing from z = 1 to 31.
fn arc_vane(centre: [f64; 2], radii: [f64; 2], [from, to]: [f64; 2], word: &str) -> String {
    let at = |rad: f64, deg: f64| { let (s, c) = deg.to_radians().sin_cos(); (centre[0] + rad * c, centre[1] + rad * s) };
    let p = |name: &str, (x, y): (f64, f64)| format!("  {name} := point\n  fix(({x:.12}, {y:.12})) {name}\n");
    crowned(&format!("in std.top {{\n  k := point\n  fix(({}, {})) k\n{}{}{}{}  inner := arc(center: k, start: i0, end: i1)\n\
        outer := arc(center: k, start: q0, end: q1)\n  s0 := line(i0, q0)\n  s1 := line(i1, q1)\n\
        vf := face(inner, s1, outer, s0)\n}}\nvane := solid(std.solids.Prism(vf, from: 1mm, to: 31mm))\n\
        part := solid(disc)\nvane union part\npart.vane {word} part.disc\n", centre[0], centre[1],
        p("i0", at(radii[0], from)), p("i1", at(radii[0], to)), p("q0", at(radii[1], from)), p("q1", at(radii[1], to))))
}

/// The arc vane's volume over the crown: in polar coordinates about its centre.
fn arc_vane_stock(centre: [f64; 2], radii: [f64; 2], [from, to]: [f64; 2]) -> f64 {
    disc_volume(issue_big(), -797.0, true) + quad([from.to_radians(), to.to_radians()], &|phi| quad(radii, &|rho| {
        let (x, y) = (centre[0] + rho * phi.cos(), centre[1] + rho * phi.sin());
        rho * (31.0 - crown(x.hypot(y)))
    }))
}

/// The ring along a vane's straight end through `centre` at `deg` from x (an end of an arc vane
/// about `centre`, its sides the cylinders of `radii` about it), outward the way `out` (+1 at the
/// angle the vane's sweep ends at): turned about the line from the crown's centre square to the
/// end, through what the two cylinders keep — at height `h` off the end's plane, a point `ρ` from
/// that line stands `√(h² + (ρ sin θ − k)²)` from the cylinders' axis, `k` the axis's place along
/// the end.
fn end_ring(centre: [f64; 2], radii: [f64; 2], deg: f64, out: f64, r: f64, word: Option<f64>) -> f64 {
    let (s, c) = deg.to_radians().sin_cos();
    let (n, m) = ([-s * out, c * out], [c, s]);
    let height = -(n[0] * centre[0] + n[1] * centre[1]);
    let k = m[0] * centre[0] + m[1] * centre[1];
    let bound = |rad: f64| move |h: f64| (0.0, k + (rad * rad - h * h).sqrt());
    let (lo, hi) = (bound(radii[0]), bound(radii[1]));
    match word {
        None => crown_ball(issue_big(), true, height, r, &lo, &hi),
        Some(d) => crown_flat(issue_big(), height, d, &lo, &hi),
    }
}

/// `crown_section`'s chamfer of legs `d` on the convex crown: the conic `h + (|q − c| − big) = d`
/// from its leg on the plane to its leg on the sphere, polar about the sphere's centre.
fn crown_flat(big: f64, c: f64, d: f64, lo: &dyn Fn(f64) -> (f64, f64), hi: &dyn Fn(f64) -> (f64, f64)) -> f64 {
    let num = d - c + big;
    let conic = |b: f64| {
        let (sn, co) = b.sin_cos();
        let t = num / (sn + 1.0);
        let dt = -t * co / (sn + 1.0);
        (t * co, c + t * sn, dt * sn + t * co)
    };
    let l1 = [((big + d).powi(2) - c * c).sqrt(), 0.0];
    let l2 = [(big * big - (d - c).powi(2)).sqrt(), d];
    let angle = |p: [f64; 2]| (p[1] - c).atan2(p[0]);
    crown_section(big, true, c, &conic, [angle(l1), angle(l2)], lo, hi)
}

/// **#962's 7, built** (`rounds/vane.sv`): the vane's four fills are torus stretches, the sides'
/// two cut by the ends' planes and the ends' two by the sides' — a spiric section each — where on
/// `main` the Boolean refused the cap of one against the next one's torus, which touches the cap's
/// plane round a circle. A drawing of no freedom; 22 faces, six of them tori, 198988.300 mm³.
///
/// **The two faces thinner than the export's 10 µm are the set's own** (`sliver::slivers`): at each
/// of the vane's near corners the end's fill touches the end's plane along a circle that meets the
/// corner's upright edge at `z_e = √(ρ₀² − 4) − 797 = 11.0228` (`ρ₀ = √((R + r)² − 18²)`), and the
/// side's fill meets that edge lower, at `z_s = √((R + r)² − 20² − 4²) − 797 = 10.9684`; between
/// them the end's fill's cap in the side's plane goes on beside the vane's side in one plane, a face
/// of its own, which the ball's trace closes onto the edge at `z_e` as a cusp: `0.741 µm` across at
/// `z_s` (`20 − 18 − √(r² − (√(4 + (z_s + 797)²) − ρ₀)²)`), a hair less from the edge's end to the
/// nearest of the trace, which leans there (read off its chords it was `0.78 µm`, #1885).
/// On a flat disc the two fills reach the edge at one height, `r` over the disc, and the cusp's tip
/// is a vertex (`a_vane_on_a_flat_disc_leaves_no_sliver`).
#[test]
fn a_vane_filled_into_a_spherical_crown_is_four_torus_stretches() {
    let src = include_str!("../../examples/rounds/vane.sv");
    assert_eq!(dof(src), 0);
    let v = Vane::issue(2.0);
    let b = holds(src, v.stock(), v.fills(), 1e-7);
    assert_eq!(kinds(&b).get("torus"), Some(&6), "{:?}", kinds(&b));
    assert_eq!(b.faces().len(), 22);
    assert!((props::volume(&b) - 198988.300).abs() < 5e-4, "{}", props::volume(&b));
    let (r, rb) = (2.0, issue_big() + 2.0);
    let rho0 = (rb * rb - 18f64.powi(2)).sqrt();
    let zs = (rb * rb - 400.0 - 16.0).sqrt();
    let across = 20.0 - 18.0 - (r * r - ((4.0 + zs * zs).sqrt() - rho0).powi(2)).sqrt();
    assert!((across - 0.741e-3).abs() < 1e-6, "{across:e}");
    // the nearest of the trace to the edge's end at `z_s`, which level across to it is not
    let nearest = (-10_000..=10_000).map(|k| {
        let up = k as f64 * 1e-8;
        let x = 18.0 + (r * r - ((4.0 + (zs + up).powi(2)).sqrt() - rho0).powi(2)).sqrt();
        (20.0 - x).hypot(up)
    }).fold(f64::INFINITY, f64::min);
    let thin = gcs_core::brep::sliver::slivers(&b, 0.01);
    assert_eq!(thin.len(), 2, "{thin:?}");
    for s in &thin {
        assert!(matches!(s.thin, gcs_core::brep::sliver::Thin::Face(_)) && b.faces()[s.of[0]].surface.kind() == "plane", "{s:?}");
        assert!((s.size - nearest).abs() < 1e-8, "{:e} against {nearest:e}", s.size);
        let at = [20.0 - 0.5 * across, s.at[1].signum() * 2.0, zs - 797.0];
        assert!(gcs_core::space::distance(s.at, at) <= 2e-3, "{:?} against {at:?}", s.at);
    }
}

/// The same vane on a disc whose top is flat (z = 3): each fill a prism of the corner's section
/// along its edge, cut by the planes of the sides beside it, and the side's and the end's reach the
/// corner's upright edge at one height, `3 + r`, so no face is thinner than a micrometre: the disc,
/// the vane over it and four runs, `(1 − π/4) r²` along each edge.
#[test]
fn a_vane_on_a_flat_disc_leaves_no_sliver() {
    let src = Vane::issue(2.0).document();
    let cut = src.find("in std.top").unwrap();
    let flat = format!("unit mm\nuse std\nuse std.solids\nuse std.solids (union)\nuse std.rounds (round)\n\
        in std.front {{\n  o := point\n  fix((0, 0)) o\n  r := point\n  fix((100, 0)) r\n  t := point\n  fix((100, 3)) t\n\
        top := point\n  fix((0, 3)) top\n  section := face(o, r, t, top, -> close)\n}}\n\
        disc := solid(std.solids.Revolution(section, about: std.z))\n{}", &src[cut..]);
    let b = exported(&solved(&flat), "part");
    let r = 2.0;
    close(props::volume(&b), PI * 1e4 * 3.0 + 70.0 * 4.0 * 28.0 + square_run(r) * 2.0 * (70.0 + 4.0));
    assert_eq!(gcs_core::brep::sliver::slivers(&b, 1e-3).len(), 0);
}

/// The vane at every radius of round its crown holds (`vane.sv`'s suggested edit), and past it, where the
/// fill along its far end, 10 from the rim, would hang past the disc (#1915: at 19.5, 6.9 past it), held by
/// the disc's rim (#1931); and, that end drawn in to x = 70, through the radius
/// whose fill along the near end touches the crown at its top, where the disc's axis crosses it
/// (20, the end's distance from that axis), and past it, its strip on the crown over the crown's
/// pole — the sphere's chart collapsing there, the meridian the fill's two stretches are glued on
/// running into the pole and out the other side
/// (`brep::a_cut_through_a_pole_along_the_seams_meridian_parts_the_sphere`) — and, the vane moved
/// out to x = 25, at 21.
#[test]
fn the_vane_filled_at_every_radius_its_crown_holds() {
    let src = include_str!("../../examples/rounds/vane.sv");
    let at = |r: f64| src.replace("r := 2mm", &format!("r := {r}mm"));
    for r in [0.5, 3.9] {
        let v = Vane::issue(r);
        holds(&at(r), v.stock(), v.fills(), 1e-7);
    }
    // (past a little over 11, 10 off the rim, the far end's ball rests on the disc's rim: #1931)
    for r in [11.5, 19.5] {
        let v = Vane::issue(r);
        let far = crate::edge_held::hung(r, v.s, &|y| (1e4 - y * y).sqrt() - v.e[1], &|y, d| crown((v.e[1] + d).hypot(y)),
            &|y| [y, r, v.rim + (r * r - ((v.e[1] + r).hypot(y) - 100.0).powi(2)).sqrt()]);
        holds(&at(r), v.stock(), v.fills() - v.fill_past(-v.e[1], v.s) + far, 1e-6);
    }
    for v in [19.5, 20.0, 20.5].map(|r| Vane { e: [20.0, 70.0], ..Vane::issue(r) }).into_iter()
        .chain([Vane { e: [25.0, 70.0], ..Vane::issue(21.0) }]) {
        holds(&v.document(), v.stock(), v.fills(), 1e-7);
    }
}

/// A vane whose side's plane holds the disc's axis (`y = 0`, from x = −40 to 40), and one standing
/// over the axis, from `y = −1` to 3: each side's fill a ring about the line square to it through
/// the crown's centre, the one on `y = 0` running over the crown's top. On `main` the vane's union
/// with the disc alone was refused, the crown's face "a sphere with a hole in no piece", its pole
/// on the side's meeting with it.
#[test]
fn a_vane_whose_side_runs_through_the_crowns_axis() {
    for v in [Vane { e: [-40.0, 40.0], s: [0.0, 4.0], ..Vane::issue(2.0) },
              Vane { e: [-40.0, 40.0], s: [-1.0, 3.0], ..Vane::issue(2.0) }] {
        holds(&v.document(), v.stock(), v.fills(), 1e-7);
    }
}

/// A crown of R150, and dished crowns — the disc's top a sphere's cap below its centre — of R797
/// and R150: the ball within the sphere, its fills tori all the same.
#[test]
fn a_vane_on_a_small_crown_and_on_dished_ones() {
    let rise = |big: f64| (big * big - 1e4).sqrt();
    for v in [
        Vane { big: 150.0, zc: 3.0 - rise(150.0), top: 60.0, ..Vane::issue(2.0) },
        Vane { big: 797.0, rim: 10.0, zc: 10.0 + rise(797.0), ..Vane::issue(2.0) },
        Vane { big: 150.0, rim: 50.0, zc: 50.0 + rise(150.0), top: 80.0, ..Vane::issue(2.0) },
    ] {
        holds(&v.document(), v.stock(), v.fills(), 1e-7);
    }
}

/// The vane anywhere on the crown: off its centre and skew to every meridian (turned 0.7 about z,
/// 15 to 19 off the line it is turned from), its mirror image, and across the crown's axis.
#[test]
fn a_vane_off_the_axis_skew_and_mirrored() {
    for v in [
        Vane { e: [10.0, 60.0], s: [15.0, 19.0], alpha: 0.7, ..Vane::issue(2.0) },
        Vane { e: [10.0, 60.0], s: [-19.0, -15.0], alpha: -0.7, ..Vane::issue(2.0) },
        Vane { e: [-30.0, 40.0], ..Vane::issue(1.0) },
    ] {
        holds(&v.document(), v.stock(), v.fills(), 1e-7);
    }
}

/// The fixture's vanes: sides arcs concentric with the crown's axis, 55 and 59 from it over ±5°.
/// Each side's fill is a ring about that axis (Pappus over the meridian's section), each end's a
/// torus stretch about the line square to it through the crown's centre, kept between the
/// cylinders; rounded, and chamfered (on `main` the chamfer's crease, a meeting of the sphere and
/// a cylinder fitted, was refused against the cylinder a ring's cap lies on).
#[test]
fn a_vane_whose_sides_are_concentric_with_the_crown() {
    let (centre, radii, angles) = ([0.0, 0.0], [55.0, 59.0], [-5.0, 5.0]);
    let turn = 10f64.to_radians();
    let stock = arc_vane_stock(centre, radii, angles);
    let side = |w: f64, s: f64, round: Option<f64>, d: f64| turn * meridian_fill(w, s, issue_big(), -797.0, true, true, round, d);
    let fills = side(55.0, -1.0, Some(2.0), 0.0) + side(59.0, 1.0, Some(2.0), 0.0)
        + end_ring(centre, radii, -5.0, -1.0, 2.0, None) + end_ring(centre, radii, 5.0, 1.0, 2.0, None);
    holds(&arc_vane(centre, radii, angles, "round(r: 2mm)"), stock, fills, 1e-7);
    let flats = side(55.0, -1.0, None, 2.0) + side(59.0, 1.0, None, 2.0)
        + end_ring(centre, radii, -5.0, -1.0, 0.0, Some(2.0)) + end_ring(centre, radii, 5.0, 1.0, 0.0, Some(2.0));
    holds(&arc_vane(centre, radii, angles, "chamfer(d: 2mm)"), stock, flats, 1e-7);
}

/// Vanes whose sides are arcs about a line 20 off the crown's axis (75 and 79 about (−20, 0)):
/// each side's meeting with the crown no circle, so its ball is rolled along it — refused on
/// `main` as larger than the crown can hold, the side's cylinder coming within the ball's radius
/// of the disc's rim across the disc — and each end's still a torus stretch, the end's plane off
/// the crown's centre.
#[test]
fn a_vane_whose_sides_are_about_another_axis_rolls_its_balls() {
    let (centre, radii, angles) = ([-20.0, 0.0], [75.0, 79.0], [-5.0, 5.0]);
    let r = 2.0;
    let stock = arc_vane_stock(centre, radii, angles);
    // each side's run between its ends' planes, which are half-planes about the sides' axis
    let wedge = [-5f64.to_radians(), 5f64.to_radians()];
    let side = |radius: f64, s: f64| rolled_about(centre, radius, s, [0.0, 0.0, -797.0], issue_big(), r, wedge);
    let rolled = side(75.0, -1.0) + side(79.0, 1.0);
    let rings = end_ring(centre, radii, -5.0, -1.0, r, None) + end_ring(centre, radii, 5.0, 1.0, r, None);
    let b = exported(&solved(&arc_vane(centre, radii, angles, "round(r: 2mm)")), "part");
    let got = props::volume(&b);
    close(got, stock + rolled + rings);
    assert!((got - stock - rolled - rings).abs() <= 1e-6 * (rolled + rings), "{} against {}", got - stock, rolled + rings);
}

/// The vane trimmed by a wedge as the fixture's is: cut by the plane through (40, 40) and
/// (100, −10) in the front plane, which meets the crown near x = 82 at 39.8° off upright. Its fill
/// there is a torus stretch about the line square to the plane through the crown's centre, kept
/// between the vane's sides; each side's is kept between the near end and that plane, which lies
/// along the side's ring's axis: a turn `β − π/2 + asin(d / ρ)`, `d` the plane's distance.
#[test]
fn a_vane_trimmed_by_a_wedge() {
    let r = 2.0;
    let src = crowned("in std.top {\n  a := point\n  b := point\n  d := point\n  e := point\n\
        fix((20, -2)) a\n  fix((90, -2)) b\n  fix((90, 2)) d\n  fix((20, 2)) e\n  vf := face(a, b, d, e, -> close)\n}\n\
        vane := solid(std.solids.Prism(vf, from: 1mm, to: 31mm))\n\
        in std.front {\n  w0 := point\n  w1 := point\n  w2 := point\n  fix((40, 40)) w0\n  fix((100, 40)) w1\n\
        fix((100, -10)) w2\n  wf := face(w0, w1, w2, -> close)\n}\n\
        wedge := solid(std.solids.Prism(wf, from: -10mm, to: 10mm))\nblade := solid(vane)\nwedge cut blade\n\
        part := solid(disc)\nblade union part\npart.blade round(r: 2mm) part.disc\n");
    let (big, zc) = (issue_big(), -797.0);
    // the slant `z = p − q x`, its outward normal β from upright toward x, `dist` from the
    // crown's centre
    let (p, q): (f64, f64) = (40.0 + 40.0 * 5.0 / 6.0, 5.0 / 6.0);
    let beta = q.atan();
    let dist = (p - zc) / (1.0 + q * q).sqrt();
    // the vane over the crown: along x in closed form, across it by quadrature
    let stock = disc_volume(big, zc, true) + quad([-2.0, 2.0], &|y| {
        let a2 = big * big - y * y;
        let f = |x: f64| 0.5 * (x * (a2 - x * x).sqrt() + a2 * (x / a2.sqrt()).asin());
        let knee = (p - 31.0) / q;
        // where the slant comes down to the crown: (p − zc − q x)² = a² − x²
        let (pp, qq) = (p - zc, q);
        let (qa, qb, qc) = (1.0 + qq * qq, -2.0 * pp * qq, pp * pp - a2);
        let root = (-qb + (qb * qb - 4.0 * qa * qc).sqrt()) / (2.0 * qa);
        let root = if root > knee && root < 100.0 { root } else { (-qb - (qb * qb - 4.0 * qa * qc).sqrt()) / (2.0 * qa) };
        (31.0 - zc) * (knee - 20.0) - (f(knee) - f(20.0))
            + (pp * (root - knee) - 0.5 * qq * (root * root - knee * knee)) - (f(root) - f(knee))
    });
    let sides = |c: f64| crown_ball(big, true, c, r, &|_| (0.0, 20.0), &|_| (beta - PI / 2.0, dist));
    let fills = 2.0 * sides(-2.0) + crown_ball(big, true, 20.0, r, &|_| (0.0, -2.0), &|_| (0.0, 2.0))
        + crown_ball(big, true, -dist, r, &|_| (0.0, -2.0), &|_| (0.0, 2.0));
    holds(&src, stock, fills, 1e-7);
}

/// A round boss on the crown: on its axis, a ring about it (Pappus); off it, 50 out, its foot no
/// circle, the ball rolled round it (the quadrature, #85).
#[test]
fn a_boss_on_the_crown_on_its_axis_and_off_it() {
    let (big, zc, r) = (issue_big(), -797.0, 2.0);
    let boss = |x: f64, radius: f64| crowned(&format!("in std.top {{\n  k := point\n  fix(({x}, 0)) k\n\
        rim := circle(center: k) hint(r: {radius})\n  radius({radius}mm) rim\n}}\n\
        boss := solid(std.solids.Prism(face(rim), from: 1mm, to: 30mm))\npart := solid(disc)\n\
        boss union part\npart.boss round(r: 2mm) part.disc\n"));
    let disc = disc_volume(big, zc, true);
    let over = |at: [f64; 2], radius: f64| over_disc(at, radius, &|p| 30.0 - crown(p[0].hypot(p[1])));
    holds(&boss(0.0, 10.0), disc + over([0.0, 0.0], 10.0),
        2.0 * PI * meridian_fill(10.0, 1.0, big, zc, true, true, Some(r), 0.0), 1e-9);
    let rolled = rolled_round([50.0, 0.0], 8.0, 1.0, [0.0, 0.0, zc], big, true, r);
    holds(&boss(50.0, 8.0), disc + over([50.0, 0.0], 8.0), rolled, 1e-6);
}

/// A pocket 40 in radius sunk into the crown, its floor a dish of R300 whose lowest point is at
/// z = 4, and a boss standing on the floor (the pocket named before the boss stands in it), filled
/// into it: on the floor's axis a ring, off it a rolled ball, within the floor's sphere.
#[test]
fn a_boss_on_a_spherical_pocket_floor() {
    let (big, zc, r) = (issue_big(), -797.0, 2.0);
    let pocket = |x: f64, radius: f64| {
        let rim = 304.0 - (300f64.powi(2) - 1600.0).sqrt();
        crowned(&format!("in std.front {{\n  p0 := point\n  fix((0, 4)) p0\n  p1 := point\n  fix((0, 20)) p1\n\
            p2 := point\n  fix((40, 20)) p2\n  p3 := point\n  fix((40, {rim:.12})) p3\n  pc := point\n  fix((0, 304)) pc\n\
            floor := arc(center: pc, start: p0, end: p3)\n  axis0 := line(p1, p0)\n  lid := line(p2, p1)\n\
            wall := line(p3, p2)\n  hollow := face(floor, wall, lid, axis0)\n}}\n\
            pocket := solid(std.solids.Revolution(hollow, about: std.z))\n\
            in std.top {{\n  k := point\n  fix(({x}, 0)) k\n  rim := circle(center: k) hint(r: {radius})\n\
            radius({radius}mm) rim\n}}\nboss := solid(std.solids.Prism(face(rim), from: 1mm, to: 30mm))\n\
            dished := solid(disc)\npocket cut dished\npart := solid(dished)\nboss union part\n\
            part.boss round(r: 2mm) part.dished\n"))
    };
    let floor = |rho: f64| 304.0 - (90_000.0 - rho * rho).sqrt();
    // the disc less the pocket under its crown, `∫ 2πρ (crown − floor)` within 40
    let dished = disc_volume(big, zc, true) - 2.0 * PI * (zc * 800.0 + (big.powi(3) - (big * big - 1600.0).powf(1.5)) / 3.0
        - 304.0 * 800.0 + (27e6 - (90_000f64 - 1600.0).powf(1.5)) / 3.0);
    let over = |at: [f64; 2], radius: f64| over_disc(at, radius, &|p| 30.0 - floor(p[0].hypot(p[1])));
    holds(&pocket(0.0, 8.0), dished + over([0.0, 0.0], 8.0),
        2.0 * PI * meridian_fill(8.0, 1.0, 300.0, 304.0, false, false, Some(r), 0.0), 1e-9);
    let rolled = rolled_round([20.0, 0.0], 6.0, 1.0, [0.0, 0.0, 304.0], 300.0, false, r);
    holds(&pocket(20.0, 6.0), dished + over([20.0, 0.0], 6.0), rolled, 1e-6);
}

/// The base a toe stands on: the issue's crown, or a flat disc at z = 3.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Base { Crown, Flat }

/// The vane's sides: planes `y = ±2`, or cylinders of 298 and 302 about (90, −300) upright.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Sides { Flat, Arc }

/// A vane from x = 20 to 90 standing on `base`, its toe at x = 90 cut by a slope falling 5/6 in x
/// that passes `h` over the base at (90, 0): the toe's upright end face `h` tall there (fixture
/// 147's vane, #994) — on the crown `h` at the middle and 2.5 µm more at its sides, where the crown
/// falls away. Its foot rounded `r` all round, or (`side`) along its first side alone.
fn toe_document(base: Base, sides: Sides, h: f64, r: f64, side: bool) -> String {
    let z0 = match base { Base::Crown => crown(90.0), Base::Flat => 3.0 };
    let zt = z0 + h;
    let q = 5.0 / 6.0;
    let head = match base {
        Base::Crown => disc(issue_big(), -797.0, 3.0),
        Base::Flat => "unit mm\nuse std\nuse std.solids\nuse std.solids (union, cut)\nuse std.rounds (round, chamfer)\n\
            in std.front {\n  o := point\n  fix((0, 0)) o\n  r := point\n  fix((100, 0)) r\n  t := point\n  fix((100, 3)) t\n\
            top := point\n  fix((0, 3)) top\n  section := face(o, r, t, top, -> close)\n}\n\
            disc := solid(std.solids.Revolution(section, about: std.z))\n".to_string(),
    };
    let p = |name: &str, (x, y): (f64, f64)| format!("  {name} := point\n  fix(({x:.12}, {y:.12})) {name}\n");
    let vane = match sides {
        Sides::Flat => format!("in std.top {{\n{}{}{}{}  vf := face(a, b, d, e, -> close)\n}}\n",
            p("a", (20.0, -2.0)), p("b", (90.0, -2.0)), p("d", (90.0, 2.0)), p("e", (20.0, 2.0))),
        Sides::Arc => {
            let on = |rad: f64, x: f64| (x, -300.0 + (rad * rad - (x - 90.0).powi(2)).sqrt());
            format!("in std.top {{\n  k := point\n  fix((90, -300)) k\n{}{}{}{}  inner := arc(center: k, start: i1, end: i0)\n\
                outer := arc(center: k, start: q1, end: q0)\n  s0 := line(i0, q0)\n  s1 := line(i1, q1)\n\
                vf := face(inner, s0, outer, s1)\n}}\n",
                p("i0", on(298.0, 20.0)), p("i1", on(298.0, 90.0)), p("q0", on(302.0, 20.0)), p("q1", on(302.0, 90.0)))
        }
    };
    format!("{head}{vane}vane := solid(std.solids.Prism(vf, from: 1mm, to: 31mm))\n\
        in std.front {{\n{}{}{}  wf := face(w0, w1, w2, -> close)\n}}\n\
        wedge := solid(std.solids.Prism(wf, from: -10mm, to: 10mm))\nblade := solid(vane)\nwedge cut blade\n\
        part := solid(disc)\nblade union part\npart.blade{} round(r: {r}mm) part.disc\n",
        p("w0", (40.0, zt + 50.0 * q)), p("w1", (100.0, zt + 50.0 * q)), p("w2", (100.0, zt - 10.0 * q)),
        match (side, sides) { (false, _) => "", (true, Sides::Flat) => ".vane.close0", (true, Sides::Arc) => ".vane.inner" })
}

/// The volume of `toe_document`'s vane on the flat disc, flat sided, its first side's foot alone
/// rounded `r`: the disc, the vane under its slope `H(x) = h + 5/6 (90 − x)` over the disc (28
/// tall where the slope is over its top), and the run along the side, carried between the planes
/// of its heel and its toe (the faces at its vertices: `BodyFaces::end_faces` reads no face beyond
/// a carried run's end face up that face), the corner's section `(1 − π/4) r²` along its 70.
fn toe_side_volume(h: f64, r: f64) -> f64 {
    let q = 5.0 / 6.0;
    let rise = |x: f64| h + q * (90.0 - x);
    let at = |t: f64| 90.0 - (t - h) / q;
    PI * 1e4 * 3.0 + 4.0 * 28.0 * (at(28.0) - 20.0) + quad([at(28.0), 90.0], &|x| 4.0 * rise(x))
        + square_run(r) * 70.0
}

/// **A vane's side rounded where a slope left a sliver at its toe runs out past it** (#994,
/// fixture 147): the toe's upright face, from 1e-4 to 1 tall, is shorter than the section. A ball
/// rolled along the side — on the crown — was refused as larger than the vane's side can hold, the
/// slope's edge with the side entering its band past an end that read the toe's face alone: the
/// slope beyond the toe's face faces on past the run's end, so it cuts the rolled run off too
/// (`brep::fillet::end_at`, and the field's `BodyFaces::end_faces` alike), and an arc side's on the
/// crown was built so; but that is a flat's end and no ball's, which the slope's edge holds (#1931). A run carried — a flat side's, on the disc or the crown, and an arc side's on the
/// disc — is kept within its ends' planes alone, and stood 2 high above the slope as that comes down
/// to the base, 2.4 to 2.8 mm² of its back in the air (#1915).  The slope's edge holds the ball until it is past
/// the toe (#1931: a toe of half the ball) or, lower, until it comes to rest on the slope, and it goes on over
/// that (#1969); where the toe stands as tall as the ball touches it, the closed form's.
#[test]
fn a_vanes_side_rounded_runs_out_past_a_sliver_at_its_toe() {
    // what the balls leave under the slope's edge: along the flat side over each `x`, each ball's centre
    // `over` above that edge (#1931); along the arc side, integrated apart (numpy, columns upright), 60.52201
    let along = |base: Base, sides: Sides, h: f64, of: &str| {
        let [all, sharp] = [true, false].map(|round| {
            let was = if sides == Sides::Flat { "close0" } else { "inner" };
            let word = format!("part.blade.vane.{of} round(r: 2mm) part.disc\n");
            let doc = toe_document(base, sides, h, 2.0, true).replace(&format!(".vane.{was} round"), &format!(".vane.{of} round"));
            assert!(doc.contains(&word));
            props::volume(&exported(&solved(&if round { doc } else { doc.replace(&word, "") }), "part"))
        });
        all - sharp
    };
    let side = |base: Base, sides: Sides, h: f64| along(base, sides, h, if sides == Sides::Flat { "close0" } else { "inner" });
    let over = |x: f64| (2.0 - (1.0 + 5.0 / 6.0 * (90.0 - x))) / (5f64 / 6.0).hypot(1.0);
    let tall = [20.0, 84.0];
    let want = square_run(2.0) * (tall[1] - tall[0]) + crate::edge_held::held_under(2.0, &|x| (4.0 - over(x).max(0.0).powi(2)).sqrt(), [tall[1], 90.0]);
    let got = side(Base::Flat, Sides::Flat, 1.0);
    assert!((got - want).abs() < 5e-5, "{got}, {want} by its balls");
    let got = side(Base::Flat, Sides::Arc, 1.0);
    assert!((got - 60.52201).abs() < 1e-4, "{got}");
    for h in [2.0, 3.0] {
        let b = exported(&solved(&toe_document(Base::Flat, Sides::Flat, h, 2.0, true)), "part");
        close(props::volume(&b), toe_side_volume(h, 2.0));
    }
    // an arc side on the crown: what the balls leave, integrated apart as above; and of a toe a twentieth
    // of the ball tall or less, where the ball comes off the slope's edge at the toe and a fill cut off
    // along the slope's own plane was built, half a cubic millimetre over that
    for (h, want) in [(0.5, 58.37563), (1.0, 58.70093)] {
        let got = side(Base::Crown, Sides::Arc, h);
        assert!((got - want).abs() < 1e-4, "{h}: {got}");
    }
    // and under a toe where the ball comes off the slope's edge short of the toe and goes on over the slope (#1969)
    for (base, sides, h, want) in [(Base::Crown, Sides::Arc, 0.1, 57.99175), (Base::Crown, Sides::Arc, 1e-2, 57.89352), (Base::Crown, Sides::Arc, 1e-4, 57.88252),
        (Base::Crown, Sides::Flat, 0.5, 59.15784), (Base::Flat, Sides::Arc, 0.5, 60.25960), (Base::Flat, Sides::Flat, 0.5, 59.69019),
        (Base::Crown, Sides::Flat, 0.1, 58.77258), (Base::Crown, Sides::Flat, 1e-2, 58.67398), (Base::Crown, Sides::Flat, 1e-4, 58.66294),
        (Base::Flat, Sides::Arc, 0.1, 59.94150), (Base::Flat, Sides::Arc, 1e-2, 59.85927), (Base::Flat, Sides::Arc, 1e-4, 59.85003),
        (Base::Flat, Sides::Flat, 0.1, 59.37155), (Base::Flat, Sides::Flat, 1e-2, 59.28913), (Base::Flat, Sides::Flat, 1e-4, 59.27990)] {
        let got = side(base, sides, h);
        assert!((got - want).abs() < 2e-4, "{base:?} {sides:?} {h}: {got}, {want} by its balls");
    }
    // (and the vane's other side, which the ball comes round the outside of)
    for (base, h, want) in [(Base::Flat, 0.1, 59.91996), (Base::Flat, 1e-2, 59.83745), (Base::Flat, 1e-4, 59.82819),
        (Base::Crown, 0.1, 60.67299), (Base::Crown, 1e-2, 60.57415), (Base::Crown, 1e-4, 60.56308)] {
        let got = along(base, Sides::Arc, h, "outer");
        assert!((got - want).abs() < 2e-4, "{base:?} {h}: {got}, {want} by its balls");
    }
}

/// **A sliver at a vane's toe is named as the face too short for the ball** (#994, fixture 147):
/// the vane's foot rounded all round, the toe's face `h` tall — from 1e-4, far above the kernel's
/// reach, to a quarter of the ball — cannot hold the ball rolled along its foot, which touches it 2 up: the
/// ball would roll on across its edge onto the slope (rung 3). Refused by that face, how far it
/// reaches, the slope it ends at and how far off the ball touches it (`piece::held`), where it was
/// refused as larger than the vane's *side* could hold (rolled), or built as pieces touching one
/// another along a line in the air past the toe (carried).  The toe a quarter of the ball tall, the ball rolled
/// along it rests on the slope's edge, and the fill is built: the sides' balls stay on theirs past the run's
/// ends (#1931: on the arc sides, on the crown, what the four runs' balls leave, integrated apart, numpy, over columns
/// upright from the crown, 123.93284) or go on over the slope (#1969: a run each of the two sides, the toe and the
/// heel; on the flat disc with flat sides 2 · 59.69019 by the sides' balls, 4 · 0.208126 and 4 · 0.858407).
#[test]
fn a_sliver_at_a_vanes_toe_is_named_as_the_face_too_short_for_the_ball() {
    for base in [Base::Flat, Base::Crown] {
        for sides in [Sides::Flat, Sides::Arc] {
            for h in [1e-4, 1e-2, 0.5] {
                let doc = toe_document(base, sides, h, 2.0, false);
                if h == 0.5 {
                    let want = match (base, sides) { (Base::Crown, Sides::Arc) => 123.93284, (Base::Crown, Sides::Flat) => 122.70889,
                        (Base::Flat, Sides::Arc) => 124.86366, (Base::Flat, Sides::Flat) => 123.64651 };
                    let sharp = doc.replace("part.blade round(r: 2mm) part.disc\n", "");
                    let got = props::volume(&exported(&solved(&doc), "part")) - props::volume(&exported(&solved(&sharp), "part"));
                    assert!((got - want).abs() < 2e-4, "{base:?} {sides:?}: {got}");
                    continue;
                }
                let why = refused(&solved(&doc), "part");
                // (the sides the slope comes down are built, the ball gone on over it (#1969): along the toe's own foot
                // it stands over the slope from end to end, and no edge holds it)
                let toe = match sides { Sides::Flat => "close1", _ => "s1" };
                for said in [format!("its ball, of radius 2mm, is larger than `blade.vane.{toe}` can hold"),
                    format!("`blade.vane.{toe}` ends at its edge with `blade.wedge.close2`"),
                    "short of where the ball touches it".to_string()] {
                    assert!(why.contains(&said), "{base:?} {sides:?} {h}: {why}");
                }
                if base == Base::Flat {
                    assert!(why.contains(&format!("with `blade.wedge.close2` {h}mm off `disc.close2`")), "{h}: {why}");
                    assert!(why.contains("2mm off `disc.close2`"), "{h}: {why}");
                }
            }
        }
    }
}

/// **A sliver under the kernel's reach at a vane's toe is no face** (#994): on the flat disc, the
/// slope passing `1e-7` or `1e-6` over the foot at the toe — within the arrangement's reach of the
/// disc's top — leaves no upright face there: the cut's slope comes down onto the foot, the vane's
/// foot rounded all round builds with the faces of the slope meeting the disc, and as it does with
/// the slope through the foot itself.
#[test]
fn a_sliver_under_the_reach_at_a_vanes_toe_is_no_face() {
    for sides in [Sides::Flat, Sides::Arc] {
        let flush = exported(&solved(&toe_document(Base::Flat, sides, 0.0, 2.0, false)), "part");
        for h in [1e-7, 1e-6] {
            let b = exported(&solved(&toe_document(Base::Flat, sides, h, 2.0, false)), "part");
            assert_eq!(b.faces().len(), flush.faces().len(), "{sides:?} {h}");
            assert!((props::volume(&b) - props::volume(&flush)).abs() <= 1e-3, "{sides:?} {h}");
        }
    }
}
