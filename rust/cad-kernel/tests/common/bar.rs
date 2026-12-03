//! A bar of polygon section turned or screwed across a ring sector, as the prism sweeps' tests
//! write it: its half-spaces, and what they sweep.
use std::f64::consts::{PI,TAU};
use cad_kernel::util::space::cross;

/// A bar of square section stood on a corner `inner` from the axis, standing ±4 along its length.
fn diamond(inner: f64) -> [[f64;2];4] { [[inner,0.],[inner+1.5,1.5],[inner+3.,0.],[inner+1.5,-1.5]] }

/// The leaning bar of square section stood on its inner corner 10 from the axis (`diamond`),
/// leaning 20° across the turn, standing ±4 either side of the plane through x its section is drawn
/// in and drafted 2° both ways from it, turned or screwed `lead` a turn: its corner's line reaches
/// that plane at the vertex where the corner meets the crease.
pub fn cornered(lead: f64) -> Bar {
    let (s,c) = 20f64.to_radians().sin_cos();
    Bar {origin:[0.;3],across:[1.,0.,0.],along:[0.,c,-s],corners:diamond(10.).to_vec(),names:vec!["lower","upper","outer","under"],
        from:-4.,to:4.,draft:2.,lead}
}

// -- caps and creases (#684 AE, AG) -------------------------------------------------------------

type V = [f64;3];

/// A bar turned across `turned_bar`'s block, or screwed `lead` a turn along its axis where that is
/// not nought: its profile the polygon `corners` (`du`, `dv`) in the plane through `origin` along
/// the unit `across` and `along`, its sides named `names` from each corner to the next, extruded
/// along `across × along` from `from` to `to`, drafted `draft` degrees (both ways from the plane
/// where it runs both ways).
pub struct Bar { pub origin: V,pub across: V,pub along: V,pub corners: Vec<[f64;2]>,
    pub names: Vec<&'static str>,pub from: f64,pub to: f64,pub draft: f64,pub lead: f64 }

impl Bar {
    /// The drawing: the block turned past by the bar over (−140°, 140°) about z, as `turned_bar`, or
    /// screwed over (−280°, 280°): the sheet's columns stand at the roll's ends delayed by each
    /// point's climb to the section, so a screw's roll reaches further. A lead longer than the bar
    /// is high keeps every other turn of it clear of the block.
    pub fn text(&self) -> String {
        let [o,a,b] = [self.origin,self.across,self.along];
        let n = self.corners.len();
        let points: String = self.corners.iter().enumerate().map(|(k,[u,v])| format!("  private c{k} := point\n  \
            c{k} coords(du: {u}mm, dv: {v}mm) holder\n")).collect();
        let lines: String = (0..n).map(|k| format!("  private {} := line(c{k}, c{})\n",self.names[k],(k+1)%n)).collect();
        let (word,drafted) = if self.draft == 0. { ("Prism",String::new()) }
            else { ("Drafted",format!(", draft: {}deg",self.draft)) };
        let (motion,roll) = if self.lead == 0. { ("turns(1)".to_string(),140) } else { (format!("screws({}mm)",self.lead),280) };
        format!("unit mm
use std
use std.solids (cut, common)
use std.place (coords)
use std.motion (turns, screws)

private across := axis
fix(dir == ({}, {}, {})) across
private along := axis
fix(dir == ({}, {}, {})) along
holder := plane(u: across, v: along)
fix(origin == ({}, {}, {})) holder
in holder {{
{points}{lines}}}
construction bar := solid(std.solids.{word}(face({}), from: {}mm, to: {}mm{drafted}))
{BLOCK}
swing := frame
swing {motion} ax
construction groove := solid({{ p | some t in (-{roll}deg, {roll}deg): p in bar at(under: swing) t }})
groove cut part
",a[0],a[1],a[2],b[0],b[1],b[2],o[0],o[1],o[2],self.names.join(", "),self.from,self.to)
    }

    /// The bar as half-spaces `n·p ≤ c` in space: each side's, moved `|h| tan draft` into the
    /// material at `h` along the extrusion (one each way it runs from its plane), and its two caps.
    /// The bar is convex, so it is their intersection.
    fn halves(&self) -> Vec<(V,f64)> {
        let e = cross(self.across,self.along);
        let (o,n) = (self.origin,self.corners.len());
        let area: f64 = (0..n).map(|k| { let ([x0,y0],[x1,y1]) = (self.corners[k],self.corners[(k+1)%n]); x0*y1-x1*y0 }).sum();
        let lift = |x: f64,y: f64,h: f64| -> V { std::array::from_fn(|i| x*self.across[i]+y*self.along[i]+h*e[i]) };
        let dot = |p: V,q: V| p[0]*q[0]+p[1]*q[1]+p[2]*q[2];
        let tan = self.draft.to_radians().tan();
        let mut out = Vec::new();
        for k in 0..n {
            let ([x0,y0],[x1,y1]) = (self.corners[k],self.corners[(k+1)%n]);
            // outward in the profile's plane, for either way round
            let (mut nx,mut ny) = (y1-y0,x0-x1);
            if area < 0. { (nx,ny) = (-nx,-ny); }
            let l = nx.hypot(ny);
            let (nx,ny) = (nx/l,ny/l);
            let c = nx*x0+ny*y0;
            // `nx du + ny dv ± h tan ≤ c`, each way from the plane the draft parts at
            // (one way along the extrusion, or both, as the bar runs from its plane)
            let signs: Vec<f64> = if self.draft == 0. { vec![0.] }
                else { [(self.to > 0.,1.),(self.from < 0.,-1.)].iter().filter(|w| w.0).map(|w| w.1).collect() };
            for sign in signs {
                let normal = lift(nx,ny,sign*tan);
                out.push((normal,c+dot(normal,o)));
            }
        }
        out.push((e.map(|x| -x),-self.from-dot(e,o)));
        out.push((e,self.to+dot(e,o)));
        out
    }

    /// What the block loses under the bar's motion, read apart from the code under test: what the
    /// turn removes (`removed`), or the screw (`screwed_removed`).
    pub fn lost(&self) -> f64 { if self.lead == 0. { self.removed() } else { self.screwed_removed() } }

    /// What the turn removes from the block, read apart from the code under test: the block's
    /// points at radius r and height z within its 60° are removed where some point of the bar
    /// stands at r and z, since the turn carries the bar right across them. The bar's points at
    /// height z are a convex polygon (`halves` cut at z, a square clipped by each), so those at z
    /// stand from its least distance from the axis to its greatest, and the block loses
    /// `π/3 ∫ (r₁² − r₀²)/2 dz` over that span within the ring's, by Simpson's rule on 20 000 steps.
    pub fn removed(&self) -> f64 {
        PI/3.*crate::brep::simpson(-1.,1.,20_000,|z| self.span(z).map_or(0.,|[r0,r1]| {
            let (r0,r1) = (r0.max(8.),r1.min(12.));
            if r1 > r0 { (r1*r1-r0*r0)/2. } else { 0. }
        }))
    }

    /// What the screw removes from the block, read apart from the code under test. It carries a
    /// bar point at angle θ' and height z' about the axis to θ' + t and z' + kt (k its lead over a
    /// turn), so a block point at angle θ and height z is the bar's at time t where the bar has a
    /// point at its radius r at θ − t and z − kt: where `z − kθ`, which the screw keeps, is one of
    /// the bar's points' at r (the roll carries the bar right across the block, and a lead's climb
    /// carries it clear of the block's heights on the turns before and after). Those are the
    /// span from the least to the greatest of `z' − kθ'` over the bar's points at r, each angle's
    /// heights where the bar meets the line up through r and θ' (`halves` cut along it), read at
    /// 2001 angles and refined about the best by four grids of 64 each. The block at r and θ loses
    /// that span raised kθ within its heights, a length linear in θ between where its ends cross
    /// the block's, summed exactly over its 60°, and the radii by Simpson's rule on 4000 steps.
    fn screwed_removed(&self) -> f64 {
        let halves = self.halves();
        let k = self.lead/TAU;
        // the heights at which the bar meets the line up through radius r at angle a
        let heights = |r: f64,a: f64| -> Option<[f64;2]> {
            let (x,y) = (r*a.cos(),r*a.sin());
            let [mut lo,mut hi] = [f64::NEG_INFINITY,f64::INFINITY];
            for &(n,c) in &halves {
                let c = c-n[0]*x-n[1]*y;
                if n[2] > 0. { hi = hi.min(c/n[2]) } else if n[2] < 0. { lo = lo.max(c/n[2]) } else if c < 0. { return None }
            }
            (lo <= hi).then_some([lo,hi])
        };
        // the greatest of `f` over the angles, read on a grid and refined about the best
        let greatest = |f: &dyn Fn(f64) -> f64| -> f64 {
            let mut step = 0.6/1000.;
            let better = |b: (f64,f64),a: f64| { let v = f(a); if v > b.0 { (v,a) } else { b } };
            let mut best = (-1000..=1000).map(|i| i as f64*step).fold((f64::NEG_INFINITY,0.),better);
            for _ in 0..4 {
                let at = best.1;
                let fine = step/32.;
                best = (-32..=32).map(|i| at+i as f64*fine).fold(best,better);
                step = fine;
            }
            best.0
        };
        let span = |r: f64| -> Option<[f64;2]> {
            let top = greatest(&|a| heights(r,a).map_or(f64::NEG_INFINITY,|h| h[1]-k*a));
            let bottom = -greatest(&|a| heights(r,a).map_or(f64::NEG_INFINITY,|h| k*a-h[0]));
            top.is_finite().then_some([bottom,top])
        };
        // the length of [−1, 1] the span raised kθ covers, summed over θ in [0, π/3]: linear in θ
        // between where the span's ends cross ±1
        let across = |[lo,hi]: [f64;2]| -> f64 {
            let covered = |a: f64| ((hi+k*a).min(1.)-(lo+k*a).max(-1.)).max(0.);
            let mut breaks = vec![0.,PI/3.];
            if k != 0. { for e in [lo,hi] { for b in [-1.,1.] { let a = (b-e)/k; if a > 0. && a < PI/3. { breaks.push(a) } } } }
            breaks.sort_by(f64::total_cmp);
            breaks.windows(2).map(|w| 0.5*(covered(w[0])+covered(w[1]))*(w[1]-w[0])).sum()
        };
        crate::brep::simpson(8.,12.,4000,|r| r*span(r).map_or(0.,across))
    }

    /// The least and greatest distances from the axis of the bar's points at height `z`.
    fn span(&self,z: f64) -> Option<[f64;2]> {
        let halves = self.halves();
        let span = |z: f64| -> Option<[f64;2]> {
            let mut polygon: Vec<[f64;2]> = vec![[-50.,-50.],[50.,-50.],[50.,50.],[-50.,50.]];
            for &(n,c) in &halves {
                let c = c-n[2]*z;
                let side = |p: [f64;2]| n[0]*p[0]+n[1]*p[1]-c;
                let mut kept = Vec::new();
                for k in 0..polygon.len() {
                    let (p,q) = (polygon[k],polygon[(k+1)%polygon.len()]);
                    let (sp,sq) = (side(p),side(q));
                    if sp <= 0. { kept.push(p); }
                    if sp*sq < 0. { let t = sp/(sp-sq); kept.push([p[0]+t*(q[0]-p[0]),p[1]+t*(q[1]-p[1])]); }
                }
                polygon = kept;
                if polygon.len() < 3 { return None }
            }
            let far = polygon.iter().map(|p| p[0].hypot(p[1])).fold(0_f64,f64::max);
            let m = polygon.len();
            let inside = (0..m).all(|k| { let (p,q) = (polygon[k],polygon[(k+1)%m]); (q[0]-p[0])*(-p[1])-(q[1]-p[1])*(-p[0]) >= 0. })
                || (0..m).all(|k| { let (p,q) = (polygon[k],polygon[(k+1)%m]); (q[0]-p[0])*(-p[1])-(q[1]-p[1])*(-p[0]) <= 0. });
            let near = if inside { 0. } else { (0..m).map(|k| {
                let (p,q) = (polygon[k],polygon[(k+1)%m]);
                let d = [q[0]-p[0],q[1]-p[1]];
                let t = (-(p[0]*d[0]+p[1]*d[1])/(d[0]*d[0]+d[1]*d[1])).clamp(0.,1.);
                (p[0]+t*d[0]).hypot(p[1]+t*d[1])
            }).fold(f64::INFINITY,f64::min) };
            Some([near,far])
        };
        span(z)
    }
}

/// `turned_bar`'s block, the ring sector it cuts (`turn.sv`'s): radii 8 and 12, heights ±1, 60° round.
pub const BLOCK: &str = "in std.front {
  construction centerline ax := line(std.origin, hint((0, 1)))
  fix((0, 1)) ax.p2
  private q0 := point
  private q1 := point
  private q2 := point
  private q3 := point
  q0 coords(du: 8mm, dv: -1mm) std.front
  q1 coords(du: 12mm, dv: -1mm) std.front
  q2 coords(du: 12mm, dv: 1mm) std.front
  q3 coords(du: 8mm, dv: 1mm) std.front
  private wall_in := line(q3, q0)
  private underside := line(q0, q1)
  private wall_out := line(q1, q2)
  private topside := line(q2, q3)
}
ring := solid(std.solids.Revolution(face(wall_in, underside, wall_out, topside), about: ax))
in std.top {
  private w0 := point
  private w1 := point
  private w2 := point
  fix((0, 0)) w0
  w1 coords(du: 24mm, dv: 0mm) std.top
  w2 coords(du: 24mm * cos(60deg), dv: 24mm * sin(60deg)) std.top
  private wa := line(w0, w1)
  private wb := line(w1, w2)
  private wc := line(w2, w0)
}
construction wedge := solid(std.solids.Prism(face(wa, wb, wc), from: -2mm, to: 2mm))
wedge common ring
part := solid(ring)";

/// The rectangle `[0, w] × [−h, h]` turned `beta` degrees about the origin of its plane.
fn turned_rectangle(w: f64,h: f64,beta: f64) -> Vec<[f64;2]> {
    let (s,c) = beta.to_radians().sin_cos();
    [[0.,-h],[w,-h],[w,h],[0.,h]].iter().map(|&[u,v]| [c*u-s*v,s*u+c*v]).collect()
}

/// A bar standing up and outward from its flat end, `gamma` degrees from upright, the end facing
/// down toward the axis: drawn in the plane through (10, 0, 0) along `(cos γ, 0, −sin γ)` and y,
/// its profile `turned_rectangle(3, 2, beta)`, and extruded 3 up and out from it. Turned, 20° and
/// 5°, it is `solid_sweeps/flat_end.sv` (`solid_sweeps_examples::the_flat_end_cuts_a_floor`).
pub fn flat_end(gamma: f64,beta: f64) -> Bar {
    let (s,c) = gamma.to_radians().sin_cos();
    Bar {origin:[10.,0.,0.],across:[c,0.,-s],along:[0.,1.,0.],corners:turned_rectangle(3.,2.,beta),
        names:vec!["lower","outer","upper","inner"],from:0.,to:3.,draft:0.,lead:0.}
}
