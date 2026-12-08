//! A block with a blind bore, grown (brep-bench's offset/blind-bored-block-grown, stated over
//! its seven numbers): drawn at the numbers its secret draws and probes found refused or wrong,
//! each a hair off one of the case's three boundaries (the rim's torus closing on the axis, the
//! floor grown level with the top, the floor's grown plane through the spindle's dimple) or a bore
//! too small or too shallow for its growth, and held to the case's closed forms.  Each boundary's
//! draw is stated by its boundary, the nudged number its value there times `1 ± ε`, since a draw
//! printed to nine figures has lost a nudge of 1e-9.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,prism};
use cad_kernel::geom::tolerance;
use cad_kernel::offset::{grown,Join};
use cad_kernel::props::volume;
use cad_kernel::rounds::rounded;
use cad_kernel::topo::Brep;
use std::f64::consts::PI;
use crate::brep::{block,total_area};

/// The case's numbers: the block `l × w × h` rounded to `s`, its bore `dia` across and `depth`
/// deep, grown by `g`.
#[derive(Clone,Copy,Debug)]
struct Bored { l: f64,w: f64,h: f64,s: f64,dia: f64,depth: f64,g: f64 }

impl Bored {
    /// The bored block, built as the runner builds it: the block, rounded where `s` is not 0, cut
    /// by a drill from the floor on past the top.
    fn solid(&self) -> Brep {
        let mut b = block([-self.l/2.,-self.w/2.,0.],[self.l/2.,self.w/2.,self.h]);
        if self.s > 0. {
            let edges: Vec<usize> = (0..b.edges().len()).collect();
            b = rounded(&b,&edges,self.s,tolerance(b.size())).unwrap();
        }
        let floor = self.h-self.depth;
        let bit = disc([0.,0.,floor],[0.,0.,1.],self.dia/2.);
        let drill = prism(&bit,0.,self.depth+self.h).unwrap();
        combined(&b,&drill,Op::Cut,0.).unwrap()
    }

    /// The case's closed forms: the volume and the area of the block grown.
    fn measures(&self) -> (f64,f64) {
        let Bored {l,w,h,s,dia,depth,g} = *self;
        let (r,a,b,c,rr) = (dia/2.,l-2.*s,w-2.*s,h-2.*s,s+g);
        let u = r.min((g*g-(g-depth).max(0.).powi(2)).sqrt());
        let rho = r-u;
        let q = (g*g-u*u).max(0.).sqrt();
        let phi = (u/g).min(1.).asin();
        let v0 = a*b*c+2.*rr*(a*b+b*c+c*a)+PI*rr*rr*(a+b+c)+4.*PI*rr.powi(3)/3.;
        let a0 = 2.*(a*b+b*c+c*a)+2.*PI*rr*(a+b+c)+4.*PI*rr*rr;
        let v = v0-PI*rho*rho*depth
            -2.*PI*(g*(r*u-u*u/2.)-r*(u*q+g*g*phi)/2.-(q.powi(3)-g.powi(3))/3.);
        let area = a0-PI*r*r+PI*rho*rho+2.*PI*g*(r*phi-g*(1.-phi.cos()))
            +2.*PI*(r-g).max(0.)*(depth-g).max(0.);
        (v,area)
    }

    /// Grown, its volume and area held to the closed forms to 1e-8: the grading's 1e-6, with room.
    fn holds(&self,what: &str) {
        let got = grown(&self.solid(),self.g,Join::Round)
            .unwrap_or_else(|e| panic!("{what} ({self:?}): {e}"));
        let (v,a) = self.measures();
        let (gv,ga) = (volume(&got),total_area(&got));
        assert!((gv-v).abs() <= 1e-8*v,"{what} ({self:?}): its volume {gv} against {v} ({:e})",
            (gv-v)/v);
        assert!((ga-a).abs() <= 1e-8*a,"{what} ({self:?}): its area {ga} against {a} ({:e})",
            (ga-a)/a);
    }
}

/// The growth a hair either side of the bore's radius: the rim's torus a horn, its eye shut or
/// all but (a torus's minor radius over its major by 7e-11 was written as the torus it is, which a
/// reader of the file takes as a spindle; the bore's wall swept to the axis crossed it).
#[test]
fn a_bore_grown_by_about_its_radius_is_measured_either_side_of_the_horn() {
    let horn = |b: Bored,e: f64| Bored {g:b.dia/2.*(1.+e),..b};
    let filleted = Bored {l:6.90112382,w:57.9059032,h:10.3156567,s:1.17028498,
        dia:4.11386343,depth:6.59273399,g:0.};
    horn(filleted,2.4e-9).holds("a filleted block, the torus's eye a hair open");
    let deep = Bored {l:30.8051779,w:8.46872861,h:24.2237403,s:0.,
        dia:7.64539819,depth:10.1678669,g:0.};
    horn(deep,-1.3e-9).holds("a deep bore, the torus a hair past a horn");
    let tall = Bored {l:13.1547562,w:20.6552572,h:25.3184887,s:0.,
        dia:6.91081127,depth:5.7036677,g:0.};
    horn(tall,1.4e-9).holds("the bore's wall swept to within a hair of the axis");
    let shallow = Bored {l:17.6974119,w:71.4129477,h:4.74789362,s:0.,
        dia:4.22600887,depth:0.341586149,g:0.};
    horn(shallow,1.2e-8).holds("a shallow bore, its wall swept a hair past the axis");
    let small = Bored {l:8.15338207,w:11.308241,h:5.29829715,s:1.8287402,
        dia:1.3312747,depth:0.552731039,g:0.};
    horn(small,0.).holds("a small filleted block grown by its bore's radius");
    horn(small,2.6e-8).holds("a small filleted block, its bore's wall swept past the axis");
    let public = Bored {l:20.,w:20.,h:10.,s:0.,dia:6.,depth:8.,g:0.};
    horn(public,-1e-6).holds("the public block, the growth a millionth under the horn");
}

/// The depth a hair either side of the growth: the floor grown to a hair under or over the top,
/// its plane within a micrometre of where the bore's wall meets its rim's torus.
#[test]
fn a_bore_grown_level_with_its_top_is_measured_either_side() {
    let level = |b: Bored,e: f64| Bored {depth:b.g*(1.+e),..b};
    let wide = Bored {l:42.4648903,w:14.5658107,h:9.66585453,s:0.,
        dia:11.193898,depth:0.,g:2.7984745};
    level(wide,5.7e-8).holds("the floor grown a hair under the top");
    level(wide,-6e-8).holds("the floor grown a hair over the top");
    let broad = Bored {l:53.4411789,w:35.0645509,h:20.0966791,s:0.,
        dia:7.94042009,depth:0.,g:1.98510502};
    level(broad,3.1e-6).holds("the floor grown three micrometres under the top");
    let public = Bored {l:20.,w:20.,h:10.,s:0.,dia:6.,depth:0.,g:1.5};
    level(public,1e-6).holds("the public block, the depth a millionth over its growth");
}

/// The depth a hair either side of where the floor's grown plane passes through the spindle
/// torus's dimple: a circle of the torus's meeting with the plane a few tolerances across, or the
/// torus's far sheet, past the axis, all but touching the wall's sweep where it crosses the axis.
#[test]
fn a_bore_grown_past_its_radius_is_measured_by_its_dimple() {
    let cusp = |b: Bored,e: f64| {
        let r = b.dia/2.;
        Bored {depth:(b.g-(b.g*b.g-r*r).sqrt())*(1.+e),..b}
    };
    let rounded = Bored {l:68.3630243,w:55.3274544,h:16.9814337,s:8.05025804,
        dia:4.24512615,depth:0.,g:2.8300841};
    cusp(rounded,-2.3e-7).holds("the floor's grown plane a hair under the dimple");
    let small = Bored {l:6.84065945,w:30.0127489,h:36.091519,s:2.05318941,
        dia:0.0637609059,depth:0.,g:0.0425072706};
    cusp(small,-8.6e-6).holds("a small bore, the plane a hair under its dimple");
    let narrow = Bored {l:6.01447957,w:19.4356263,h:12.4484367,s:0.,
        dia:4.6281601,depth:0.,g:4.6281601*2./3.};
    cusp(narrow,2e-8).holds("a narrow block, the plane a hair over its dimple");
    let long = Bored {l:77.6734661,w:14.144559,h:10.6999752,s:0.,
        dia:12.9708726,depth:0.,g:12.9708726*2./3.};
    cusp(long,-3e-6).holds("a long block, the plane three micrometres under its dimple");
    Bored {l:9.9346524,w:42.3698941,h:7.57587017,s:0.,dia:8.59595665,depth:0.00816936681,
        g:8.75953855}.holds("a shallow bore grown past its radius, its plane far over the dimple");
}

/// A bore too small or too shallow for its growth: a hole seven hundred tolerances across grown far
/// past its radius (its rim's cut read beside its wall's seam, out of the face, and the drilling
/// refused), a needle hole four micrometres across grown by an eighth of its radius, and a bore a
/// quarter of a micrometre deep grown by two millimetres, whose wall's sweep lies within the
/// tolerance of its rim's torus all across.
#[test]
fn a_bore_small_or_shallow_beside_its_growth_is_measured() {
    Bored {l:20.,w:20.,h:10.,s:0.,dia:2e-5,depth:8.,g:4.}.holds("a bore 2e-5 across, grown by 4");
    Bored {l:51.8007296,w:5.5895514,h:33.4078906,s:2.61581381,
        dia:0.00420788955,depth:17.8372827,g:0.000253115248}
        .holds("a needle bore grown by an eighth of its radius");
    Bored {l:31.0447611,w:6.33847303,h:2.96241274,s:0.,
        dia:4.34358469,depth:0.000266511712,g:1.95869395}
        .holds("a bore 2.7e-4 deep grown by 2");
}
