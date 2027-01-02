//! **A cutter's contact curves under a generating sweep, and the candidate sheet they make** (#721
//! F2c): the numerics of the swept construction (docs/generating-sweeps.md), which a host feeds
//! with sections of its own cutter. A **station** is one section of the cutter by a meridian
//! half-plane, walked by augmented length (position length plus turning across convex corners;
//! the host's own measure of position length, a drafted prism's its profile's); the host samples
//! it, a point and its outward normal at a walk length, and nothing here knows how. What is here: every root of a sampled point's contact equation, a station's contact
//! curve traced through the plane of walk length and time (turning at a fold of the time chart,
//! where the envelope carries on though the walk turns back), and the sheet whose columns are
//! those curves, resampled, with a withheld contact at the centre of every cell (and at the
//! middles of its sides, for a sheet held to a tolerance and refined where its fit misses:
//! `Layout`, `Grid`, `marked`). Positions are native millimetres, `scale` of them a model unit;
//! the contact math runs in model units.
use crate::KernelError;
use super::generating::{Chart,PointContactError};
use crate::util::space::{scale as scaled,distance,lerp,normalised};
use std::{cell::RefCell,collections::BTreeMap,f64::consts::TAU,fmt,sync::{Arc,Mutex}};

type V = [f64;3];

/// Whether points lie inside the blank, a sheet's grid and its contacts, and which a sheet
/// withholds (`sheet`): what is here traces them.
pub use super::sheet::{Grid,Inside,Sheet,UNNAMED,Withheld,marked};
use super::sheet::{AtStage,FIT_DISTANCE,Fitted,Refused,Say,Stage,Tolerance,carry_out,settle};
use super::cutter::{Cutter,Held,Loop};

/// How much farther out of the blank a sheet is laid than it first is, in turn, where its contacts run
/// on past an edge of it in the blank (`traced_sheet`): `sheet_over`'s own steps.
const WIDER: [f64;2] = [1.6,2.56];

/// How far a contact's time may move in one step along a traced contact curve and still be
/// the same root (radians of the motion's parameter).
pub const STEP_TIME: f64 = 1.;
/// How near a whole number of row spacings a sheet's span is taken for one (relative): rounding, as a
/// rigid motion of the cut moves it, and not the walk (`Tracer::columns`).
const WHOLE: f64 = 1e-9;
/// How many times a step along a steep contact curve is halved before the root is taken to end.
pub(crate) const STEEP_DEPTH: u32 = 8;
/// How many pieces the chord across a bridged fold is read in for whether it passes through the
/// blank (`Tracer::trace`).
const BRIDGE_READS: usize = 8;
/// Target node spacing along the profile and along the band, in millimetres of a cut at unit one
/// (`Tracer::unit`). A contact curve is traced on a grid of a quarter row.
pub(crate) const ROW_SPACING: f64 = 0.15;
pub(crate) const COLUMN_SPACING: f64 = 0.5;
/// How many times as finely a band that cannot be traced is stepped out of the blank, in turn.
const BAND_STEPS: [f64;2] = [4.,16.];
/// The length of the faces a cut's walk runs over (`Loop::walked`) at unit one, in millimetres:
/// the configured hypoid pinion's crown tooth's at the mill its balance of profile radii found
/// (11.2527°, before #904), the cut the lengths of this construction were set on, kept as the unit
/// every traced length is scaled by; at the mill its balance finds now it walks 13.702 mm. A cut
/// by a cutter of revolutions has its own walk over this as its unit, so the spacings, the
/// trace's step, how far a curve runs out of the blank, a fan's walk and the gross fit's bars all
/// scale with the cutter, and a pair scaled is traced as the pair is (#904 A3).
pub(crate) const REFERENCE_WALK: f64 = 13.7855;

/// Why a station's contacts could not be read or traced.
#[derive(Clone,Debug)]
pub enum TraceError {
    /// No one contact time here: the contact equation at this sample is degenerate (in contact
    /// at every time, or only grazing), or the sample carries no direction. A traced root ends
    /// here; a scan passes over it.
    Degenerate(String),
    /// A station traced in the blank has no contact of its own there.
    Missed,
    Failed(KernelError),
}

impl fmt::Display for TraceError {
    fn fmt(&self,f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            TraceError::Degenerate(m) => f.write_str(m),
            TraceError::Failed(e) => f.write_str(&e.msg),
            TraceError::Missed => f.write_str("no contact of this station lies in the blank"),
        }
    }
}

impl From<KernelError> for TraceError { fn from(e: KernelError) -> Self { TraceError::Failed(e) } }
impl From<TraceError> for KernelError {
    fn from(e: TraceError) -> KernelError { match e { TraceError::Failed(e) => e,e => KernelError::failed(e.to_string()) } }
}

/// A cutter surface point with its outward normal (native millimetres).
#[derive(Clone,Copy,Debug)]
pub struct Sample { pub position: V,pub normal: V }

/// One root of a cutter point's contact equation: where, the normal there, when, and which.
#[derive(Clone,Copy,Debug)]
pub struct Found { pub position: V,pub normal: V,pub time: f64,pub branch: usize }

/// A point of a traced contact curve: its walk length, its unfolded walk length (the row
/// coordinate, which equals the walk length on a curve without folds), and the contact.
#[derive(Clone,Copy,Debug)]
pub struct Point { pub s: f64,pub tau: f64,pub found: Found }

/// A traced contact curve, its points in order of unfolded walk length, and its anchor's index.
pub struct Traced { pub curve: Vec<Point>,pub anchor: usize }

/// How far a station's contact curve runs: out of the blank by the sheet's margin, or over an
/// interval of unfolded walk length; anchored in the blank, or beside a neighbour's anchor at
/// walk length `s` and time `time` when the station's contacts miss the blank.
#[derive(Clone,Copy)]
pub enum Extent { Blank, Span {lo: f64,hi: f64,beside: Option<(f64,f64)>} }

/// One section of the cutter as the host samples it: its augmented length (the period of its
/// walk), the window of walk length its contacts are anchored in, and its sampler. A walk length
/// names the same place of the cutter's profile at every station — the sheet's rows are laid at
/// walk lengths common to every column — so a host whose sections change between stations walks
/// each piece as long at every one (a prism's chord sectioned across, `cutter::Across`).
pub struct Station<'a> {
    pub length: f64,
    pub window: [f64;2],
    /// Called from several threads at once: a station's columns are traced side by side.
    pub sample: Box<dyn Fn(f64) -> Result<Sample,TraceError>+Send+Sync+'a>,
    /// Where along the walk each of the cutter's faces starts (ascending, within one period), and
    /// the face (a host's tag): which face made a contact at a walk length (#212). Empty where
    /// the host does not say, and the sheet is then one face.
    pub starts: Vec<(f64,u32)>,
}

impl Station<'_> {
    /// `crossings` strictly inside `lo..hi` of unfolded walk length.
    pub(crate) fn crossings_within(&self,curve: &[Point],[lo,hi]: [f64;2]) -> Vec<(f64,u32,u32)> {
        self.crossings(curve).into_iter().filter(|c| c.0 > lo && c.0 < hi).collect()
    }

    /// Where a traced curve passes from one of the cutter's faces to another (`starts`), in order:
    /// at what unfolded walk length, from which face to which. A crossing is counted at the step
    /// it is reached by, so one a curve's point stands on is counted once.
    pub(crate) fn crossings(&self,curve: &[Point]) -> Vec<(f64,u32,u32)> {
        let (starts,period) = (&self.starts,self.length);
        if starts.is_empty() || !(period > 0.) { return Vec::new() }
        let mut out = Vec::new();
        for w in curve.windows(2) {
            let (a,b) = (w[0],w[1]);
            if a.s == b.s { continue }
            let forward = b.s > a.s;
            let mut found: Vec<(f64,usize)> = Vec::new();
            for (k,&(start,_)) in starts.iter().enumerate() {
                let mut m = ((a.s.min(b.s)-start)/period).floor()-1.;
                loop {
                    let p = start+m*period;
                    if p > a.s.max(b.s) { break }
                    let within = if forward { p > a.s && p <= b.s } else { p >= b.s && p < a.s };
                    if within { found.push((p,k)); }
                    m += 1.;
                }
            }
            found.sort_by(|x,y| ((x.0-a.s).abs()).total_cmp(&(y.0-a.s).abs()));
            for (p,k) in found {
                let before = starts[(k+starts.len()-1)%starts.len()].1;
                let (from,to) = if forward { (before,starts[k].1) } else { (starts[k].1,before) };
                out.push((a.tau+(p-a.s)/(b.s-a.s)*(b.tau-a.tau),from,to));
            }
        }
        out
    }

    /// The face at walk length `s`, where the station says.
    fn face_at(&self,s: f64) -> Option<u32> {
        let r = s.rem_euclid(self.length);
        let k = self.starts.partition_point(|&(start,_)| start <= r);
        self.starts.get(if k == 0 { self.starts.len().checked_sub(1)? } else { k-1 }).map(|&(_,f)| f)
    }
}

/// How a host makes the station at an angle: called from several threads at once.
pub(crate) type StationAt<'t,'s> = dyn Fn(f64) -> Result<Station<'s>,TraceError>+Sync+'t;

/// The stations' band as a first coarse pass found it: its station angles, the millimetres one
/// unit of station is worth across it (the profile's mean distance from the axis), for column
/// spacing, and how wide it may grow before the sheet is said not to leave the blank (a turn; a
/// prism's length, where a station is a distance along it).
#[derive(Clone,Copy,Debug)]
pub struct Band { pub stations: [f64;2],pub radius: f64,pub limit: f64 }

/// Where a sheet's rows fall along each column's contact curve, between the same two unfolded
/// walk lengths at its ends. `Walk`: at even unfolded walk lengths, one grid for every column.
/// `Length`: at even lengths in space along each column's own curve. Where the envelope stretches
/// unevenly along the profile (a cutter's round generating a long fillet beside a flank whose
/// contacts crowd) and the stretch begins on different rows in different columns, walk-length rows
/// give the columns chord-length parameters their average cannot follow, and the fitted face pleats
/// between rows; length rows are even in every column. Where a column's curve runs far in space
/// outside the blank, length rows leave its rows in the blank sparse against its neighbours', and
/// walk-length rows are the ones that hold.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Rows { Walk,Length }

/// The rows and the columns of a sheet's resampled columns it keeps (`charted`), each `[first, last]`.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub struct Charted { pub rows: [usize;2],pub columns: [usize;2] }

/// The rows and columns a sheet keeps of its resampled columns, given each column's contact times
/// and whether each contact lies in the blank, column by column and row by row, and which columns'
/// stations reached the blank when traced (those and the columns with a contact in the blank hold
/// it). Outside the columns holding the blank, the columns run while none leaps — its contact time
/// moving by `STEP_TIME` or more between consecutive rows, the same root a turn away or another root
/// — anywhere from the blank's first row to the row past its last: the leap a margin column takes
/// into a far corner's fan falls a row nearer the blank with each column further out, and where it
/// falls on the rows the sheet must keep to leave the blank, the rows stopped in the blank however
/// far its margins grew, as the grid's phase happened to put a row there (#904 A4). That column goes
/// with those beyond it, where one holding none is left at that side. Then every row holding a
/// contact in the blank is kept, and outward from those, rows while no kept column leaps. A sheet
/// with no contact in the blank keeps everything.
/// Whether a column's contact leaps (`STEP_TIME`) from row `r - 1` to row `r`: another root, or the
/// same a turn away. `charted` trims at such a leap and `sheared` leans the rows clear of it.
fn leaps(column: &[f64],r: usize) -> bool { (column[r]-column[r-1]).abs() >= STEP_TIME }

/// Whether column `c` holds the blank: its station reached it, or a contact of it lies in it.
fn holds(reached: &[bool],within: &[Vec<bool>],c: usize) -> bool { reached[c] || within[c].iter().any(|w| *w) }

pub fn charted(times: &[Vec<f64>],within: &[Vec<bool>],reached: &[bool]) -> Charted {
    let (columns,rows) = (times.len(),times.first().map_or(0,Vec::len));
    let every = Charted {rows:[0,rows.saturating_sub(1)],columns:[0,columns.saturating_sub(1)]};
    let held: Vec<usize> = (0..rows).filter(|&r| within.iter().any(|c| c[r])).collect();
    let (Some(&low),Some(&high)) = (held.first(),held.last()) else { return every };
    let holds = |c: usize| holds(reached,within,c);
    let (Some(near),Some(far)) = ((0..columns).find(|&c| holds(c)),(0..columns).rev().find(|&c| holds(c))) else { return every };
    let leaps = |c: usize,r: usize| leaps(&times[c],r);
    let torn = |&c: &usize| (low.max(1)..=(high+1).min(rows-1)).any(|r| leaps(c,r));
    let first_column = match (0..near).rev().find(torn) { Some(c) if c+1 < near => c+1,_ => 0 };
    let last_column = match (far+1..columns).find(torn) { Some(c) if c-1 > far => c-1,_ => columns-1 };
    let leaping = |r: usize| (first_column..=last_column).any(|c| leaps(c,r));
    let first = (1..=low).rev().find(|&r| leaping(r)).unwrap_or(0);
    let last = (high+1..rows).find(|&r| leaping(r)).map_or(rows-1,|r| r-1);
    Charted {rows:[first,last],columns:[first_column,last_column]}
}

/// How many times a sheet's rows are sheared, each from the leaps the rows before it met
/// (`Tracer::columns`).
const SHEARS: usize = 3;
/// How many slopes each side of none a shear is chosen among (`sheared`).
const SLOPES: usize = 200;

/// **How a sheet's rows lean across its stations** (#904): the row coordinate `x` at station
/// angle `a` is the unfolded walk length `x + slope·(a − at)`. `NONE` puts every station's rows at
/// the same walk lengths.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Shear { pub at: f64,pub slope: f64 }

impl Shear {
    pub(crate) const NONE: Shear = Shear {at:0.,slope:0.};
    /// The walk length a station's rows at `angle` are moved by.
    pub(crate) fn of(&self,angle: f64) -> f64 { self.slope*(angle-self.at) }
    /// The span of row coordinates `[lo, hi]` as walk lengths of the station at `angle`.
    pub(crate) fn span(&self,angle: f64,[lo,hi]: [f64;2]) -> [f64;2] { let d = self.of(angle); [lo+d,hi+d] }
    /// How a sheet says it was leaned, after its size (nothing where it was not): its slope a degree
    /// of a turn's stations, `revolved`, else a unit of a prism's.
    pub fn said(&self,revolved: bool) -> String {
        match self.slope {
            0. => String::new(),
            s if revolved => format!(", its rows leaned {:.4} of walk a degree of stations to leave the blank before a leap",
                s.to_radians()),
            s => format!(", its rows leaned {s:.4} of walk a unit of stations to leave the blank before a leap"),
        }
    }
}

/// Whether a sheet's kept rows (`charted`) stop in the blank where they were trimmed at a leap: a
/// kept column's contact on the first kept row lies in the blank and rows before it were trimmed,
/// or on the last and rows after it were. Rows ending in the blank untrimmed are the margins'
/// to widen; rows trimmed there are a leap's, which no margin moves.
pub fn pinned(within: &[Vec<bool>],charted: Charted) -> bool {
    let rows = within.first().map_or(0,Vec::len);
    let Charted {rows:[first,last],columns:[c0,c1]} = charted;
    let holds = |r: usize| within[c0..=c1].iter().any(|c| c[r]);
    rows > 0 && ((first > 0 && holds(first)) || (last+1 < rows && holds(last)))
}

/// The columns beside the ones holding the blank, one a side where the band has one: the margin a
/// sheet cannot do without.
fn beside(within: &[Vec<bool>],reached: &[bool]) -> Vec<usize> {
    let columns = within.len();
    let holds = |c: &usize| holds(reached,within,*c);
    let (near,far) = ((0..columns).find(holds),(0..columns).rev().find(holds));
    near.and_then(|c| c.checked_sub(1)).into_iter().chain(far.map(|c| c+1).filter(|&c| c < columns)).collect()
}

/// Whether a column `beside` the blank's own leaps on a row the blank holds, or the row past them:
/// `charted` keeps such a column and all beyond it, for without it no column is left outside the
/// blank, and its leap pulls the fit about in the blank (the 27-tooth hypoid gear's, 24 mm between
/// two rows 0.15 mm apart in the columns beside it).
pub fn torn(times: &[Vec<f64>],within: &[Vec<bool>],reached: &[bool]) -> bool {
    let rows = times.first().map_or(0,Vec::len);
    let held = |r: &usize| within.iter().any(|c| c[*r]);
    let (Some(low),Some(high)) = ((0..rows).find(held),(0..rows).rev().find(held)) else { return false };
    beside(within,reached).into_iter().any(|c| (low.max(1)..=(high+1).min(rows-1)).any(|r| leaps(&times[c],r)))
}

/// **The slope that leans a sheet's rows clear of its leaps** (#904), given each column's station
/// angle, the rows' walk lengths, and each column's contact times and whether each lies in the
/// blank, and which columns' stations reached it, as `charted` takes them; none where no slope
/// helps. A column holding the blank leaps (`STEP_TIME`) where its curve runs from one root to
/// another outside it — a convex corner of the cutter, its fan — a fixed walk past where it leaves
/// the blank; where the blank's edge crosses the stations obliquely, so does the corner, and a row
/// common to every column cannot be past the blank in one column and before the corner in
/// another: the rows trimmed at the first leap stop in the blank, however far the margins grow. The
/// rows leaned so the walk length of row `x` at angle `a` is `x + slope·(a − at)` (about any `at`:
/// the clearance is the same) leave the blank and meet the corner each at one row. The angles
/// ascend, as a band's columns do. Of `SLOPES` each side of
/// none, up to the span of walk over the span of angle, the slope is the one that keeps the
/// nearest leap furthest outside the rows the blank holds once leaned (the least in size of
/// equals), where that is further than none keeps it and at least a row and a half: far enough for
/// a whole row past the blank before the leap. The columns beside the blank's own, a sheet's margin,
/// have their leaps cleared too (`torn`). Leaps within the rows a column itself holds in the blank
/// are no lean's to clear, and are left to the chart's contract.
pub fn sheared(angles: &[f64],taus: &[f64],times: &[Vec<f64>],within: &[Vec<bool>],reached: &[bool]) -> Option<f64> {
    let (columns,rows) = (angles.len(),taus.len());
    if columns < 2 || rows < 2 || !(angles[columns-1] > angles[0]) { return None }
    // each column's first and last walk length in the blank (a lean moves a column's rows alike),
    // and its leaps outside them
    let mut held = Vec::new();
    let mut leaped = Vec::new();
    let margin = beside(within,reached);
    for c in 0..columns {
        let ins = (0..rows).find(|&r| within[c][r]).zip((0..rows).rev().find(|&r| within[c][r]));
        if let Some((lo,hi)) = ins { held.push((angles[c],taus[lo])); held.push((angles[c],taus[hi])); }
        if !holds(reached,within,c) && !margin.contains(&c) { continue }
        let own = |r: usize| ins.is_some_and(|(lo,hi)| r > lo && r <= hi);
        leaped.extend((1..rows).filter(|&r| leaps(&times[c],r) && !own(r)).map(|r| (angles[c],0.5*(taus[r-1]+taus[r]))));
    }
    if held.is_empty() || leaped.is_empty() { return None }
    let clearance = |slope: f64| -> f64 {
        let x = |&(a,t): &(f64,f64)| t-slope*a;
        let (lo,hi) = held.iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),p| (l.min(x(p)),h.max(x(p))));
        leaped.iter().map(|p| { let y = x(p); if y > hi { y-hi } else if y < lo { lo-y } else { -(y-lo).min(hi-y) } })
            .fold(f64::INFINITY,f64::min)
    };
    let bound = (taus[rows-1]-taus[0])/(angles[columns-1]-angles[0]);
    let none = clearance(0.);
    // the clearest, and of equals the least in size
    let (slope,clear) = (-(SLOPES as i64)..=SLOPES as i64).map(|k| bound*k as f64/SLOPES as f64).map(|s| (s,clearance(s)))
        .max_by(|a,b| a.1.total_cmp(&b.1).then(b.0.abs().total_cmp(&a.0.abs())))?;
    (clear > none && clear >= 1.5*(taus[1]-taus[0])).then_some(slope)
}

/// A walk along a contact curve so far: its points, its length in the blank, how far it has run outside
/// the blank since last inside, where it is, and its unfolded walk length.
struct Walked { out: Vec<Point>,within: f64,outside: f64,last: V,last_s: f64,tau: f64,sense: f64 }

impl Walked {
    /// One more point: `tau` moves by the walk length stepped, in the walk's sense from the
    /// anchor, so it keeps its direction through a fold where the walk length turns back.
    fn push(&mut self,s: f64,f: Found,inside: Inside) -> Result<(),KernelError> {
        let step = distance(self.last,f.position);
        if inside(&[f.position])?[0] { self.outside = 0.; self.within += step; } else { self.outside += step; }
        self.tau += self.sense*(s-self.last_s).abs();
        self.last = f.position; self.last_s = s;
        self.out.push(Point {s,tau:self.tau,found:f});
        Ok(())
    }
}

/// The sweep's contact times (`Chart`), the blank and the units every station of one cutter is
/// traced against.
/// `unit` is the cut's own length over the one this construction was set at (`REFERENCE_WALK`;
/// one for a prism's cut): every length it lays out (`ROW_SPACING`, `COLUMN_SPACING`, the trace's
/// step) is that many times its constant, so a cutter and blank scaled together are traced alike.
/// `debug` prints where a station's contact curve ends, leaves the root window or runs away:
/// the instruments that located the faults of the traced construction, kept for the next one.
pub struct Tracer<'a> {
    pub chart: Chart<'a>,
    pub scale: f64,
    pub inside: Inside<'a>,
    pub unit: f64,
    pub debug: bool,
}

impl Tracer<'_> {
    /// The motion interval a contact curve is followed over: the declared roll and a turn
    /// either side. A station's curve may run through times outside the declared roll where the
    /// sheet must still continue (those contacts lie on the envelope of a longer motion, and the
    /// classification decides what is exposed); a fixed window cut such curves off where their
    /// time crossed it, leaving a station ending inside the blank.
    pub fn wide(&self) -> [f64;2] { let d = self.chart.domain(); [d[0]-TAU,d[1]+TAU] }

    /// Every root of a cutter point's contact equation over `interval`, as native positions
    /// with their normals, times and which root each is.
    pub fn contacts(&self,sample: Sample,interval: [f64;2]) -> Result<Vec<Found>,TraceError> {
        let scale = self.scale;
        let roots = self.chart.at_point_normal(scaled(sample.position,1./scale),sample.normal,interval,1e-9)
            .map_err(|e| match e {
                // Constant zero (in contact at every time: a pole on the spin axis, or a revolution
                // about the motion's own axis) and a double root (a point grazing at one time) are
                // alike to the root finder; neither gives the per-point time this construction needs.
                PointContactError::Degenerate => TraceError::Degenerate(format!("a cutter point's contact equation is \
                    degenerate (in contact at every time, or only grazing) at {:?} with normal {:?}; the section \
                    construction needs one contact time per point",sample.position.map(|x| (x*1e4).round()/1e4),
                    sample.normal.map(|x| (x*1e4).round()/1e4))),
                PointContactError::DegenerateNormal => TraceError::Degenerate(e.to_string()),
                _ => TraceError::Failed(e.into()),
            })?;
        Ok(roots.iter().map(|r| Found {position:scaled(r.contact.position,scale),normal:r.contact.normal,
            time:r.root.time,branch:r.root.branch}).collect())
    }

    /// The contact position and time of a cutter sample under the sweep, the root nearest `near`.
    pub fn nearest(&self,sample: Sample,interval: [f64;2],near: f64) -> Result<Option<(V,f64)>,TraceError> {
        Ok(self.contacts(sample,interval)?.into_iter().min_by(|x,y| (x.time-near).abs().total_cmp(&(y.time-near).abs()))
            .map(|f| (f.position,f.time)))
    }

    /// A station's contact curve: the zero set of the contact equation in the plane of walk
    /// length and time, traced from an anchor in both directions around the station's closed
    /// section loop. It follows one root with continuous time; where that root merges with the
    /// other (a fold of the tool's time chart, where the envelope carries on smoothly though the
    /// walk turns back) it turns onto the other root and reverses — unless the fold is outside the
    /// blank and the root comes back further along the walk, within what is left of the curve's
    /// extent, the chord across the gap outside the blank: there the walk crosses the gap and runs
    /// on along its own root, its rows across the gap the chord's (`along`, #904 A1/A2). Where the
    /// fold's locus ends in a cusp among the stations, a station before it folds and the next does
    /// not; turned onto the other root, the first's rows ran on in another part of the envelope (a
    /// turn round the configured pinion, at the mill its balance finds) while its neighbour's
    /// stayed on the root they share, and the sheet tore between them. Outside the blank the rows
    /// are the margin, and bound nothing. How far it runs is decided
    /// along the curve, never by a window of walk length: for `Extent::Blank` the anchor is a
    /// contact in the blank within the declared roll found in the station's window, and each
    /// end runs until it has been outside the blank for `margin` millimetres; for
    /// `Extent::Span` (a station whose contacts miss the blank) the anchor is the contact
    /// nearest a neighbour's and each end runs the neighbour's lengths. A curve that comes back
    /// to its anchor inside the blank is refused. Returns the curve's points in order, with
    /// their walk lengths, and the anchor's place in it.
    pub fn trace(&self,station: &Station,margin: f64,extent: Extent) -> Result<Traced,TraceError> {
        let inside = self.inside;
        let declared = self.chart.domain();
        let window = station.window;
        let wide = self.wide();
        let h = ROW_SPACING*self.unit/4.;
        let total = station.length;
        let memo = RefCell::new(BTreeMap::<i64,Vec<Found>>::new());
        let roots_at = |s: f64| self.contacts((station.sample)(s)?,wide);
        let roots = |i: i64| -> Result<Vec<Found>,TraceError> {
            if let Some(r) = memo.borrow().get(&i) { return Ok(r.clone()); }
            let r = roots_at(i as f64*h)?;
            memo.borrow_mut().insert(i,r.clone());
            Ok(r)
        };
        // The anchor.
        let (a,anchor) = match extent {
            Extent::Blank | Extent::Span {beside:None,..} => {
                let (first,last) = ((window[0]/h).floor() as i64,(window[1]/h).ceil() as i64);
                let mut held = Vec::new();
                for i in first..=last {
                    let rs = roots(i)?;
                    let within: Vec<&Found> = rs.iter().filter(|f| f.time >= declared[0]-1e-9 && f.time <= declared[1]+1e-9).collect();
                    for (f,state) in within.iter().zip(inside(&within.iter().map(|f| f.position).collect::<Vec<_>>())?) {
                        if state { held.push((i,**f)); }
                    }
                }
                *held.get(held.len()/2).ok_or(TraceError::Missed)?
            }
            Extent::Span {beside:Some((s,time)),..} => {
                let i = (s/h).round() as i64;
                let near: Vec<(i64,Found)> = (i-8..=i+8).map(|k| roots(k).map(|rs| rs.into_iter().map(move |f| (k,f)).collect::<Vec<_>>()))
                    .collect::<Result<Vec<_>,_>>()?.into_iter().flatten().collect();
                near.into_iter().min_by(|x,y| ((x.0-i).abs() as f64*h+(x.1.time-time).abs()).total_cmp(&((y.0-i).abs() as f64*h+(y.1.time-time).abs())))
                    .ok_or_else(|| KernelError::failed("a station beside the blank has no contact near its neighbour's"))?
            }
        };
        // The same root carried from `s0` to `s1`: within a radian of its time, since near a fold
        // the time runs steeply and a turn away (at least 2π over the motion's rate) is another
        // root; where one step moves it further, through halved steps.
        fn steep_from(roots_at: &dyn Fn(f64) -> Result<Vec<Found>,TraceError>,s0: f64,f: Found,s1: f64,depth: u32)
            -> Result<Option<Vec<(f64,Found)>>,TraceError> {
            let next = roots_at(s1)?.into_iter().filter(|g| g.branch == f.branch && (g.time-f.time).abs() < STEP_TIME)
                .min_by(|x,y| (x.time-f.time).abs().total_cmp(&(y.time-f.time).abs()));
            if let Some(g) = next { return Ok(Some(vec![(s1,g)])); }
            if depth >= STEEP_DEPTH { return Ok(None); }
            let m = 0.5*(s0+s1);
            let Some(mut first) = steep_from(roots_at,s0,f,m,depth+1)? else { return Ok(None) };
            let &(_,g) = first.last().unwrap();
            let Some(rest) = steep_from(roots_at,m,g,s1,depth+1)? else { return Ok(None) };
            first.extend(rest);
            Ok(Some(first))
        }
        // Roots at a walk length, memoised on the grid.
        let lookup = |s: f64| { let k = (s/h).round() as i64; if (s/h-k as f64).abs() < 1e-9 { roots(k) } else { roots_at(s) } };
        let steep = |s0: f64,f: Found,s1: f64,depth: u32| steep_from(&lookup,s0,f,s1,depth);
        // Where a root `f` ends at `s` in a fold outside the blank and resumes further along the walk
        // (in `dir`, within the extent: what is left of its span, or the margin), the walk length
        // where it resumes and its contact there; none where it does not, or where the chord across
        // the gap passes through the blank.
        let resumed = |s: f64,f: Found,dir: i64,tau: f64| -> Result<Option<(f64,Found)>,TraceError> {
            if inside(&[f.position])?[0] { return Ok(None) }
            let reach = match extent { Extent::Blank => margin,Extent::Span {lo,hi,..} => if dir > 0 { hi-tau } else { tau-lo } };
            let resumes = |x: f64| -> Result<Option<Found>,TraceError> {
                let here = match lookup(x) {
                    Ok(r) => r,Err(TraceError::Degenerate(_)) => return Ok(None),Err(e) => return Err(e) };
                Ok(here.into_iter().filter(|g| g.branch == f.branch && (g.time-f.time).abs() < STEP_TIME)
                    .min_by(|x,y| (x.time-f.time).abs().total_cmp(&(y.time-f.time).abs())))
            };
            let mut k = if dir > 0 { (s/h).floor() as i64+1 } else { (s/h).ceil() as i64-1 };
            while (k as f64*h-s).abs() <= reach+h {
                if let Some(mut g) = resumes(k as f64*h)? {
                    let (mut on,mut off) = (k as f64*h,s);
                    while (on-off).abs() > h*1e-7 {
                        let m = 0.5*(on+off);
                        match resumes(m)? { Some(x) => { on = m; g = x }, None => off = m }
                    }
                    let chord: Vec<V> = (1..BRIDGE_READS)
                        .map(|i| lerp(f.position,g.position,i as f64/BRIDGE_READS as f64)).collect();
                    if inside(&chord)?.iter().any(|b| *b) { return Ok(None) }
                    return Ok(Some((on,g)))
                }
                k += dir;
            }
            Ok(None)
        };
        let longest = 3.*total;
        // Walk from the anchor in one direction until the extent is reached, turning at folds.
        // The walk steps to the grid of walk lengths (whose roots are memoised), following a
        // steep root in halved steps; where the root ends between two grid points, halving the
        // step finds where, and if the other root meets it there it is a fold: the walk turns
        // onto the other root and back, or, at a fold outside the blank past which its own root
        // resumes, crosses to where it does (`resumed`).
        let period = (total/h).round() as i64;
        let walk = |direction: i64| -> Result<Vec<Point>,TraceError> {
            let (mut s,mut f,mut dir) = (a as f64*h,anchor,direction);
            let mut w = Walked {out:Vec::new(),within:0.,outside:0.,last:anchor.position,last_s:s,tau:s,
                sense:direction as f64};
            loop {
                // A curve runs to its extent however far its contacts move outside the blank, but
                // must not stay in the blank for more than a few turns of the loop.
                let runaway = w.within > longest || w.out.len() > 64*period as usize;
                if runaway {
                    if self.debug {
                        for (n,p) in w.out.iter().enumerate().filter(|(n,_)| n % 8 == 0) {
                            eprintln!("  {n} s={:.4} tau={:.4} b{} t={:.4} in={} p={:?}",p.s,p.tau,p.found.branch,p.found.time,
                                inside(&[p.found.position])?[0],p.found.position.map(|x| (x*1e3).round()/1e3));
                        }
                    }
                    return Err(KernelError::failed("a station's contact curve does not leave the blank").into());
                }
                match extent {
                    Extent::Blank => if w.outside >= margin { break },
                    Extent::Span {lo,hi,..} => if (direction > 0 && w.tau >= hi) || (direction < 0 && w.tau <= lo) { break },
                }
                let here = (s/h).round() as i64;
                let on_grid = (s/h-here as f64).abs() < 1e-9;
                if !w.out.is_empty() && on_grid && (here-a).rem_euclid(period) == 0 && f.branch == anchor.branch
                    && (f.time-anchor.time).abs() < 1e-6 {
                    return Err(KernelError::failed("a station's contact curve closes on itself inside the blank").into());
                }
                let target = if on_grid { here+dir } else if dir > 0 { (s/h).ceil() as i64 } else { (s/h).floor() as i64 };
                if let Some(path) = steep(s,f,target as f64*h,0)? {
                    for (t,g) in path { w.push(t,g,inside)?; f = g; }
                    s = target as f64*h; continue;
                }
                // The root ends before the target: find where by halving the step.
                let mut step = target as f64*h-s;
                let mut tries = 0;
                while step.abs() > h*1e-7 && tries < 400 {
                    tries += 1;
                    // At the fold itself the two roots are one double root, which the root finder
                    // calls degenerate: the root has ended there.
                    let here = match roots_at(s+step) { Ok(r) => r, Err(TraceError::Degenerate(_)) => Vec::new(), Err(e) => return Err(e) };
                    let next = here.into_iter().filter(|g| g.branch == f.branch && (g.time-f.time).abs() < STEP_TIME)
                        .min_by(|x,y| (x.time-f.time).abs().total_cmp(&(y.time-f.time).abs()));
                    match next { Some(g) => { s += step; w.push(s,g,inside)?; f = g; } None => step *= 0.5 }
                }
                // A root that ends at the edge of the window has left it, and is no fold.
                if (f.time-wide[0]).abs() < 1e-3 || (f.time-wide[1]).abs() < 1e-3 {
                    if self.debug { eprintln!("trace leaves the window at s={s:.4} tau={:.4}",w.tau); }
                    break;
                }
                let other = roots_at(s)?.into_iter().filter(|g| g.branch != f.branch && (g.time-f.time).abs() < STEP_TIME)
                    .min_by(|x,y| (x.time-f.time).abs().total_cmp(&(y.time-f.time).abs()));
                let Some(other) = other else {
                    if self.debug {
                        eprintln!("trace end at s={s:.6} tau={:.4} branch {} time {:.4}; roots here {:?}",w.tau,f.branch,f.time,
                            roots_at(s)?.iter().map(|g| (g.branch,g.time)).collect::<Vec<_>>());
                    }
                    break
                };
                if let Some((t,g)) = resumed(s,f,dir,w.tau)? {
                    w.push(t,g,inside)?;
                    f = g; s = t; continue;
                }
                w.push(s,other,inside)?;
                f = other; dir = -dir;
            }
            Ok(w.out)
        };
        let back = walk(-1)?;
        let ahead = walk(1)?;
        let mut curve: Vec<Point> = back.into_iter().rev().collect();
        let anchor_at = curve.len();
        curve.push(Point {s:a as f64*h,tau:a as f64*h,found:anchor});
        curve.extend(ahead);
        Ok(Traced {curve,anchor:anchor_at})
    }

    /// Points of a traced contact curve at the given unfolded walk lengths. Between two points
    /// on one root the point is the exact contact at the walk length interpolated between them
    /// (within `STEP_TIME` of the time interpolated); across a fold, where the root turns, the
    /// nearer point; across a fold's gap the walk crossed (`trace`), where the root has no
    /// contact, the point of the chord between them.
    pub fn along(&self,station: &Station,curve: &[Point],at: &[f64]) -> Result<Vec<Found>,TraceError> {
        at.iter().map(|&tau| {
            let k = curve.partition_point(|p| p.tau < tau).clamp(1,curve.len()-1);
            let (a,b) = (curve[k-1],curve[k]);
            let t = if b.tau > a.tau { ((tau-a.tau)/(b.tau-a.tau)).clamp(0.,1.) } else { 0. };
            if a.found.branch == b.found.branch && b.tau > a.tau {
                let (s,near) = (a.s+(b.s-a.s)*t,a.found.time+(b.found.time-a.found.time)*t);
                if let Some(f) = self.contacts((station.sample)(s)?,self.wide())?.into_iter()
                    .filter(|f| f.branch == a.found.branch && (f.time-near).abs() < STEP_TIME)
                    .min_by(|x,y| (x.time-near).abs().total_cmp(&(y.time-near).abs())) {
                    return Ok(f);
                }
                // across a fold's gap the walk crossed, where the root has no contact: the chord
                if let Some(normal) = normalised(lerp(a.found.normal,b.found.normal,t)) {
                    return Ok(Found {position:lerp(a.found.position,b.found.position,t),normal,
                        time:near,branch:a.found.branch});
                }
            }
            Ok(if t < 0.5 { a.found } else { b.found })
        }).collect()
    }

    /// A traced contact curve's positions between unfolded walk lengths `lo` and `hi`, ends included.
    fn stretch(&self,station: &Station,curve: &[Point],lo: f64,hi: f64) -> Result<Vec<(f64,V)>,TraceError> {
        let ends = self.along(station,curve,&[lo,hi])?;
        let mut path = vec![(lo,ends[0].position)];
        path.extend(curve.iter().filter(|p| p.tau > lo && p.tau < hi).map(|p| (p.tau,p.found.position)));
        path.push((hi,ends[1].position));
        Ok(path)
    }

    /// The length in space of a traced contact curve between unfolded walk lengths `lo` and `hi`.
    fn length(&self,station: &Station,curve: &[Point],lo: f64,hi: f64) -> Result<f64,TraceError> {
        let path = self.stretch(station,curve,lo,hi)?;
        Ok(path.windows(2).map(|w| distance(w[0].1,w[1].1)).sum())
    }

    /// Contacts of a traced curve at fractions of its length in space between unfolded walk lengths
    /// `lo` and `hi`: the walk length at each is interpolated along the curve's points.
    fn at_lengths(&self,station: &Station,curve: &[Point],lo: f64,hi: f64,fractions: &[f64]) -> Result<Vec<Found>,TraceError> {
        let path = self.stretch(station,curve,lo,hi)?;
        let mut cumulative = vec![0.];
        for w in path.windows(2) { cumulative.push(cumulative.last().unwrap()+distance(w[0].1,w[1].1)); }
        let total = *cumulative.last().unwrap();
        let taus: Vec<f64> = fractions.iter().map(|f| {
            let l = f*total;
            let k = cumulative.partition_point(|c| *c < l).clamp(1,path.len()-1);
            let (a,b) = (cumulative[k-1],cumulative[k]);
            let t = if b > a { ((l-a)/(b-a)).clamp(0.,1.) } else { 0. };
            path[k-1].0+(path[k].0-path[k-1].0)*t
        }).collect();
        self.along(station,curve,&taus)
    }

    /// Whether any contact of the station, within the declared roll, lies in the blank.
    fn reaches(&self,station: &Station) -> Result<bool,TraceError> {
        let h = ROW_SPACING*self.unit/4.;
        let declared = self.chart.domain();
        let mut held = Vec::new();
        for i in 0..(station.length/h).ceil() as usize {
            let sample = (station.sample)(i as f64*h)?;
            let found = match self.contacts(sample,declared) {
                Ok(r) => r, Err(TraceError::Degenerate(_)) => continue, Err(e) => return Err(e) };
            held.extend(found.into_iter().map(|f| f.position));
        }
        Ok(!held.is_empty() && (self.inside)(&held)?.iter().any(|b| *b))
    }

    /// The candidate sheet over the band with the given margins, one chart of the envelope, on
    /// its first grid with a withheld contact at the centre of every cell: `layout`'s.
    pub fn sheet<'s>(&self,station_at: &(dyn Fn(f64) -> Result<Station<'s>,TraceError>+Sync),band: Band,margin: f64,
        station_margin: f64,placement: Rows) -> Result<Sheet,TraceError> {
        let layout = self.layout(station_at,band,margin,station_margin,placement)?;
        layout.sheet(&layout.grid,Withheld::Centres)
    }

    /// The stations of a candidate sheet over the band with the given margins, traced once and
    /// kept to evaluate the sheet on any grid over them (`Layout::sheet`): each column is a
    /// station's traced contact curve, resampled evenly as `placement` says, so a fold of the
    /// time chart is walked through rather than jumped. The first grid (`Layout::grid`) spaces
    /// columns `COLUMN_SPACING` apart at the band's mean radius and rows `ROW_SPACING`; a
    /// contact is withheld at the centre of every cell (the mid-angle station's curve at each
    /// row's mid length). The band's ends first move outward until the station there has no
    /// contact in the blank within the declared roll anywhere on its loop, since the band was
    /// sampled coarsely. Where the rows trimmed at a leap stop in the blank, they are leaned across
    /// the stations clear of it (`pinned`, `sheared`, `Shear`) and the columns traced again.
    /// `station_at` is the host's section of the cutter at a station angle.
    pub fn layout<'t,'s>(&'t self,station_at: &'t StationAt<'t,'s>,band: Band,margin: f64,
        station_margin: f64,placement: Rows) -> Result<Layout<'t,'s>,TraceError> {
        self.columns(station_at,band,margin,station_margin)?.layout(placement)
    }

    /// A sheet's columns traced and read at even walk lengths (`layout`'s first part), which every
    /// row placement is laid out from (`Columns::layout`): a second placement of the same columns
    /// traces nothing again.
    ///
    /// The band runs on out of the blank a step at a time, and a step may carry it into another part of
    /// the cutter, a hole beside the band, where no contact runs on from its neighbour's: a band that
    /// cannot be traced is stepped out again more finely (`BAND_STEPS`), and what the first said is said
    /// where none can (#699).
    pub fn columns<'t,'s>(&'t self,station_at: &'t StationAt<'t,'s>,band: Band,margin: f64,
        station_margin: f64) -> Result<Columns<'t,'s>,TraceError> {
        let of = |finer: f64| self.columns_of(station_at,band,finer,margin,station_margin);
        of(1.).or_else(|e| match e {
            TraceError::Failed(_) => BAND_STEPS.iter().find_map(|&finer| of(finer).ok()).ok_or(e),
            _ => Err(e),
        })
    }
    /// `columns` of the band stepped out `finer` times as finely.
    fn columns_of<'t,'s>(&'t self,station_at: &'t StationAt<'t,'s>,band: Band,finer: f64,margin: f64,
        station_margin: f64) -> Result<Columns<'t,'s>,TraceError> {
        let inside = self.inside;
        let step = (band.stations[1]-band.stations[0]).max(COLUMN_SPACING*self.unit/band.radius)/finer;
        let [mut lo,mut hi] = band.stations;
        while self.reaches(&station_at(lo-station_margin)?)? {
            lo -= step; if hi-lo > band.limit { return Err(KernelError::failed("the sheet's band of stations does not leave the blank").into()); }
        }
        while self.reaches(&station_at(hi+station_margin)?)? {
            hi += step; if hi-lo > band.limit { return Err(KernelError::failed("the sheet's band of stations does not leave the blank").into()); }
        }
        let span = hi-lo+2.*station_margin;
        let columns = ((span*band.radius/(COLUMN_SPACING*self.unit)).ceil() as usize).clamp(24,200);
        let angle_of = |c: f64| lo-station_margin+span*c/(columns-1) as f64;
        // Pass 1: each station reaching the blank traced until it has left it by the margin; the
        // union of their spans of unfolded walk length is the sheet's row range. The columns are
        // sectioned and traced side by side, and what each says taken in their order.
        let stations: Vec<Station> = crate::util::par::indices(columns,|c| station_at(angle_of(c as f64)))
            .into_iter().collect::<Result<_,_>>()?;
        let mut first: Vec<Option<Traced>> = Vec::with_capacity(columns);
        for traced in crate::util::par::map(&stations,|station| self.trace(station,margin,Extent::Blank)) {
            match traced {
                Ok(t) => first.push(Some(t)),
                Err(TraceError::Missed) => first.push(None),
                Err(e) => return Err(e),
            }
        }
        let reached: Vec<usize> = (0..columns).filter(|&c| first[c].is_some()).collect();
        if reached.is_empty() { return Err(KernelError::failed("no station of the sheet has a contact in the blank").into()); }
        let reaching: Vec<bool> = first.iter().map(Option::is_some).collect();
        let angles: Vec<f64> = (0..columns).map(|c| angle_of(c as f64)).collect();
        // a lean turns the rows about the band's middle station
        let middle = 0.5*(angles[0]+angles[columns-1]);
        // each reaching station's first and last walk length in the blank, probed once: a lean
        // moves a station's walk lengths alike
        let curves: Vec<(usize,&Traced)> = first.iter().enumerate().filter_map(|(c,t)| t.as_ref().map(|t| (c,t))).collect();
        let within = inside(&curves.iter().flat_map(|(_,t)| t.curve.iter().map(|p| p.found.position)).collect::<Vec<_>>())?;
        let mut probed = within.into_iter();
        let in_blank: Vec<(usize,f64,f64)> = curves.iter().map(|&(c,t)| t.curve.iter().zip(probed.by_ref()).filter(|(_,w)| *w)
            .fold((c,f64::INFINITY,f64::NEG_INFINITY),|(c,l,h),(p,_)| (c,l.min(p.tau),h.max(p.tau)))).collect();
        let nearest = |c: usize| *reached.iter().min_by_key(|&&k| k.abs_diff(c)).unwrap();
        let beside = |c: usize| { let t = first[nearest(c)].as_ref().unwrap(); let p = t.curve[t.anchor]; (p.s,p.found.time) };
        // The columns read with their rows leaned by `shear` (none, unless a leap pins them): every
        // span below is in row coordinates, a station's walk lengths less what the shear moves it by.
        struct Read { shear: Shear,traces: Vec<Traced>,span: [f64;2],taus: Vec<f64>,columns_data: Vec<Vec<Found>>,
            times: Vec<Vec<f64>>,within: Vec<Vec<bool>>,charted: Charted }
        let read = |shear: Shear| -> Result<Read,TraceError> {
            let moved = |c: usize| shear.of(angles[c]);
            // The union of the reaching stations' spans of unfolded walk length is the sheet's row range.
            let (lo_tau,hi_tau) = reached.iter().map(|&c| { let t = first[c].as_ref().unwrap();
                (t.curve[0].tau-moved(c),t.curve.last().unwrap().tau-moved(c)) })
                .fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),(a,b)| (l.min(a),h.max(b)));
            // Pass 2: every station over the common span, those missing the blank anchored beside
            // their nearest reaching neighbour.
            let traces: Vec<Traced> = crate::util::par::indices(columns,|c| {
                let [lo,hi] = shear.span(angles[c],[lo_tau,hi_tau]);
                let extent = Extent::Span {lo,hi,beside:if first[c].is_some() { None } else { Some(beside(c)) }};
                self.trace(&stations[c],margin,extent)
            }).into_iter().collect::<Result<_,_>>()?;
            // The rows run over what every station's curve reached, which must still hold every
            // contact in the blank: a curve that ends first ends the chart inside the blank.
            let (lo_tau,hi_tau) = traces.iter().enumerate().map(|(c,t)| (t.curve[0].tau-moved(c),t.curve.last().unwrap().tau-moved(c)))
                .fold((f64::NEG_INFINITY,f64::INFINITY),|(l,h),(a,b)| (l.max(a),h.min(b)));
            let held = in_blank.iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),&(c,lo,hi)| (l.min(lo-moved(c)),h.max(hi-moved(c))));
            if !(lo_tau < held.0 && hi_tau > held.1) {
                return Err(KernelError::failed(format!("a station's contact curve ends inside the blank: the stations reach walk lengths \
                    {lo_tau:.3} to {hi_tau:.3} where the blank holds contacts from {:.3} to {:.3}",held.0,held.1)).into());
            }
            // as many rows as keep them `ROW_SPACING` apart; the curves' ends lie on the trace's grid of
            // walk lengths, four steps a spacing, so a span of whole spacings is one to rounding, and is
            // counted so, not one more where the cut stands so that its rounding falls above (#904 A4)
            let rows = (((hi_tau-lo_tau)/(ROW_SPACING*self.unit)*(1.-WHOLE)).ceil() as usize).clamp(24,240);
            let taus: Vec<f64> = (0..rows).map(|r| lo_tau+(hi_tau-lo_tau)*r as f64/(rows-1) as f64).collect();
            let columns_data: Vec<Vec<Found>> = crate::util::par::indices(columns,|c| {
                let at: Vec<f64> = taus.iter().map(|x| x+moved(c)).collect();
                self.along(&stations[c],&traces[c].curve,&at)
            }).into_iter().collect::<Result<_,_>>()?;
            // The rows run on outside the blank only while every column is still one chart: the fit's
            // chord-length parameters are averaged over the columns, so one column's margin leaping to
            // another root (a turn away, where a far corner's fan carries it) moves the parameters of
            // every row, the ones in the blank included. Rows are trimmed back to before such a leap;
            // a row holding a contact in the blank is never trimmed, the chart contract's to judge. A
            // margin column leaping on the rows that hold the blank, or the row past them, goes instead.
            let within: Vec<Vec<bool>> = inside(&columns_data.iter().flatten().map(|f| f.position).collect::<Vec<_>>())?
                .chunks(rows).map(<[bool]>::to_vec).collect();
            let times: Vec<Vec<f64>> = columns_data.iter().map(|c| c.iter().map(|f| f.time).collect()).collect();
            let charted = charted(&times,&within,&reaching);
            Ok(Read {shear,traces,span:[lo_tau,hi_tau],taus,columns_data,times,within,charted})
        };
        // Where a leap pins the trimmed rows in the blank (`pinned`), or tears the column beside it
        // (`torn`), which no margin moves, the rows are leaned until they leave the blank and meet the
        // leap each at one row (`sheared`); a lean that cannot be read, or finds nothing to lean by,
        // leaves the rows as they stood.
        let mut taken = read(Shear::NONE)?;
        for _ in 0..SHEARS {
            if !pinned(&taken.within,taken.charted) && !torn(&taken.times,&taken.within,&reaching) { break }
            let Some(slope) = sheared(&angles,&taken.taus,&taken.times,&taken.within,&reaching) else { break };
            let shear = Shear {at:middle,slope:taken.shear.slope+slope};
            match read(shear) { Ok(again) => taken = again, Err(_) => break }
        }
        let Read {shear,traces,span:[lo_tau,hi_tau],taus,columns_data,charted:Charted {rows:[first_row,last],columns:[c0,c1]},..} = taken;
        let rows = taus.len();
        let middles: Vec<f64> = (0..rows-1).map(|r| lo_tau+(hi_tau-lo_tau)*(r as f64+0.5)/(rows-1) as f64)
            .skip(first_row).take(last-first_row).collect();
        let (lo_tau,hi_tau) = (if first_row == 0 { lo_tau } else { taus[first_row] },if last+1 == rows { hi_tau } else { taus[last] });
        let kept = c0..=c1;
        let beside = kept.clone().map(|c| (angles[c],beside(c))).collect();
        let stations = stations.into_iter().zip(traces).map(Arc::new).skip(c0).take(c1+1-c0).collect();
        let columns_data = columns_data.into_iter().skip(c0).take(c1+1-c0).collect();
        Ok(Columns {tracer:self,station_at,margin,angles:angles[kept.clone()].to_vec(),
            column_mids:(c0..c1).map(|c| angle_of(c as f64+0.5)).collect(),stations,beside,taus,columns_data,first_row,last,middles,
            span:[lo_tau,hi_tau],reached:reaching[kept].to_vec(),shear})
    }
}

/// A sheet's columns traced (`Tracer::columns`): each station and its contact curve, the contacts
/// read at the rows' even walk lengths, and the rows kept in the chart.
pub struct Columns<'t,'s> {
    tracer: &'t Tracer<'t>,
    station_at: &'t StationAt<'t,'s>,
    margin: f64,
    angles: Vec<f64>,
    column_mids: Vec<f64>,
    stations: Vec<Arc<(Station<'s>,Traced)>>,
    beside: Vec<(f64,(f64,f64))>,
    taus: Vec<f64>,
    columns_data: Vec<Vec<Found>>,
    first_row: usize,
    last: usize,
    middles: Vec<f64>,
    span: [f64;2],
    /// Which columns have a contact in the blank.
    reached: Vec<bool>,
    /// How the rows lean across the stations: a row coordinate at a station is its walk length
    /// less what this moves the station by.
    shear: Shear,
}

impl<'t,'s> Columns<'t,'s> {
    /// The columns laid out with their rows placed as `placement` says.
    pub fn layout(&self,placement: Rows) -> Result<Layout<'t,'s>,TraceError> {
        let (tracer,columns) = (self.tracer,self.angles.len());
        let (taus,first_row,last) = (&self.taus,self.first_row,self.last);
        let [lo_tau,hi_tau] = self.span;
        // The rows as placed: kept as resampled, or each column again at even lengths in space.
        let (row_coordinates,row_mids) = match placement {
            Rows::Walk => (taus[first_row..=last].to_vec(),self.middles.clone()),
            Rows::Length => {
                let longest = crate::util::par::indices(columns,|c| { let [lo,hi] = self.shear.span(self.angles[c],[lo_tau,hi_tau]);
                    tracer.length(&self.stations[c].0,&self.stations[c].1.curve,lo,hi) })
                    .into_iter().collect::<Result<Vec<f64>,_>>()?.into_iter().fold(0_f64,f64::max);
                let rows = ((longest/(ROW_SPACING*tracer.unit)).ceil() as usize).clamp(24,240);
                ((0..rows).map(|r| r as f64/(rows-1) as f64).collect(),(0..rows-1).map(|r| (r as f64+0.5)/(rows-1) as f64).collect())
            }
        };
        // by walk length, each of the cutter's faces its own band of rows, where every column
        // crosses the same faces in the same order (#212)
        let anchors = (placement == Rows::Walk).then(|| self.anchors()).flatten();
        let (row_coordinates,row_mids) = match &anchors {
            Some(a) => a.rows(lo_tau,hi_tau,row_coordinates.len()),
            None => (row_coordinates,row_mids),
        };
        let grid = Grid {rows:row_coordinates,row_mids,columns:self.angles.clone(),column_mids:self.column_mids.clone()};
        let mut nodes = BTreeMap::new();
        if placement == Rows::Walk && anchors.is_none() {
            for (c,column) in self.columns_data.iter().enumerate() {
                for (tau,f) in taus.iter().zip(column) { nodes.insert((grid.columns[c].to_bits(),tau.to_bits()),*f); }
            }
        }
        let traced = self.stations.iter().enumerate().map(|(c,entry)| (grid.columns[c].to_bits(),Some(entry.clone()))).collect();
        Ok(Layout {tracer,station_at:self.station_at,placement,margin:self.margin,span:[lo_tau,hi_tau],shear:self.shear,
            beside:self.beside.clone(),stations:Mutex::new(traced),nodes:Mutex::new(nodes),grid,anchors,warps:Default::default()})
    }

    /// Where every column of the first grid reaching the blank crosses from one of the cutter's
    /// faces to the next inside the rows' span, if each crosses the same faces in the same order:
    /// each crossing's mean unfolded walk length, and the faces between them. None where the
    /// stations name no faces, or those columns disagree.
    fn anchors(&self) -> Option<Anchors> {
        // only the columns reaching the blank leave faces of the cut: one carrying the sheet's
        // edge out may cross the cutter's faces otherwise (a face run out to nothing), and keeps
        // its rows at the walk's own lengths (`Anchors::walk`)
        let crossings: Vec<Vec<(f64,u32,u32)>> = self.stations.iter().zip(&self.angles).zip(&self.reached).filter(|(_,r)| **r)
            .map(|((entry,&angle),_)| leaned_crossings(&entry.0,&entry.1.curve,self.span,self.shear,angle)).collect();
        let first = crossings.first()?;
        let faces: Vec<u32> = match first.first() {
            Some(c) => std::iter::once(c.1).chain(first.iter().map(|c| c.2)).collect(),
            // one face over the whole span: the one the middle of the first reaching column was made by
            None => {
                let [lo,hi] = self.span;
                let c = self.reached.iter().position(|r| *r)?;
                let (station,traced) = &*self.stations[c];
                let middle = (lo+hi)/2.+self.shear.of(self.angles[c]);
                let mid = traced.curve.iter().min_by(|a,b| (a.tau-middle).abs().total_cmp(&(b.tau-middle).abs()))?;
                vec![station.face_at(mid.s)?]
            }
        };
        let anchors = Anchors {at:Vec::new(),faces};
        if !crossings.iter().all(|c| anchors.crosses(c)) { return None }
        let at: Vec<f64> = (0..first.len()).map(|k| crossings.iter().map(|c| c[k].0).sum::<f64>()/crossings.len() as f64).collect();
        if at.windows(2).any(|w| !(w[1] > w[0])) { return None }
        Some(Anchors {at,..anchors})
    }
}

/// The crossings (`Station::crossings_within`) of the station at `angle` inside the rows' span of
/// row coordinates, its rows leaned by `shear`, each at its row coordinate.
fn leaned_crossings(station: &Station,curve: &[Point],span: [f64;2],shear: Shear,angle: f64) -> Vec<(f64,u32,u32)> {
    let moved = shear.of(angle);
    station.crossings_within(curve,shear.span(angle,span)).into_iter().map(|(t,a,b)| (t-moved,a,b)).collect()
}

/// Where the cutter's faces meet down a sheet's rows (#212): each crossing's row coordinate (the
/// first grid's columns' mean unfolded walk length there), and the faces in order, one more than
/// the crossings.
#[derive(Clone,Debug)]
struct Anchors { at: Vec<f64>,faces: Vec<u32> }

impl Anchors {
    /// Whether `crossings` pass between the faces in order, as the anchors' do.
    fn crosses(&self,crossings: &[(f64,u32,u32)]) -> bool {
        crossings.iter().map(|c| [c.1,c.2]).eq(self.faces.windows(2).map(|w| [w[0],w[1]]))
    }

    /// Rows over `lo..hi`, about as many as `count`, with a row at every crossing and the rows of
    /// each face's band even between its two (at least two intervals a band), and their middles.
    fn rows(&self,lo: f64,hi: f64,count: usize) -> (Vec<f64>,Vec<f64>) {
        let spacing = (hi-lo)/(count.max(2)-1) as f64;
        let ends: Vec<f64> = std::iter::once(lo).chain(self.at.iter().copied()).chain(std::iter::once(hi)).collect();
        let mut rows = vec![lo];
        for w in ends.windows(2) {
            let n = ((w[1]-w[0])/spacing).round().max(2.) as usize;
            for i in 1..n { rows.push(w[0]+(w[1]-w[0])*i as f64/n as f64); }
            rows.push(w[1]);
        }
        let mids = rows.windows(2).map(|w| 0.5*(w[0]+w[1])).collect();
        (rows,mids)
    }

    /// The unfolded walk length of row coordinate `x` on a station crossing at `crossed` (where
    /// its curve crosses as the anchors do; else the coordinate itself): linear within each band
    /// between the band's crossings, the span's ends fixed.
    fn walk(&self,lo: f64,hi: f64,crossed: &[f64],x: f64) -> f64 {
        if crossed.len() != self.at.len() { return x }
        let k = self.at.partition_point(|&a| a < x);
        let (x0,x1) = (if k == 0 { lo } else { self.at[k-1] },if k == self.at.len() { hi } else { self.at[k] });
        let (t0,t1) = (if k == 0 { lo } else { crossed[k-1] },if k == crossed.len() { hi } else { crossed[k] });
        if x1 > x0 { t0+(x-x0)*(t1-t0)/(x1-x0) } else { t0 }
    }
}

/// A candidate sheet's traced stations, kept to evaluate the sheet on any grid over them: a
/// station traced once (the first grid's, and each one a finer grid or a withheld contact asks
/// for) and every contact read once.
pub struct Layout<'t,'s> {
    tracer: &'t Tracer<'t>,
    station_at: &'t StationAt<'t,'s>,
    placement: Rows,
    margin: f64,
    /// The rows' ends, in row coordinates: a station's unfolded walk length less what `shear`
    /// moves it by.
    span: [f64;2],
    /// How the rows lean across the stations (`Shear`).
    pub shear: Shear,
    /// The first grid's column angles, each with the anchor (walk length and time) of the
    /// station nearest it that reaches the blank: a station between two of them is traced from
    /// the anchor of the one before it.
    beside: Vec<(f64,(f64,f64))>,
    /// Traced stations by angle; `None` where a withheld station could not be traced.
    stations: Mutex<BTreeMap<u64,Option<Arc<(Station<'s>,Traced)>>>>,
    /// Contacts read, by station angle and row coordinate.
    nodes: Mutex<BTreeMap<(u64,u64),Found>>,
    /// The first grid.
    pub grid: Grid,
    /// Where the cutter's faces meet down the rows, where every column says alike (#212): a row
    /// coordinate is then each station's own walk length, warped band by band.
    anchors: Option<Anchors>,
    /// Each station's crossings, by angle (`Anchors::walk`), empty where they are not the anchors'.
    warps: Mutex<BTreeMap<u64,Vec<f64>>>,
}

impl<'s> Layout<'_,'s> {
    /// The station at `angle`, traced over the sheet's rows beside the anchor of the first grid's
    /// column before it; `None` where it cannot be traced.
    fn station(&self,angle: f64) -> Result<Option<Arc<(Station<'s>,Traced)>>,TraceError> {
        if let Some(entry) = self.stations.lock().unwrap_or_else(|e| e.into_inner()).get(&angle.to_bits()) { return Ok(entry.clone()); }
        let station = (self.station_at)(angle)?;
        let before = self.beside.partition_point(|b| b.0 <= angle).saturating_sub(1);
        let [lo,hi] = self.shear.span(angle,self.span);
        let extent = Extent::Span {lo,hi,beside:Some(self.beside[before].1)};
        let entry = self.tracer.trace(&station,self.margin,extent).ok().map(|t| Arc::new((station,t)));
        // two threads tracing one angle trace it alike; the first kept
        let mut stations = self.stations.lock().unwrap_or_else(|e| e.into_inner());
        Ok(stations.entry(angle.to_bits()).or_insert(entry).clone())
    }

    /// A station's contacts at row coordinates, each read once.
    fn at(&self,angle: f64,entry: &(Station<'s>,Traced),coordinates: &[f64]) -> Result<Vec<Found>,TraceError> {
        let key = angle.to_bits();
        let missing: Vec<f64> = { let nodes = self.nodes.lock().unwrap_or_else(|e| e.into_inner());
            coordinates.iter().copied().filter(|x| !nodes.contains_key(&(key,x.to_bits()))).collect() };
        if !missing.is_empty() {
            let (station,traced) = entry;
            let moved = self.shear.of(angle);
            let found = match self.placement {
                Rows::Walk => match &self.anchors {
                    Some(a) => {
                        let known = self.warps.lock().unwrap_or_else(|e| e.into_inner()).get(&key).cloned();
                        let crossed = known.unwrap_or_else(|| {
                            let c = leaned_crossings(station,&traced.curve,self.span,self.shear,angle);
                            let crossed: Vec<f64> = if a.crosses(&c) { c.iter().map(|c| c.0).collect() } else { Vec::new() };
                            self.warps.lock().unwrap_or_else(|e| e.into_inner()).entry(key).or_insert(crossed).clone()
                        });
                        let taus: Vec<f64> = missing.iter().map(|&x| a.walk(self.span[0],self.span[1],&crossed,x)+moved).collect();
                        self.tracer.along(station,&traced.curve,&taus)?
                    }
                    None => self.tracer.along(station,&traced.curve,&missing.iter().map(|&x| x+moved).collect::<Vec<_>>())?,
                },
                Rows::Length => { let [lo,hi] = self.shear.span(angle,self.span); self.tracer.at_lengths(station,&traced.curve,lo,hi,&missing)? }
            };
            let mut nodes = self.nodes.lock().unwrap_or_else(|e| e.into_inner());
            for (x,f) in missing.iter().zip(found) { nodes.entry((key,x.to_bits())).or_insert(f); }
        }
        let nodes = self.nodes.lock().unwrap_or_else(|e| e.into_inner());
        Ok(coordinates.iter().map(|x| nodes[&(key,x.to_bits())]).collect())
    }

    /// The bands of `grid`'s rows each of the cutter's faces made (`Sheet::bands`): a band from each
    /// crossing's row, which a refined grid keeps; one unnamed band where there are no anchors.
    fn bands(&self,grid: &Grid) -> Vec<(usize,u32)> {
        let Some(a) = &self.anchors else { return vec![(0,UNNAMED)] };
        let rows: Option<Vec<usize>> = a.at.iter().map(|x| grid.rows.iter().position(|r| r == x)).collect();
        match rows {
            Some(rows) => std::iter::once(0).chain(rows).zip(a.faces.iter().copied()).collect(),
            None => vec![(0,UNNAMED)],
        }
    }

    /// The sheet on `grid` (the first grid, or one refined from it), withholding the contacts
    /// `withheld` says. A node station that cannot be traced refuses the sheet; a withheld
    /// station that cannot be traced withholds nothing.
    pub fn sheet(&self,grid: &Grid,withheld: Withheld) -> Result<Sheet,TraceError> {
        let (rows,columns) = (grid.rows.len(),grid.columns.len());
        // Every station the sheet reads traced, and its contacts read, side by side first: what the
        // pass below then reads is what it would have traced and read itself, one after another,
        // and where a station fails here it fails there again, in order.
        let asks: Vec<(f64,Vec<&[f64]>)> = grid.columns.iter().map(|&a| (a,if withheld == Withheld::Sides {
            vec![&grid.rows[..],&grid.row_mids[..]] } else { vec![&grid.rows[..]] }))
            .chain(grid.column_mids.iter().map(|&a| (a,if withheld == Withheld::Sides {
                vec![&grid.row_mids[..],&grid.rows[..]] } else { vec![&grid.row_mids[..]] })))
            .collect();
        crate::util::par::map(&asks,|(angle,coordinates)| {
            let Ok(Some(entry)) = self.station(*angle) else { return };
            for c in coordinates { if self.at(*angle,&entry,c).is_err() { return } }
        });
        let mut data = Vec::with_capacity(columns);
        for &angle in &grid.columns {
            let entry = self.station(angle)?.ok_or_else(|| TraceError::Failed(KernelError::failed(format!(
                "the sheet's station at {:.4} degrees could not be traced over its rows",angle.to_degrees()))))?;
            data.push(self.at(angle,&entry,&grid.rows)?);
        }
        let mut sheet = Sheet {bands:self.bands(grid),points:Vec::new(),normals:Vec::new(),times:Vec::new(),rows,columns,
            withheld:Vec::new(),withheld_normals:Vec::new(),sites:Vec::new(),creases:Vec::new()};
        let mut hold = |f: Found,site: [usize;2]| {
            sheet.withheld.push(f.position); sheet.withheld_normals.push(f.normal); sheet.sites.push(site);
        };
        // Each mid-angle station at mid rows (the cells' centres), and at the rows (the middles
        // of the cells' sides across the columns).
        for (c,&angle) in grid.column_mids.iter().enumerate() {
            let Some(entry) = self.station(angle)? else { continue };
            for (r,f) in self.at(angle,&entry,&grid.row_mids)?.into_iter().enumerate() { hold(f,[2*r+1,2*c+1]); }
            if withheld == Withheld::Sides {
                for (r,f) in self.at(angle,&entry,&grid.rows)?.into_iter().enumerate() { hold(f,[2*r,2*c+1]); }
            }
        }
        // Each node station at mid rows: the middles of the cells' sides down the columns.
        if withheld == Withheld::Sides {
            for (c,&angle) in grid.columns.iter().enumerate() {
                let entry = self.station(angle)?.expect("a node station is traced");
                for (r,f) in self.at(angle,&entry,&grid.row_mids)?.into_iter().enumerate() { hold(f,[2*r+1,2*c]); }
            }
        }
        for r in 0..rows { for column in &data {
            sheet.points.push(column[r].position); sheet.normals.push(column[r].normal); sheet.times.push(column[r].time);
        } }
        Ok(sheet)
    }
}

/// **A swept cut's sheet, traced** (#721 F2c): the cut `name`'s cutter's contacts under `chart`
/// reach the blank `inside` describes over a band of its stations (`Cutter::reach`); its grid is
/// laid out by each row placement in turn (`Rows`) and widened until its edges leave the blank, and
/// the first placement whose fit holds (`sheet::settle`) is the sheet, its bands named by the
/// cutter's faces (`face_name` of a station's tag) and carried out of the blank
/// (`sheet::carry_out`); held to a tolerance, a fit that misses is refined where it misses.
/// Positions are millimetres, `scale` of them a model unit.
///
/// **The envelope may pass the blank in several patches** (#699: a torus rolled past a post leaves a
/// piece above its groove, bounded by contacts a third of a turn round the tube from the
/// groove's), and the material another patch bounds is parted from what the sweep removes by no
/// sheet but one laid over it: the split's cell holds both, and is judged by a few points of it. So
/// every contact in the blank that the cutter's grid finds (`Cutter::held`) lies on the sheet, or
/// on one laid over the patch it is of (`other_patch::sheet`, `Fitted::patches`), or the cut is
/// refused, saying where.
pub fn traced_sheet(name: &str,scale: f64,cutter: &Cutter,chart: Chart,inside: Inside,near: &(dyn Fn(V) -> f64+Sync),
    tolerance: Option<Tolerance>,face_name: &dyn Fn(u32,[f64;2]) -> crate::topo::FaceOrigin,say: &Say) -> Result<Fitted,Refused> {
    let mut tracer = Tracer {chart,scale,inside,unit:1.,debug:false};
    let reach = cutter.reach(&tracer).at(Stage::Reach)?;
    let mut fitted = sheet_over(name,cutter,&mut tracer,&reach,1.,near,tolerance,face_name,say)?;
    let held = cutter.held(&tracer,near,&reach).at(Stage::Reach)?;
    // (`sheet_over` sets the tracer's unit, which these are not read by)
    let tracer_at = Tracer {..tracer};
    let contacts: Vec<(V,V)> = held.iter().map(|c| (c.found.position,c.found.normal)).collect();
    // the contacts off a sheet, but those the sweep buries (`Cutter::buried`), each asked of once
    let mut buried: Vec<Option<bool>> = vec![None;held.len()];
    let mut off = |fitted: &Fitted,unit: f64| -> Result<Vec<usize>,Refused> {
        let mut left = super::sheet::left_off(fitted,&contacts,unit,tolerance);
        let asked: Vec<usize> = left.iter().copied().filter(|&i| buried[i].is_none()).collect();
        let found = cutter.buried(&tracer_at,&asked.iter().map(|&i| held[i].clone()).collect::<Vec<_>>()).at(Stage::Reach)?;
        for (&i,b) in asked.iter().zip(found) { buried[i] = Some(b) }
        left.retain(|&i| buried[i] == Some(false));
        Ok(left)
    };
    let mut apart = off(&fitted,tracer.unit)?;
    let dips = |fitted: &Fitted| -> Result<bool,Refused> {
        Ok(!super::sheet::edge_in_blank(&fitted.face,fitted.sheet.rows.max(fitted.sheet.columns),inside).at(Stage::Reach)?.is_empty())
    };
    let mut dipping = dips(&fitted)?;
    if apart.is_empty() && !dipping { return Ok(fitted) }
    // a sheet whose own edge dips into the blank between two nodes of its grid stops short of the
    // contacts past it, and parts nothing there, whether or not the cutter's grid finds one of them:
    // laid wider, it holds them where they are the same patch's
    for wider in WIDER {
        if !dipping { break }
        (say.stage)(&format!("`{name}`: its contacts run on past the sheet's edge in the blank; laid {wider} times as far out of it"));
        let Ok(laid) = sheet_over(name,cutter,&mut tracer,&reach,wider,near,tolerance,face_name,say) else { break };
        dipping = dips(&laid)?;
        let left = off(&laid,tracer.unit)?;
        if left.is_empty() && (!dipping || !apart.is_empty()) { return Ok(laid) }
        // (one that holds every contact found is let go for none but a sheet clear of the blank)
        if !apart.is_empty() { apart = left; fitted = laid; }
    }
    if apart.is_empty() { return Ok(fitted) }
    // a sheet over each other patch, from the contacts those before it leave
    let mut why = String::new();
    while fitted.patches.len()+1 < PATCHES {
        let over = format!("{name} (patch {})",fitted.patches.len()+2);
        let rest: Vec<Held> = apart.iter().map(|&i| held[i].clone()).collect();
        let (more,unit) = match super::other_patch::sheet(&over,cutter,&tracer,&rest,near,tolerance,face_name,say) {
            Ok(laid) => laid,
            Err(e) => { why = format!(" ({})",e.message); break }
        };
        let gone = off(&more,unit)?;
        let left: Vec<usize> = apart.iter().copied().filter(|i| gone.binary_search(i).is_ok()).collect();
        (say.stage)(&format!("`{over}`: holds {} of the {} contacts off the sheets before it",apart.len()-left.len(),apart.len()));
        if left.len() == apart.len() { break }
        fitted.patches.push(more.faces);
        apart = left;
        if apart.is_empty() { return Ok(fitted) }
    }
    let c = held[apart[0]].found;
    Err(Refused::at(Stage::Reach,format!("`{name}`: its contacts reach the blank at {:?} (time {:.1} degrees), apart from \
        the sheet laid over the others: an envelope passing the blank in two patches needs a sheet over each, and what one \
        alone leaves is not the body{why}",c.position.map(|x| (x*1e4).round()/1e4),c.time.to_degrees())))
}

/// The most patches of one cut a sheet each is laid over.
const PATCHES: usize = 4;

/// The sheet of the contacts `reach` runs over (`traced_sheet`), at the unit its walk gives, which the
/// tracer keeps, run `wider` times as far out of the blank as one is first.
#[allow(clippy::too_many_arguments)]
fn sheet_over(name: &str,cutter: &Cutter,tracer: &mut Tracer,reach: &super::cutter::Reach,wider: f64,
    near: &(dyn Fn(V) -> f64+Sync),tolerance: Option<Tolerance>,face_name: &dyn Fn(u32,[f64;2]) -> crate::topo::FaceOrigin,say: &Say) -> Result<Fitted,Refused> {
    let (chart,scale,inside) = (tracer.chart,tracer.scale,tracer.inside);
    let started = crate::util::clock::Instant::now();
    // the cut's own length: the faces its walk runs over at the band's middle station. A prism's
    // cut stays at unit one: its stations are millimetres along it and its crease's fan is laid
    // when the cutter is read (`CREASE_SCALE`), so its own scale is not yet the cutter's (open)
    let carrying = |angle: f64| -> Result<Loop,KernelError> {
        cutter.profile(angle)?.into_iter().find(|l| l.index_of(reach.start.face).is_some() && l.index_of(reach.end.face).is_some())
            .ok_or_else(|| KernelError::failed("no section loop carries the profile at a station of the band"))
    };
    let walked = carrying(0.5*(reach.stations[0]+reach.stations[1])).and_then(|l| l.walked(reach)).at(Stage::Reach)?;
    if cutter.revolved() { tracer.unit = walked/REFERENCE_WALK; }
    let tracer = &*tracer;
    let unit = tracer.unit;
    let width = reach.stations[1]-reach.stations[0];
    let band = if cutter.revolved() { format!("{:.1} degrees",width.to_degrees()) } else { format!("{width:.2} mm") };
    (say.stage)(&format!("`{name}`: contacts reach the blank over {band} of stations and {} profile faces, {walked:.3} mm of \
        them ({:?}: sections {:.1} s, contacts {:.1} s, {} blank queries {:.1} s)",reach.faces,
        started.elapsed(),reach.spent[0],reach.spent[1],reach.queried,reach.spent[2]));
    (say.mark)(Stage::Reach);
    // a station: the section loop carrying the reach's walk, and the window between its anchors
    let station_at = |angle: f64| -> Result<Station,TraceError> {
        let profile = carrying(angle)?.scaled(unit);
        let window = Cutter::range(&profile,reach,0.)?;
        let cutter = &cutter;
        let starts = profile.starts();
        Ok(Station {length:profile.augmented_length(),window,sample:Box::new(move |s| cutter.sample(&profile,s)),starts})
    };
    let band = Band {stations:reach.stations,radius:reach.radius,limit:cutter.station_limit()};
    let columns: std::cell::RefCell<Option<((f64,f64),Columns)>> = std::cell::RefCell::new(None);
    let widened = |placement: Rows| -> Result<(Layout,Sheet),KernelError> {
        // a curve first runs a millimetre out of the blank at unit one
        // (a band no wider than a step of its columns, one station's it may be, has no width to widen by:
        // laid wider, it is run out by that step)
        let step = COLUMN_SPACING*unit/reach.radius;
        let narrow = if width < step { (wider-1.)*step } else { 0. };
        let (mut margin,mut station_margin) = (wider*unit,wider*width*0.15+narrow);
        for _ in 0..6 {
            let layout = {
                let mut traced = columns.borrow_mut();
                if !traced.as_ref().is_some_and(|(at,_)| *at == (margin,station_margin)) {
                    *traced = Some(((margin,station_margin),tracer.columns(&station_at,band,margin,station_margin)?));
                }
                traced.as_ref().expect("traced").1.layout(placement)?
            };
            let sheet = layout.sheet(&layout.grid,Withheld::Centres)?;
            let edges = [(0..sheet.columns).map(|c| sheet.points[c]).collect::<Vec<_>>(),
                (0..sheet.columns).map(|c| sheet.points[(sheet.rows-1)*sheet.columns+c]).collect(),
                (0..sheet.rows).map(|r| sheet.points[r*sheet.columns]).collect(),
                (0..sheet.rows).map(|r| sheet.points[r*sheet.columns+sheet.columns-1]).collect()];
            let within: Vec<usize> = edges.iter().map(|e| inside(e).map(|v| v.iter().filter(|b| **b).count())).collect::<Result<_,_>>()?;
            if within.iter().any(|&n| n > 0) {
                // an edge point in the blank at a time within the declared roll is where the sheet is
                // too small; one at a time outside it is the sheet extended past the roll, which
                // widening only carries further, and that needs a sheet trimmed at the roll's limits
                let declared = chart.domain();
                let (mut late,mut early) = (None,0);
                for r in 0..sheet.rows { for c in 0..sheet.columns {
                    if !(r == 0 || r+1 == sheet.rows || c == 0 || c+1 == sheet.columns) { continue }
                    let k = r*sheet.columns+c;
                    if !inside(&[sheet.points[k]])?[0] { continue }
                    let t = sheet.times[k];
                    if t < declared[0] || t > declared[1] { late.get_or_insert((t,sheet.points[k])); } else { early += 1; }
                } }
                if early == 0 { if let Some((t,p)) = late {
                    return Err(KernelError::failed(format!("`{name}`: the sheet, extended past the declared roll, comes back into the blank at {:?} \
                        (time {:.1} degrees, the roll being {:.1} to {:.1}); it needs trimming at the roll's limits",
                        p.map(|x| (x*1e4).round()/1e4),t.to_degrees(),declared[0].to_degrees(),declared[1].to_degrees())))
                } }
                (say.stage)(&format!("`{name}`: the sheet's edge is in the blank (first row {}, last row {}, first column {}, last column {} \
                    points); widening its margins",within[0],within[1],within[2],within[3]));
                margin *= 1.6;
                // (run out by a step already, only where its own ends are what is in the blank)
                if narrow == 0. || within[2]+within[3] > 0 { station_margin *= 1.6 }
                continue
            }
            if let Some(fault) = sheet.chart_fault(inside)? { return Err(KernelError::failed(format!("`{name}`: the sheet is not one regular chart: {fault}"))) }
            (say.stage)(&format!("`{name}`: sheet {}x{}, one chart{}",sheet.rows,sheet.columns,layout.shear.said(cutter.revolved())));
            return Ok((layout,sheet))
        }
        Err(KernelError::failed(format!("`{name}`: the candidate sheet cannot be widened out of the blank")))
    };
    let mut refused: Option<Refused> = None;
    for placement in [Rows::Walk,Rows::Length] {
        let by = match placement { Rows::Walk => "walk length",Rows::Length => "length in space" };
        if let Some(refusal) = &refused { (say.stage)(&format!("{}; placing the sheet's rows by {by} instead",refusal.message)); }
        let (layout,first) = widened(placement).at(Stage::Sheet)?;
        (say.mark)(Stage::Sheet);
        let lay = |grid: &Grid| layout.sheet(grid,Withheld::Sides).map_err(KernelError::from);
        let settled = settle(name,scale,unit,first,&layout.grid,&lay,inside,near,tolerance,&format!("rows by {by}"),say)?;
        match settled {
            Ok((mut fitted,kind)) => {
                // each band named by the cutter's face that made it
                fitted.faces = fitted.named(kind,&|tag| face_name(tag,reach.stations),None,false).at(Stage::Fit)?;
                carry_out(name,&mut fitted,inside,near,tolerance.map_or(FIT_DISTANCE*unit,|t| t.fit()),say).at(Stage::Sheet)?;
                (say.stage)(&format!("`{name}`: the sheet's faces, by the cutter's: {}",
                    fitted.faces.faces().iter().map(|f| if f.name.is_empty() { "(unnamed)".to_string() } else { f.name.own().to_string() }).collect::<Vec<_>>().join(", ")));
                return Ok(fitted)
            }
            Err(refusal) => refused = Some(refusal),
        }
    }
    Err(refused.unwrap_or_else(|| Refused::at(Stage::Sheet,format!("`{name}`: no row placement was offered"))))
}

