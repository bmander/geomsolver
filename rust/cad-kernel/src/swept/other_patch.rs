//! **A sheet over another patch of the envelope** (#699): what `trace::traced_sheet` leaves off the
//! sheet it lays. A ring rolled past a post cuts its groove by one patch of its envelope and passes
//! the blank by another above it, whose contacts cross the blank through many degrees of the roll
//! while they move hardly at all along the cutter: rows laid down a station's walk, as the first
//! sheet's are, would stand on top of one another. So this one is laid by station and instant: at
//! each the cutter's place whose outward speed is nothing, the one its contacts are of.
#[allow(unused_imports)]
use crate::util::fmath::Det;
use crate::error::KernelError;
use super::cutter::{Cutter,Held,carried};
use super::sheet::{AtStage,Fitted,Grid,Refused,Say,Sheet,Stage,Tolerance,edge_dips,settle};
use super::trace::{Found,REFERENCE_WALK,Tracer};

type V = [f64;3];

/// How many places along the cutter's piece are read for where its speed is nothing.
const READ: usize = 48;
/// The nodes a patch's first grid has each way.
const NODES: usize = 24;
/// How far past its contacts a patch is laid each way, of their own extent, and how many times as far
/// it is laid in turn while an edge of it is in the blank.
const PAST: f64 = 0.25;
const WIDER: f64 = 1.6;
const WIDENINGS: usize = 6;

/// The patch's chart: a station and an instant, the instant leaned along the stations as its contacts
/// lie, and the cutter's place there, nearest the plane through theirs.
struct Chart { tag: u32,middle: f64,lean: f64,along: [f64;3],instant: f64 }

impl Chart {
    /// Of contacts at `stations` (unrolled, so that they run on).
    fn of(contacts: &[Held],stations: &[f64]) -> Chart {
        let n = contacts.len() as f64;
        let mean = |f: &dyn Fn(usize) -> f64| (0..contacts.len()).map(f).sum::<f64>()/n;
        let (time,along) = (|i: usize| contacts[i].found.time,|i: usize| contacts[i].along);
        let (a,t,f) = (mean(&|i| stations[i]),mean(&time),mean(&along));
        let of = |x: &dyn Fn(usize) -> f64,y: &dyn Fn(usize) -> f64| mean(&|i| x(i)*y(i));
        let (da,dt,df) = (|i: usize| stations[i]-a,|i: usize| time(i)-t,|i: usize| along(i)-f);
        let (aa,at,tt) = (of(&da,&da),of(&da,&dt),of(&dt,&dt));
        let lean = if aa > 0. { at/aa } else { 0. };
        // the plane nearest their places, by station and by what of the instant the lean leaves
        let left = tt-lean*at;
        let by_time = if left > 1e-9*tt { (of(&dt,&df)-lean*of(&da,&df))/left } else { 0. };
        let by_station = if aa > 0. { of(&da,&df)/aa } else { 0. };
        Chart {tag:contacts[0].tag,middle:a,lean,along:[f,by_station,by_time],instant:t}
    }
    fn time(&self,station: f64,row: f64) -> f64 { self.instant+self.lean*(station-self.middle)+row }
    fn row(&self,station: f64,time: f64) -> f64 { time-self.time(station,0.) }

    /// The contacts of one station at `rows`.
    fn column(&self,cutter: &Cutter,tracer: &Tracer,station: f64,rows: &[f64]) -> Result<Vec<Found>,KernelError> {
        let loops = cutter.profile(station)?;
        rows.iter().map(|&row| {
            let t = self.time(station,row);
            let motion = tracer.chart.path.at(t)?;
            let met = |f: f64| cutter.sample_of(&loops,self.tag,f).map(|x| carried(&x,motion,t,tracer.scale));
            let expected = self.along[0]+self.along[1]*(station-self.middle)+self.along[2]*row;
            let read: Vec<_> = (0..=READ).map(|k| { let f = k as f64/READ as f64; (f,met(f)) }).collect();
            // of the steps the speed changes sign over, the nearest to where the contacts' plane says
            read.windows(2).filter_map(|w| {
                let ((a,Some(x)),(b,Some(y))) = (w[0],w[1]) else { return None };
                ((x.1 > 0.) != (y.1 > 0.)).then(|| root(&met,[(a,x.1),(b,y.1)])).flatten()
            }).min_by(|x,y| (x.0-expected).abs().total_cmp(&(y.0-expected).abs())).map(|x| x.1)
                .ok_or_else(|| KernelError::failed(format!("no contact at station {station:.4} and time {:.2} degrees, where the patch's \
                    sheet runs on",t.to_degrees())))
        }).collect()
    }

    /// The sheet on a grid of stations and instants, withholding the contacts between its nodes: at
    /// the middle of each cell and of each of its sides.
    fn sheet(&self,cutter: &Cutter,tracer: &Tracer,grid: &Grid) -> Result<Sheet,KernelError> {
        let weave = |nodes: &[f64],mids: &[f64]| -> Vec<f64> {
            (0..nodes.len()+mids.len()).map(|i| if i & 1 == 0 { nodes[i/2] } else { mids[i/2] }).collect()
        };
        let (rows,stations) = (weave(&grid.rows,&grid.row_mids),weave(&grid.columns,&grid.column_mids));
        let read = crate::util::par::map(&stations,|&a| self.column(cutter,tracer,a,&rows)).into_iter().collect::<Result<Vec<_>,_>>()?;
        let mut sheet = Sheet {bands:vec![(0,self.tag)],points:Vec::new(),normals:Vec::new(),times:Vec::new(),rows:grid.rows.len(),
            columns:grid.columns.len(),withheld:Vec::new(),withheld_normals:Vec::new(),sites:Vec::new(),creases:Vec::new()};
        for r in 0..rows.len() { for (c,column) in read.iter().enumerate() {
            let f = column[r];
            if r & 1 == 0 && c & 1 == 0 {
                sheet.points.push(f.position); sheet.normals.push(f.normal); sheet.times.push(f.time);
            } else {
                sheet.withheld.push(f.position); sheet.withheld_normals.push(f.normal); sheet.sites.push([r,c]);
            }
        } }
        Ok(sheet)
    }
}

/// Where the speed `met` reads along the cutter is nothing between two places it has either sign at.
fn root(met: &dyn Fn(f64) -> Option<(Found,f64)>,[mut lo,mut hi]: [(f64,f64);2]) -> Option<(f64,Found)> {
    // (the secant, kept between them by halving where it stands still)
    let mut last = None;
    for k in 0..200 {
        let f = if k%3 == 2 { 0.5*(lo.0+hi.0) } else { lo.0+(hi.0-lo.0)*lo.1/(lo.1-hi.1) };
        let (found,speed) = met(f)?;
        last = Some((f,found));
        if speed == 0. || hi.0-lo.0 < 1e-14 { break }
        if (speed > 0.) == (lo.1 > 0.) { lo = (f,speed) } else { hi = (f,speed) }
    }
    last
}

/// **The sheet over the patch these contacts are of**, and the unit its own size gives (as
/// `Tracer::unit`): laid by station and instant past them all until its edges leave the blank, and
/// fitted and judged as every traced sheet is. Contacts of more than one of the cutter's faces are
/// refused, as is a sheet whose edges leave the blank nowhere within the roll: a patch that ends in
/// the blank, or meets another there.
#[allow(clippy::too_many_arguments)]
pub(crate) fn sheet(name: &str,cutter: &Cutter,tracer: &Tracer,contacts: &[Held],near: &(dyn Fn(V) -> f64+Sync),
    tolerance: Option<Tolerance>,face_name: &dyn Fn(u32,[f64;2]) -> crate::topo::FaceOrigin,say: &Say) -> Result<(Fitted,f64),Refused> {
    let (scale,inside) = (tracer.scale,tracer.inside);
    let Some(first) = contacts.first() else { return Err(Refused::at(Stage::Reach,format!("`{name}`: no contact to lay a sheet over"))) };
    if contacts.iter().any(|h| h.tag != first.tag) {
        return Err(Refused::at(Stage::Reach,format!("`{name}`: its contacts are of more than one of the cutter's faces, and no sheet is \
            laid over such a patch yet")))
    }
    let stations = unrolled(&contacts.iter().map(|h| h.station).collect::<Vec<_>>(),cutter.revolved());
    let chart = Chart::of(contacts,&stations);
    let span = |x: &dyn Fn(usize) -> f64| (0..contacts.len()).map(x).fold([f64::INFINITY,f64::NEG_INFINITY],|[l,h],v| [l.min(v),h.max(v)]);
    let (across,down) = (span(&|i| stations[i]),span(&|i| chart.row(stations[i],contacts[i].found.time)));
    let size = (0..3).map(|k| span(&|i| contacts[i].found.position[k])).map(|[l,h]| (h-l)*(h-l)).sum::<f64>().sqrt();
    if !(across[1] > across[0] && down[1] > down[0] && size > 0.) {
        return Err(Refused::at(Stage::Reach,format!("`{name}`: its {} contacts stand at one station or one instant, too few to lay a sheet over",
            contacts.len())))
    }
    let unit = size/REFERENCE_WALK;
    let declared = tracer.chart.domain();
    let (mut past,mut why) = ([[PAST;2];2],None);
    for _ in 0..=WIDENINGS {
        let even = |[l,h]: [f64;2],[a,b]: [f64;2]| -> (Vec<f64>,Vec<f64>) {
            let (l,h) = (l-a*(h-l),h+b*(h-l));
            let at = |k: f64| l+(h-l)*k/(NODES-1) as f64;
            ((0..NODES).map(|k| at(k as f64)).collect(),(0..NODES-1).map(|k| at(k as f64+0.5)).collect())
        };
        let ((rows,row_mids),(columns,column_mids)) = (even(down,past[0]),even(across,past[1]));
        let grid = Grid {rows,row_mids,columns,column_mids};
        let laid = chart.sheet(cutter,tracer,&grid).at(Stage::Sheet)?;
        // (which of its four edges, a row's or a column's first or last, has a contact in the blank)
        let mut within = [[false;2];2];
        for (k,held) in inside(&laid.points).at(Stage::Sheet)?.into_iter().enumerate() {
            if !held { continue }
            let (r,c,t) = (k/laid.columns,k%laid.columns,laid.times[k]);
            if t < declared[0] || t > declared[1] {
                return Err(Refused::at(Stage::Sheet,format!("`{name}`: its sheet runs past the roll's end in the blank, at {:?} (time {:.1} degrees)",
                    laid.points[k].map(|x| (x*1e4).round()/1e4),t.to_degrees())))
            }
            for (side,(at,n)) in [(r,laid.rows),(c,laid.columns)].into_iter().enumerate() {
                if at == 0 { within[side][0] = true }
                if at+1 == n { within[side][1] = true }
            }
        }
        let widen = |past: &mut [[f64;2];2],within: [[bool;2];2]| for (p,w) in past.iter_mut().flatten().zip(within.into_iter().flatten()) { if w { *p *= WIDER } };
        if within.iter().flatten().any(|w| *w) { widen(&mut past,within); continue }
        (say.stage)(&format!("`{name}`: {} contacts of one face over {:.4} of stations and {:.2} degrees of the roll, {size:.4} mm of the blank; its \
            sheet laid by station and instant",contacts.len(),across[1]-across[0],(down[1]-down[0]).to_degrees()));
        let lay = |grid: &Grid| chart.sheet(cutter,tracer,grid);
        let (mut fitted,kind) = settle(name,scale,unit,laid,&grid,&lay,inside,near,tolerance,"rows by instant",say)??;
        fitted.faces = fitted.named(kind,&|tag| face_name(tag,across),None,false).at(Stage::Fit)?;
        // (a dip between two nodes, however little, leaves the sheet hanging in the blank, parting nothing)
        if !edge_dips(&fitted.face,near) { return Ok((fitted,unit)) }
        why = Some(());
        widen(&mut past,[[true;2];2]);
    }
    Err(Refused::at(Stage::Sheet,format!("`{name}`: its sheet's edge stays in the blank{}: the patch ends there, or meets another",
        if why.is_some() { " between its nodes" } else { "" })))
}

/// Stations round a turn as they run on past it: from after the widest stretch of the turn with none.
fn unrolled(stations: &[f64],round: bool) -> Vec<f64> {
    use std::f64::consts::TAU;
    if !round { return stations.to_vec() }
    let mut sorted: Vec<f64> = stations.iter().map(|a| a.rem_euclid(TAU)).collect();
    sorted.sort_by(f64::total_cmp);
    let n = sorted.len();
    let after = |i: usize| if i+1 < n { sorted[i+1]-sorted[i] } else { sorted[0]+TAU-sorted[i] };
    let widest = (0..n).fold(n-1,|w,i| if after(i) > after(w) { i } else { w });
    let start = sorted[(widest+1)%n];
    stations.iter().map(|a| { let a = a.rem_euclid(TAU); if a < start { a+TAU } else { a } }).collect()
}
