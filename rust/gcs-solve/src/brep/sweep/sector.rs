//! A body built as one sector (docs/native-speed-plan.md, by this kernel alone): where every
//! swept cut is a turn of one placement about one axis and the blank reads alike under that turn,
//! the blank between a side through the gaps the cuts leave (`solid::sector`) and that side turned
//! by a pitch, cut by the placements that fall in it, its cells judged by the material field, and
//! the material cell returned to be patterned round the axis (`brep::pattern`).
#[allow(unused_imports)]
use crate::fmath::Det;
use super::Say;
use super::sheet::{Fitted,surface_grid};
use crate::brep::boolean::split;
use crate::brep::geom::Rigid;
use crate::brep::props::volume;
use crate::brep::query::{interior,thickest};
use crate::brep::topo::Brep;
use crate::envelope::Motion;
use crate::brep::Kind;
use crate::model::Sketch;
use crate::solid::cad::{self,StaticRecipe};
use crate::solid::contracts;
use crate::solid::sector::{self,Boundary,Frame,Slices,SPLIT_TOL,blank_from,keyed,sphere_centres,split_by};
use crate::solid::{MaterialField,Millimetres,ProbeState};
use crate::space::{distance,dot,norm,scale,sub};

type V = [f64;3];

/// The side's grid across its slices, and how finely the built side is read back (the native
/// host's sector too).
pub const COLUMNS: usize = 9;
pub const READ_BACK: usize = 4;
/// The least clearance the side keeps from every cut beyond twice the sheets' fit error (mm).
pub const MARGIN: f64 = 0.05;
/// The most points of the side the material field is asked about.
pub const PROBES: usize = 160;

/// The sector: its material, and the turn that patterns it (`count` copies a `pitch` apart about
/// the line through `origin`, mm, along `axis`). `keys`: for each sweep, the key of the placement
/// (`cad::SweptCut::key`) whose cut stands in the sector and, in order, of those standing one
/// pitch on, two, and so on round: what each copy's cut faces are named under.
pub struct Sector { pub piece: Brep,pub origin: V,pub axis: V,pub count: usize,pub pitch: f64,pub keys: Vec<Vec<String>> }

impl Sector {
    /// The key under which copy `k` of a pattern turning the sector by `step` a copy names what the
    /// sector names under `key`: the placement standing there; none for a face of no cut.
    pub fn key_of(&self,key: &str,k: usize,step: f64) -> Option<&str> {
        let round = self.keys.iter().find(|round| round[0] == key)?;
        let k = k % self.count;
        Some(&round[if step < 0. { (self.count-k) % self.count } else { k }])
    }
}

/// A placement's rigid motion in millimetres.
pub(crate) fn placed(pose: Motion,scale: f64) -> Rigid { Rigid::from_rows(&cad::placement_matrix(pose,scale)) }

/// The sweeps of the body's recipe that are not among `distinct`: a body mixing a closed sweep with
/// sheets builds the sheets' cut first (`planned`), and its cells are judged by the field of what
/// those sweeps leave, the closed sweeps' cut not yet made.
fn left_out(recipe: &StaticRecipe,distinct: &[usize]) -> std::collections::BTreeSet<usize> {
    recipe.sweeps.iter().map(|c| c.swept).filter(|s| !distinct.contains(s)).collect()
}

/// One cell judged: its volume, its deepest interior sample and how far about it is asked, its index.
struct Cell { index: usize,point: V,clear: f64,volume: f64 }

/// How far about a sample a field is asked, `boundary` its distance from its cell's boundary: half
/// that, at most 0.05 mm.
fn about(boundary: f64) -> f64 { (boundary*0.5).min(0.05) }

/// Cells of the given volumes judged by the material field at their interior samples (points with
/// a lower bound on their distance from the cell's boundary, deepest first): every sample far
/// enough from its cell's boundary is probed, at half that distance (at most 0.05 mm), and all of a
/// cell's must agree. An unresolved probe or a cell reading both ways refuses.
fn judge(volumes: &[f64],sampled: Vec<Vec<(V,f64)>>,field: &Millimetres<MaterialField>) -> Result<(Vec<Cell>,Vec<Cell>),String> {
    let (mut kept,mut removed) = (Vec::new(),Vec::new());
    let asked: Vec<(V,f64)> = sampled.iter().flatten().map(|&(p,b)| (p,about(b))).filter(|&(_,d)| d > 1e-4).collect();
    let answers = crate::par::indices_with(asked.len(),|| field.evaluator(cad::POSE_CACHE),|material,i| {
        let (point,distance) = asked[i];
        material.ball(point,distance)
    });
    let mut answers = answers.into_iter();
    for (k,(&volume,samples)) in volumes.iter().zip(sampled).enumerate() {
        if samples.is_empty() { return Err(format!("a cell of volume {volume} has no interior sample")) }
        let cell = Cell {index:k,point:samples[0].0,clear:about(samples[0].1),volume};
        let mut verdict: Option<(bool,V)> = None;
        let deepest = samples[0];
        for (point,boundary) in samples {
            if about(boundary) <= 1e-4 { continue }
            let probe = answers.next().expect("an answer a probe asked")?;
            let inside = match probe {
                ProbeState::InteriorBall => true,
                ProbeState::ExteriorBall => false,
                state => return Err(format!("the material at {point:?} ({boundary:.3} mm from a cell boundary) is {state:?}")),
            };
            match verdict {
                None => verdict = Some((inside,point)),
                Some((previous,at)) if previous != inside => return Err(format!("a cell of volume {} reads both material and removed: \
                    a sheet did not separate it (at {:?} and {:?})",cell.volume,at.map(|x| (x*1e4).round()/1e4),point.map(|x| (x*1e4).round()/1e4))),
                _ => {}
            }
        }
        match verdict {
            Some((true,_)) => kept.push(cell),
            Some((false,_)) => removed.push(cell),
            None => return Err(format!("a cell of volume {} has no sample clear of its boundary (the deepest {:.1e} mm in, at {:?})",
                cell.volume,deepest.1,deepest.0.map(|x| (x*1e4).round()/1e4))),
        }
    }
    Ok((kept,removed))
}

/// How thick `cell` is where it is thickest, where two different sweeps cut its faces, `swept` the
/// sweep a face's solid is a placement of: asked of no other, a sliver between two placements of one
/// sweep among them.
pub fn wedge(cell: &Brep,swept: impl Fn(&str) -> Option<usize>) -> Result<Option<f64>,String> {
    let cuts: std::collections::BTreeSet<usize> = cell.faces().iter().filter_map(|f| swept(&f.name.solid)).collect();
    (cuts.len() > 1).then(|| thickest(cell,WEDGE_SAG).map_err(String::from)).transpose()
}

/// Which of the removed `cells` more than one placement of sweep `swept` removes (#1864), each
/// placement's own field asked at the cell's deepest sample.
fn crossed(sk: &Sketch,recipe: &StaticRecipe,swept: usize,scale_mm: f64,cells: &[Cell]) -> Result<Vec<bool>,String> {
    let field = Millimetres::<MaterialField>::read(sk,swept,cad::AXIS_TOLERANCE)?;
    let back: Vec<Rigid> = recipe.sweeps.iter().filter(|c| c.swept == swept).map(|c| placed(c.pose,scale_mm).inverse()).collect();
    let n = back.len();
    let held = crate::par::indices_with(cells.len()*n,|| field.evaluator(cad::POSE_CACHE),|sweep,i| {
        let c = &cells[i/n];
        match sweep.ball(back[i%n].point(c.point),c.clear)? {
            ProbeState::InteriorBall => Ok(true),
            ProbeState::ExteriorBall => Ok(false),
            state => Err(format!("what a placement of the sweep removes within {:.4} mm of {:?}, inside a cell, is {state:?}",c.clear,c.point)),
        }
    }).into_iter().collect::<Result<Vec<bool>,String>>()?;
    Ok(held.chunks(n).map(|by| by.iter().filter(|&&h| h).count() > 1).collect())
}

/// `cells` as the cell contract reads them, one under its floor with its thickness (`wedge`).
fn measured(split: &[Brep],cells: &[Cell],recipe: &StaticRecipe) -> Result<Vec<contracts::CellVolume>,String> {
    cells.iter().map(|c| {
        let wedge = if c.volume < contracts::LEAST_CELL {
            wedge(&split[c.index],|key| recipe.sweeps.iter().find(|s| s.key == key).map(|s| s.swept))?
        } else { None };
        Ok(contracts::CellVolume {volume:c.volume,point:c.point,wedge,shared:false})
    }).collect()
}

/// The sag a small cell is meshed at for its thickness (mm): taken off what is read, so far under
/// the bar of any fit asked for.
const WEDGE_SAG: f64 = 1e-4;

/// What a sector is cut from once its premises hold: the placements' turn, the two sides, a sheet
/// of each sweep placed in the sector, and the body's material field.
pub struct Premises { frame: Frame,n: usize,pitch: f64,across: f64,side: Brep,other: Brep,tools: Vec<Brep>,keys: Vec<Vec<String>>,
    body_field: Millimetres<MaterialField> }

/// Whether `body` can be built as one sector, and what it is cut from, or why not — the placements
/// not turns of one about one axis, the blank not alike under the turn, no side clear of the cuts
/// through their gaps, a side the field reads as removed. `sheets` are the distinct sweeps' fitted
/// sheets in the order of `distinct`; `blank` the static blank (mm), `field` its analytic field, whose
/// scale the placements' motions are read by.
#[allow(clippy::too_many_arguments)]
pub fn premises(sk: &Sketch,body: usize,recipe: &StaticRecipe,blank: &Brep,field: &Millimetres<MaterialField>,distinct: &[usize],
    sheets: &[Fitted],say: &Say) -> Result<Premises,String> {
    let started = crate::clock::Instant::now();
    let scale_mm = field.scale();
    let sweeps: Vec<Vec<_>> = distinct.iter().map(|&s| recipe.sweeps.iter().filter(|c| c.swept == s).collect()).collect();
    let poses: Vec<Vec<Motion>> = sweeps.iter().map(|c| c.iter().map(|c| c.pose).collect()).collect();
    let (lo,hi) = blank.bounds();
    let bounds = [lo,hi];
    let size = distance(lo,hi);
    let indexing = sector::indexing(&poses,size/scale_mm)?;
    let n = indexing.count;
    let frame = Frame::new(indexing.origin.map(|x| x*scale_mm),indexing.axis);
    let mm = |m: Motion,p: V| m.point(p.map(|x| x/scale_mm)).map(|x| x*scale_mm);
    let inside = |p: V| field.value(p) < 0.;
    // the blank reads alike under one pitch's turn, at points spread over its box
    let turn = indexing.turn(1);
    let mut rng = crate::rng::Rng::new(0x5ec7);
    for _ in 0..256 {
        let p: V = std::array::from_fn(|k| rng.uniform(bounds[0][k],bounds[1][k]));
        let (a,b) = (field.value(p),field.value(mm(turn,p)));
        if (a-b).abs() > 1e-9*size { return Err(format!("the blank does not read alike turned by one pitch (at {p:?}, {a} against {b})")) }
    }
    // each sweep's contacts in the blank at its first placement
    let cuts: Vec<Vec<V>> = sheets.iter().enumerate()
        .map(|(k,s)| s.sheet.points.iter().chain(&s.sheet.withheld).map(|&p| mm(poses[k][0],p)).filter(|&p| inside(p)).collect()).collect();
    let all: Vec<V> = cuts.iter().flatten().copied().collect();
    let mut candidates: Vec<Slices> = sphere_centres(&recipe.recipe,frame,size).into_iter().map(Slices::Spheres).collect();
    candidates.push(Slices::Planes);
    let chosen = Boundary::choose(&indexing,&all,&candidates)?;
    let fit = sheets.iter().map(|s| s.error).fold(0.,f64::max);
    let margin = MARGIN+2.*fit;
    (say.stage)(&format!("the sector: {n} placements a {:.4} degree pitch apart; its side sliced by {}, {:.4} mm clear of the cuts' \
        {} contacts at least (against {margin:.4} mm)",indexing.pitch().to_degrees(),
        match chosen.slices { Slices::Spheres(_) => "spheres about the axis",Slices::Planes => "planes square to the axis" },chosen.clearance,all.len()));
    if chosen.clearance < margin {
        return Err(format!("the cuts leave a gap of {:.4} mm between neighbours at least, under the {margin:.4} mm the side keeps",chosen.clearance))
    }
    // the placements whose cuts fall in the sector: one of each sweep
    let (mut tools,mut keys) = (Vec::new(),Vec::new());
    for (k,points) in cuts.iter().enumerate() {
        let sectors: std::collections::BTreeSet<usize> = points.iter().map(|&p| chosen.sector(p)).collect();
        let [first] = sectors.iter().copied().collect::<Vec<_>>()[..] else {
            return Err(format!("the cut of `{}` lies in {} sectors",sk.solids[distinct[k]].name,sectors.len()))
        };
        let index = (n-first) % n;
        let standing = |index: usize| indexing.indices[k].iter().position(|&i| i == index).ok_or("no placement in the sector");
        let j = standing(index)?;
        keys.push((0..n).map(|t| standing((index+t) % n).map(|j| sweeps[k][j].key.clone())).collect::<Result<Vec<_>,_>>()?);
        tools.push(keyed(sheets[k].faces.moved(&placed(poses[k][j],scale_mm)),&sweeps[k][j].key));
    }
    // the side, built and read back against the gaps and the material field
    let (s,w) = sector::section_span(frame,chosen.slices,bounds,&inside)?;
    let (grid,rows) = chosen.grid(s,w,COLUMNS);
    let side = crate::brep::build::sheet(crate::brep::nurbs::interpolate_net(&grid,rows,COLUMNS,crate::brep::nurbs::Parametrization::ChordLength)
        .ok_or("the side's grid could not be interpolated")?)?;
    let read: Vec<V> = surface_grid(&side,READ_BACK*rows,READ_BACK*COLUMNS).into_iter().map(|(p,_)| p).filter(|&p| inside(p)).collect();
    let clear = chosen.clearance_of(&read)?;
    if clear < margin { return Err(format!("the side as built passes {clear:.4} mm from a cut, under {margin:.4} mm")) }
    let body_field = Millimetres::<MaterialField>::read_less(sk,body,cad::AXIS_TOLERANCE,&left_out(recipe,distinct))?;
    let radius = margin/2.;
    let deep: Vec<V> = read.iter().copied().filter(|&p| field.value(p) < -radius).collect();
    let step = deep.len().div_ceil(PROBES).max(1);
    let probed_at: Vec<V> = deep.iter().copied().step_by(step).collect();
    let probes = crate::par::indices_with(probed_at.len(),|| body_field.evaluator(cad::POSE_CACHE),|material,i| {
        material.ball(probed_at[i],radius)
    });
    for (&p,probe) in probed_at.iter().zip(probes) {
        if probe? != ProbeState::InteriorBall {
            return Err(format!("the material field reads the side at {:?} as not material",p.map(|x| (x*1e3).round()/1e3)))
        }
    }
    (say.stage)(&format!("the side: {rows}x{COLUMNS} nodes, read back {clear:.4} mm clear of the cuts at {} points in the blank, \
        {} of them material by the field ({:?})",read.len(),probed_at.len(),started.elapsed()));
    let other = side.moved(&placed(turn,scale_mm));
    // the blank made again about the axis, its faces' parameters starting opposite the sector
    let across = chosen.angle_at((chosen.span[0]+chosen.span[1])/2.)+indexing.pitch()/2.+std::f64::consts::PI;
    Ok(Premises {frame,n,pitch:indexing.pitch(),across,side,other,tools,keys,body_field})
}

/// The sector its premises describe: the blank made about the axis, split by the two sides into the
/// sector and it by the sheets, its cells judged by the material field and the one material cell kept.
pub fn construct(recipe: &StaticRecipe,distinct: &[usize],premises: Premises,bar: f64,say: &Say) -> Result<Sector,String> {
    let Premises {frame,n,pitch,across,side,other,tools,keys,body_field} = premises;
    let clock = crate::clock::Instant::now();
    let turned = blank_from(&recipe.recipe,frame.origin,frame.axis,frame.radial(across))?;
    let whole = volume(&turned);
    let halves = split(&turned,&side.joined(&other),SPLIT_TOL)?;
    let volumes: Vec<f64> = halves.iter().map(volume).collect();
    let share = whole/n as f64;
    let Some(wedge) = halves.iter().zip(&volumes).find(|(_,v)| (*v-share).abs() <= 1e-5*whole).map(|(c,_)| c.clone()) else {
        return Err(format!("the sides split the blank ({whole:.6} mm³) into {} cells of {volumes:.6?} mm³, none its {share:.6} mm³ share",
            halves.len()))
    };
    if halves.len() != 2 { return Err(format!("the sides split the blank into {} cells, not two",halves.len())) }
    let (count,size) = (tools.len(),wedge.size());
    let (mut cells,_) = split_by(vec![wedge],&tools.into_iter().map(|t| { let b = t.bounds(); (t,b) }).collect::<Vec<_>>(),1e-3*size)?;
    for c in &cells { c.check(1e-6).map_err(|e| format!("a cell of the split is invalid: {e}"))?; }
    let volumes: Vec<f64> = cells.iter().map(volume).collect();
    (say.stage)(&format!("split the blank by the sides into the sector of {share:.6} mm³, and it by {} sheets into {} cells ({:?})",
        count,cells.len(),clock.elapsed()));
    (say.mark)(crate::solid::export::Stage::Split);
    let clock = crate::clock::Instant::now();
    let sampled = crate::par::map(&cells,|c| interior(c,4)).into_iter().collect::<Result<Vec<_>,_>>()?;
    let (kept,removed) = judge(&volumes,sampled,&body_field)?;
    (say.stage)(&format!("classified {} material and {} removed cells ({:?})",kept.len(),removed.len(),clock.elapsed()));
    let measured = |of: &[Cell]| measured(&cells,of,recipe);
    contracts::cells(&measured(&kept)?,&measured(&removed)?,&vec![1;distinct.len()],bar)?;
    (say.mark)(crate::solid::export::Stage::Classify);
    let [kept] = &kept[..] else { return Err(format!("{} cells of the sector are material: this kernel does not unite them",kept.len())) };
    let mut ed = cells.swap_remove(kept.index).edit();
    ed.measure_tolerances();
    let piece = ed.finish();
    Ok(Sector {piece,origin:frame.origin,axis:frame.axis,count:n,pitch,keys})
}

/// A body whose premises for a sector do not hold, built whole: the blank split by every placement of
/// every sheet that reaches it, the cells judged by the material field and the material ones kept
/// (`lumps`). `sheets` and `distinct` as for `premises`.
#[allow(clippy::too_many_arguments)]
pub fn whole(sk: &Sketch,body: usize,recipe: &StaticRecipe,blank: &Brep,distinct: &[usize],sheets: &[Fitted],scale_mm: f64,bar: f64,say: &Say)
    -> Result<Brep,String> {
    let clock = crate::clock::Instant::now();
    let (lo,hi) = blank.bounds();
    let placements: Vec<usize> = distinct.iter().map(|&s| recipe.sweeps.iter().filter(|c| c.swept == s).count()).collect();
    let mut tools = Vec::new();
    for (k,&s) in distinct.iter().enumerate() {
        for cut in recipe.sweeps.iter().filter(|c| c.swept == s) {
            for faces in std::iter::once(&sheets[k].faces).chain(&sheets[k].parted).chain(&sheets[k].patches) {
                let tool = keyed(faces.moved(&placed(cut.pose,scale_mm)),&cut.key);
                let (a,b) = tool.bounds();
                if (0..3).all(|i| a[i] <= hi[i] && b[i] >= lo[i]) { tools.push((tool,(a,b))); }
            }
        }
    }
    // a solid of revolution made again with its seams opposite the cuts, as a sector's blank is: a
    // sheet across a face's seam is a split this kernel does not finish
    let read = &recipe.recipe;
    let blank = match read.meridian([1.,0.,0.]) {
        Ok((_,origin,axis)) => {
            let centres: Vec<V> = tools.iter().map(|(_,(a,b))| std::array::from_fn(|k| (a[k]+b[k])/2.)).collect();
            let c: V = std::array::from_fn(|k| centres.iter().map(|p| p[k]).sum::<f64>()/centres.len().max(1) as f64);
            let a = scale(axis,1./norm(axis));
            let r = sub(sub(c,origin),scale(a,dot(sub(c,origin),a)));
            if norm(r) > 1e-9*blank.size() { blank_from(&read,origin,a,scale(r,-1./norm(r)))? } else { blank.clone() }
        }
        Err(e) if e.kind == Kind::Refused => blank.clone(),
        Err(e) => return Err(e.into()),
    };
    // the blank split by every sheet; one of stretches that cross where a characteristic parts at a
    // concave corner, their edges there in the blank, split by all at once on one arrangement (#721
    // F1d), its bounded cells judged as the splits' are, so each stretch is trimmed against the next
    let (cells,widest) = if sheets.iter().any(|s| !s.parted.is_empty() || !s.patches.is_empty()) {
        let refs: Vec<&Brep> = tools.iter().map(|(t,_)| t).collect();
        let complex = crate::brep::boolean::arrangement_within(&blank,&refs,crate::brep::swept::sector::SPLIT_TOL)?;
        // a patch's sheet parts what it bounds alone, and one that ends in the blank parts nothing, with
        // nothing to say so: the cell holds both sides of it, and is judged by a few points (#699)
        if sheets.iter().any(|s| !s.patches.is_empty()) {
            if let Some(p) = loose(&complex.b) {
                return Err(format!("a sheet of the sweep's several patches ends in the blank at {:?}, and parts nothing there",
                    p.map(|x| (x*1e4).round()/1e4)))
            }
        }
        // (each cell its own selection: a sheet's end in it, the same cell either side, bounds nothing)
        let cells = complex.bounded()?.map(|c| crate::brep::boolean::selection(&complex,&|x| x == c)).collect::<Result<Vec<_>,_>>()?;
        (cells,tools.len())
    } else { split_by(vec![blank.clone()],&tools,1e-3*blank.size())? };
    for c in &cells { c.check(1e-6).map_err(|e| format!("a cell of the split is invalid: {e}"))?; }
    let volumes: Vec<f64> = cells.iter().map(volume).collect();
    (say.stage)(&format!("split the blank of {:.6} mm³ by {} placed sheets, {} at once at most, into {} cells ({:?})",volume(&blank),
        tools.len(),widest,cells.len(),clock.elapsed()));
    (say.mark)(crate::solid::export::Stage::Split);
    let clock = crate::clock::Instant::now();
    let body_field = Millimetres::<MaterialField>::read_less(sk,body,cad::AXIS_TOLERANCE,&left_out(recipe,distinct))?;
    let sampled = crate::par::map(&cells,|c| interior(c,4)).into_iter().collect::<Result<Vec<_>,_>>()?;
    let (kept,removed) = judge(&volumes,sampled,&body_field)?;
    (say.stage)(&format!("classified {} material and {} removed cells ({:?})",kept.len(),removed.len(),clock.elapsed()));
    let measured = |of: &[Cell]| measured(&cells,of,recipe);
    let mut cut = measured(&removed)?;
    // one sweep whose placements cross in the blank parts what they share from what each cuts alone
    if let ([s],[n]) = (distinct,&placements[..]) {
        if removed.len() > *n {
            for (c,shared) in cut.iter_mut().zip(crossed(sk,recipe,*s,scale_mm,&removed)?) { c.shared = shared; }
        }
    }
    contracts::cells(&measured(&kept)?,&cut,&placements,bar)?;
    (say.mark)(crate::solid::export::Stage::Classify);
    let mut material: Vec<Option<Brep>> = cells.into_iter().map(Some).collect();
    lumps(kept.iter().filter_map(|c| material[c.index].take()).collect())
}

/// A point of an edge one side of one face alone bounds, where a boundary has one: a sheet's end.
fn loose(b: &Brep) -> Option<V> {
    let mut used = vec![0_usize;b.edges().len()];
    for c in b.faces().iter().flat_map(|f| f.loops.iter().flatten()) { used[c.edge.index()] += 1; }
    b.edges().iter().zip(used).find(|(_,n)| *n == 1).map(|(e,_)| e.point(0.5*(e.t[0]+e.t[1]),b.vertices()))
}

/// How finely two lumps are meshed for the gap between them to be proved, of the smaller's size: a
/// gap as narrow as the first reads nought by it is asked again by the next.
const APART: [f64;3] = [1e-3,1e-4,1e-5];

/// **The material cells as the one body they are**: a cell alone as it stands, and several, where the
/// cut parts what it leaves, as many lumps of one solid, each pair of them proved apart (`apart`).
/// Two that meet would be one lump with a wall through it, or two on one edge: refused.
pub fn lumps(cells: Vec<Brep>) -> Result<Brep,String> {
    let mut parts = cells.into_iter();
    let first = parts.next().ok_or("no cell of the body is material")?;
    let rest: Vec<Brep> = parts.collect();
    if rest.is_empty() {
        let mut ed = first.edit();
        ed.measure_tolerances();
        return Ok(ed.finish())
    }
    let all: Vec<&Brep> = std::iter::once(&first).chain(&rest).collect();
    let least = all.iter().map(|b| b.size()).fold(f64::INFINITY,f64::min);
    let mut open: Vec<[usize;2]> = (0..all.len()).flat_map(|i| (0..i).map(move |j| [j,i])).collect();
    for fine in APART {
        let read = crate::par::map(&all,|b| crate::brep::facets::strays(b,fine*least,crate::brep::export::ANGULAR))
            .into_iter().collect::<Result<Vec<_>,_>>()?;
        let mut left = Vec::new();
        for [i,j] in open {
            let gap = crate::brep::apart::faces_gap((&read[i].0,&read[i].1),(&read[j].0,&read[j].1))
                .map_err(|kind| format!("{} cells of the body are material, not proved apart: {kind} has no proved bound",all.len()))?;
            if gap <= 0. { left.push([i,j]) }
        }
        open = left;
        if open.is_empty() { break }
    }
    if !open.is_empty() {
        return Err(format!("{} cells of the body are material and {} pairs of them meet, or are not proved apart: this kernel does not \
            unite them",all.len(),open.len()))
    }
    let mut ed = first.edit();
    for part in &rest { ed.join(part); }
    ed.measure_tolerances();
    Ok(ed.finish_checked(1e-6)?)
}
