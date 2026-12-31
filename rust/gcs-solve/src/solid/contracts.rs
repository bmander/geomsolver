//! The contracts a constructed body's pieces answer to before its field agreement is asked
//! (`agreement.rs`): judgements about geometry a kernel produced, made here so every host
//! judges alike. A host measures (triangles, cell volumes) and the core decides.
use crate::space::{sub,cross,norm};

type V = [f64;3];

/// A triangle under this many square millimetres is microscopic.
pub const TINY_AREA: f64 = 1e-6;
/// More microscopic triangles than this in one millimetre cube is a crumpled or folded patch,
/// not a tessellator meeting a short edge.
pub const MOST_TINY: usize = 100;

/// The microscopic triangles of a mesh (millimetres): how many, their area, and the box of
/// their first corners.
#[derive(Clone,Copy,Debug)]
pub struct TinyTriangles {
    pub count: usize,pub area: f64,pub low: V,pub high: V,pub total: usize,
    /// The area under which a triangle counted (mm²), and the most of them in any one
    /// millimetre cube, with that cube's least corner.
    pub under: f64,pub densest: usize,pub at: V,
}

/// The mesh contract's measure over a mesh in model units at `scale` millimetres a unit.
pub fn tiny_triangles(vertices: &[V],triangles: &[[u32;3]],scale: f64) -> TinyTriangles {
    tiny_triangles_under(vertices,triangles,scale,TINY_AREA)
}

/// The same, a triangle counting as microscopic under `under` square millimetres.
pub fn tiny_triangles_under(vertices: &[V],triangles: &[[u32;3]],scale: f64,under: f64) -> TinyTriangles {
    let (mut count,mut area,mut low,mut high) = (0,0.,[f64::INFINITY;3],[f64::NEG_INFINITY;3]);
    let mut cubes: std::collections::BTreeMap<[i64;3],usize> = Default::default();
    for t in triangles {
        let [a,b,c] = t.map(|i| vertices[i as usize].map(|x| x*scale));
        let size = 0.5*norm(cross(sub(b,a),sub(c,a)));
        if size >= under { continue; }
        count += 1; area += size;
        for k in 0..3 { low[k] = low[k].min(a[k]); high[k] = high[k].max(a[k]); }
        *cubes.entry(a.map(|x| x.floor() as i64)).or_default() += 1;
    }
    let (at,densest) = cubes.into_iter().max_by_key(|(_,n)| *n).map_or(([0.;3],0),|(k,n)| (k.map(|x| x as f64),n));
    TinyTriangles {count,area,low,high,total:triangles.len(),under,densest,at}
}

impl TinyTriangles {
    /// The mesh contract: no cluster of microscopic triangles (under a square micrometre, or held
    /// to a tolerance a square a tenth of the mesher's deflection on a side). A few come of a
    /// tessellator meeting a short edge or a gently curved one (an ear of three boundary points),
    /// along every trimmed edge of every tooth, so a gear's count grows with its teeth; more than
    /// `MOST_TINY` in one millimetre cube is a crumpled or folded patch of surface, where the
    /// gear's first folded sheet put eighteen thousand, whatever a probe sampled by area happens
    /// to find there.
    pub fn clustered(&self) -> Result<(),String> {
        if self.densest > MOST_TINY {
            return Err(format!("the mesh has {} triangles under {:.1e} mm² within the millimetre cube at {:?} ({} in all, {:.2e} mm²): \
                a crumpled or folded patch of surface",self.densest,self.under,self.at,self.count,self.area));
        }
        Ok(())
    }
}

/// A cell of a blank's partition as the cell contract reads it: its volume (mm³) and a point
/// inside it (mm); asked of a cell under the floor that two different sweeps bound, how
/// thick it is where it is thickest (mm, a ball it holds); and, asked where one sweep parts more
/// cells than it is placed times, whether more than one of its placements removes it.
#[derive(Clone,Copy,Debug)]
pub struct CellVolume { pub volume: f64,pub point: V,pub wedge: Option<f64>,pub shared: bool }

/// No cell of a partition may be smaller than this (mm³), a sliver of near-tangent surfaces, but
/// one shown to be the drawing's own (`cells`).
pub const LEAST_CELL: f64 = 1e-3;

/// The cell contract after classification: one removed cell per placement of each sweep, the
/// cells of one sweep congruent (its placements are rigid copies, so a cell that differs was
/// cut by something else: a neighbour, a tangent face), and no cell below a size floor (a
/// sliver the kernel made of near-tangent surfaces). **A small cell of the geometry's own, shown to
/// be so, is none** (#904 A1): a second cut that runs out inside the first's face leaves a wedge
/// between them however well the two are fitted. It is shown by three facts: the field reads it
/// removed, two different sweeps bound it, and it is thicker somewhere than twice `bar`, the fit's
/// (mm): two sheets that ought to coincide stand no further apart than that. A cell kept is refused
/// under the floor whatever it is. The removed volumes are compared as a
/// set, since a cell does not say which placement cut it; a body whose placements cut unequal
/// amounts from an asymmetric blank would need them told apart first.
///
/// `placements` holds each sweep's count. Several sweeps placed at the same indices (a crown
/// and a relief beside it) cut each other's cells: their removed cells then fall into
/// congruence classes of one cell per index each, however many classes the sheets' crossings
/// make. Sweeps placed different numbers of times are not told apart and are refused.
///
/// **One sweep whose placements cross in the blank cuts more cells than it is placed times** (#1864):
/// where neighbouring tooth spaces meet above a tooth cut to a point, what both remove is a cell of
/// its own (`CellVolume::shared`). What one placement alone removes is still one cell a placement,
/// alike; and what several do falls into classes of one cell an index, as two sweeps' crossings do.
/// More cells than that of one placement's own are a cut parted by a meeting traced twice, refused
/// where the least of them is.
pub fn cells(kept: &[CellVolume],removed: &[CellVolume],placements: &[usize],bar: f64) -> Result<(),String> {
    let small = |c: &&CellVolume| c.volume < LEAST_CELL;
    let shown = |c: &&CellVolume| c.wedge.is_some_and(|thick| thick > 2.*bar);
    if let Some(cell) = kept.iter().filter(small).chain(removed.iter().filter(small).filter(|c| !shown(c))).next() {
        return Err(format!("the split left a cell of {:.3e} mm³, under the {LEAST_CELL} mm³ floor, near {:?}",
            cell.volume,cell.point.map(|x| (x*1e3).round()/1e3)));
    }
    let [each,..] = placements else { return Err("a split with no sweep".into()) };
    if placements.iter().any(|n| n != each) {
        return Err(format!("the sweeps are placed {placements:?} times: a cell contract needs one count"));
    }
    if placements.len() == 1 {
        let own: Vec<&CellVolume> = removed.iter().filter(|c| !c.shared).collect();
        let shared = removed.len()-own.len();
        if own.len() != *each {
            let several = if shared > 0 { format!(", {shared} of them cut by more than one") } else { String::new() };
            let near = own.iter().filter(|_| own.len() > *each).min_by(|a,b| a.volume.total_cmp(&b.volume)).map_or(String::new(),|c|
                format!(": the least of {:.6} mm³ near {:?}",c.volume,c.point.map(|x| (x*1e3).round()/1e3)));
            return Err(format!("the split removed {} cells for {each} placements{several}{near}",removed.len()));
        }
        let classes = alike(own.iter().map(|c| c.volume).collect());
        if classes.len() > 1 {
            return Err(format!("the removed cells are not congruent: {:.6} to {:.6} mm³",classes[0][0],
                classes.last().unwrap().last().unwrap()));
        }
    }
    let classes = alike(removed.iter().filter(|c| placements.len() > 1 || c.shared).map(|c| c.volume).collect());
    if let Some(class) = classes.iter().find(|c| c.len() != *each) {
        return Err(format!("the split removed {} cells in {} classes for {} placements of {} sweeps: {} of {:.6} mm³",
            removed.len(),classes.len(),each,placements.len(),class.len(),class[0]));
    }
    Ok(())
}

/// `volumes` in classes of like ones, least first.
fn alike(mut volumes: Vec<f64>) -> Vec<Vec<f64>> {
    volumes.sort_by(f64::total_cmp);
    let mut classes: Vec<Vec<f64>> = Vec::new();
    for v in volumes {
        match classes.last_mut() {
            Some(class) if v <= class[0]*(1.+1e-4) => class.push(v),
            _ => classes.push(vec![v]),
        }
    }
    classes
}
