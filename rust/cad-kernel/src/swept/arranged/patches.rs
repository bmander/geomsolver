//! Arrange a signed envelope on the faces of boxes. A crossing is
//! identified by its directed grid line and interval. A seam is the
//! same pair of crossings on either side of a box face. Collect
//! connected cycles separately, even in the same box. The dual of each
//! crossing is a four-sided spline patch with those seams as boundaries.
use crate::geom::{Surface,Frame,Curve};
use crate::nurbs::{BSpline,Net};
use crate::topo::{Brep,Pcurve,Face};
use crate::util::par;
use crate::util::space::{dot,cross,sub,scale,add,norm,normalised};
use crate::{V,KernelError};
use std::sync::Arc;
use std::collections::BTreeMap;

type Field<'a> = dyn Fn(V) -> f64+Sync+'a;

#[derive(Clone,Copy)]
pub(crate) struct Root { pub p: V,pub n: V }

fn gradient(f: &Field,x: V,h: f64) -> V {
    [0,1,2].map(|i| {
        let mut a = x;
        let mut b = x;
        a[i] -= h;
        b[i] += h;
        (f(b)-f(a))/(2.*h)
    })
}

fn root(f: &Field,p: V,k: usize,d: f64,mut l: f64,mut r: f64) -> Root {
    let (mut a,mut b) = (p[k],p[k]+d);
    let mut x = p;
    for _ in 0..14 {
        x[k] = a+(b-a)*(l/(l-r)).clamp(0.08,0.92);
        let v = f(x);
        if v.abs() < d*1e-7 { break }
        if (l < 0.) == (v < 0.) { l=v; a=x[k] } else { r=v; b=x[k] }
    }
    let n = normalised(gradient(f,x,d*0.001)).unwrap_or_else(|| {
        let mut n = [0.;3];
        n[k] = (r-l).signum();
        n
    });
    Root {p:x,n}
}

/// Least squares on the tangent planes of all the contributing
/// features. The centroid term removes the null space on a single
/// plane and along a crease without moving an exact planar sample.
fn vertex(rs: &[Root],lo: V,d: f64) -> V {
    let centre = scale(rs.iter().fold([0.;3],|s,r| add(s,r.p)),1./rs.len() as f64);
    let mut a = [[0.;3];3];
    let mut b = [0.;3];
    for i in 0..3 { a[i][i] = 0.003 }
    for &Root {p,n} in rs {
        for i in 0..3 { a[i] = add(a[i],scale(n,n[i])) }
        b = add(b,scale(n,dot(n,sub(p,centre))));
    }
    let det = dot(a[0],cross(a[1],a[2]));
    let step = [0,1,2].map(|i| dot(b,cross(a[(i+1)%3],a[(i+2)%3]))/det);
    [0,1,2].map(|i| (centre[i]+step[i]).clamp(lo[i]+0.025*d,lo[i]+0.975*d))
}

pub(crate) struct Grid {
    pub origin: V,
    pub count: [usize;3],
    pub stride: [usize;3],
    pub d: f64,
}

impl Grid {
    pub fn point(&self,i: usize) -> V {
        [0,1,2].map(|k| self.origin[k]+(i/self.stride[k]%self.count[k]) as f64*self.d)
    }
}

/// Four corners of the patch dual to a crossing. Each consecutive
/// pair corresponds to a particular contour arc on a grid face.
#[derive(Clone)]
pub(crate) struct Patch { pub corners: [usize;4],pub seams: [usize;4] }

pub(crate) fn arrange(grid: &Grid,f: &Field,vals: &[f64],
    crossing: impl Fn(usize,usize,f64,f64) -> Result<Root,KernelError> + Sync) -> Result<(Vec<V>,Vec<Patch>),KernelError> {
    let Grid {count,stride:s,d,..} = *grid;
    let n = count.iter().product::<usize>();
    let inside = |i: usize| vals[i] < 0.;
    let mut ids = vec![[usize::MAX;3];n];
    let mut lines = Vec::new();
    let mut boxes = Vec::new();
    for i in 0..n {
        let mut boundary = false;
        for k in 0..3 {
            let x = i/s[k]%count[k];
            if !vals[i].is_finite() || ((x == 0 || x+1 == count[k]) && inside(i)) {
                return Err(KernelError::failed(format!("sweep field unresolved or outside its box at {:?}",grid.point(i))))
            }
            if x+1 == count[k] { boundary = true; continue }
            if inside(i) != inside(i+s[k]) {
                ids[i][k] = lines.len();
                lines.push((i,k));
            }
        }
        if !boundary && [s[0],s[1],s[2],s[0]+s[1],s[0]+s[2],s[1]+s[2],s[0]+s[1]+s[2]].iter().any(|&j| inside(i+j) != inside(i)) {
            boxes.push(i)
        }
    }
    if lines.is_empty() { return Err(KernelError::failed("no crossing in sweep domain")) }
    let roots = par::indices(lines.len(),|a| {
        let (i,k) = lines[a];
        crossing(i,k,vals[i],vals[i+s[k]])
    }).into_iter().collect::<Result<Vec<_>,_>>()?;
    let mut patches = vec![Patch {corners:[usize::MAX;4],seams:[usize::MAX;4]};lines.len()];
    let mut vertices = Vec::new();
    let mut centres = Vec::new();
    for i in boxes {
        let mut arcs = Vec::with_capacity(12);
        let mut arc = |a: usize,b: usize,normal: usize| {
            arcs.push((a,b));
            for (x,y) in [(a,b),(b,a)] {
                let (j,k) = lines[x];
                let (u,v) = ((k+1)%3,(k+2)%3);
                let side = if normal == u {
                    if j-i == s[v] || j-i == s[u]+s[v] { 0 } else { 2 }
                } else if j-i == s[u] || j-i == s[u]+s[v] { 3 } else { 1 };
                patches[x].seams[if inside(j) { side } else { 3-side }] = y;
            }
        };
        for k in 0..3 {
            let (u,v) = ((k+1)%3,(k+2)%3);
            for j in [i,i+s[k]] {
                let ids = [ids[j][u],ids[j+s[u]][v],ids[j+s[v]][u],ids[j][v]];
                let mut cut = ids.into_iter().filter(|&e| e != usize::MAX);
                let (Some(a),Some(b)) = (cut.next(),cut.next()) else { continue };
                if let (Some(c),Some(e)) = (cut.next(),cut.next()) {
                    // Both adjacent cells use this same saddle test.
                    let centre = scale(add(grid.point(j),grid.point(j+s[u]+s[v])),0.5);
                    if (f(centre) < 0.) == inside(j) { arc(a,b,k); arc(c,e,k) }
                    else { arc(a,e,k); arc(b,c,k) }
                } else { arc(a,b,k) }
            }
        }
        while let Some((start,mut a)) = arcs.pop() {
            let mut ring = vec![start];
            while a != start {
                ring.push(a);
                let j = arcs.iter().position(|&(x,y)| x == a || y == a)
                    .ok_or_else(|| KernelError::failed("sweep contour ends inside a cell"))?;
                let (x,y) = arcs.swap_remove(j);
                a = if x == a { y } else { x };
            }
            let id = vertices.len();
            let sample: Vec<_> = ring.iter().map(|&x| roots[x]).collect();
            centres.push(grid.point(i).map(|x| x+d*0.5));
            vertices.push(vertex(&sample,grid.point(i),d));
            for &a in &ring {
                let (j,k) = lines[a];
                let (u,v) = (s[(k+1)%3],s[(k+2)%3]);
                let slot = [u+v,v,0,u].iter().position(|&offset| j-i == offset).unwrap();
                let slot = if inside(j) { slot } else { (4-slot)%4 };
                patches[a].corners[slot] = id;
            }
        }
    }
    if patches.iter().any(|p| p.corners.contains(&usize::MAX) || p.seams.contains(&usize::MAX)) {
        return Err(KernelError::failed("incomplete contour cycle on section boundary"))
    }
    // The dual may be concave near a short feature. Limit just those
    // displacements, towards the regular boxes. A bilinear patch with
    // positive corner Jacobians projects to a convex quadrilateral.
    for _ in 0..20 {
        let mut good = true;
        for p in &patches {
            let q = p.corners.map(|j| vertices[j]);
            let n = cross(sub(q[2],q[0]),sub(q[3],q[1]));
            let bar = 0.012*d*d*norm(n);
            if (0..4).any(|i| dot(n,cross(sub(q[(i+1)%4],q[i]),sub(q[(i+3)%4],q[i]))) <= bar) {
                good = false;
                for j in p.corners { vertices[j] = add(scale(vertices[j],0.8),scale(centres[j],0.2)) }
            }
        }
        if good { return Ok((vertices,patches)) }
    }
    Err(KernelError::failed("could not orient section patches"))
}

/// Project a midpoint to the active sheet with a bounded normal
/// correction. Use the same midpoint for both adjacent patches.
fn project(f: &Field,x: V,d: f64,limit: f64) -> V {
    let g = gradient(f,x,0.001*d);
    let v = f(x);
    let l = norm(g);
    if l < 1e-6 { return x }
    let y = sub(x,scale(g,(v/l).clamp(-limit,limit)/l));
    if f(y).abs() < v.abs() { y } else { x }
}

/// Each partial of a biquadratic lies in the convex hull of its
/// control differences. Positive cross products for every pair give
/// a regular, one-to-one chart in the direction of the diagonals.
pub(crate) fn regular(p: &[[V;3];3]) -> bool {
    let n = cross(sub(p[2][2],p[0][0]),sub(p[0][2],p[2][0]));
    let bar = 0.001*dot(n,n);
    for i in 0..2 { for j in 0..3 {
        let u = sub(p[i+1][j],p[i][j]);
        for k in 0..3 { for l in 0..2 {
            if dot(n,cross(u,sub(p[k][l+1],p[k][l]))) <= bar { return false }
        }}
    }}
    true
}

const KNOTS: [f64;6] = [0.,0.,0.,1.,1.,1.];
const CORNERS: [[f64;2];4] = [[0.,0.],[1.,0.],[1.,1.],[0.,1.]];

pub(crate) fn fitted(f: &Field,bounds: (V,V),d: f64,tol: f64) -> Result<Brep,KernelError> {
    let (lo,hi) = bounds;
    let origin = lo.map(|x| x-1.5*d);
    let count = [0,1,2].map(|k| (((hi[k]-lo[k])/d).ceil() as usize).saturating_add(4));
    if !(d > 0. && d.is_finite()) || count.iter().try_fold(1usize,|n,&x| n.checked_mul(x)).is_none_or(|n| n > 10_000_000) {
        return Err(KernelError::failed("sweep section spacing outside the grid budget"))
    }
    let grid = Grid {origin,count,stride:[1,count[0],count[0]*count[1]],d};
    let vals = par::indices(count.iter().product(),|i| f(grid.point(i)));
    let (vertices,patches) = arrange(&grid,f,&vals,|i,k,l,r| Ok(root(f,grid.point(i),k,d,l,r)))?;
    let b = sew(&vertices,&patches,|x,limit| project(f,x,d,limit),d,tol,true,|_|Ok(()))?;
    // A regular chart can still bridge a sharp recess. Sample the
    // fitted surface against the original inequalities and request
    // finer sections if the deviation is large on the scale of a box.
    let errors = par::indices(b.faces().len(),|i| {
        let s = &b.faces()[i].surface;
        [[0.5,0.5],[0.25,0.25],[0.25,0.75],[0.75,0.25],[0.75,0.75]]
            .map(|uv| f(s.point(uv)).abs())
    });
    let n = (5*errors.len()) as f64;
    let mut peak = 0_f64;
    let mut sum = 0.;
    for e in errors.into_iter().flatten() { peak=peak.max(e); sum+=e*e; }
    let rms = (sum/n).sqrt();
    if crate::timing() { eprintln!("sweep section spacing {d}, sampled field residual rms {rms}, peak {peak}") }
    if !(rms <= d/25. && peak <= d/2.) {
        return Err(KernelError::failed(format!("section residual rms {rms}, peak {peak} at spacing {d}")))
    }
    Ok(b)
}

pub(crate) fn sew(vertices: &[V],patches: &[Patch],fit: impl Fn(V,f64)->V + Sync,d: f64,tol: f64,single: bool,
    refine: impl FnOnce(&mut [[[V;3];3]]) -> Result<(),KernelError>) -> Result<Brep,KernelError> {
    let mut shell = super::sew::Shell::default();
    let mut seams = BTreeMap::new();
    let mut pairs = Vec::new();
    for (i,p) in patches.iter().enumerate() {
        for k in 0..4 {
            let j = p.seams[k];
            if i >= j { continue }
            let v = [p.corners[k],p.corners[(k+1)%4]];
            if v[0] == v[1] || seams.insert((i,j),pairs.len()).is_some() {
                return Err(KernelError::failed(format!("pinched section between cuts {i} and {j}")))
            }
            pairs.push(v);
        }
    }
    let poles = par::indices(pairs.len(),|i| {
        let [a,b] = pairs[i].map(|v| vertices[v]);
        let x = scale(add(a,b),0.5);
        let y = fit(x,0.14*norm(sub(a,b)));
        sub(scale(y,2.),x)
    });
    let sides = patches.iter().enumerate().map(|(i,p)| {
        let mut edges = [0;4];
        for (k,&j) in p.seams.iter().enumerate() {
            edges[k] = *seams.get(&(i.min(j),i.max(j))).ok_or_else(|| KernelError::failed("unpaired section arc"))?;
        }
        Ok(edges)
    }).collect::<Result<Vec<_>,KernelError>>()?;
    let middle = par::indices(patches.len(),|i| {
        let c = scale(patches[i].corners.iter().fold([0.;3],|s,&k| add(s,vertices[k])),0.25);
        let aim = fit(c,0.16*d);
        let m = scale(sides[i].iter().fold([0.;3],|s,&k| add(s,poles[k])),0.25);
        (c,sub(sub(scale(aim,4.),c),scale(m,2.)))
    });
    let mut poles = poles;
    let mut middle = middle;
    let control = |i: usize,poles: &[V],centre: V| {
        let [a,b,c,d] = patches[i].corners.map(|j| vertices[j]);
        let [e,f,g,h] = sides[i].map(|j| poles[j]);
        [[a,h,d],[e,centre,g],[b,f,c]]
    };
    for pass in 0..20 {
        let mut done = true;
        for i in 0..patches.len() {
            if regular(&control(i,&poles,middle[i].1)) { continue }
            if pass == 19 { return Err(KernelError::failed("singular patch in sweep")) }
            done = false;
            let (c,h) = middle[i];
            middle[i].1 = scale(add(c,h),0.5);
            for j in sides[i] {
                let [a,b] = pairs[j].map(|k| vertices[k]);
                poles[j] = add(scale(poles[j],0.5),scale(add(a,b),0.25));
            }
        }
        if done { break }
    }
    let mut nets=(0..patches.len()).map(|i|control(i,&poles,middle[i].1)).collect::<Vec<_>>();
    refine(&mut nets)?;
    let mut vertices=vertices.to_vec();
    for (i,p) in patches.iter().enumerate() {
        let [[a,h,d],[e,_,g],[b,f,c]]=nets[i];
        for (v,x) in p.corners.into_iter().zip([a,b,c,d]) { vertices[v]=x }
        for (v,x) in sides[i].into_iter().zip([e,f,g,h]) { poles[v]=x }
    }
    for (id,(&v,&m)) in pairs.iter().zip(&poles).enumerate() {
        let [a,b] = v.map(|j| vertices[j]);
        let curve = Curve::BSpline(Arc::new(BSpline::new(2,KNOTS.to_vec(),vec![a,m,b])?));
        shell.seam(id,v,curve,[0.,1.],|j| (vertices[j],vertices[j]));
    }
    let faces = par::indices(patches.len(),|i| {
        let p = &patches[i];
        let mut cycle = Vec::new();

        for k in 0..4 {
            let j = p.seams[k];
            let id = sides[i][k];
            let reversed = i > j;
            let (a,b) = (k,(k+1)%4);
            let ends = if reversed { [b,a] } else { [a,b] };
            if ends.map(|x| p.corners[x]) != pairs[id] {
                return Err(KernelError::failed(format!("inconsistent orientation of section cuts {i} and {j}")))
            }
            let [a,b] = ends.map(|x| CORNERS[x]);
            cycle.push(shell.image(id,[p.corners[k],p.corners[(k+1)%4]],reversed,Pcurve::Line {a,b})?);
        }
        let net = nets[i].map(|r| r.to_vec()).to_vec();
        let net = Net::of(2,2,KNOTS.to_vec(),KNOTS.to_vec(),net,None);
        let surface = Surface::BSpline(Frame::about([0.;3],[0.,0.,1.]),Arc::new(net));
        Ok(Face {surface,reversed:false,loops:vec![cycle],name:Default::default()})
    });
    for face in faces { shell.editor.face(face?); }
    let b = shell.finish(single)?;
    b.check(tol)?;
    Ok(b)
}
