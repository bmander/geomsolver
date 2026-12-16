//! Read the normal cones of a convex polyhedron from its ball offset.
//! A vertex of the rounded solid is a flag (inset corner, incident
//! supporting plane). A straight seam changes the corner and a circular
//! seam changes the plane. Face and edge identities come from topology.
use super::*;
use crate::topo::EdgeCurve;

#[derive(Clone, Copy)]
pub(super) struct Support {
    pub c: V,
    pub n: V,
}

pub(super) struct Polytope {
    pub flags: Vec<Support>,
    pub surfaces: Vec<Surface>,
    pub seams: Vec<[usize; 2]>,
    pub center: V,
    pub radius: f64,
}

// Directional support queries prune whole boxes of inset vertices.
// This avoids scanning the entire hull for every facet of a large tool.
fn interior(centers: &[V], planes: &[(V, V)], eps: f64) -> Option<V> {
    use crate::util::bvh::{Bounds, Bvh};
    if centers.len() < 4 || planes.len() < 4 {
        return None;
    }
    let center = scale(
        centers.iter().copied().fold([0.; 3], add),
        1. / centers.len() as f64,
    );
    let tree = Bvh::new(centers.iter().map(|&p| Bounds { lo: p, hi: p }));
    for &(p, n) in planes {
        meter::go_on().ok()?;
        let mut outside = false;
        tree.query(
            |b| {
                let extreme = [0, 1, 2].map(|i| if n[i] >= 0. { b.hi[i] } else { b.lo[i] });
                dot(sub(extreme, p), n) > eps
            },
            |_| outside = true,
        );
        if outside || dot(sub(center, p), n) >= -eps {
            return None;
        }
    }
    Some(center)
}

impl Polytope {
    // At radius zero the flags at one vertex coincide in space. Keep
    // each one in facet order, so the signs are still tested separately.
    fn sharp(b: &Brep, eps: f64) -> Option<Self> {
        if b.shells().len() != 1
            || !b.closed()
            || !b
                .edges()
                .iter()
                .all(|e| matches!(e.curve, EdgeCurve::Curve(Curve::Line { .. })))
        {
            return None;
        }
        let centers = b.vertices().iter().map(|v| v.p).collect::<Vec<_>>();
        let mut flags = vec![];
        let mut planes = vec![];
        let mut seams = vec![[usize::MAX; 2]; b.edges().len()];
        for (i, face) in b.faces().iter().enumerate() {
            let [cycle] = face.loops.as_slice() else {
                return None;
            };
            let Surface::Plane(f) = face.surface else {
                return None;
            };
            let n = if face.reversed { scale(f.z, -1.) } else { f.z };
            planes.push((f.o, n));
            for co in cycle {
                let c = b[b[co.edge].v[usize::from(co.reversed)]].p;
                flags.push(Support { c, n });
                let slot = &mut seams[co.edge.index()][usize::from(co.reversed)];
                if *slot != usize::MAX {
                    return None;
                }
                *slot = i;
            }
        }
        if seams.iter().flatten().any(|&i| i == usize::MAX) {
            return None;
        }
        let center = interior(&centers, &planes, eps)?;
        Some(Self {
            flags,
            center,
            seams,
            surfaces: b.faces().iter().map(|f| f.surface.clone()).collect(),
            radius: 0.,
        })
    }

    pub fn read(b: &Brep, eps: f64) -> Option<Self> {
        if b.faces().iter().all(|f| matches!(f.surface, Surface::Plane(_))) {
            return Self::sharp(b, eps);
        }
        let radius = b.faces().iter().find_map(|f| match f.surface {
            Surface::Sphere(_, r) => Some(r),
            _ => None,
        })?;
        if !(radius > eps && b.shells().len() == 1 && b.closed()) {
            return None;
        }
        let mut centers = vec![];
        let mut planes = vec![];
        let mut corners = vec![None; b.vertices().len()];
        let mut normals = corners.clone();
        // Each seam belongs to one cylinder and one other face.
        let mut seams = vec![[usize::MAX; 2]; b.edges().len()];
        for (i, face) in b.faces().iter().enumerate() {
            let [boundary] = face.loops.as_slice() else {
                return None;
            };
            let cylinder = match face.surface {
                Surface::Plane(f) => {
                    let n = if face.reversed { scale(f.z, -1.) } else { f.z };
                    planes.push((sub(f.o, scale(n, radius)), n));
                    for co in boundary {
                        let v = b[co.edge].v[usize::from(co.reversed)];
                        if normals[v.index()].replace(n).is_some() {
                            return None;
                        }
                    }
                    false
                }
                Surface::Sphere(f, r) if !face.reversed && (r - radius).abs() <= eps => {
                    centers.push(f.o);
                    for co in boundary {
                        let v = b[co.edge].v[usize::from(co.reversed)];
                        if corners[v.index()].replace(f.o).is_some() {
                            return None;
                        }
                    }
                    false
                }
                Surface::Cylinder(_, r)
                    if !face.reversed && (r - radius).abs() <= eps && boundary.len() == 4 =>
                {
                    true
                }
                _ => return None,
            };
            for co in boundary {
                let slot = &mut seams[co.edge.index()][usize::from(cylinder)];
                if *slot != usize::MAX {
                    return None;
                }
                *slot = i;
            }
        }
        if centers.len() < 4 || planes.len() < 4 || seams.iter().flatten().any(|&i| i == usize::MAX) {
            return None;
        }
        // Every recovered plane must support the whole inset hull.
        // The centroid is strictly interior, so looking towards it puts
        // each sphere's longitude cut behind its entire normal cone.
        let center = interior(&centers, &planes, eps)?;
        let mut flags = Vec::with_capacity(corners.len());
        for ((c, n), v) in corners.into_iter().zip(normals).zip(b.vertices()) {
            let (c, n) = (c?, n?);
            if norm(sub(add(c, scale(n, radius)), v.p)) > eps {
                return None;
            }
            flags.push(Support { c, n });
        }
        let mut surfaces = Vec::with_capacity(b.faces().len());
        for face in b.faces() {
            surfaces.push(match face.surface {
                Surface::Plane(f) => Surface::Plane(f),
                Surface::Sphere(f, r) => {
                    let back = sub(center, f.o);
                    Surface::Sphere(Frame::new(f.o, Frame::about(f.o, back).x, back), r)
                }
                Surface::Cylinder(f, r) => {
                    let mut back = [0.; 3];
                    let mut arcs = 0;
                    for co in &face.loops[0] {
                        let edge = &b[co.edge];
                        let [a, z] = edge.v.map(|v| flags[v.index()]);
                        if norm(cross(sub(a.c, f.o), f.z)) > eps || dot(a.n, f.z).abs() * r > eps {
                            return None;
                        }
                        match &edge.curve {
                            EdgeCurve::Curve(Curve::Circle(g, r0))
                                if norm(sub(a.c, z.c)) <= eps
                                    && norm(sub(g.o, a.c)) <= eps
                                    && (r0 - r).abs() <= eps
                                    && (edge.t[1] - edge.t[0]).abs() < std::f64::consts::PI =>
                            {
                                arcs += 1;
                                back = sub(back, add(a.n, z.n));
                            }
                            EdgeCurve::Curve(Curve::Line { .. })
                                if norm(sub(a.n, z.n)) * r <= eps && norm(sub(a.c, z.c)) > eps => {}
                            _ => return None,
                        }
                    }
                    if arcs != 2 || norm(back) < 1e-10 {
                        return None;
                    }
                    Surface::Cylinder(Frame::new(f.o, f.z, back), r)
                }
                _ => return None,
            });
        }
        Some(Self {
            flags,
            surfaces,
            seams,
            center,
            radius,
        })
    }
}
