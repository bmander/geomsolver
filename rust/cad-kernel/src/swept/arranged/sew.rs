//! A vertex key is one solved incidence. A seam key is one interval
//! between incidences, including the branch that owns it. Both faces
//! must supply that same interval with opposite directions. Coordinates
//! are used for the geometry only, never to search for the second use.
use super::*;
use crate::topo::{Editor,EdgeId,VertexId};

#[derive(Default)]
pub(super) struct Shell {
    vertices: BTreeMap<usize,VertexId>,
    edges: BTreeMap<usize,(EdgeId,[usize;2])>,
    pub editor: Editor,
}

impl Shell {
    pub fn seam(&mut self,id: usize,ends: [usize;2],curve: Curve,span: [f64;2],point: impl Fn(usize) -> (V,V)) {
        let ids = ends.map(|k| *self.vertices.entry(k).or_insert_with(|| {
            let (p,far) = point(k);
            self.editor.vertex_merged(p,far)
        }));
        let edge = self.editor.edge(EdgeCurve::Curve(curve),span,ids);
        self.edges.insert(id,(edge,ends));
    }

    pub fn image(&self,id: usize,walk: [usize;2],reversed: bool,pcurve: Pcurve) -> Result<Coedge,KernelError> {
        let &(edge,[a,b]) = self.edges.get(&id).ok_or_else(|| KernelError::failed(format!("no seam {id} for {walk:?}")))?;
        if walk != (if reversed { [b,a] } else { [a,b] }) {
            return Err(KernelError::failed(format!("seam {id} between {a} and {b} has incompatible witness {walk:?}")))
        }
        Ok(Coedge {edge,reversed,pcurve})
    }

    pub fn finish(mut self,single: bool) -> Result<Brep,KernelError> {
        if single {
            self.editor.certify_single_shell()?;
            Ok(self.editor.finish())
        } else {
            self.editor.check_topology()?;
            Ok(crate::query::certify_shells(self.editor.finish()))
        }
    }
}
