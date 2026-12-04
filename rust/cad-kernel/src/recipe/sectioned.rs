//! A recipe of revolutions read as a `Sectioned` (`section`): what the section reads of a recipe,
//! kept here, so the section itself, which reads a B-rep, knows no recipe.
use crate::build::Profile;
use crate::geom::{Rigid,V};
use crate::planar::{Op,Region,Step};
use crate::section::{edge_tag,reach,Leaf,Sectioned,Term};
use crate::util::space::{cross,norm,sub,unit};
use crate::KernelError;
use std::collections::BTreeMap;
use super::{meridian_of,revolutions_tolerance,whole_turn,Named,Node,Recipe,Unread};

impl Sectioned {
    /// The recipe read, or a `Kind::Refused` error naming why it is not of this kind.
    pub fn of(recipe: &Recipe) -> Result<Sectioned,KernelError> {
        let tol = revolutions_tolerance(&recipe.nodes);
        // each node's leaf (a revolution, as placed so far)
        // each revolution's line as placed, and the line and profile it was drawn with
        let mut placed: BTreeMap<i64,usize> = BTreeMap::new();
        let mut profiles: Vec<(V,V,V,V,Profile,String)> = Vec::new();
        let mut out: Vec<(i64,Term)> = Vec::new();
        for Named {id,name,node,..} in &recipe.nodes {
            match node {
                Node::Revolve {profile,origin,axis,angle} => {
                    whole_turn(*angle,name)?;
                    let (o,a) = (*origin,unit(*axis));
                    profiles.push((o,a,o,a,Profile::of(profile)?,name.to_string()));
                    placed.insert(*id,profiles.len()-1);
                    out.push((*id,Term::Leaf(profiles.len()-1)));
                }
                Node::Placed {source,matrix} => {
                    let Some(&k) = placed.get(source) else { return Err(KernelError::refused(format!("`{name}` places something not a revolution"))) };
                    let m = Rigid::from_rows(matrix);
                    let (o,a,so,sa,p,_) = profiles[k].clone();
                    profiles.push((m.point(o),m.vector(a),so,sa,p,name.to_string()));
                    placed.insert(*id,profiles.len()-1);
                    out.push((*id,Term::Leaf(profiles.len()-1)));
                }
                Node::Body(b) => {
                    let mut ops = Vec::new();
                    for ((_,list),op) in b.sets().into_iter().zip([Op::Union,Op::Cut,Op::Common]) {
                        for x in list { ops.push((op,*x)); }
                    }
                    out.push((*id,Term::Body {stock:b.stock,ops}));
                }
                node => return Err(KernelError::refused(format!("`{name}` is a {}, not a revolution",node.kind()))),
            }
        }
        let Some(&(origin,axis,..)) = profiles.first() else { return Err(KernelError::refused("no revolution")) };
        let mut leaves = Vec::new();
        for (o,a,so,sa,profile,name) in profiles {
            // the meridian in its own (r, z), read where it was drawn: a placement is rigid, and
            // moves only the line
            let loops = match meridian_of(&profile,so,sa,tol,false) {
                Ok(loops) => loops,
                Err(Unread::Spline) => return Err(KernelError::refused("a profile with a spline")),
                Err(Unread::Crosses) => return Err(KernelError::refused("a profile crossing its line")),
                Err(Unread::OnLine) => return Err(KernelError::refused("a profile on its line")),
            };
            let region = Region::new(loops.into_iter().enumerate()
                .map(|(li,l)| l.into_iter().enumerate().map(|(k,seg)| Step {seg,chart:None,tag:edge_tag(li,k)}).collect()).collect());
            // parallel to the tolerance: read as about a line parallel to the first's, each point
            // of the revolution moves by the sine between the lines times its reach from where they
            // are compared — a solved line is parallel to its rounding, not exactly
            if norm(cross(a,axis))*reach(&region,norm(sub(o,origin))) > tol {
                return Err(KernelError::refused("a revolution about a line not parallel to the first's"))
            }
            leaves.push(Leaf {o,a,region,name,edges:profile.names.clone()});
        }
        Ok(Sectioned {origin,axis,leaves,nodes:out,root:recipe.root,tol,faces:Vec::new(),cut:None})
    }
}
