//! **The traced road**: any tool under any smooth motion, the last the front door asks.
//!
//! The other roads each read a class of tools or of motions. This one reads what a sweep is: `degree`
//! traces the trims of its boundary's sheets on the tool and its motion, `shell` fits the sheets
//! between them. It takes seconds where a closed form takes none, so it is asked where the rest have
//! refused, and what it builds is judged by membership as theirs is. Its sheets are fitted, so it is no
//! answer to who asks for closer than it states (`shell::STATED`).
use super::closed::{judge,Unbuilt};
use super::member::{Solid,Swept};
use crate::topo::Brep;
use crate::trajectory::{Motion,Path,Pose,Screw,Trajectory};
use crate::util::space::scale;
use crate::{KernelError,V};
use std::sync::Arc;

/// The solid `tool` sweeps under `path` over `roll`, traced. A path of pieces has a corner where two
/// of them join, and is refused, as is a `tol` its fit does not hold.
pub(super) fn whole(tool: &Brep,path: &Trajectory,roll: [f64;2],bar: f64,tol: f64) -> Result<Brep,Unbuilt> {
    if tol < super::shell::STATED { return Err(Unbuilt::failed("a traced sweep is fitted, and not so closely")) }
    if matches!(path,Trajectory::Pieces(_)) { return Err(Unbuilt::Motion) }
    let roll = [roll[0].min(roll[1]),roll[0].max(roll[1])];
    if !(roll[0] < roll[1]) { return Err(Unbuilt::Motion) }
    let over = over(path,roll)?;
    // What the tool's edges are known to stand off its faces, where that is more than rounding.
    let off = tool.edges().iter().map(|e| e.tol()).fold(0.,f64::max);
    let allowance = if off > crate::geom::tolerance(tool.size()) { off } else { 0. };
    let built = super::shell::sweep_to(tool,&over,allowance,tol)?;
    let solid = Solid::new(tool,bar,1.)?;
    judge(&built,&Swept::new(&solid,path,roll),&built,None,&[],tol)?;
    Ok(built)
}

/// `path` over `roll`, as a path over `[0, 1]`.
fn over(path: &Trajectory,roll: [f64;2]) -> Result<Trajectory,KernelError> {
    let rate = roll[1]-roll[0];
    Ok(match path {
        _ if roll == [0.,1.] => path.clone(),
        // a constant twist from where it stands at the start, with bounds of its own
        Trajectory::Twist(s) | Trajectory::Placed {twist:s,..} =>
            Trajectory::Placed {twist:Screw {ratio:s.ratio*rate,advance:s.advance*rate,..*s},at:path.pose(roll[0])?},
        _ => Trajectory::General(Arc::new(Over {path:path.clone(),roll})),
    })
}

/// A path read over a stretch of its parameter; its rates are measured (`degree::measured`).
#[derive(Debug)]
struct Over { path: Trajectory,roll: [f64;2] }

impl Over {
    fn rate(&self) -> f64 { self.roll[1]-self.roll[0] }
    fn time(&self,t: f64) -> f64 { self.roll[0]+self.rate()*t }
}

impl Path for Over {
    fn at(&self,t: f64) -> Result<Motion,KernelError> { Ok(self.path.at(self.time(t))?.paced(self.rate())) }
    fn pose(&self,t: f64) -> Result<Pose,KernelError> { self.path.pose(self.time(t)) }
    fn body_velocity_rate(&self,t: f64,p: V) -> Option<V> {
        self.path.body_velocity_rate(self.time(t),p).map(|a| scale(a,self.rate()*self.rate()))
    }
}
