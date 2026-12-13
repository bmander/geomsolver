//! A rectangle strictly inside a chart's trim, as a native surface.
//! The opposite sides of the bracket must enclose opposite signs over
//! the *whole* rectangle. A few good point evaluations cannot establish it.
use super::{field,middle,unread,valid,variables,Cell,ContactSheet,Span};
use crate::{Box3,DefinedSurface,Frame,KernelError,Rigid,Surface,SurfaceDefinition,V};
use crate::enclose::Patch;
use crate::geom::solved;
use crate::jets::{self,S};
use crate::util::interval::Iv;
use crate::util::space::{distance,sub};

#[derive(Clone,Debug,PartialEq)]
struct Native { sheet: ContactSheet,domain: [Span;2],placement: Rigid,size: f64 }

impl ContactSheet {
    fn over(&self,domain: [Span;2]) -> Cell {
        let mut cell = self.cell;
        for (k,span) in self.parameters().into_iter().zip(domain) { cell[k] = span }
        cell
    }

    /// Make a native surface on a rectangle in the two free coordinates.
    /// Returns Unproved if the root cannot be enclosed throughout the
    /// rectangle. A smaller rectangle inside the trim can then be tried.
    pub fn patch(&self,domain: [[f64;2];2]) -> Result<Surface,KernelError> {
        if !domain.iter().zip(self.domain()).all(|(&s,[a,b])| valid(s) && a <= s[0] && s[1] <= b) {
            return Err(KernelError::failed("the rectangle leaves its contact chart"))
        }
        let path = self.law.path();
        let [lo,hi] = self.cell[self.pivot].map(|z| {
            let mut cell = self.over(domain);
            cell[self.pivot] = [z,z];
            field(&self.law.surface,&path,variables(cell)).map(|(g,_)| g.value().range())
        });
        let (a,b) = (lo.ok_or_else(unread)?,hi.ok_or_else(unread)?);
        if !(a.hi() < 0. && b.lo() > 0. || b.hi() < 0. && a.lo() > 0.) { return Err(unread()) }
        let mut native = Native {sheet:self.clone(),domain,placement:Rigid::identity(),size:0.};
        let range = native.enclose(domain);
        if !range.bounded() { return Err(unread()) }
        native.size = distance(range.at.map(Iv::lo),range.at.map(Iv::hi));
        let q = self.at(domain.map(middle))?.ok_or_else(unread)?;
        Ok(Surface::Defined(Frame::about(q.point,q.normal),DefinedSurface::new(native)))
    }
}

impl Native {
    fn clamp(&self,p: Span) -> Span { [0,1].map(|i| p[i].clamp(self.domain[i][0],self.domain[i][1])) }

    fn enclosed(&self,over: [Span;2]) -> Option<Patch<2>> {
        let law = &self.sheet.law;
        let path = law.path();
        let mut cell = self.sheet.over(over);
        let k = self.sheet.pivot;
        // Parametric interval Newton. Every contact above the free
        // rectangle remains in the contracted dependent coordinate.
        let (base,_) = field(&law.surface,&path,variables(self.sheet.cell))?;
        let slope = base.d(k).range();
        let mut root = Iv::new(cell[k][0],cell[k][1]);
        for _ in 0..3 {
            let mut at = cell;
            at[k] = [root.mid();2];
            let (g,_) = field(&law.surface,&path,variables(at))?;
            let next = root.meet(Iv::point(root.mid())-g.value().range()/slope);
            if next == root { break }
            root = next;
            cell[k] = root.bounds()?;
        }
        let (g,_) = field(&law.surface,&path,variables(cell))?;
        let [u,v,t] = [0,1,2].map(|i| S::var(i,Iv::new(cell[i][0],cell[i][1])));
        let x = jets::surface(&law.surface,u,v)?;
        let (r,p) = jets::motion(&path,t)?;
        let image = [0,1,2].map(|i| (0..3).fold(p[i],|a,j| a+r[i][j].times_to(x[j],1)));
        let y = [0,1,2].map(|i| (0..3).fold(S::constant(Iv::point(self.placement.t[i])),
            |a,j| a+image[j].times_to(S::constant(Iv::point(self.placement.r[i][j])),1)));
        let d = self.sheet.parameters().map(|i| {
            let rate = -g.d(i).range()/g.d(k).range().meet(slope);
            y.map(|s| s.d(i)+s.d(k)*rate)
        });
        Some(Patch {at:y.map(|s| s.value()),d,proved:true})
    }
}

impl SurfaceDefinition for Native {
    fn kind(&self) -> &'static str { "contact envelope" }
    fn domain(&self) -> [Span;2] { self.domain }
    fn breaks(&self,_k: usize,_span: Span) -> Vec<f64> { Vec::new() }
    fn periods(&self) -> [Option<f64>;2] { [None,None] }
    fn d1(&self,uv: Span) -> (V,V,V) {
        let Ok(Some(q)) = self.sheet.at(self.clamp(uv)) else { return ([f64::NAN;3],[f64::NAN;3],[f64::NAN;3]) };
        let [a,b] = q.derivatives.map(|v| self.placement.vector(v));
        (self.placement.point(q.point),a,b)
    }
    fn enclose(&self,over: [Span;2]) -> Patch<2> {
        let clipped = [0,1].map(|k| over[k].map(|x| x.clamp(self.domain[k][0],self.domain[k][1])));
        self.enclosed(clipped).unwrap_or(Patch::ANY)
    }
    fn bounds(&self,range: [Span;2]) -> Box3 {
        let p = self.enclose(range).at;
        (p.map(Iv::lo),p.map(Iv::hi))
    }
    fn feature(&self) -> f64 { self.size }
    fn reach(&self) -> f64 { self.size }
    fn sheet(&self) -> bool { true }
    fn newton(&self,p: V,hint: Span) -> Span {
        let mut uv = self.clamp(hint);
        for _ in 0..24 {
            let (q,a,b) = self.d1(uv);
            let step = solved(a,b,sub(p,q));
            if !step.iter().all(|s| s.is_finite()) { break }
            let mut h = 1.;
            let mut moved = false;
            for _ in 0..12 {
                let next = self.clamp([0,1].map(|i| uv[i]+h*step[i]));
                if next == uv { break }
                if distance(self.d1(next).0,p) < distance(q,p) { uv = next; moved = true; break }
                h *= 0.5;
            }
            if !moved { break }
        }
        uv
    }
    fn inverse(&self,p: V) -> Span {
        let mut best = self.newton(p,self.domain.map(middle));
        let mut d = distance(self.d1(best).0,p);
        for a in self.domain[0] { for b in self.domain[1] {
            let q = self.newton(p,[a,b]);
            let e = distance(self.d1(q).0,p);
            if e < d { best = q; d = e }
        } }
        best
    }
    fn moved(&self,m: &Rigid) -> DefinedSurface {
        DefinedSurface::new(Native {placement:self.placement.then(m),..self.clone()})
    }
    fn reflected(&self,_f: &Frame,_m: &Rigid) -> Result<(Surface,bool),KernelError> {
        Err(KernelError::refused("reflection of a contact envelope is unsupported"))
    }
}
