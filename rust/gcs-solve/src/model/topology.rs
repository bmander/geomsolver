//! Entity children, enumeration and compiled-plan topology keys.

use super::*;

/// The two ends of a drawn edge, as point indices — a line's `p1`/`p2`, an arc's `start`/`end`.
/// `None` for a kind with no ends, which is what a face's loop may not be made of.
pub fn edge_ends(sk: &Sketch, e: EntRef) -> Option<(u32, u32)> {
    match e.kind {
        EntKind::Line => Some((sk.lines.get(e.i())?.p1, sk.lines.get(e.i())?.p2)),
        EntKind::Arc => Some((sk.arcs.get(e.i())?.start, sk.arcs.get(e.i())?.end)),
        // a spline passes through its end control points where its knots are clamped
        EntKind::Spline => {
            let s = sk.splines.get(e.i())?;
            let k = &s.knots;
            let d = crate::curve::DEGREE;
            (s.ctrl.len() > d && k.len() > 2 * d && k[..=d].iter().all(|&x| x == k[0])
                && k[k.len() - 1 - d..].iter().all(|&x| x == k[k.len() - 1]))
                .then(|| (s.ctrl[0], *s.ctrl.last().unwrap()))
        }
        // a curve has ends where a face trimmed it to two points held on it, and a free curve
        // at the two it was declared over
        EntKind::Curve => sk.curve_ends(e.i()),
        _ => None,
    }
}

/// Entities plus their sub-entities.
pub fn expand(sk: &Sketch, ents: &[EntRef]) -> Vec<EntRef> {
    let mut out = Vec::new();
    for &e in ents {
        out.push(e);
        out.extend(sk.children(e));
    }
    out
}

impl Sketch {
    /// Line `l`'s two ends, as point indices.
    pub fn line_ends(&self, l: usize) -> [usize; 2] {
        let ln = &self.lines[l];
        [ln.p1 as usize, ln.p2 as usize]
    }

    /// Sub-entities: a line's endpoints, an arc's centre and ends.
    pub fn children(&self, e: EntRef) -> Vec<EntRef> {
        match e.kind {
            EntKind::Point => Vec::new(),
            EntKind::Envelope => {
                let v = &self.envelopes[e.i()];
                // a revolution's side is what the surface is already written over
                let held = match &v.held {
                    crate::model::Held::Set {probe,shape} => {
                        let axis = shape.as_ref().map(|s| EntRef::line(s.axis as usize));
                        std::iter::once(EntRef::point(*probe as usize)).chain(axis).collect()
                    }
                    crate::model::Held::Not(_) | crate::model::Held::Revolution {..} => Vec::new(),
                };
                v.surface.map(|s| EntRef::new(EntKind::Surface,s as usize)).into_iter()
                    .chain([EntRef::new(EntKind::Motion,v.motion as usize)]).chain(held).collect()
            }
            // a meshing's motion and flanks: an envelope, or a source read as an envelope's is
            EntKind::Meshing => {
                use crate::model::{Flank, Held};
                let m = &self.meshings[e.i()];
                let flanks = m.flanks.iter().flat_map(|f| match f {
                    Flank::Envelope(v) => vec![EntRef::new(EntKind::Envelope,*v as usize)],
                    Flank::Formed(Held::Set {probe,shape}) => {
                        let axis = shape.as_ref().map(|s| EntRef::line(s.axis as usize));
                        std::iter::once(EntRef::point(*probe as usize)).chain(axis).collect()
                    }
                    Flank::Formed(Held::Revolution {axis,edge}) => vec![*axis,*edge],
                    Flank::Formed(Held::Not(_)) => Vec::new(),
                    Flank::Traced(t) => vec![EntRef::new(EntKind::Traced,*t as usize)],
                });
                // and the point and the line its ease reads (#345)
                let ease = m.ease.iter()
                    .flat_map(|x| [EntRef::point(x.about as usize),EntRef::line(x.along as usize)]);
                std::iter::once(EntRef::new(EntKind::Motion,m.motion as usize)).chain(flanks)
                    .chain(ease).collect()
            }
            // a traced body's: what its component was given
            EntKind::Traced => self.traced[e.i()].args.clone(),
            // what a motion is written over, its axis or its centre — and a joint's node is its
            // frame's (#383), so deleting the frame takes what reads it
            EntKind::Motion => { let m = &self.motions[e.i()];
                let mut kids: Vec<EntRef> = match m.def {
                MotionDef::Rotation {axis,..} | MotionDef::Translation {axis,..} =>
                    vec![EntRef::line(axis as usize)],
                MotionDef::Turn {centre,..} => vec![EntRef::point(centre as usize)],
                MotionDef::Relative {source,observer} => [source,observer].map(|i| EntRef::new(EntKind::Motion,i as usize)).to_vec(),
                MotionDef::Inverse {of} | MotionDef::Driven {of,..} =>
                    vec![EntRef::new(EntKind::Motion,of as usize)],
                MotionDef::Joint {axis,..} => vec![EntRef::new(EntKind::Axis,axis as usize)],
                MotionDef::Guided {ref guide,..} => guide.links.clone(),
                MotionDef::Followed {frame,..} => vec![EntRef::frame(frame as usize)],
            };
            kids.extend(self.frames.iter().enumerate()
                .filter(|(_,f)| f.joint.as_ref().and_then(|j| j.motion) == Some(e.i() as u32))
                .map(|(k,_)| EntRef::frame(k)));
            kids },
            EntKind::Surface => {
                let s = &self.surfaces[e.i()];
                vec![EntRef::solid(s.solid as usize),s.edge]
            }
            // a face's children are the edges it aliases, so deleting one takes the face with
            // it; a solid's are what its term is written over
            EntKind::Face => self.faces[e.i()].boundaries()
                .flat_map(|(edges, _)| edges.iter().copied()).collect(),
            EntKind::Solid => {
                let s = &self.solids[e.i()];
                let mut v: Vec<EntRef> = Vec::new();
                match &s.def {
                    SolidDef::Placed { motion, .. } | SolidDef::Swept { motion, .. } => {
                        v.push(EntRef::new(EntKind::Motion,*motion as usize));
                    }
                    // a prism through everything names no body (#737): the bodies it is cut from
                    // are written over it, never it over them
                    SolidDef::Prism { face, .. } | SolidDef::Through { face } => {
                        v.push(EntRef::face(*face as usize));
                    }
                    // the station, every entity of it: deleting one takes the family with it
                    SolidDef::Family { face, station, legs, under, .. } => {
                        v.push(EntRef::face(*face as usize));
                        v.extend(legs.iter().skip(1).map(|l| EntRef::face(l.face as usize)));
                        v.extend(station.iter().copied());
                        v.extend(under.map(|m| EntRef::new(EntKind::Motion, m as usize)));
                    }
                    SolidDef::Revolve { face, axis, .. } => {
                        v.push(EntRef::face(*face as usize));
                        v.push(*axis);
                    }
                    SolidDef::Body { .. } | SolidDef::Mirrored { .. } | SolidDef::Empty => {}
                    // a body a file gives is made of nothing in the drawing but the frame it
                    // stands in, which it rides on; a ring's centre turns it and carries nothing
                    SolidDef::Given(_, at) => v.extend(at.frame.map(|f| EntRef::frame(f as usize))),
                    SolidDef::Region { probe, terms } => {
                        v.push(EntRef::point(*probe as usize));
                        v.extend(terms.iter().flat_map(|t| t.shape.entities()));
                    }
                }
                v.extend(s.operands().into_iter().map(|i| EntRef::solid(i as usize)));
                v
            }
            EntKind::Line => {
                let l = &self.lines[e.i()];
                vec![EntRef::point(l.p1 as usize), EntRef::point(l.p2 as usize)]
            }
            EntKind::Circle => vec![EntRef::point(self.circles[e.i()].center as usize)],
            // a direction and a place, and nothing drawn
            EntKind::Axis => Vec::new(),
            EntKind::Arc => {
                let a = &self.arcs[e.i()];
                vec![
                    EntRef::point(a.center as usize),
                    EntRef::point(a.start as usize),
                    EntRef::point(a.end as usize),
                ]
            }
            EntKind::Spline => {
                self.splines[e.i()].ctrl.iter().map(|&c| EntRef::point(c as usize)).collect()
            }
            // its two axes and its origin, the order its declaration names them
            // (a frame declared bare has none until they are named, #383)
            // its chart's axes and origin, and its joint's axis (#383)
            EntKind::Frame => {
                let f = &self.frames[e.i()];
                let chart = f.chart.as_ref().map(|p| vec![
                    EntRef::new(EntKind::Axis, p.u as usize),
                    EntRef::new(EntKind::Axis, p.v as usize),
                    EntRef::point(p.origin as usize),
                ]).unwrap_or_default();
                chart.into_iter()
                    .chain(f.joint.as_ref().map(|j| EntRef::new(EntKind::Axis, j.axis as usize)))
                    .collect()
            }
            // the one kind whose children need not be points
            EntKind::Curve => self.curves[e.i()].args.clone(),
        }
    }

    /// The fewest children an entity can still be rebuilt from.  For everything defined by a
    /// fixed set of points that is all of them — a line without an endpoint is nothing.  A
    /// spline is defined by a *list*, so it survives losing one control point while enough are
    /// left to draw a curve with.
    /// Takes the children rather than fetching them, because the one caller has just built the
    /// list to count the survivors in and would otherwise allocate it twice per entity.
    pub fn min_children(&self, e: EntRef, children: &[EntRef]) -> usize {
        // exhaustive on purpose: a new list-shaped entity must stop the build here, or it would
        // inherit the point-shaped answer and be deleted whole instead of shortened
        match e.kind {
            EntKind::Spline => crate::curve::MIN_CTRL,
            // a face is a loop: lose one edge and it is not a loop, so it goes whole.  A solid
            // is its term, and a term missing an operand is not that solid
            EntKind::Point | EntKind::Line | EntKind::Circle | EntKind::Arc
            | EntKind::Axis
            | EntKind::Frame | EntKind::Curve | EntKind::Face | EntKind::Solid | EntKind::Surface | EntKind::Motion | EntKind::Envelope | EntKind::Meshing | EntKind::Traced => {
                children.len()
            }
        }
    }

    /// What a compiled plan or `System` depends on: which entities exist, which constraints (by
    /// id, so swapping one Distance for another shows up — counts and type names alone do not)
    /// and which params are fixed.  A cache over compiled artefacts keys on this.
    pub fn topology_key(&self) -> String {
        use std::fmt::Write;
        let mut s = format!(
            "{}|{}|{}|{}|{}|",
            self.points.len(),
            self.lines.len(),
            self.circles.len(),
            self.arcs.len(),
            self.frames.len()
        );
        for sp in &self.splines {
            let _ = write!(s, "s{}:", sp.ctrl.len());
            for k in &sp.knots {
                let _ = write!(s, "{k},");
            }
            // a contact's span constants carry the weights, and a pinned span's are never
            // re-read: a weight edited is a recompile — but one read off an arc's angle is in no
            // row (`SplineE::beside`)
            if let Some(w) = sp.weights.as_ref().filter(|_| sp.beside.is_none()) {
                let _ = write!(s, "w");
                for x in w {
                    let _ = write!(s, "{x},");
                }
            }
        }
        s.push('|');
        for c in &self.constraints {
            // a claim compiles to no rows, so claiming a relation and stating it are different
            // topologies even though the constraint list reads the same
            // a claim or a bound compiles no row, so the key tells it from the equation (§9.6)
            let flag = if c.claim { "?" } else if c.bound.is_some() { "~" } else { "" };
            let _ = write!(s, "{}:{}{flag},", c.id, c.type_name());
            // a derivative is another kernel over more columns (§6.21)
            if let Some(d) = c.along {
                let _ = write!(s, "~{d}.{:?},", self.duals[d].toward);
            }
            // A constraint whose columns are not fixed by its entities alone writes them out:
            // which span of a spline a contact sits on, and which unknown a dimension written in
            // terms of a free variable is tied to.  Both are compiled into the plan, so both
            // belong in the key — a contact walking past a knot is a recompile, and so is
            // swapping one free name for another, which leaves the parameter vector exactly as
            // it was.  Not the constants (a dimension's `m` and `c`): a compiled system re-reads
            // those without being rebuilt.
            // So do the kinds whose kernel is built from the sketch (#121): an energy's columns are
            // its group's — and its integrand's tapes are the length of its constants, so the text
            // is written too.
            if c.kind.contact_slots().is_some() || c.free.is_some() || c.kind.built() {
                for p in c.params(self) {
                    let _ = write!(s, "{p}.");
                }
            }
            if let (crate::constraints::CKind::Stationary, Some(crate::constraints::Arg::Str(text))) =
                (c.kind, c.args.get(2))
            {
                let _ = write!(s, "[{text}]");
            }
        }
        s.push('|');
        for p in &self.params {
            s.push(if p.fixed { '1' } else { '0' });
        }
        // a ring's turns are compiled into the columns (`System::col_of`): which copy turns
        // about what, and by how much
        for tn in &self.turns {
            let _ = write!(s, "|t{:?}{}{:?}{}{}{}{}", tn.copy.kind, tn.copy.idx, tn.rep.kind, tn.rep.idx,
                tn.about.idx, tn.k, tn.n);
        }
        // and a mirrored instance's images, as its turns are (#578)
        for m in &self.mirrors {
            let _ = write!(s, "|m{:?}{}{:?}{}{}", m.copy.kind, m.copy.idx, m.rep.kind, m.rep.idx,
                m.negated);
        }
        s
    }

    pub fn count(&self, kind: EntKind) -> usize {
        match kind {
            EntKind::Face => self.faces.len(),
            EntKind::Solid => self.solids.len(),
            EntKind::Surface => self.surfaces.len(),
            EntKind::Motion => self.motions.len(),
            EntKind::Envelope => self.envelopes.len(),
            EntKind::Meshing => self.meshings.len(),
            EntKind::Traced => self.traced.len(),
            EntKind::Point => self.points.len(),
            EntKind::Line => self.lines.len(),
            EntKind::Circle => self.circles.len(),
            EntKind::Axis => self.axes.len(),
            EntKind::Arc => self.arcs.len(),
            EntKind::Spline => self.splines.len(),
            EntKind::Frame => self.frames.len(),
            EntKind::Curve => self.curves.len(),
        }
    }

    /// Every entity, in creation order per kind.
    pub fn primitives(&self) -> Vec<EntRef> {
        let mut out = Vec::new();
        for kind in [
            EntKind::Point,
            EntKind::Line,
            EntKind::Circle,
            EntKind::Arc,
            EntKind::Spline,
            // a plane is built over its axes
            EntKind::Axis,
            EntKind::Frame,
        ] {
            for i in 0..self.count(kind) {
                // a spline over points in space is the curve traced in space it is (#363 S3)
                if kind == EntKind::Spline && self.spline_traced.contains_key(&(i as u32)) {
                    continue;
                }
                out.push(EntRef::new(kind, i));
            }
        }
        out
    }
}
