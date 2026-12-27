//! **Which sweep a set says** (#744): the one table of it, whoever reads the set.  A set is read
//! twice, since its solid is asked for at two times: off its statements before the drawing is
//! solved (`gcs_core::flatten::said`), a face a name and a number its text, and off the terms its
//! statements came to once it is (`solid::defined`), a face an index and a number its value.  Each
//! reader puts what it finds in a `Says`, and what the whole comes to is decided here, once.

/// One face, line or solid as a reader knows it, to be told from another.
pub trait Same {
    fn same(&self, other: &Self) -> bool;
}

impl Same for u32 {
    fn same(&self, other: &u32) -> bool {
        self == other
    }
}

/// What a set says of its point, as far as a sweep asks: the face whose section it stands in, its
/// ordinates along a face's normal, a draft's lean over a face, and what is turned.
#[derive(Clone, Debug)]
pub struct Says<F, N, T> {
    pub inside: Option<F>,
    pub lo: Option<(F, N)>,
    pub hi: Option<(F, N)>,
    pub lean: Option<(F, N)>,
    pub turn: Option<T>,
}

impl<F, N, T> Default for Says<F, N, T> {
    fn default() -> Self {
        Says { inside: None, lo: None, hi: None, lean: None, turn: None }
    }
}

/// The sweep a set says.
#[derive(Clone, Debug)]
pub enum Shape<F, N, T> {
    /// A section unbounded along its normal: a prism through everything.
    Through(F),
    /// Between two ordinates along the section's normal — undrafted, the section the set's own;
    /// drafted, what the lean says, `sectioned` where the set keeps to the section as well, which
    /// holds only where the lean takes it in.
    Prism { face: F, from: N, to: N, draft: Option<N>, sectioned: bool },
    /// A face turned about a line.
    Turn(T),
}

/// `v` put in `slot`: one put there twice is no sweep's.
pub fn once<X>(slot: &mut Option<X>, v: X) -> Option<()> {
    slot.replace(v).is_none().then_some(())
}

impl<F: Same + Clone, N, T> Says<F, N, T> {
    /// The point stands in `f`'s section, said once or more.
    pub fn within(&mut self, f: F) -> Option<()> {
        match &self.inside {
            Some(g) => g.same(&f).then_some(()),
            None => once(&mut self.inside, f),
        }
    }

    /// The point's ordinate along `f`'s normal is at least `lo` and at most `hi`, where each is
    /// said.
    pub fn between(&mut self, f: F, lo: Option<N>, hi: Option<N>) -> Option<()> {
        if let Some(v) = lo {
            once(&mut self.lo, (f.clone(), v))?;
        }
        if let Some(v) = hi {
            once(&mut self.hi, (f, v))?;
        }
        Some(())
    }

    /// This and `other`, both said of the point: `None` where the two are no one sweep.
    pub fn and(mut self, other: Self) -> Option<Self> {
        if let Some(f) = other.inside {
            self.within(f)?;
        }
        for (slot, v) in [(&mut self.lo, other.lo), (&mut self.hi, other.hi),
                          (&mut self.lean, other.lean)] {
            if let Some(v) = v {
                once(slot, v)?;
            }
        }
        if let Some(t) = other.turn {
            once(&mut self.turn, t)?;
        }
        Some(self)
    }

    /// Whether the set says nothing of these.
    pub fn is_nothing(&self) -> bool {
        self.inside.is_none() && self.lo.is_none() && self.hi.is_none() && self.lean.is_none()
            && self.turn.is_none()
    }

    /// The sweep this is — `None` where it is none.
    pub fn shape(self) -> Option<Shape<F, N, T>> {
        match self {
            Says { inside: None, lo: None, hi: None, lean: None, turn: Some(t) } => {
                Some(Shape::Turn(t))
            }
            Says { inside: Some(f), lo: None, hi: None, lean: None, turn: None } => {
                Some(Shape::Through(f))
            }
            Says { inside, lo: Some((face, from)), hi: Some((b, to)), lean, turn: None } => {
                let on = inside.iter().chain(lean.iter().map(|(f, _)| f));
                if !face.same(&b) || !on.clone().all(|f| f.same(&face)) || on.count() == 0 {
                    return None;
                }
                let sectioned = inside.is_some();
                Some(Shape::Prism { face, from, to, draft: lean.map(|(_, k)| k), sectioned })
            }
            _ => None,
        }
    }
}
