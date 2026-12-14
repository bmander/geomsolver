//! Exact reuse within one chart. Chord tests, correction and the
//! subsequent search revisit the same parameters. The chart, holes,
//! tolerance and trajectory are fixed for the lifetime of this wrapper.
use super::{Depth, Edge, V};
use crate::zero_set::{Bound, Field, Rect, Value};
use std::cell::RefCell;
use std::hash::{Hash, Hasher};

type Uv = [f64; 2];
type Site = [u64; 2];

// Fixed storage per active chart. Collisions replace an entry, never
// identify two nearby sites. Include the sign of zero in every key.
struct Table<K, T>(RefCell<Vec<Option<(K, T)>>>);

impl<K: Eq + Hash + Copy, T: Clone> Table<K, T> {
    fn new(n: usize) -> Self {
        Self(RefCell::new(vec![None; n]))
    }

    fn get(&self, key: K, read: impl FnOnce() -> T) -> T {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        key.hash(&mut h);
        let mut slots = self.0.borrow_mut();
        let i = h.finish() as usize % slots.len();
        if let Some((k, x)) = &slots[i] {
            if *k == key {
                return x.clone();
            }
        }
        let x = read();
        slots[i] = Some((key, x.clone()));
        x
    }
}

pub(super) struct Saved<'a, F: Field> {
    field: &'a F,
    values: Table<(Site, Option<u64>), Option<Value<F::At>>>,
    surfaces: Table<Site, (V, V, V)>,
}

impl<'a, F: Field> Saved<'a, F> {
    pub fn new(field: &'a F) -> Self {
        Self {
            field,
            values: Table::new(1024),
            surfaces: Table::new(128),
        }
    }
}

trait Branch: Field {
    fn key(from: &Self::At) -> Option<u64>;
}

impl Branch for Edge<'_> {
    // The fold field has a single branch. Edge::along is Edge::least.
    fn key(_: &()) -> Option<u64> {
        None
    }
}

impl Branch for Depth<'_> {
    // along_point uses only the instant to choose a local basin.
    // A global minimum at the same site is a separate question.
    fn key(from: &Self::At) -> Option<u64> {
        Some(from.at.to_bits())
    }
}

impl<F: Branch> Field for Saved<'_, F> {
    type At = F::At;
    fn least(&self, uv: Uv) -> Option<Value<Self::At>> {
        self.values
            .get((uv.map(f64::to_bits), None), || self.field.least(uv))
    }
    fn along(&self, uv: Uv, from: &Self::At) -> Option<Value<Self::At>> {
        self.values.get((uv.map(f64::to_bits), F::key(from)), || {
            self.field.along(uv, from)
        })
    }
    fn surface(&self, uv: Uv) -> (V, V, V) {
        self.surfaces
            .get(uv.map(f64::to_bits), || self.field.surface(uv))
    }
    fn bound(&self, cell: Rect) -> Option<Bound> {
        self.field.bound(cell)
    }
    fn split_scale(&self) -> Uv {
        self.field.split_scale()
    }
}
