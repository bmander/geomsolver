//! Geometry that can survive an edit (#1126). A sketch's ordinary memos assume one set of
//! definitions. Across drawings even the same index and numbers can mean different operations,
//! face selections or units. Keep only successful constructions with their structural inputs.
use super::{faces::BodyFaces, lowering::Piece, MemoKey};
use crate::brep::{export::Exact, recipe};
use crate::model::{RegionTerm, Sketch, SolidDef};
use crate::progress::{made, Made};
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;
use std::sync::Arc;

/// A host's optional content-addressed store. The host owns the format/version envelope.
pub trait Store: std::fmt::Debug {
    fn exact_parts(&self) -> bool { false }
    fn load(&self, kind: &str, id: u64) -> Option<Vec<u8>>;
    fn save(&self, kind: &str, id: u64, bytes: Vec<u8>);
}

/// One entry of each kind per solid index, replaced on change.
#[derive(Debug, Default)]
pub struct Incremental {
    pub store: Option<Rc<dyn Store>>,
    faces: RefCell<BTreeMap<usize, (u64, [f64; 3], MemoKey, Arc<BodyFaces>)>>,
    rounds: RefCell<BTreeMap<usize, (Vec<RegionTerm>, MemoKey, Rc<Vec<Piece>>)>>,
    pub(crate) parts: RefCell<BTreeMap<usize, (u64, Exact)>>,
}

impl Incremental {
    /// An unsupported surface simply has no disk representation. Keep using it in memory.
    pub(crate) fn read_part(&self, id: u64) -> Option<Exact> {
        let bytes = self.store.as_ref().filter(|s| s.exact_parts())?.load("brep", id)?;
        let solid = crate::brep::swept::dump::read(std::str::from_utf8(&bytes).ok()?).ok()?;
        if solid.faces().is_empty() { return None }
        solid.check(1e-8 * solid.size().max(1.)).ok()?;
        Some(Exact { solid, pattern: None, indexed: None, swept: false, emptied: None })
    }

    pub(crate) fn save_part(&self, id: u64, x: &Exact) {
        if let Some(store) = self.store.as_ref().filter(|s| s.exact_parts()) {
            if let Ok(text) = crate::brep::swept::dump::write(&x.solid) {
                store.save("brep", id, text.into_bytes());
            }
        }
    }

    /// A stratum read during elaboration. Compare the actual recipe as well as its inputs
    /// (in drawing units). Shared or reflected operands can be built from a different instance
    /// by exact::nodes, and a swept solid by another route altogether. Leave those to the sketch.
    pub(super) fn faces(&self, sk: &Sketch, i: usize, build: impl FnOnce() -> Result<Arc<BodyFaces>, String>)
        -> Result<Arc<BodyFaces>, String> {
        if super::cad::contains_sweep(sk, i) { return build() }
        let mm = super::cad::millimetres(sk);
        let origin = super::frame_origin(sk, i, super::REPORT_UNIT);
        let Ok(r) = super::cad::recipe_about(sk, i, origin.map(|x| x * mm)) else { return build() };
        if r.nodes.iter().any(|n| {
            let j = n.id as usize;
            sk.shared(j) || sk.mirror_of(j).is_some()
        }) { return build() }
        let Some(&id) = recipe::identities(&r).get(&r.root) else { return build() };
        let key = MemoKey::at(sk, i, mm);
        if let Some((_, _, _, faces)) = self.faces.borrow().get(&i)
            .filter(|(was, at, read, _)| *was == id && *at == origin && *read == key) {
            made(Made::FacesReused, || sk.solid_name(i));
            return Ok(faces.clone());
        }
        let faces = build()?;
        self.faces.borrow_mut().insert(i, (id, origin, key, faces.clone()));
        Ok(faces)
    }

    /// A lowering reads its terms (including the paths of the faces and the weights of
    /// measurements), their solved numbers and the stratum, the last by identity.
    pub(super) fn round(&self, sk: &Sketch, i: usize, key: MemoKey,
        build: impl FnOnce() -> Result<Rc<Vec<Piece>>, String>) -> Result<Rc<Vec<Piece>>, String> {
        let SolidDef::Region { terms, .. } = &sk.solids[i].def else { return build() };
        if let Some((_, _, pieces)) = self.rounds.borrow().get(&i)
            .filter(|(was, read, _)| was == terms && *read == key) {
            made(Made::RoundReused, || sk.solid_name(i));
            return Ok(pieces.clone());
        }
        let pieces = build()?;
        self.rounds.borrow_mut().insert(i, (terms.clone(), key, pieces.clone()));
        Ok(pieces)
    }
}
