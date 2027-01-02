//! Geometry that can survive an edit (#1126). A sketch's ordinary memos assume one set of
//! definitions. Across drawings even the same index and numbers can mean different operations,
//! face selections or units. Keep only successful constructions with their structural inputs.
use super::{faces::BodyFaces, lowering::Piece, MemoKey};
use crate::brep::{export::Exact, recipe};
use crate::archive::{Reader, Wire};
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

/// One entry of each kind per solid index, replaced on change.  Each is read only where its key is
/// the same to the last bit (`MemoKey::exactly`), as the store's digest of it is.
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
        Some(Exact { solid, pattern: None, indexed: None, swept: false, held: None, emptied: None, blanks: Vec::new() })
    }

    pub(crate) fn save_part(&self, id: u64, x: &Exact) {
        if let Some(store) = self.store.as_ref().filter(|s| s.exact_parts()) {
            if let Ok(text) = crate::brep::swept::dump::write(&x.solid) {
                store.save("brep", id, text.into_bytes());
            }
        }
    }

    /// **What solid `i`'s exact B-rep is made of**: `recipe`'s identity of its root, and for each
    /// operand placed from another solid of its binding or reflected (`Sketch::bound`), which
    /// `exact::nodes` reads built rather than from the recipe, that solid's own and where it is
    /// carried. None for a sweep, built by another route altogether.
    pub(super) fn identity(sk: &Sketch, i: usize, recipe: &recipe::Recipe) -> Option<u64> {
        if super::cad::contains_sweep(sk, i) { return None }
        let mut bytes = Vec::new();
        recipe::identities(recipe).get(&recipe.root)?.put(&mut bytes)?;
        for n in &recipe.nodes {
            let j = n.id as usize;
            if j == i || !(sk.shared(j) || sk.mirror_of(j).is_some()) { continue }
            for b in sk.bound(j).into_iter().flat_map(|b| b.tried(j)) {
                let mm = super::cad::millimetres(sk);
                let origin = super::frame_origin(sk, b.rep, super::REPORT_UNIT);
                let of = super::cad::recipe_about(sk, b.rep, origin.map(|x| x * mm)).ok()?;
                recipe::identities(&of).get(&of.root)?.put(&mut bytes)?;
                origin.put(&mut bytes)?;
                format!("{:?} {:?} {:?}", b.raw, b.mirror, b.names).put(&mut bytes)?;
            }
        }
        Some(crate::archive::digest_bytes(&bytes))
    }

    /// **Solid `i`'s exact B-rep another run made of the same recipe** (`identity`, `origin`),
    /// read back, else `build`ed and kept: a body is built once however many documents or edits
    /// read it, so what an edit costs is the bodies it changes. The boundary read back is checked
    /// as a part's is (`read_part`); one no file writes is built by each run.
    pub(super) fn body(&self, sk: &Sketch, i: usize, recipe: &recipe::Recipe, mm: f64, origin: [f64; 3],
        build: impl FnOnce() -> Result<super::exact::Exact, String>) -> Result<super::exact::Exact, String> {
        let entry = self.store.as_ref().filter(|s| s.exact_parts())
            .and_then(|store| {
                let mut bytes = Vec::new();
                (Self::identity(sk, i, recipe)?, mm, origin).put(&mut bytes)?;
                Some((store, crate::archive::digest_bytes(&bytes)))
            });
        let Some((store, id)) = entry else { return build() };
        let read = || {
            let bytes = store.load("body", id)?;
            let mut reader = Reader::new(&bytes);
            let (text, leading, named) = reader.read::<(String, Vec<String>, Vec<(String, String)>)>()?;
            if !reader.done() { return None }
            let brep = crate::brep::swept::dump::read(&text).ok()?;
            brep.check(1e-8 * brep.size().max(1.)).ok()?;
            Some(super::exact::Exact { brep, mm, origin, leading: leading.into_iter().collect(), named })
        };
        if let Some(x) = read() {
            made(Made::BodyReused, || sk.solid_name(i));
            return Ok(x);
        }
        let x = build()?;
        if let Ok(text) = crate::brep::swept::dump::write(&x.brep) {
            let mut bytes = Vec::new();
            let leading: Vec<String> = x.leading.iter().cloned().collect();
            if (text, leading, x.named.clone()).put(&mut bytes).is_some() { store.save("body", id, bytes); }
        }
        Ok(x)
    }

    /// **What `sk`'s store keeps of `kind` under `id`, else what `make` makes, kept**: `id` the
    /// digest of everything `make` reads.  A refusal is made again each time, and so is what has
    /// no form in a file (`Wire`).
    pub(super) fn kept<T: Wire>(sk: &Sketch, kind: &str, id: u64, make: impl FnOnce() -> Result<T, String>)
        -> Result<T, String> {
        let Some(store) = sk.caches.incremental.as_ref().and_then(|i| i.store.as_ref())
            .filter(|s| s.exact_parts()) else { return make() };
        let read = || {
            let bytes = store.load(kind, id)?;
            let mut reader = Reader::new(&bytes);
            let item = reader.read::<T>()?;
            reader.done().then_some(item)
        };
        if let Some(item) = read() { return Ok(item) }
        let item = make()?;
        let mut bytes = Vec::new();
        if item.put(&mut bytes).is_some() { store.save(kind, id, bytes); }
        Ok(item)
    }

    /// A stratum read during elaboration. Compare the actual recipe as well as its inputs
    /// (in drawing units), with what its placed and reflected operands are of (`identity`).
    pub(super) fn faces(&self, sk: &Sketch, i: usize, build: impl FnOnce() -> Result<Arc<BodyFaces>, String>)
        -> Result<Arc<BodyFaces>, String> {
        let mm = super::cad::millimetres(sk);
        let origin = super::frame_origin(sk, i, super::REPORT_UNIT);
        let Ok(r) = super::cad::recipe_about(sk, i, origin.map(|x| x * mm)) else { return build() };
        let Some(id) = Self::identity(sk, i, &r) else { return build() };
        let key = MemoKey::at(sk, i, mm);
        if let Some((_, _, _, faces)) = self.faces.borrow().get(&i)
            .filter(|(was, at, read, _)| *was == id && *at == origin && *read == key) {
            made(Made::FacesReused, || sk.solid_name(i));
            return Ok(faces.clone());
        }
        let faces = build()?;
        self.faces.borrow_mut().insert(i, (id, origin, key.exactly(), faces.clone()));
        Ok(faces)
    }

    /// A persisted lowering must identify the stratum by value. Only admit
    /// strata for which faces() proved a complete static recipe. The held Arc
    /// ties this lookup to the precise body read during recognition.
    fn region_key(&self, terms: &Vec<RegionTerm>, key: &MemoKey) -> Option<u64> {
        let [body] = key.strata.as_slice() else { return None };
        let faces = self.faces.borrow();
        let (recipe, origin, input, _) = faces.values().find(|(_, _, _, f)| Arc::ptr_eq(f, body))?;
        let mut bytes = Vec::new();
        recipe.put(&mut bytes)?;
        origin.put(&mut bytes)?;
        input.reads.put(&mut bytes)?;
        terms.put(&mut bytes)?;
        key.reads.put(&mut bytes)?;
        Some(crate::archive::digest_bytes(&bytes))
    }

    /// A lowering reads its terms (including the paths of the faces and the weights of
    /// measurements), their solved numbers and the stratum, the last by identity.
    pub(super) fn round(&self, sk: &Sketch, i: usize, key: MemoKey,
        build: impl FnOnce() -> Result<Rc<Vec<Piece>>, super::lowering::Refusal>)
        -> Result<Rc<Vec<Piece>>, super::lowering::Refusal> {
        let SolidDef::Region { terms, .. } = &sk.solids[i].def else { return build() };
        if let Some(pieces) = self.round_kept(sk, i, &key) {
            return Ok(pieces);
        }
        let entry = self.round_entry(terms, &key);
        let pieces = build()?;
        if let Some((store, id)) = entry {
            let mut bytes = Vec::new();
            if pieces.put(&mut bytes).is_some() { store.save("round", id, bytes); }
        }
        self.rounds.borrow_mut().insert(i, (terms.clone(), key.exactly(), pieces.clone()));
        Ok(pieces)
    }

    /// Where a region's pieces are kept on the disk, where they are.
    fn round_entry(&self, terms: &Vec<RegionTerm>, key: &MemoKey) -> Option<(&Rc<dyn Store>, u64)> {
        let store = self.store.as_ref().filter(|s| s.exact_parts())?;
        Some((store, self.region_key(terms, key)?))
    }

    /// Region `i`'s pieces as they were kept, here or on the disk, against `key`; `None` where they
    /// are to be built.
    pub(super) fn round_kept(&self, sk: &Sketch, i: usize, key: &MemoKey) -> Option<Rc<Vec<Piece>>> {
        let SolidDef::Region { terms, .. } = &sk.solids[i].def else { return None };
        let here = self.rounds.borrow().get(&i)
            .filter(|(was, read, _)| was == terms && read == key).map(|(_, _, pieces)| pieces.clone());
        let pieces = match here {
            Some(pieces) => pieces,
            None => {
                let (store, id) = self.round_entry(terms, key)?;
                let bytes = store.load("round", id)?;
                let mut reader = Reader::new(&bytes);
                let pieces = Rc::new(reader.read::<Vec<Piece>>().filter(|_| reader.done())?);
                self.rounds.borrow_mut().insert(i, (terms.clone(), key.clone().exactly(), pieces.clone()));
                pieces
            }
        };
        made(Made::RoundReused, || sk.solid_name(i));
        Some(pieces)
    }
}
