//! Solvent object files. The source stays authoritative. Always link it again, then
//! instantiate the object only for exactly the inputs it was compiled against. The
//! original sketch is separate from its optional solution, so a different solver can
//! start from the authored seeds. Neither includes the process's transient caches.
use crate::archive::{Reader, Wire};
use crate::model::Sketch;
use crate::program::Elaborated;
use crate::solve::SolveResult;
use crate::style::{Presented, Sheet};
use crate::syntax::Program;

pub const COMPILER: &str = env!("SOLVENT_OBJECT_ID");
const MAGIC: &[u8] = b"SVO\x01";

/// Stable over native and wasm builds, independent of timestamps, paths and word size.
pub fn key(p: &Program) -> u64 {
    let mut inputs = COMPILER.to_owned();
    for s in std::iter::once(p.text()).chain(p.modules.iter().flat_map(|m| [m.name.as_str(), m.text.as_str()])) {
        inputs.push_str(&format!("{}#", s.len()));
        inputs.push_str(s);
    }
    for m in &p.modules {
        if let Some(g) = &m.given { inputs.push_str(&format!(":{}:{}:{}", m.base, g.digest, g.len)); }
    }
    crate::modules::digest(&inputs)
}

/// Integrity check for trusted build products. Check the whole payload before decoding
/// any lengths or using any entity indices. This is not a signature for third-party code.
pub fn pack(id: u64, mut payload: Vec<u8>) -> Vec<u8> {
    let mut out = MAGIC.to_vec();
    out.extend_from_slice(COMPILER.as_bytes());
    out.extend(id.to_le_bytes());
    out.extend(crate::modules::digest_bytes(&payload).to_le_bytes());
    out.append(&mut payload);
    out
}

pub fn unpack(id: u64, bytes: &[u8]) -> Option<&[u8]> {
    let data = bytes.strip_prefix(MAGIC)?.strip_prefix(COMPILER.as_bytes())?
        .strip_prefix(&id.to_le_bytes())?;
    let (sum, payload) = data.split_at_checked(8)?;
    (sum == crate::modules::digest_bytes(payload).to_le_bytes()).then_some(payload)
}

pub type Solution = (Sketch, SolveResult);

pub fn compile(e: &Elaborated, solved: Option<(&Sketch, &SolveResult)>) -> Option<Vec<u8>> {
    if e.taken || !e.ok() { return None }
    let mut out = Vec::new();
    e.put(&mut out)?;
    e.sketch.sheet().put(&mut out)?;
    let solved = solved.filter(|(_, r)| r.settled());
    solved.is_some().put(&mut out)?;
    if let Some((sk, result)) = solved {
        sk.put(&mut out)?;
        result.put(&mut out)?;
    }
    Some(pack(key(&e.program), out))
}

/// Reattach fresh syntax and presentation. The latter lives in the sketch's type-erased
/// annex in memory, but is a typed part of the language's object file.
pub fn instantiate(p: &Program, bytes: &[u8]) -> Option<(Elaborated, Option<Solution>)> {
    let mut r = Reader::new(unpack(key(p), bytes)?);
    let mut e: Elaborated = r.read()?;
    if !e.ok() || e.taken { return None }
    e.program = p.clone();
    e.sketch.presentation.set(r.read::<Sheet>()?);
    let mut solved: Option<Solution> = r.read()?;
    if let Some((sk, result)) = &mut solved {
        if !result.settled() || sk.params.len() != e.sketch.params.len() { return None }
        sk.presentation = e.sketch.presentation.clone();
    }
    r.done().then_some((e, solved))
}

/// A component product, independent of its enclosing document's source key. The
/// caller enumerates everything its compilation or isolated solve actually reads.
pub(crate) struct Slot<'a> {
    store: &'a dyn crate::solid::Store,
    kind: &'static str,
    id: u64,
}

impl<'a> Slot<'a> {
    pub fn new(sk: &'a Sketch, kind: &'static str, inputs: impl FnOnce(&mut Vec<u8>) -> Option<()>)
        -> Option<Self> {
        let store = sk.caches.incremental.as_ref()?.store.as_deref()?;
        let mut bytes = kind.as_bytes().to_vec();
        inputs(&mut bytes)?;
        Some(Self { store, kind, id: crate::modules::digest_bytes(&bytes) })
    }

    pub fn load<T: Wire>(&self) -> Option<T> {
        let bytes = self.store.load(self.kind, self.id)?;
        let mut reader = Reader::new(&bytes);
        let value = reader.read()?;
        reader.done().then_some(value)
    }

    pub fn save(&self, value: &impl Wire) {
        let mut bytes = Vec::new();
        if value.put(&mut bytes).is_some() { self.store.save(self.kind, self.id, bytes); }
    }
}

/// A bounded component store for a live editor or compiler session. The geometry
/// cache itself belongs to the document, and is released when the editor drops it.
#[derive(Debug, Default)]
pub struct Components(std::cell::RefCell<std::collections::BTreeMap<u64, Vec<u8>>>);

impl crate::solid::Store for Components {
    fn load(&self, _kind: &str, id: u64) -> Option<Vec<u8>> {
        self.0.borrow().get(&id).cloned()
    }

    fn save(&self, _kind: &str, id: u64, bytes: Vec<u8>) {
        if bytes.len() > 65536 { return }
        let mut entries = self.0.borrow_mut();
        if entries.len() >= 256 { entries.clear(); }
        entries.insert(id, bytes);
    }
}
