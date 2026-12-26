//! Solvent object files. The source stays authoritative. Always link it again, then
//! instantiate the object only for exactly the inputs it was compiled against. The
//! original sketch is separate from its optional solution, so a different solver can
//! start from the authored seeds. Neither includes the process's transient caches.
use crate::archive::{Reader, Wire};
use crate::model::{MeshedFrom, Sketch};
use crate::program::Elaborated;
use crate::solve::SolveResult;
use crate::style::{Presented, Sheet};
use crate::syntax::Program;

pub const COMPILER: &str = env!("SOLVENT_OBJECT_ID");
const COMPILED: &[u8] = b"SVO\x03";
const SOLVED: &[u8] = b"SVS\x03";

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
pub fn pack(id: u64, payload: Vec<u8>, solved: bool) -> Vec<u8> {
    let mut out = if solved { SOLVED } else { COMPILED }.to_vec();
    out.extend_from_slice(COMPILER.as_bytes());
    out.extend(id.to_le_bytes());
    out.extend(crate::modules::digest_bytes(&payload).to_le_bytes());
    out.extend(payload);
    out
}

fn open(bytes: &[u8]) -> Option<(bool, u64, &[u8])> {
    let solved = bytes.starts_with(SOLVED);
    let data = bytes.strip_prefix(if solved { SOLVED } else { COMPILED })?
        .strip_prefix(COMPILER.as_bytes())?;
    let (key, data) = data.split_at_checked(8)?;
    let (sum, payload) = data.split_at_checked(8)?;
    if sum != crate::modules::digest_bytes(payload).to_le_bytes() { return None }
    Some((solved, u64::from_le_bytes(key.try_into().ok()?), payload))
}

pub fn unpack(id: u64, bytes: &[u8], solved: bool) -> Option<&[u8]> {
    let (kind, key, data) = open(bytes)?;
    (kind == solved && key == id).then_some(data)
}

pub type Solution = (Sketch, SolveResult);
pub type Parts = std::collections::BTreeMap<(String, u64), Vec<u8>>;

/// A module's declarations before linking. No imports, caller-specific names,
/// parameter bindings or preview geometry are installed into another program here.
pub fn definitions(text: &str) -> Option<Vec<u8>> {
    let (p, errors) = crate::syntax::parse(text);
    if !errors.is_empty() { return None }
    let mut out = Vec::new();
    p.put(&mut out)?;
    Some(out)
}

/// Install the definitions in the caller's source and statement number spaces.
pub fn relocate(bytes: &[u8], base: usize, first: u32) -> Option<Program> {
    let mut r = Reader::new(bytes);
    r.source_base = base.try_into().ok()?;
    r.first_stmt = first;
    let mut p: Program = r.read()?;
    p.set_next_stmt(p.next_stmt().checked_add(first)?);
    r.done().then_some(p)
}

fn section<'a>(r: &mut Reader<'a>) -> Option<&'a [u8]> {
    let n = r.read::<u32>()?;
    r.take(n as usize)
}

/// Both files carry the relocatable definition section. A standalone solve can
/// start here even when the original source file is no longer beside the object.
pub fn module(bytes: &[u8]) -> Option<&[u8]> {
    let (_, _, payload) = open(bytes)?;
    section(&mut Reader::new(payload))
}

/// Only content-addressed exact parts can cross a change of enclosing model.
/// Export will look them up by the actual solved recipe, independent of the name.
pub fn parts(bytes: &[u8]) -> Option<Parts> {
    let (solved, _, payload) = open(bytes)?;
    let mut r = Reader::new(payload);
    section(&mut r)?;
    if solved { r.read() } else { Some(Parts::new()) }
}

pub fn compile(e: &Elaborated, solved: Option<(&Sketch, &SolveResult)>) -> Option<Vec<u8>> {
    archive(e, solved, &Parts::new())
}

/// A solved file is self-contained, including its editable compiled section.
/// Exact parts are optional and checked again by recipe identity at export.
pub fn archive(e: &Elaborated, solved: Option<(&Sketch, &SolveResult)>, parts: &Parts) -> Option<Vec<u8>> {
    if e.taken || !e.ok() { return None }
    let mut out = Vec::new();
    let defs = definitions(e.program.text())?;
    u32::try_from(defs.len()).ok()?.put(&mut out)?;
    out.extend(defs);
    let solved = solved.filter(|(_, r)| r.settled());
    if solved.is_some() { parts.put(&mut out)?; }
    e.put(&mut out)?;
    e.sketch.meshed_from().put(&mut out)?;
    e.sketch.sheet().put(&mut out)?;
    if let Some((sk, result)) = solved {
        sk.put(&mut out)?;
        sk.meshed_from().put(&mut out)?;
        result.put(&mut out)?;
    }
    Some(pack(key(&e.program), out, solved.is_some()))
}

pub fn instantiate(p: &Program, bytes: &[u8]) -> Option<(Elaborated, Option<Solution>)> {
    restore(p, bytes).map(|(e, result, _)| (e, result))
}

pub fn restore(p: &Program, bytes: &[u8]) -> Option<(Elaborated, Option<Solution>, Parts)> {
    let (solved, id, payload) = open(bytes)?;
    if key(p) != id { return None }
    let mut r = Reader::new(payload);
    section(&mut r)?;
    let parts = if solved { r.read()? } else { Parts::new() };
    let mut e: Elaborated = r.read()?;
    if !e.ok() || e.taken { return None }
    e.program = p.clone();
    let written: Vec<MeshedFrom> = r.read()?;
    if !e.sketch.mesh_from(&written, &[]) { return None }
    e.sketch.presentation.set(r.read::<Sheet>()?);
    let answer = if solved {
        let mut sk: Sketch = r.read()?;
        let from: Vec<MeshedFrom> = r.read()?;
        let result: SolveResult = r.read()?;
        if !result.settled() || sk.params.len() != e.sketch.params.len() { return None }
        let held: Vec<_> = written.into_iter().zip(e.sketch.meshed.values().cloned()).collect();
        if !sk.mesh_from(&from, &held) { return None }
        sk.presentation = e.sketch.presentation.clone();
        Some((sk, result))
    } else { None };
    r.done().then_some((e, answer, parts))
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

/// A bounded component store for a live editor. The geometry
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
