//! All state crossing an invocation boundary is a file. An explicit input must
//! read successfully. An optional cache miss always leaves the source build.
use gcs_core::{modules, object, solid::Store, syntax::Program};
use std::{cell::RefCell, collections::BTreeMap, path::PathBuf};

#[derive(Debug)]
pub struct Directory(pub PathBuf);

impl Directory {
    pub fn user() -> Option<Self> {
        let path = std::env::var_os(if cfg!(windows) { "LOCALAPPDATA" } else { "XDG_CACHE_HOME" })
            .map(PathBuf::from).filter(|p| p.is_absolute())
            .or_else(|| std::env::var_os("HOME").map(PathBuf::from).filter(|p| p.is_absolute())
                .map(|p| p.join(".cache")))?;
        Some(Self(path.join("solventc")))
    }

    fn file(&self, kind: &str, id: u64) -> PathBuf {
        // Reserve the public file extensions for complete, standalone models.
        let root = self.0.join(object::COMPILER);
        match kind {
            "model" => root.join(format!("{id:016x}.svo")),
            "solution" => root.join(format!("{id:016x}.svs")),
            _ => root.join(kind).join(format!("{id:016x}")),
        }
    }

    pub fn write(&self, kind: &str, id: u64, bytes: &[u8]) {
        let file = self.file(kind, id);
        if std::fs::create_dir_all(file.parent().unwrap()).is_ok() {
            if let Some(path) = file.to_str() { let _ = crate::cad::output::write(path, bytes); }
        }
    }

    pub fn model(&self, prog: &Program) -> Option<(gcs_core::program::Elaborated, Option<object::Solution>, object::Parts)> {
        let id = object::key(prog);
        ["solution", "model"].iter().find_map(|kind| {
            object::restore(prog, &std::fs::read(self.file(kind, id)).ok()?)
        })
    }
}

fn solved(kind: &str) -> bool { matches!(kind, "solution" | "pose" | "brep" | "round") }

/// Explicit module definitions, and exact bodies taken from or destined for an
/// explicit solved file. Nothing here survives the command that owns it.
#[derive(Debug, Default)]
pub struct Inputs {
    pub directory: Option<Directory>,
    modules: BTreeMap<String, (String, Vec<u8>)>,
    pub parts: RefCell<object::Parts>,
    pub collect: bool,
    pub verbose: bool,
}

pub fn read(path: &str) -> Result<(Program, Vec<u8>), String> {
    let data = std::fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    let p = object::module(&data).and_then(|defs| object::relocate(defs, 0, 0))
        .ok_or_else(|| format!("{path}: invalid or incompatible Solvent object"))?;
    Ok((p, data))
}

impl Inputs {
    pub fn import(&mut self, arg: &str) -> Result<(), String> {
        let (name, path) = arg.split_once('=').filter(|(k, v)| !k.is_empty() && !v.is_empty())
            .ok_or("--module needs NAME=PATH")?;
        let (p, data) = read(path)?;
        let defs = object::module(&data).unwrap().to_vec();
        self.parts.get_mut().extend(object::parts(&data).ok_or("invalid module parts")?);
        if self.modules.insert(name.to_string(), (p.text().to_string(), defs)).is_some() {
            return Err(format!("module `{name}` supplied twice"))
        }
        Ok(())
    }

    pub fn resolve(&self, name: &str) -> Option<modules::Found> {
        self.modules.get(name).map(|(text, _)| text.clone().into())
    }

    pub fn active(&self) -> bool {
        self.exact_parts() || !self.modules.is_empty()
    }
}

impl Store for Inputs {
    fn exact_parts(&self) -> bool {
        self.directory.is_some() || self.collect || !self.parts.borrow().is_empty()
    }

    fn load(&self, kind: &str, id: u64) -> Option<Vec<u8>> {
        if matches!(kind, "brep" | "round") {
            if let Some(bytes) = self.parts.borrow().get(&(kind.into(), id)) { return Some(bytes.clone()) }
        }
        if kind == "module" {
            for (name, (text, defs)) in &self.modules {
                if modules::digest(text) == id {
                    if self.verbose { crate::cad::progress::stage(&format!("linked compiled module {name}")); }
                    return Some(defs.clone())
                }
            }
        }
        let data = std::fs::read(self.directory.as_ref()?.file(kind, id)).ok()?;
        let bytes = object::unpack(id, &data, solved(kind))?.to_vec();
        if self.collect && matches!(kind, "brep" | "round") {
            self.parts.borrow_mut().insert((kind.into(), id), bytes.clone());
        }
        Some(bytes)
    }

    fn save(&self, kind: &str, id: u64, bytes: Vec<u8>) {
        if self.collect && matches!(kind, "brep" | "round") {
            self.parts.borrow_mut().insert((kind.into(), id), bytes.clone());
        }
        if let Some(dir) = &self.directory {
            dir.write(kind, id, &object::pack(id, bytes, solved(kind)));
        }
    }
}
