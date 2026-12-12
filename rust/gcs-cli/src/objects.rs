//! The disk side of the object cache. A directory chosen by the caller is trusted
//! like the compiler itself. A failed cache read or write never breaks the build.
use gcs_core::{object, solid::Store};
use std::path::PathBuf;

#[derive(Debug)]
pub struct Directory(pub PathBuf);

impl Directory {
    pub fn file(&self, kind: &str, id: u64) -> PathBuf {
        self.0.join(object::COMPILER).join(format!("{id:016x}.{kind}"))
    }

    pub fn write(&self, kind: &str, id: u64, bytes: &[u8]) {
        let file = self.file(kind, id);
        if std::fs::create_dir_all(file.parent().unwrap()).is_ok() {
            if let Some(path) = file.to_str() { let _ = crate::cad::output::write(path, bytes); }
        }
    }
}

impl Store for Directory {
    fn exact_parts(&self) -> bool { true }

    fn load(&self, kind: &str, id: u64) -> Option<Vec<u8>> {
        let data = std::fs::read(self.file(kind, id)).ok()?;
        Some(object::unpack(id, &data)?.to_vec())
    }

    fn save(&self, kind: &str, id: u64, bytes: Vec<u8>) {
        self.write(kind, id, &object::pack(id, bytes));
    }
}
