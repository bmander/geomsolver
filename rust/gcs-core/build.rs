//! Native and wasm builds of the same compiler must agree on object identities. Include
//! the source of all three layers, even for two untagged builds with the same version.
use std::{fs, path::Path};

fn fingerprint(path: &Path, id: &mut u64) {
    if path.is_dir() {
        let mut entries: Vec<_> = fs::read_dir(path).unwrap().map(|e| e.unwrap().path()).collect();
        entries.sort();
        for p in entries { fingerprint(&p, id); }
    } else if path.extension().is_some_and(|e| e == "rs") {
        for b in path.file_name().unwrap().as_encoded_bytes().iter().copied()
            .chain(fs::read(path).unwrap()) {
            *id = (*id ^ b as u64).wrapping_mul(0x100000001b3);
        }
    }
}

fn main() {
    let mut id = 0xcbf29ce484222325;
    for path in ["src", "../gcs-solve/src", "../cad-kernel/src"] {
        println!("cargo:rerun-if-changed={path}");
        fingerprint(Path::new(path), &mut id);
    }
    println!("cargo:rustc-env=SOLVENT_OBJECT_ID={id:016x}");
}
