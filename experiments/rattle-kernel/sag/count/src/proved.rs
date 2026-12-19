//! `//sag`'s `flat` as cargo compiles it, beside the two modules of the kernel's it is built on.
#[path = "../../../../../rust/cad-kernel/src/util/proved/exact.rs"]
mod exact;
#[path = "../../../../../rust/cad-kernel/src/util/proved/signs.rs"]
mod signs;
mod sag;
pub use sag::flat;
