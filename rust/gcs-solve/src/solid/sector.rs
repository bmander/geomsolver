//! One sector of an indexed body, its indexing and the boundary through the gaps its cuts leave,
//! is the kernel's (`brep::swept::sector`, #721 F2c), and so are the readings of a recipe it takes
//! (`brep::recipe`'s `sphere_centres` and `blank_from`).
pub use crate::brep::swept::sector::*;
pub use crate::brep::recipe::{blank_from,sphere_centres};
