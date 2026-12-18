//! The kernel's own tests of the modules ported (`rust/cad-kernel/tests/`), each file the kernel's
//! with the edits `../PORT.md` lists, run by Rattle's test runner against the port.
#![cfg(test)]
mod fmath;
mod interval;
mod space;
