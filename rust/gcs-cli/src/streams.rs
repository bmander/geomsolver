//! What a run says, written where a reader may have gone (#1056).
//!
//! `solventc part.sv | head -1` closes the pipe after one line, and std's `println!` panics at the
//! next one written.  A report nobody reads any more is no fault of the run's: these macros, which
//! stand in std's place all through the binary, drop what a closed pipe refuses, so the files asked
//! for are still written and the exit code is the run's own.  Any other failure (a report sent to a
//! full disk) stops the run as std's does, since what was asked to be kept was not.
use std::fmt::Arguments;
use std::io::{ErrorKind, Write};

/// `text` written to standard output, or to standard error (`err`).
pub fn write(err: bool, text: Arguments) {
    let (wrote, name) = match err {
        false => (std::io::stdout().write_fmt(text), "stdout"),
        true => (std::io::stderr().write_fmt(text), "stderr"),
    };
    match wrote {
        Err(e) if e.kind() != ErrorKind::BrokenPipe => panic!("failed printing to {name}: {e}"),
        _ => {}
    }
}

macro_rules! print {
    ($($t:tt)*) => { $crate::streams::write(false, format_args!($($t)*)) };
}

macro_rules! println {
    ($($t:tt)*) => { $crate::streams::write(false, format_args!("{}\n", format_args!($($t)*))) };
}

macro_rules! eprintln {
    ($($t:tt)*) => { $crate::streams::write(true, format_args!("{}\n", format_args!($($t)*))) };
}
