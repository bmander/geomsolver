//! What an export says while it works: prose on stderr, and the stage keys a harness reads.
#![cfg_attr(not(feature="occt"),allow(dead_code))]
pub use gcs_core::solid::export::Stage;

/// Progress on stderr: a member takes minutes, and the JSON report owns stdout. Each line
/// carries the time since the first, so a whole export reads as one timeline.
static START: std::sync::Mutex<Option<std::time::Instant>> = std::sync::Mutex::new(None);

fn started() -> std::time::Instant {
    *START.lock().unwrap().get_or_insert_with(std::time::Instant::now)
}

pub fn stage(message: &str) {
    let at = started().elapsed().as_secs_f64();
    eprintln!("solventc: [{at:7.1} s] {message}");
}

/// A note against a file an export wrote (`solventc: PATH: …`, a sliver its solid holds, #836):
/// said in turn with the progress, but carrying no time — it is about the file, not the timeline.
pub fn note(message: &str) {
    eprintln!("solventc: {message}");
}

/// Start the timeline now, if nothing has: an export's lines count from its start.
pub fn start() { started(); }

/// A stage completed, for a harness: with `SOLVENT_STAGE_TRACE` naming a file, one line
/// `key<TAB>seconds` is appended to it, the keys `Stage::key`'s in the order `Stage::ORDER`
/// completes them. Independent of the prose lines, which may change.
pub fn mark(stage: Stage) { trace(stage.key()); }

/// A stage refused, for the same harness: the line `refused:key<TAB>seconds`.
pub fn refused(stage: Stage) { trace(&format!("refused:{}",stage.key())); }

fn trace(key: &str) {
    // the stage on the native kernel's probe clock, on the thread it completes (phase 0's
    // measurement, `backend/probe.hpp`)
    #[cfg(feature="occt")]
    if let Ok(key) = std::ffi::CString::new(key) {
        extern "C" { fn solvent_cad_probe_mark(key: *const std::os::raw::c_char); }
        unsafe { solvent_cad_probe_mark(key.as_ptr()) }
    }
    let Ok(path) = std::env::var("SOLVENT_STAGE_TRACE") else { return };
    let at = started().elapsed().as_secs_f64();
    use std::io::Write;
    if let Ok(mut file) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
        match processor() { Some(cpu) => { let _ = writeln!(file,"{key}\t{at:.3}\t{cpu:.3}"); }
            None => { let _ = writeln!(file,"{key}\t{at:.3}"); } }
    }
}

/// The processor time the process has used, every thread's (seconds), where the platform says:
/// a trace's third column, the work a stage did beside the time it took.
fn processor() -> Option<f64> {
    #[cfg(unix)]
    {
        #[repr(C)] struct Timeval { seconds: i64,micros: i64 }
        #[repr(C)] struct Usage { user: Timeval,system: Timeval,rest: [i64;14] }
        extern "C" { fn getrusage(who: i32,usage: *mut Usage) -> i32; }
        let mut usage = Usage {user:Timeval {seconds:0,micros:0},system:Timeval {seconds:0,micros:0},rest:[0;14]};
        // (a timeval's microseconds are 32 bits on macOS and padded to 64; read as the low half)
        if unsafe { getrusage(0,&mut usage) } != 0 { return None }
        let t = |v: &Timeval| v.seconds as f64+(v.micros & 0xffff_ffff) as f64*1e-6;
        Some(t(&usage.user)+t(&usage.system))
    }
    #[cfg(not(unix))]
    { None }
}
