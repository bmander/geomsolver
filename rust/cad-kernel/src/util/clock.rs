//! Wall-clock time where the target has a clock. `std::time::Instant::now` panics on
//! `wasm32-unknown-unknown`, which has none: there an instant is nothing and every elapsed time
//! zero, so the core's progress and timing lines read zero in the browser and never stop it.
#[derive(Clone,Copy,Debug)]
pub struct Instant(#[cfg(not(target_arch = "wasm32"))] std::time::Instant);

impl Instant {
    #[cfg(not(target_arch = "wasm32"))]
    pub fn now() -> Instant { Instant(std::time::Instant::now()) }
    #[cfg(target_arch = "wasm32")]
    pub fn now() -> Instant { Instant() }
    #[cfg(not(target_arch = "wasm32"))]
    pub fn elapsed(&self) -> std::time::Duration { self.0.elapsed() }
    #[cfg(target_arch = "wasm32")]
    pub fn elapsed(&self) -> std::time::Duration { std::time::Duration::ZERO }
}

/// The processor time every thread of this process has spent, where the system tells it (Linux's
/// `/proc`, to a hundredth of a second).
fn cpu() -> Option<f64> {
    let stat = std::fs::read_to_string("/proc/self/stat").ok()?;
    // the command's name may hold anything, a bracket too: the fields are counted from its last
    let mut fields = stat.rsplit_once(')')?.1.split_ascii_whitespace().skip(11);
    let mut ticks = || fields.next()?.parse::<f64>().ok();
    Some((ticks()? + ticks()?) / 100.)
}

/// `f`, its wall and processor times said under the name `phase` where the context says its times
/// (`Say::Time`).
pub fn timed<T>(phase: &str,f: impl FnOnce() -> T) -> T {
    if !crate::timing() { return f() }
    let (now,before) = (Instant::now(),cpu());
    let out = f();
    let wall = now.elapsed().as_secs_f64();
    match before.zip(cpu()) {
        Some((a,b)) => eprintln!("sweep: {phase} {wall:.3} s wall, {:.2} s cpu",b-a),
        None => eprintln!("sweep: {phase} {wall:.3} s wall"),
    }
    out
}
