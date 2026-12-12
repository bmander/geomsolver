//! A short-lived compiler per assembly (#1126). Only the compiler keeps state. The client
//! sends its arguments and forwards the two output streams, including live progress. No model
//! or kernel data is deserialised, and no build product lives in the source directory.
use std::fs::{self, File};
use std::hash::{DefaultHasher, Hash, Hasher};
use std::io::{self, Read, Write};
use std::os::unix::fs::{DirBuilderExt, FileTypeExt, MetadataExt};
use std::os::unix::net::{UnixListener, UnixStream};
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::Mutex;
use std::time::{Duration, Instant};

const WORKER: &str = "--solventc-worker";
const IDLE: Duration = Duration::from_secs(120);
static OUTPUT: Mutex<Option<UnixStream>> = Mutex::new(None);

// A worker runs one request at a time. A progress message from a background thread is
// one frame too, so it can never split a line of the JSON report.
pub fn line(err: bool, args: std::fmt::Arguments<'_>) {
    if let Some(stream) = OUTPUT.lock().unwrap().as_mut() {
        let line = format!("{args}\n");
        let _ = stream.write_all(&[err as u8])
            .and_then(|_| stream.write_all(&(line.len() as u64).to_le_bytes()))
            .and_then(|_| stream.write_all(line.as_bytes()));
    } else if err { std::eprintln!("{args}") } else { std::println!("{args}") }
}

macro_rules! println {
    ($($t:tt)*) => { crate::session::line(false, format_args!($($t)*)) }
}
macro_rules! eprintln {
    ($($t:tt)*) => { crate::session::line(true, format_args!($($t)*)) }
}

/// A private directory even when the runtime directory is shared. Never follow another
/// user's link or connect to a socket in a directory they can write.
fn directory() -> io::Result<PathBuf> {
    extern "C" { fn geteuid() -> u32; }
    // SAFETY: POSIX geteuid takes no arguments and has no preconditions.
    let uid = unsafe { geteuid() };
    let root = std::env::var_os("XDG_RUNTIME_DIR").map(PathBuf::from)
        .unwrap_or_else(std::env::temp_dir);
    let dir = root.join(format!("solventc-{uid}"));
    match fs::DirBuilder::new().mode(0o700).create(&dir) {
        Err(e) if e.kind() != io::ErrorKind::AlreadyExists => return Err(e),
        _ => {}
    }
    let m = dir.symlink_metadata()?;
    if !m.is_dir() || m.uid() != uid || m.mode() & 0o077 != 0 {
        return Err(io::ErrorKind::PermissionDenied.into());
    }
    Ok(dir)
}

/// The kernel and standard library are linked into the executable. Even two local builds
/// with the same version must never share results.
fn socket(model: &str, exe: &Path, args: &[String]) -> io::Result<PathBuf> {
    let mut h = DefaultHasher::new();
    model.hash(&mut h);
    // These switches set process-wide defaults in the native export code.
    for pair in args.windows(2) {
        if matches!(pair[0].as_str(), "--kernel" | "--stl-backend" | "--verify-step") {
            pair.hash(&mut h);
        }
    }
    let cwd = std::env::current_dir()?;
    cwd.hash(&mut h);
    for m in [cwd.metadata()?, exe.metadata()?] {
        (m.dev(), m.ino()).hash(&mut h);
    }
    let m = exe.metadata()?;
    (m.len(), m.ctime(), m.ctime_nsec(), m.mtime(), m.mtime_nsec()).hash(&mut h);
    let mut vars: Vec<_> = std::env::vars_os()
        .filter(|(k, _)| k.as_encoded_bytes().starts_with(b"SOLVENT")).collect();
    vars.sort();
    vars.hash(&mut h);
    Ok(directory()?.join(format!("{:016x}.sock", h.finish())))
}

fn lock(path: &Path) -> io::Result<File> {
    let file = File::options().create(true).truncate(false).write(true)
        .open(path.with_file_name("start.lock"))?;
    file.lock()?;
    Ok(file)
}

fn connect(path: &Path, exe: &Path) -> io::Result<UnixStream> {
    let _lock = lock(path)?;
    match UnixStream::connect(path) {
        Ok(stream) => return Ok(stream),
        Err(e) if e.kind() == io::ErrorKind::ConnectionRefused => {
            if !path.symlink_metadata()?.file_type().is_socket() { return Err(e) }
            fs::remove_file(path)?;
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => {}
        Err(e) => return Err(e),
    }
    // The child acknowledges bind before we release the startup lock. It inherits no
    // terminal or pipes belonging to the calling process.
    let mut child = Command::new(exe).arg(WORKER).arg(path).process_group(0)
        .stdin(Stdio::null()).stdout(Stdio::piped()).stderr(Stdio::null()).spawn()?;
    if let Err(e) = child.stdout.take().unwrap().read_exact(&mut [0]) {
        let _ = child.wait();
        return Err(e);
    }
    UnixStream::connect(path)
}

/// Failure to set up a session is a clean build. Once a request has been sent never run
/// it twice: the worker may already have committed an output.
pub fn try_run(model: &str, args: &[String], terminal: bool) -> Option<u8> {
    // Low-level tracing writes directly to stderr or measures this process's CPU time.
    // Leave it in the caller, including when the kernel is asked to narrate its work.
    if gcs_core::brep::Say::ALL.iter().any(|s| std::env::var_os(s.variable()).is_some())
        || ["SOLVENT_ADMISSION_TIMES", "SOLVENT_AGREEMENT_TIMES", "SOLVENT_REFINE_TRACE",
            "SOLVENT_STAGE_TRACE"].iter().any(|v| std::env::var_os(v).is_some()) {
        return None;
    }
    let exe = std::env::current_exe().ok()?;
    let path = socket(model, &exe, args).ok()?;
    let mut stream = connect(&path, &exe).ok()?;
    let mut exchange = || -> io::Result<u8> {
        stream.write_all(&[terminal as u8])?;
        stream.write_all(args.join("\0").as_bytes())?;
        stream.shutdown(std::net::Shutdown::Write)?;
        loop {
            let mut kind = [0];
            stream.read_exact(&mut kind)?;
            if kind[0] == 2 {
                stream.read_exact(&mut kind)?;
                return Ok(kind[0]);
            }
            let mut len = [0; 8];
            stream.read_exact(&mut len)?;
            let n = u64::from_le_bytes(len);
            let mut frame = (&mut stream).take(n);
            let count = if kind[0] == 0 { io::copy(&mut frame, &mut io::stdout())? }
                else { io::copy(&mut frame, &mut io::stderr())? };
            if count != n { return Err(io::ErrorKind::UnexpectedEof.into()) }
        }
    };
    Some(exchange().unwrap_or_else(|e| {
        std::eprintln!("solventc: compiler session interrupted ({e}), retry with --clean");
        1
    }))
}

pub fn worker(args: &[String]) -> bool {
    if args.len() != 2 || args[0] != WORKER { return false }
    let _ = serve(Path::new(&args[1]));
    true
}

fn serve(path: &Path) -> io::Result<()> {
    if path.parent() != Some(&directory()?) { return Err(io::ErrorKind::PermissionDenied.into()) }
    let listener = UnixListener::bind(path)?;
    listener.set_nonblocking(true)?;
    io::stdout().write_all(b"\n")?;
    let mut compiler = crate::Compiler::default();
    let mut last = Instant::now();
    loop {
        let (mut stream, _) = match listener.accept() {
            Ok(pair) => pair,
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                if last.elapsed() < IDLE {
                    std::thread::sleep(Duration::from_millis(50));
                    continue;
                }
                // Don't retire while a client is connecting.
                let _lock = lock(path)?;
                match listener.accept() {
                    Ok(pair) => pair,
                    Err(_) => return fs::remove_file(path),
                }
            }
            Err(e) => return Err(e),
        };
        stream.set_read_timeout(Some(Duration::from_secs(5)))?;
        let mut terminal = [0];
        stream.read_exact(&mut terminal)?;
        let mut request = String::new();
        stream.read_to_string(&mut request)?;
        let args: Vec<_> = request.split('\0').map(String::from).collect();
        *OUTPUT.lock().unwrap() = Some(stream.try_clone()?);
        crate::cad::progress::restart();
        let code = crate::run(&args, terminal[0] != 0, Some(&mut compiler));
        OUTPUT.lock().unwrap().take();
        let _ = stream.write_all(&[2, code]);
        last = Instant::now();
    }
}
