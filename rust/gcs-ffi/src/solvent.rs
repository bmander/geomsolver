//! Solvent: the program a sketch is written as, elaborated, coloured and reported.

use super::*;
use gcs_core::modules::Found;

/* -- Solvent: the program a sketch is written as ----------------------------------- */

thread_local! {
    static COMPONENTS: std::rc::Rc<gcs_core::object::Components> = Default::default();
}

fn incremental() -> std::rc::Rc<gcs_core::solid::Incremental> {
    let mut cache = gcs_core::solid::Incremental::default();
    cache.store = Some(COMPONENTS.with(Clone::clone));
    std::rc::Rc::new(cache)
}

/// Read and elaborate a program.
///
/// Never null except when there is no memory: a program full of errors still comes back, with
/// whatever geometry it could build and the diagnostics beside it, because a panel has to show
/// the drawing *and* the error.  Whether to adopt the result is the caller's, from the report.
#[no_mangle]
pub unsafe extern "C" fn gcs_program_elaborate(ptr: *const u8, len: usize) -> *mut Elaborated {
    guard(std::ptr::null_mut(), move || {
        let src = as_str(ptr, len);
        // the browser has no filesystem, so a `use` resolves against what the host handed over
        // (`gcs_module_set`) and then the library compiled in — the CLI's own order, beside the
        // document first
        let (mut prog, errs) = syntax::parse(src);
        let mut linked = COMPONENTS.with(|store| {
            gcs_core::modules::link_with(&mut prog, &mut resolve_module, store.as_ref())
        });
        let mut e = program::elaborate_with(&prog, Some(incremental()));
        // the parser's complaints come first, in the order they were found: they are about the
        // text, and everything after them is about a text that was already wrong
        let mut all: Vec<program::Diag> = errs
            .iter()
            .map(|s| program::Diag::new(program::Code::E100, s.span, None, s.message.clone()))
            .collect();
        all.append(&mut linked);
        all.append(&mut e.diags);
        e.diags = all;
        Box::into_raw(Box::new(e))
    })
}

thread_local! {
    /// Module texts the host has handed over.  `solventc` reads `engine.parts` as
    /// `engine/parts.sv` beside the document and comes to the library second; a browser has no
    /// beside unless its page has a server to ask, and this is where what it fetched goes.
    /// Asked before the library, so a text the host supplies wins over the copy compiled in.
    /// Each kept as `link` is handed it (`modules::Found`): its text, shared, whether it was found
    /// as an exchange file, and its digest (`modules::digest`), taken once as it is handed over —
    /// so a fresh link finds a file read before by its digest, its text neither copied nor hashed.
    /// Beside it, the path the host found it at.
    static HOST_MODULES: RefCell<BTreeMap<String, (Found, String)>> =
        RefCell::new(BTreeMap::new());
}

/// Resolve a `use`: what the host handed over first, then the library compiled in.
fn resolve_module(name: &str) -> Option<Found> {
    HOST_MODULES
        .with(|m| m.borrow().get(name).map(|(found, _)| found.clone()))
        .or_else(|| gcs_core::library::resolve(name).map(Found::from))
}

/// The module text an elaboration would use: the host's copy, then the built-in library.
/// Returns null for an unknown module; otherwise the caller owns the string block.
#[no_mangle]
pub unsafe extern "C" fn gcs_module_source(ptr: *const u8, len: usize) -> *mut u8 {
    guard(std::ptr::null_mut(), move || {
        let found = resolve_module(as_str(ptr, len));
        found.map_or(std::ptr::null_mut(), |f| out_str(f.text.to_string()))
    })
}

/// **The digest of the text a `use` of `name` reads** (`modules::digest`, sixteen hex digits, the
/// same on every target): the host's text where it handed one over, else the library's; null for
/// a module there is none of.  A host names a module's text by it — a worker is given a text once
/// and named it after, and two lists of modules are told the same by their digests — so a text of
/// megabytes is neither copied out of the core nor compared again to learn it has not changed.
#[no_mangle]
pub unsafe extern "C" fn gcs_module_digest(ptr: *const u8, len: usize) -> *mut u8 {
    guard(std::ptr::null_mut(), move || {
        let name = as_str(ptr, len);
        let digest = HOST_MODULES.with(|m| m.borrow().get(name).and_then(|(f, _)| f.digest))
            .or_else(|| gcs_core::library::resolve(name).map(|t| gcs_core::modules::digest(&t)));
        digest.map_or(std::ptr::null_mut(), |d| out_str(format!("{d:016x}")))
    })
}

/// 1 when the host handed module `name` over (`gcs_module_set`), 0 when a `use` of it reads the
/// library's copy or nothing: so a host passing its modules on passes only its own.
#[no_mangle]
pub unsafe extern "C" fn gcs_module_provided(ptr: *const u8, len: usize) -> i32 {
    guard(0, move || HOST_MODULES.with(|m| m.borrow().contains_key(as_str(ptr, len))) as i32)
}

/// **The path the host handed module `name` over with** (`gcs_module_set`: `parts/bracket.step`,
/// or empty where it gave none); null where it handed none over.  A host passing its modules on
/// passes each with its path, so a worker reads a file found by an exchange file's name as the
/// page does, and names the file as the page found it.
#[no_mangle]
pub unsafe extern "C" fn gcs_module_path(ptr: *const u8, len: usize) -> *mut u8 {
    guard(std::ptr::null_mut(), move || {
        HOST_MODULES.with(|m| m.borrow().get(as_str(ptr, len)).map(|(_, path)| path.clone()))
            .map_or(std::ptr::null_mut(), out_str)
    })
}

/// Hand the core a module's text under the name a `use` asks for (`engine.parts`), found at
/// `path` in the host's project (`parts/engine.step`; empty where the host has no path, a text
/// told by its content alone).  Kept until `gcs_module_forget`; a second `set` under one name
/// replaces the first.  Nothing already elaborated changes: an edit relinks from the texts it has
/// (`program::reparse`), so the table is read only when a program is read whole.
///
/// The text is a Solvent document or an ISO 10303-21 exchange file (#993 stage 2), its bytes read
/// as `modules::decode` reads a file's where it was found: an exchange file's few bytes that are
/// not UTF-8 (Latin-1 in its strings) are taken lossily, as `solventc` takes them, and a file
/// found by an exchange file's name is one whatever its text (`modules::Found::at`), refused by
/// the kernel's reader at the `use` where it is none.  Any other text that is not UTF-8 is
/// refused, never stored as an empty module: 0, with why in `gcs_last_error`, and whatever was
/// under the name is forgotten, so a `use` of it is unresolved rather than an older text's.  1
/// when the text is kept.
#[no_mangle]
pub unsafe extern "C" fn gcs_module_set(np: *const u8, nn: usize, pp: *const u8, pn: usize,
                                        tp: *const u8, tn: usize) -> i32 {
    guard(0, move || {
        let name = as_str(np, nn).to_string();
        let path = as_str(pp, pn);
        let bytes = match tp.is_null() || tn == 0 {
            true => Vec::new(),
            false => std::slice::from_raw_parts(tp, tn).to_vec(),
        };
        match gcs_core::modules::decode(path, bytes) {
            Ok(text) => {
                let digest = Some(gcs_core::modules::digest(&text));
                let found = Found { digest, ..Found::at(path, text) };
                HOST_MODULES.with(|m| m.borrow_mut().insert(name, (found, path.to_string())));
                1
            }
            Err(e) => {
                set_error(format!("module `{name}`: its text is not UTF-8 ({e})"));
                HOST_MODULES.with(|m| m.borrow_mut().remove(&name));
                0
            }
        }
    })
}

/// Where a host looks for module `name` used by the document at `source` (a path in the host's
/// project, `parts/arm.sv`): `["parts/name.sv", "parts/name.step", "parts/name.stp", "name.sv",
/// …]`, nearest directory first, each a path in the project (`modules::search_paths`, read from
/// `source` as a drawing's loader reads one).  The first the host has is the module; the library
/// is asked when it has none.
#[no_mangle]
pub unsafe extern "C" fn gcs_module_search_paths(np: *const u8, nn: usize, sp: *const u8, sn: usize)
    -> *mut u8 {
    json_out(move || {
        let (name, source) = (as_str(np, nn), as_str(sp, sn));
        Json::Arr(gcs_core::modules::search_paths(name, source).iter()
            .map(|rel| Json::Str(gcs_core::drawing::relative_path(rel, source))).collect())
    })
}

/// 1 when a text is an ISO 10303-21 exchange file and not Solvent (`modules::is_step`): a module
/// that gives a body (#993 stage 2), which a host hands over as it is and never asks for its
/// `use`s.  The test reads the text's first token only, so a host may ask it of the text's head.
#[no_mangle]
pub unsafe extern "C" fn gcs_text_is_step(ptr: *const u8, len: usize) -> i32 {
    guard(0, move || gcs_core::modules::is_step(as_str(ptr, len)) as i32)
}

/// Forget every module the host handed over: the next program read links against the library.
#[no_mangle]
pub extern "C" fn gcs_module_forget() {
    guard((), || HOST_MODULES.with(|m| m.borrow_mut().clear()))
}

/// The module names a text `use`s, directly, as written: `["std", "engine.parts"]`.  A host
/// with somewhere to fetch from asks this of the document, hands each text over with
/// `gcs_module_set`, and asks it again of each text it fetched, since a module's own `use`s are
/// followed too.  A parse error costs nothing here: the `use` lines that did parse are listed.
/// An exchange file (`modules::is_step`) `use`s nothing, and is told so without being put
/// through the Solvent parser: it is not Solvent, and it may be megabytes.
#[no_mangle]
pub unsafe extern "C" fn gcs_program_uses(ptr: *const u8, len: usize) -> *mut u8 {
    json_out(move || {
        let text = as_str(ptr, len);
        if gcs_core::modules::is_step(text) {
            return Json::Arr(Vec::new());
        }
        let (prog, _) = syntax::parse(text);
        Json::Arr(prog.uses.iter().map(|u| Json::Str(u.name.clone())).collect())
    })
}

/// Colour a program: `[[class, lo, hi], …]`, in order, over the classified runs only.
///
/// A function of the *text* and nothing else, so a panel colours what somebody is halfway through
/// typing — which never elaborates and is exactly the program being looked at.
#[no_mangle]
pub unsafe extern "C" fn gcs_program_highlight(ptr: *const u8, len: usize) -> *mut u8 {
    json_out(move || runs_json(syntax::highlight(as_str(ptr, len))))
}

/// The runs of a program an editor may draw as signs (`syntax::ligatures`, #783 P2): `[[glyph,
/// lo, hi], …]`, in order and disjoint — `in` as ∈, `not in` as ∉, `some` as ∃.  A function of the
/// text, as the colouring is; the document stays ASCII, and the sign is drawn over it.
#[no_mangle]
pub unsafe extern "C" fn gcs_program_ligatures(ptr: *const u8, len: usize) -> *mut u8 {
    json_out(move || {
        let runs = syntax::ligatures(as_str(ptr, len)).into_iter().map(|(l, s)| {
            Json::Arr(vec![l.glyph().into(), s.lo.into(), s.hi.into()])
        });
        Json::Arr(runs.collect())
    })
}

/// The names a program gives and reads (`syntax::symbols`): `{"symbols": [[name, kind,
/// parent], …], "occurrences": [[lo, hi, symbol, def], …]}`, the occurrences in order, `parent`
/// the symbol a member is read of or -1, `def` 1 where the name is given.  A function of the text,
/// as the colouring is, so a panel asks it of what somebody is halfway through typing.
#[no_mangle]
pub unsafe extern "C" fn gcs_program_symbols(ptr: *const u8, len: usize) -> *mut u8 {
    json_out(move || {
        let index = syntax::symbols(as_str(ptr, len));
        let symbols = index.symbols.into_iter().map(|s| {
            let parent = s.parent.map_or(-1, |p| p as i64);
            Json::Arr(vec![s.name.into(), s.kind.as_str().into(), parent.into()])
        });
        let occurrences = index.occurrences.iter().map(|o| {
            let def = o.def as i64;
            Json::Arr(vec![o.span.lo.into(), o.span.hi.into(), o.symbol.into(), def.into()])
        });
        json::object([
            ("symbols", Json::Arr(symbols.collect())),
            ("occurrences", Json::Arr(occurrences.collect())),
        ])
    })
}

/// Colour a drawing (`.svd`), as `gcs_program_highlight` colours a program: the drawing lexer's
/// own scan, in the same `[[class, lo, hi], …]`.
#[no_mangle]
pub unsafe extern "C" fn gcs_drawing_highlight(ptr: *const u8, len: usize) -> *mut u8 {
    json_out(move || runs_json(gcs_core::drawing::highlight(as_str(ptr, len))))
}

/// Coloured runs as `[[class, lo, hi], …]`.
fn runs_json(runs: Vec<(syntax::Tint, syntax::Span)>) -> Json {
    let runs: Vec<Json> = runs
        .into_iter()
        .map(|(t, s)| {
            Json::Arr(vec![
                Json::Str(t.as_str().to_string()),
                Json::Int(s.lo as i64),
                Json::Int(s.hi as i64),
            ])
        })
        .collect();
    Json::Arr(runs)
}

#[no_mangle]
pub unsafe extern "C" fn gcs_elab_free(h: *mut Elaborated) {
    if !h.is_null() {
        drop(Box::from_raw(h));
    }
}

/// Take the sketch out.  The caller owns it and frees it with `gcs_sketch_free`; a second call
/// returns null, because there was only ever one.
#[no_mangle]
pub unsafe extern "C" fn gcs_elab_take_sketch(h: *mut Elaborated) -> *mut Sketch {
    guard(std::ptr::null_mut(), move || {
        let e = &mut *h;
        match e.taken {
            true => std::ptr::null_mut(),
            false => {
                e.taken = true;
                Box::into_raw(Box::new(std::mem::take(&mut e.sketch)))
            }
        }
    })
}

/// The text the program was read from — which a splice may have moved on.
#[no_mangle]
pub unsafe extern "C" fn gcs_elab_text(h: *mut Elaborated) -> *mut u8 {
    guard(std::ptr::null_mut(), move || out_str((*h).text().to_string()))
}

/// What was said of `text`, as JSON: `[{severity, code, message, lo, hi, line, col}]`.
fn said(diags: &[gcs_core::program::Diag], text: &str) -> Json {
    Json::Arr(diags.iter().map(|d| {
        let (line, col) = d.at(text);
        json::object([
            ("severity", Json::Str(format!("{:?}", d.severity()).to_lowercase())),
            ("code", Json::Str(d.code.as_str().to_string())),
            ("message", Json::Str(d.message.clone())),
            ("lo", Json::Int(d.span.lo as i64)),
            ("hi", Json::Int(d.span.hi as i64)),
            ("line", Json::Int(line as i64)),
            ("col", Json::Int(col as i64)),
        ])
    }).collect())
}

/// **What is warned of the solved drawing** (`program::solved_warnings`), as `gcs_elab_report` says its
/// diagnostics.  It makes a Boolean where it has to: a worker's to ask.  The live sketch is `s`, at
/// the pose it stands in.
#[no_mangle]
pub unsafe extern "C" fn gcs_elab_solved_warnings_json(h: *mut Elaborated, s: *mut Sketch) -> *mut u8 {
    json_out(move || {
        let e = &*h;
        said(&gcs_core::program::solved_warnings(sk(s), &e.map, &e.program), e.text())
    })
}

/// Whether `gcs_elab_solved_warnings_json` could say anything (`program::may_warn`).
#[no_mangle]
pub unsafe extern "C" fn gcs_sketch_may_warn(h: *mut Sketch) -> i32 {
    guard(0, move || gcs_core::program::may_warn(sk(h)) as i32)
}

/// `{"ok": bool, "diagnostics": [{severity, code, message, lo, hi, line, col}], "map": {...}}`
///
/// Line and column are computed here, so no binding scans the text a second time and the two
/// cannot disagree about where line 12 is.
#[no_mangle]
pub unsafe extern "C" fn gcs_elab_report(h: *mut Elaborated) -> *mut u8 {
    json_out(move || {
        let e = &*h;
        let diags = said(&e.diags, e.text());
        let called = e.map.said_each();
        let ents: Vec<Json> = e
            .map
            .of_entity
            .iter()
            .map(|(r, site)| {
                Json::Arr(vec![
                    Json::Str(r.kind.as_str().to_string()),
                    Json::Int(r.idx as i64),
                    // what the source calls it, which for an anonymous declaration is nothing:
                    // the key it resolves by is derived from the statement's offset, so a
                    // selection keyed on it would go stale — or land on another entity — after
                    // any edit above it.  A block's copy goes by its index (`p[0]`,
                    // `SourceMap::said_each`); the span still says where it was written.
                    Json::Str(called.get(r).cloned().unwrap_or_default()),
                    Json::Int(site.span.lo as i64),
                    Json::Int(site.span.hi as i64),
                ])
            })
            .collect();
        let cons: Vec<Json> = e
            .map
            .of_constraint
            .iter()
            .map(|(id, site)| {
                Json::Arr(vec![
                    Json::Int(*id as i64),
                    Json::Int(site.span.lo as i64),
                    Json::Int(site.span.hi as i64),
                ])
            })
            .collect();
        json::object([
            ("ok", Json::Bool(e.ok())),
            ("diagnostics", diags),
            ("entities", Json::Arr(ents)),
            ("constraints", Json::Arr(cons)),
        ])
    })
}

/// **The model outline** (#435): every instance the document makes and its members, as a tree —
/// `report::outline_json`, spans in the document's bytes.  The live sketch is `s`, the
/// elaboration's own having been taken out into it.
#[no_mangle]
pub unsafe extern "C" fn gcs_elab_outline_json(h: *mut Elaborated, s: *mut Sketch) -> *mut u8 {
    json_out(move || report::outline_json(&*h, sk(s)))
}

/// **The sets the drawing puts points on, as the document has them** — `report::sets_json`, spans in
/// the document's bytes.  The live sketch is `s`, as `gcs_elab_outline_json`'s is.
#[no_mangle]
pub unsafe extern "C" fn gcs_elab_sets_json(h: *mut Elaborated, s: *mut Sketch) -> *mut u8 {
    json_out(move || report::sets_json(&*h, sk(s)))
}

/// Where statement `stmt` of the document (not of a module it uses) was written, as byte offsets
/// `[lo, hi]` into `out`: 0, or −1 where the document has no such statement — a claim a module's
/// component states, say, which has no place in this text.
#[no_mangle]
pub unsafe extern "C" fn gcs_elab_stmt_span(h: *mut Elaborated, stmt: i32, out: *mut i32) -> i32 {
    guard(-1, move || {
        let Ok(id) = u32::try_from(stmt) else { return -1 };
        match (*h).program.document_stmt(gcs_core::syntax::StmtId(id)) {
            Some(st) => {
                write(out, &[st.span.lo as i32, st.span.hi as i32]);
                0
            }
            None => -1,
        }
    })
}

/// **The colour of each object's part** (#676, #677), as JSON: `{ parts: [{ solid, colour,
/// drawn }], error?, offset? }`, `colour` as `#rrggbb` and `drawn` where the drawing gave it.  The
/// request, `{ text?, source?, files?, model? }`, is the drawing beside the model — its text, its
/// path in the bundle `files` its `use`s and `model` imports resolve in, and the model's own
/// path there — or nothing, for the palette's alone.  A drawing that does not read is said in
/// `error` (at `offset` in its text), and every part keeps the palette's colour.  The live sketch
/// is `s`, the elaboration's names read beside it.
#[no_mangle]
pub unsafe extern "C" fn gcs_elab_part_colours_json(h: *mut Elaborated, s: *mut Sketch,
                                                    ptr: *const u8, len: usize) -> *mut u8 {
    json_out(move || {
        let (e, sk) = (&*h, sk(s));
        let request = as_json(ptr, len);
        let text = request.get("text").filter(|t| matches!(t, Json::Str(_))).map(Json::as_str);
        let mut error = None;
        let drawn = match text {
            None => Default::default(),
            Some(text) => {
                let source = request.get("source").map(Json::as_str).unwrap_or("drawing.svd");
                let model_path = request.get("model").map(Json::as_str).unwrap_or("");
                let model = gcs_core::drawing::Model { sketch: sk, names: &e.map };
                gcs_core::drawing::colours(text, source, model_path, model,
                                           &mut super::sketch::bundled(&request))
                    .unwrap_or_else(|e| { error = Some(e); Default::default() })
            }
        };
        let parts = gcs_core::colours::parts(sk, &drawn).into_iter().map(|p| json::object([
            ("solid", Json::Int(p.solid as i64)),
            ("colour", Json::Str(gcs_core::colours::hex(p.colour))),
            ("drawn", Json::Bool(p.drawn)),
        ])).collect();
        let mut out = json::object([("parts", Json::Arr(parts))]);
        if let Some(e) = error {
            out.set("error", Json::Str(e.message));
            out.set("offset", Json::Int(e.span.lo as i64));
        }
        out
    })
}

/// Archive a fresh elaboration before the host takes its sketch. The host may
/// checkpoint just this stage before starting a potentially lengthy default solve.
#[no_mangle]
pub unsafe extern "C" fn gcs_elab_compile(h: *const Elaborated, solve: i32) -> *mut u8 {
    guard(std::ptr::null_mut(), move || {
        let Some(e) = h.as_ref().filter(|e| !e.taken && e.ok()) else { return std::ptr::null_mut() };
        let bytes = if solve == 0 {
            gcs_core::object::compile(e, None)
        } else {
            let mut sk = e.sketch.clone();
            let result = gcs_core::solve::solve(&mut sk, SolveOpts::default());
            gcs_core::object::compile(e, Some((&sk, &result)))
        };
        bytes.map_or(std::ptr::null_mut(), out_bytes)
    })
}

/// Reattach a trusted build product to current sources. Null is a cache miss. Passing
/// no result slot requests the original seeds, e.g. for a non-default solver.
#[no_mangle]
pub unsafe extern "C" fn gcs_program_restore(ptr: *const u8, len: usize, bytes: *const u8, size: usize,
    result: *mut *mut u8) -> *mut Elaborated {
    guard(std::ptr::null_mut(), move || {
        if !result.is_null() { *result = std::ptr::null_mut(); }
        if bytes.is_null() || size == 0 { return std::ptr::null_mut() }
        let data = std::slice::from_raw_parts(bytes, size);
        let Some(mut p) = gcs_core::object::module(data)
            .and_then(|defs| gcs_core::object::relocate(defs, 0, 0)) else {
            return std::ptr::null_mut()
        };
        if p.text() != as_str(ptr, len) || !COMPONENTS.with(|store| {
            gcs_core::modules::link_with(&mut p, &mut resolve_module, store.as_ref())
        }).is_empty() { return std::ptr::null_mut() }
        let Some((mut e, solved)) = gcs_core::object::instantiate(&p, data) else {
            return std::ptr::null_mut()
        };
        if let Some((sk, r)) = solved.filter(|_| !result.is_null()) {
            *result = out_json(report::solve_result_json(&r));
            e.sketch = sk;
        }
        e.sketch.caches.incremental = Some(incremental());
        Box::into_raw(Box::new(e))
    })
}
