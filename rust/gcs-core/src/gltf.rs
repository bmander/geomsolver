//! **The object as a file a viewer opens**: glTF 2.0, in its binary container.
//!
//! Of the formats a solid can leave in, this is the one that fits what the kernel actually knows.
//! STL carries triangles and nothing else — no face is named in it, no unit is recorded, and the
//! grouping `mesh::grouped` works out is thrown away at the door.  STEP carries all of that and
//! more, and is a boundary representation, which this kernel is deliberately not.  glTF sits
//! where the data already is: positions, normals, and a named group per face, which is precisely
//! `mesh::Mesh`.
//!
//! So the mapping is almost an identity, and that is the argument for it.  **Every face of the
//! solid becomes a named node**, so a viewer's outliner shows `body.bore.wall` and clicking the
//! bore's wall selects the bore's wall.  The normals are the ones `grouped` already computed —
//! averaged across a round face and flat across a corner — so a cylinder shades round with no
//! smoothing pass on the far side.
//!
//! **A curve stated to lie on a face goes with its solid** (#1394): a node of its own under the
//! solid's, its mesh a line strip, so a score or a bend line shows on the part and moves with it.
//!
//! **The container is trivial and needs no dependency.**  A `.glb` is a twelve-byte header and
//! two chunks: a JSON manifest, which `json.rs` already writes, and one blob of the numbers.
//! There is no compression to implement and no ZIP, which is what a `.3mf` would have wanted.
//!
//! **Units.**  glTF says a unit is a metre, and it says so normatively.  A document's lengths
//! (`unit in`, or millimetres where it names none) are therefore scaled on the way out, so a
//! forty-millimetre part opens as a forty-millimetre part and not a forty-metre one, and the
//! document's own unit goes in `asset.extras`, so nothing is lost by the scaling.

use crate::json::Json;
use crate::mesh::Mesh;
use crate::model::Sketch;

/// The glTF component type for a 32-bit float, and the accessor type for a 3-vector.
const FLOAT: i64 = 5126;

/// The glTF primitive mode of a strip of lines.
const LINE_STRIP: i64 = 3;

/// A curve carried with a solid: its name, and the points of the strip it is drawn as.
type Strip = (String, Vec<[f64; 3]>);

/// **The objects of a document as a `.glb`.**  One node per solid, and under each, one node per
/// face — so a viewer's outliner is the document's own tree of names.
///
/// Which solids is the caller's: `overview::objects` is the rule the box uses (a solid is an
/// object exactly when nothing else is made of it), and a caller that wants one names one.
pub fn glb(sk: &Sketch, solids: &[usize], unit: f64) -> Vec<u8> {
    checked_glb(sk, solids, crate::solid::ApproximationPolicy::from_unit(unit)).unwrap_or_default()
}

/// Export validated local meshes with their explicit world placements. Invalid geometry or
/// triangles unrepresentable by glTF's float32 positions return a diagnostic.
pub fn checked_glb(sk: &Sketch, solids: &[usize], policy: crate::solid::ApproximationPolicy) -> Result<Vec<u8>, String> {
    let values = solids.iter().map(|&i| sk.evaluated_solid(i, policy)).collect::<Result<Vec<_>, _>>()?;
    for s in &values { s.finished()?; }
    // each turned as it stands, its translation the node's
    let meshes: Vec<_> = values.iter().map(|s| s.oriented_mesh()).collect();
    let parts: Vec<_> = solids.iter().zip(&values).zip(&meshes)
        .map(|((&i, s), m)| (sk.solid_name(i), m.as_ref(), s.origin().0)).collect();
    let scale = sk.units.mm_per() / 1000.0;
    if !scale.is_finite() || scale <= 0.0 || parts.iter().flat_map(|(_, _, origin)| origin).any(|x| !(x * scale).is_finite()) {
        return Err("GLB placement or unit scale is not representable".into());
    }
    for (name, m, _) in &parts {
        for t in m.positions.chunks_exact(9) {
            let v: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|k| (t[i * 3 + k] * scale) as f32 as f64));
            if v.iter().flatten().any(|x| !x.is_finite()) || crate::mesh::degenerate(v[0], v[1], v[2]) {
                return Err(format!("`{name}` has local triangles that cannot be represented by float32 GLB coordinates"));
            }
        }
    }
    // each solid's marks, about its own origin as its triangles are
    let marks: Vec<Vec<Strip>> = solids.iter().zip(&parts).map(|(&i, (_, _, origin))| {
        use crate::solid::on_face;
        Ok(on_face::marks(sk, i, 1.0)?.into_iter().map(|(name, curve, span)| {
            let at = |p: [f64; 3]| std::array::from_fn(|k| p[k] - origin[k]);
            (name, on_face::chords(&curve, span).into_iter().map(at).collect())
        }).collect())
    }).collect::<Result<_, String>>()?;
    let (json, bin) = build_placed(&parts, &marks, scale, Some(sk.units.name()));
    Ok(container(&json.dump(None), &bin))
}

/// Compatibility helper for a caller-owned world mesh. Production exports use evaluated
/// local geometry directly, without a lossy round trip through world vertex positions.
pub fn build(parts: &[(String, Mesh)], scale: f64, unit_name: Option<&str>) -> (Json, Vec<u8>) {
    let origins: Vec<[f64; 3]> = parts.iter().map(|(_, m)| {
        if m.positions.len() >= 3 { [m.positions[0], m.positions[1], m.positions[2]] } else { [0.0; 3] }
    }).collect();
    let mut local = parts.to_vec();
    for ((_, m), origin) in local.iter_mut().zip(&origins) {
        for (i, v) in m.positions.iter_mut().enumerate() { *v -= origin[i % 3]; }
    }
    let parts: Vec<_> = local.iter().zip(origins).map(|((name, m), origin)| (name.clone(), m, origin)).collect();
    build_placed(&parts, &[], scale, unit_name)
}

fn build_placed(parts: &[(String, &Mesh, [f64; 3])], marks: &[Vec<Strip>], scale: f64,
                unit_name: Option<&str>) -> (Json, Vec<u8>) {
    let mut bin: Vec<u8> = Vec::new();
    let mut base: Vec<usize> = Vec::with_capacity(parts.len());
    for (_, m, _) in parts {
        base.push(bin.len());
        for v in &m.positions {
            bin.extend(((v * scale) as f32).to_le_bytes());
        }
    }
    let normals_at = bin.len();
    for (_, m, _) in parts {
        for v in &m.normals {
            bin.extend((*v as f32).to_le_bytes());
        }
    }
    while bin.len() % 4 != 0 {
        bin.push(0);
    }
    // the marks' points after both, in a view of their own where there are any
    let marks_at = bin.len();
    for (_, points) in marks.iter().flatten() {
        for x in points.iter().flatten() { bin.extend(((x * scale) as f32).to_le_bytes()); }
    }

    let mut views = vec![
        object(&[
            ("buffer", Json::Int(0)),
            ("byteOffset", Json::Int(0)),
            ("byteLength", Json::Int(normals_at as i64)),
        ]),
        object(&[
            ("buffer", Json::Int(0)),
            ("byteOffset", Json::Int(normals_at as i64)),
            ("byteLength", Json::Int(normals_at as i64)),
        ]),
    ];
    if bin.len() > marks_at {
        views.push(object(&[
            ("buffer", Json::Int(0)),
            ("byteOffset", Json::Int(marks_at as i64)),
            ("byteLength", Json::Int((bin.len() - marks_at) as i64)),
        ]));
    }
    let mut mark_at = 0;

    let mut accessors: Vec<Json> = Vec::new();
    let mut meshes: Vec<Json> = Vec::new();
    // the objects first and their faces after, so a parent's `children` can name indices that do
    // not exist yet: `n_parents + children.len()` is where the next face will land
    let mut parents: Vec<Json> = Vec::new();
    let mut children: Vec<Json> = Vec::new();
    let n_parents = parts.len();
    for (pi, (name, m, origin)) in parts.iter().enumerate() {
        let mut kids: Vec<Json> = Vec::new();
        for g in &m.groups {
            let verts = g.count * 3;
            // within each view, and the same in both — a vertex's position and its normal sit at
            // the same offset in their own halves of the blob
            let off = base[pi] + g.start * 3 * 3 * 4;
            // **POSITION must carry its own bounds** — the one accessor field the spec insists
            // on, because a loader sizes its scene from them before reading a byte of the blob
            let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            for t in g.start..g.start + g.count {
                for v in 0..3 {
                    for k in 0..3 {
                        let x = (m.positions[(t * 3 + v) * 3 + k] * scale) as f32
                            as f64;
                        lo[k] = lo[k].min(x);
                        hi[k] = hi[k].max(x);
                    }
                }
            }
            let pos = accessors.len() as i64;
            accessors.push(object(&[
                ("bufferView", Json::Int(0)),
                ("byteOffset", Json::Int(off as i64)),
                ("componentType", Json::Int(FLOAT)),
                ("count", Json::Int(verts as i64)),
                ("type", Json::Str("VEC3".into())),
                ("min", floats(&lo)),
                ("max", floats(&hi)),
            ]));
            accessors.push(object(&[
                ("bufferView", Json::Int(1)),
                ("byteOffset", Json::Int(off as i64)),
                ("componentType", Json::Int(FLOAT)),
                ("count", Json::Int(verts as i64)),
                ("type", Json::Str("VEC3".into())),
            ]));
            let prim = object(&[
                (
                    "attributes",
                    object(&[("POSITION", Json::Int(pos)), ("NORMAL", Json::Int(pos + 1))]),
                ),
                ("material", Json::Int(0)),
            ]);
            meshes.push(object(&[
                ("name", Json::Str(g.path.clone())),
                ("primitives", Json::Arr(vec![prim])),
            ]));
            kids.push(Json::Int((n_parents + children.len()) as i64));
            // **the name twice, and not by accident.**  `name` is for a person reading an
            // outliner; `extras` is for a program, because a loader may sanitise a name — three
            // .js strips the dots out of `body.bore.wall`, its own animation paths being written
            // with them — and `extras` is passed through verbatim as `userData`.  So the path a
            // document wrote survives whatever the viewer does to the label.
            children.push(object(&[
                ("name", Json::Str(g.path.clone())),
                ("mesh", Json::Int(meshes.len() as i64 - 1)),
                (
                    "extras",
                    object(&[
                        ("face", Json::Str(g.path.clone())),
                        ("smooth", Json::Bool(g.smooth)),
                    ]),
                ),
            ]));
        }
        for (path, points) in marks.get(pi).into_iter().flatten() {
            let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            for p in points {
                for k in 0..3 {
                    let x = (p[k] * scale) as f32 as f64;
                    (lo[k], hi[k]) = (lo[k].min(x), hi[k].max(x));
                }
            }
            let pos = accessors.len() as i64;
            accessors.push(object(&[
                ("bufferView", Json::Int(2)),
                ("byteOffset", Json::Int(mark_at)),
                ("componentType", Json::Int(FLOAT)),
                ("count", Json::Int(points.len() as i64)),
                ("type", Json::Str("VEC3".into())),
                ("min", floats(&lo)),
                ("max", floats(&hi)),
            ]));
            mark_at += points.len() as i64 * 12;
            let strip = object(&[
                ("attributes", object(&[("POSITION", Json::Int(pos))])),
                ("material", Json::Int(1)),
                ("mode", Json::Int(LINE_STRIP)),
            ]);
            meshes.push(object(&[
                ("name", Json::Str(path.clone())),
                ("primitives", Json::Arr(vec![strip])),
            ]));
            kids.push(Json::Int((n_parents + children.len()) as i64));
            children.push(object(&[
                ("name", Json::Str(path.clone())),
                ("mesh", Json::Int(meshes.len() as i64 - 1)),
                ("extras", object(&[("mark", Json::Str(path.clone()))])),
            ]));
        }
        parents.push(object(&[
            ("name", Json::Str(name.clone())),
            ("children", Json::Arr(kids)),
            ("translation", floats(&origin.map(|x| x * scale))),
            ("extras", object(&[("solid", Json::Str(name.clone()))])),
        ]));
    }
    let roots: Vec<Json> = (0..n_parents as i64).map(Json::Int).collect();
    let mut all = parents;
    all.extend(children);

    let mut asset = object(&[
        ("version", Json::Str("2.0".into())),
        ("generator", Json::Str("solvent".into())),
    ]);
    if let Some(u) = unit_name {
        // scaled to metres as the spec says, and the document's own unit recorded beside it so
        // the scaling loses nothing
        asset.set("extras", object(&[("unit", Json::Str(u.to_string()))]));
    }
    let doc = object(&[
        ("asset", asset),
        ("scene", Json::Int(0)),
        ("scenes", Json::Arr(vec![object(&[("nodes", Json::Arr(roots))])])),
        ("nodes", Json::Arr(all)),
        ("meshes", Json::Arr(meshes)),
        (
            "materials",
            Json::Arr([object(&[
                ("name", Json::Str("solvent".into())),
                (
                    "pbrMetallicRoughness",
                    object(&[
                        ("baseColorFactor", floats(&[0.72, 0.73, 0.75, 1.0])),
                        ("metallicFactor", Json::Num(0.1)),
                        ("roughnessFactor", Json::Num(0.65)),
                    ]),
                ),
            ])].into_iter().chain((bin.len() > marks_at).then(|| object(&[
                // a mark is drawn dark: it has no normal, so a viewer leaves it unlit
                ("name", Json::Str("mark".into())),
                (
                    "pbrMetallicRoughness",
                    object(&[
                        ("baseColorFactor", floats(&[0.05, 0.05, 0.05, 1.0])),
                        ("metallicFactor", Json::Num(0.0)),
                        ("roughnessFactor", Json::Num(1.0)),
                    ]),
                ),
            ]))).collect()),
        ),
        ("accessors", Json::Arr(accessors)),
        ("bufferViews", Json::Arr(views)),
        ("buffers", Json::Arr(vec![object(&[("byteLength", Json::Int(bin.len() as i64))])])),
    ]);
    (doc, bin)
}

/// The `.glb` wrapper: a header and two chunks, each padded to four bytes — JSON with spaces and
/// the blob with zeros, which is what the spec asks for and what a strict loader checks.
fn container(json: &str, bin: &[u8]) -> Vec<u8> {
    let mut j = json.as_bytes().to_vec();
    while j.len() % 4 != 0 {
        j.push(b' ');
    }
    let mut b = bin.to_vec();
    while b.len() % 4 != 0 {
        b.push(0);
    }
    let total = 12 + 8 + j.len() + 8 + b.len();
    let mut out = Vec::with_capacity(total);
    out.extend(0x4654_6C67u32.to_le_bytes()); // "glTF"
    out.extend(2u32.to_le_bytes());
    out.extend((total as u32).to_le_bytes());
    out.extend((j.len() as u32).to_le_bytes());
    out.extend(0x4E4F_534Au32.to_le_bytes()); // "JSON"
    out.extend(j);
    out.extend((b.len() as u32).to_le_bytes());
    out.extend(0x004E_4942u32.to_le_bytes()); // "BIN\0"
    out.extend(b);
    out
}

fn object(fields: &[(&str, Json)]) -> Json {
    Json::Obj(fields.iter().map(|(k, v)| (k.to_string(), v.clone())).collect())
}

fn floats(v: &[f64]) -> Json {
    Json::Arr(v.iter().map(|&x| Json::Num(x)).collect())
}
