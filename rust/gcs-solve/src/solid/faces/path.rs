//! **A face's name, and what it is analytically** (#188, #212): the path a body names a face by
//! (`FacePath`), the faces of a solid by their paths read off the definitions (`face_paths`), and
//! the analytic surface a path reads back to (`face_source`).
use crate::solid::ReadRevolved;
use crate::model::{Sketch, SolidDef};

/// **A face's name, as a body names it** (#188): the route through the body's operands to the
/// primitive the face is a piece of (`plate`, a placed copy's `turned`, none for the body's own
/// sweep, `document::operand_primitives`) and the face's own name in that primitive (`near`, an
/// edge's `ab`).  Produced by the one walk the exact boundary's faces are named by, and matched
/// by the one rule, `matches`.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct FacePath {
    pub route: Vec<String>,
    pub face: String,
    /// Where a round of the body made it, the use that did (`use_key`: `rim#17`), as the faces a
    /// block runs over list it (`face_paths`, [0.149]); `None` for any other face, and for every
    /// face read off a boundary.
    pub of: Option<String>,
}

impl FacePath {
    /// The face `face` of the primitive at `route` (dotted, empty for the solid itself).
    pub fn new(route: &str, face: &str) -> FacePath {
        let route = route.split('.').filter(|s| !s.is_empty()).map(str::to_string).collect();
        FacePath { route, face: face.to_string(), of: None }
    }

    /// Whether a block over the faces of `path`, standing at `at` (an absolute prefix), runs over
    /// this one (`matches`): a face a round of the body made only where the path names that round
    /// by the label its use was given (`rim := …`, then `plate.rim`, [0.149]), and not inside that
    /// use — so `round(r) block` never rounds the faces it makes, nor another round's it does not
    /// name.
    pub fn listed_by<S: AsRef<str>>(&self, path: &[S], at: &str) -> bool {
        if !self.matches(path) {
            return false;
        }
        let Some(of) = &self.of else { return true };
        let labels = &self.route[..self.route.len().saturating_sub(1)];
        names_use(path, labels) && !at.starts_with(&format!("{of}."))
    }

    /// Its segments: the route's, then the face's own name.
    pub fn segments(&self) -> impl Iterator<Item = &str> {
        self.route.iter().map(String::as_str).chain(self.face.split('.').filter(|s| !s.is_empty()))
    }

    /// Whether a path written past the solid names this face: its segments, from the first, are
    /// this face's — `plate` every face `plate` gave the body, `plate.near` its near cap, the
    /// empty path every face.  Never by a suffix: `near` alone is the body's own sweep's cap,
    /// and an instance's operand is reached from the instance's solid by its route
    /// (`pad.plate.near` is `pad`'s `plate.near`, whatever `plate`'s absolute name).  A copy's
    /// step (`drill[1]`, `SolidE::step`) is named by its index or, written without one, with
    /// every other copy's (`flange.drill.hole` is each hole the drills cut).
    pub fn matches<S: AsRef<str>>(&self, path: &[S]) -> bool {
        let mine: Vec<&str> = self.segments().collect();
        path.len() <= mine.len() && path.iter().zip(&mine).all(|(a, b)| same_step(a.as_ref(), b))
    }

    /// Whether a reference's name names this face (`Named`): its path does, or one of its set's.
    pub fn named_by(&self, named: &crate::model::Named) -> bool {
        named.paths().iter().any(|p| self.matches(p))
    }

    /// As written in a path (`plate.near`).
    pub fn text(&self) -> String { self.segments().collect::<Vec<_>>().join(".") }
}

/// **The faces of a solid by the paths they are named by from it** (#183 F4): each primitive's
/// own (the edges of its section, then `SolidE::caps`) under its route
/// (`document::operand_primitives`, the walk `solid::exact` names faces by, placed copies
/// included) — read off the definitions, so a face a boolean ate is still listed, and reads as
/// nothing.
pub fn face_paths(sk: &Sketch, i: usize) -> Vec<FacePath> {
    let own = |p: usize| -> Vec<String> {
        let s = &sk.solids[p];
        // a sweep's faces are its cutter's, each the face it made, and a region's its terms', each
        // by the set it bounds (#212)
        match &s.def {
            SolidDef::Swept { source, .. } => {
                return face_paths(sk, *source as usize).iter().map(FacePath::text).collect()
            }
            // a face carried over an interval of a motion (#846): its section's edges, and its
            // caps where it begins and ends, as the rule names a revolution's
            SolidDef::Region { .. } if let Some(v) = crate::solid::carried::face_names(sk, p) => {
                return v;
            }
            // a body a file gives (#993): each of its faces, by the key no path writes
            SolidDef::Given(g, _) => {
                return (0..g.brep().faces().len()).map(crate::model::Given::face_name).collect();
            }
            // a face family's walls by its station face's edges (`family::wall_names`), as its
            // exact boundary names them, then its caps
            SolidDef::Family { .. } => {
                let mut v = crate::solid::family::wall_names(sk, p);
                v.extend(s.caps().iter().map(|c| c.to_string()));
                return v;
            }
            // the inside of a closed shell (#953): each member by the set it is
            SolidDef::Region { .. } if let Some(m) = crate::solid::enclosed::members(sk, p) => {
                let mut v: Vec<String> = Vec::new();
                for n in m.iter().map(crate::model::Member::name) {
                    if !v.iter().any(|w| w == n) {
                        v.push(n.to_string());
                    }
                }
                return v;
            }
            // a body shrunk: each face by the one of the body it lines, as its boundary names it
            SolidDef::Region { .. } if let Some(v) = crate::solid::shelled::face_names(sk, p) => {
                return v;
            }
            SolidDef::Region { terms, .. } => {
                // a round's own bounds that no set names (`p inside a`) lie on the faces it
                // rounds: no face of its own a path could write ([0.149])
                let reads = super::terms_read_faces(terms);
                // a round or a chamfer the table builds leaves the face its construction names
                // (`round`, `flat`), whatever the set that says it is called (#879): a block
                // lists the faces the body has, and a body is read off its exact boundary — a
                // fill's caps where it ends on a face too (#962)
                if let Some(face) = reads.then(|| crate::solid::lowering::face_name(sk, terms))
                    .flatten() {
                    return std::iter::once(face).chain(crate::solid::lowering::CAPS)
                        .map(str::to_string).collect();
                }
                // a drawn face's prism (#1056): a side by each edge it is swept from, as a
                // prism's; an edge no name was given goes by its set, as the kernel builds it
                // a region over the faces of another body than the one listed (an edit's filling, a
                // block raised on a given face) has faces of its own where it is built, each by
                // the face it lies on (`term_face`)
                let made = !super::reads_faces_of(sk, p, i);
                let of = |t: &crate::model::RegionTerm| match t.shape {
                    crate::model::RegionShape::Section { face } => sk.faces.get(face as usize)
                        .map_or(Vec::new(), |f| f.boundaries().flat_map(|(_, n)| n.iter()
                            .map(|n| if n.is_empty() { t.name.clone() } else { n.clone() })).collect()),
                    _ if made => vec![super::term_face(t)],
                    _ => vec![t.name.clone()],
                };
                let mut v: Vec<String> = Vec::new();
                for n in terms.iter().flat_map(of) {
                    if !(reads && n.is_empty()) && !v.contains(&n) {
                        v.push(n);
                    }
                }
                return v;
            }
            _ => {}
        }
        let mut v: Vec<String> = s.face().and_then(|f| sk.faces.get(f as usize)).map_or(Vec::new(), |f| {
            f.boundaries().flat_map(|(_, n)| n.iter().cloned()).collect()
        });
        v.extend(s.caps().iter().map(|c| c.to_string()));
        v.dedup();
        v
    };
    if i >= sk.solids.len() {
        return Vec::new();
    }
    let readers = own_readers(sk, i);
    let (mut out, mut seen) = (Vec::new(), std::collections::BTreeSet::new());
    for (route, p) in crate::solid::document::operand_primitives(sk, i).into_values() {
        let of = readers.contains(&(p as usize)).then(|| use_key(&sk.solids[p as usize].name).to_string());
        // a round of the body no name was given makes faces no block lists: none, so the faces
        // are named as before it was made, and settle a pass sooner
        if of.is_some() && !route.contains('.') {
            continue;
        }
        for f in own(p as usize) {
            // a name once, however many solids of one use leave a face of it (a round's every
            // edge): a block runs over the name, and a reference to it reads them all (#879)
            let face = FacePath { of: of.clone(), ..FacePath::new(&route, &f) };
            if seen.insert(face.clone()) {
                out.push(face);
            }
        }
    }
    out
}

/// **The body faces of two solids are both faces of** (#961): the least body (fewest primitives)
/// whose operands hold the primitives faces `a` and `b` are of (either solid itself, where it is a
/// body holding the other) — each a solid and its face's name
/// from it (`far`, `boss.near`) — and the names it gives them: `part`, `wall.far`, `plate.near`
/// where `wall` and `plate` are unioned into `part`.  An edge, a corner or the material's angle is
/// between two faces of one body, so a refusal of two solids' faces names it.  `None` where no
/// body holds both, or names either otherwise.
pub fn one_body_of(sk: &Sketch, a: (usize, &str), b: (usize, &str))
    -> Option<(usize, [String; 2])> {
    use crate::solid::document::operand_primitives;
    let segments = |t: &str| -> Vec<String> {
        t.split('.').filter(|s| !s.is_empty()).map(str::to_string).collect()
    };
    // the primitive a face is of, by its key, and the face's name past its route
    let of = |(solid, face): (usize, &str)| -> Option<(String, Vec<String>)> {
        let face = segments(face);
        operand_primitives(sk, solid).into_iter()
            .map(|(key, (route, _))| (key, segments(&route)))
            .filter(|(_, route)| route.len() < face.len() && face.starts_with(route))
            .max_by_key(|(_, route)| route.len())
            .map(|(key, route)| (key, face[route.len()..].to_vec()))
    };
    let (pa, pb) = (of(a)?, of(b)?);
    (0..sk.solids.len())
        .filter(|&i| matches!(sk.solids[i].def, SolidDef::Body { .. }))
        .filter_map(|i| {
            let prims = operand_primitives(sk, i);
            let name = |(key, rest): &(String, Vec<String>)| -> Option<String> {
                let (route, _) = prims.get(key)?;
                Some(segments(route).into_iter().chain(rest.iter().cloned()).collect::<Vec<_>>()
                    .join("."))
            };
            let names = [name(&pa)?, name(&pb)?];
            let listed = face_paths(sk, i);
            names.iter().all(|n| listed.iter().any(|f| &f.text() == n))
                .then_some((prims.len(), i, names))
        })
        .min_by_key(|(n, i, _)| (*n, *i))
        .map(|(_, i, names)| (i, names))
}

/// Whether segment `written` of a face path names segment `mine` of a face's name: the same, or
/// `mine` a copy of it (`drill` names `drill[1]` and `drill[0][1]`; `drill[1]` names only itself,
/// never a nested copy's `drill[1][0]`, [0.322]).
pub fn same_step(written: &str, mine: &str) -> bool {
    let copy = |k: &str| !k.is_empty() && k.bytes().all(|b| b.is_ascii_digit());
    written == mine || (!written.ends_with(']') && mine.strip_prefix(written)
        .and_then(|r| r.strip_prefix('[')).and_then(|r| r.strip_suffix(']'))
        .is_some_and(|r| r.split("][").all(copy)))
}

/// The solids that read body `i`'s faces, and those of each layer it stands on (a stock of its
/// own name, `layers`).
fn own_readers(sk: &Sketch, i: usize) -> std::collections::BTreeSet<usize> {
    super::layer_bodies(sk, i).into_iter().flat_map(|b| super::readers_of(sk, b)).collect()
}

/// How many statements' rounds or chamfers leave faces body `body` names by `path` (#962): the
/// regions among its operands routed there, counted by the use that made each.  More than one
/// where several statements written bare leave faces under one name.
pub(crate) fn uses_naming(sk: &Sketch, body: usize, path: &[String]) -> usize {
    let Some((_, route)) = path.split_last() else { return 0 };
    let route = route.join(".");
    let uses: std::collections::BTreeSet<&str> = crate::solid::document::operand_primitives(sk, body).into_values()
        .filter(|(r, p)| *r == route && matches!(sk.solids[*p as usize].def, SolidDef::Region { .. }))
        .map(|(_, p)| use_key(&sk.solids[p as usize].name)).collect();
    uses.len()
}

/// The statement a solid was made by, as a key: its name up to the first segment a statement's
/// use put there (`#17`, or a named use's `rim#17`), or its whole name where none did.
pub(crate) fn use_key(name: &str) -> &str {
    let mut end = 0;
    for seg in name.split('.') {
        end += seg.len();
        if seg.contains('#') {
            return &name[..end];
        }
        end += 1;
    }
    name
}

/// Whether a face path written past a body names faces a use labelled `labels` made: it reaches
/// into the label, segment by segment, as far as either goes (`plate.rim`, `plate.rim.taken.round`).
/// A path that names the whole body, or reaches the round through another operand, does not.
pub(crate) fn names_use<S: AsRef<str>>(path: &[S], labels: &[String]) -> bool {
    !path.is_empty() && !labels.is_empty() && path.iter().zip(labels).all(|(a, b)| a.as_ref() == b)
}

/// **What a face of a body is, analytically** (#212): read off the definitions along the face's
/// route, never off a B-rep, so a check holding a built body's faces to it is independent of the
/// kernel that built them.
#[derive(Clone, Debug)]
pub enum FaceSource {
    /// A face of revolution: of a revolution's profile, or of a region's meridian (a term's).
    Revolved { surface: crate::solid::RevolvedSurface, solid: usize },
    /// The envelope a cutter's face sweeps: the face (carried to where the cutter's own
    /// placements put it, `within`; `solid` the revolution it is a face of) under the sweep's
    /// motion over its roll, and where the cut that leaves it is placed (`pose`).
    Swept { surface: crate::solid::RevolvedSurface, solid: usize, within: crate::envelope::Motion,
        motion: crate::motion::Family, roll: [f64; 2], pose: crate::envelope::Motion },
}

/// The analytic face `path` names in solid `body` (`FaceSource`): the route walked through the
/// body's operands by their names as `document::operand_primitives` routes them (a placement's
/// pose carried, the first operand of a name taken where several share it, as the copies of one
/// cut do), then the face named in the primitive it reaches — a revolution's profile edge, a
/// region's term, or a sweep's cutter's face by its own path in the cutter.
pub fn face_source(sk: &Sketch, body: usize, path: &FacePath) -> Result<FaceSource, String> {
    let (p, pose) = face_reach(sk, body, &path.route)?;
    let s = &sk.solids[p];
    let name = format!("{}.{}", s.name, path.face);
    match &s.def {
        SolidDef::Swept { source, motion, .. } => {
            // the cutter's face, by its own path in the cutter (`outer_crown.inner`), where the
            // cutter's placements put it
            let (route, face) = path.face.rsplit_once('.').unwrap_or(("", path.face.as_str()));
            let (solid, within) = face_reach(sk, *source as usize, &FacePath::new(route, face).route)?;
            let surface = revolved(sk, solid, face, within, name).map_err(|why| match why {
                Some(why) => why,
                None => format!("`{}` sweeps a face that is no face of revolution", s.name),
            })?;
            let motion = crate::motion::Family::read(sk, *motion as usize)?;
            let roll = crate::solid::roll::interval(sk, p)?;
            Ok(FaceSource::Swept { surface, solid, within, motion, roll, pose })
        }
        _ => {
            let surface = revolved(sk, p, &path.face, pose, name)
                .map_err(|why| why.unwrap_or_else(|| format!("`{}`'s faces are not read analytically", s.name)))?;
            Ok(FaceSource::Revolved { surface, solid: p })
        }
    }
}

/// Face `face` of primitive `p` (a revolution's profile edge, a region's term) as the surface it
/// lies on, at `pose` and called `name`; `Err(None)` where `p` has no faces of revolution.
fn revolved(sk: &Sketch, p: usize, face: &str, pose: crate::envelope::Motion, name: String)
    -> Result<crate::solid::RevolvedSurface, Option<String>> {
    let s = &sk.solids[p];
    let none = || Some(format!("`{}` has no face `{face}`", s.name));
    let mut surface = match &s.def {
        SolidDef::Revolve { face: profile, .. } => {
            let f = sk.faces.get(*profile as usize).ok_or(Some("no profile".to_string()))?;
            let edge = f.boundaries().find_map(|(es, ns)| es.iter().zip(ns).find(|(_, n)| **n == face).map(|(e, _)| *e))
                .ok_or_else(none)?;
            crate::solid::RevolvedSurface::read(sk, p, edge).map_err(Some)?
        }
        SolidDef::Region { .. } => {
            // the term's face by its name in this region, whatever the face is called where it
            // is read (a sweep's face is named under the sweep)
            let m = crate::solid::region::meridian(sk, p).map_err(Some)?;
            let own = format!("{}.{face}", s.name);
            crate::solid::RevolvedSurface::of_meridian(&m, &s.name).into_iter().find(|f| f.name == own).ok_or_else(none)?
        }
        _ => return Err(None),
    }.placed(pose);
    surface.name = name;
    Ok(surface)
}

/// The primitive a route reaches from solid `i`, and the pose the placements along it put it at.
fn face_reach(sk: &Sketch, i: usize, route: &[String]) -> Result<(usize, crate::envelope::Motion), String> {
    let mut copies = Vec::new();
    let p = walk(sk, i, route, &mut Some(&mut copies))?;
    let pose = copies.iter().rev().try_fold(crate::envelope::Motion::identity(), |pose, &(m, at)| {
        Ok::<_, String>(pose.then(crate::motion::Family::read(sk, m as usize)?.at(at)?))
    })?;
    Ok((p, pose))
}

/// **Every primitive a route reaches from solid `i`, and the placements on the way**, each a motion
/// and where on it, the outermost first: a placed copy's face is its source's carried by them (#61).
/// More than one where two operands go by one name: a tube coped to two others' `plug`.
pub(crate) fn faces_reached(sk: &Sketch, i: usize, route: &[String])
    -> Vec<(usize, Vec<(u32, f64)>)> {
    let Some(s) = sk.solids.get(i) else { return Vec::new() };
    match &s.def {
        SolidDef::Body { .. } => s.operands().into_iter().flat_map(|o| {
            let operand = &sk.solids[o as usize];
            // a swept solid's own sweep, split off as its stock, adds no step
            let rest = if operand.name == s.name { Some(route) }
                else { crate::solid::past_step(s, operand, route) };
            rest.map_or(Vec::new(), |rest| faces_reached(sk, o as usize, rest))
        }).collect(),
        SolidDef::Mirrored { .. } => Vec::new(),
        SolidDef::Placed { source, motion, at } => {
            let mut all = faces_reached(sk, *source as usize, route);
            all.iter_mut().for_each(|(_, copies)| copies.insert(0, (*motion, at.value)));
            all
        }
        _ if route.is_empty() => vec![(i, Vec::new())],
        _ => Vec::new(),
    }
}

/// **The primitive a route reaches from solid `i` where no placement stands on the way** (#567):
/// what a filled body's sheets are read off (`hulls`), each a closed form of the drawing where it
/// stands — a placed copy's faces are its source's at a pose, which a driving row does not move
/// yet.
pub(crate) fn face_primitive(sk: &Sketch, i: usize, route: &[String]) -> Result<usize, String> {
    walk(sk, i, route, &mut None)
}

/// The route walked from solid `i` through its operands to the primitive it reaches, the placements
/// along it said to `copies` — each refused where there is nobody to say it to.
fn walk(sk: &Sketch, i: usize, route: &[String], copies: &mut Option<&mut Vec<(u32, f64)>>)
    -> Result<usize, String>
{
    let s = sk.solids.get(i).ok_or("no such solid")?;
    match &s.def {
        SolidDef::Body { .. } => {
            for o in s.operands().into_iter().map(|o| o as usize) {
                let operand = &sk.solids[o];
                // a swept solid's own sweep, split off as its stock, adds no step
                if operand.name == s.name {
                    let on_the_way = copies.as_ref().map_or(0, |c| c.len());
                    if let Ok(found) = walk(sk, o, route, copies) { return Ok(found) }
                    if let Some(c) = copies { c.truncate(on_the_way) }
                    continue;
                }
                if let Some(rest) = crate::solid::past_step(s, operand, route) {
                    return walk(sk, o, rest, copies);
                }
            }
            Err(format!("`{}` has no operand `{}`", s.name, route.join(".")))
        }
        SolidDef::Mirrored { .. } => Err(format!("`{}` is a mirror image, whose faces are read \
            off its source", s.name)),
        SolidDef::Placed { source, motion, at } => {
            let Some(c) = copies else { return Err(format!("`{}` is a placed copy", s.name)) };
            c.push((*motion, at.value));
            walk(sk, *source as usize, route, copies)
        }
        _ if route.is_empty() => Ok(i),
        _ => Err(format!("`{}` is a primitive, with no operand `{}`", s.name, route.join("."))),
    }
}
