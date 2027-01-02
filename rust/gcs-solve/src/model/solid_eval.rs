//! The sketch's solids made and read: faces and solids added, the body rule's one step and its
//! preview, the evaluated and exact solids and the surfaces supplied for swept ones (memoised
//! in `Sketch::caches`), a prism re-extruded and a revolution re-turned while being sized, and
//! a revolution's axis in its profile's plane.

use super::*;

impl Sketch {
    // -- faces and solids (§6.8, §6.9) --------------------------------------

    /// A face: a loop of edges the document already drew, on the plane they agree about.
    ///
    /// The plane is *read* rather than given, since a face has no points of its own to put
    /// anywhere: it is the one every point of every edge is a member of, and the elaborator has
    /// already refused a loop whose edges disagree (E080).
    pub fn face(&mut self, edges: Vec<EntRef>, names: Vec<String>, name: &str) -> usize {
        let plane = edges
            .first()
            .and_then(|e| self.children(*e).first().copied().or(Some(*e)))
            .and_then(|p| (p.kind == EntKind::Point).then(|| self.plane_of(p.i())).flatten());
        let plane = match plane {
            Some(p) => Some(p),
            None => edges.iter().find_map(|e| {
                self.children(*e).iter().find_map(|c| {
                    (c.kind == EntKind::Point).then(|| self.plane_of(c.i())).flatten()
                })
            }),
        };
        self.faces.push(FaceE {
            edges,
            edge_names: names,
            holes: Vec::new(),
            plane: plane.map(|p| p as u32),
            name: name.to_string(),
            class: Classes::default(),
        });
        self.faces.len() - 1
    }

    /// A solid: a face swept, or a term over other solids.  It allocates no parameter, which is
    /// the whole of what "nothing three-dimensional is ever solved for" comes to in code.
    pub fn solid(&mut self, def: SolidDef, name: &str) -> usize {
        self.solids.push(SolidE {
            def, name: name.to_string(), class: Classes::default(), written: None, material: None,
            binding: None, own: [0; 3],
        });
        self.solids.len() - 1
    }

    /// Solid `i` as a body, so the body rule can fill it: a body as it stands, and any other
    /// solid made the body over its own sweep — the name keeps its index, so everything reading
    /// it reads the whole object, and the sweep moves to a stock of the same name past the last,
    /// whose index is returned (`None` where `i` was a body already).
    pub fn as_body(&mut self, i: usize) -> Option<usize> {
        if matches!(self.solids[i].def, SolidDef::Body { .. }) {
            return None;
        }
        let stock = self.solids.len();
        self.solids.push(SolidE { material: None, ..self.solids[i].clone() });
        self.solids[i].def =
            SolidDef::Body { stock: stock as u32, on: Vec::new(), through: Vec::new(), bound: Vec::new() };
        Some(stock)
    }

    /// **`tool word body`, one statement of the body rule** (§6.9): `tool` joins the set of
    /// `body`'s that `word` fills (`body` made a body first, `as_body`).  Refused, with the cause
    /// and leaving the sets as they were, for a solid joined to itself and for a statement that
    /// would close a cycle (E041) — asked once the tool is in, since a `through:` reads only what
    /// its body adds.  A tool `word` already joins to `body` joins nothing more: a set taken away,
    /// added or met twice is the same body (#415's copies, each order of an edge's faces a name for
    /// one solid, say it once for each).  **A `union` joins the body its own set makes** (#1929,
    /// `make_own_set`) — but for what reads the body's faces, which acts after every other term
    /// anyway (`faces::stratum`).  The elaborator states each statement by it and
    /// `preview_body` each tool.
    pub fn join_body(&mut self, body: usize, word: crate::vocab::BodyWord, tool: usize)
        -> Result<(), String> {
        let name = |sk: &Sketch, i: usize| sk.solids[i].name.clone();
        if tool == body {
            return Err(format!("`{0} {1} {0}` joins a solid to itself", name(self, body), word.as_str()));
        }
        self.as_body(body);
        // whether the body's own set is made before it: what reads its faces acts after every term
        let first = word == crate::vocab::BodyWord::Union
            && !crate::solid::faces::reads_faces_of(self, tool, body);
        let set = self.solids[body].def.body_set(word).expect("a body");
        if let Some(at) = set.iter().position(|&t| t == tool as u32) {
            // one of its set's own members, said by a statement too, is the statement's: it acts after
            // what is in `union` with the body, whichever of the statements is written first
            let own = self.solids[body].own[word as usize] as usize;
            if at < own {
                let set = self.solids[body].def.body_set(word).expect("a body");
                set[at..own].rotate_left(1);
                self.solids[body].own[word as usize] -= 1;
                if first {
                    self.make_own_set(body);
                }
            }
            return Ok(());
        }
        self.redefine(body, |d| d.body_set(word).map(|set| set.push(tool as u32)));
        let def = std::mem::replace(&mut self.solids[body].def, SolidDef::Empty);
        let (all, own) = self.with_own_set(&def, body);
        self.solids[body].def = all;
        // and a tool through everything in its own set, which the body ends, is no material of it:
        // the set made first would end it and add it (§6.9)
        let why = crate::solid::unmakeable(self, body as u32, Some(tool as u32)).or_else(|| {
            own.iter().filter(|&&t| first && crate::solid::ends_nowhere(self, t as usize))
                .find_map(|&t| crate::solid::unmakeable(self, t, Some(tool as u32)))
        });
        self.solids[body].def = def;
        if let Some(why) = why {
            self.solids[body].def.body_set(word).expect("a body").pop();
            return Err(why);
        }
        if first {
            self.make_own_set(body);
        }
        Ok(())
    }

    /// **A body's own set made first** (#1929): `boss union body`, `body` the set `{ q | q in a; q in
    /// b }`, adds to the body the set makes, `(a ∩ b) ∪ boss`, as it does to one whose set is read as
    /// a region.  So body `i`'s own members (`SolidE::own`) are moved to a body of its name, its
    /// stock, which adds no step to a face's route (`document::operand_primitives`), and every
    /// statement's stay.  Only where something cuts it or is kept with it is there an order to hold:
    /// a union of unions is one, and cuts and commons commute, so nothing else is split.
    fn make_own_set(&mut self, i: usize) {
        let own = self.solids[i].own.map(|n| n as usize);
        if own[1] + own[2] == 0 {
            return;
        }
        let made = self.solids.len() as u32;
        let SolidDef::Body { stock, on, through, bound } = &mut self.solids[i].def else { return };
        let first = |set: &mut Vec<u32>, n: usize| set.drain(..n).collect();
        let def = SolidDef::Body {
            stock: std::mem::replace(stock, made),
            on: first(on, own[0]), through: first(through, own[1]), bound: first(bound, own[2]),
        };
        self.solids.push(SolidE { def, material: None, binding: None, ..self.solids[i].clone() });
        self.solids[i].own = [0; 3];
    }

    /// Body `i`'s definition `def` with its stock's members among its own, where that is the set it was
    /// declared with (`make_own_set`): what a statement may close a cycle through, whichever of them
    /// moved the set out.  And what its own set cuts from it or keeps it within.
    fn with_own_set(&self, def: &SolidDef, i: usize) -> (SolidDef, Vec<u32>) {
        let mut all = def.clone();
        let SolidDef::Body { stock, on, through, bound } = &mut all else { return (all, Vec::new()) };
        let [_, cut, kept] = self.solids[i].own.map(|n| n as usize);
        let mut own = [&through[..cut], &bound[..kept]].concat();
        if let Some(SolidE { def: SolidDef::Body { stock: s, on: o, through: t, bound: b }, .. }) =
            self.solids.get(*stock as usize)
                .filter(|s| s.name == self.solids[i].name && s.is_own_set()) {
            own = [&t[..], b].concat();
            *stock = *s;
            for (into, from) in [(on, o), (through, t), (bound, b)] {
                into.extend(from);
            }
        }
        (all, own)
    }

    /// **What the body rule would make of `target`** with `tools` joined to it by `word` (#162
    /// F4), and nothing written: each tool joined by `join_body` — the elaborator's own step, so
    /// the preview is what the statements make and is refused where they would be — on a copy of
    /// the drawing, and the target evaluated there.  The copy keeps what the caches already know
    /// of every operand.  Refused, with the cause, for an index out of range, no tool, a refused
    /// statement and wherever evaluation refuses — a body with a swept operand among them, whose
    /// surface is meshed elsewhere and never for a preview.
    pub fn preview_body(&self, target: usize, word: crate::vocab::BodyWord, tools: &[usize])
        -> Result<std::rc::Rc<crate::solid::EvaluatedSolid>, String> {
        let n = self.solids.len();
        if target >= n || tools.iter().any(|&t| t >= n) {
            return Err("a Boolean to preview names no solid of this drawing".into());
        }
        if tools.is_empty() {
            return Err(format!("nothing to {} `{}`", word.as_str(), self.solids[target].name));
        }
        let mut copy = self.clone();
        for &t in tools {
            copy.join_body(target, word, t)?;
        }
        copy.evaluated_solid(target, crate::solid::ApproximationPolicy::from_unit(0.0))
    }

    /// Solid `i`'s definition changed where it stands by `change`, where it applies (`Some`):
    /// what it then is is no longer what its instance's binding made (#566), so the binding goes.
    pub(crate) fn redefine<R>(&mut self, i: usize, change: impl FnOnce(&mut SolidDef) -> Option<R>)
        -> Option<R> {
        let s = self.solids.get_mut(i)?;
        let changed = change(&mut s.def)?;
        s.binding = None;
        Some(changed)
    }

    /// **What the document calls a solid** (#904): its name as the language reads it, a block's
    /// copy by its index — the `pin` copy 1 of a `repeat` in an instance `box` makes is
    /// `box.pin[1]`, and the `body` of an instance `planet` made there `box.planet[1].body`
    /// (`vocab::public_path`) — never the key it is held by (`box.#9.1.pin`), whose statement id
    /// changes whenever the file's statements do.  What a report, a timing, an exported file and
    /// a refusal call it; `SolidE::name` stays the key everything inside routes by.
    pub fn solid_name(&self, i: usize) -> String {
        self.solids.get(i).map(|s| crate::vocab::public_path(&s.name)).unwrap_or_default()
    }

    /// **What a refusal calls solid `i`** (#948): the name the document calls it by
    /// (`solid_name`), where that name picks it (`solid_called`) — else its key, which one solid
    /// alone has, so the statement that made it is found from the words (`program::refusal_site`)
    /// and said by its public path where they are shown (`vocab::public_words`).  Two rounds over
    /// one body each make a `filled[3]`.
    pub fn solid_said(&self, i: usize) -> String {
        let name = self.solid_name(i);
        match self.solid_called(&name) {
            Ok(j) if j == i => name,
            _ => self.solids.get(i).map(|s| s.name.clone()).unwrap_or(name),
        }
    }

    /// **The solid a name picks** (#904): the one the document calls `name` (`solid_name`), or
    /// the one a name two solids go by is numbered for, as the report numbers it (`filled[0] (2)`,
    /// `vocab::told_apart`).  A body and the stock split off it (`as_body`) are one name, the body
    /// picked.  Refused, with the cause: a name two solids go by, each said so numbered; a nested
    /// copy's with an index short (`peg[1]` of `peg[0][1]`), each said in full; a name a block's copies
    /// go by without their index (`box.pin`), each copy said; and a name nothing goes by, the
    /// objects there are said, so the name a solid is picked by can be learnt from the refusal.
    pub fn solid_called(&self, name: &str) -> Result<usize, String> {
        let n = self.solids.len();
        let called: Vec<String> = (0..n).map(|i| self.solid_name(i)).collect();
        let said = |v: &mut dyn Iterator<Item = String>| {
            v.map(|s| format!("`{s}`")).collect::<Vec<_>>().join(", ")
        };
        // each solid of the name once, a number after it (`filled[0] (2)`) left off
        let numbered = name.strip_suffix(')').and_then(|s| s.rsplit_once(" ("));
        let bare = numbered.map_or(name, |(b, _)| b);
        let mut picked: std::collections::BTreeMap<&str, usize> = Default::default();
        for i in (0..n).filter(|&i| called[i] == bare) {
            picked.entry(self.solids[i].name.as_str()).or_insert(i);
        }
        match picked.len() {
            0 => {}
            1 if numbered.is_none() => return Ok(*picked.values().next().unwrap()),
            1 => {}
            many => {
                // the first goes by the bare name in a report, which picks neither here
                let keys: Vec<&str> = picked.keys().copied().collect();
                let mut each: Vec<(String, usize)> = crate::vocab::told_apart(&keys).into_iter()
                    .zip(picked.values()).filter_map(|(n, &i)| Some((n?, i)))
                    .map(|(n, i)| (if n == bare { format!("{n} (1)") } else { n }, i)).collect();
                if let Some((_, i)) = each.iter().find(|(n, _)| n == name) {
                    return Ok(*i);
                }
                each.sort_by_key(|(n, _)| (n.len(), n.clone()));
                return Err(format!("`{bare}` names {many} solids: say which, {} — or give what \
                    makes one a name of its own (`rim := …`), which does not depend on the order \
                    they are written in", said(&mut each.into_iter().map(|(n, _)| n))));
            }
        }
        // a path that leaves out a copy's index, as a face's route may (`solid::same_step`)
        let segments = |s: &str| s.split('.').map(str::to_string).collect::<Vec<_>>();
        let asked = segments(name);
        let mut seen = std::collections::BTreeSet::new();
        let copies: Vec<&String> = called.iter().filter(|c| {
            let m = segments(c);
            m.len() == asked.len() && asked.iter().zip(&m)
                .all(|(a, m)| crate::solid::faces::same_step(a, m)) && seen.insert(c.as_str())
        }).collect();
        if !copies.is_empty() {
            return Err(format!("`{name}` is a solid of each copy of a block: say which, {}",
                said(&mut copies.into_iter().cloned())));
        }
        if let Some(m) = crate::vocab::misindexed(name, called.iter().map(String::as_str)) {
            return Err(format!("no solid called `{name}`: {m}"));
        }
        let objects = super::objects(self);
        Err(match objects.is_empty() {
            true => format!("no solid called `{name}`"),
            false => format!("no solid called `{name}`: the objects are {}",
                said(&mut objects.into_iter().map(|i| called[i].clone()))),
        })
    }

    /// Validate and evaluate the current pose with an explicit approximation policy.
    /// Different policies coexist; changed geometry/placement discards all old policies.  A tool with no
    /// end, and what is made of one, is no solid to evaluate (#1966, `solid::endless`).
    pub fn evaluated_solid(
        &self, i: usize, policy: crate::solid::ApproximationPolicy,
    ) -> Result<std::rc::Rc<crate::solid::EvaluatedSolid>, String> {
        let _holding = self.caches.held.open();
        crate::solid::endless::held(self, i)?;
        let (policy, slot) = self.solid_slot(i, policy);
        // one of a binding's solids its representative's evaluation placed (#566); a refusal of
        // the representative's is asked of this one, so it names its own solid — and a mirrored
        // one's own is reflected still (#578)
        for b in self.placing(i).into_iter().flat_map(|b| b.tried(i)) {
            if let Ok(rep) = self.own_solid(b.rep, policy) {
                return Ok(self.placed_solid(i, &b, &rep, slot));
            }
        }
        self.own_solid(i, policy)
    }

    /// The solids whose own evaluations `evaluated_solid(i)` may read: `i`, and each its binding is
    /// placed from.
    pub(crate) fn evaluated_from(&self, i: usize) -> Vec<usize> {
        let reps = self.placing(i).into_iter().flat_map(|b| b.tried(i)).map(|b| b.rep);
        std::iter::once(i).chain(reps).collect()
    }

    /// **Why solid `i`'s next evaluation will be meshed from its material field, asked before it
    /// is** (#961, `EvaluatedSolid::field_ahead`): the `Unbuilt` that evaluation will carry, where
    /// it is its field's and the field is meshed here and now — the refinement a picture then
    /// waits on, said first, so a slow look at a refused build is told from a hang and its cause
    /// is known at once.  `None` where it is built, supplied, or no field's.
    pub fn field_meshed_ahead(&self, i: usize) -> Option<crate::solid::Unbuilt> {
        crate::solid::EvaluatedSolid::field_ahead(self, i)
    }

    /// **Solid `i` evaluated for a file of it** (a glTF, a faceted STL): `evaluated_solid`, refused
    /// before its field is meshed where its round is refused as one that cannot exist
    /// (`Unbuilt::impossible`), since what the field would draw is no shape there is, and nothing in
    /// such a file says that it is not the part's (#1731).  A round only not finished is written from
    /// the field, and said (#762).
    pub fn evaluated_for_file(&self, i: usize, policy: crate::solid::ApproximationPolicy)
        -> Result<std::rc::Rc<crate::solid::EvaluatedSolid>, String> {
        let refused = |u: &crate::solid::Unbuilt| u.impossible.then(|| crate::vocab::public_words(&format!(
            "`{}` is not written: no such shape exists, {u}", self.solid_name(i))));
        if let Some(why) = self.field_meshed_ahead(i).as_ref().and_then(refused) {
            return Err(why);
        }
        let solid = self.evaluated_solid(i, policy)?;
        // (one a host supplied the surface of is not asked ahead)
        match solid.unbuilt().and_then(refused) { Some(why) => Err(why), None => Ok(solid) }
    }

    /// **Solid `i` evaluated as its own**, from the entities it reads, its binding unread: what a
    /// binding's representative is, and what is placed where a solid is its binding's (#566).
    fn own_solid(&self, i: usize, policy: crate::solid::ApproximationPolicy)
        -> Result<std::rc::Rc<crate::solid::EvaluatedSolid>, String> {
        let (policy, slot) = self.solid_slot(i, policy);
        let key = crate::solid::ShapeKey::of(self, i);
        if let Some(found) = self.remembered(slot, &key) {
            return found;
        }
        let swept = crate::solid::has_sweep(self, i);
        let value = crate::progress::during(|| crate::progress::Work::evaluate(self, i),
            || crate::solid::EvaluatedSolid::evaluate(self, i, policy).map(std::rc::Rc::new));
        let mut cache = self.caches.solid.borrow_mut();
        cache.retain(|(index, _), old| *index != i || old.key.same_shape(&key));
        super::caches::cap_zoom(&mut cache, i);
        cache.insert(slot, super::caches::SolidSlot { key, built: value.clone(), moved: None, swept });
        value
    }

    /// **Solid `i` as already evaluated** (#412), moved where it has only moved since, and `None`
    /// where it would have to be evaluated: what a gesture asks of a solid it must not build on
    /// every frame.  Only what is remembered is asked: no operand's route is read, so no round is
    /// lowered to answer that nothing was built (#1875).
    pub fn built_solid(&self, i: usize, policy: crate::solid::ApproximationPolicy)
        -> Option<Result<std::rc::Rc<crate::solid::EvaluatedSolid>, String>> {
        let _holding = self.caches.held.open();
        // one of a binding's placed copies is built wherever its representative is (#566), a
        // mirrored one wherever its own is (#578)
        for b in self.placing(i).into_iter().flat_map(|b| b.tried(i)) {
            if let Some((approximation, Ok(rep))) = self.built_own(b.rep, policy) {
                return Some(Ok(self.placed_solid(i, &b, &rep, (i, approximation))));
            }
        }
        self.built_own(i, policy).map(|(_, built)| built)
    }

    /// Solid `i`'s own evaluation (`own_solid`) where it is remembered, with the approximation it is
    /// remembered at: the one asked, or the mesh every approximation of a swept solid is
    /// (`solid_slot`), known by what the evaluation said of itself and not by `has_sweep`.
    #[allow(clippy::type_complexity)]
    fn built_own(&self, i: usize, policy: crate::solid::ApproximationPolicy)
        -> Option<((u8, u64), Result<std::rc::Rc<crate::solid::EvaluatedSolid>, String>)> {
        let (asked, mesh) = (policy.cache_key(), crate::solid::ApproximationPolicy::Mesh.cache_key());
        let holds = |at| self.caches.solid.borrow().get(&(i, at)).map(|s| s.swept);
        let of_field = holds(mesh) == Some(true) && !self.awaits_supply(i);
        if !of_field && holds(asked).is_none() {
            return None;
        }
        let key = crate::solid::ShapeKey::of(self, i);
        let read = |at| self.remembered((i, at), &key).map(|built| (at, built));
        read(asked).or_else(|| of_field.then(|| read(mesh)).flatten())
    }

    /// The approximation solid `i` is evaluated at when `policy` is asked, and the slot of
    /// `Caches::solid` it is remembered in.  A swept solid's field mesh does not depend on the
    /// view's pixel length: one mesh serves every zoom, rather than a refinement per wheel tick.
    fn solid_slot(&self, i: usize, policy: crate::solid::ApproximationPolicy)
        -> (crate::solid::ApproximationPolicy, (usize, (u8, u64))) {
        let policy = if crate::solid::has_sweep(self, i) { crate::solid::ApproximationPolicy::Mesh } else { policy };
        (policy, (i, policy.cache_key()))
    }

    /// What `Caches::solid` holds for `slot` against `key`: the evaluation itself where the solid
    /// stands where it was built, and moved where it is the same shape elsewhere (#412).
    fn remembered(&self, slot: (usize, (u8, u64)), key: &crate::solid::ShapeKey)
        -> Option<Result<std::rc::Rc<crate::solid::EvaluatedSolid>, String>> {
        let mut cache = self.caches.solid.borrow_mut();
        let found = cache.get_mut(&slot).filter(|f| f.key.same_shape(key))?;
        if found.key.same_pose(key) {
            return Some(found.built.clone());
        }
        // an evaluation refused is asked again where it now stands: a refusal may be of the place
        let built = found.built.as_ref().ok()?;
        let pose = key.pose();
        if let Some((at, solid)) = &found.moved {
            if *at == pose { return Some(Ok(solid.clone())); }
        }
        let motion = crate::solid::Rigid::between(&found.key.pose(), &pose);
        let solid = std::rc::Rc::new(built.moved(&motion));
        found.moved = Some((pose, solid.clone()));
        Some(Ok(solid))
    }

    /// **Solid `i`, bound as `b`, as its representative's evaluation `rep` placed** (#566): the
    /// representative's shape renamed once for as long as it is that shape, and placed again
    /// only where the representative's evaluation or the motion has changed.
    fn placed_solid(&self, i: usize, b: &super::Bound, rep: &std::rc::Rc<crate::solid::EvaluatedSolid>,
                    slot: (usize, (u8, u64))) -> std::rc::Rc<crate::solid::EvaluatedSolid> {
        let (mut cache, motion) = (self.caches.placed.borrow_mut(), b.motion());
        if let Some(hit) = cache.get(&slot).and_then(|(_, p)| p.hit(rep, &motion)) {
            return hit;
        }
        let mut renamed = match cache.remove(&slot) {
            Some((renamed, _)) => renamed,
            None => rep.renamed(&b.names),
        };
        let placed = std::rc::Rc::new(rep.placed(&motion, &mut renamed, &b.names));
        super::caches::cap_zoom(&mut cache, i);
        let placement = super::caches::Placement { of: rep.clone(), motion, placed: placed.clone() };
        cache.insert(slot, (renamed, placement));
        placed
    }

    /// Solid `i`'s exact B-rep (`solid::Exact`), or why this kernel does not build it: built once
    /// for the geometry it reads, whatever approximation asks — and once for its binding (#566),
    /// a solid of one made by another instance being the representative's placed.  None of a tool with
    /// no end, nor of what is made of one (#1966): its ends are where what it cuts put them, which a
    /// body it cuts reads (`exact_part`).
    pub fn exact_solid(&self, i: usize) -> Result<std::rc::Rc<crate::solid::Exact>, String> {
        crate::solid::endless::held(self, i)?;
        self.exact_part(i)
    }

    /// `exact_solid` of a solid as a part of another: a tool with no end, ended by what it cuts.
    pub(crate) fn exact_part(&self, i: usize) -> Result<std::rc::Rc<crate::solid::Exact>, String> {
        self.exact_placed(i, true)
    }

    /// Solid `i`'s exact B-rep where its preimage stands (#578): `exact_solid`'s but for a mirrored
    /// solid's, which is this one reflected — what the solid's own evaluation and a recipe of its
    /// own instance read, both drawn where the body was solved.
    pub fn exact_preimage(&self, i: usize) -> Result<std::rc::Rc<crate::solid::Exact>, String> {
        self.exact_placed(i, false)
    }

    /// `exact_solid` (`mirrored`) or `exact_preimage`.
    fn exact_placed(&self, i: usize, mirrored: bool)
        -> Result<std::rc::Rc<crate::solid::Exact>, String> {
        let _holding = self.caches.held.open();
        for b in self.bound(i).into_iter().flat_map(|b| b.tried(i)) {
            // an unmirrored solid's preimage is the solid itself
            let mirrored = mirrored && b.mirror.is_some();
            if b.rep == i && !mirrored {
                break;
            }
            let Ok(rep) = self.own_exact(b.rep) else { continue };
            let motion = if mirrored { b.motion() } else { b.raw };
            let mut cache = self.caches.placed_exact.borrow_mut();
            let slot = (i, mirrored);
            if let Some(hit) = cache.get(&slot).and_then(|p| p.hit(&rep, &motion)) {
                return Ok(hit);
            }
            let placed = std::rc::Rc::new(rep.placed(&motion, &b.names)?);
            cache.insert(slot, super::caches::Placement { of: rep, motion, placed: placed.clone() });
            return Ok(placed);
        }
        self.own_exact(i)
    }

    /// Solid `i`'s exact B-rep built as its own, from the entities it reads.  A body a sweep is
    /// cut in is built as the export builds it (`solid::exact::swept`, #536) — the generating
    /// class's sector patterned, its faces named as a static solid's — where the sketch builds
    /// its own solids; where a host builds them (`FieldMeshing::Deferred`, `Supplied`) it is the
    /// host's build supplied (`supply_exact_solid`), and until one is the refusal says who builds
    /// it, never a build begun on the thread that draws.
    ///
    /// **A static solid that has only moved since it was built is its build moved** (#1371), as its
    /// evaluation is (`remembered`): always from where it was built, so no move adds to another.
    fn own_exact(&self, i: usize) -> Result<std::rc::Rc<crate::solid::Exact>, String> {
        let key = crate::solid::MemoKey::boundary(self, i);
        let build = || crate::progress::during(|| crate::progress::Work::build(self, i), || {
            if !crate::solid::cad::contains_sweep(self, i) {
                return crate::solid::build_exact(self, i).map(std::rc::Rc::new);
            }
            match self.field_meshing.get() {
                crate::solid::FieldMeshing::Now => crate::solid::exact::swept(self, i).map(std::rc::Rc::new),
                _ => Err(format!("`{}`: a body a sweep is cut in is built exactly by `brep::export::Builder`, which this \
                    drawing's host runs elsewhere, and no build of it has been supplied yet", self.solids[i].name)),
            }
        });
        let held = &self.caches.exact_moved;
        let made = self.caches.exact.get_or(i, key, || {
            // (a build moved is another to the last bits than one made there)
            if self.caches.to_the_bit {
                return build();
            }
            let shape = crate::solid::ShapeKey::of(self, i);
            if let Some(x) = self.exact_moved(i, &shape) {
                return Ok(x);
            }
            let made = build();
            if let Ok(x) = &made { held.put(i, shape, x.clone()); }
            made
        });
        // one an elaboration built, remembered in the world alone, is held as it now stands
        if let (Ok(x), false) = (&made, self.caches.to_the_bit || held.holds(i)) {
            held.put(i, crate::solid::ShapeKey::of(self, i), x.clone());
        }
        made
    }

    /// Solid `i`'s exact B-rep built where it stood, moved to where its key `shape` says it now
    /// stands: `None` where none is held of that shape.  One with a sweep in it stands about no
    /// origin, as it was supplied (`brep::export::supply`), and so does it moved.
    fn exact_moved(&self, i: usize, shape: &crate::solid::ShapeKey)
        -> Option<std::rc::Rc<crate::solid::Exact>> {
        let (at, built) = self.caches.exact_moved.get(i, shape)?;
        let motion = crate::solid::Rigid::between(&at, &shape.pose());
        let moved = match crate::solid::cad::contains_sweep(self, i) {
            true => built.carried(&motion),
            false => built.placed(&motion, &Default::default()).ok()?,
        };
        Some(std::rc::Rc::new(moved))
    }

    /// Give swept solid `i` its exact B-rep, built elsewhere (`brep::export::supply_exact`) against
    /// the drawing as it stands now: its evaluation then reads the B-rep, as a static solid's does
    /// (`EvaluatedSolid::from_brep`), until the drawing changes.
    pub fn supply_exact_solid(&self, i: usize, exact: crate::solid::Exact) {
        let exact = std::rc::Rc::new(exact);
        self.caches.exact_moved.put(i, crate::solid::ShapeKey::of(self, i), exact.clone());
        self.caches.exact.put(i, crate::solid::MemoKey::boundary(self, i), Ok(exact));
    }

    /// The exact B-rep supplied for swept solid `i` against the drawing as it stands, if any: one
    /// supplied where it stood before it only moved, moved with it (#1371).
    pub fn supplied_exact_solid(&self, i: usize) -> Option<std::rc::Rc<crate::solid::Exact>> {
        let key = crate::solid::MemoKey::boundary(self, i);
        if let Some(held) = self.caches.exact.get(i, &key) {
            return held.ok();
        }
        if !self.caches.exact_moved.holds(i) {
            return None;
        }
        let moved = self.exact_moved(i, &crate::solid::ShapeKey::of(self, i))?;
        self.caches.exact.put(i, key, Ok(moved.clone()));
        Some(moved)
    }

    /// **What a host meshing swept solids elsewhere has to mesh** (`FieldMeshing::Deferred`): the
    /// objects (`model::objects`) with a continuous sweep among their operands, each with the
    /// key of the drawing it is a surface of (`FieldJob`). A swept solid that is no object is left
    /// out: nothing shows or exports it, so its surface is never asked for.
    pub fn field_jobs(&self) -> Vec<crate::solid::FieldJob> {
        super::objects(self).into_iter().filter(|&i| self.is_swept(i))
            .map(|i| crate::solid::FieldJob {
                solid: i, name: self.solids[i].name.clone(), key: crate::solid::field_key(self, i),
            })
            .collect()
    }

    /// **Every build a host that builds every object elsewhere has to make** (#671,
    /// `FieldMeshing::Supplied`): one job a binding (`ObjectJob`) — the objects that are
    /// placements of one build (`placing`) stand for one, which builds their representative and is
    /// supplied to it (`supply_object`) — each keyed by the digest of what the solid it builds reads
    /// (`solid::field_key`), so equal keys are an equal surface on any core.  Those cutting a sweep
    /// first, the long ones; then the order written; an object the outline hides after every shown
    /// one.  What they name is what the sketch then awaits (`awaits_supply`).
    pub fn object_jobs(&self) -> Vec<crate::solid::ObjectJob> {
        let objects = super::objects(self);
        let mut jobs: Vec<crate::solid::ObjectJob> = Vec::new();
        for &i in &objects {
            let rep = self.job_of(i);
            match jobs.iter_mut().find(|j| j.solid == rep) {
                Some(j) => j.objects.push(i),
                None => jobs.push(crate::solid::ObjectJob {
                    solid: rep, name: self.solids[i].name.clone(), key: crate::solid::field_key(self, rep),
                    objects: vec![i], swept: crate::solid::cad::contains_sweep(self, rep),
                }),
            }
        }
        jobs.sort_by_cached_key(|j| (!j.objects.iter().any(|&i| self.shown(EntRef::solid(i))), !j.swept));
        let mut supplies = self.field_surfaces.borrow_mut();
        supplies.awaited = jobs.iter().flat_map(|j| std::iter::once(j.solid).chain(j.objects.iter().copied())).collect();
        jobs
    }

    /// **Have a host build every object elsewhere** (`FieldMeshing::Supplied`), or the sketch build
    /// its own again: the solids `object_jobs` names are then never evaluated here, but drawn from
    /// what is supplied.
    pub fn supply_objects(&self, on: bool) {
        self.field_meshing.set(if on { crate::solid::FieldMeshing::Supplied } else { crate::solid::FieldMeshing::Now });
        if !on { self.field_surfaces.borrow_mut().awaited.clear(); }
    }

    /// The binding solid `i` is evaluated through: `bound`'s, and where a host builds every object
    /// (`FieldMeshing::Supplied`) a swept solid's too, followed to the solid it is a copy of
    /// (`copied`) — no field is meshed solid by solid there, so its copies are that one's build
    /// placed.
    fn placing(&self, i: usize) -> Option<super::Bound> {
        match self.field_meshing.get() {
            crate::solid::FieldMeshing::Supplied => self.copied(i),
            _ => self.bound(i),
        }
    }

    /// The solid object `i`'s job builds (`object_jobs`): the one it is a copy of (`copied`), else
    /// itself — the same of a drawing whoever builds its objects, since a worker names a job as the
    /// page that asks for it does.
    pub fn job_of(&self, i: usize) -> usize {
        self.copied(i).map_or(i, |b| b.rep)
    }

    /// Whether a host builds solid `i` and the sketch never does (`FieldMeshing::Supplied`).
    pub fn awaits_supply(&self, i: usize) -> bool {
        self.field_meshing.get() == crate::solid::FieldMeshing::Supplied
            && self.field_surfaces.borrow().awaited.contains(&i)
    }

    /// **Give the solid job `rep` builds its surface** (`ObjectJob`, #671): the exact build a host
    /// made of it (`brep::export::Display`); every other object of its job is it placed
    /// (`placing`).  It is current while what the solid reads is what the build read, within a
    /// solve's tolerance (`same_reads`); a build of an earlier drawing — which a host holds while
    /// the new one is made (#672) — is drawn stale till that arrives.  Whether it is current, or
    /// the reason it is refused, as `supply_field` refuses.
    pub fn supply_object(&self, rep: usize, display: crate::brep::export::Display) -> Result<bool, String> {
        if rep >= self.solids.len() { return Err("a supplied surface names no solid of this drawing".into()); }
        let current = crate::solid::same_reads(&display.reads, &crate::solid::reads(self, rep, 0.0));
        let (surface, reads) = display.into_surface();
        self.supply_at(rep, surface, reads)?;
        Ok(current)
    }

    /// **The build of the solid job `rep` builds refused** (#671), in the build's words (an
    /// `ExportRefusal`'s): it and every object of its job are unbuilt, saying so, until the drawing
    /// changes — never a field meshed in its place.
    pub fn refuse_object(&self, rep: usize, why: &str) -> Result<(), String> {
        if rep >= self.solids.len() { return Err("a refusal names no solid of this drawing".into()); }
        let reads = crate::solid::reads(self, rep, 0.0);
        let mut supplies = self.field_surfaces.borrow_mut();
        supplies.surfaces.insert(rep, crate::solid::Supplied { reads, surface: Err(why.to_string()), without: None });
        supplies.taken += 1;
        drop(supplies);
        self.caches.solid.borrow_mut().retain(|(index, _), _| *index != rep);
        Ok(())
    }

    /// **The part the solid job `rep` builds is without the rounds that were refused** (#961): the
    /// exact build a host made of it (`brep::export::Builder::without_refused`), drawn beside the
    /// refusal supplied before it (`refuse_object`).  The solid stays refused: only `drawn_solid`
    /// reads this.
    pub fn draw_without(&self, rep: usize, display: crate::brep::export::Display) -> Result<(), String> {
        if !matches!(self.supplied_object(rep), Some(Err(_))) {
            return Err("a part without its refused rounds is drawn of a solid that is refused".into());
        }
        if !crate::solid::same_reads(&display.reads, &crate::solid::reads(self, rep, 0.0)) {
            return Err(format!("`{}`: the part without its refused rounds is an earlier drawing's", self.solid_name(rep)));
        }
        let (surface, _) = display.into_surface();
        let solid = crate::solid::EvaluatedSolid::without_refused(self, rep, &surface)?;
        let mut supplies = self.field_surfaces.borrow_mut();
        if let Some(s) = supplies.surfaces.get_mut(&rep) { s.without = Some(std::rc::Rc::new(solid)); }
        supplies.taken += 1;
        Ok(())
    }

    /// **Solid `i` as it is drawn**: its evaluation, or where a host's build of it was refused, the
    /// part without the refused rounds where the host made one (`draw_without`, #961), placed as
    /// the build would be.  For what draws and picks; a measure, a claim or an export asks
    /// `evaluated_solid`, whose refusal stands.
    pub fn drawn_solid(&self, i: usize, policy: crate::solid::ApproximationPolicy)
        -> Result<std::rc::Rc<crate::solid::EvaluatedSolid>, String> {
        self.evaluated_solid(i, policy).or_else(|why| self.drawn_without(i, policy).ok_or(why))
    }

    /// The part object `i` is drawn as without its refused rounds, where a host made one.
    pub fn drawn_without(&self, i: usize, policy: crate::solid::ApproximationPolicy)
        -> Option<std::rc::Rc<crate::solid::EvaluatedSolid>> {
        let rep = self.job_of(i);
        if !self.awaits_supply(i) || !matches!(self.supplied_object(rep), Some(Err(_))) { return None; }
        let without = self.field_surfaces.borrow().surfaces.get(&rep)?.without.clone()?;
        match self.placing(i) {
            Some(b) if rep != i => Some(self.placed_solid(i, &b, &without, self.solid_slot(i, policy).1)),
            _ => Some(without),
        }
    }

    /// **Where object `i` stands with a host that builds every object** (#671, #672): built — or
    /// the sketch's own to build, where no host builds it — on its way, its job's build of an
    /// earlier drawing drawn till its new one arrives, or refused in the build's words.
    pub fn object_state(&self, i: usize) -> crate::solid::ObjectState {
        use crate::solid::ObjectState;
        if !self.awaits_supply(i) { return ObjectState::Built; }
        match self.supplied_object(self.job_of(i)) {
            Some(Ok((_, true))) => ObjectState::Built,
            Some(Ok((_, false))) => ObjectState::Rebuilding,
            Some(Err(why)) => ObjectState::Refused(why),
            None => ObjectState::Building,
        }
    }

    /// Give solid `i` a surface meshed or built elsewhere, against the drawing as it stands now.
    /// Refused, with the reason, for an index out of range, a field's surface for a solid with no
    /// sweep (whose surface is its own) or a triangle naming a vertex that is not there — a surface
    /// crosses from another host, and the core checks what it is handed.  An exact surface (an
    /// object's build, `supply_object`) is taken for any solid.
    pub fn supply_field(&self, i: usize, surface: crate::solid::FieldSurface) -> Result<(), String> {
        self.supply_at(i, surface, crate::solid::reads(self, i, 0.0))
    }

    /// `supply_field`, against what the solid read when the surface was made (`reads`).
    fn supply_at(&self, i: usize, surface: crate::solid::FieldSurface, reads: Vec<f64>) -> Result<(), String> {
        if i >= self.solids.len() { return Err("a supplied surface names no solid of this drawing".into()); }
        if !self.is_swept(i) && surface.exact.is_none() {
            return Err(format!("`{}`: a supplied surface is for a swept solid, and this one has no sweep",
                self.solids[i].name));
        }
        let n = surface.vertices.len();
        if surface.exact.is_none() && surface.triangles.iter().flatten().any(|&v| v as usize >= n) {
            return Err(format!("`{}`: a supplied triangle names a vertex past the {n} given", self.solids[i].name));
        }
        // an exact surface is a finished one, and says the face of every triangle
        if let Some(x) = &surface.exact {
            let name = &self.solids[i].name;
            if surface.provisional { return Err(format!("`{name}`: an exact surface is never provisional")); }
            crate::solid::field_mesh::exact_checked(&surface.vertices, &surface.triangles, x)
                .map_err(|e| format!("`{name}`: an exact surface {e}"))?;
        }
        let supplied = crate::solid::Supplied { reads, surface: Ok(std::rc::Rc::new(surface)), without: None };
        let mut supplies = self.field_surfaces.borrow_mut();
        supplies.surfaces.insert(i, supplied);
        supplies.taken += 1;
        drop(supplies);
        self.caches.solid.borrow_mut().retain(|(index, _), _| *index != i);
        Ok(())
    }

    /// Whether solid `i`'s surface is still being refined elsewhere: false for a solid with no
    /// sweep, answered without evaluating it, and a swept one's supplied surface's word otherwise.
    pub fn field_provisional(&self, i: usize) -> Result<bool, String> {
        if i >= self.solids.len() { return Err("no such solid in this drawing".into()); }
        if !self.is_swept(i) { return Ok(false); }
        // any policy: a swept solid is always its supplied mesh, whatever the unit asked
        self.evaluated_solid(i, crate::solid::ApproximationPolicy::from_unit(0.)).map(|s| s.provisional())
    }

    /// The surface supplied for solid `i`, while the drawing still reads as it did.
    pub fn supplied_field(&self, i: usize) -> Option<std::rc::Rc<crate::solid::FieldSurface>> {
        let supplied = self.field_surfaces.borrow();
        let s = supplied.surfaces.get(&i)?;
        (s.reads == crate::solid::reads(self, i, 0.0)).then(|| s.surface.clone().ok()).flatten()
    }

    /// **What a host supplied for solid `i`, as it now reads** (`FieldMeshing::Supplied`): its
    /// surface and whether that was built of the drawing as it stands, within a solve's tolerance
    /// (`same_reads`; `false`: an
    /// earlier drawing's, drawn until the new one arrives — a drag's), or the build's refusal of
    /// the drawing as it stands; `None` where nothing is.  A refusal of an earlier drawing is no
    /// answer: it is built again.
    pub fn supplied_object(&self, i: usize) -> Option<Result<(std::rc::Rc<crate::solid::FieldSurface>, bool), String>> {
        let supplied = self.field_surfaces.borrow();
        let s = supplied.surfaces.get(&i)?;
        let current = crate::solid::same_reads(&s.reads, &crate::solid::reads(self, i, 0.0));
        match &s.surface {
            Ok(surface) => Some(Ok((surface.clone(), current))),
            Err(why) if current => Some(Err(why.clone())),
            Err(_) => None,
        }
    }

    /// Whether solid `i` has a continuous sweep among its operands, and so a field's surface.
    pub fn is_swept(&self, i: usize) -> bool {
        crate::solid::has_sweep(self, i)
    }

    /// Compatibility output in world coordinates. New queries use `evaluated_solid` so
    /// invalid geometry remains a diagnostic instead of an empty drawing.
    pub fn solid_boundary(&self, i: usize, unit: f64) -> Vec<crate::csg::Piece> {
        self.evaluated_solid(i, crate::solid::ApproximationPolicy::from_unit(unit))
            .map(|s| s.world_boundary()).unwrap_or_default()
    }

    pub fn solid_mesh(&self, i: usize, unit: f64) -> crate::mesh::Mesh {
        self.evaluated_solid(i, crate::solid::ApproximationPolicy::from_unit(unit))
            .map(|s| s.world_mesh()).unwrap_or_else(|_| crate::mesh::grouped(&[]))
    }

    pub fn solid_edges(&self, i: usize, unit: f64) -> Vec<crate::csg::Edge> {
        self.evaluated_solid(i, crate::solid::ApproximationPolicy::from_unit(unit))
            .map(|s| s.world_edges()).unwrap_or_default()
    }
}

/// Which way an extrusion runs from its face, and how thick it is the language's way to say: behind
/// it (`depth: d`, the material the view looks at), in front of it (`from: 0, to: d`), or both
/// ways (`from: -d/2, to: d/2`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Way {
    Behind,
    Front,
    Both,
}

impl Way {
    /// Where an extrusion `d` thick runs along its face's normal, from and to.
    pub fn extents(self, d: f64) -> (f64, f64) {
        match self {
            Way::Behind => (-d, 0.0),
            Way::Front => (0.0, d),
            Way::Both => (-d / 2.0, d / 2.0),
        }
    }

    /// The way and thickness a prism's extents say, where they say one of the three.
    pub fn of(from: f64, to: f64) -> Option<(Way, f64)> {
        if to == 0.0 && from < 0.0 {
            Some((Way::Behind, -from))
        } else if from == 0.0 && to > 0.0 {
            Some((Way::Front, to))
        } else if from == -to && to > 0.0 {
            Some((Way::Both, 2.0 * to))
        } else {
            None
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Way::Behind => "behind",
            Way::Front => "front",
            Way::Both => "both",
        }
    }

    pub fn parse(w: &str) -> Option<Way> {
        [Way::Behind, Way::Front, Way::Both].into_iter().find(|x| x.as_str() == w)
    }
}

/// One of the two ends of an extrusion or a turn, as the language names it (`from:`, `to:`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    From,
    To,
}

impl Sketch {
    /// Re-extrude a prism where it stands, `d` thick the `way` it runs — the preview an
    /// extrusion being sized shows before the source says it (#162 F2).  Evaluated solids are
    /// memoised against every extent they read, so the next mesh is re-cut, and `shape_epoch`
    /// says so to a binding.  False for a solid that is not a prism.
    pub fn set_prism(&mut self, i: usize, way: Way, d: f64) -> bool {
        let (from, to) = way.extents(d);
        let set = self.redefine(i, |d| match d {
            SolidDef::Prism { from: f, to: t, .. } => {
                *f = Extent::at(from);
                *t = Extent::at(to);
                Some(())
            }
            _ => None,
        });
        if set.is_some() {
            self.shape_epoch = self.shape_epoch.wrapping_add(1);
        }
        set.is_some()
    }

    /// Move one end of a prism where it stands, `end` along its face's normal and the other end
    /// kept — the preview of an extrusion whose ends are sized one at a time (#162 F6), as
    /// `set_prism` is of one sized by its thickness.  False for a solid that is not a prism, and
    /// for an end put on the other or past it, which the language refuses (`from:` the lesser).
    pub fn set_prism_end(&mut self, i: usize, end: End, at: f64) -> bool {
        let set = self.redefine(i, |d| match d {
            SolidDef::Prism { from, to, .. } => {
                let (moved, ordered) = match end {
                    End::From => { let ok = at < to.value; (from, ok) }
                    End::To => { let ok = from.value < at; (to, ok) }
                };
                (ordered && at.is_finite()).then(|| *moved = Extent::at(at))
            }
            _ => None,
        });
        if set.is_some() {
            self.shape_epoch = self.shape_epoch.wrapping_add(1);
        }
        set.is_some()
    }

    /// Re-turn a revolution where it stands through `degrees`, signed (positive right-handed
    /// about its axis, `turn_of`'s reading) — the preview a revolution being sized shows before
    /// the source says it (#162 F3), as `set_prism` is an extrusion's.  False for a solid that is
    /// not one, or no turn.
    pub fn set_turn(&mut self, i: usize, degrees: f64) -> bool {
        let Some((how_far, sense)) = turn_of(degrees) else { return false };
        let set = self.redefine(i, |d| match d {
            SolidDef::Revolve { sweep, sense: s, .. } => {
                *sweep = match how_far {
                    None => Extent::whole(),
                    Some(d) => Extent { text: crate::vocab::num(d), value: d.to_radians() },
                };
                *s = sense;
                Some(())
            }
            _ => None,
        });
        if set.is_some() {
            self.shape_epoch = self.shape_epoch.wrapping_add(1);
        }
        set.is_some()
    }

    /// Move one end of a turn that starts off its face where it stands, to `degrees` from the face
    /// (positive right-handed about its axis) and the other end kept — `set_prism_end`'s twin
    /// (#162 F6).  False for any other solid, for an end put on the other or past it, and for a
    /// turn made more than whole.
    pub fn set_turn_end(&mut self, i: usize, end: End, degrees: f64) -> bool {
        let Some(t) = crate::solid::defined::turned(self, i) else { return false };
        let mut ends = t.ends;
        ends[match end { End::From => 0, End::To => 1 }] = degrees.to_radians();
        let far = ends[1] - ends[0];
        if !(far > 0.0 && far <= std::f64::consts::TAU + 1e-12) || !far.is_finite() {
            return false;
        }
        let set = self.redefine(i, |d| match d {
            SolidDef::Region { terms, .. } => match &mut terms.first_mut()?.shape {
                super::RegionShape::Swept { roll, .. } => {
                    *roll = ends.map(|a| a / t.ratio);
                    Some(())
                }
                _ => None,
            },
            _ => None,
        });
        if set.is_some() {
            self.shape_epoch = self.shape_epoch.wrapping_add(1);
        }
        set.is_some()
    }
}

/// A turn said as signed degrees, positive right-handed about its axis, as the language says one:
/// how far in degrees — `None` for a whole turn, at 360 or past it, which a revolution writes as
/// no `sweep:` — and which way.  `None` for no turn at all.  The one reading, shared by the
/// preview (`Sketch::set_turn`) and the edit (`edit::set_turn`).
pub fn turn_of(degrees: f64) -> Option<(Option<f64>, Sense)> {
    if !degrees.is_finite() || degrees == 0.0 {
        return None;
    }
    let sense = if degrees < 0.0 { Sense::Cw } else { Sense::Ccw };
    Some(((degrees.abs() < 360.0).then_some(degrees.abs()), sense))
}

/// **A turn over an interval of its roll, as the evaluator's sweep** (#737, #747): `(from, to)` in
/// radians, one end of it nothing — turned how far from where the face is drawn, and which way:
/// the way the interval runs from nothing, `Sense::Cw` for an end below it.  A whole turn is
/// exactly `TAU`.  `None` where neither end is nothing, or both are.  The one reading, shared by
/// the elaborator's `std.solids.Revolution` and a set recognised as one (`solid::defined`).
pub fn turn_between(from: f64, to: f64) -> Option<(f64, Sense)> {
    use std::f64::consts::TAU;
    let (lo, hi) = (from.min(to), from.max(to));
    let (sweep, sense) = match (lo == 0.0, hi == 0.0) {
        (true, false) => (hi, Sense::Ccw),
        (false, true) => (-lo, Sense::Cw),
        _ => return None,
    };
    Some((if (sweep - TAU).abs() < 1e-12 { TAU } else { sweep }, sense))
}

/// How far off its profile's plane a revolution's axis may lie and still be read as in it: a
/// direction's sine, and a place's distance over the drawing's reach.  Coarser than `views`'
/// `ON_PLANE`, which judges held datums: this one judges an axis a solve may have placed.
const AXIS_IN_PLANE: f64 = 1e-7;

impl Sketch {
    /// A revolution's axis in its profile's own plane coordinates, from and toward: a line's two
    /// points as drawn there, or an axis's foot and one unit along it, projected — `None` where
    /// an axis does not lie in the plane (a line is held to it by membership, at elaboration).
    pub fn revolve_axis(&self, face: u32, axis: EntRef) -> Option<((f64, f64), (f64, f64))> {
        match axis.kind {
            EntKind::Line => {
                let l = self.lines.get(axis.i())?;
                Some((self.point_xy(l.p1 as usize), self.point_xy(l.p2 as usize)))
            }
            EntKind::Axis => self.axis_in(self.faces.get(face as usize)?.plane, axis.i()),
            _ => None,
        }
    }

    /// Axis `ax` in plane `plane`'s own coordinates (`None` the page), from its foot toward one
    /// unit along it — `None` where it does not lie in the plane.
    pub fn axis_in(&self, plane: Option<u32>, ax: usize) -> Option<((f64, f64), (f64, f64))> {
        use crate::space::{add, dot, normalised, sub};
        let x = self.axes.get(ax)?;
        let value = |q: [u32; 3]| q.map(|q| self.params[q as usize].value);
        let (d, a) = (value(x.d), value(x.a));
        let basis = match plane {
            Some(p) => { self.frames.get(p as usize)?; self.basis(p as usize) }
            None => crate::plane::Basis::page(),
        };
        let n = basis.normal();
        let unit = normalised(d)?;
        if dot(unit, n).abs() > AXIS_IN_PLANE
            || dot(sub(a, basis.o), n).abs() > AXIS_IN_PLANE * self.extent() {
            return None;
        }
        Some((basis.view_coords(a), basis.view_coords(add(a, unit))))
    }
}
