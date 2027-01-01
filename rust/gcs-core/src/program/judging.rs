//! **A drawing's claims that read its solids, judged a step at a time** — those about solids
//! (`diagnose::ClaimJudge`), then those over a set of faces (#993, `judge_faces`) — for a host that
//! judges them off its own thread and says between steps where the judging stands.
use super::{judge_faces, FacesJudged, SourceMap};
use crate::diagnose::{current_pose, describe_solid_claim, ClaimJudge, ClaimProgress};
use crate::flatten::FacesClaimed;
use crate::json::{object, Json};
use crate::model::Sketch;

/// The judge: a copy of the drawing at the pose it was made in, so it outlives nothing it reads.
pub struct ClaimsJudge {
    sketch: Sketch,
    map: SourceMap,
    faces: Vec<FacesClaimed>,
    solids: ClaimJudge,
    /// Whether the pose satisfies the drawing, read once for the claims over faces.
    stands: Option<Result<(), String>>,
    judged: Vec<FacesJudged>,
}

/// Every claim a `ClaimsJudge` judges, in its order — about two solids, about every two of several
/// (#1894), a curve said to lie on a face, two faces that touch (#1895), over a set of faces: the
/// statement each is and its words.
pub fn stated_json(sk: &Sketch, faces: &[FacesClaimed]) -> Json {
    let said = |stmt: u32, text: String| object([("stmt", stmt.into()), ("text", text.into())]);
    Json::Arr(sk.solid_claims.iter().map(|c| said(c.stmt(), describe_solid_claim(sk, c)))
        .chain(sk.clear_among.iter().map(|c| said(c.stmt, c.text())))
        .chain(sk.on_faces.iter().map(|m| said(m.stmt, m.text(sk))))
        .chain(sk.face_touches.iter().map(|t| said(t.stmt, t.text(sk))))
        .chain(faces.iter().map(|c| said(c.stmt.0, worded(c)))).collect())
}

/// A claim over a set of faces as a report words it.
fn worded(c: &FacesClaimed) -> String { format!("claim {}", c.text) }

impl ClaimsJudge {
    pub fn new(sketch: Sketch, map: SourceMap, faces: Vec<FacesClaimed>) -> ClaimsJudge {
        let solids = ClaimJudge::new(&sketch);
        ClaimsJudge { sketch, map, faces, solids, stands: None, judged: Vec::new() }
    }

    /// Judge the next pose of a claim about solids, the next curve on a face, the next two faces
    /// that touch, or the next claim over faces: whether every claim is now judged.
    pub fn step(&mut self) -> bool {
        if !self.solids.done(&self.sketch) {
            self.solids.step(&self.sketch);
        } else if let Some(c) = self.faces.get(self.judged.len()) {
            let stands = self.stands.get_or_insert_with(|| current_pose(&self.sketch));
            self.judged.push(match stands {
                Ok(()) => judge_faces(&self.sketch, &self.map, c),
                Err(why) => FacesJudged::unanswered(c, why.clone()),
            });
        }
        self.solids.done(&self.sketch) && self.judged.len() == self.faces.len()
    }

    /// Where the judging stands, its claims counted together.
    pub fn progress(&self) -> ClaimProgress {
        let mut p = self.solids.progress(&self.sketch);
        p.claims += self.faces.len();
        if self.solids.done(&self.sketch) {
            p.claim += self.judged.len();
            if let Some(c) = self.faces.get(self.judged.len()) {
                (p.poses, p.text, p.stmt) = (1, Some(worded(c)), Some(c.stmt.0));
            }
        }
        p
    }

    /// The verdicts so far, in the order of `stated_json`: each `report::solid_claim_json`'s,
    /// `report::clear_among_json`'s, `report::on_face_json`'s, `report::touch_json`'s, or a claim
    /// over faces' in its shape, with its statement (`stmt`) and the report's `line`.
    pub fn verdicts_json(&self) -> Json {
        let units = self.sketch.units;
        let solids = self.solids.verdicts().iter().map(|v| {
            let mut o = crate::report::solid_claim_json(v);
            o.set("stmt", v.stmt().into());
            o.set("line", crate::report::solid_claim_text(v).into());
            crate::report::as_drawn_json(&self.sketch, o)
        });
        let on = self.solids.on_faces().iter().map(|v| {
            let o = crate::report::on_face_json(units, v);
            if v.on.claim { crate::report::as_drawn_json(&self.sketch, o) } else { o }
        });
        let among = self.solids.among().iter().map(|v| {
            let mut o = crate::report::clear_among_json(&self.sketch, v);
            o.set("stmt", v.stmt().into());
            o.set("line", crate::report::clear_among_texts(&self.sketch, v).join("\n").into());
            o
        });
        let touch = self.solids.face_touches().iter()
            .map(|v| crate::report::as_drawn_json(&self.sketch, crate::report::touch_json(units, v)));
        let faces = self.judged.iter().map(|j| object([
            ("stmt", j.stmt.0.into()),
            ("line", crate::report::as_drawn(
                &self.sketch, &crate::report::face_claim_text(units, j)).into()),
            ("statement", format!("claim {}", j.text).into()),
            ("verdict", match j.holds {
                Ok(true) => "holds",
                Ok(false) => "refuted",
                Err(_) => "undecided",
            }.into()),
            ("measured", Json::Null),
            ("tolerance", Json::Null),
            ("nearest", Json::Null),
        ]));
        Json::Arr(solids.chain(among).chain(on).chain(touch).chain(faces).collect())
    }
}
