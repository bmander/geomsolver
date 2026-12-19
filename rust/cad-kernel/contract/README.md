# The kernel's contract

The rules `cad-kernel` is held to, a file a layer of the kernel. **Before changing a module, read
its layer's file**: every rule there is a heading that states it, and the line under the heading
names the tests that hold it. When a change adds or alters a rule, edit the layer's file, and add
a row here only for a new file.

| file | covers | read when you touch |
|---|---|---|
| [geometry.md](geometry.md) | curves and surfaces: their kinds, parameters, feet, enclosures, nets and fits, and their images under an affine map | `geom`, `nurbs`, `affine`, `enclose`, `plane2`, `cubic` |
| [topology.md](topology.md) | the B-rep itself: faces, edges and their uses, pcurves, seams and poles, tolerant topology and the tolerance passed in with its named reaches, sewing, the solids built from profiles, and what is measured of them | `topo`, `tolerant`, `sew`, `build`, `props`, `pattern`, `planar` |
| [intersection.md](intersection.md) | where surfaces, curves and points meet: closed forms, traces and marches, touches, certified roots, and a point read against a face | `ssi`, `query`, `meeting`, `zero_set`, `util::isolate`, `util::interval` |
| [booleans.md](booleans.md) | the arrangement of two solids into a cell complex and the selection from it, flush faces, slivers, and a solid cut by a plane | `boolean`, `complex`, `flush`, `sliver`, `section` |
| [rounds.md](rounds.md) | rounds and chamfers: the rolling ball, runs, corners, spills, a radius that varies | `fillet`, `rounds`, `spill`, `corners` |
| [offsets.md](offsets.md) | a solid grown, shrunk, shelled or thickened, faces drafted, faces deleted | `offset`, `draft`, `defeature` |
| [meshing.md](meshing.md) | the mesh of a B-rep, to a measured sag | `mesh` |
| [step-written.md](step-written.md) | the file the kernel writes: what it states, its curves and pcurves, its tolerance | `step`, `step_check` |
| [step-read.md](step-read.md) | the file the kernel reads: read correctly or refused by name, the corpus and its mutants | `step_read`, `step_file` |
| [kernel.md](kernel.md) | what the crate is and how it is released, its public surface, its modules, its errors, its work on threads, its exact predicates and what is proved of them and of a cubic's chord, the recipe and solid graph it builds from, and its plan's rungs | `lib.rs`, `error`, `util::predicates`, `util::proved`, `recipe`, `graph`, `plan`, `api.txt`, or the release |

Swept solids — trajectories, contact under a motion, the swept roads (`swept`, `trajectory`,
`contact`) — are not here yet: their rules are geomsolver's
[`docs/contract/generating.md`](../../../docs/contract/generating.md). What the solver makes of
the kernel (`brep::sweep`, `brep::export`, which kernel an export uses) is the solver's,
[`docs/contract/brep.md`](../../../docs/contract/brep.md).

## How a rule is written

- **Its heading states it**, as a sentence a reader scanning the headings can hold the code to.
  The text under it says how the rule is kept: the function, the constant, the bound, and what
  is not read yet.
- **Its `**Gate:**` line names the tests that hold it**, `module::test`. A name stands for a test
  of this crate's suite (`tests/`, `cargo test -p cad-kernel`, no solver built); the names after
  "in the solver's suite" are tests of geomsolver's `rust/gcs-core/tests`, where the case that
  holds the rule is a Solvent document or needs the model to reach the kernel. A rule no test
  holds says `none yet`: a debt stated, not a gate. A rule held by what is no test — a type, the
  release's workflow — says `no test` and what holds it.
- **The form is itself gated**: the suite's `contract::` test reads these files and fails a rule
  with no gate line, and a name that is no test of this suite; the solver's suite holds its half
  (`kernel_contract::`).
- **An issue number (#n)** says where a rule came from; the issues are geomsolver's.
- **History is not a rule.** What a case read before its rule held — a defect, its measurements, a
  time before and after — is in [history.md](history.md), under the rule's heading, or in the
  issue. A rule's text says what holds now.
