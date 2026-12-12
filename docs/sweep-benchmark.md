# Fitted sweeps on BRepBench

The default sweep operations keep their accuracy requirements. Call
`cad_kernel::sweeps::fitted` or `fitted_cut` to request a fit at a
specified section spacing. The [contract](contract/generating.md)
describes what the spacing controls. A fit can round corners, change
thin features and miss the published area or volume tolerance.

## Method

* Compare the parent branch at `1b4f89da` with this change. Build
  `cad-kernel` with `cargo build -p cad-kernel --profile test` and
  link the same optimized Rust runner in both runs.
* Select all 107 cases tagged `solid-sweep` at BRepBench `134de7f`,
  including the CNC and scale groups. Use the public cases, a 60 s
  runner limit, the harness's 30 s STEP measurement limit and its
  fallback grading. The harness locked `swept/tumbling-benchy` behind
  `integration/benchy`. There is no adapter for the locked case.
  In both runs use the example in this repository for
  `tapered-thread-turned-once-in-mesh`.
* Compare each uncompressed STEP file by SHA-256. Cache measurements by
  file hash and omit the untimed picture generation on the second run.
  A model can finish exporting inside 60 s and still time out when
  the harness asks for a second build after STEP measurement fails.
* The suite timings are single observations on a shared four-CPU
  allocation. Other compilation and tests ran concurrently during
  parts of both runs. Use the paired single-core measurements below
  to assess the effect on individual cases.

## Default paths

Every grade stayed the same across 107 cases. Each run had 89 passes,
9 builds without published targets, 2 refusals, 6 timeouts and 1 locked
case. The hypoid and spiroid gears timed out on the initial run.
Four exported crossed torus cases timed out in fallback grading
(difference, intersection, union and reverse). The standalone STEP
measurer reported a broken loop on a surface for these four baseline
files even with the measurement deadline removed.

Both runs exported 102 STEP files. 101 matched byte for byte, including
all the torus sweeps. The one change was the fitted tapered thread.
The time search now brackets minima at the ends of blocks of poses.
The largest change among corresponding STEP Cartesian points was
0.000779 mm or less at a section spacing of 0.6 mm. The face count
remained 12,968. Volume changed from 4,162.577278 to 4,162.577262 mm³
and area from 3,494.544281 to 3,494.544179 mm².

For the 102 paired exports, CPU time totalled 1,199.1 s before and
1,187.0 s after. Wall time totalled 565.8 s before and 623.1 s after.
Background work was paused during the second run's long torus cases.
There is no evidence of a general speedup at the default accuracy.

## Single-core repeats

Pin one runner at a time to the same logical CPU and rotate the build
order. The table gives the median process CPU seconds across three
builds and STEP exports per entry. All six default exports per case
had the same hash. The small default differences are indicative given
the sample size and background load.

| Case | Parent | Updated default | Optional fit |
| --- | ---: | ---: | ---: |
| Ring carried along a spline | 3.958 | 3.688 | — |
| Bull nose along a looping spline | 3.125 | 2.821 | — |
| Tumbling torus | 12.990 | 12.987 | 3.006 |
| Crossed reverse | 34.764 | 34.012 | 6.552 |

## Optional fits

A second local runner requests the fitted operations on the same tools
and motions. Its results are separate from the default results above.
The ordinary tumbling torus uses spacing 0.16. Its variants use 0.55
times the tube radius. The gear uses the example's spacing of 1.1 mm.
Times in seconds include STEP export. A BRepBench `built` verdict
means the case has no published target to check against.

| Case | Original | Optional fit | Fit verdict |
| --- | ---: | ---: | --- |
| Spiroid gear | timeout at 60 | 17.89 | built |
| Tumbling torus | 8.20 | 1.67 | built |
| Crossed forward | 9.01 | 4.75 | wrong area and volume |
| Crossed reverse | 16.61 | 2.81 | built |
| Full turn | 40.30 | 17.35 | built |
| Half turn | 11.03 | 6.82 | wrong area and volume |
| Near orthogonal | 44.48 | timeout at 60 | timeout |
| Near orthogonal, thick | 25.94 | 30.00 | disconnected boundary refused |
| Thin | 29.19 | <0.01 | grid budget exceeded |

The ordinary and full-turn torus fits exceed their baseline volumes
by 0.079% and 0.046% respectively. The fitted gear measures
19,105.96 mm³. Independent integration of the tooth intervals gives
about 19,125 mm³. These checks cannot establish local accuracy at the
tooth tips or roots. To reproduce the gear check, from `rust/` run

```sh
cargo test -p cad-kernel --test kernel -- a_full_gear_cut_agrees_with_polar_integration --include-ignored
cargo run --release -p cad-kernel --example spiroid_face_gear -- gear.step 1.1
```
