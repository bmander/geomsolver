# Brief for the engineers on the rear axle

(For the length of the job. The lead takes this file out when the units are put together.)

You own ONE unit of a car's rear axle, drawn in Solvent, this repository's geometry language. Four
other engineers are drawing the units beside yours at the same time, each in a Claude Code session
of their own on a machine of its own. You share nothing but git and messages. The job also tests how
well Solvent lets people work in parallel against an interface, so how you got on is a result too.

## Messages

- The lead's session is `session_01WATBq3u6XtLGAhsAHkLX42`. Write to it with the `send_message` tool of
  the `claude-code-remote` server. Load it with ToolSearch if it is not in your list. Plain output in
  your own session is read by nobody.
- Begin each message with `[<unit>]` and its kind: `DESIGN`, `CHANGE`, `QUESTION` or `DONE`.
- `DESIGN`, once, as soon as your design table stands and before you draw the detail: main sizes, the
  concept in three lines, the room you take, what you assume of your neighbours. Under 200 words.
- `CHANGE`, when the contract is wrong, silent or cannot be met: the exact change to `layout.sv`,
  `ports.sv` or the README's joint table, and the numbers behind it. Take the most sensible assumption
  and go on working: don't stand idle waiting.
- `QUESTION`, when you need to know something of a neighbour's unit. The lead asks or answers.
- `DONE`, your report, below. Then stop: the lead writes back if something does not fit.
- Messages from the lead arrive as turns in your session. If one says the contract changed, run
  `git fetch origin claude/blissful-einstein-86e7yh && git merge --no-edit FETCH_HEAD`, and check your unit again.

## Where

- Your branch is the one your session was set up with. Commit and push there, and nowhere else: about
  once at the design table, and when a part of the unit stands, so that work is not lost. No pull
  request, no issues, no comments on GitHub.
- Write only in `rust/examples/rear_axle/<unit>/`. Scratch files go in your scratchpad.
- Everything else is the contract or another's: `layout.sv`, `ports.sv`, `skeleton.sv`, this folder's
  `README.md` and all of `differential/` belong to the lead. Don't edit them, and don't fetch another
  engineer's branch.

## Read first

1. [README.md](README.md): who draws what at each joint and the room you have. Then `layout.sv`,
   `ports.sv` and `skeleton.sv`.
2. `docs/solvent-primer.md`: the language. Write from it.
3. `rust/examples/differential/`, the standard of detail and style: `dims.sv`, `parts.sv`, `case.sv`,
   `tapered.sv`, `housing.sv` (how a casting is rounded), `unit.sv`, `fits.sv`, `README.md`.
4. `rust/lib/std/*.sv`, the library: bearings, seals, splines, threads, retaining rings, rounds, ports.

## What to deliver

- `dims.sv`: the design table. Each number once, derived where it can be, with claims that hold it to
  its duty by hand calculation: stress, bearing life, critical speed, fits. Name the source of a
  catalogue's dimensions. Where a number is not confirmed, a comment says it is assumed.
- `parts.sv`, and at most two more modules: the parts. AT MOST 4 modules in all, because a document may
  link only 64.
- `unit.sv`: the component named in the README, with exactly those formals. In it every part is placed,
  with `claim ... clear(...)` for what moves past what and `claim ... touches ...` for what seats on
  what.
- `<unit>.sv`: a small document: the skeleton, your component on its ports, and for the faces you seat
  on the neighbour's own part where it is cheap (`differential.parts` has `Companion`, `StubShaft` and
  `Bush`), so that your claims are judged against the real face. Never build `differential.unit`, its
  `Housing` or its `Case`: they take minutes.
- `<unit>.svd`: the parts' colours and one sheet, as `differential.svd` has.
- `README.md`: what it is, the design and the numbers it is sized by, and what is not drawn as it is
  made. Plain and short.
- The detail the differential has: real bearings with rings, rolling elements and cages, seals,
  retaining rings, splines, bolts with heads, chamfers and fillets on turned parts, draft and rounds on
  castings, real fits.

## Rules

- `.sv` holds geometry, constraints and claims only. Colours, views and sheets go in `.svd`.
- Modules by their full path: `use rear_axle.<unit>.dims (...)`. Every document you open says `use std`
  itself: without it a re-exported group can be refused (E103, a compiler fault).
- Lines of at most 100 columns, by hand, no formatter. Comments say why, in short words.
- `--lint` is clean (no W201 to W207), solved, DOF 0.
- The whole unit builds in about two minutes or less. A part used twice is one component placed twice;
  many bolts are one solid copied (see `repeat` in `differential/unit.sv`).
- The network may be used for catalogue dimensions. Send nothing about the user or the project.

## Tools

- `make solventc` builds the compiler, `build/solventc`. It takes about ten minutes from nothing: start
  it in the background before you read. You need no other build and no cargo tests.
- `build/solventc FILE.sv`, with: `--no-check --no-diagnose` (fast), `--lint`, `--png P --view 35,25`,
  `--section 'y=0mm'`, `--hide A,B`, `--solid NAME --step P`, `--step-assembly P`, `--interference`,
  `--progress --timings`. Draw one part at a time.
- Look at your pictures. Rounds that stop short and parts inside parts are seen no other way.
- OpenCascade checks a STEP: `pip install cadquery-ocp` in a virtual environment in your scratchpad, then
  `STEPControl_Reader`, and `BRepCheck_Analyzer(solid).IsValid()` for each solid.

## Before DONE

1. `<unit>.sv` solves, DOF 0, lint clean, no errors or warnings, and every claim holds.
2. `--interference`: no two parts share material. State any you leave, and why.
3. `--step-assembly` is written and every solid in it is valid in OpenCascade.
4. Pictures looked at, whole and sectioned.
5. Committed and pushed.

The `DONE` message, under 500 words, facts only: the branch and its commit; what was drawn (bodies, mass,
main sizes); the result of each check with its numbers, and anything failed, skipped or assumed; what
your neighbours must know; and FRICTION: for each thing in Solvent that helped or stood in the way of working
as a team or as a module, what you tried, what happened (the exact error) and what you did instead, told
apart as language, library, compiler fault or contract. Keep the smallest reproduction of a fault in
the message itself.
