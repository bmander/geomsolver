# Numbers: expressions, units and unknowns

Part of the [contract](../../CLAUDE.md) the code is held to. Read it when you touch `expr.rs`,
`units.rs`, `param`, or a dimension's text. An issue number (#n) or a spec version ([0.n], see the
[language changelog](../solvent-changelog.md)) says where a rule came from.

- A dimension's number may be an *expression* (`expr.rs`): `Arg::Expr { text, value }` in a
  `Length`/`Angle` slot, `value` in arg units (radians) for the kernels, `text` as written
  (degrees).  An expression defines no name ([0.41]): the source names a number (`w := 80`)
  and the flattener writes it in, and a name a text still reads is a free variable (below).
  `expr::evaluate` works the document's expressions out in document order, reporting per
  expression what it reads and its error.  One that cannot be computed keeps its last number.
  Trigonometry is in degrees.
  A mixed fraction — `3 1/2` — is one `Num` from the tokenizer (`31/2` and `1/2` are divisions),
  and so is **a fraction of a unit** (#1056, [0.232]): whole digits, `/` and whole digits written
  tight with a unit straight after — `3/16"` is three sixteenths of an inch, not 3 ÷ 16", a
  `Length^-1` a definition took and only its use refused — and feet and inches take one (`1'
  1/2"`).  `expr::parser::fraction` is the one reader of both fractions.  `3 / 16"`, `3/16.5"` and
  `w/16"` stay divisions.  **What is one literal is the expression tokenizer's alone**: the
  measured claim's parser, which splits a text around its measurements, asks it where a literal
  ends (`expr::literal_len`, from `m_number`), so `length(p) / 1" * 3/16"` is the measurement
  times the literal.  `tests/expr.rs`'s `a_fraction_of_a_unit_is_one_literal`, `tests/claim.rs`'s
  `a_fraction_of_a_unit_in_a_measured_claim_is_one_number` and
  `tests/units.rs`'s `a_fraction_of_an_inch_is_three_sixteenths` are the gate.
  `expr::literal` claims neither; `expr::notation` marks each notation, so `arg_text` prints it
  as written where a *formula* prints text and value (`h = w * 2 = 80`).  A **callout carries the
  expression** (`io::dimension_text`), a `param` included: the flattener settles `distance(w)` to
  `100`, so the spelling is read back at the argument's span into `Constraint::written`
  (`program::relations::written`), presentation only, dropped by any write of a number — at the
  root and in a same-file component body (`design.module`).  **A component's number that is one of
  its formals alone is the call's** (#143, `Program::calling`): drawn as the root's call writes the
  argument (`Ring(o, r: w)` draws `R w`), whatever file the component is in and whatever kind it
  is (a set family too), as the number where the call leaves it to its default; and
  `edit::set_dimension` writes the argument there, or the line the name it reads is defined on.
  A formula over the formals, a nested instance and a block's copy are refused with the cause
  (`tests/edit.rs`, `a_dimension_given_through_an_argument_is_the_arguments`).  A module's body and a block copy draw
  the number; `program::relations::repeated` marks later copies drawing the same label
  (`Constraint::repeated`), left out of the full layout, drawn when requested by id.
  `expr::set_dimension` is the one write path for text (a bare number becomes `Arg::Num`, angle
  converted — the app converts nothing); `Sketch::add` and `io::from_json` evaluate;
  `Sketch::set_constraint_num` writes a number and re-evaluates when it dropped an expression.
  Documents save `{"expr", "value"}` and accept a bare string; binding records keep the number in
  `args`, the text under `exprs`, and proxies `sync()` before handing out a value.
- **Every number has a dimension, and it is checked** (`units.rs`, Solvent §3.3).  Five bases,
  **length** and **angle** for a drawing and **mass**, **time** and **current** for a design
  table's figures (#311, [0.98]), with *rational* exponents (`sqrt` halves one).  No slot
  (`SpecKind::dim()`) is of the last three, so a figure reaches a constraint only over its unit
  (`torque / 1Nm`); their numbers are kg, s and A with lengths in the document's unit, so
  `Units::convert` divides a unit's `per` by the document's length once for each power of length
  it carries, and a figure over its unit is the same number in every document.  `Dim::name`
  spells the powers and the SI unit where one is that dimension (`Length^2·Mass·Time^-3 (W)`);
  `Dim::number_text` writes the bases in `kg`, `s` and `A`.  A unit is a suffix only (`V` is a
  name), and there is no `h` or `min`.  `tests/units.rs`'s design-table section is the gate.
  **A quantity is a type** ([0.244], #323): `units::Quantity` is one table of a type's word, its
  dimension and the SI unit it is read in, so what `Ty::Quantity` checks and what `Dim::name`
  says cannot drift apart — a new one is a row there, and the parser, the palette's words and
  make component's formals read it.  A dimension two words share (`Torque`, `Energy`) is named by
  the first row, the check being the dimension's and never the kind's.  A quantity is no unknown:
  left out of a call, seeded, or an input with no value, it is E040 (`values::never_unknown`).
  `tests/units.rs`'s `a_formal_is_typed_by_its_quantity`, `a_quantity_is_no_unknown` and
  `a_quantitys_word_and_unit_are_one_row` are the gate.
  **A material's properties are the one place a pressure and a density are asked for** (#510 P3,
  [0.165], `Dim::PRESSURE`, `Dim::DENSITY`), and there a bare number is refused rather than
  read in the document's unit (`model::Property::read`; the rule is
  [analysis.md](analysis.md)'s).  `Units::to_si` moves a value from the document's units to SI
  by its powers of length alone.  `*` and `/` derive,
  `+` and `-` demand agreement, `^` takes a whole power on a dimensioned base, and the result is
  checked against its slot (`SpecKind::dim()`).  **A power after a literal of one unit is the
  unit's** (#905, [0.231]): the tokenizer keeps what a literal's number is a number of
  (`parser::Of`), and `Parser::power` reads `10mm^3` as `10 * (1mm)^3`, so a volume is written
  as the report reads it (`42000 mm^3`) and `(10mm)^3` is the cube; a bare number's power and a
  name's (written in bracketed, `(10mm)`, by `flatten::values::substitute_in`) are the whole
  value's, and a power after feet and inches, two units, is refused.
  `tests/expr.rs`'s `a_power_after_a_unit_is_the_units` and `tests/measured.rs`'s
  `a_volume_is_written_as_the_report_reads_it` are the gate.  `Aff` carries the dimension beside the value.
  **A number an entity owns is checked wherever it is given** ([0.377]): `program::member_takes`
  holds a member to what it is (a coordinate, a radius and a joint's advance a length, its ratio a
  plain number, a direction's components no angle), and a `fix` (`fixed_number`), a `hint`
  settled in the flattener (`settle_seed`) and one read off geometry (`program::entities`'s
  `seed_eval`, a place's `by:`, `turn:` and `bearing:` with it; along a path `by:` is of the
  path's own run, and asked nothing) all ask it, as a slot does, by `Dim::require`.
  `tests/units.rs`'s `a_coordinate_given_is_checked_against_what_it_is` is the gate.
  **So is a contact's place, a trace's interval (`CurveSpec::runs`), a count and an index**
  ([0.380], [0.397]): a settled seed keeps what its text
  was (`syntax::Arg::Seed`'s `dim`), and `constraints::place_dim` says what the slot takes — what a
  curve or a traced curve runs over, a plain number along a line, an arc or a spline, an angle under
  a motion, a meshing's `lag` one too — on the sheet, in a trace and in a traced body alike; the
  ends of `t in (a, b)` are asked it by `relations::place_number`.  A number written for a word whose
  kind has no slot for one, and a second for one that has, is E040 (`Written::assemble`), never
  dropped.  The gate is
  `a_plain_number_is_asked_for_and_a_unit_refused`.
  **A document's unit names its bare numbers and nothing more** (#61 §3): with each length carrying
  its unit, the library's documents say and solve to the same under `unit mm` and `unit in`
  (`tests/unit_law.rs`).  A drawing with a freedom left may rest elsewhere, since a step weighs a
  length against a direction.
  **A part's file keeps its own unit** (#61, [0.383]; `gcs-core`'s `own_units`, the kernel of it
  `expr::home`).  Where the drawing and the files it uses name more than one unit, and only there,
  each expression is written before anything reads it as said in its file, `#unit.mm.120(…)`
  (`own_units::said`, over the object schema), a mark no source spells and no message shows
  (`numbers::shown`).  A plain number so carries the files it came from (`Aff::home`) through
  arithmetic, a name and a text written for another; what has a dimension carries none.  **A slot
  taking a number reads it by `Aff::taken`, never by `Dim::require` and `as_dim`**: a plain one
  taken for a length is of the unit of the file it *stands* in, and is refused where it holds one
  of a file in another unit, naming it and its line.  A text kept past the elaborator, where
  nothing knows a file, is said whole by `expr::explicit` (`own_units::kept`), `(2 * r) * 1mm`.
  A number a word's use gives is the use's file's wherever the word's body is (`Aff::given`).
  `tests/part_units.rs` holds each of these, and `tests/unit_law.rs` a quarter of the library: one put
  whole in a part's file in millimetres, every slot it fills with a bare number a part's, is the
  same drawing used from one in inches.
  **A number is checked wherever it is stated**: a set's body bounds its point and is no row, and
  an interval's high end is no row's number, so `program::regions::of_slot` asks of each what the
  solve's reading asks of a row's (`units::a_set_and_an_interval_take_a_length_as_a_row_does`), and
  says of one that mixes two what it says of a row's (#1970: `in: (1mm, 3mm + 2deg)`).
  **So is a bound on measurements** (#1952, `Measured::dimension`): a measurement is what it
  measures, `+` and `-` demand agreement, a product and a quotient are what they come to, and the
  two sides are one dimension (`la * distance(p, a) + lb * distance(p, b) >= la * lb`, an area each
  side).  A side that measures nothing is a *slot* of the other's dimension, which a plain number
  fills in the unit of its file (`distance(p, o) <= 3`); beside a measurement it is an *operand*,
  and does not mix (`distance(p, o) + 3 <= 40mm` is E103).  Asked where the set is written, used or
  not (`Says::measured`), and again where the bound is made a region's term (`regions::measured`).
  `tests/set_mistakes.rs` is the gate.
  **A traced body's numbers are checked alike.**  They are tapes, which carry no dimension, and
  their names have no value yet, so each is asked what it is before it is compiled:
  `expr::dimension`, `eval`'s rules over dimensions alone, its names as the component declares
  them and a coordinate or a radius a length (`program::curves::Dims`), for a computed point, a
  dimension, a seed, a stated place and a rate's component (a length over what the body runs
  over).  Only where it takes a number to say, `t ^ n` over a length, is nothing said.  **A
  mistake of the body's own is said in its own code** (#1952): what the expansion refuses carries
  the code it has where the body is drawn, a relation of kinds it does not relate is E040, and E103
  is what only a curve refuses; it is said once however many curves are of the body
  (`curves::refused`).
  `tests/traced_dimensions.rs` is the gate.
  **The asymmetry between `Dim::fits` and `Dim::agree` is the design.**  A *context* (a slot, a
  function's argument) may take a bare number; two *operands* may not mix: `90 / N + ivp` is an
  error, `90deg / N + ivp` the answer.  A **name** is worth a number (`w = 80` in a Length slot
  does not make `w` a length); a literal's unit and a formal's declared `Ty` *do* travel, so the
  formal catches `x := w + phi` after `flatten::settle` substitutes a parameter away.
  A literal's unit is converted **to the document's own** by the tokenizer (`expr::parse_in`
  takes `Units`): `unit in` names it, and **without one it is millimetres** ([0.93]) — a suffix
  converts and a geometry read is a `Length`, exactly as under `unit mm`.  `Units::stated` is
  whether a line said so, and is all that is written back (`io` saves `"unit": null`,
  `lift::to_program` prints no line), so a document gains no `unit` it did not have; every
  consumer of the ratio (`cad::millimetres`, glTF, paste) reads `Units::mm_per`, so an unstated
  document exports, measures and pastes as millimetres.  **Feet-and-inches is
  one literal** — `1' 6 3/16"` — so there is **no string literal** (`"` is the inch mark, a `Str`
  argument and a raw branch key are bare words).  `pi` is dimensionless and `tau`/`turn` a
  **turn**, so `tau == 2 * pi * 1rad`; radians are written `* 1rad`, not `* 180 / pi`.  Storing
  the unit costs the solve nothing, and `graft::paste` converts between documents' units
  (`Sketch::rescale`, written out by kind: a `Param` cannot say it is a length; a free curve's
  length with them).  **A text is never converted, it is read again** in the unit it lands in, its
  numbers carrying theirs: an energy's integrand (#132) is compiled in the document's unit, which
  its definition's key states (`variational::key_of`), so a pasted curve is not left on one
  compiled in the unit it came from (`tests/catenary.rs`,
  `an_energy_with_lengths_in_it_is_pasted_between_units`).  A traced curve's component is such a
  text, and what a paste of one does about its bare numbers is [app.md](app.md)'s.
- **A number may be chosen** ([0.191]): `if(c, a, b)` (`Ast::If`) is `a` where the condition
  holds and `b` where not — a value, where `when` is a block of statements, so a number that
  differs between a block's copies is one statement.  `c` is a `when`'s `Cond`, read by
  `Parser::choice` after `if(` (in `FUNCTIONS` at arity 3, so `builtin`, the highlighter and
  the flattener's substitution know the word, but never an `Ast::Call`); `in` and `meets` are
  refused there, being what a name stands for, which is a `when`'s to decide.  `eval` decides
  it as `when` does (`Cmp::holds`, exact), before the solve: a condition reading a name that is
  or reads an unknown is refused, saying which, by the path any value that cannot be worked out
  takes (E103 for a value, W110 for a dimension, as `sin(beta)` is); a side may be one, scaled
  and offset.  **Both sides are worked out** and must agree (`Dim::agree`, as `+`'s operands:
  `if(c, w, 10)` with `w` a length is refused), so the side not taken still says its mistake.
  `deps`, `map_vars`, `measures` and `affine_in` read the condition with the sides (affine in a
  name its condition does not read).  **A tape runs no branch**: `Tape::compile` decides an
  `if` over constants as it compiles and walks the side taken; one whose condition reads a
  variable of the tape — the running formal, a bound formal (a column), the geometry — is
  refused, saying to choose where the component is called.  **A condition is no value** (#1855):
  `hit := k == 3 or k == 4` is refused where a comparison, `and`, `or` or `not` stands in a number
  (`parser::NO_VALUE`), saying where one may be written, and is a definition that did not work out.
  A text reading its name where a condition is asked (`if(hit, a, b)`, `when hit`) does not parse,
  so it is read again with the names known to have failed let stand for conditions
  (`expr::parse_named_in`, `condition_named_in`; `values::parsed`): it is quiet where that is all
  that is wrong, and says what else is.  `tests/choice.rs` is the gate.
- **A function of numbers is written out before anything is read** (#825, [0.283]; `numbers.rs`).
  `component inv(a: Angle) := EXPR` (`Component::number`) is no template: `numbers::written_out`,
  the first thing `elaborate` does, puts the body of every call where the call stands, in
  parentheses, so what may be read there is one question with one answer, the elaborator's, and no
  part count, path or tree has to leave a call out.  **It walks the object schema**
  (`archive::Wire::each`, which has no default: every `Wire` says what it holds), so a new field
  that holds an expression is reached or does not compile.  Two things writing out by hand gets
  wrong are kept: **an argument is of its formal's type** (`Ast::As`, `#as.Angle.inv.a(…)`: the
  type required, a bare number given it), and **a body's name is its own file's** — written plain
  in that file where nothing nearer hides it, and as `#file.w`, `#file2.w` elsewhere, read by
  `Walk::called_numbers`.  Neither is a name a source can spell, so **neither is ever shown**:
  `Elaborated::program` is the program as written, spans are the call's, and a text that is shown
  (a diagnosis, a claim, a callout) is the source's own, or passes `numbers::shown`.
  `tests/number_functions.rs` is the gate.
- **A value is read back, and claimed** (#596, [0.183]).  Each definition a body works out to a
  number (`ratio := teeth / 12 * 4`, a `param`, a group's member) is recorded under its absolute
  name (`t1.m` in an instance) as a `flatten::Valued` (its value and `Dim`) by
  `Walk::named_values`, never in a curve's compile over its variables (`sym`), never a hidden
  copy's (`#3.0.w`), and never one affine in an unknown, which is the solve's to give; it reaches
  `Elaborated::values`.  `Dim::reading` says one to `READING_SIG` figures in the unit it reads in
  (`Dim::read_in`): a power of length and angle in the document's unit and degrees (`144 mm^2`),
  anything with a mass, a time or a current in SI — the `SI` table's name where it has one
  (`0.0864 N·m`), its bases where not (`2 m^2·kg`) — so a figure says the same in every
  document.  `claim COND` (`syntax::ValueClaim`, told from a relation claim by
  `value_claim_ahead`: a number, a bracket, a sign or a function first, or arithmetic or a
  comparison past the first reference) is judged in the walk where it stands, once per prefix
  (`Walk::claims_judged`), by `flatten::values::claimed`: `when`'s rules for what a name may be
  (E101, E040 for an unknown or a value over one, E103, E107) and `expr::judge_in`, each
  comparison by `Cmp::keeps` (10⁻⁹ of the larger side) rather than `Cmp::holds`: two sides that
  near are one number, of which `==`, `<=` and `>=` hold and `<`, `>` and `!=` do not ([0.382],
  `tests/values.rs`'s `a_strict_comparison_does_not_hold_of_one_number`).  The verdict is
  a `flatten::ValueClaimed` in `Elaborated::value_claims`, theorem or refuted, never consuming;
  a refused one is a diagnostic and no verdict.  `tests/values.rs` is the gate.
- **A claim over measurements is judged after the solve** (#940, [0.218]).  `claim length(post)
  <= 96"` is a value claim to the parser where it opens with a measurement (`expr::MEASURES`)
  whose call's `)` is followed by arithmetic or a comparison (`value_claim_ahead`; `claim
  radius(10) rim` stays a relation, and a `claim` is never a bound on measurements), and the walk
  sends a condition that measures (`Cond::measures`) to `flatten::values::measured` instead of
  `claimed`: the numbers it reads worked out where it stands by the same rules (E101, E040), its
  sides' dimensions checked with each measurement standing in as a length or an angle (E103
  before the solve), and a `flatten::MeasuredClaim` (condition, numbers, prefix) in
  `Elaborated::measured_claims`.  `program::claimed::checked` refuses, at the end of elaboration,
  a measurement of a name that is no geometry or of geometry without the measure (E101).  After
  the solve `program::judge_measured` reads each measurement on the solved sketch
  (`program::measure_of`: a line's length, an arc's, a circle's and a curve's polyline's; a
  radius; a point–point or point–line distance; the angle of two lines' directions, all in
  space) and `expr::judge_measured` decides it by `Cmp::keeps`: **holds** or **refuted**, never
  a theorem — `report::measured_claim_text` and `measured_claims_json` (`measuredClaims`).  The
  drawing is the same with one deleted.  `tests/claim.rs`'s
  `a_claim_over_measurements_is_judged_where_the_drawing_solved` is the gate.  Of one measurement
  against a number the relation's bound says the same and can be stated too ([0.405], solver.md): a
  comparison stated outside a set is refused naming it (`regions::of_the_drawing`).
- **A distance may be measured along a direction** (#1898): `distance(a, b, along: d)`, `d` an axis
  or a line, is how far `b` is from `a` along `d`, **signed** (`Measure::Distance` of three names;
  `program::measure_of`).  A claim stands in no plane, so a bare `u` is refused with the plane's
  written.  Only between two points.  Gate: `tests/tolerances.rs`'s
  `a_direction_is_an_axis_or_a_line`.
- **A number with limits is one number, and the drawing is the one stated** (#1898, [the
  design](../tolerances-design.md)). `20mm +/- 0.1mm`, `25mm +/- (0mm, 0.021mm)`: `+/-` binds looser
  than `+`, the lower limit first, the lower below the upper, and what is stated may lie outside
  them. Only a length takes limits yet. `Ast::Within` is what is written; working out a name, an
  argument or a dimension *mints* it (`limits::Aff::minted`): a deviation `#off.NAME(lo, hi,
  stated)`, 0 in every sum, whose name is the document's own path for the number — so its readers,
  however many and through whatever formulas, read one number, and a component's own is each
  instance's. `Aff::off` carries the sum of them (`Varies`), or why it is none (a product of two).
  **`Aff::number` is `None` of a number with limits**, so a reader of one number that was not taught
  them refuses: a `when`, a count, an `if`'s condition, a coordinate fixed, an interval's upper end,
  a claimed dimension (E103, E040). A hint and a solid's size read what is stated (`Aff::stated`).
  The solve sees nothing of any of it: `Sketch::varied` keeps each dimension's sum beside its
  constraint, and `Sketch::limits` the numbers. Text a person reads never holds a deviation
  (`limits::unlimited`, `limits::drawn`). Gate: `tests/tolerances.rs`, whose
  `the_drawing_is_bit_for_bit_the_same` holds the solve to it.
- **A claim is judged at its own worst sizes, and holds only where it is proved** (#1898). A claim
  over values or measurements that reads what the limits move holds if it holds for **every** size
  within them (`limits::judge_within`): each comparison's two sides are one sum of the numbers with
  limits, so what is nearest to failing is at their ends. How a measurement varies is
  `diagnose::linear`'s to prove (solver.md); where it cannot, or where a number is read other than
  in a sum, there is **no answer, with the reason**, and never "holds". The report says the verdict,
  the sizes, what is measured there, and what the drawing as stated comes to (`report::within_text`,
  `within` in JSON). It never says "worst case": of a press fit the two claims are decided at
  opposite sizes, and an interference is no failure unless a claim says so. **What is judged at the
  drawing alone says "as drawn only"** (`report::as_drawn`): a relation, a solid, a set of faces, a
  sweep, a mass or a scenario claimed over a drawing with limits; and limits that no claim is judged
  over are named (`report::unread_limits_text`). Gate: `tests/tolerances.rs`, whose
  `every_corner_solved_again_agrees` solves each combination again as a plain drawing, along u and
  along v.
- **A claim over a set of faces is an `every` no face asks** (#993, [0.320]).  `claim every b in
  S.faces: COND` is a value claim's text (`ValueClaim::over_faces`; the notation passes it on where
  the range ends in `.faces`, and lowers `every q in a: q in b` as before).  The walk sets it aside
  (`Aside::claims`) until every set of faces is made, then reads it as a set's condition is, with no
  bound face (`Walk::claim_faces`), so what is wrong with it is said in the same words and a solid whose
  faces are not named yet is waited for.  What is kept is the one `EveryRead`
  (`Expansion::face_claims`), never judged where the drawing is seeded: `program::judge_faces` reads
  its solids at the solved pose and goes over every face, by the rule a set's own `every` is decided
  by (`EveryRead::each`, `MeasuredRead::decide`).  **It chooses nothing**: no E080 of it, no W116, no
  W120.  Refuted, it names the first face, counts the rest, and says each measurement the condition
  makes of that face, one it has none of included; over no face it holds, said
  (`report::face_claim_text`, `face_claims_json`, `faceClaims`).  Under `--no-check` one that would
  build a solid is left and said (architecture.md).  **Of a body a sweep cuts it waits for the build** (#1974), which it shares with
  the sets and the file: judged of the body as it is cut, never of the blank, and said with how near its
  fitted faces are held (`solid::faces::fitted`, `FacesJudged::within`: "read to 0.01 mm", `read_to`);
  one that does not build leaves the claim no answer, and the kernel's reason why.  Gate:
  `tests/faces_claimed.rs`, `swept_conditions::a_claim_is_judged_of_the_body_as_it_is_cut`.
- **A block's count may measure the solved drawing** (#1056, [0.289]).  `repeat ceil(length(rafter)
  / 7in) as i`, and a `cycle`'s or a `ring`'s count, is no number where the walk stands: the walk
  records the block (`flatten::Counted`: its arithmetic, the numbers it reads and the scopes its
  names are read in) and makes no copy of it, `program::counted::unread` reads the count where that
  drawing solves, and `elaborate` expands the document again from the start with it
  (`Named::counts`, kept where the faces named are cleared).  One that measures what another block
  has yet to make waits for it.  Before the elaboration ends `counted::read_again` solves the drawing
  with its copies and reads every count once more: a block's count may wait on another's, so counts
  are put right as many times as there are blocks but one, and **what still changes is refused**
  (E107), since it depends on its own copies.  A drawing that does not solve is read where it stopped
  and not again: that it does not solve is what is said.  A document with no such count pays
  nothing; one with any is solved at least twice more.  In the page a drag keeps the copies there
  are until the document is next elaborated.  **A whole number read off a solve is one**
  (`expr::whole`, 10⁻⁶ relative): the count, and the argument of `floor` and `ceil` in any text read
  after the solve.  `tests/counted.rs` is the gate.
- **A `when` over measurements is a count of one or none** (#1056, [0.290]): the same record
  (`flatten::Head::When`), read by the same two steps and refused (E107) where its own block turns
  it.  It is decided by `Cmp::stands`: two sides within the solve's tolerance are one number, so
  `length(wall) > 96in` does not hold of a wall drawn 96in long.  A condition that asks of faces
  as well is the walk's (`values::decided`), where a measurement is E107.
- **A measurement's names are read as the statement's are**: in the scope it stands in and each
  around it, a formal the geometry its call gave (`claimed::named`, `SourceMap::read_through`).
- **A swept claim's measurements are judged at its samples** (#74, [0.258]).  In a `claim every t:`'s
  body every statement is a claim (`P::in_claims`), so a comparison there is a value claim with or
  without the word, and the walk records it as a lone one's `MeasuredClaim`
  (`Walk::swept_measurement`), its place kept in `ClaimOver::measured`; `solid_claims`, which reads
  the sweep, hands it back for `MeasuredClaim::over`. `judge_measured` then reads the drawing along
  the sweep (`diagnose::Along`: stood along a declared parameter, solved again over an unknown) and
  reports the worst: refuted before unanswered before held, then the least room (`expr::rooms`,
  `expr::room`), each comparison's over the most it comes to at any sample. **Nothing in the body is
  dropped**: what is neither this nor a claim about solids is E040 (`claims::unswept`), and so is a
  measurement over a frame's roll, which moves no geometry. `tests/claim.rs`'s
  `a_swept_claim_judges_what_the_drawing_measures`,
  `a_swept_measurement_is_solved_at_each_sample_of_an_unknown` and
  `a_swept_claim_refuses_what_it_does_not_judge` are the gates.
- **The worst place is looked for between the samples** (#74, [0.367]).  The samples are a swept
  solid claim's 37 and every station of the march (`follow::stations_in`), which stand closer where
  the drawing turns faster and cost no solve; about each with less room than its neighbours
  `claimed::closer` finds the least by Brent's method.  **It is a reading and is said as one**,
  "read at N places and refined": nothing encloses a solved drawing over a stretch of its
  parameter, so nothing here is a bound
  (`a_swept_claim_finds_the_worst_place_between_its_samples`).  Claims about solids keep their 37
  poses, each a solid evaluated.
- **A swept claim's window may pass the start of a whole turn** (#74, [0.367]): of a parameter that
  runs 360° (`follow::whole_turn`), a window a turn long at most, for claims over measurements and
  about solids alike.  An instant outside the interval is the same angle within it (`follow::turned`)
  only where the drawing comes round (`comes_round`): every number of it the same at both ends, an
  angle by whole turns, and every placement whose value reads the parameter back in its pose.
  Otherwise the drawing is not had there, and why is said.  The report gives the instant as the
  window runs, 410° and not 50°
  (`a_swept_claims_window_passes_the_start_of_a_whole_turn`,
  `a_claims_window_about_the_start_of_a_turn_reads_the_solids_placed_there`).
- **The customary units are SI's definitions** (#940, [0.218]): `lb`, `lbf`, `kip`, `ftlbf`,
  `inlbf`, `psi`, `ksi`, `psf`, `mph` and `kph` are rows of `units::UNITS` like any other, the
  pound 0.45359237 kg and a pound-force that under 9.80665 m/s², read back in SI
  (`the_imperial_units_are_their_si_definitions`).
- **A line's bearing is no number, and the refusal says what is** (#46): `l.angle` read as one —
  in a definition, a claim over values or measurements, a dimension, a seed or a traced body — is
  told the relation that states it, `std.front.u angle(th) l`, whose number `th` is what is read
  (`values::bearing_read`, the one place; a text a curve compiles reaches it by
  `program::curves::unread`).  Gate:
  `relation_words::a_line_read_for_its_angle_is_told_the_relation`.
- **A value ends where its statement does** ([0.262], #904 B3): `statements.rs::value_after_define`
  reads it with the parser's one bracket scanner (`raw_until`), never by lines of the source, so a
  line's end inside brackets, a body's `}` and a trailing `hint(…)` mean to it what they mean to
  every other expression.  The text keeps its line breaks and comments, and `expr`'s tokenizer
  passes over both (`a_value_ends_where_its_statement_does`).
- **A number is named one way, and an unknown is declared** (issue #77; Solvent §3.4, §5, §6.3,
  [0.41]).  `w := 60` is a value; `param w := 60` (`ParamDecl::input`, a modifier the parser reads
  in `statements.rs::input`) marks one of the document's **inputs**, the only lines
  `examples::with_params` rewrites; `param beta: Angle hint(30deg)` with no value is an
  **unknown**: `flatten::values::params` puts `free(name, ty)` in `vals` (as `bind` does for an
  unbound formal) and records a `model::Declared` (dimension, seed) in `Expansion::unknowns` →
  `Sketch::declared`, which `expr::evaluate` reads (the seed, skipping `settle`; the declared
  dimension: a text is worked out over `expr::with_declared`, here and in the flattener's `value_read`, so
  `values::of_vals`'s `(-1 * m + 0.2mm)` — the constant in the whole's unit — reads alike
  everywhere; `check_dim`).  An unbound
  `param` states its type (`Length`/`Angle`/`Scalar`, never a quantity), takes the one keyless
  `hint(E)`; a seed on a bound one, an `Int` unknown and a module's unbound `param` are E040; `param` is refused by the
  parser inside a component (formals are its inputs) or block.  A call seeds a formal it leaves
  unbound with `InstVal::Hint` (`Wing(f, beta: hint(15deg))`), and a hint written over that
  unknown reads it at its seed ([0.90], `settle_seeds`'s provisional values; zero where it has
  none).  **A name nothing declares is
  E101** — in a dimension (`settle_text`), a pin (`settle_arg`), a dotted read nothing made
  (`resolve`, unless it is an instance's unbound formal) — and the relation is not emitted
  (`Checks::refused`), so it never reaches the expression graph as an unknown; W111 is gone.
  **In a value too** (#824): `value_read` says a name nothing in scope binds before it does any
  arithmetic (`unbound_read`: a group, a member a group lacks, or nothing in scope), never the
  dimension error the free plain number it would be read as comes to (`6mm + shieldd_top`, a
  length added to a scalar).  A definition that fails so, over a name declared or drawn nowhere
  in the program (`Walk::unanswered`; a dotted name judged by its head, `shield` of
  `shield.top`), is E101 `no such entity: …` naming it, with up to three names in scope within a
  third of its length in edits (`nearest`).  A definition that did not work out is said once,
  where it is defined: its frame of `Vals` records it (`Table::failed`), and a text reading it —
  a dimension, a claim, a `when`, a call's argument, a seed, a parameter's interval, another
  value — is refused in words marked `values::UNWORKED`, which `Walk::diagnostic` does not say; a
  statement naming it where an entity stands is quiet too (`Checks::unworked`, #318).  The
  innermost frame that binds a name answers for it and for its members (#1865, language.md, **The
  numbers in force are frames**), so a value worked out hides a failure
  further out and a failure a value.  **A number formal whose argument is no number is one**
  (#1854): said at the argument, it is no unknown of the drawing (`Walk::refuse_number`), the
  body is walked with it failed, for what else is wrong there, and a document with one is walked
  again knowing it (`Checks::unread`, `expand_faces`), so `s.w` read above the call is quiet too;
  a curve over the instance is not made (`Walk::over_unread`), and a statement naming that
  curve, or what a `when` left undecided by it would declare, is quiet.  A formal left out, or
  given an unknown, is still an unknown, and a `fix` reading it E040 (`tests/refusals.rs`).
  **A file's failures go with its constants** (`Walk::unworked_in`), so a definition reading one
  is quiet as well.  One written
  as a name alone waits until every name is known (`names_as_values`): naming what is drawn
  (`O := std.origin`, or a chain, `side := loop`, #1892), it says what that is, and that `:=` gives
  it no second name.  (`aft := -std.x` is none: it names the axis turned round, [space.md](space.md),
  #1897.)  A link past its chain (`side := loop.r`, #1908) is said by its kind and its
  own name, `r`, which is how it is read beside the chain (`Walk::link_named`); where only the chain
  is in reach, a formal's, the link is to be handed in.  **So does one
  naming a face, or a body reached through another** (#1876, `side := part.block.r`, `skin :=
  part.block`, a copy's index in the path or none): what the path past a solid names is read off
  the solid's definitions once it is made (`Expansion::named_past`, `elaborate::named_past`, `solids::Past`) — a
  face, a group of faces, a set of them or a body — and the refusal says what to write: the path
  itself, an argument, and for faces the set that is a name for them (`side := { a | a in
  part.block.r.faces }`).  A path that names neither is no number, as it was.  **A name a word
  reads is never said to be missing at the word's own line** (`Walk::missing_walks`): what a block
  or a set of faces in `std.rounds` runs over is the use's operand, said there, or a definition
  that did not work out, said where it is defined.  A
  dotted name read in a body is made absolute under `Scope::instance_prefix`.  `t == s` over an
  unknown is `Arg::Tie` seeded by the declaration (a `hint(t:)` beside it is E040 in `assemble`).
  `commit_seeds` writes each declared unknown's solved value into its `hint(…)`
  (`edit::unknown_seeds`); `to_program` declares a sketch's unknowns (`lift::unknowns`);
  `edit::set_dimension` over a dimension reading a bound root `param` writes the param's line; a
  drawing's `dimension m.w` is the first top-level dimension written `w` (`render::written_as`).
  `tests/names.rs` is the gate.
- At the **sketch level** (JSON documents, the bindings) an expression reads names and defines none:
  every name it reads is a **free variable** (`expr::Free`) — the form a declared unknown takes once
  flattened.  It is an unknown of the sketch tying the dimensions that read it.  `expr::evaluate`
  (document order; no definitions, so no dependency graph) allocates one Param per free name into
  `Sketch::free_vars` (the one table of named unknowns, a contact's shared place among them:
  [solver.md](solver.md)), retires it to `fixed` when unread — keeping the *slot*, so the parameter
  count `topology_key` ends with does not move — and rewrites every binding (`Constraint::free`, at
  most one) from scratch each run.  It runs on `Sketch::add`, `remove`, `set_constraint_num`,
  `set_dimension`, `from_json`, `report::exprs_json`; a whole document uses `Sketch::add_quiet` and
  evaluates once (`graft`, `io::from_json`), since per-add evaluation is quadratic. The tie is
  **affine in one free name** — `a`, `a / 2`, `2 * a + 5`, `value = m*a + c`, all a fixed-width
  block carries; `expr::eval` works in `Aff`, so `a * a`, `sin(a)` and two free names are errors by
  arithmetic, and an erroring dimension keeps its last number. Every `Length`/`Angle` type needs a
  *free twin* kernel (one more column, (m, c) as constants) in `CKind::free_kernel`, exhaustive;
  `every_dimension_can_be_written_free` checks it.  `params_on` appends the free column (always
  last), `consts_on` returns `[m, c]` turned by `side:`, `along:` or `sense:` (a skew distance's by
  its pinned `sign`, with the pin beside them), `kernel_id` picks the twin.  A fresh one seeds from the stated number, else by
  Newton on its row (`expr::settle`).  A free dimension is `unsupported` in `cgraph`, never jittered
  by the witness, part of `topology_key`, and joins `graft::Part`'s walk.  `expr::sync_free` updates
  the numbers shown from every seam writing parameters directly — `Sketch::set_x`,
  `graft::Part::write_back`, the wave's writes.
- **A name a dimension reads that is no number says what it is** (#1934, `Walk::no_dimension`), the one
  reading a statement's dimension and a set's are told by: that it is drawn, by its kind (`ring.center`
  is a point, not a number); that it is a **number of the geometry**, which a traced body alone reads,
  only where it is one (`has_number`: `ring.r`, `l.length`, `o.x`); and otherwise, where what it is read
  past has no such part, that nothing by that name was drawn or declared (`ring.nosuch`, E101).  A name
  drawn that is also a block's word (`ring`, `section`) is refused as any other is, and so is a built-in
  function's, which is no number until it is applied: neither is an unknown of its own making.  Gate:
  `names::a_dimension_past_what_is_drawn_says_whether_anything_is_there`.
- **A held number is a number** (#243 L1, `Sketch::held`): a face family's running number
  (`#f12.s`) and each number of the geometry a station reads (`HeldNumber::reads`, refreshed from
  its scalar first) are fixed parameters `expr::evaluate` reads as numbers of their dimension, so
  a text over one is worked out whatever it does with it (`s^2`, `sin(s)`) and no free variable is
  minted for it.  A text affine in one carries its coefficient with the dimension the two differ
  by (`flatten::values::of_vals_in`), since the number reads the name as what it is — as one
  affine in a declared unknown does (`values::Known`: `24mm - 12mm * s`, `s` a `Scalar`).  A contact
  pinned to one (`t == s`) owns its parameter (`Sketch::add`), which travels by name
  (`owned_arg`, `graft`); moving it moves every station's number at once (`solid::family`).
  **A station's number may read its given geometry non-affinely** (#243 L8): a relation word's
  argument or a component's formal written in a station that reads it (`i: (e.p1.x - from.x) *
  … / …`) is kept as text (`flatten::values::station_text`, from `words.rs` and `keep_text`)
  where an affine reading fails, each read made absolute under the *copy's* prefix — the corners
  of a block's copies stay apart — and set aside there for `refuse_dim_reads` with that key
  (`Checks::dim_reads`' fourth field), the names it already reads listed in `Checks::settled` so
  the body it is read in settles them as they are.  A dimension
  over held numbers whose unknown's coefficient comes to 0 at a station (a corner on its frame's
  axis) is that number, binding nothing (`expr::document::evaluate`).
