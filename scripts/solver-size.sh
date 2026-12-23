#!/bin/bash
# What the solver links without its evaluator of solids: `scripts/solver-size.sh`.
#
# `gcs-core` with `default-features = false` is the constraint solver alone (`solid::EVALUATES`).
# Nothing of the evaluator is compiled out; every way into it is a constant refusal, and the linker
# drops what no call can reach.  So one unguarded call brings the whole B-rep kernel back into every
# program that only solves constraints, and no test notices, since the answers are the same.  This
# builds the smallest such program (`gcs-core/examples/solve_only.rs`) and fails where the kernel
# has come back: it links about 0.2 MB of it (vectors, linear algebra, JSON), 1.6 MB with one way
# in left open, and 17 MB with all of them.
#
# The build is the test profile's (no link-time optimisation), so it shares what
# `cargo test --no-default-features` compiled, and what is dropped is dropped by the guards alone.
# It reads GNU `nm`: run it on Linux.
set -euo pipefail

LIMIT=500000   # bytes of cad-kernel, code and data
cd "$(dirname "$0")/.."
cargo=${CARGO:-cargo}
$cargo build --manifest-path rust/Cargo.toml --profile test -p gcs-core --no-default-features \
    --example solve_only
bin=${CARGO_TARGET_DIR:-rust/target}/debug/examples/solve_only

work=$(mktemp -d); trap 'rm -rf "$work"' EXIT
# address, size, kind, name: the sizes summed by the crate a symbol is named under
nm --radix=d -S -C "$bin" | awk 'NF >= 4 && $3 ~ /^[a-zA-Z]$/' > "$work/symbols"
of() { sed 's/^\([0-9]* [0-9]* .\) </\1 /' "$work/symbols" \
    | awk -v c="$1::" 'index($4, c) == 1 { n += $2 } END { print n + 0 }'; }
kernel=$(of cad_kernel); solver=$(of gcs_solve); language=$(of gcs_core)
all=$(awk '{ n += $2 } END { print n + 0 }' "$work/symbols")
echo "linked: $all bytes of code and data:" \
    "gcs_solve $solver, gcs_core $language, cad_kernel $kernel"
# a program that links the solver at all has it here: a build whose symbols are stripped, or named
# some other way, would otherwise measure nothing and pass
[ "$solver" -gt "$LIMIT" ] || { echo "no symbols of the solver to measure in $bin" >&2; exit 2; }
if [ "$kernel" -gt "$LIMIT" ]; then
    echo "the B-rep kernel is linked again ($kernel bytes, $LIMIT allowed); its largest:" >&2
    sed 's/^\([0-9]* [0-9]* .\) </\1 /' "$work/symbols" | grep ' cad_kernel::' \
        | sort -k2,2nr | sed -n 1,12p | cut -d' ' -f2,4- >&2
    echo "some way into the evaluator is not behind \`solid::EVALUATES\`" >&2
    exit 1
fi
