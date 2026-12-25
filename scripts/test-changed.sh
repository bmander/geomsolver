#!/bin/bash
# The tests a change can reach, run before a push: `make test-changed` (or `BASE=<rev>`).
#
# CI runs the whole fast suite on every push, and the slow tier every night (see
# docs/testing.md), so this is the inner loop's selection and not the gate.  It reads the files
# changed since the merge base with `origin/main` (committed, staged, unstaged and untracked) and
# maps each to the modules that can see it, of the two suites: the kernel's (`rust/cad-kernel/tests`,
# which names nothing of the solver) and the core's (`rust/gcs-core/tests`):
#
#   rust/<crate>/tests/<m>.rs, tests/<m>/…    that module, of that suite
#   a source file, src/<a>/<b>.rs             the core's modules naming `a::b` (or the top module of
#                                             a top-level file), and those called `b` or `b_…`; for
#                                             a private module, which no test can name, those naming
#                                             what its parent re-exports that it declares or
#                                             implements (`syntax::render_flat` for syntax/print.rs)
#   the kernel's, cad-kernel/src/<b>.rs       in its own suite as a source file of the core's is
#                                             in the core's; in the core's as `brep::b`, and its
#                                             util/<b>.rs as the top module `b`
#   a document, rust/examples/<d>.sv          the core's modules naming `<d>.sv` or `"<d>"`
#   any other file (a fixture, a doc)         the modules naming the file, if any, of both
#   rust/gcs-cli/, rust/gcs-ffi/              that crate's own suite
#   web/                                      the web suite
#
# plus each selected suite's smoke set, which is cheap and touches every layer, each module run by
# its tests' exact names.  A change to what everything is built on (a manifest, `lib.rs`, `std.sv`,
# a suite's shared helpers), or one that reaches more than half a suite's modules anyway, runs the
# whole of that suite.  `LIST=1` prints the selection and runs nothing; `FILES="a b"` selects for
# those paths instead of the diff.  Written for the bash 3.2 macOS ships: no associative arrays, no
# `mapfile`.
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"
TESTS=rust/gcs-core/tests
KTESTS=rust/cad-kernel/tests
# the smoke sets, by first segment: modules, and main.rs's own test
SMOKE="smoke examples_sv kernel_contract every_file_is_a_module"
KSMOKE="smoke contract every_file_is_a_module"
# a module path's bounds in a regular expression, BSD grep's as well as GNU's
w='(^|[^a-z_0-9])'; e='($|[^a-z_0-9])'
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

base=${BASE:-$(git merge-base HEAD origin/main 2>/dev/null || git merge-base HEAD main)}
if [ -n "${FILES:-}" ]; then printf '%s\n' $FILES
else git diff --name-only "$base"; git ls-files --others --exclude-standard
fi | sort -u > "$work/changed"

sed -n 's/^mod \([a-z_0-9]*\);$/\1/p' "$TESTS/main.rs" | grep -v '^common$' > "$work/modules"
sed -n 's/^mod \([a-z_0-9]*\);$/\1/p' "$KTESTS/main.rs" | grep -v '^common$' > "$work/kmodules"
: > "$work/selected"; : > "$work/kselected"
whole=""; kwhole=""; core=""; kernel=""; cli=""; ffi=""; web=""

# The modules of a suite whose sources match a pattern: `naming <tests> -E <regex>` or
# `naming <tests> -F <text>…`.
naming() {
    local dir=$1; shift
    grep -rl "$@" "$dir" --include='*.rs' 2>/dev/null \
        | sed -e "s|^$dir/||" -e 's|/.*||' -e 's|\.rs$||' | grep -vxE 'main|common' || true
}

# The file a module is declared in: `src/a.rs` or `src/a/mod.rs` for `src/a/b.rs`, and nothing for
# a crate's top module.
parent() {
    local d=${1%/*}
    case "$d" in */src) return ;; esac
    if [ -f "$d.rs" ]; then echo "$d.rs"
    elif [ "$1" = "$d/mod.rs" ]; then parent "$d.rs"
    elif [ -f "$d/mod.rs" ]; then echo "$d/mod.rs"; fi
}
# The names a test sees a private module by: those its parent re-exports that it declares or
# implements, or its parent's where it has none and its parent is private too, each as
# `parent::name`.  Nothing for a module a test can name by its path.
seen_by() {
    local f=$1 up stem names
    up=$(parent "$f"); [ -n "$up" ] && [ -f "$f" ] || return 0
    stem=${f%/mod.rs}; stem=${stem##*/}; stem=${stem%.rs}
    grep -qE "^ *pub mod $stem *[;{]" "$up" && return 0
    # every name of the parent's `pub use` lines, a list over several lines too
    tr '\n' ' ' < "$up" | grep -oE '(^|[ ;}])pub use [^;]*;' | grep -oE '[A-Za-z_0-9]+' \
        | sort -u > "$work/exported"
    names=$({ sed -nE 's/^pub ((unsafe|const|async) )*(fn|struct|enum|trait|type|const|static|union) ([A-Za-z_0-9]+).*/\4/p' "$f"
              sed -nE 's/^impl(<[^>]*>)? *([^{]* for )?([a-z_]+::)*([A-Z][A-Za-z_0-9]*).*/\4/p' "$f"
            } | sort -u | comm -12 - "$work/exported")
    stem=${up%/mod.rs}; stem=${stem##*/}
    if [ -n "$names" ]; then echo "$names" | sed "s/^/${stem%.rs}::/"; else seen_by "$up"; fi
}

while IFS= read -r f; do
    case "$f" in
        rust/Cargo.toml|rust/Cargo.lock|rust/rust-toolchain.toml|rust/cad-kernel/Cargo.toml|\
        rust/cad-kernel/src/lib.rs)
            whole="$f"; kwhole="$f" ;;
        $KTESTS/main.rs|$KTESTS/common/*)
            kwhole="$f" ;;
        rust/*/Cargo.toml|rust/lib/*|rust/fixtures/*|rust/gcs-solve/src/lib.rs|\
        rust/gcs-core/src/lib.rs|$TESTS/main.rs|$TESTS/common/*)
            whole="$f" ;;
        $TESTS/*)
            core=1; m=${f#"$TESTS/"}; m=${m%%/*}; m=${m%.rs}
            if grep -qx "$m" "$work/modules"; then echo "$m" >> "$work/selected"
            else naming "$TESTS" -F "${f##*/}" >> "$work/selected"; fi ;;
        $KTESTS/*)
            # a module, or a fixture both suites may read (a STEP file the solver is given)
            kernel=1; m=${f#"$KTESTS/"}; m=${m%%/*}; m=${m%.rs}
            if grep -qx "$m" "$work/kmodules" && [ "${f%.rs}" != "$f" ]; then
                echo "$m" >> "$work/kselected"
            else
                naming "$KTESTS" -F "${f##*/}" >> "$work/kselected"
                hits=$(naming "$TESTS" -F "${f##*/}")
                [ -n "$hits" ] && { core=1; echo "$hits" >> "$work/selected"; }
            fi ;;
        # the kernel's contract and the solver's file on it: the gates they name are in the smoke
        # sets, which a renamed test fails too
        rust/cad-kernel/contract/*|docs/contract/brep.md) kernel=1; core=1 ;;
        rust/gcs-cli/*) cli=1 ;;
        rust/gcs-ffi/*) ffi=1 ;;
        rust/gcs-solve/src/bin/*|rust/gcs-core/src/bin/*|.github/*|.claude/*|scripts/*) ;;
        rust/cad-kernel/src/*.rs)
            # the kernel: its own suite names it as `cad_kernel::…`, the core's as `brep::…`, and
            # its `util` by the old names
            core=1; kernel=1; p=${f#rust/cad-kernel/src/}; p=${p%.rs}; p=${p%/mod}
            path=$(echo "$p" | sed 's|/|::|g'); stem=${p##*/}
            if [ "$path" = "$stem" ]; then pattern="$w$stem::|cad_kernel::$stem$e"
            else pattern="$w$path$e"; fi
            naming "$KTESTS" -E "$pattern" >> "$work/kselected"
            grep -xE "${stem}(_.*)?" "$work/kmodules" >> "$work/kselected" || true
            case "$p" in util/*) p=${p#util/} ;; *) p=brep/$p ;; esac
            path=$(echo "$p" | sed 's|/|::|g')
            if [ "$path" = "$stem" ]; then pattern="$w$stem::|gcs_core::$stem$e"
            else pattern="$w$path$e"; fi
            naming "$TESTS" -E "$pattern" >> "$work/selected"
            grep -xE "${stem}(_.*)?" "$work/modules" >> "$work/selected" || true ;;
        rust/gcs-solve/src/*.rs|rust/gcs-core/src/*.rs)
            core=1; p=${f#rust/gcs-*/src/}; p=${p%.rs}; p=${p%/mod}
            path=$(echo "$p" | sed 's|/|::|g'); stem=${p##*/}
            if [ "$path" = "$stem" ]; then pattern="$w$stem::|gcs_core::$stem$e"
            else pattern="$w$path$e"; fi
            naming "$TESTS" -E "$pattern" >> "$work/selected"
            grep -xE "${stem}(_.*)?" "$work/modules" >> "$work/selected" || true
            for name in $(seen_by "$f"); do
                # a function's name is a plain word (`parse`), so it is read behind its module's
                case "${name#*::}" in
                    [A-Z]*) pattern="$w${name#*::}$e" ;;
                    *) pattern="$w${name%%::*}::([{]([^}]*[^a-z_0-9])?)?${name#*::}$e" ;;
                esac
                naming "$TESTS" -E "$pattern" >> "$work/selected"
            done ;;
        web/*) web=1 ;;
        rust/examples/*)
            core=1; name=${f##*/}
            naming "$TESTS" -F -e "$name" -e "\"${name%.*}\"" >> "$work/selected" ;;
        # docs/ too: the suites read documents there (docs/lofts/) and the primer
        *)
            hits=$(naming "$TESTS" -F "${f##*/}")
            [ -n "$hits" ] && { core=1; echo "$hits" >> "$work/selected"; }
            hits=$(naming "$KTESTS" -F "${f##*/}")
            [ -n "$hits" ] && { kernel=1; echo "$hits" >> "$work/kselected"; } ;;
    esac
done < "$work/changed"

sort -u "$work/selected" -o "$work/selected"
sort -u "$work/kselected" -o "$work/kselected"
total=$(($(wc -l < "$work/modules"))); picked=$(($(wc -l < "$work/selected")))
if [ -z "$whole" ] && [ $((picked * 2)) -gt "$total" ]; then
    whole="$picked of $total modules"
fi
ktotal=$(($(wc -l < "$work/kmodules"))); kpicked=$(($(wc -l < "$work/kselected")))
if [ -z "$kwhole" ] && [ $((kpicked * 2)) -gt "$ktotal" ]; then
    kwhole="$kpicked of $ktotal modules"
fi

echo "changed since ${base:0:12}: $(($(wc -l < "$work/changed"))) files"
if [ -n "$kwhole" ]; then
    kernel=1; echo "kernel suite: all of it (because of $kwhole)"
elif [ -n "$kernel" ]; then
    echo "kernel suite: $kpicked modules, and the smoke set: $KSMOKE"
    sed 's/^/  /' "$work/kselected"
fi
if [ -n "$whole" ]; then
    core=1; echo "core suite: all of it (because of $whole)"
elif [ -n "$core" ]; then
    echo "core suite: $picked modules, and the smoke set: $SMOKE"
    sed 's/^/  /' "$work/selected"
fi
[ -n "$cli" ] && echo "gcs-cli suite"
[ -n "$ffi" ] && echo "gcs-ffi suite"
[ -n "$web" ] && echo "web suite"
[ -n "${LIST:-}" ] && exit 0

CARGO=${CARGO:-cargo}
# A suite's selection run: `selected <the whole, if it is> <modules> <smoke set> <cargo test arguments>`.
selected() {
    local all=$1 picked=$2 smoke=$3; shift 3
    if [ -n "$all" ]; then
        $CARGO test --manifest-path rust/Cargo.toml "$@"; return
    fi
    # libtest's filters match anywhere in a name (`rounds::` would run `corner_rounds::` too), so
    # the selection is listed and named exactly; built first and aloud, since a build that failed
    # would list nothing, and no names at all runs everything
    $CARGO test --manifest-path rust/Cargo.toml "$@" --no-run
    { cat "$picked"; printf '%s\n' $smoke; } > "$work/wanted"
    $CARGO test --manifest-path rust/Cargo.toml "$@" -- --list --format terse 2>/dev/null \
        | sed -n 's/: test$//p' \
        | awk -F'::' 'FNR == NR { want[$0]; next } $1 in want' "$work/wanted" - > "$work/tests"
    [ -s "$work/tests" ] || { echo "no tests listed" >&2; exit 1; }
    # shellcheck disable=SC2046  # the names are words
    $CARGO test --manifest-path rust/Cargo.toml "$@" -- --exact $(cat "$work/tests")
}
# the kernel's first: it builds in a fraction of the time, and what fails there fails above it
[ -n "$kernel" ] && selected "$kwhole" "$work/kselected" "$KSMOKE" -p cad-kernel --test kernel
[ -n "$core" ] && selected "$whole" "$work/selected" "$SMOKE" -p gcs-core --test core
# one job graph for both, so they build side by side
packages=""
[ -n "$cli" ] && packages="$packages -p gcs-cli"
[ -n "$ffi" ] && packages="$packages -p gcs-ffi"
# shellcheck disable=SC2086  # the packages are words
[ -n "$packages" ] && $CARGO test --manifest-path rust/Cargo.toml $packages
[ -n "$web" ] && make test-web
exit 0
