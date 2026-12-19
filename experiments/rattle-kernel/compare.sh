#!/bin/bash
# compare.sh — builds the three programs with Rattle and holds each one's output to what the cargo
# build of the same source printed (`expected/`).  `//driver` is built with its proof, over the
# twelve modules of `cad_kernel/`; `//solids` with none, over the whole kernel
# (`whole/BUILD.bazel` says why); `//predicates/check` asks the kernel's predicates and the proved
# ones the same cases, and has to find them agreed as well as print what cargo's printed.  First,
# that the Rust the kernel compiles is what the proved sources give.
set -euo pipefail
cd "$(dirname "$0")"
./extract.py --check
echo "util/proved: what the proved sources give"
bazel build //driver //solids //predicates/check "$@"
for program in driver solids; do
  if bazel-bin/$program/$program | diff - expected/$program.txt > /dev/null
  then echo "$program: the same as cargo's, bit for bit"
  else echo "$program: DIFFERS from expected/$program.txt"; exit 1
  fi
done
bazel-bin/predicates/check/check 200000 > "${TMPDIR:-/tmp}/check.$$.txt"
trap 'rm -f "${TMPDIR:-/tmp}/check.$$.txt"' EXIT
if grep -v ' differ 0 refused 0 ' "${TMPDIR:-/tmp}/check.$$.txt"
then echo "the four predicates: the kernel's and the proved ones DIFFER"; exit 1
fi
if diff "${TMPDIR:-/tmp}/check.$$.txt" expected/check.txt > /dev/null
then echo "the four predicates: the kernel's are the proved ones', as cargo's build finds too"
else echo "check: DIFFERS from expected/check.txt"; exit 1
fi
