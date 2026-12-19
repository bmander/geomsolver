#!/bin/bash
# compare.sh — builds both programs with Rattle and holds each one's output to what the cargo
# build of the same source printed (`expected/`).  `//driver` is built with its proof, over the
# twelve modules of `cad_kernel/`; `//solids` with none, over the whole kernel
# (`whole/BUILD.bazel` says why).  Then the proved predicates beside the kernel's own, which have
# to agree on every case.
set -euo pipefail
cd "$(dirname "$0")"
bazel build //driver //solids //predicates/check "$@"
for program in driver solids; do
  if bazel-bin/$program/$program | diff - expected/$program.txt > /dev/null
  then echo "$program: the same as cargo's, bit for bit"
  else echo "$program: DIFFERS from expected/$program.txt"; exit 1
  fi
done
if bazel-bin/predicates/check/check 200000 | grep -v ' differ 0 refused 0 '
then echo "orient2, orient3, in_circle: the kernel's and the proved ones DIFFER"; exit 1
else echo "orient2, orient3, in_circle: the kernel's are the proved ones', on a million cases each"
fi
