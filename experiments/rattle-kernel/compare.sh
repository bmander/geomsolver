#!/bin/bash
# compare.sh — builds both programs with Rattle, proofs and all, and holds each one's output to
# what the cargo build of the same source printed (`expected/`).
set -euo pipefail
cd "$(dirname "$0")"
bazel build //driver //solids "$@"
for program in driver solids; do
  if bazel-bin/$program/$program | diff - expected/$program.txt > /dev/null
  then echo "$program: the same as cargo's, bit for bit"
  else echo "$program: DIFFERS from expected/$program.txt"; exit 1
  fi
done
