#!/bin/bash
# sweep.sh [PREFIX...] — the whole kernel through Rattle's prover one module at a time, since its
# theorem as one crate fits neither this spike's machine nor the checker's step limit.
#
# Each run is the crate's own theorem step, as Bazel would run it, in trial mode and narrowed to
# the functions whose names start with a prefix (`--trial --no-callees --only PREFIX-`): it
# generates and checks those functions' proofs, reports what is unproved, and writes no theorem.
# A row of sweep.tsv is one run: prefix, exit status, seconds, peak resident memory in MiB, the
# number of errors, and the step's threads.  Exit 137 is the kernel's out-of-memory kill; such a
# prefix is split into its submodules, which are queued.  With no prefix, every top-level module
# of `src/` is swept.
# A prefix already in sweep.tsv is skipped, so a sweep that was stopped carries on; delete a row to
# run it again (`graph` and `recipe` were killed on two threads and pass on one).
#
# Run it after `bazel build //whole/proved:cad_kernel` has failed at its theorem: that build leaves
# the step's inputs (the kernel's contracts, the library's theorems) where the step reads them.
# THREADS (default 2) is the step's.
set -uo pipefail
here=$(cd "$(dirname "$0")" && pwd)
out=${OUT:-$here/sweep.out}; table=$here/sweep.tsv
mkdir -p "$out"
cd "$here/.."
bazel aquery 'mnemonic("RattleTheorem", //whole/proved:cad_kernel)' --output=jsonproto 2> /dev/null \
  | jq -r '.actions[0].arguments[]' > "$out/theorem.args"
[ -s "$out/theorem.args" ] || { echo "error: no theorem step found for //whole/proved:cad_kernel" >&2; exit 2; }
mapfile -t step < "$out/theorem.args"
for i in "${!step[@]}"; do
  [ "${step[$i]}" = "--threads" ] && step[$((i+1))]=${THREADS:-2}
  [ "${step[$i]}" = "--output" ] && step[$((i+1))]=$out/trial.theorem
done
if [ $# -gt 0 ]; then queue=("$@")
else mapfile -t queue < <(ls "$here/src" | sed 's/\.rs$//' | sort -u | grep -v '^lib$')
fi
cd "$(bazel info execution_root 2> /dev/null)" || exit 2
while [ ${#queue[@]} -gt 0 ]; do
  prefix=${queue[0]}; queue=("${queue[@]:1}")
  grep -q "^$prefix	" "$table" 2> /dev/null && continue
  start=$(date +%s)
  "${step[@]}" --trial --no-callees --only "$prefix-" > "$out/$prefix.log" 2>&1 &
  pid=$!; peak=0
  while kill -0 $pid 2> /dev/null; do
    now=$(awk '/VmRSS/ {print $2}' /proc/$pid/status 2> /dev/null)
    [ "${now:-0}" -gt $peak ] && peak=$now
    sleep 2
  done
  wait $pid; code=$?
  printf '%s\t%s\t%s\t%s\t%s\t%s\n' "$prefix" $code $(( $(date +%s) - start )) $((peak/1024)) \
    "$(grep -c '^error' "$out/$prefix.log")" ${THREADS:-2} >> "$table"
  folder=$here/src/${prefix//-//}
  if [ $code -eq 137 ] && [ -d "$folder" ]; then
    for file in "$folder"/*; do
      name=$(basename "$file" .rs)
      [ "$name" = mod ] || queue+=("$prefix-$name")
    done
    mapfile -t queue < <(printf '%s\n' "${queue[@]}" | awk '!seen[$0]++')
  fi
done
