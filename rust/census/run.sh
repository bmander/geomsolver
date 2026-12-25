#!/bin/sh
# The census over the solids the kernel's fast suite builds: `sh census/run.sh DIR`, from `rust/`.
set -u
rm -rf "$1"; mkdir -p "$1"
CENSUS=$(cd "$1" && pwd) cargo test -p cad-kernel --test kernel > "$1/tests.log" 2>&1
grep '^test result\|FAILED$\|^error' "$1/tests.log"
python3 -I "$(dirname "$0")/table.py" "$1" > "$1/table.md"
echo "$1/table.md"
