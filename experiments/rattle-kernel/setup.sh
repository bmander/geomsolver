#!/bin/bash
# setup.sh RATTLE — points this module at a checkout of github.com/anthropics/rattle whose compiler
# is built (RATTLE/rattle/build/rattle), and writes `whole/src`: the kernel's own sources
# (`rust/cad-kernel/src`) with `whole/whole-kernel.patch` applied and `util/proved` the proved
# crates (`cad_kernel/src/util/proved.rs`), and `whole/proved/src`, a link to it.  None of the
# three is checked in.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
rattle=$(cd "${1:?usage: setup.sh RATTLE}" && pwd)
[ -x "$rattle/rattle/build/rattle" ] || { echo "error: $rattle/rattle/build/rattle is not built" >&2; exit 1; }
ln -sfn "$rattle" "$here/.rattle"
rm -rf "$here/whole/src"
cp -r "$here/../../rust/cad-kernel/src" "$here/whole/src"
patch --quiet -p1 -d "$here/whole" < "$here/whole/whole-kernel.patch"
# the proved predicates: in the kernel the Rust extracted from them, here the proved crates
rm -rf "$here/whole/src/util/proved"
cp "$here/cad_kernel/src/util/proved.rs" "$here/whole/src/util/proved.rs"
ln -sfn ../src "$here/whole/proved/src"
echo "whole/src: $(find "$here/whole/src" -name '*.rs' | wc -l) files, patched"
