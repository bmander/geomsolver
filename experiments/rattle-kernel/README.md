# cad-kernel in Rattle: a spike

A subset of [`rust/cad-kernel`](../../rust/cad-kernel) — its numerical ground, `src/util` — built
and proved by [Rattle](https://github.com/anthropics/rattle), a Rust-like language whose compiler
checks contracts down to the executable's bytes.  A proof of concept: what of the kernel compiles
as it stands, what a proof of it costs, and what the binary is worth.

**Status: in progress.**  The twelve `util` modules build and are proved as they stand; the whole
kernel builds with the edits in [`PORT.md`](PORT.md) and both programs print what cargo's do, bit
for bit; its proof is being measured.  This file is rewritten when the spike lands.

| folder | holds |
|---|---|
| `cad_kernel/` | the ported modules, each file the kernel's own, in Rattle's Rust dialect |
| `suite/` | the kernel's own tests of those modules, run by Rattle's test runner |
| `driver/` | one program built twice, by `cargo` against the kernel and by Rattle against the port, printing the bits each computes |
| `reference/` | the `cargo` build of that program |
| `expected/` | what the `cargo` build printed |

## Building

Rattle has no released compiler: it is bootstrapped from source (hours).  Link a checkout whose
`rattle/build/rattle` is built as `.rattle` here (`ln -s /path/to/rattle .rattle`), with Bazelisk
on the path as `bazel`.
