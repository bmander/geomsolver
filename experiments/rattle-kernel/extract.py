#!/usr/bin/env python3
"""extract.py — the proved crates as the Rust cargo compiles.

A plain-Rattle source is Rust with clauses: `requires`/`ensures` between a signature and its body,
`#[total]`, a `ghost` import of the logic's names, a `#![targets(…)]`.  The clauses are what is
proved and no part of what runs.  This drops them, and each crate's tests (which are Rattle's),
and writes what is left, token for token, as a module: the predicates and what they stand on
into `rust/cad-kernel/src/util/proved/`, the chord's bound into `sag/count/src/proved/`, where
the program that counts chords by it takes the kernel's two modules beside it:

    extract.py            write the modules
    extract.py --check    exit 1 if a module is not what the sources give now

Nothing here reads a proof: that the sources are proved is `bazel build //exact/... //signs/...
//predicates/... //sag/...` in this directory.
"""
import os,re,sys

HERE = os.path.dirname(os.path.abspath(__file__))
KERNEL = os.path.join(HERE,'..','..','rust','cad-kernel','src','util','proved')
COUNT = os.path.join(HERE,'sag','count','src','proved')
# crate, the modules beside it that it names, where it is written
CRATES = [('exact',[],KERNEL),('signs',[],KERNEL),('predicates',['exact','signs'],KERNEL),
    ('sag',['exact','signs'],COUNT)]

def clause_end(lines,i):
    """The index after the clause that starts at line `i`: its braces, balanced."""
    depth,seen = 0,False
    while True:
        for ch in lines[i]:
            if ch == '{': depth,seen = depth+1,True
            elif ch == '}': depth -= 1
        i += 1
        if seen and depth == 0: return i

def extract(crate,uses):
    path = os.path.join(HERE,crate,'src','lib.rt')
    lines = open(path,encoding='utf8').read().split('\n')
    out,i = [],0
    while i < len(lines):
        line,word = lines[i],lines[i].strip()
        if word.startswith('#[cfg(test)]'): break
        if re.match(r'(requires|ensures)\b',word): i = clause_end(lines,i); continue
        if word.startswith('ghost {'): i = clause_end(lines,i); continue
        if word == '#[total]' or word.startswith('#![targets('): i += 1; continue
        out.append(line); i += 1
    # the crate's own heading first, then where it came from
    k = 0
    while k < len(out) and out[k].startswith('//!'): k += 1
    head = out[:k]+[
        '//!',
        f'//! Generated from `experiments/rattle-kernel/{crate}/src/lib.rt` by `extract.py`, '
        'which',
        '//! drops the contracts and leaves the code as it is.  Do not edit: change the source, prove',
        '//! it, and extract again.',
        '#![allow(dead_code, clippy::all)]']
    body = '\n'.join(out[k:]).strip('\n')
    body = re.sub(r'\n{3,}','\n\n',body)
    if uses: body = 'use super::{'+', '.join(uses)+'};\n\n'+body
    return '\n'.join(head)+'\n\n'+body+'\n'

def main():
    check,stale = '--check' in sys.argv[1:],[]
    for crate,uses,out in CRATES:
        text,path = extract(crate,uses),os.path.join(out,crate+'.rs')
        if check:
            if not os.path.exists(path) or open(path,encoding='utf8').read() != text:
                stale.append(os.path.relpath(path,os.path.join(HERE,'..','..')))
        else:
            os.makedirs(out,exist_ok=True)
            open(path,'w',encoding='utf8').write(text)
    if stale:
        print('not what the proved sources give: '+', '.join(stale)); sys.exit(1)

main()
