#!/usr/bin/env python3
"""#1926: `horizontal l` and `vertical l` of a line are words of `std.place`, as `a horizontal b` of
two points is, imported bare where a file uses them.  Every `.sv` file whose statements use one gets
it listed in its `use std.place (…)`: names added to the `use std.place` it has, or a line of its own
after its last `use`.  Statements only — a word in a comment is no use of it — and a file that
names them all already is left as it is.  In a `.md` each fenced document is read as a file is.

    python3 scripts/level_words_imported.py FILE_OR_DIR ...
"""
import re
import sys
from pathlib import Path

WORDS = ["horizontal", "vertical"]
COMMENT = re.compile(r"//[^\n]*")
# a `use` at the top of a file, its list over as many lines as it is written on
USE = re.compile(r"^use[ \t]+([\w.]+)([ \t]*\([^)]*\))?[^\n]*(?:\n|\Z)", re.M)
# the word before its operand: a name, or an element in parentheses
STATED = re.compile(r"(?<![\w.])(horizontal|vertical)[ \t]+[A-Za-z_(]")


def words_used(text):
    bare = COMMENT.sub("", text)
    bare = USE.sub("", bare)
    found = {m.group(1) for m in STATED.finditer(bare)}
    return [w for w in WORDS if w in found]


def rewrite(text):
    used = words_used(text)
    if not used:
        return text
    last = None
    # comments are blanked in place, so an offset into one text is an offset into the other
    bare = COMMENT.sub(lambda m: " " * len(m.group(0)), text)
    for m in USE.finditer(bare):
        last = m
        if m.group(1) != "std.place":
            continue
        have = re.findall(r"\w+", m.group(2) or "")
        more = [w for w in used if w not in have]
        if not more:
            return text
        if not have:
            end = m.end(2) if m.group(2) else m.end(1)
            return text[:m.end(1)] + f" ({', '.join(more)})" + text[end:]
        names = [w for w in WORDS if w in have or w in more] + [w for w in have if w not in WORDS]
        return text[:m.start(2)] + f" ({', '.join(names)})" + text[m.end(2):]
    if last is None:
        return text  # no `use` at all: a module the caller reads by hand
    at = last.end()
    lead = "" if text[:at].endswith("\n") else "\n"
    return text[:at] + f"{lead}use std.place ({', '.join(used)})\n" + text[at:]


# a fenced block of a document in Markdown, and what is in it
FENCE = re.compile(r"(^```[^\n]*\n)(.*?)(^```)", re.M | re.S)


def rewritten(path, text):
    if path.suffix != ".md":
        return rewrite(text)
    return FENCE.sub(lambda m: m.group(1) + rewrite(m.group(2)) + m.group(3), text)


def main():
    files = []
    for a in sys.argv[1:]:
        p = Path(a)
        files += sorted(p.rglob("*.sv")) if p.is_dir() else [p]
    for f in files:
        text = f.read_text()
        new = rewritten(f, text)
        if new != text:
            f.write_text(new)
            print(f)
        elif f.suffix != ".md" and words_used(text) and not USE.search(text):
            print(f"{f}: uses the words and has no `use`: read it by hand", file=sys.stderr)


if __name__ == "__main__":
    main()
