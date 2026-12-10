#!/bin/bash
# Release the B-rep kernel (rust/cad-kernel) to crates.io: its contract
# (rust/cad-kernel/contract/kernel.md) says what a release is, .github/workflows/cad-kernel.yml
# makes one from a tag `cad-kernel-vX.Y.Z` on main.
#
#   prepare X.Y.Z   on a branch: the crate's version becomes X.Y.Z, Cargo.lock follows, and
#                   CHANGELOG.md's Unreleased section becomes X.Y.Z's; committed, for a pull
#                   request.
#                   X.Y.Z is a patch release exactly when no line of the public surface
#                   (rust/cad-kernel/api.txt) changed since the release before
#   tag             on main, after that pull request merges: tags HEAD `cad-kernel-v<version>`,
#                   and `cad-util-v<its version>` where that is not tagged yet, and says how to
#                   push them, which is what releases
#   check X.Y.Z     what a release asks of HEAD: the crate is X.Y.Z, the changelog has X.Y.Z's
#                   section, HEAD is on origin/main, and cad-util is unchanged since its own tag
#                   or has a version not yet tagged
#   notes X.Y.Z     X.Y.Z's section of the changelog, the release's notes
#   version         the crate's version
#   util-version    cad-util's version
#
# The kernel's numerical ground (rust/cad-util) is released with it, when its version is new: a
# change to it is given a new version in its manifest, by hand, before the kernel's release.
set -euo pipefail
self="$(cd "$(dirname "$0")" && pwd)/$(basename "$0")"
cd "$(git rev-parse --show-toplevel)"
crate=rust/cad-kernel
manifest=$crate/Cargo.toml
changelog=$crate/CHANGELOG.md
surface=$crate/api.txt
util=rust/cad-util

die() { echo "release-cad-kernel: $*" >&2; exit 1; }
# the [package] version, the manifest's first `version =` line
version() { sed -n 's/^version = "\(.*\)"$/\1/p' "${1:-$manifest}" | head -1; }
util_version() { version "$util/Cargo.toml"; }
tagged() { git rev-parse -q --verify "refs/tags/cad-kernel-v$1" > /dev/null; }
util_tagged() { git rev-parse -q --verify "refs/tags/cad-util-v$1" > /dev/null; }
clean() { [[ -z "$(git status --porcelain)" ]] || die "the working tree is not clean"; }
# the body of the changelog's section whose heading starts `## $1`, blank lines at its ends
# dropped; fails if there is no such heading
section() {
    awk -v head="## $1" '
        index($0, head) == 1 { inside = found = 1; next }
        inside && /^## / { exit }
        inside { lines[n++] = $0 }
        END {
            a = 0; while (a < n && lines[a] ~ /^[[:space:]]*$/) a++
            b = n - 1; while (b >= a && lines[b] ~ /^[[:space:]]*$/) b--
            for (i = a; i <= b; i++) print lines[i]
            exit !found
        }' "$changelog"
}
notes() { section "[$1] - "; }
check() {
    [[ "$(version)" == "$1" ]] || die "the crate is $(version), not $1"
    [[ -n "$(notes "$1")" ]] ||
        die "the changelog's section for $1 is missing or empty: run 'prepare $1' first"
    git fetch -q origin main
    git merge-base --is-ancestor HEAD FETCH_HEAD || die "HEAD is not on origin/main"
    local u; u=$(util_version)
    if util_tagged "$u" && ! git diff --quiet "cad-util-v$u" HEAD -- "$util"; then
        die "cad-util changed since cad-util-v$u: give it a new version in $util/Cargo.toml"
    fi
}

case "${1:-}" in
prepare)
    v=${2:-}; clean
    [[ "$v" =~ ^[0-9]+\.[0-9]+\.[0-9]+(-[0-9A-Za-z.-]+)?$ ]] || die "not a version: $v"
    now=$(version)
    tagged "$v" && die "cad-kernel-v$v is already tagged"
    notes "$v" > /dev/null && die "the changelog already has a section for $v"
    # a newer version, or the manifest's own while it has never been released (the first)
    [[ "$(printf '%s\n%s\n' "$now" "$v" | sort -V | tail -1)" == "$v" ]] ||
        die "$v is older than the crate's $now"
    [[ -n "$(section Unreleased)" ]] || die "the changelog's Unreleased section is missing or empty"
    # the public surface decides the bump: unchanged since the last release, a patch; changed (or
    # never listed at that release), not a patch.  `0.x`'s minor and `x.y`'s major are both "not
    # a patch" here; semver-checks, at release, says whether what changed breaks.
    patch() { [[ "${1%.*}" == "${2%.*}" ]]; }
    if [[ "$v" == "$now" ]]; then :  # the first release, of the manifest's own version
    elif tagged "$now" && git show "cad-kernel-v$now:$surface" 2> /dev/null | cmp -s - "$surface"
    then
        patch "$now" "$v" ||
            die "no public item changed since $now (api.txt): $v must be a patch release"
    else
        ! patch "$now" "$v" ||
            die "the public surface changed since $now (api.txt): $v cannot be a patch release"
    fi
    # awk, not sed -i: the same on macOS and Linux
    rewrite() { awk "$2" v="$v" d="$(date -u +%F)" "$1" > "$1.new" && mv "$1.new" "$1"; }
    rewrite "$manifest" '!done && /^version = "/ { print "version = \"" v "\""; done = 1; next } 1'
    rewrite "$changelog" '!done && $0 == "## Unreleased" {
        print; print ""; print "## [" v "] - " d; done = 1; next } 1'
    cargo update --manifest-path rust/Cargo.toml --workspace --offline --quiet
    git add "$manifest" "$changelog" rust/Cargo.lock
    git commit -q -m "cad-kernel $v"
    echo "Committed cad-kernel $v on $(git branch --show-current). Open a pull request; once it"
    echo "merges, run this from main:"
    echo "    scripts/release-cad-kernel.sh tag"
    ;;
tag)
    clean
    v=$(version)
    tagged "$v" && die "cad-kernel-v$v is already tagged"
    check "$v"
    git tag -a "cad-kernel-v$v" -m "cad-kernel $v"
    tags="cad-kernel-v$v"
    u=$(util_version)
    if ! util_tagged "$u"; then
        git tag -a "cad-util-v$u" -m "cad-util $u"
        tags="$tags cad-util-v$u"
    fi
    echo "Tagged $(git rev-parse --short HEAD) $tags. Pushing them releases the kernel (and"
    echo "cad-util, where its version is new):"
    echo "    git push origin $tags"
    ;;
check) check "${2:-}" ;;
notes) notes "${2:-}" ;;
version) version ;;
util-version) util_version ;;
*)
    sed -n '2,/^set /s/^# \{0,1\}//p' "$self" >&2; exit 2
    ;;
esac
