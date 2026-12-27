#!/usr/bin/env bash
#
# cmake-layering.sh — a layer may not consume objects owned by a layer above it.
#
# Why this exists (P3-8). `libraries/CMakeLists.txt` listed
# `$<TARGET_OBJECTS:toffy_tracking>`, a target defined in
# `modules/filters/src/tracking/CMakeLists.txt`. `add_subdirectory(libraries)` runs before
# `add_subdirectory(modules)`, so at parse time the name refers to nothing; it resolves
# anyway because generator expressions are evaluated at generate time. The build is green,
# the dependency graph is a lie, and nothing in the toolchain objects — which is the whole
# argument for a check like this one. The class is invisible to the compiler, to CMake and
# to the test suite, and it took a deliberate edit plus an object-list diff to tell the
# honest edge from the redundant one.
#
# The rule, stated so it can be read as a yes/no:
#
#   every `$<TARGET_OBJECTS:x>` in a tracked CMakeLists.txt under libraries/ must name a
#   target that is also *defined* under libraries/.
#
# Scope, per DOD 0 rule 9: tracked files only (`git ls-files`). A build tree is full of
# generated CMakeLists.txt, and a gate that fires on those trains people to ignore it.
#
# Deliberately narrow. It checks object-library consumption in `libraries/` and nothing
# else: the top level is the aggregation point and is exempt by design, and `modules/`
# referencing `modules/` is a different question with different answers. A check that
# tries to express the whole architecture accumulates exceptions until nobody reads it.
#
# Two ways this script itself can be wrong are treated as failures rather than silence,
# because both were hit while writing it:
#   * matching comments — the first version reported the clean tree as a violation, because
#     `libraries/CMakeLists.txt` now documents the inversion and quotes the expression. A
#     check that fires on the prose explaining the fix gets the fix reverted.
#   * scanning nothing — an earlier revision piped through `xargs` a shell function, which
#     `xargs` cannot call; every file errored, the reference list came back empty, and the
#     script reported success. An empty list from a tree that is known to contain object
#     references is a broken scan, so it exits non-zero.
#   * asserting a fact about the tree that the tree may outgrow — this one cost a red CI run.
#     The guard used to be "zero references under libraries/ means the scan is broken", and
#     it was true when written because libraries/CMakeLists.txt aggregated its four members.
#     P3-14 deleted that aggregate, so libraries/ came to contain zero TARGET_OBJECTS
#     references — the cleanest state this rule can report — and the gate failed a correct
#     tree (ci.yml run 197, 2026-12-26). A vacuity guard has to validate the SCANNER, not
#     describe the world: below, the control is a whole-tree scan, which must find the ~15
#     references the top-level enumeration contains. If that finds nothing, the machinery is
#     broken; `libraries/` itself is then free to hold 0, 4, or 20 references.

set -uo pipefail
cd "$(git rev-parse --show-toplevel)" || exit 2

# Comments removed: whole-line comments, and trailing ones. `#` inside a quoted CMake
# string would be mangled by the trailing-comment rule; none exists in the tracked files
# under libraries/, and a false negative there is a smaller error than the two above.
strip_comments() { sed -E 's/^[[:space:]]*#.*$//; s/[[:space:]]+#.*$//' "$@" 2>/dev/null; }

library_files=$(git ls-files libraries | grep -E '(^|/)CMakeLists\.txt$' || true)
if [ -z "$library_files" ]; then
    echo "::error::cmake-layering: no tracked CMakeLists.txt under libraries/ — the scan has nothing to read"
    exit 1
fi

referenced=$(printf '%s\n' "$library_files" \
    | xargs -r sed -E 's/^[[:space:]]*#.*$//; s/[[:space:]]+#.*$//' 2>/dev/null \
    | grep -hoE '\$<TARGET_OBJECTS:[A-Za-z0-9_]+' 2>/dev/null \
    | sed 's/.*://' | sort -u)

# Positive control, not an assumption about the tree: run the same scan over every tracked
# CMakeLists.txt. The top-level add_library(toffy SHARED …) enumerates ~15 object sources, so
# a whole-tree scan that finds none is a broken scan, whatever libraries/ happens to contain.
# (This replaced a guard that hard-coded "libraries/ must have references", which P3-14 made
# false by improving the tree — see the header.)
allrefs=$(git ls-files '*CMakeLists.txt' CMakeLists.txt 2>/dev/null \
    | xargs -r sed -E 's/^[[:space:]]*#.*$//; s/[[:space:]]+#.*$//' 2>/dev/null \
    | grep -hoE '\$<TARGET_OBJECTS:[A-Za-z0-9_]+' 2>/dev/null | sort -u | grep -c . || true)
if [ "${allrefs:-0}" -eq 0 ]; then
    echo "::error::cmake-layering: the scan found 0 TARGET_OBJECTS references in the whole tracked tree"
    echo "    The top-level add_library(toffy SHARED …) enumerates object sources, so a whole-tree"
    echo "    scan returning nothing means this script is broken — it cannot certify anything."
    exit 1
fi

nref=$(printf '%s\n' "$referenced" | grep -c . || true)
if [ "${nref:-0}" -eq 0 ]; then
    echo "cmake-layering: ok — libraries/ consumes no objects of any layer"
    echo "    (0 references; whole-tree control found $allrefs, so the scan is working)."
    echo "    Since P3-14 there is no aggregate target here at all, which is the pass case for"
    echo "    this rule rather than a suspicious one."
    exit 0
fi

defined=$(git ls-files libraries | grep -E '(^|/)CMakeLists\.txt$' \
    | while read -r f; do
        strip_comments "$f" | grep -hoE 'add_library[[:space:]]*\([[:space:]]*[A-Za-z0-9_]+' 2>/dev/null \
            | sed -E 's/.*[[:space:](]//'
      done | sort -u)

fail=0
for t in $referenced; do
    if ! grep -qx -- "$t" <<<"$defined"; then
        where=$(git ls-files '*CMakeLists.txt' CMakeLists.txt \
                | xargs -r grep -lE "add_library[[:space:]]*\([[:space:]]*$t([[:space:]]|\))" 2>/dev/null \
                | head -1)
        echo "::error::layering: libraries/ consumes \$<TARGET_OBJECTS:$t>, defined outside libraries/ (${where:-nowhere in the tracked tree})"
        echo "    libraries/ sits below modules/; naming a target it does not own inverts the"
        echo "    dependency, and it builds anyway — generator expressions resolve at generate"
        echo "    time, so CMake never sees a forward reference. Aggregate at the top level,"
        echo "    where the aggregation already happens."
        fail=1
    fi
done

if [ "$fail" -eq 0 ]; then
    echo "cmake-layering: ok — $nref object reference(s) under libraries/, all owned there ($(printf '%s ' $referenced))"
fi
exit $fail
