#!/usr/bin/env bash
# P3-14 gate: no OBJECT library may exist in a build and contribute nothing to the shared
# library.
#
# Why this needs a gate and not just a comment. `add_library(toffy_libs OBJECT
# $<TARGET_OBJECTS:toffy_lib_common> …)` configures, generates, builds, and delivers ZERO
# objects: `$<TARGET_OBJECTS:t>` is the set of objects `t` compiles *itself*, and an
# aggregate whose sources are other targets' object expressions compiles nothing. Both
# aggregates of that shape sat in this tree for its whole history. Nothing short of
# counting objects on the link line distinguishes "aggregates the layer" from "aggregates
# nothing", and only one of those readings is true.
#
# A decorative target is not harmless: it is a target someone can `target_link_libraries()`
# against, and the `install(DIRECTORY …)` rules next to it make it look like a layer
# boundary that owns something.
#
# Usage: object_contributions.sh [--build-dir DIR] [--project-root DIR]
# Exits 0 if every declared OBJECT library that exists in the build contributes >= 1 object
# to libtoffy's link line, 1 otherwise, 2 when the check could not run.
#
# Conditional targets (toffy_3d needs PCL, toffy_bta needs HAS_BTA) are skipped when their
# build directory is absent, and the skip is printed — a target that was never created
# cannot be decorative, but "0 targets checked" is.
set -uo pipefail

BUILD_DIR="build"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
while [ $# -gt 0 ]; do
    case "$1" in
        --build-dir) BUILD_DIR="$2"; shift 2;;
        --project-root) ROOT="$(cd "$2" && pwd)"; shift 2;;
        -h|--help) sed -n '2,20p' "$0"; exit 0;;
        *) echo "unknown argument: $1" >&2; exit 2;;
    esac
done

LINK="$BUILD_DIR/CMakeFiles/toffy.dir/link.txt"
if [ ! -f "$LINK" ]; then
    echo "ERROR: no toffy link line at $LINK" >&2
    echo "       the check counts objects on the linker's command line, so it needs a built tree." >&2
    exit 2
fi

cd "$ROOT" || exit 2

# The set to check, from two angles, because each catches what the other cannot:
#
#   (a) every name the top-level `add_library(toffy SHARED …)` enumerates via
#       `$<TARGET_OBJECTS:x>` — the contract "this is what libtoffy contains"; an entry
#       contributing 0 objects is a lie in the build script;
#   (b) every `add_library(x OBJECT)` anywhere in the tree — a decorative target nobody
#       references is dead weight rather than a lie, and (a) alone would miss it.
#
# Library type is deliberately not part of the filter: `toffy_base` is STATIC and
# enumerated via `$<TARGET_OBJECTS:>`, and 13 of the 85 objects on the link line are its
# objects. A "0 objects" entry is a problem whatever the target type claims to be.
#
# Comment lines are stripped before scanning. P3-14's own comment quotes the deleted
# `add_library(toffy_libs OBJECT …)` line, and a scanner that reads documentation as a
# declaration reports a target that does not exist — the same failure
# tools/cmake-layering.sh hit from the other side, so both now strip `^\s*#`. Bracket
# comments (`#[[ ]]`) are not handled; wrapping a target definition in one to dodge a gate
# would be a strange thing to do silently, and `git blame` would show it immediately.
mapfile -t DECLARED < <(
    {
        git ls-files '*CMakeLists.txt' 2>/dev/null \
            | xargs -r grep -hvE '^[[:space:]]*#' 2>/dev/null \
            | grep -hoE '\$<TARGET_OBJECTS:[A-Za-z0-9_]+>' 2>/dev/null \
            | sed -E 's/.*:([A-Za-z0-9_]+)>/\1/'
        git ls-files '*CMakeLists.txt' 2>/dev/null \
            | xargs -r grep -hvE '^[[:space:]]*#' 2>/dev/null \
            | grep -hoE 'add_library[[:space:]]*\([[:space:]]*[A-Za-z0-9_]+[[:space:]]+OBJECT' 2>/dev/null \
            | sed -E 's/.*\(([[:space:]]*)//; s/[[:space:]]+OBJECT$//'
    } | sort -u)

# Vacuity guard: the same reasoning as tools/cmake-layering.sh. A tree with no candidates
# would pass this check by inspecting nothing; this tree has ~15, so zero means the scan
# broke, not that the problem was solved.
if [ "${#DECLARED[@]}" -eq 0 ]; then
    echo "ERROR: no candidate targets found in tracked CMakeLists.txt." >&2
    echo "       This tree enumerates ~15 object sources; the scan is broken, which is not the same as the check passing." >&2
    exit 1
fi

fail=0
checked=0
skipped=0
printf '%-22s %8s  %s\n' "candidate" "objects" "verdict"
for t in "${DECLARED[@]}"; do
    n=$(grep -oE "CMakeFiles/${t}\.dir/[^ ]+\.o" "$LINK" 2>/dev/null | sort -u | wc -l | tr -d ' ')
    # Does the target exist in this build at all? (conditional targets may not)
    if [ "$n" -eq 0 ] && [ -z "$(find "$BUILD_DIR" -type d -name "${t}.dir" -print -quit 2>/dev/null)" ]; then
        printf '%-22s %8s  %s\n' "$t" "-" "not built in this configuration (conditional)"
        skipped=$((skipped+1))
        continue
    fi
    checked=$((checked+1))
    if [ "$n" -eq 0 ]; then
        printf '%-22s %8s  %s\n' "$t" "0" "DECORATIVE — exists in the build, contributes no object"
        fail=1
    else
        printf '%-22s %8s  %s\n' "$t" "$n" "ok"
    fi
done

echo
echo "  checked: $checked   conditional/skipped: $skipped   declared: ${#DECLARED[@]}"
if [ "$checked" -eq 0 ]; then
    echo "VERDICT: FAIL — nothing was checked. Every candidate was skipped," >&2
    echo "         which means the build directory does not match the sources." >&2
    exit 1
fi
if [ $fail -ne 0 ]; then
    echo "VERDICT: FAIL — at least one enumerated or declared object source contributes 0 objects (P3-14)." >&2
    echo "         Either give it real sources, or delete it and enumerate its members in the" >&2
    echo "         top-level add_library(toffy SHARED …), which is what actually links them." >&2
    exit 1
fi
echo "VERDICT: PASS — $checked candidates, every one of them contributing objects to libtoffy."
exit 0
