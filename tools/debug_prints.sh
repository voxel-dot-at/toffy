#!/usr/bin/env bash
# P2-3 / P2-19 gate: debug prints in library code may not grow, and the recorded number must
# equal reality.
#
# What is counted. `cout`, `cerr` and `clog` in `modules/` and `libraries/`, both spellings
# (`std::cout` and bare `cout`), LIVE code only — `//` and `/* */` excluded by a state machine
# that carries comment state across lines (tools/count_streams.py). The bare spelling is the whole point:
# most of this codebase does `using namespace std;`, so `grep 'std::cout'` reports 42 of what is
# really 130 (P2-3's headline finding — a metric wrong in the direction that makes the work look
# nearly finished). `cerr`/`clog` are included because an error stream is not a licence to leave
# development noise in a library: the consumer of `libtoffy.so` is a headless HTTP service.
#
# `apps/` is deliberately NOT ratcheted. Those streams are program output, which is what an
# application is for; counter 5's scope is "debug prints in library code", and a gate that
# treats a CLI's stdout as a defect gets worked around within a week.
#
# Ratchet, not target. `ci/debug-print-ratchet.txt` holds the current measured count per
# directory, and the gate fails if a directory is ABOVE it (regression) or BELOW it (the file is
# stale — fix it in the same commit). Equal-or-explode is what makes "libraries/ is ratcheted at
# 98" a machine-checked statement rather than a hope. When a directory reaches 0 the entry stays
# at 0, so the zero cannot rot back into "temporarily allowed".
#
# Why a state machine. The grep this replaces excluded only lines STARTING with a comment marker,
# so statements inside a `/* */` block counted as live: 9 lines in modules/, 2 in libraries/,
# including 5 of the 6 in blobsDetector.cpp and 3 of the 4 in distAmpl.cpp. A ratchet over that
# number includes dead code nobody can remove by editing live code, and it made the ceiling wrong
# the day it was written (130/98 measured, 121/96 live).

# Self-test instead of a vacuity guard. An earlier gate of mine (tools/cmake-layering.sh)
# asserted "libraries/ must contain object references" and failed a correct tree when P3-14
# deleted the only ones. Here the scanner is validated against a fixture whose answer is known
# (3 candidate lines, exactly 2 of them code), so the check proves the machinery works without
# asserting anything about the tree.
set -uo pipefail

ROOT=$(cd "$(git rev-parse --show-toplevel 2>/dev/null || echo .)" && pwd)
cd "$ROOT" || exit 2
BASELINE="ci/debug-print-ratchet.txt"

count_dir() {  # $1 = directory  -> prints the live count
    python3 tools/count_streams.py "$1" 2>/dev/null | awk -v d="$1" '$1==d {print $2; found=1} END {if (!found) print "ERR"}'
}

# ── self-test: the scanner must agree with a fixture whose answer is known ───────────
if ! command -v python3 >/dev/null 2>&1; then
    echo "::error::python3 is required to count streams (tools/count_streams.py)"
    exit 2
fi
if ! python3 tools/count_streams.py --selftest; then
    echo "           Fix tools/count_streams.py before trusting any number below."
    exit 1
fi

# ── --write: record the current measurement ──────────────────────────────────────────
# Handled before the baseline is required, otherwise the script cannot bootstrap its own file
# (the first version checked for the file first and so refused to create it).
if [ "${1:-}" = "--write" ]; then
    {
        echo "# Debug prints in library code, measured per directory by tools/debug_prints.sh."
        echo "# One line per directory: '<dir> <count>'. The gate fails if the tree and this file"
        echo "# disagree in either direction. Lower the number in the commit that removes prints;"
        echo "# never raise it without saying why in the commit message."
        for d in modules libraries; do echo "$d $(count_dir "$d")"; done
    } > "$BASELINE"
    echo "wrote $BASELINE:"; sed 's/^/  /' "$BASELINE" | grep -v '^  #'
    exit 0
fi

if [ ! -f "$BASELINE" ]; then
    echo "::error::no ratchet baseline at $BASELINE — run:  tools/debug_prints.sh --write"
    exit 2
fi

# ── check ────────────────────────────────────────────────────────────────────────────
fail=0
printf '%-12s %9s %9s  %s\n' directory actual ceiling verdict
while read -r dir ceil; do
    [ -n "${dir:-}" ] || continue
    case "$dir" in \#*) continue;; esac
    if [ ! -d "$dir" ]; then
        echo "::error::$dir listed in the baseline does not exist"
        fail=1; continue
    fi
    actual=$(count_dir "$dir")
    if [ "$actual" -gt "$ceil" ]; then
        printf '%-12s %9s %9s  %s\n' "$dir" "$actual" "$ceil" "GREW — new debug print in library code"
        echo "    Remove it, or route it through toffy::log (see cleanup/plan/logging.md)."
        fail=1
    elif [ "$actual" -lt "$ceil" ]; then
        printf '%-12s %9s %9s  %s\n' "$dir" "$actual" "$ceil" "STALE BASELINE — you removed prints, update the file"
        echo "    Run:  tools/debug_prints.sh --write    (and commit the file with your change)"
        fail=1
    else
        printf '%-12s %9s %9s  %s\n' "$dir" "$actual" "$ceil" "at ceiling"
    fi
done < "$BASELINE"

# apps reported, never gated — so a reader sees the whole picture rather than a suspicious gap
apps_actual=$(count_dir apps)
echo
echo "  apps/: $apps_actual streams (NOT gated — program output is what an application is for)"

if [ "$fail" -ne 0 ]; then
    echo
    echo "VERDICT: FAIL — see above. cleanup/plan/build-and-hygiene.md has P2-3 (modules) and P2-19 (libraries)."
    exit 1
fi
echo "VERDICT: PASS — library debug prints are at their recorded ceilings, and the scanner self-test passed."
