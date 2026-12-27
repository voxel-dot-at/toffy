#!/usr/bin/env bash
# ci-local.sh — run a workflow job's steps on this machine, from the workflow file itself.
#
# Why this exists. ci.yml carries gates that live inline in YAML (the `grep` checks in the
# hygiene job, mostly). Changing the tree and running only the gate you just added is how
# run 197 went red: P3-14 deleted the target that P3-8's guard counted on, and the failure
# surfaced on the primary remote an hour after the push. A gate you do not run is a gate you
# do not know about, and the only reliable list of gates is the workflow file.
#
# This is deliberately NOT a CI emulator. It runs `run:` blocks with `bash -e` from the repo
# root, and reports everything it cannot do faithfully:
#   * `uses:` steps (checkout, artifacts, container setup) are skipped and named — they need a
#     runner, and pretending otherwise would produce a green that means nothing;
#   * steps whose `if:` is false are skipped and named, so a host-gated step cannot be
#     mistaken for a passing one;
#   * `${{ matrix.* }}` expands from --matrix flags; any other `${{ ... }}` is left in place,
#     and the step usually fails loudly. That is the desired failure: visible, not silent.
#
# Steps that install packages need root and will fail here. That is reported, not excused.
#
# Usage:
#   tools/ci-local.sh --job hygiene
#   tools/ci-local.sh --job "build & test" --matrix without_pcl=ON --matrix label=local
#   tools/ci-local.sh --job installed-headers --skip "Install dependencies"
#
# --skip matches a step name as a substring and is repeatable. Its purpose is narrow: the
# "Install dependencies" steps need root and the job image, and on a machine that already has
# the packages they fail for a reason that has nothing to do with the gate being tested. Every
# skipped step is printed as SKIP, so the flag cannot hide a real check by accident.
#
# --fresh deletes ./build before running. On a dev host ./build is almost always a leftover
# with someone's options cached, and the workflow steps hard-code that path: one local run of
# the installed-headers job reported "68 symbols REMOVED — this is an ABI break", all of them
# PCL, because build/ still held WITHOUT_PCL=ON from an earlier experiment. A stale cache
# makes a real gate report a real-looking catastrophe that does not exist in the commit.
#   tools/ci-local.sh --list
set -uo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT" || exit 2

WORKFLOWS_DIR=".github/workflows"
job=""
declare -a matrix_args=()
declare -a skip_args=()
list=0
fresh=0
while [ $# -gt 0 ]; do
    case "$1" in
        --job) job="$2"; shift 2;;
        --matrix) matrix_args+=("$2"); shift 1;;
        --skip) skip_args+=("$2"); shift 2;;
        --fresh) fresh=1; shift;;
        --list) list=1; shift;;
        -h|--help) sed -n '2,26p' "$0"; exit 0;;
        *) echo "unknown argument: $1" >&2; exit 2;;
    esac
done

if [ "$list" -eq 1 ]; then
    python3 - "$WORKFLOWS_DIR" <<'PY'
import sys, glob, yaml
for wf in sorted(glob.glob(f"{sys.argv[1]}/*.yml")):
    doc = yaml.safe_load(open(wf))
    jobs = doc.get("jobs") or {}
    for name, j in jobs.items():
        print(f"{wf.split('/')[-1]:26s} {name:34s} {j.get('name','')[:48]}")
PY
    exit 0
fi

[ -n "$job" ] || { echo "ERROR: --job is required (see --list)" >&2; exit 2; }

python3 - "$WORKFLOWS_DIR" "$job" "${matrix_args[@]+"${matrix_args[@]}"}" -- "${skip_args[@]+"${skip_args[@]}"}" <<'PY' > /tmp/ci-local-steps.$$.sh
import sys, glob, os, shlex, yaml

wf_dir, want = sys.argv[1], sys.argv[2]
rest = sys.argv[3:]
if "--" in rest:
    i = rest.index("--")
    matrix = dict(a.split("=", 1) for a in rest[:i])
    skips = rest[i + 1:]
else:
    matrix = dict(a.split("=", 1) for a in rest)
    skips = []

hits = []
for wf in sorted(glob.glob(f"{wf_dir}/*.yml")):
    doc = yaml.safe_load(open(wf))
    for name, j in (doc.get("jobs") or {}).items():
        label = f"{name} {j.get('name', '')}"
        if want.lower() in label.lower():
            hits.append((wf, name, j))

if not hits:
    sys.stderr.write(f"ERROR: no job matches {want!r}. Try --list.\n")
    raise SystemExit(2)
if len(hits) > 1:
    sys.stderr.write("ERROR: %r matches several jobs:\n" % want)
    for wf, name, j in hits:
        sys.stderr.write(f"  {wf}  {name}\n")
    raise SystemExit(2)

wf, name, j = hits[0]
print(f"# steps of {wf} :: {name}")
print("set -u")
# Job-level env: a step that reads $VAR gets it only from here. Missing it is how the first
# version of this script failed with "VAR: unbound variable" — a local failure that looked
# like a broken gate and was a broken runner.
for k, v in (j.get("env") or {}).items():
    print(f"export {k}={shlex.quote(str(v))}")
for i, st in enumerate(j.get("steps") or [], 1):
    sname = st.get("name", f"step {i}")
    # Names and messages go through shlex.quote, never into "..." — a step in this very
    # workflow is named `No if( ${VAR} ) sites`, and echoing that inside double quotes made
    # bash expand ${VAR} and die under set -u. The runner failed with what looked like a
    # broken gate.
    if any(sk.lower() in sname.lower() for sk in skips):
        print("echo " + shlex.quote(f"SKIP  {sname} — --skip (NOT CHECKED)"))
        continue
    if "uses" in st:
        print("echo " + shlex.quote(f"SKIP  {sname} — uses: {st['uses']} needs a runner"))
        continue
    if "if" in st:
        print("echo " + shlex.quote(f"SKIP  {sname} — if: {st['if']} (not evaluated locally)"))
        continue
    run = st.get("run")
    if not run:
        print("echo " + shlex.quote(f"SKIP  {sname} — no run: block"))
        continue
    for k, v in matrix.items():
        run = run.replace("${{ matrix.%s }}" % k, str(v)).replace("{{ matrix.%s }}" % k, str(v))
    env = st.get("env") or {}
    pre = "".join(f"export {k}={shlex.quote(str(v))}\n" for k, v in env.items())
    print("echo " + shlex.quote(f"RUN   {sname}"))
    print("(\n" + pre + run + "\n)" + " || { echo " + shlex.quote(f"FAIL  {sname}") + "; exit 1; }")
    print("echo " + shlex.quote(f"ok    {sname}"))
PY
rc=$?
if [ $rc -ne 0 ]; then rm -f /tmp/ci-local-steps.$$.sh; exit $rc; fi

# ── build-type guard ────────────────────────────────────────────────────────
# The steps above are replayed verbatim, so this script does not choose the build
# type -- the workflow does, and `-DCMAKE_BUILD_TYPE=Debug` creates ./build fresh.
# But if ./build ALREADY exists from other work, that configure line does not change
# it, and the run silently happens in the wrong configuration.
#
# That is not cosmetic: assert() and BOOST_ASSERT compile out in Release, so a suite
# that passes in a Release directory can abort in CI's Debug one. Measured
# 2026-12-26: a test put an empty key in a ptree, which trips boost's force_path
# assertion. image/toffy is Release and reported 21/21; CI (Debug) aborted on the same
# source. The suite was not wrong -- the directory was answering a different question.
#
# Warn, do not fail: checking a Release build is legitimate work. It must just never be
# mistaken for CI's check.
# Scoped to the selected job on purpose. Across the whole file the answer is
# "Debug Release" (Release is what the sanitiser and install jobs use), which would
# never warn anyone about anything -- a guard that cannot fire is a decoration.
want=$(CJ="$job" python3 - "$WORKFLOWS_DIR" <<'PYW' 2>/dev/null
import os, re, sys, glob
import yaml
job = os.environ["CJ"]
types = set()
for path in glob.glob(os.path.join(sys.argv[1], "*.yml")):
    doc = yaml.safe_load(open(path))
    for name, j in (doc.get("jobs") or {}).items():
        if name != job:
            continue
        for st in j.get("steps") or []:
            types.update(re.findall(r"-DCMAKE_BUILD_TYPE=([A-Za-z]+)", st.get("run") or ""))
print(" ".join(sorted(types)))
PYW
)
have=$(grep -h '^CMAKE_BUILD_TYPE:' build/CMakeCache.txt 2>/dev/null | sed 's/.*=//' | tr -d '\r')
if [ -n "$want" ] && [ -n "$have" ]; then
    case " $want" in
        *" $have "*) ;;
        *) echo "::warning::./build is CMAKE_BUILD_TYPE=$have, but the workflow configures: $want"
           echo "           assert()/BOOST_ASSERT compile out in Release -- a suite that passes here"
           echo "           can abort in CI. Use --fresh for the answer CI actually gets." ;;
    esac
fi

if [ "$fresh" -eq 1 ] && [ -d build ]; then
    echo "ci-local: --fresh — removing ./build (was: $(grep -h '^CMAKE_BUILD_TYPE:' build/CMakeCache.txt 2>/dev/null | tr -d '\r'))"
    rm -rf build
fi

bash /tmp/ci-local-steps.$$.sh
rc=$?
rm -f /tmp/ci-local-steps.$$.sh
echo
if [ $rc -eq 0 ]; then
    echo "ci-local: every runnable step of '$job' passed. Steps marked SKIP above were NOT checked."
else
    echo "ci-local: '$job' failed (rc $rc). This is what CI would have told you."
fi
exit $rc
