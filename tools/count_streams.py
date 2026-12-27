#!/usr/bin/env python3
"""Count live standard-stream statements in library code — block comments and all.

This exists because the shell metric it replaces was wrong in a specific, measurable way:

    grep -rnE '(std::)?(cout|cerr|clog) *<<' | grep -vE ':(//|*|/*)'

excludes lines that START with a comment marker, so a stream statement inside a
`/* … */` block is counted as live. Measured on modules/ + libraries/ at 3c27a5b: **17** such
lines, top concentrations `blobsDetector.cpp` (5 of its 6) and `distAmpl.cpp` (3 of its 4).
Those are dead code, not debug prints, and a cleanup gate that counts them reports progress
against a number that includes work nobody can do by editing live code.

The rule implemented here: a stream occurrence counts when the character position of the match
is inside code — not inside a string literal (so `std::cout << "cerr << nope";` counts once,
for the real stream), not inside a `//`, and not inside a `/* */` that began on an earlier line.
State is carried ACROSS lines, which is the whole reason this is 100 lines of python and not a
grep: a per-line state machine is exactly what got it wrong the first time — including in my own
first attempt at this script.

Usage:
  count_streams.py DIR [DIR...]        one line per directory: "DIR n"
  count_streams.py --detail DIR        file, line, and the statement
  count_streams.py --selftest          the fixture whose answer is known; exits non-zero on drift
"""
import argparse
import os
import subprocess
import sys

STREAM_TOK = ("cout", "cerr", "clog")


def scan(src):
    """Yield (line_number, offset_in_line, state) for each stream occurrence.

    state is 'code' or 'block' or 'line' — 'str' never appears because a match inside a string
    is not a stream at all and is skipped.
    """
    state = "code"
    out = []
    for n, ln in enumerate(src.split("\n"), 1):
        j = 0
        cur = state
        marks = {}
        while j < len(ln):
            c = ln[j]
            nx = ln[j + 1] if j + 1 < len(ln) else ""
            if cur == "code":
                if c == "/" and nx == "/":
                    cur = "line"
                    j += 2
                    continue
                if c == "/" and nx == "*":
                    cur = "block"
                    j += 2
                    continue
                if c == '"':
                    cur = "str"
                elif c == "'":
                    cur = "chr"
                marks[j] = cur
                j += 1
            elif cur == "str":
                if c == "\\":
                    j += 2
                    continue
                if c == '"':
                    cur = "code"
                marks[j] = cur
                j += 1
            elif cur == "chr":
                if c == "\\":
                    j += 2
                    continue
                if c == "'":
                    cur = "code"
                marks[j] = cur
                j += 1
            elif cur == "block":
                if c == "*" and nx == "/":
                    cur = "code"
                    j += 2
                    continue
                marks[j] = "block"
                j += 1
            else:  # line comment: state resets at end of line
                marks[j] = "line"
                j += 1
        state = "code" if cur == "line" else cur
        # A match is live when the character it starts on is in code state.
        i = 0
        while True:
            k = -1
            for tok in STREAM_TOK:
                p = ln.find(tok, i)
                if p != -1 and (k == -1 or p < k):
                    k, chosen = p, tok
            if k == -1:
                break
            i = k + len(chosen)
            # must be followed by << (possibly after spaces) and not be part of a longer word
            rest = ln[i:].lstrip()
            if not rest.startswith("<<"):
                continue
            if k > 0 and (ln[k - 1].isalnum() or ln[k - 1] in "_:."):
                # `x.cout`, `mycout`, or `std::cout` — the std:: prefix is fine, anything else is not
                prefix = ln[:k].rstrip()
                if not prefix.endswith("std::"):
                    continue
            st = marks.get(k, "code")
            if st == "line":
                continue
            out.append((n, k, st))
    return out


def files_under(d):
    try:
        r = subprocess.run(["git", "ls-files", d], capture_output=True, text=True, check=True)
    except (subprocess.CalledProcessError, FileNotFoundError):
        return []
    return [f for f in r.stdout.split() if f.endswith((".cpp", ".hpp", ".h"))]


def count_dir(d, detail=False):
    total = 0
    for path in files_under(d):
        try:
            src = open(path, errors="replace").read()
        except OSError:
            continue
        hits = scan(src)
        code = [h for h in hits if h[2] == "code"]
        block = [h for h in hits if h[2] == "block"]
        total += len(code)
        if detail and (code or block):
            for n, _, st in code:
                print(f"  {path}:{n}  {open(path, errors='replace').read().split(chr(10))[n-1].strip()[:90]}")
            for n, _, st in block:
                print(f"  {path}:{n}  [inside /* */ — not counted] "
                      f"{open(path, errors='replace').read().split(chr(10))[n-1].strip()[:70]}")
    return total


SELFTEST = '''
std::cout << "one" << std::endl;
    cout << value;            // two, and this trailing comment is not a third
    // cout << "not this";
/* block comment start
   cout << "not this either";
   block end */
std::cerr << "three";
    mycout << "not a stream";
std::cout << "cerr << is inside a string, so this line counts once";
'''
EXPECTED = 4  # one, two, three, and the string line's real stream


def selftest():
    got = len([h for h in scan(SELFTEST) if h[2] == "code"])
    if got != EXPECTED:
        print(f"::error::self-test found {got}, expected {EXPECTED} — the scanner is broken and "
              f"nothing it reports about the tree can be trusted")
        return 1
    print(f"self-test ok ({EXPECTED}/{EXPECTED} fixture cases counted, comment and string cases excluded)")
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="*")
    ap.add_argument("--detail", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        sys.exit(selftest())
    if not a.dirs:
        ap.error("need at least one directory (or --selftest)")
    for d in a.dirs:
        n = count_dir(d, detail=False)
        if a.detail:
            print(f"── {d}: {n} live stream statements")
            count_dir(d, detail=True)
        else:
            print(f"{d} {n}")


if __name__ == "__main__":
    main()
