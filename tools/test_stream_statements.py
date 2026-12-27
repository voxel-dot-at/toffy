#!/usr/bin/env python3
"""Self-test for tools/stream_statements.py, the tool that rewrites debug prints into records.

Why this exists: the sweep tool rewrites source, and every way it has been wrong so far was wrong
in a way that only a build or a reader would notice -- a dangling `if` whose body was the deleted
print, a one-line guard dropped so a print started firing unconditionally, a conversion that
reported "N converted" after converting nothing. Those are not hypothetical; they all happened. A
tool that edits code has its own tests, or its output is a diff nobody can trust.

Run: python3 tools/test_stream_statements.py
"""
import os
import re
import subprocess
import sys
import tempfile

TOOL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stream_statements.py")

FIXTURE = r'''#include <toffy/graphs/graph.hpp>
#include <iostream>
using namespace std;
void A::headOnItsOwnLine() {
    if (dbgTrace)
        cout << "trace line" << endl;
    keep_this_call();
}
void A::bracedBody() {
    if (cond) {
        cout << "one of several" << endl;
        other();
    }
}
void A::oneLineGuard() {
    if (verbose) cout << "guarded " << n << endl;
}
void A::deepIndent() {
        for (int i = 0; i < n; ++i) {
                cout << "per point " << i << endl;
        }
}
void A::elseIfHead() {
    if (a) {
        first();
    } else if (trc)
        cout << "helper is not endpoint " << t << endl;
}
void A::deadInABlockComment() {
    /*
        cout << "dead code" << endl;
    */
    live_call();
}
void A::errorish() {
            std::cerr << "could not open " << p << std::endl;
}
'''

# 1 delete (the guarded head-on-its-own-line), 4 conversions at three different levels.
DECISIONS = ("1 = delete\n2 = debug\n3 = debug\n4 = trace\n5 = delete\n6 = error\n")


def check(name, ok, detail=""):
    print(f"  {'ok  ' if ok else 'FAIL'}  {name}" + (f"   {detail}" if detail and not ok else ""))
    return ok


def main():
    with tempfile.TemporaryDirectory() as d:
        src = os.path.join(d, "fixture.cpp")
        with open(src, "w") as fh:
            fh.write(FIXTURE)
        dec = os.path.join(d, "dec.txt")
        with open(dec, "w") as fh:
            fh.write(DECISIONS)

        listed = subprocess.run([sys.executable, TOOL, src], capture_output=True, text=True)
        # A print inside a /* */ block is dead text. The state machine used to reset at every
        # newline, so it looked live -- and one in thickTracer8.cpp really was "converted" before
        # the whole-source scan fixed it. 6 statements means the block-commented one was NOT
        # counted; it must show up as commented instead.
        if "6 stream statements" not in listed.stdout:
            print(f"FAIL  the tool does not see 6 statements in the fixture:\n{listed.stdout}")
            return 1

        applied = subprocess.run(
            [sys.executable, TOOL, "--apply", src, "--decisions", dec, "--channel", "toffy.graphs"],
            capture_output=True, text=True)
        if applied.returncode != 0:
            print(f"FAIL  --apply exited {applied.returncode}:\n{applied.stderr[:400]}")
            return 1
        if "2 deleted, 4 converted" not in applied.stdout:
            print(f"FAIL  --apply did not report 1 deleted, 4 converted: {applied.stdout.strip()}")
            return 1

        if "plus 1 commented-out" not in listed.stdout:
            print(f"FAIL  the block-commented print is not reported as commented:\n{listed.stdout}")
            return 1

        out = open(src).read()
        lines = out.split("\n")

        ok = True
        # 1. the dangling `if` went, and the statement after it stayed.
        ok &= check("control head whose body was deleted goes with it",
                    "if (dbgTrace)" not in out)
        ok &= check("the statement after that head is untouched",
                    "keep_this_call();" in out)
        # 1b. `} else if (trc)\n    cout << ...;` -- the head is on its own line too, and a regex
        # that only matches `if`/`else` leaves a dangling `else if` behind. Found in thickTracer8.
        ok &= check("an `else if` head whose body was deleted goes with it",
                    "else if (trc)" not in out and "first();" in out)
        # 2. a braced head stays: the body is a block, not one statement.
        ok &= check("braced if survives its one deleted statement",
                    "if (cond) {" in out and "other();" in out)
        # 3. a one-line guard survives: the behaviour must not change.
        ok &= check("one-line guard is preserved (no unconditional logging)",
                    bool(re.search(r"if \(verbose\) log_channel\(\)\.debug\(\) << \"guarded", out)))
        # 4. indentation is the source's, not a hard-coded four spaces.
        indented = [l for l in lines if "per point" in l]
        ok &= check("indentation preserved through conversion",
                    bool(indented) and indented[0].startswith(" " * 16),
                    repr(indented[0][:24]) if indented else "line missing")
        # 5. endl/flush tails are dropped and the semicolon is there exactly once.
        # Scoped to the converted line: the fixture now carries an `endl` of its own inside a
        # /* */ block, and a tree-wide "no endl anywhere" assertion would be a check on the
        # fixture's dead text rather than on the tool's output.
        err = [l for l in lines if "could not open" in l]
        ok &= check("trailing endl dropped, semicolon kept",
                    bool(err) and all(
                        ("log_channel().error()" in l) and ("endl" not in l) and l.rstrip().endswith(";")
                        for l in err),
                    repr(err[:1]))
        ok &= check("no doubled insertion operator", "<< <<" not in out)
        # 6. the channel helper is DEFINED, not just called.
        ok &= check("channel helper is defined with the requested name",
                    bool(re.search(r"const toffy::log::logger& log_channel\(\)\n\{", out))
                    and 'getLogger("toffy.graphs")' in out)
        # 6b. dead text stays dead text: nothing was rewritten inside the /* */ block.
        ok &= check("a print inside a block comment is not rewritten",
                    "dead code" in out and "log_channel" not in out.split("dead code")[1][:40]
                    and "cout << \"dead code\"" in out)
        ok &= check("the statement after a block comment is untouched", "live_call();" in out)
        # 7. the include the records need is present.
        ok &= check("logging.hpp include added", "#include <toffy/logging.hpp>" in out)
        # 8. re-running on the result must be a no-op, not a second insertion.
        before = out
        subprocess.run([sys.executable, TOOL, "--apply", src, "--decisions", dec,
                        "--channel", "toffy.graphs"], capture_output=True, text=True)
        ok &= check("applying twice does not insert the helper twice",
                    open(src).read().count("log_channel()\n{") == before.count("log_channel()\n{"))

        print("\n" + ("stream_statements self-test PASSED"
                      if ok else "stream_statements self-test FAILED"))
        return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
