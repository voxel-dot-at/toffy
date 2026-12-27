#!/usr/bin/env python3
"""Pin how many vtable slots toffy::Filter has.

Why this exists next to tests/test_filter_overloads.cpp

That test pins the BYTE OFFSETS of several Filter virtuals, which catches the
common mistake -- inserting a virtual in the middle, which shifts everything after
it. It cannot see a virtual APPENDED at the end: no existing offset moves, so the
assertions stay green.

Appending is the one that actually hurts. A plug-in .so subclassing Filter was
compiled against an older header, so its vtable is SHORTER. New library code
dispatching a new trailing slot on such an object reads past the end of that
vtable -- no link error, no diagnostic, wrong function called. Taking
reservedConstFilterSlot_ instead is no better: an old subclass has the
placeholder's address in that slot, and calling it under a different signature is
a type-confused call.

So: the count of declared virtuals is pinned. Changing it is possible, but only by
changing the recorded number, which makes it a decision someone wrote down rather
than a side effect of adding a method.

The scanner is validated on every run (a positive control with a known count), not
on a claim about the tree -- a gate that silently counts zero would otherwise look
like a clean pass.
"""

import re
import subprocess
import sys

REPO = subprocess.run(["git", "rev-parse", "--show-toplevel"], capture_output=True,
                      text=True, check=True).stdout.strip()
HEADER = REPO + "/modules/core/include/toffy/filter.hpp"
EXPECTED_FILE = REPO + "/ci/filter-vtable-slots.txt"
RESERVED_SLOT = "reservedConstFilterSlot_"


def strip_c_comments(src: str) -> str:
    """Blank out // and /* */ comments and string/char literals.

    Kept deliberately small and self-contained: this is a gate, and a gate that
    imports half the toolbox fails in ways people route around.
    """
    out = []
    i, n = 0, len(src)
    while i < n:
        c = src[i]
        if c == "/" and i + 1 < n and src[i + 1] == "/":
            j = src.find("\n", i)
            j = n if j < 0 else j
            out.append(" " * (j - i))
            i = j
        elif c == "/" and i + 1 < n and src[i + 1] == "*":
            j = src.find("*/", i + 2)
            j = n if j < 0 else j + 2
            out.append("".join(ch if ch == "\n" else " " for ch in src[i:j]))
            i = j
        elif c in "\"'":
            q, j = c, i + 1
            while j < n:
                if src[j] == "\\":
                    j += 2
                    continue
                if src[j] == q:
                    j += 1
                    break
                j += 1
            out.append(" ".join(ch if ch == "\n" else " " for ch in src[i:j]))
            i = j
        else:
            out.append(c)
            i += 1
    return "".join(out)


def class_body(src: str, name: str) -> str:
    """The body of `class <name>`, brace matched, from `{` to its own `}`.

    Scoping is not cosmetic. `filter.hpp` also declares `FilterListener`, and the
    unscoped count included its two virtuals -- so this gate reported "15, matching
    the record" while `Filter` itself declared 13. A real change to Filter could then
    hide behind an unrelated change to a neighbour in the same header, which is the
    precise failure mode a positive control is supposed to rule out.
    """
    # `[^;]*?` cannot cross the `;` of a forward declaration, so `class Filter;` near
    # the top of the header does not match and the search lands on the definition.
    m = re.search(r"^\s*class\s+" + re.escape(name) + r"\b[^;{]*\{", src, re.M)
    if not m:
        sys.exit(
            f"vtable_slots: no `class {name}` definition found. Refusing to report a "
            "count of zero for a class the scanner could not locate: a gate that finds "
            "nothing looks exactly like a clean tree.")
    i = m.end() - 1
    depth = 0
    for j in range(i, len(src)):
        if src[j] == "{":
            depth += 1
        elif src[j] == "}":
            depth -= 1
            if depth == 0:
                return src[i:j + 1]
    sys.exit(f"vtable_slots: braces in `class {name}` do not balance -- cannot tell "
             "where its vtable-relevant declarations end.")


def count_virtuals(src: str, class_name: str = None) -> int:
    """Count declarations that occupy a vtable slot: `virtual <...> name(`.

    Excludes a pure-specifier line continuation and `friend`, neither of which can
    appear here, but the pattern is anchored at the start of a stripped line so a
    stray mention of the word in an expression is not counted.
    """
    # Comments are stripped BEFORE brace matching, so a brace inside a comment cannot
    # end the class early.
    body = strip_c_comments(src)
    if class_name is not None:
        body = class_body(body, class_name)
    pat = re.compile(r"^\s*(?:inline\s+)?virtual\s+", re.M)
    n = 0
    for m in pat.finditer(body):
        line = body[m.end():].split("\n", 1)[0]
        if "(" in line:  # a declaration, not a dangling word
            n += 1
    return n


def positive_control() -> None:
    """The scanner must count a known fixture correctly, or this gate is a decoration."""
    fixture = """
class F {
   public:
    virtual ~F();
    virtual bool filter(const Frame& in, Frame& out);
    // virtual int commentedOut(const ptree& pt);   <- must NOT count
    /* virtual void blockCommented(); */            <- must NOT count
    int notVirtual();
    virtual ConfigReport trailing(
        const std::string& multiLineArg);
    virtual const std::string& quoted() { return s; }  // "virtual" inside a string
};
"""
    # A neighbour class with virtuals of its own: scoped to F the answer must stay 4.
    # This is the exact mistake the unscoped scanner made on filter.hpp.
    neighbour = """
class Bystander {
   public:
    virtual void unrelated();
    virtual ~Bystander();
};
"""
    want = 4  # dtor, filter, trailing, quoted
    got_scoped = count_virtuals(fixture + neighbour, "F")
    if got_scoped != want:
        sys.exit(f"vtable_slots: SCANNER BROKEN (scoped) -- counted {got_scoped} for "
                 "class F, expected 4. A neighbouring class is being counted, so the "
                 "number reported for Filter is not Filter's.")
    if count_virtuals(fixture) != want:
        sys.exit("vtable_slots: SCANNER BROKEN (unscoped fixture) -- the fixture itself "
                 "no longer exercises what the gate counts")
    got = count_virtuals(fixture)
    if got != want:
        sys.exit(f"vtable_slots: SCANNER BROKEN -- fixture counted {got}, expected {want}. "
                 "Fix the gate before believing anything else it says.")


def main() -> int:
    positive_control()

    src = open(HEADER).read()
    count = count_virtuals(src, "Filter")

    if RESERVED_SLOT not in src:
        print(f"vtable_slots: FAIL -- {RESERVED_SLOT} is gone from filter.hpp.")
        print("  That slot exists so Filter can gain a virtual without moving the ones")
        print("  a compiled plug-in already indexes. Deleting it is an ABI break; the")
        print("  byte-offset test in tests/test_filter_overloads.cpp documents why.")
        return 1

    try:
        expected = int(open(EXPECTED_FILE).read().split()[0])
    except OSError:
        print(f"vtable_slots: no recorded baseline at {EXPECTED_FILE}")
        print(f"  current count: {count}")
        return 2

    if count != expected:
        print(f"vtable_slots: FAIL -- filter.hpp declares {count} virtuals, the recorded")
        print(f"  number is {expected}.")
        print("")
        print("  Adding one is not free even if no existing offset moves. A plug-in")
        print("  subclass compiled against an older toffy has a SHORTER vtable, so a")
        print("  new trailing slot is an out-of-bounds call on such an object, and the")
        print("  byte-offset test cannot see it. Removing one shifts everything after")
        print("  it, which that test does see.")
        print("")
        print("  If this is deliberate (major version, or the plug-in ABI is being")
        print(f"  broken on purpose): update ci/filter-vtable-slots.txt to {count} in")
        print("  the same commit, and say why in the message.")
        return 1

    print(f"vtable_slots: PASS -- Filter declares {count} virtuals, matching the record;")
    print(f"  {RESERVED_SLOT} still reserved; scanner self-test passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
