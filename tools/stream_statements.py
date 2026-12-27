#!/usr/bin/env python3
"""List, and optionally transform, the standard-stream statements in toffy's library code.

Why a parser and not sed. P2-3 removes ~130 `cout` sites from `modules/`, and a line-based edit
is wrong here in a way that fails silently: a stream statement frequently spans lines

    std::cout << "center shift x: "
              << (something) << std::endl;

so deleting the first line leaves `<< (something) << std::endl;` behind — which is a syntax error
loud enough, but the same habit applied to `cout << "x" <<` inside an `if (c) cout << ...;`
leaves a dangling `if`. And the *quiet* one: a statement whose operand is a function call is not
pure output. This script therefore groups lines into statements by tracking string, character and
comment state plus bracket depth, so the unit of decision is the whole statement.

Two modes:
  --list FILE [FILE...]        print every statement with an index, the enclosing function, and
                               the classification the rules would give it. Review this.
  --apply FILE --decisions F   rewrite FILE using an index->decision table (delete | debug |
                               trace | info | warn | error | keep).

Classification rules (defaults, all overridable), in order:
  1. the statement's text matches an error pattern -> warn   (it is reporting something wrong)
  2. the enclosing function is a setup path (updateConfig/configure/init/open/load) -> debug
  3. otherwise -> delete                                    (per-frame noise in a filter loop)

The output is the decision table, printed before anything is written. 130 automatic decisions
read as one line each is the point: an unreviewed sweep of untested filters is exactly what
P2-3's plan warns against.
"""
import argparse
import re
import sys

ERROR_RE = re.compile(
    r"\b(ERR|ERROR|Error|error|failed|Failed|cannot|Cannot|could not|not found|invalid|Invalid "
    r"|bad |Bad |warning|Warning|exception|Exception)\b"
)
# A definition line, not a call. The first version was `ret ... ::name(` and cheerfully
# reported `toffy::log::warning() << ...` as a function called `warning`, which would have
# promoted runtime prints to `debug` on the strength of a log call two lines above them.
# Definitions here end in `{` or in a closing paren with no `;` and no `<<`, and the name is
# never one of the logging levels.
LOG_LEVELS = {"trace", "debug", "info", "warning", "warn", "error", "fatal"}
SETUP_FUNC_RE = re.compile(r"^([\w:<>_ ]*::)?(\w+)\s*\(")
SETUP_NAMES = {
    "updateConfig", "configure", "initPlugin", "init", "open", "load", "setup",
    "readConfig", "start", "setCameraParams", "onInit", "createFilter",
}
STREAM_RE = re.compile(r"(?:^|[^:\w.])(std::)?(cout|cerr|clog)\s*<<")


def strip_state_machine(src):
    """Yield (char, in_code) so string contents and comments can be ignored when counting."""
    i, n = 0, len(src)
    state = "code"  # code | str | char | line_comment | block_comment
    while i < n:
        c = src[i]
        nxt = src[i + 1] if i + 1 < n else ""
        if state == "code":
            if c == "/" and nxt == "/":
                state = "line_comment"; yield c, False; i += 1; yield c, False
            elif c == "/" and nxt == "*":
                state = "block_comment"; yield c, False; i += 1; yield c, False
            elif c == '"':
                state = "str"; yield c, True
            elif c == "'":
                state = "char"; yield c, True
            else:
                yield c, True
        elif state == "str":
            if c == "\\":
                yield c, True; i += 1
                if i < n: yield src[i], True
            elif c == '"':
                state = "code"; yield c, True
            else:
                yield c, True
        elif state == "char":
            if c == "\\":
                yield c, True; i += 1
                if i < n: yield src[i], True
            elif c == "'":
                state = "code"; yield c, True
            else:
                yield c, True
        elif state == "line_comment":
            if c == "\n":
                state = "code"; yield c, False
            else:
                yield c, False
        else:  # block_comment
            if c == "*" and nxt == "/":
                state = "code"; yield c, False; i += 1; yield c, False
            else:
                yield c, False
        i += 1


def coded_lines(src):
    """The source with comment and string contents blanked, as one entry per source line.

    The state machine runs over the WHOLE source, not line by line: called per line it resets at
    every newline, so a `/* ... */` block spanning lines is invisible and every print inside dead
    commented-out code looks live. That is how a `cout` inside a block comment in thickTracer8.cpp
    got "converted" -- the exact mistake count_streams.py exists to avoid, reintroduced here in a
    second tool. Both callers now share this, so the two cannot drift apart again.
    """
    out, cur = [], []
    for c, ok in strip_state_machine(src):
        if c == "\n":
            out.append("".join(cur))
            cur = []
        elif ok:
            cur.append(c)
    out.append("".join(cur))
    return out


def find_statements(src):
    """Return [(start_line, end_line, text)] for each top-level standard-stream statement."""
    lines = src.split("\n")
    coded = coded_lines(src)
    out, i = [], 0
    while i < len(lines):
        if STREAM_RE.search(coded[i]):
            depth, j, text = 0, i, ""
            while j < len(lines):
                seg = coded[j]
                text += lines[j] + "\n"
                for ch in seg:
                    if ch in "([{":
                        depth += 1
                    elif ch in ")]}":
                        depth -= 1
                    elif ch == ";" and depth <= 0:
                        return_out = (i + 1, j + 1, text.rstrip("\n"))
                        out.append(return_out)
                        i = j
                        break
                else:
                    j += 1
                    continue
                break
        i += 1
    return out


def enclosing_functions(src):
    """[(line_number, function_name)] for `... Foo::bar(` definitions, calls excluded."""
    out = []
    for n, line in enumerate(src.split("\n"), 1):
        m = SETUP_FUNC_RE.match(line)
        if not m:
            continue
        name = m.group(2)
        if name in LOG_LEVELS:
            continue
        # A definition head has no `<<` and no terminating `;`. `if (...)` / `for (...)` heads
        # are excluded because they are keywords, not names in a `Class::` context.
        if "<<" in line or line.rstrip().endswith(";"):
            continue
        if re.match(r"^(if|for|while|switch|return|catch|else|do|sizeof)\b", line.strip()):
            continue
        if "::" not in line.split("(")[0]:
            continue  # free functions and locals: not the enclosing method we care about
        out.append((n, name))
    return out


def func_of(lineno, funcs):
    name = "?"
    for ln, fn in funcs:
        if ln <= lineno:
            name = fn
        else:
            break
    return name


def classify(text, func):
    if ERROR_RE.search(text):
        return "warn", "error-ish wording"
    if func in SETUP_NAMES:
        return "debug", "setup path"
    return "delete", "runtime noise"


# A control-flow head that has no brace: its body is the single next statement, which is
# exactly the statement being deleted. `if (cond) {` does not match, and must not.
CONTROL_HEAD_RE = re.compile(
    r"^\s*(if|for|while|switch)\s*\(.*\)\s*$|^\s*else\s+if\s*\(.*\)\s*$|^\s*else\s*$")

# `} else if (trc)` on one line: the brace closes the PREVIOUS block, so the line must be
# rewritten to that brace rather than deleted. Deleting it whole is how you turn a cleanup into
# an unbalanced-brace build error, and the fixture found it (`}` + `else` + body, thickTracer8).
BRACE_ELSE_RE = re.compile(r"^(?P<brace>[ \t]*})(?:\s*else(?:\s+if\s*\(.*\))?)?\s*$")

# The stream token itself, so the text before it can be kept (see the apply loop).
STREAM_TOKEN_RE = re.compile(r"(?:std::)?(?:cout|cerr|clog)")

# A record writes its own newline (and P2-20 made a stray `endl` harmless), so the trailing
# `<< endl` / `<< std::flush` that every old cout line carried is dropped on conversion.
TAIL_NOISE_RE = re.compile(r"\s*(?:<<\s*(?:std::)?(?:endl|flush)\s*)+;")

CHANNEL_HELPER = '''namespace {{

/// One channel per translation unit, named `{channel}`. It inherits from its parent and from
/// the root, so this layer -- or this file inside the layer -- can be turned up without turning
/// the process up with it. The pointer is cached because `getLogger()` takes the channel-table
/// lock, and the function-local static keeps it clear of static-initialisation order. The name
/// is deliberately not `channel()`: a class in this file with a `channel()` method would shadow
/// it and the calls would silently bind to the member.
const toffy::log::logger& log_channel()
{{
    static const toffy::log::logger* lg = &toffy::log::getLogger("{channel}");
    return *lg;
}}

}}  // namespace
'''


def ensure_channel_helper(src, channel):
    """Insert the log_channel() helper (and the logging include) if a conversion needs them."""
    # Look for the DEFINITION, not the name: the converted calls contain `log_channel()`, so a
    # test on the bare name sees work it has just done and skips the part that matters -- a tool
    # reporting success while doing nothing, which is the failure mode this whole sweep keeps
    # hitting.
    if "log_channel()\n{" not in src and "log_channel() {" not in src:
        lines = src.split("\n")
        last = max((i for i, l in enumerate(lines)
                    if re.match(r"\s*#\s*include\b", l)), default=None)
        if last is None:
            raise SystemExit("no #include found: refusing to guess where the channel helper goes")
        lines.insert(last + 1, "\n" + CHANNEL_HELPER.format(channel=channel))
        src = "\n".join(lines)
    if "#include <toffy/logging.hpp>" not in src:
        m = re.search(r"#\s*include\s*<[^>]+>\n", src)
        src = src[: m.end()] + "#include <toffy/logging.hpp>\n" + src[m.end():]
    return src


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "files", nargs="*",
        help="files to list; with --apply the target may be named by --apply alone")
    ap.add_argument("--apply", metavar="FILE")
    ap.add_argument("--decisions", metavar="PATH")
    ap.add_argument("--include-commented", action="store_true",
                    help="also list commented-out stream statements (dead code, not counted)")
    ap.add_argument("--channel", metavar="NAME",
                    help="route converted records through a per-translation-unit channel NAME "
                         "(emits `log_channel().<level>()` and installs the helper)")
    args = ap.parse_args()

    if args.apply and args.apply not in args.files:
        # --apply names the file to rewrite; it is not a second, read-only listing argument.
        # Without this the positional list is empty and the loop below runs zero times —
        # "applied" silently, which is the worst way for a migration tool to succeed.
        args.files = list(args.files) + [args.apply]

    for path in args.files:
        src = open(path).read()
        stmts = find_statements(src)
        funcs = enclosing_functions(src)
        if args.apply == path:
            dec = {}
            for line in open(args.decisions):
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                k, v = line.split("=", 1)
                dec[int(k.strip())] = v.strip()
            out_lines = src.split("\n")
            delete = set()
            replace = {}
            converted = 0
            for idx, (a, b, text) in enumerate(stmts, 1):
                d = dec.get(idx, "keep")
                if d == "delete":
                    for ln in range(a, b + 1):
                        delete.add(ln)
                    # A control head whose entire body is this statement goes with it. This is the
                    # shape that left five dangling `if (debugCvt)` behind in BtaWrapper.cpp: the
                    # build is the only thing that reports it, and a sweep should not need one.
                    head = a - 1
                    while head >= 1:
                        prev = out_lines[head - 1]
                        if not prev.strip() or prev.strip().startswith(("//", "/*", "*")):
                            head -= 1
                            continue
                        brace = BRACE_ELSE_RE.match(prev)
                        if brace:
                            # keep the brace that closes the preceding block, drop the else-clause
                            replace[head] = brace.group("brace")
                            break
                        if CONTROL_HEAD_RE.match(prev):
                            delete.add(head)
                            head -= 1
                        else:
                            break
                elif d in ("trace", "debug", "info", "warn", "error"):
                    lvl = "warning" if d == "warn" else d
                    m = STREAM_TOKEN_RE.search(text)
                    # Keep everything before the stream token. Usually it is nothing, but
                    # `if (dbg) cout << x;` on one line would otherwise lose its guard and start
                    # logging unconditionally -- a behaviour change hiding inside a cleanup.
                    guard = text[: m.start()].strip() if m else ""
                    tail = TAIL_NOISE_RE.sub(";", text[m.end():].strip()) if m else \
                        text.strip().split("<<", 1)[1].strip()
                    lead = re.match(r"[ \t]*", out_lines[a - 1]).group(0)
                    factory = (f"log_channel().{lvl}()" if args.channel
                               else f"toffy::log::{lvl}()")
                    # `tail` still begins with its own `<<`, so the factory is joined to it
                    # with a space, not with a second insertion operator.
                    replace[a] = (f"{lead}{guard}{" " if guard else ""}{factory} {tail}")
                    converted += 1
                    for ln in range(a + 1, b + 1):
                        delete.add(ln)
            res = []
            for n, l in enumerate(out_lines, 1):
                if n in delete:
                    continue
                res.append(replace.get(n, l))
            out = "\n".join(res)
            if args.channel and converted:
                out = ensure_channel_helper(out, args.channel)
            open(path, "w").write(out)
            print(f"{path}: {sum(1 for v in dec.values() if v == 'delete')} deleted, "
                  f"{converted} converted"
                  + (f" via channel {args.channel!r}" if args.channel and converted else ""))
            continue

        print(f"════ {path}: {len(stmts)} stream statements")
        for idx, (a, b, text) in enumerate(stmts, 1):
            fn = func_of(a, funcs)
            cls, why = classify(text, fn)
            one = " ".join(text.split())
            print(f"  [{idx:>3}] {a:>4}-{b:<4} {fn:<22} {cls:<7} ({why:<17}) {one[:78]}")
        commented = 0
        # Raw line against comment-blanked line: a stream token present in the text but absent
        # from the code is dead text. Covers `// cout`, `* cout`, and -- which the old line-anchored
        # regex could not reach -- a cout inside a /* */ block.
        for n, (l, blank) in enumerate(zip(src.split("\n"), coded_lines(src)), 1):
            if STREAM_RE.search(l) and not STREAM_RE.search(blank):
                commented += 1
                if args.include_commented:
                    print(f"        {n:>4} (commented) {' '.join(l.split())[:80]}")
        if commented:
            print(f"  ── plus {commented} commented-out stream lines (dead code; not in the counter)")


if __name__ == "__main__":
    main()
