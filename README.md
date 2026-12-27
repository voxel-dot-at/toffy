# toffy 

This is a data-flow oriented library that encapsulates functionality from [OpenCV](https://opencv.org/) and [PointClouds](https://pointclouds.org/).

It has been initially developed for handling ToF based data and interfaces easily to from [Becom Electronics](https://www.becom-group.com/whatwedo/3dsensoren/) cameras, but can be adapted to other use cases easily.

## Documentation

The Doxygen sources in `docs/` are **stale** — `docs/mainpages/public/use.dox` still
describes a `minimal_toffy` binary and a web UI that no longer exist. Read the headers,
and these, first:

| | |
|---|---|
| [`cleanup/overview.md`](cleanup/overview.md) | What the code is: the `Frame` / `Filter` / `FilterBank` / `FilterFactory` model, repository layout, build facts, what happens on a run |
| [`cleanup/counters.md`](cleanup/counters.md) | Every measured number in one place, with the command that produces it |
| [`cleanup/`](cleanup/) | The `modules/core` cleanup programme: findings, plan, order, definition of done |

The mental model, in four nouns: a `Frame` is a string-keyed type-erased blackboard, a
`Filter` is `bool filter(const Frame& in, Frame& out)` configured from XML, a
`FilterBank` is a Filter that is also an ordered pipeline of Filters, and a
`FilterFactory` maps type-name strings to constructors. `Controller` and `Player` drive
it. `modules/core` holds all of that; `modules/filters` holds the processing filters and
`modules/bta` the Becom driver wrapper.

## Requirements

**[REQUIREMENTS.md](REQUIREMENTS.md)** is the supported floor and the only place those numbers are
kept: the deployed target is Ubuntu 18.04.5 / aarch64 with **gcc 7.5.0** and **glibc 2.27**, which is
what decides them — not the dev host. It also records the measured feature gaps (`std::filesystem`
is absent there; `[[deprecated]]` does not attach to enumerators), the dependency minimums including
the Boost 1.65.1 / 1.81.0 skew on the target, and the configure line the target actually uses.

Two consequences worth knowing before writing code: a binary built on a modern host fails at load on
the target because glibc 2.39 symbols do not exist in 2.27, so target builds happen on the target; and
`std::filesystem` is not available, which is why `P2-18` used POSIX helpers instead of porting to it.
Re-measure the floor with `tools/gcc-floor-probe.sh` (optionally `user@host` to run it on the target).

## Building

```sh
cmake -S . -B build                 # -DWITHOUT_PCL=ON, -DCMAKE_DISABLE_FIND_PACKAGE_bta=ON
cmake --build build -j"$(nproc)"
ctest --test-dir build --output-on-failure
```

`CMAKE_BUILD_TYPE` defaults to `Release`; `Debug` defines `CM_DEBUG`, which changes
`Filter`'s initial log level, so both are worth building. Optional dependencies are
detected by `find_package` and switch on `PCL_FOUND` / `HAS_BTA` — see
[`cleanup/overview.md`](cleanup/overview.md) for what each configuration does and does not
cover.

| Option | Default | Effect |
|---|---|---|
| `WITHOUT_PCL` | `OFF` | exclude the point-cloud classes; supported, and built in CI |
| `WITH_VISUALIZATION` | `ON` | viewer objects, needs a GUI |
| `WITH_PCL_CLOUDVIEW` | `OFF` | the PCL cloud viewer |
| `BUILD_TESTS` | `ON` | the `ctest` suite in `tests/` |
| `BUILD_STATIC` | `OFF` | static library instead of the shared one |

All four PCL × BTA combinations are expected to configure, build and pass `ctest`; see
[`cleanup/dod/per-pr.md`](cleanup/dod/per-pr.md).

`Welcome.txt` is a verbatim duplicate of this file's opening five lines (verified with
`diff`, not assumed). It is generated from nothing, so it drifts the moment one of those
lines is edited here and not there.

## Formatting

```sh
cmake --build build --target format         # rewrite modules/core in place
cmake --build build --target format-check   # check, do not write; non-zero on any deviation
```

Both come from [`cmake/Formatting.cmake`](cmake/Formatting.cmake) and cover
**`modules/core` only** — the same scope as `CORE_WERROR` (P3-4), because that is the
part of the tree the cleanup programme is actually holding to a standard. The rest of the
tree is not gated and is not formatted.

**Pinned version: clang-format 18.** The target looks for `clang-format-18` first and
falls back to whatever `clang-format` is on `PATH`, and warns at configure time if the
major differs. Different majors disagree about output, so a gate that accepted any version
would flip depending on which machine ran it.

Formatting your own changes, if you are working outside `modules/core`:

```sh
clang-format-18 -i path/to/file.cpp     # or: git clang-format --diff  (staged changes only)
```

### The reformat landed — and the gate landed with it

`modules/core` is formatted, and `format-check` runs as the `formatting` job in
`.github/workflows/ci.yml`. The gate went in **the same commit as the reformat** on purpose:
a gate added before the code complies is a permanently red build, and nobody keeps one. It was
also shown to be able to fail — rc 2 on a copy with one file deliberately mangled, rc 0 clean —
because a gate that cannot fail is not a gate (see counter 60 for the same lesson from ctest).

**23 files, +385/−344.** The C++ files are **code-identical modulo whitespace and comments**,
verified rather than asserted: comments were stripped with a small state machine (so a comment
cannot hide a change) and the remainder compared with whitespace removed. 22/22 pass that test;
the 23rd is `.clang-format` itself.

That identity is the result of two config decisions, not luck. The plan's warning that this
commit would **not** be whitespace-only was correct under the old config, and both causes were
then removed rather than accepted:

- **`BreakStringLiterals: false`.** With `true`, clang-format re-splits an author-written
  adjacent-literal boundary mid-word — `"...the only argument supplied "` / `"is the frame
  counter (an int)"` comes back as three literals with `"supplied "` on its own. Same churn
  either way (715 vs 719 lines), so the setting buys readability and greppable message text at
  no cost.
- **`// clang-format off` around `UNUSED`.** At `ColumnLimit: 80` the config turns
  `#define UNUSED(expr) do { (void)(expr); } while (0)` into four backslash-continued lines in
  an installed public header. The macro now sits in a guarded region; a guard macro that needs
  line continuations is harder to read and easier to get wrong at a call site.

One guess of mine was wrong and the numbers corrected it: I expected
`NamespaceIndentation: All` to fit the code better and shrink the diff. It does the opposite —
**715 lines** as configured, **2786** with `All`, **1140** with `BreakBeforeBraces: Allman` — so
the shipped config stays as it is. Churn was measured per variant before choosing, not after.

Everything else checked after the reformat: idempotent (second `format` run leaves the tree
byte-identical), `19/19 ctest`, `abi_surface.sh` matches the baseline with zero removals
(589 vs 563 is BTA-on vs the BTA-off baseline), both consumers rebuild against the reinstalled
stage with 0 errors, installed-header check **180 ok / 24 skipped / 0 broken**, and all 12
reformatted public headers compile standalone on **gcc 7.5.0 / aarch64**, the deployed floor
(`REQUIREMENTS.md`).

Skip it in blame with `.git-blame-ignore-revs`:

```sh
git config blame.ignoreRevsFile .git-blame-ignore-revs
```

Scope stays `modules/core` — the same footprint as `CORE_WERROR`. Widening it is a separate
decision with its own churn number, and `P3` notes below.

See [`cleanup/plan/build-and-hygiene.md`](cleanup/plan/build-and-hygiene.md) (P2-15).
