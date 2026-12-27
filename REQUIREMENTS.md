# Minimum requirements — the supported floor

**This file is the canonical home for the supported floor.** Everything in the stack — `toffy`,
`toffy-oatpp` and `toffy-oatpp-web-ui`, plus the camera-stack application — takes its minimums from
here, and other documents link to it rather than restating numbers. It lives in `toffy` because that is
the library every other component builds against, so the promise travels with what it applies to.

**The floor is the deployed machine, not the development host.** This is the single place the
supported minimums are written down; other documents link here instead of restating numbers, so there
is one thing to correct when the target changes.

Measured **2026-12-24** on both ends. Reproduce with `tools/gcc-floor-probe.sh` (`toffy/tools/...` — it travels with the library) (dev host) and
`tools/gcc-floor-probe.sh <user>@<target-host>` (target) — the script copies itself over and reports
what each compiler actually accepts, which is the only way the feature table below stays honest.

| | dev host | **target floor** |
| :-- | :-- | :-- |
| host | `aarch64` workstation | `aarch64` target appliance (internal; see the deploy notes) |
| OS | Ubuntu 24.04 | **Ubuntu 18.04.5 LTS**, kernel `4.9.253`, `aarch64` |
| glibc | 2.39 | **2.27** |
| C++ compiler | gcc 13.3 | **gcc 7.5.0** (`gcc -dumpversion` → `7`) |
| CMake | 3.28.3 | 3.26.0 (`/usr/local/bin/cmake`, not apt) |
| OpenCV | 4.6.0 | **4.1.1** |
| PCL | 1.14.0 (apt) | **1.12.1**, in `/usr/local` (not apt) |
| Boost | — | **1.65.1 (apt) and 1.81.0 (`/usr/local`) both present** — see the hazard below |
| log4cplus | 2.0.8 (apt) | **2.2.1, built from source** into `~/toffy2/image` (apt has none) |
| BTA SDK | vendored | `libbta.so.3` — **3.3.1 is a hard floor** (3.3.11 also present) |
| oatpp | 1.4.0 (+swagger, websocket) | 1.4.0 (+swagger, websocket) |
| protobuf | 3.21.12 | `libprotoc 22.2` |
| node / npm | v24.14.1 / 11.11.0 | **absent** — the web UI is never built on the target |
| free disk `/` | plenty | **~507 MB** |

`cmake_minimum_required(VERSION 3.10)` in `toffy/CMakeLists.txt:1`, and
`set(CMAKE_CXX_STANDARD 17)` + `CMAKE_CXX_STANDARD_REQUIRED ON` at lines 10–11. C++17 is therefore
the *declared* standard, but on the floor compiler it means **the gcc-7 subset of C++17** — see below.

## Why the floor is 18.04

The camera stack is deployed on the target appliance, which runs Ubuntu 18.04.5 with the vendor BTA SDK. The
proprietary `libbta` and the machine it drives decide this, and they are not ours to move. Anything
built here and copied there is wrong before it starts: **glibc 2.39 symbols do not exist in 2.27**, so
a host-built binary fails at load, not at compile. Target builds happen **on the target** (or in a
matching sysroot) — `image/` on the dev host is for development, never the source of a deployed binary.

## Feature availability, measured on gcc 7.5.0 / aarch64 (`-std=c++17`)

| feature | on the floor compiler | consequence |
| :-- | :-- | :-- |
| `std::filesystem` | **NOT USABLE** — `<filesystem>: No such file or directory` | Never in shipped code. Three tests still use it and cannot build on the target — open item below |
| `[[deprecated]]` on an **enumerator** | **NOT USABLE** — parse error, not a warning | Deprecation of enum values can only be a comment. This is why `Controller::CERROR`'s alias in `P2-13` carries documentation instead of an attribute (`controller.hpp`) |
| `[[deprecated]]` on a **function** | OK | Works: this is how `Frame::getSertMatPtr()` was deprecated in `P2-11` |
| `inline` variables | OK | `guiViewerTypeName` etc. are safe |
| `std::optional`, `std::string_view` | OK | safe |
| structured bindings, `if constexpr` | OK | safe |
| `std::shared_mutex` | OK | safe |
| enum value aliases (`CERROR = ERROR`, frozen numbers) | OK back to `-std=c++98` with `-Wall -Wextra -pedantic` | the `P2-13` alias shape is safe on every toolchain |

Re-run `tools/gcc-floor-probe.sh` (`toffy/tools/...` — it travels with the library) on **both** ends after any toolchain change; a feature that works on
the host and not on the target is not available, and the reverse mistake costs a redeploy to discover.

## ⚠ Boost version skew on the target (measured, not inferred)

The deployed `boxes` binary loads **two different builds of the same libraries in one process**:

```
libboost_filesystem.so.1.81.0  => /usr/local/lib/...          (via libtoffy / boxes)
libboost_iostreams.so.1.81.0   => /usr/local/lib/...
libboost_filesystem.so.1.65.1  => /usr/lib/aarch64-linux-gnu/ (via PCL 1.12)
libboost_iostreams.so.1.65.1   => /usr/lib/aarch64-linux-gnu/
libboost_system.so.1.65.1      => /usr/lib/aarch64-linux-gnu/
```

`objdump -p` on the target's `libtoffy.so.2.1.0` shows `NEEDED libboost_filesystem.so.1.81.0`, while
`libpcl_io.so.1.12` needs `1.65.1`. Both load, because the SONAMEs differ — so this fails silently
rather than refusing to start. Two copies of a library with global state (`boost::filesystem`'s locale
and path facets, `iostreams`' registry) in one address space is a real hazard, and it is why
`P2-18` removing Boost.Filesystem from toffy's own code **did not** make the `NEEDED` entry go away:
it comes in through the PCL link line, not from toffy calling it.

Any future Boost bump has to be done for PCL and toffy together, or the skew widens.

## Building for the target

The target's own configure line, read from its `CMakeCache.txt` rather than reconstructed:

```sh
# on the target appliance, in ~/toffy2/toffy
/usr/local/bin/cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$HOME/toffy2/image \
  -DWITHOUT_PCL=OFF -DWITH_VISUALIZATION=ON -DCORE_WERROR=ON -DBUILD_TESTS=OFF
```

- The install prefix is a **private prefix** `~/toffy2/image`, which is where log4cplus 2.2.1 and
  `toffy.pc` live; `PKG_CONFIG_PATH` must include `~/toffy2/image/lib/pkgconfig` or `log4cplus` is
  not findable, and `toffy` resolves it by `pkg_search_module(LOG4CPLUS REQUIRED log4cplus)`
  (`toffy/CMakeLists.txt:426`) because Ubuntu's `find_package(log4cplus)` exports a `libnsl.so` the
  package does not depend on.
- `BUILD_TESTS=OFF` there is deliberate: **~507 MB free on `/`** and gtest builds are not affordable
  next to the existing trees. Tests run on the dev host via `./image/build.sh`.
- `~/toffy2/image/lib` carries **two log4cplus sonamas** — `liblog4cplus.so.3` (what `libtoffy`
  actually needs) and `liblog4cplus.so.11` (stray). Only `.so.3` is in use; the other is a leftover
  from a differently-versioned source build and should not be trusted as "the" log4cplus.

## Open items this implies

These are facts with no fix yet, recorded here so they are not rediscovered as mysteries:

1. **Three tests use `std::filesystem`** and so cannot build on the target. Either the tests become
   target-buildable or the target's test coverage stays permanently zero (it already is, by the disk
   constraint above).
2. **Boost 1.65.1 / 1.81.0 skew** on the target — see the section above.
3. **`libtoffy.so.2.0.0` still sits in the dev staging prefix** (`~/proj/vxl_toffy/stage/lib`) with
   nothing requiring it, which is how a stale consumer keeps resolving instead of failing loudly.
