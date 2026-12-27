/*
   Copyright 2026 VoXel Lift GmbH

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

       http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.
*/

/**
 * @file
 * @brief The contract a dlopen'ed toffy plug-in must satisfy, and the version
 *        it must declare.
 * @ingroup Plugins
 *
 * WHY A VERSION SYMBOL AT ALL
 * ---------------------------
 * `plugins.cpp` used to require one symbol from a plug-in: `init`. That checks
 * the plug-in is *shaped* like a toffy plug-in. It does not check the thing that
 * actually matters, which is that the plug-in was built against **this** toffy —
 * and no linker can check that, for reasons worth stating because they are the
 * whole hazard:
 *
 *   - The mangled name of a virtual call is the *declaration's* name. It does
 *     not encode the vtable layout. Append a virtual to `Filter` and every
 *     existing call site keeps resolving to the same symbol — while the slot it
 *     indexes now holds a different function.
 *   - A return type is not part of the mangled name either, so changing
 *     `int f(const ptree&)` to `ConfigReport f(const ptree&)` changes the
 *     calling convention (a struct return goes through a hidden pointer) without
 *     changing the symbol.
 *   - Neither `dlopen` nor `nm` reports either case. With `RTLD_LAZY` — which
 *     `plugins.cpp` uses — not even an undefined symbol is reported until the
 *     call happens.
 *
 * So the mismatch is not a link error. It is a wrong-typed call through a vtable
 * the two sides disagree about, at the first virtual dispatch, in a process that
 * already considers the library loaded. The only cheap defence is to make the
 * plug-in *say* which ABI it was built against and refuse anyone who does not
 * say, or says something else. `tests/test_filter_overloads.cpp` pins the layout
 * for code compiled with the library; this pins it for code compiled without it.
 *
 * WHEN TO BUMP `TOFFY_PLUGIN_ABI_VERSION`
 * ---------------------------------------
 * Bump it whenever the plug-in ABI changes — that is, whenever anything a
 * plug-in can see changes shape:
 *
 *   - any change to `Filter`'s vtable (a virtual added, removed, reordered) or
 *     to `Filter`'s data members;
 *   - the same for any class a plug-in can subclass or that a plug-in passes
 *     across the boundary by value or as a member (`Frame`, `SlotDataType`,
 *     `ConfigReport` if a plug-in ever overrides something returning it);
 *   - a signature change to `init` or to `CreateFilterFn`.
 *
 * Do NOT bump for: a new free function, a new non-virtual method, a new enum
 * value appended at the end, a doc change, or an internal refactor that moves
 * code between `.cpp` files. Bumping on those costs every plug-in a rebuild for
 * nothing, and a version that is always out of date teaches people to ignore it.
 *
 * This header lives under `libraries/`, not `modules/core/`, because the loader
 * that enforces it (`libraries/src/common/plugins.cpp`) is below core and the
 * layering gate (`tools/cmake-layering.sh`, `tests/test_layering.cpp`) will not
 * let core's headers be pulled into it. Both sides include this one header,
 * which is also the precedent: `plugins.hpp` next to it already names
 * `FilterFactory`.
 */

#ifndef TOFFY_COMMON_PLUGIN_ABI_HPP
#define TOFFY_COMMON_PLUGIN_ABI_HPP

/**
 * @brief The plug-in ABI this libtoffy implements.
 *
 * Version 2. The history, the convention behind it, and why it moved ahead of
 * the code are documented on @ref pluginAbiChangelog rather than here, because
 * the number is only the readable part of a rule: bump it when anything a plug-in
 * can see changes SHAPE (vtable slots, layout of a class a plug-in can subclass or
 * pass across the boundary), and do not bump it for new free functions, new
 * non-virtuals, or appended enum values -- a version that always moves teaches
 * everyone to ignore it.
 */
#define TOFFY_PLUGIN_ABI_VERSION 2

/** @brief The symbol name a plug-in must export. Kept separate from the macro so
 *         the loader and the error messages cannot disagree about the spelling. */
#define TOFFY_PLUGIN_ABI_SYMBOL "toffy_plugin_abi_version"

/**
 * @brief Put this in a plug-in's translation unit to export the version.
 *
 * A macro rather than a header-defined function on purpose: the value has to be
 * baked into the *plug-in* at its compile time, which is the only moment the
 * answer is known. A function living in libtoffy would always report the
 * loader's own version and the check would compare a thing with itself.
 */
#define TOFFY_PLUGIN_ABI_EXPORT()                     \
    extern "C" int toffy_plugin_abi_version(void)     \
    {                                                 \
        return TOFFY_PLUGIN_ABI_VERSION;              \
    }

/**
 * @page pluginAbiChangelog Plug-in ABI version history
 *
 * @section abi1 Version 1 -- the check itself
 * No plug-in exported a version before this check existed, so every binary built
 * against any earlier toffy was refused and had to be rebuilt. Starting at 1 rather
 * than borrowing the library's major version keeps the two independent: libtoffy 2.2
 * and 2.3 can carry the same plug-in ABI, and a bump can happen inside a patch
 * release if a vtable has to move.
 *
 * @section abi2 Version 2 -- `load` and `update` share one result integer
 * DECIDED 2026-12-27: `Filter::loadConfig()` and `Filter::updateConfig()` both return
 * one result integer with one meaning. `updateConfig()` is `void` today.
 *
 * Why a bump is needed at all when nothing else moves: **a return type is not part of
 * a C++ mangled name.** `void Filter::updateConfig(const ptree&)` and
 * `int Filter::updateConfig(const ptree&)` mangle identically. A plug-in whose
 * `updateConfig` returns nothing, called through the new signature, leaves its caller
 * reading a return register the callee never wrote. `dlopen` does not see it, the
 * linker does not see it, and `tools/abi_surface.sh` compares symbol names so it
 * reports the baseline unchanged. The vtable layout is untouched -- no slot added,
 * moved or removed -- so the pinned virtual-slot count (kept with the CI wiring in the upstream
 * repository) stays at 14 and the byte offsets
 * pinned in `tests/test_filter_overloads.cpp` do not move. This is purely a calling-
 * convention disagreement, which is the class of breakage the version symbol exists
 * for.
 *
 * @subsection abi2convention The convention being standardised on
 *   - `> 0`  applied successfully.
 *   - `0`    nothing applied -- not an error. `Cond`'s valid empty configuration is
 *            what forced this definition: `cond_empty` proves `0` can be a perfectly
 *            good outcome, so "0 means failure" was wrong for half the tree and the
 *            only honest reading of the old mixture was "ambiguous".
 *   - `< 0`  failed to apply. Reason goes to the log and `errMsg()` on the legacy
 *            path, and into a `ConfigReport` on the `tryLoad*` path.
 *
 * @subsection abi2sequencing Why the bump lands before the code
 * Deliberate, and it costs something. Between this commit and the one changing the
 * signatures, a v1 plug-in is refused even though it would still have worked, because
 * nothing observable has moved yet. Accepting that is cheaper than the alternative: a
 * plug-in rebuilt during that window against a `1` header would then run against a
 * library whose `updateConfig` returns `int`, which is exactly the silent disagreement
 * this number exists to prevent. Refusing a build early is loud; trusting a wrong
 * binary is not.
 *
 * The code change itself is measured, not estimated: 47 out-of-line `void
 * updateConfig` definitions across 45 classes, 48 header declarations, 27 `loadConfig`
 * definitions. Two behaviour changes ride with it, listed in
 * `cleanup/plan/controller-extraction.md` under "A23 -- DECIDED", because those are
 * the parts that can break a running pipeline rather than a compile.
 */

#endif  // TOFFY_COMMON_PLUGIN_ABI_HPP
