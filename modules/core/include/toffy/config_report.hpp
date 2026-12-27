/*
   Copyright 2026 Simon Vogl <svogl@voxel.at>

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

#ifndef TOFFY_CONFIG_REPORT_HPP
#define TOFFY_CONFIG_REPORT_HPP

#include <string>
#include <utility>
#include <vector>

namespace toffy {

/**
 * @brief One thing worth saying about a configuration that was loaded.
 *
 * `where` names the thing -- a filter (`nop_3`), a config item (`filterGroup`), a
 * node (`<toffy>`) -- and `what` is a sentence a human can act on. Both are meant
 * to be shown, which is the whole point of this type: the reason a config was
 * rejected is currently written to a log and nowhere else, so a remote UI has
 * nothing to display (X5, A23).
 */
struct ConfigIssue
{
    enum Severity
    {
        Warning,
        Error
    };

    Severity severity;
    std::string where;
    std::string what;

    bool isError() const { return severity == Error; }

    /** "error: `<where>`: <what>" -- the shape used by text() and by the logs. */
    std::string toString() const;
};

/**
 * @brief The result of loading configuration. X5 / A23.
 *
 * WHY A LIST AND NOT A BOOL. Partial success is a legitimate outcome of loading a
 * pipeline, and not as a matter of taste: an empty `<cond>` is a valid
 * configuration (`Cond::loadConfig()` returns 0 for it, and `tests/test_cond.cpp`'s
 * `cond_empty` is the regression that stopped an earlier pass from treating
 * non-positive as fatal -- see the comment at `filterbank.cpp:150`), while an
 * unregistered filter name is not. One bit cannot separate those. So the answer is
 * a list, and `ok()` means "nothing failed to load", not "nothing was said".
 *
 * WHY A NEW TYPE RATHER THAN A NEW MEANING FOR THE OLD INT. The existing
 * `int`-returning loaders use four different conventions in adjacent functions
 * (`-1/1`, `0/1` where `0` is the failure, plain delegation, and a throw), and the
 * return type is not part of a C++ mangled name: `int loadConfig(const ptree&)`
 * and `ConfigReport loadConfig(const ptree&)` are the SAME symbol with different
 * calling conventions (a struct return is passed via a hidden pointer). Redefining
 * the old ones in place would let a stale plug-in `.so` link cleanly and corrupt
 * at runtime -- and `tools/abi_surface.sh`, which compares symbol names, would
 * report the baseline unchanged. Measured, not assumed. The new entry points
 * therefore have new names, so anything compiled against the old header fails to
 * link instead of failing silently.
 *
 * The legacy `int` entry points still work and their behaviour is unchanged; the
 * new `tryLoad*` ones collect instead of throwing.
 */
class ConfigReport
{
   public:
    ConfigReport() {}

    /** @brief Something went wrong, and the thing it happened to was not loaded. */
    void error(std::string where, std::string what)
    {
        push(ConfigIssue::Error, std::move(where), std::move(what));
    }

    /**
     * @brief Worth showing, but nothing failed.
     *
     * This is where the legacy return codes go when they cannot be trusted: a
     * filter returning 0 may mean "rejected" or "valid but empty", and guessing
     * would be worse than reporting the ambiguity.
     */
    void warning(std::string where, std::string what)
    {
        push(ConfigIssue::Warning, std::move(where), std::move(what));
    }

    /** @brief Append every issue of `other`. Used to roll a sub-bank up into its parent. */
    void merge(const ConfigReport& other)
    {
        for (const ConfigIssue& i : other.d_issues) d_issues.push_back(i);
    }

    /** @brief Nothing at all to say -- not even a warning. */
    bool clean() const { return d_issues.empty(); }

    /** @brief Nothing failed. Warnings may still be present. */
    bool ok() const
    {
        for (const ConfigIssue& i : d_issues)
            if (i.isError()) return false;
        return true;
    }

    const std::vector<ConfigIssue>& issues() const { return d_issues; }

    int errors() const { return count(ConfigIssue::Error); }
    int warnings() const { return count(ConfigIssue::Warning); }

    /**
     * @brief One line, for a log or a status bar: "ok", "1 error, 2 warnings",
     * followed by the first error so the common single-failure case needs no
     * second call.
     */
    std::string summary() const;

    /** @brief One line per issue, errors first. For a UI or a log record. */
    std::string text() const;

   private:
    void push(ConfigIssue::Severity s, std::string where, std::string what)
    {
        ConfigIssue i;
        i.severity = s;
        i.where = std::move(where);
        i.what = std::move(what);
        d_issues.push_back(i);
    }

    int count(ConfigIssue::Severity s) const
    {
        int n = 0;
        for (const ConfigIssue& i : d_issues)
            if (i.severity == s) ++n;
        return n;
    }

    std::vector<ConfigIssue> d_issues;
};

}  // namespace toffy

#endif  // TOFFY_CONFIG_REPORT_HPP
