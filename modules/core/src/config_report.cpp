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

#include <toffy/config_report.hpp>

#include <sstream>

namespace toffy {

std::string ConfigIssue::toString() const
{
    return std::string(isError() ? "error: `" : "warning: `") + where +
           "`: " + what;
}

std::string ConfigReport::summary() const
{
    if (d_issues.empty()) return "ok";

    std::ostringstream s;
    const int e = errors();
    const int w = warnings();
    if (e) s << e << (e == 1 ? " error" : " errors");
    if (e && w) s << ", ";
    if (w) s << w << (w == 1 ? " warning" : " warnings");

    // The single-failure case is the common one, and making the caller ask for the
    // list to find out what happened would be the same complaint this type exists
    // to answer.
    for (const ConfigIssue& i : d_issues) {
        if (i.isError()) {
            s << "; first: `" << i.where << "`: " << i.what;
            break;
        }
    }
    return s.str();
}

std::string ConfigReport::text() const
{
    // Errors first: a UI that shows the first three lines should not be able to
    // show three warnings and hide the one thing that stopped a filter loading.
    std::ostringstream s;
    for (int pass = 0; pass < 2; ++pass) {
        for (const ConfigIssue& i : d_issues) {
            if ((pass == 0) != i.isError()) continue;
            if (s.tellp() > 0) s << "\n";
            s << i.toString();
        }
    }
    return s.str();
}

}  // namespace toffy
