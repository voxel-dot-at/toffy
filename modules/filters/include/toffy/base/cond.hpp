/*
   Copyright 2018 Simon Vogl <svogl@voxel.at>
                  Angel Merino-Sastre <amerino@voxel.at>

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
#pragma once

#include <string>

#include "toffy/filterbank.hpp"

namespace toffy {
namespace filters {
/**
 * @brief A conditional filter - run the encapulating filterbank if a condition
 * is met.
 * @ingroup Filters
 *
 */
class Cond : public FilterBank
{
   public:
    Cond();
    virtual ~Cond() {}

    virtual boost::property_tree::ptree getConfig() const;

    virtual int updateConfig(const boost::property_tree::ptree &pt);

    virtual bool filter(const Frame& in, Frame& out);

    void enable() { enabled = true; }
    void disable() { enabled = false; }

    // derived from FilterBank:
    virtual int loadConfig(const boost::property_tree::ptree& pt, const std::string& confFile = "");
    /**
     * @brief Say WHAT a do-nothing <cond/> means, instead of returning 0 and leaving
     *        the reader to guess.
     *
     * `loadConfig()` returns 0 when the `<cond/>` declares no dependent filters, and
     * that 0 is the case that DEFINED the convention -- it is a valid configuration, so
     * `0` could not mean "failure" (see `Filter::loadConfig`). A bare 0 in a report is
     * technically correct and useless, so the override states the situation the log
     * line already contained, which is what `tryLoadConfig()` being virtual is for.
     *
     * It calls `Filter::tryLoadConfig()` rather than reimplementing the conversion, so
     * the code-to-severity mapping stays in one place; the sentence is added alongside,
     * not instead -- `Cond` being a `FilterBank` subclass, its own item handling still
     * reports through the bank path.
     */
    toffy::ConfigReport tryLoadConfig(
        const boost::property_tree::ptree& pt) override;
    
   private:
    bool enabled;  ///< switch if the contained filters shall be run or not
    std::string opt_file;  ///< the filename of the sub-filterbank to load
};

}  // namespace filters
}  // namespace toffy
