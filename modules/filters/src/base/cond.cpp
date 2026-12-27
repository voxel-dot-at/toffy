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
#include <iostream>

#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <boost/date_time/posix_time/posix_time.hpp>


#include "toffy/base/cond.hpp"

using namespace toffy;
using namespace toffy::filters;
using namespace cv;
using namespace std;

static std::string theName("cond");
static int counter = 0;

Cond::Cond() : FilterBank(theName, counter++), enabled(false), opt_file("cond.xml") {}

bool Cond::filter(const Frame& in, Frame& out)
{
    toffy::log::debug() << __FUNCTION__ << " " << id();

    if (enabled) {
        return FilterBank::filter(in, out);
    }

    return true;
}

boost::property_tree::ptree Cond::getConfig() const
{
    boost::property_tree::ptree pt;

    pt = Filter::getConfig();

    pt.put("options.file", opt_file);
    pt.put("options.enabled", enabled);

    return pt;
}

int Cond::updateConfig(const boost::property_tree::ptree& pt)
{
    toffy::log::debug() << __FUNCTION__ << " " << id();

    using namespace boost::property_tree;

    Filter::updateConfig(pt);

    enabled = pt.get<bool>("options.enabled", enabled);

    toffy::log::debug() << __FUNCTION__ << " " << id() << " enabled? " << enabled;
    return 1;  // applied (A23: updateConfig reports a result)
}

int Cond::loadConfig(const boost::property_tree::ptree& pt, const std::string& confFile)
{

    toffy::log::debug() << "Cond::loadConfig " << id() << " " << confFile << " " << pt.begin()->first;
    if (pt.begin()->first != type()) {
        // on sub-filterbanks that are loaded by Cond, the overloaded loadConfig is called ... pass the call up to where it belongs: 
        toffy::log::debug() << "Cond::loadConfig " << id() << " .. not for us, passing up.";
        return FilterBank::loadConfig(pt, confFile);
    }

    const boost::property_tree::ptree& self = pt.get_child( "cond" );

    enabled = self.get<bool>("options.enabled", enabled);
    toffy::log::debug() << "Cond::loadConfig " << id() << " enabled? " << enabled;
    boost::optional<const boost::property_tree::ptree& > pfilters = self.get_child_optional( "filterBank" );

    if( pfilters ) {
        toffy::log::debug() << "Cond::loadConfig " << id() << " has filterBank :)";

        return FilterBank::loadConfig(confFile, pfilters->begin(), pfilters->end());
    }
    boost::optional<const boost::property_tree::ptree& > pfile = self.get_child_optional( "file" );
    if( pfile ) {
        toffy::log::debug() << "Cond::loadConfig " << id() << " has file :) " << pfile->data();

        return FilterBank::loadFileConfig(pfile->data());
    }

    toffy::log::warning() << "Cond::loadConfig " << id() << " no dependent filters defined! Use filterBank or file!" ;

    return 0;
}

toffy::ConfigReport Cond::tryLoadConfig(const boost::property_tree::ptree& pt) {
  // The base does the code translation (and, for a <cond> that DOES declare filters,
  // runs the whole nested item loop). Nothing is added unless the legacy code was 0.
  toffy::ConfigReport rep = Filter::tryLoadConfig(pt);
  if (rep.clean()) {
    return rep;
  }
  // The same two lookups loadConfig() itself makes, so the sentence and the code
  // cannot disagree about what "declares nothing" means. Both node shapes are
  // handled: the FilterBank path hands over {cond: {...}}, a direct call passes the
  // cond node itself.
  const boost::optional<const boost::property_tree::ptree&> self =
      pt.get_child_optional("cond");
  const boost::property_tree::ptree& node = self ? *self : pt;
  // "filterBank", not "filters" -- those are the two names loadConfig() actually
  // looks for, and the first draft of this check said <filters>, which would have put
  // a FALSE sentence in the report for every real config (they all use <filterBank>).
  // The report is only worth having if each sentence is true of the node it names.
  if (!node.get_child_optional("filterBank") && !node.get_child_optional("file")) {
    rep.warning(
        name(),
        "declares neither <filterBank> nor <file>, so it applies nothing and controls "
        "nothing -- a valid configuration (this is the case that defines result code "
        "0), but if something was meant to branch on this <cond/>, that branch can "
        "never be taken");
  }
  return rep;
}
