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
#include <boost/lexical_cast.hpp>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <boost/date_time/posix_time/posix_time.hpp>
#include <boost/foreach.hpp>

#include "toffy/filterbank.hpp"
#include "toffy/filter_helpers.hpp"
#include <toffy/common/plugins.hpp>
#include <iostream>

// POSIX only: toffy has no Windows plugin loader (P2-2, cleanup/findings/build.md).
#include <dlfcn.h>

using namespace toffy;
using namespace std;
using namespace cv;

std::size_t FilterBank::_filter_counter = 1;
const std::string FilterBank::id_name = "filterBank";

FilterBank::~FilterBank() { clearBank(); }

bool FilterBank::filter(const Frame& in, Frame& out)
{
    using namespace boost::posix_time;

    // No setLoggingLvl() here or in the loop (P2-8). This used to run the bank's
    // own level, then each child's, then the bank's again after every child --
    // three reconfigurations of the *process-wide* logging core per filter per
    // frame, with the effective level ending up as whichever filter ran last.
    // The logging level is application state now; see Filter::setGlobalLogLevel.
    for (size_t i = 0; i < _pipe.size(); i++) {
        bool success = false;

        ptime start = microsec_clock::local_time();
        try {
            success = _pipe[i]->filter(in, out);

        } catch (std::exception& e) {
            toffy::log::error() << name() << "::" << __FUNCTION__
                                << " Exception in " << _pipe[i]->name();
            toffy::log::error()
                << name() << "::" << __FUNCTION__ << " " << e.what();
        }

        boost::posix_time::time_duration diff =
            microsec_clock::local_time() - start;
        if (!success) {
            toffy::log::info()
                << id() << "::filter" << i << "\t" << diff.total_milliseconds()
                << "\t" << _pipe[i]->name() << "\t failed!" << endl;
            return false;
        }

        // toffy::log::debug()
        //    << id() << "::filter" << i << "\t" << _pipe[i]->name() << "\t done"
        //    << "\t duration: " << diff.total_microseconds() << " us";
    }
    // One arrival signal per completed pass (P2-7: a mutex + condition_variable
    // in this process, not an interprocess semaphore).
    signalReady();
    return true;
}

boost::property_tree::ptree FilterBank::getConfig() const
{
    toffy::log::debug() << __FUNCTION__ << id();
    boost::property_tree::ptree pt;

    for (size_t i = 0; i < _pipe.size(); i++) {
        pt.put_child(_pipe[i]->id(), _pipe[i]->getConfig());
    }
    return pt;
}

int FilterBank::handleConfigItem(
    const std::string& configFile,
    const boost::property_tree::ptree::const_iterator& it)
{
    if (it->first == "filterGroup") {
        // recurse into external config file
        //
        // static_pointer_cast, not the C-cast that was here: createFilter()
        // hands back a FilterPtr (P2-5) and the sub-class pointer has to come
        // out of the same control block, not be re-derived from a raw address.
        FilterPtr group = ff->createFilter(it->first);
        if (!group) {
            toffy::log::error()
                << "Error creating FilterBank for filterGroup in: "
                << configFile;
            return -1;
        }
        FilterBank* fb = static_cast<FilterBank*>(group.get());
        toffy::log::debug() << "FG RECURSE NEW FB #" << it->second.size() << " "
                            << it->second.data();
        fb->loadFileConfig(it->second.data());
        // add() shares; `group` going out of scope here does not destroy it.
        add(std::move(group));
        // Ignore comments and global options
    } else if (it->first == "<xmlcomment>" || it->first == "globals" ||
               it->first == "plugins") {
        ;
    } else {
        toffy::log::debug()
            << "FB LOAD FILTER:: " << it->first << " || " << it->second.size();
        // instantiate new filter instance, configure and add it.
        FilterPtr f = instantiateFilter(it);
        if (f) {
            add(std::move(f));
        } else {
            // A23: -1, replacing the 0 that used to be here. This is the "no such
            // filter type" case, and under the convention that is a FAILURE to apply,
            // not a legitimate "nothing applied" -- which matters twice over. It is
            // what keeps the legacy throw alive: the old loop counted 0 as an error,
            // so the throw for an unknown type was running on a value whose agreed
            // meaning had nothing to do with it (and the test that pins that throw,
            // UnregisteredFilterIsNamedAndTheLegacyThrowStays, failed the moment the
            // loop moved to `ret < 0` -- the pairing was load-bearing and invisible).
            // It also puts this case next to the one above it: a failed <filterGroup>
            // already returned -1 here, and `if (!ret)` did not count THAT, so the two
            // failure modes of the same function disagreed about which one mattered.
            return -1;
        }
    }
    return 1;
}

FilterPtr FilterBank::instantiateFilter(
    const boost::property_tree::ptree::const_iterator& it)
{
    toffy::log::debug() << "FB INSTANTIATE FILTER:: " << it->first << endl;
    // The FilterPtr created by the factory is passed straight through: this
    // function configures a filter somebody else has already given ownership of
    // (to the caller, which is normally handleConfigItem() -> add()).
    FilterPtr f = ff->createFilter(it->first);
    if (f) {
        boost::property_tree::ptree pnode;
        pnode.add_child(it->first, it->second);
        string old = f->name();

        toffy::log::debug()
            << "FB INSTANTIATE FILTER:: config " << it->first << endl;
        f->bank(this);
        // The return value is deliberately not checked here, and P0-12 does not
        // change that. Making it fatal looks obvious but is not: the codebase
        // has no agreed meaning for a non-positive loadConfig() (finding A23).
        // Cond::loadConfig() returns <= 0 for a merely *empty* cond, which is a
        // valid configuration -- treating it as an error aborts config loading
        // (observed: ctest cond_empty). Propagating failures requires settling
        // A23 first, so it is out of scope for this item.
        f->loadConfig(pnode);
        //ff->renameFilter(f, old, f->name());
        return f;
    } else {
        LOG(warning) << " unknown filter " << it->first << " ignored!";
        return 0;
    }
}

int FilterBank::loadConfig(
    const std::string& configFile,
    const boost::property_tree::ptree::const_iterator& begin,
    const boost::property_tree::ptree::const_iterator& end)
{
    toffy::log::debug() << "FilterBank::" << type() << "::" << __FUNCTION__
                        << "(begin, end)";
    // One loop for both entry points (see loadConfigItems): the legacy path passes
    // a null report, which keeps its behaviour identical -- including the
    // `if (!ret)` rule, which counts 0 as an error and a -1 (a failed filterGroup)
    // as NOT one. tryLoadConfig does report a -1; the divergence is recorded rather
    // than silently corrected, because correcting it changes which configurations
    // throw.
    const int errors = loadConfigItems(configFile, begin, end, nullptr);
    if (errors) {
        LOG(error) << errors
                   << " errors detected! Expect this application to FAIL!";
        // but ok, you're the boss...
        throw std::runtime_error("filterBank::loadConfig() failure");
    }
    return 1;
}

void FilterBank::add(FilterPtr f)
{
    if (!f) {
        // Refused rather than pipelined: the next filter() would dereference it
        // with nothing left in the log to say where it came from.
        toffy::log::warning() << id() << "::add: ignoring null filter";
        return;
    }
    _pipe.push_back(std::move(f));
    //_filters.insert(std::pair<std::string, Filter*>(f->name(),f));
}

void FilterBank::insert(int pos, FilterPtr f)
{
    if (!f) {
        toffy::log::warning() << id() << "::insert: ignoring null filter";
        return;
    }
    // pos == size() is a legal insert position (append); anything outside
    // [0, size()] used to be undefined behaviour, because the old body did
    // `_pipe.insert(_pipe.begin() + pos, f)` unchecked.
    if (pos < 0 || static_cast<size_t>(pos) > _pipe.size()) {
        toffy::log::error() << id() << "::insert: position " << pos
                            << " out of range 0.." << _pipe.size();
        throw std::out_of_range("FilterBank::insert: position " +
                                std::to_string(pos) + " out of range 0.." +
                                std::to_string(_pipe.size()));
    }
    _pipe.insert(_pipe.begin() + pos, std::move(f));
}

int FilterBank::loadConfig(const boost::property_tree::ptree& pt,
                           const std::string& confFile /*= ""*/)
{
    toffy::log::debug() << __FUNCTION__ << " " << __LINE__ << " " << confFile;
    // const boost::property_tree::ptree& ptRead = pt;
    boost::optional<const boost::property_tree::ptree&> pfilters =
        pt.get_child_optional("toffy");
    //TODO we keep working with configs not enclosed in a root <toffy> for compatibility
    if (!pfilters) {
        toffy::log::warning()
            << "Could not open config file: " << "Missing root node <toffy>.\n"
            << "Add <toffy> as root node to remove this error.";
        return -1;
    } else {
        const boost::property_tree::ptree& ptRead = *pfilters;
        toffy::log::debug()
            << __FUNCTION__ << " first node " << ptRead.begin()->first;
        loadGlobals(ptRead);
        return loadConfig(confFile, ptRead.begin(), ptRead.end());
    }
}

int FilterBank::loadFileConfig(const std::string& confFile)
{
    toffy::log::debug() << __FUNCTION__ << " FilterBank " << confFile;

    boost::property_tree::ptree pt;
    try {
        boost::property_tree::read_xml(confFile, pt);

        toffy::log::debug()
            << __FUNCTION__ << " first node " << pt.begin()->first;

    } catch (boost::property_tree::xml_parser_error& e) {
        toffy::log::error() << "FB Could not open config file: " << e.filename()
                            << ". " << e.what() << ", in line: " << e.line();
        return -1;
    }
    // if needed for inherited filterbanks, use FilterBank:: here to avoid confusion with embedded files
    return loadConfig(pt, confFile);
}

int FilterBank::loadConfigItems(
    const std::string& configFile,
    boost::property_tree::ptree::const_iterator begin,
    boost::property_tree::ptree::const_iterator end, ConfigReport* rep)
{
    int errors = 0;
    for (boost::property_tree::ptree::const_iterator it = begin; it != end;
         ++it) {
        toffy::log::debug()
            << "FB  iter " << it->first << "\t" << it->second.size();
        if (rep == NULL) {
            // The legacy path, unchanged: same virtual, same error rule.
            const int ret = this->handleConfigItem(configFile, it);
            // A23: `ret < 0`, replacing `if (!ret)`. The old rule was wrong in both
            // directions and the measurement of who is affected is in
            // cleanup/plan/controller-extraction.md ("A23 -- DECIDED"): only ONE live
            // filter returns 0 from loadConfig (Cond, when a <cond/> declares no
            // dependent filters -- a valid configuration; DistAmpl's `return 0` looked
            // like a second case and is inside a /* */ block), so under the old rule a
            // perfectly valid empty <cond/> incremented `errors` and a config with one
            // of them could abort a pipeline that had always worked. The other
            // direction: `handleConfigItem` returns -1 when a nested <filterGroup>
            // failed, and `!ret` did not count that, so a failing sub-bank never
            // reached the throw. Both fixes land together because both follow from the
            // one convention; the tests are config_convention's BankCountsOnlyRealErrors
            // and CondEmptyDoesNotAbortTheBank.
            if (ret < 0) errors++;
        } else if (!handleConfigItemReporting(configFile, it, *rep)) {
            errors++;
        }
    }
    return errors;
}

bool FilterBank::handleConfigItemReporting(
    const std::string& configFile,
    const boost::property_tree::ptree::const_iterator& it, ConfigReport& rep)
{
    // The same three branches as handleConfigItem(), with the reason captured at
    // each point where the legacy version returns a bare int or drops one. Object
    // graph effects are identical: a created filter is added whether or not it
    // liked its configuration, exactly as the legacy path does.
    const std::string name = it->first;
    const std::string where =
        configFile.empty() ? name : configFile + "/" + name;

    if (name == "filterGroup") {
        FilterPtr group = ff->createFilter(name);
        if (!group) {
            rep.error(where, "the filterGroup sub-bank could not be created");
            return false;
        }
        FilterBank* fb = static_cast<FilterBank*>(group.get());
        const std::string ref = it->second.data();
        ConfigReport child;
        child.merge(
            fb->tryLoadFileConfig(ref));  // legacy dropped this return value
        add(std::move(group));
        rep.merge(child);
        return child.ok();
    }

    if (name == "<xmlcomment>" || name == "globals" || name == "plugins")
        return true;  // skipped by design

    FilterPtr f = ff->createFilter(name);
    if (!f) {
        rep.error(where,
                  "no filter type `" + name +
                      "` is registered, so this part of the pipeline is "
                      "missing; check the spelling or load the plugin that "
                      "provides it");
        return false;
    }

    boost::property_tree::ptree pnode;
    pnode.add_child(name, it->second);
    f->bank(this);
    // The one place the filter's own answer is captured. The legacy path calls
    // f->loadConfig() and ignores the value, on the documented grounds that no
    // meaning was ever agreed (A23); Filter::tryLoadConfig keeps the ambiguity
    // visible instead of deciding it here.
    rep.merge(f->tryLoadConfig(pnode));
    add(std::move(f));
    return true;
}

ConfigReport FilterBank::tryLoadFileConfig(const std::string& confFile)
{
    ConfigReport rep;
    boost::property_tree::ptree pt;
    try {
        boost::property_tree::read_xml(confFile, pt);
    } catch (boost::property_tree::xml_parser_error& e) {
        rep.error(confFile, "could not be read: " + std::string(e.what()) +
                                " (line " + std::to_string(e.line()) + ")");
        return rep;
    }
    rep.merge(tryLoadConfig(pt, confFile));
    return rep;
}

ConfigReport FilterBank::tryLoadConfig(const boost::property_tree::ptree& pt,
                                       const std::string& confFile)
{
    ConfigReport rep;
    boost::optional<const boost::property_tree::ptree&> root =
        pt.get_child_optional("toffy");
    if (!root) {
        // The legacy path logs this as a warning whose own text calls it an error,
        // and returns -1. Here it is an error with a sentence saying what to do.
        rep.error(
            confFile.empty() ? "<toffy>" : confFile,
            "no `<toffy>` root node, so nothing was loaded; add `<toffy>` "
            "as the document root");
        return rep;
    }
    // The value filterbank.cpp:238 used to discard is merged into the report.
    rep.merge(tryLoadGlobals(*root));
    loadConfigItems(confFile, root->begin(), root->end(), &rep);
    return rep;
}

ConfigReport FilterBank::tryLoadGlobals(const boost::property_tree::ptree& pt)
{
    ConfigReport rep;
    const int rc = loadGlobals(pt);
    if (rc < 0) {
        rep.error("globals", "loading the `<globals>` block failed (code " +
                                 std::to_string(rc) + ")");
    }
    // rc == 0 means there was no <globals> node at all, which is legitimate:
    // globals are optional, and reporting it would make every config noisy.
    return rep;
}

std::vector<const Filter*> FilterBank::filters() const
{
    // One pass, no allocation beyond the result. Deliberately not a copy of the
    // FilterPtr vector: handing out shared_ptr<Filter> would let a caller keep a
    // filter alive past remove(), which the bank does not expect.
    std::vector<const Filter*> out;
    out.reserve(_pipe.size());
    for (const auto& f : _pipe) out.push_back(f.get());
    return out;
}

const Filter* FilterBank::getFilter(const std::string& name) const
{
    // P2-9: this used to be `return ff->getFilter(name);` -- a query against the
    // process-wide FilterFactory registry. The answer therefore had nothing to do
    // with what this bank contains: a filter created anywhere else in the process
    // came back, and a filter this bank holds that did not arrive through
    // FilterFactory::createFilter() was reported missing. The method's own
    // @deprecated note asked for exactly this.
    //
    // The key stays id(), matching the old registry lookup, NOT name() -- even
    // though findPos()/remove() in this same class match on name(). Fixing the
    // scope and the key in one commit would be two behaviour changes in one
    // commit; the name()/id() split is recorded as a finding instead.
    for (std::vector<FilterPtr>::const_iterator it = _pipe.begin();
         it != _pipe.end(); ++it) {
        if ((*it)->id() == name) return it->get();
        if ((*it)->type() == "filterBank" ||
            (*it)->type() == "parallelFilter") {
            // Recurse, as countFiltersByType() and getFiltersByType() do. The old
            // implementation "found" nested filters only by accident, because the
            // global registry ignores bank structure; recursing keeps the useful
            // half of that rather than quietly narrowing the contract.
            const Filter* found =
                static_cast<const FilterBank*>(it->get())->getFilter(name);
            if (found) return found;
        }
    }
    return nullptr;
}

const Filter* FilterBank::getFilter(int i) const { return _pipe.at(i).get(); }

Filter* FilterBank::getFilter(const std::string& name)
{
    // One implementation, shared with the const overload, so the two cannot
    // disagree -- which they previously could not only by accident, both calling
    // the same global lookup.
    return const_cast<Filter*>(
        static_cast<const FilterBank*>(this)->getFilter(name));
}

Filter* FilterBank::getFilter(int i) { return _pipe.at(i).get(); }

int FilterBank::getFiltersByType(const std::string& type,
                                 std::vector<Filter*>& vec)
{
    for (std::vector<FilterPtr>::iterator it = _pipe.begin(); it != _pipe.end();
         it++) {
        //toffy::log::debug() << type;
        //toffy::log::debug() << (*it)->id();
        if ((*it)->type() == "filterBank" ||
            (*it)->type() == "parallelFilter") {
            static_cast<FilterBank*>(it->get())->getFiltersByType(type, vec);
        }
        if ((*it)->type() == type) vec.push_back(it->get());
    }
    return vec.size();
}

int FilterBank::countFiltersByType(const std::string& type)
{
    toffy::log::debug() << __FUNCTION__;
    int cnt = 0;
    for (std::vector<FilterPtr>::iterator it = _pipe.begin(); it != _pipe.end();
         it++) {
        //toffy::log::debug() << type;
        //toffy::log::debug() << (*it)->id();
        if ((*it)->type() == "filterBank" ||
            (*it)->type() == "parallelFilter") {
            cnt +=
                static_cast<FilterBank*>(it->get())->countFiltersByType(type);
        }
        if ((*it)->type() == type) cnt++;
    }
    return cnt;
}

std::optional<int> FilterBank::findPos(const std::string& name) const
{
    for (size_t i = 0; i < _pipe.size(); i++) {
        if (_pipe.at(i)->name() == name) return static_cast<int>(i);
    }
    return std::nullopt;
}

int FilterBank::remove(const std::string& name)
{
    const std::optional<int> pos = findPos(name);
    if (!pos) {
        toffy::log::warning() << id() << "::remove: no filter named " << name;
        return 0;
    }
    // Erasing the entry is the whole operation now (P2-5). The old version
    // erased and then called ff->deleteFilter(name), which destroyed the object
    // through the factory's registry: any caller holding a pointer to it was
    // left holding freed memory, and a filter whose name had been changed was
    // not found by that lookup at all, so it was never released.
    _pipe.erase(_pipe.begin() + *pos);
    return 1;
}

int FilterBank::remove(size_t i)
{
    if (i >= _pipe.size()) {
        toffy::log::warning() << "Position i: " << i << " out of bounds.";
        return 0;
    }
    _pipe.erase(_pipe.begin() + i);
    return 1;
}

void FilterBank::clearBank()
{
    toffy::log::debug() << __FUNCTION__;
    // Used to walk _pipe calling ff->deleteFilter(_pipe[i]->name()) so the
    // factory would `delete` each child, and swallow the exceptions when the
    // name lookup failed -- which it did for every renamed filter, leaking it.
    // Dropping the bank's references does the job instead: a filter is
    // destroyed when the last FilterPtr goes, and one that is still referenced
    // somewhere else survives instead of being freed under it.
    _pipe.clear();
}

void FilterBank::init()
{
    for (size_t i = 0; i < _pipe.size(); i++) {
        _pipe[i]->init();
    }

    Filter::init();
}

void FilterBank::start()
{
    for (size_t i = 0; i < _pipe.size(); i++) {
        _pipe[i]->start();
    }

    Filter::start();
}

void FilterBank::stop()
{
    for (size_t i = 0; i < _pipe.size(); i++) {
        _pipe[i]->stop();
    }

    Filter::stop();
}

FilterBank* FilterBank::getBaseFilterbank()
{
    if (bank() == NULL)
        return this;
    else
        return static_cast<FilterBank*>(bank())->getBaseFilterbank();
}

int FilterBank::loadGlobals(const boost::property_tree::ptree& pt)
{
    toffy::log::debug() << __FUNCTION__;
    boost::optional<const boost::property_tree::ptree&> globals =
        pt.get_child_optional("globals");
    if (!globals) {
        toffy::log::info() << "No global configuration included.";
        return 0;
    } else {
        toffy::log::info() << "Loading global configuration...";
        _globalConfig = *globals;
        // updateConfig() now refreshes _log_lvl and `dbg` itself, so the separate
        // setLoggingLvl() call that used to follow is gone.
        updateConfig(_globalConfig);
        return 1;
    }
}

const boost::property_tree::ptree& FilterBank::getGlobals(
    std::string node /* = "" */)
{
    toffy::log::debug() << __FUNCTION__;
    if (node.empty()) {
        return _globalConfig;
    } else {
        boost::optional<boost::property_tree::ptree&> globals =
            _globalConfig.get_child_optional(node.c_str());
        if (!globals) {
            toffy::log::warning()
                << "Node " << node << " not present in global configurations.";
            return _globalConfig;
        } else {
            return *globals;
        }
    }
}

int FilterBank::loadPlugins(const boost::property_tree::ptree& pt)
{
    toffy::log::debug() << __FUNCTION__;
    // P2-10: the third copy of the loader, and the worst of them. It looked up
    // "plugins" while every config in this tree and both consumers nests the node
    // as /toffy/plugins, so it could never find what the other two found; it threw
    // ptree_bad_path when even that was absent; and it kept the dlopen handle in a
    // local that was never stored anywhere, so every plug-in it did manage to open
    // was leaked with no record at all. Nothing in toffy or either consumer calls
    // it -- it is protected, and the only FilterBank subclasses here are Cond and
    // ParallelFilter, neither of which does.
    //
    // Kept rather than deleted: it is protected API and a downstream subclass
    // could call it. It now shares the one implementation, so the node name, the
    // missing-node behaviour and the handle ownership match everywhere.
    toffy::commons::plugins::loadFromConfig(pt);
    return 1;
}
