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

#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include <boost/container/flat_set.hpp>
#include <boost/property_tree/ptree.hpp>

#include "toffy/filterfactory.hpp"

// RAWFILE used to be defined here, in capturerFilter.hpp and in BtaWrapper.hpp --
// three public headers, each with its own MSVC #ifdef, so any translation unit that
// transitively included two of them risked a redefinition. Its only consumer is
// bta.cpp, so it now lives once, in toffy/bta/BtaWrapper.hpp. DLLExport also went,
// and so did the TOFFY_EXPORT that briefly replaced it -- it expanded to a no-op
// (P3-10).

namespace toffy {

/**
 * @brief Container of filters
 * @ingroup Core
 *
 * The FilterBank is a special Filter that contains filters. The reason to be
 * defined as a filter is that the can be so chained. In this way we can have
 * filter organized in a tree structure.
 *
 * A FilterBank is a secuencially process line. the filters included on it are
 * execute one after the other.
 *
 * It also the start point for toffy. A base FilterBank is defined in Player and
 * is the base for creating the execution structure.
 *
 * Ownership (P2-5): the pipeline is a vector of FilterPtr and the bank is what
 * keeps its filters alive. add() takes shared ownership of the filter it is
 * given; remove(), clearBank() and the destructor give it up, and the filter is
 * destroyed when the last owner lets go -- which is this bank unless somebody
 * else took a FilterPtr first. Nothing calls delete on a Filter.
 *
 * That replaces the previous arrangement, where _pipe held raw pointers, the
 * FilterFactory registry held raw pointers to the same objects, and the bank's
 * teardown destroyed them by looking each one up *by name* in the factory. A
 * filter that had been renamed was therefore never released (leak), and a
 * filter that was in two banks was destroyed twice (double free) -- see
 * cleanup/findings/ownership.md (C1, A17).
 *
 * It is able to read config files and load all the Filters and information.
 *
 * For a description of the load config files:
 * @see FilterBank::loadFileConfig()
 *
 */
class FilterBank : public Filter
{
   public:
    static const std::string id_name;  ///< Const with the filter type

    /**
     * @brief FilterBank
     *
     */
    FilterBank() : Filter(id_name, _filter_counter)
    {
        ff = FilterFactory::getInstance();
        this->bank(this);
    }

    /**
     * @brief Constructor for derived classes
     * @param type
     * @param counter
     */
    FilterBank(std::string type, std::size_t counter) : Filter(type, counter)
    {
        ff = FilterFactory::getInstance();
        this->bank(this);
    }

    /**
     * @brief ~FilterBank
     */
    virtual ~FilterBank();

    /**
     * @brief Adds a Filter to the filterBank, sharing ownership of it
     * @param f FilterPtr; the bank takes a reference to whatever it points at
     *
     * The bank keeps a strong reference, so the filter outlives the caller's
     * own FilterPtr. An empty FilterPtr is refused with a warning instead of
     * being pipelined: a null in _pipe is a crash several frames later, in a
     * place with no connection to the call that put it there.
     *
     * The raw-pointer overload is gone on purpose, and `add(new X())` does not
     * compile either: shared_ptr's constructor from a raw pointer is `explicit`
     * (LWG 2904, and libstdc++ enforces it in every mode this project builds),
     * so there is no implicit route from a bare `Filter*` into the pipeline.
     * That is the point. The old signature accepted a borrowed pointer and
     * silently took a second, independent claim on the object -- which is how a
     * filter in two banks came to be deleted by the first one. Callers now have
     * to hand over a FilterPtr, so the ownership is visible at the call site:
     * `bank.add(factory->createFilter(type))`, or `add(std::make_shared<X>())`
     * for the rare case of a filter built outside the factory.
     */
    void add(FilterPtr f);

    /**
     * @brief Adds a filter in a determined position of the FilterBank
     * @param pos int, 0..size() inclusive (size() appends)
     * @param f FilterPtr, see add() for the ownership rules
     * @throws std::out_of_range if pos is negative or greater than size()
     *
     * The bounds check is new with P2-5. The old body was
     * `_pipe.insert(_pipe.begin() + pos, f)` with no check at all, so a
     * negative or oversized pos was undefined behaviour rather than an error.
     * An empty FilterPtr is refused the same way add() refuses it, and the
     * filter the rejected call created is destroyed on the way out.
     */
    void insert(int pos, FilterPtr f);

    /**
     * @brief Remove all filter from the FilterBank
     *
     * Drops the bank's reference to every filter; a filter is destroyed if the
     * bank was its last owner. No factory round-trip and no name lookup, which
     * is what made the old version leak renamed filters and double-free filters
     * that were in two banks (P2-5).
     */
    void clearBank();

    /**
     * @brief const getFilter by filter id
     * @param name the filter's id(), e.g. "rectify_12" -- NOT its name()
     * @return the filter, or nullptr if this bank does not hold it
     *
     * Searches this bank's pipeline, recursing into embedded FilterBank and
     * ParallelFilter elements. It used to query the global FilterFactory registry
     * instead, so it could return a filter this bank does not contain and miss one
     * it does (P2-9).
     *
     * Note the key: this matches id(), while findPos()/remove() in this same class
     * match name(). That split predates P2-9 and is left alone deliberately --
     * changing the lookup key is a second behaviour change, and the fix here is
     * about scope. See cleanup/findings/api.md.
     */
    const Filter* getFilter(const std::string& name) const;

    /**
     * @brief const getFilter by position
     * @param i
     * @return Filter
     *
     * Non-owning observer into _pipe; valid while this bank holds the filter.
     * Throws std::out_of_range if i is not a position in the pipeline.
     */
    const Filter* getFilter(int i) const;

    /**
     * @brief getFilter by filter id
     * @param name the filter's id(), e.g. "rectify_12" -- NOT its name()
     * @return the filter, or nullptr if this bank does not hold it
     *
     * See the const overload: same search, same key, one implementation.
     */
    Filter* getFilter(const std::string& name);

    /**
     * @brief getFilter by position
     * @param i
     * @return Filter
     *
     * Non-owning observer into _pipe; valid while this bank holds the filter.
     * Throws std::out_of_range if i is not a position in the pipeline.
     */
    Filter* getFilter(int i);

    /**
     * @brief Gets all filter in a FilterBank by type
     * @param type
     * @param vec appended-to; holds non-owning observers, not FilterPtr, so the
     *        caller cannot accidentally keep a filter alive through a pipeline
     *        it does not own
     * @return std::vector<Filter *>
     *
     * @todo Move to FilterFactory and reimplement localy
     */
    int getFiltersByType(const std::string& type, std::vector<Filter*>& vec);

    /**
     * @brief Counts all filter in a FilterBank by type
     * @param type
     * @return std::vector<Filter *>
     *
     * @todo Move to FilterFactory and reimplement localy
     */
    int countFiltersByType(const std::string& type);

    /**
     * @brief Removes a filter from the FilterBank by name
     * @param name Name of the filter to remove
     * @return 1 if a filter was removed, 0 if no filter has that name
     *
     * Removes it from *this* pipeline; the filter itself survives as long as
     * somebody else holds a FilterPtr for it. Since P2-5 the caller can keep
     * one, and the removed filter is not destroyed under its feet.
     */
    int remove(const std::string& name);

    /**
     * @brief Removes a filter from the FilterBank by position
     * @param i Index of the filter to remove
     * @return 1 if a filter was removed, 0 if i is out of range
     */
    int remove(size_t i);

    /**
     * @brief Get the position of a filter in the filter bank
     * @param name Name of the filter to look up
     * @return Index of the filter in the pipeline, or std::nullopt if no
     * filter has that name
     */
    std::optional<int> findPos(const std::string& name) const;

    /**
     * @brief Get ne number of filter in the FilterBank
     * @return size_t
     */
    size_t size() const { return _pipe.size(); }

    /**
     * @brief The pipeline in order, as one O(n) walk. X5.
     *
     * WHY. A UI that lists the filters used to do `size()` and then
     * `getFilter(name)` per row, and `getFilter(name)` is a linear scan -- n rows,
     * n scans, n^2 comparisons, all of it from an HTTP handler on every refresh.
     * The list is the operation; the lookup-by-name is not. This returns the same
     * pointers `getFilter(int)` returns, in the same order, in one pass.
     *
     * Const pointers on purpose: a listing that hands back `Filter*` invites
     * mutation of a live pipeline from whatever code was only trying to display it.
     * The pointers are non-owning observers into `_pipe`, valid while this bank
     * holds the filter -- same caveat as getFilter().
     */
    std::vector<const Filter*> filters() const;

    /**
     * @brief Runs all defined filters and accumulate result for external api
     * @return true if processing worked, false on error
     */
    virtual bool filter(const Frame& in, Frame& out);

    /**
     * @brief loadFileConfig
     * @param configFile
     @return the result integer documented on toffy::Filter::loadConfig (A23): > 0 applied, 0 nothing applied which is NOT an error, < 0 failed.
     *
     * Load the XML file into the property tree. If reading fails
     * (cannot open file, parse error), an exception is thrown.
     * Checks the root node
     *
     * The loading filter sequence is as follows:
     *
     * - loadFileConfig is the first method to be call (from the base
     * FilterBank in the Player)
     * It loads the file, check the root node \<toffy> and try to load globals.
     *
     * - loadConfig(const std::string&, const boost::property_tree::ptree&) is
     * called which tries to load all the filter at the root level by calling
     * loadConfig(const std::string& configFile,
     * 			   const ptree::const_iterator& begin,
     * 			   const ptree::const_iterator& end)
     *
     * - The last method iterate over the all the nodes at that level and
     * creates the filters calling handleConfigItem(
     *	    const std::string& configFile, const ptree::const_iterator& it)
     *
     * - handleConfigItem check for special filter and create normal ones with
     * instantiateFilter(ptree::const_iterator& it)
     *
     * - The filter is created through the FilterFactory
     *
     */
    virtual int loadFileConfig(const std::string& configFile);

    /**
     * @brief Load a config file and report WHY anything was rejected. X5 / A23.
     *
     * The `int` loaders above use four conventions in adjacent functions (-1/1, 0/1
     * where 0 is the failure, delegation, and a throw), so a caller has nothing
     * reliable to switch on. These return the reasons instead. They are named
     * differently on purpose: the return type is NOT part of a C++ mangled name, so
     * redefining `loadFileConfig` in place would produce the same symbol with a
     * different calling convention -- a stale plug-in .so would link cleanly,
     * corrupt at runtime, and `tools/abi_surface.sh` would report the baseline
     * unchanged. New names make the change a link error instead of a silent one.
     *
     * Nothing here throws for a configuration problem: the report is the failure
     * channel. The legacy entry points are untouched, including their throw.
     */
    ConfigReport tryLoadFileConfig(const std::string& configFile);

    /** @brief In-memory form of tryLoadFileConfig(). See the note above. */
    ConfigReport tryLoadConfig(const boost::property_tree::ptree& pt,
                               const std::string& confFile = "");

    /**
     * @brief Load `<globals>` and report the outcome.
     *
     * `filterbank.cpp:238` used to call `loadGlobals(ptRead)` and drop the `int`
     * on the floor, so a `<globals>` block that failed to load was invisible. On
     * this path the value is read. A missing `<globals>` node is NOT an issue: it
     * is optional, and `loadGlobals()` returns 0 for it.
     */
    ConfigReport tryLoadGlobals(const boost::property_tree::ptree& pt);

    // virtual int loadConfig(const boost::property_tree::ptree& pt);

    /**
     * @brief Returns the FilterBank that contains this FilterBank
     * @return Filter in exist or NULL if bse FilterBank
     *
     * If the Object does not have a Father FilterBank, that means that it is
     * the base FilterBank and the funtion returns NULL
     *
     */
    FilterBank* getBaseFilterbank();

    /**
     * @brief Get a node in FilterBank local globals or a ptree to them
     * @param node
     * @return boost::property_tree::ptree
     *
     * Gets the node selected by the parameter in the local globals if exists.
     * In parameter empty, or node does not exists, return the ptree to the
     * local to FilterBank globals
     *
     */
    const boost::property_tree::ptree& getGlobals(std::string node = "");

    /**
     * @brief Recursive version
     * @param confFile
     * @param pt
     @return the result integer documented on toffy::Filter::loadConfig (A23): > 0 applied, 0 nothing applied which is NOT an error, < 0 failed.
     */
    virtual int loadConfig(const boost::property_tree::ptree& pt,
                           const std::string& confFile);

    virtual int loadConfig(const boost::property_tree::ptree& pt)
    {
        return loadConfig(pt, "");
    };

    virtual boost::property_tree::ptree getConfig() const;

    /**
     * @brief Block until the next filter() pass has completed on this bank.
     *
     * P2-7: this is an in-process condition variable now, not a
     * boost::interprocess::interprocess_semaphore. The semantics changed in one
     * respect, and it is the fix rather than the cost: the semaphore *counted*
     * every pass, nothing in toffy ever called wait(), so a consumer that turned
     * up after 1000 frames got 1000 immediate returns -- "a frame went by at
     * some point", not "a frame has gone by since you last looked". One flag is
     * set by a pass and cleared by whoever reads it.
     */
    virtual void wait()
    {
        std::unique_lock<std::mutex> lock(readyMtx);
        readyCv.wait(lock, [this] { return _ready; });
        _ready = false;
    }

    /**
     * @brief The non-blocking counterpart of wait().
     * @return true if a filter() pass has completed since the last wait() or
     * try_wait(), and consumes that signal.
     */
    virtual bool try_wait()
    {
        std::lock_guard<std::mutex> lock(readyMtx);
        if (!_ready) return false;
        _ready = false;
        return true;
    }

    virtual void init();
    virtual void start();
    virtual void stop();

   protected:
    /**
     * @brief Load a set of Filter in the FilterBank
     * @param confFile
     * @param begin
     * @param end
     @return the result integer documented on toffy::Filter::loadConfig (A23): > 0 applied, 0 nothing applied which is NOT an error, < 0 failed.
     *
     * Load all the filter contained in a ptree that commes from a
     * \<filterBank> node or the base node \<toffy>
     *
     */
    virtual int loadConfig(
        const std::string& confFile,
        const boost::property_tree::ptree::const_iterator& begin,
        const boost::property_tree::ptree::const_iterator& end);

    /**
     * @brief Loads a single Filter from the ptree
     * @param confFile
     * @param it
     @return the A23 result integer (see toffy::Filter::loadConfig): 1 the item was handled, -1 it could not be -- an unknown filter type or a failed <filterGroup> -- and no 0 is returned. The 0 this comment used to mention as a failure came from the "could not instantiate" path, which returns -1 now.
     *
     * Check every element of the config file and creates the filter declared
     * on it.
     *
     * XML comment nodes are ignore as well as the globals as we want them
     * loaded before any filter is created.
     *
     * Special nodes:
     * \<filterGroup>: loads filters from a file in a separated FilterBank
     *
     *
     * @todo Add node for loading in a separated FilterBank in the same file
     *
     */
    virtual int handleConfigItem(
        const std::string& confFile,
        const boost::property_tree::ptree::const_iterator& it);

    /**
     * @brief Creates a new filter instance based on the iterator contents
     * @param it
     * @return FilterPtr, empty if the type is unknown
     *
     * it calls loadConfig on the filter and registers it with the
     * filterfactory.
     *
     * Returns a FilterPtr since P2-5: the caller has to be able to hand the
     * ownership on to add(), and returning a raw pointer here meant the caller
     * had to arrange ownership of something it did not create. Derived classes
     * that override this (and there are none in this repository) change shape
     * with it.
     */
    virtual FilterPtr instantiateFilter(
        const boost::property_tree::ptree::const_iterator& it);

    int loadPlugins(const boost::property_tree::ptree& pt);

   private:
    FilterFactory* ff =
        nullptr;  ///< Pointer to the FilterFactory (a singleton,
                  ///< so a non-owning observer)
    /**
     * @brief Filter container; the bank owns what is in it (P2-5).
     *
     * Shared pointers, not raw ones: the pipeline used to be a vector of
     * borrowed pointers while the FilterFactory registry borrowed the same
     * objects and ~FilterBank destroyed them through the factory by name. Two
     * borrowers and no owner is how a renamed filter leaked and a filter in two
     * banks was freed twice.
     */
    /**
     * @brief The item loop, shared by the legacy `loadConfig(file, begin, end)` and
     * by `tryLoadConfig`, so the two cannot drift.
     *
     * `rep` is null on the legacy path, which is what keeps that path's behaviour
     * byte-for-byte the same -- including its `if (!ret)` error count, which does
     * NOT count a -1 (a failed `filterGroup`); tryLoadConfig does diagnose a -1,
     * and the divergence is recorded rather than silently corrected.
     * @return the number of items the legacy rule counted as errors.
     */
    int loadConfigItems(const std::string& configFile,
                        boost::property_tree::ptree::const_iterator begin,
                        boost::property_tree::ptree::const_iterator end,
                        ConfigReport* rep);

    /**
     * @brief One config item, loaded and reported. @return true if it loaded.
     *
     * The reporting sibling of the virtual handleConfigItem(): same three branches,
     * same object-graph effects, but the reasons the legacy version returns as a
     * bare int -- or drops -- are put into `rep`. Two handlers rather than one with
     * a null-check inside, because the legacy one is virtual and its exact body is
     * what third-party FilterBank subclasses inherit and override; wrapping it in
     * the reporting path would have made every reason depend on which subclass
     * someone happened to compile against.
     *
     * CONSEQUENCE, stated rather than buried: a subclass that overrides
     * handleConfigItem() is used by the legacy path and NOT by tryLoadConfig(). No
     * such override exists in this tree (measured: `git grep` finds none outside
     * FilterBank itself); if one appears, tryLoadConfig must learn to call it.
     */
    bool handleConfigItemReporting(
        const std::string& configFile,
        const boost::property_tree::ptree::const_iterator& it,
        ConfigReport& rep);

    std::vector<FilterPtr> _pipe;

    boost::property_tree::ptree
        _globalConfig;  ///< Ptree to local to FilterBank globals

    /**
     * @brief Frame-arrival signal: set by filter(), consumed by wait() /
     * try_wait().
     *
     * Guards _ready; readyCv wakes wait(). Three members doing what one
     * boost::interprocess::interprocess_semaphore used to do -- a kernel
     * semaphore object per FilterBank, in a public header, for a signal that
     * never leaves the process (P2-7, cleanup/findings/correctness.md "D").
     */
    std::mutex readyMtx;
    std::condition_variable readyCv;
    bool _ready = false;

    /**
     * @brief Record that a filter() pass has completed and wake anyone in wait().
     *
     * The flag is set under the mutex the waiter tests, so the notification
     * cannot be lost between the test and the wait.
     */
    void signalReady()
    {
        {
            std::lock_guard<std::mutex> lock(readyMtx);
            _ready = true;
        }
        readyCv.notify_all();
    }

    static std::size_t _filter_counter;  ///< Internal Filter counter

    /**
     * @brief Overrides the Filter loadGlobals to save the local FilterBank
     * globals
     * @param pt
     @return the A23 result integer: 1 applied the globals, 0 there was no <globals> node at all (nothing applied, not an error), < 0 failed. The old wording here said "negative or 0 if failed", which is exactly what invites `if (rc != 0) fail` -- and a config with no <globals> is not a failure: wbox.xml is one of those.
     */
    // protected, not private -- and that is a behaviour change for subclasses, so
    // the reason is in the header rather than in a commit message. It was private,
    // and a private *virtual* is a contradiction wherever an extension point is
    // meant: a subclass can override it (the vtable entry is reachable regardless of
    // access), but it cannot call the base from the override. So anything wanting to
    // ADD to the globals handling must either duplicate it or skip it, and skipping
    // silently loses the `toffy.globals.options.<type>` pass that every filter reads
    // its device parameters from. Measured while writing the A23 report, not
    // theorised: `tests/test_config_report.cpp` could only produce a globals failure
    // by returning -1 outright, precisely because it could not call through.
    //
    // Widening access changes no ABI (access labels do not enter the mangled name or
    // the vtable) and cannot break a caller, since a private member had none outside
    // the class.
   protected:
    virtual int loadGlobals(const boost::property_tree::ptree& pt);
};

}  // namespace toffy
