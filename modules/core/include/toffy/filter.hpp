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

// <memory> for std::shared_ptr: FilterPtr below is the ownership type of the
// whole filter tree (P2-5), and this header is installed, so it has to compile on
// its own rather than by the luck of what frame.hpp pulled in first.
#include <memory>
#include <string>
#include <vector>

#include <boost/property_tree/ptree.hpp>

#include <toffy/config_report.hpp>
#include <toffy/frame.hpp>
#include <toffy/logging.hpp>

/** @defgroup Core Core
 *
 * Core module
 *
 */

/** @defgroup Filters Filters
 *
 * Filters module
 *
 */

/** @defgroup Viewers Viewers
 *
 * Viewers module
 *
 */

namespace toffy {

class Filter;

/**
 * @brief Shared ownership of a Filter (P2-5).
 *
 * This is the ownership type of the filter tree. A Filter is created by
 * FilterFactory::createFilter(), which hands back a FilterPtr, and every
 * container that keeps filters alive holds a FilterPtr: FilterBank::_pipe,
 * FilterThread and the factory's own registry. No code in the tree calls
 * `delete` on a Filter any more, so a filter that is reachable from two places
 * is destroyed once, when the last of them lets go, and a filter that is still
 * referenced cannot be freed under the code holding it.
 *
 * Raw Filter* still appears, but only as a *non-owning observer*: the getters
 * (Filter::bank(), FilterBank::getFilter(), FilterFactory::getFilter()) and the
 * output vector of getFiltersByType(). An observer is valid for as long as some
 * FilterPtr is, which is the same contract the raw pointers always claimed and
 * previously did not keep.
 *
 * The type itself is not new -- it was declared here and used for filter-in-filter
 * composition (BackgroundSubs, KalmanAverage) long before the containers agreed
 * to use it.
 */
typedef std::shared_ptr<toffy::Filter> FilterPtr;

/**
 * @brief Filter running state definitions
 */
enum filterState
{
    filterLoaded,
    filterIdle,
    filterRunning,
    filterPaused,
    filterError
};

/**
 * @brief The FilterListener class
 */
class FilterListener
{
   public:
    virtual ~FilterListener() {}
    /**
     * @brief stateChanged
     * @param source
     * @param state
     */
    virtual void stateChanged(Filter& source, filterState state) = 0;
};

/**
 * @brief The Port class
 */
class Port
{  // meta data to be done...
   public:
    /**
     * @brief The portDir enum
     */
    enum portDir
    {
        portIn,
        portOut
    };

    portDir dir;       ///< dir
    std::string name;  ///< name
};

/**
 * @brief Base clase filter
 * @ingroup Core
 *
 * This class define how is a filter and is capabilities.
 *
 */
class Filter
{
    std::string _id,  ///< Internal id of the single instance of the filter
        _name,        ///< id alias @deprecated Is the same as id
        _type;        ///< Type id of the filter

    // Non-owning observer of the containing bank, and deliberately not a
    // FilterPtr: the bank owns the child, so a shared pointer back would be a
    // cycle and every pipeline would leak.
    Filter* _bank =
        nullptr;  ///< reference to the filter bank whre the filter resides
    // static std::size_t _filter_counter;

    // Per-filter log level, as *data only* (P2-8). It is the single source of
    // truth for debugEnabled() and is reported by logLevel()/getConfig(); it
    // deliberately does NOT reconfigure process-wide logging.
    //
    // The old behaviour -- a per-filter setter calling
    // logging::core::get()->set_filter() -- meant the last filter to run set the
    // level for the entire application, and FilterBank::filter() did it three
    // times per filter per frame. Use setGlobalLogLevel() to move the process
    // level, once, from the application.
    toffy::log::level _logLevel = toffy::log::level::info;

    /// Channel this filter logs through, built from type() on first use.
    /// Mutable and unsynchronised on purpose: toffy::log::getLogger() returns a
    /// reference to stable storage, so two threads racing to fill this in both
    /// write the same pointer and neither can observe the other's write.
    mutable const toffy::log::logger* _channel = nullptr;

   public:
    bool update = false;  ///< Flag for indicating config updated

    /**
     * @brief Filter
     */
    Filter();

    /**
     * @brief ~Filter
     */
    virtual ~Filter();

    /**
     * @brief This filter's own log level.
     *
     * Data only: it decides what debugEnabled() says and what this filter's
     * channel accepts. It does not change what the process logs -- see
     * setGlobalLogLevel().
     */
    toffy::log::level logLevel() const { return _logLevel; }

    /**
     * @brief Set this filter's own log level.
     *
     * Replaces the old pair of `setLogLevel(string)` + `setLoggingLvl()`: there
     * is no derived state left to refresh.
     */
    void setLogLevel(toffy::log::level lvl) { _logLevel = lvl; }

    /**
     * @brief True if this filter's level is debug or more verbose.
     *
     * Drives debug options (image views, extra output). Derived on read, not
     * cached: the cached `dbg` flag this replaces was only ever refreshed when a
     * caller happened to invoke setLoggingLvl(), which is how a filter
     * configured with `<loglvl>debug</loglvl>` ended up with `dbg == false`.
     */
    bool debugEnabled() const
    {
        return static_cast<int>(_logLevel) <=
               static_cast<int>(toffy::log::level::debug);
    }

    /**
     * @brief getCounter
     * @return unsigned int Actuall index of filters
     */
    unsigned int getCounter() const;

    /**
     * @brief Getter type
     * @return std::string The type of the filter
     */
    const std::string& type() const { return _type; }

    /**
     * @brief Getter name
     * @return std::string The name of the filter
     *
     * Name of the filter is by default a combination of type+counter
     * at least the users indicates a name explicitly in the config
     */
    const std::string& name() const { return _name; }

    /**
     * @brief Setter name
     * @param n
     *
     * Name of the filter is by default a combination of type+counter
     * at least the users indicates a name explicitly in the config
     */
    void name(std::string n) { _name = n; }

    /** perform a filter operation on in, sending result to out
     * both Mat's may refer to the same memory region.
     *
     * @return true if processing worked, false on error
     */
    /**
     * There is exactly one `filter()` virtual, and it is not `const`.
     *
     * `Filter` used to declare two: a `const` one returning false, and a
     * non-`const` one whose default body delegated to it. `FilterBank` and
     * `ParallelFilter` overrode only the non-`const` one, so anything holding a
     * `const Filter&` -- a const-correct caller, a shared const handle -- got a
     * silent `false`: no log line, no error state, and the filter still sitting
     * in the pipeline counted by `size()`. Two virtuals where the pipeline calls
     * one is not an interface, it is a trap with two entrances.
     *
     * Filters that genuinely do not modify state can still be `const` internally;
     * the interface does not have to express it. `P2-12` step 1 moved the four
     * classes that overrode only the `const` form (`OffSet`, `Transform`,
     * `Merge`, `CloudViewOpenCv`) onto this one first, so deleting the other is a
     * compile error anywhere it is still referenced rather than a filter that
     * quietly stops running.
     */
    /** Reserved. Formerly `filter(const Frame&, Frame&) const`.
     *
     *  Do not call it. Do not override it. Do not delete it.
     *
     *  `P2-12` removed the `const` `filter()` overload, and deleting a virtual
     *  moves every virtual declared after it down one vtable slot. Measured, on
     *  the Itanium ABI, via pointer-to-member offsets:
     *      filter      slot 2 -> 1
     *      loadConfig  slot 3 -> 2
     *      getState    slot 7 -> 6
     *  `tools/abi_surface.sh` cannot see that: it filters to symbol types T/D/B,
     *  and a virtual with an inline body is emitted WEAK, so the whole class of
     *  change is outside what it looks at.
     *
     *  Why that matters here rather than being academic: `X6` records the filter
     *  plug-in ABI as deliberately NOT broken -- `CreateFilterFn`,
     *  `init(FilterFactory*)` and `registerCreator()` keep their symbols, so a
     *  plug-in `.so` built against an older toffy still loads and still
     *  registers. A plug-in is also a `Filter` subclass, so if this slot moved it
     *  would load, register, and then dispatch `loadConfig` into `filter` with no
     *  link error and no diagnostic. The half that was promised would hold and the
     *  half that broke would be silent, which is the worst available outcome.
     *
     *  Keeping the slot under a name that cannot be confused with `filter()` is
     *  what makes both true: the overload trap is gone (there is exactly one
     *  `filter()`), and the layout a prebuilt plug-in was compiled against is
     *  unchanged. This can be deleted at the next major, when the layout is
     *  allowed to move anyway.
     */
    virtual bool reservedConstFilterSlot_(const Frame& /*in*/,
                                          Frame& /*out*/) const
    {
        return false;
    }

    virtual bool filter(const Frame& /*in*/, Frame& /*out*/) { return false; }

    /**
     * @brief id
     * @return
     */
    const std::string& id() const { return _id; }

    /**
     * @brief loadConfig
     * @param pt ptree
     @return the result integer documented on toffy::Filter::loadConfig (A23): > 0 applied, 0 nothing applied which is NOT an error, < 0 failed.
     *
     * Loads the configuration for the first time. It checks if the \<globals>
     * node is present and update the configuration from them. Then calls
     * updateConfig to load the rest of the configuration. The local
     * configuration overrides the global.
     *
     * The derived filter can overwrite this methos to implement some extra
     * action at filter creation time (like autoconnect to a camera).
     * If so, the parent loadConfig should be called at least we are handling
     * a special filter like the FilterBank.
     *
     */
    /// Read configuration and report whether it was applied.
    ///
    /// THE RESULT INTEGER (A23, DECIDED 2026-12-27) -- the same three values mean the
    /// same thing here and in `updateConfig()`, and this is the only place they are
    /// written down:
    ///   - `> 0` applied successfully.
    ///   - `0`   nothing applied -- **not** an error. `Cond` returns it when a
    ///           `<cond/>` declares no dependent filters, which has always been valid
    ///           (the `cond_empty` case), and that single filter is why `0` could not
    ///           be defined as "failure" and why the old `FilterBank` loop, which
    ///           counted `0` as an error, could abort a pipeline that had always
    ///           loaded.
    ///   - `< 0` failed to apply. Reason goes to the log and `errMsg()` here, and into
    ///           a `ConfigReport` on the `tryLoadConfig()` path.
    ///
    /// Anything not covered by those three is a bug in the filter, not a fourth
    /// meaning. Filters that need to say WHY failed should override `tryLoadConfig()`.
    virtual int loadConfig(const boost::property_tree::ptree& pt);

    /**
     * @brief Put all public config values in a ptree
     * @return ptree
     *
     * Its use to get runtime the filter configuration.
     */
    virtual boost::property_tree::ptree getConfig() const;

    /**
     * @brief Udate the internal configuration of the filter
     * @param pt ptree
     *
     * Read a ptree and set the filter values.
     * The base filter initializes common variables like the log level.
     *
     * Each filter should overwrite this method and add the filter specific
     * variables to be read.
     *
     * This method does not care from where the configuration is comming:
     *  first loadConfig, loadGlobals or external like UI.
     * It just update the config values.
     *
     */
    /// Apply configuration at runtime and report what happened. A23 convention,
    /// shared with loadConfig(): `> 0` applied, `0` deliberately nothing applied
    /// (not an error), `< 0` failed to apply. It used to be `void`, which is why
    /// `Controller`'s runtime-reload path could report an unknown filter name but
    /// nothing about a filter that refused or ignored the values it was given.
    ///
    /// A return-type change on a virtual is invisible to the linker (a return type
    /// is not in the mangled name), so this is gated by `TOFFY_PLUGIN_ABI_VERSION`
    /// rather than by a link error: see `toffy/common/plugin_abi.hpp`.
    virtual int updateConfig(const boost::property_tree::ptree& pt);

    /**
     * @brief Look for global nodes that contain information for the filter
     * @param pt ptree to a configuration
     *
     * Determines if the filter wants to load values from globals checking the
     * \<globals> node inside the filter configuration.
     *
     * Looks if in the globals node (if exists) threre are values which are
     * valuable for the filter. Normally this values are use also in other
     * filters and to avoid write them several time in the config, we can set
     * them to the globals.
     *
     */
    void loadGlobals(const boost::property_tree::ptree& pt);

    /**
     * @brief Getter filterBank
     * @return FilterBank
     */
    Filter* bank() const { return _bank; }

    /**
     * @brief Setter FilterBank
     * @param bank FilterBank where the filter resides
     */
    void bank(Filter* bank) { _bank = bank; }

   protected:
    /**
     * @brief Base constructor for any filter
     * @param type [in] Id of the filter
     * @param counter Int value to be append to the name of the filter
     */
    Filter(std::string type, std::size_t counter = 0);

    /*!
     *** state handling ************************
     *  \addtogroup State_handling
     *  @{
     */
   private:
    filterState state = filterLoaded;        ///< Filter state
    std::vector<FilterListener*> listeners;  ///< listeners
    std::string errMsg;                      ///< error

    /**
     * @brief loadFileConfig
     * @param configFile
     @return the result integer documented on toffy::Filter::loadConfig (A23): > 0 applied, 0 nothing applied which is NOT an error, < 0 failed.
     *
     * Load the XML file into the property tree. If reading fails
     * (cannot open file, parse error), an exception is thrown.
     *
     * @deprecated We dont want a filter reading files, only the filterbank
     *
     */
    virtual int loadFileConfig(const std::string& configFile);

   public:
    /**
     * @brief getState
     * @return
     *
     */
    virtual filterState getState() { return state; }

    /**
     * @brief addListener
     * @param l
     */
    void addListener(FilterListener* l) { listeners.push_back(l); }

    /**
     * @brief removeListener
     * @param l
     */
    inline void removeListener(const FilterListener* l);

    /**
     * @brief Optional step to pre-allocate resources, if not done in the
     * config updates, reset the state to idle
     *
     */
    inline virtual void init();

    /**
     * @brief start the filter -- active components will connect to
     * cameras etc.
     */
    inline virtual void start();

    /**
     * @brief stop processing
     */
    inline virtual void stop();

    /**
     * @brief enter error state, pass an error string
     */
    inline virtual void error(const std::string& errMsg);

    /**
     * @brief getErrorMsg
     * @return std::string&
     */
    const std::string& getErrorMsg() { return errMsg; }

    /**
     * @brief Set the severity filter for the whole process.
     * @param lvl minimum severity that will be emitted
     *
     * This is the one sanctioned entry point to the shared logging core. Call it
     * once from the application (Player's ctor already does). Do not call it per
     * filter or per frame.
     */
    static void setGlobalLogLevel(toffy::log::level lvl);

    /**
     * @brief set boost log level to one of debug, info,... defaults to info if
     * not parseable
     *
     * @param level
     */
    void setLogLevel(const std::string& level);

   protected:
    /**
     * @brief Start a log record on this filter's channel, prefixed with its id.
     *
     * The implementation of the `LOG(lvl)` macro in `filter_helpers.hpp`, which
     * is how a filter gets `rectify_3::process() : ` on every line without
     * spelling it out. Use the macro, not this.
     */
    toffy::log::record filterRecord(toffy::log::level lvl,
                                    const char* func) const;

    /**
     * @brief set the filter state and notify listeners on a change.
     */
    virtual void setState(filterState state);

    /**
     * @brief Load configuration and say *why* if it did not work.
     * @param pt the configuration node for this filter
     * @return a report of everything that went wrong or was ambiguous
     *
     * This exists because `loadConfig()` returns an `int` whose meaning differs by
     * filter (A23): `-1`/`1` in `cond`, `0`/`1` where `0` is a *failure* in
     * `csv_source`, `0`/`1` where `0` is a *valid empty config* in `cond_empty`, and
     * a throw in `filterbank`. A user asked "why did my pipeline not load?" and the
     * honest answer was: not obtainable from the API. Nothing here changes those
     * return values — the legacy entry points behave exactly as before, asserted by
     * `tests/test_config_report.cpp` — it adds a second door that can answer.
     *
     * THE DEFAULT wraps the legacy virtual, so every filter -- third-party included
     * -- gains a report without any code change, translating the legacy `int`
     * conservatively: `> 0` succeeded, `< 0` is an error, `0` is a WARNING rather
     * than an error (`Cond::loadConfig()` returns 0 for a valid empty configuration,
     * and calling that fatal would abort pipelines that used to load). Where the
     * legacy code is genuinely ambiguous, the report says so instead of guessing.
     *
     * OVERRIDE THIS to give a real reason instead of a code. That is what making it
     * virtual buys: `loadConfig()` has no channel for a message, so a filter that
     * rejected `%s%s` could only say "0", while it actually knew "the pattern needs
     * an integer conversion, %d or %i". Do it like
     * `CSVSource::tryLoadConfig()`, which calls through to `Filter::tryLoadConfig(pt)`
     * for the legacy conversion and then adds the specifics -- calling the base is
     * what keeps the `0`-is-a-warning rule in one place.
     *
     * WHY THIS IS A VIRTUAL, AND WHAT THAT COSTS
     * ------------------------------------------
     * It was non-virtual in the first version, because a new vtable slot is the one
     * ABI change `tests/test_filter_overloads.cpp` cannot see: the test pins the byte
     * offsets of `filter`, `loadConfig` and `getState`, all of which sit *before*
     * anything appended at the end, so declaring this mid-class would shift every slot
     * after it and the test would stay green. `tools/vtable_slots.py` now pins the
     * count as well, which is what turned up the hazard rather than a fig leaf.
     *
     * Appending is still unsafe for an *existing* out-of-tree plug-in: its subclass's
     * vtable is one entry shorter, so dispatching the new slot reads past the end of
     * it, and that is invisible to `dlopen` (`RTLD_LAZY`) and to the linker. It is
     * therefore paid for twice over:
     *   - this release already changes the size of `Controller`/`Player` (X5 step 1),
     *     so any prebuilt consumer had to be rebuilt anyway; and
     *   - `plugins.cpp` now refuses any library that does not export
     *     `toffy_plugin_abi_version` (`toffy/common/plugin_abi.hpp`), so an old plug-in
     *     fails loudly at load with a message naming it, instead of corrupting memory
     *     at its first virtual dispatch. Its filters are not registered; the process
     *     keeps running.
     * Declaration order matters here, so this is deliberately the LAST virtual in the
     * class and `reservedConstFilterSlot_` keeps its slot.
     *
     * Public, unlike the members it follows: it is an entry point, and the section
     * break below is what keeps it that way without re-opening the protected block.
     */
   public:
    virtual toffy::ConfigReport tryLoadConfig(
        const boost::property_tree::ptree& pt);

    /*! @} End Group State_handling*/
};

void Filter::init()
{
    errMsg = "";
    setState(filterIdle);
}

void Filter::start() { setState(filterRunning); }

void Filter::stop() { setState(filterIdle); }

void Filter::error(const std::string& e)
{
    errMsg = e;
    setState(filterError);
}
}  // namespace toffy
